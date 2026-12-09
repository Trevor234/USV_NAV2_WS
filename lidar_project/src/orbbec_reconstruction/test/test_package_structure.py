"""orbbec_reconstruction 的单元测试。

**只测纯逻辑**，不依赖 ROS 图或相机硬件（与仓库其他包的约定一致）：
launch 文件可加载、配置可解析、融合脚本的参数校验与拒错路径。

硬件相关的验收（帧率、对齐误差、深度精度）由
scripts/check_camera.sh 与方案第 10/11 节的实测流程覆盖，不放在这里。
"""

import os
import subprocess
import sys

import pytest


PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


# ---------------------------------------------------------------- 配置文件

def _load_yaml(name):
    yaml = pytest.importorskip('yaml')
    path = os.path.join(PKG_ROOT, 'config', name)
    assert os.path.isfile(path), f'缺少配置文件 {path}'
    with open(path) as f:
        return yaml.safe_load(f)


def test_reconstruction_config_parses_and_defines_units():
    d = _load_yaml('reconstruction.yaml')
    p = d['orbbec_reconstruction']['ros__parameters']
    # 深度范围必须与 rtabmap_rgbd.yaml 的 RangeMin/Max 是同一组数，
    # 否则"进入重建前的校验"和"重建内部用的范围"会不一致。
    assert p['min_depth_m'] < p['max_depth_m']
    assert p['max_rgb_depth_dt_s'] > 0


def test_depth_scale_is_measured_and_nonzero():
    """depth_scale 必须是实测值。

    驱动【没有】把它暴露成 ROS 参数（内部 getValueScale() 使用），所以
    只能实测。0001 写成 0.0 会让融合脚本误以为"自动读取"，而实际读不到 ——
    最终得到尺寸错误的模型。
    """
    d = _load_yaml('reconstruction.yaml')
    scale = d['orbbec_reconstruction']['ros__parameters']['depth_scale']
    assert scale == pytest.approx(0.001), (
        'depth_scale 应为实测值 0.001；改动前请重测深度图原始值中位数，'
        '详见 config/measured/astra_pro_plus_20260912.yaml')


def test_measured_values_file_matches_global_config():
    """实测记录与生效配置必须一致 —— 否则文档和实际行为会分叉。"""
    import glob
    measured_dir = os.path.join(PKG_ROOT, 'config', 'measured')
    files = sorted(glob.glob(os.path.join(measured_dir, '*.yaml')))
    assert files, '缺少 config/measured/ 下的实测记录'
    d = _load_yaml(os.path.join('measured',
                                os.path.basename(files[-1])))
    g = _load_yaml('reconstruction.yaml')['orbbec_reconstruction']['ros__parameters']
    assert d['depth_scale'] == pytest.approx(g['depth_scale'])
    # 实测的内参分辨率必须与相机基线一致
    cam = _load_yaml('camera_astra_pro_plus.yaml')['orbbec_camera']['ros__parameters']
    assert d['intrinsics']['width'] == cam['color_width']
    assert d['intrinsics']['height'] == cam['color_height']


def test_camera_config_enables_registration_and_disables_pointcloud():
    d = _load_yaml('camera_astra_pro_plus.yaml')
    p = d['orbbec_camera']['ros__parameters']
    # 对齐是重建的前提，不能被改回 false 而无人察觉
    assert p['depth_registration'] is True
    assert p['align_mode'] in ('HW', 'SW')
    # 驱动侧点云默认关：重建链路自己生成，开了只是浪费 USB 带宽
    assert p['enable_point_cloud'] is False
    assert p['enable_colored_point_cloud'] is False
    # 基线分辨率
    assert (p['color_width'], p['color_height']) == (640, 480)
    assert (p['depth_width'], p['depth_height']) == (640, 480)


def test_rtabmap_config_depth_range_matches_global_config():
    g = _load_yaml('reconstruction.yaml')['orbbec_reconstruction']['ros__parameters']
    r = _load_yaml('rtabmap_rgbd.yaml')['rtabmap']['ros__parameters']
    # Grid/RangeMin|Max 是 RTAB-Map 内部用的（注意带 Grid/ 前缀，
    # 裸 RangeMin 会被静默忽略）；global 配置是进入重建前的校验用的。
    # 两者不一致会让"通过校验的点"在重建里被丢掉，或反之。
    assert float(r['Grid/RangeMin']) == pytest.approx(g['min_depth_m'])
    assert float(r['Grid/RangeMax']) == pytest.approx(g['max_depth_m'])


# ---------------------------------------------------------------- launch 文件

LAUNCH_FILES = ['camera.launch.py', 'mapping.launch.py',
                'record.launch.py', 'playback_mapping.launch.py']


@pytest.mark.parametrize('name', LAUNCH_FILES)
def test_launch_file_compiles(name):
    path = os.path.join(PKG_ROOT, 'launch', name)
    assert os.path.isfile(path), f'缺少 launch 文件 {path}'
    # 只做语法编译：真正实例化需要完整 ROS 环境（ament_index 等），
    # 那属于集成测试，不放在单测里。
    subprocess.run([sys.executable, '-m', 'py_compile', path], check=True)


@pytest.mark.parametrize('name', LAUNCH_FILES)
def test_launch_file_defines_generate_function(name):
    path = os.path.join(PKG_ROOT, 'launch', name)
    with open(path) as f:
        src = f.read()
    assert 'def generate_launch_description' in src


# ---------------------------------------------------------------- RViz

def test_rviz_config_is_valid_yaml_with_fixed_frame():
    d = _load_yaml(os.path.join('..', 'rviz', 'reconstruction.rviz'))
    vm = d['Visualization Manager']
    assert vm['Global Options']['Fixed Frame'] == 'map'
    assert len(vm['Displays']) > 0


def test_rviz_topics_use_root_namespace_not_rtabmap_prefix():
    """RTAB-Map 的话题在【根命名空间】下。

    实测：rtabmap 节点以 name='rtabmap' 但 namespace='/' 启动，所以它发布的是
    /cloud_map、/mapPath —— 不是 /rtabmap/cloud_map。
    写错前缀在 RViz 里表现为"某个显示面板一直空白"，很难查。
    """
    d = _load_yaml(os.path.join('..', 'rviz', 'reconstruction.rviz'))
    topics = []
    for disp in d['Visualization Manager']['Displays']:
        v = (disp.get('Topic') or {}).get('Value')
        if v:
            topics.append(v)
    assert topics, 'RViz 配置里没有任何话题'
    bad = [t for t in topics if t.startswith('/rtabmap/')]
    assert not bad, (
        f'这些话题带了 /rtabmap 前缀，实际不存在于该命名空间: {bad}. '
        '应为 /cloud_map、/mapPath 等根命名空间名。')
    # 这几个是实测确认存在的
    assert '/cloud_map' in topics
    assert '/mapPath' in topics


# ---------------------------------------------------------------- 融合脚本

def test_fusion_script_rejects_missing_session(tmp_path):
    script = os.path.join(PKG_ROOT, 'orbbec_reconstruction', 'open3d_fusion.py')
    missing = tmp_path / 'does_not_exist'
    r = subprocess.run(
        [sys.executable, script, '--session', str(missing)],
        capture_output=True, text=True)
    assert r.returncode == 2
    assert '不存在' in r.stderr


def test_fusion_script_rejects_session_without_metadata(tmp_path):
    """没有 metadata.yaml 就必须拒绝 —— 没有它无法确定深度尺度。"""
    script = os.path.join(PKG_ROOT, 'orbbec_reconstruction', 'open3d_fusion.py')
    r = subprocess.run(
        [sys.executable, script, '--session', str(tmp_path)],
        capture_output=True, text=True)
    assert r.returncode == 2
    assert 'metadata' in r.stderr


def test_fusion_script_rejects_metadata_without_depth_scale(tmp_path):
    """有 metadata 但缺 depth_scale 也要拒绝：猜一个尺度会得到尺寸错误的模型。"""
    yaml = pytest.importorskip('yaml')
    (tmp_path / 'metadata.yaml').write_text(yaml.safe_dump({
        'depth_min_m': 0.4, 'depth_max_m': 4.0,
        'intrinsics': {'width': 640, 'height': 480,
                       'fx': 500.0, 'fy': 500.0, 'cx': 320.0, 'cy': 240.0},
    }))
    script = os.path.join(PKG_ROOT, 'orbbec_reconstruction', 'open3d_fusion.py')
    r = subprocess.run(
        [sys.executable, script, '--session', str(tmp_path)],
        capture_output=True, text=True)
    assert r.returncode == 2
    assert 'depth_scale' in r.stderr


def test_fusion_script_rejects_metadata_without_intrinsics(tmp_path):
    yaml = pytest.importorskip('yaml')
    (tmp_path / 'metadata.yaml').write_text(yaml.safe_dump({
        'depth_scale': 0.001,
    }))
    script = os.path.join(PKG_ROOT, 'orbbec_reconstruction', 'open3d_fusion.py')
    r = subprocess.run(
        [sys.executable, script, '--session', str(tmp_path)],
        capture_output=True, text=True)
    assert r.returncode == 2
    # 内参缺失或无效都算，报错里应提到内参
    assert '内参' in r.stderr or 'intrinsics' in r.stderr


# ---------------------------------------------------------------- 脚本

@pytest.mark.parametrize('name', ['check_camera.sh', 'export_rtabmap.sh'])
def test_shell_scripts_are_executable_and_parse(name):
    path = os.path.join(PKG_ROOT, 'scripts', name)
    assert os.path.isfile(path), f'缺少脚本 {path}'
    assert os.access(path, os.X_OK), f'{name} 没有可执行权限'
    r = subprocess.run(['bash', '-n', path], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
