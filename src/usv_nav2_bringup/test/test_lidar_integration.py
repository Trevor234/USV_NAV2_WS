from functools import partial
from math import isfinite, pi
from pathlib import Path
from tempfile import NamedTemporaryFile
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.actions import ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest
import xacro
import yaml


SIM_SOURCE = Path(__file__).resolve().parents[2] / 'usv_sim_bringup'
DRIVER = ('usv_perception', 'unitree_lidar_node')
FILTER = ('usv_perception', 'water_cloud_filter_node')
COLLISION_MONITOR = ('nav2_collision_monitor', 'collision_monitor')
STATE_PUBLISHER = ('robot_state_publisher', 'robot_state_publisher')


class UniqueKeyLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep=deep)
        assert len(mapping) == len(node.value), f'Duplicate YAML key at {node.start_mark}'
        return mapping


def load_yaml(path):
    return yaml.load(path.read_text(encoding='utf-8'), Loader=UniqueKeyLoader)


@pytest.fixture
def bringup_share():
    return Path(get_package_share_directory('usv_nav2_bringup'))


@pytest.fixture
def inspect_launch(monkeypatch, tmp_path):
    def inspect(path, **arguments):
        nodes = {}

        def capture_process(process, context):
            if isinstance(process, Node):
                # Node.execute has expanded parameters and names before reaching ExecuteProcess.
                command = [perform_substitutions(context, part) for part in process.cmd[1:]]
                files = [Path(value) for flag, value in zip(command, command[1:])
                         if flag == '--params-file']
                nodes[process.node_package, process.node_executable] = (process.node_name, files)

        monkeypatch.setattr(ExecuteProcess, 'execute', capture_process)
        monkeypatch.setattr('launch_ros.actions.node.NamedTemporaryFile',
                            partial(NamedTemporaryFile, dir=tmp_path))
        context = LaunchContext()
        context.launch_configurations.update(arguments)

        def visit(entity):
            for child in entity.visit(context) or ():
                visit(child)

        visit(PythonLaunchDescriptionSource(str(path)).get_launch_description(context))
        return nodes, context.launch_configurations

    return inspect


def node_overrides(entry, executable):
    name, files = entry
    assert name.rsplit('/', 1)[-1] == executable
    config, overrides = files
    [parameters] = load_yaml(overrides).values()
    return config, parameters['ros__parameters']


def expanded_urdf(nodes):
    _, [params] = nodes[STATE_PUBLISHER]
    [parameters] = load_yaml(params).values()
    return ElementTree.fromstring(parameters['ros__parameters']['robot_description'])


def vector(text):
    return tuple(map(float, text.split()))


def fixed_pose(urdf, parent, child):
    joint = urdf.find(f"joint[@name='{child}_mount']")
    assert joint is not None
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == parent
    assert joint.find('child').get('link') == child
    origin = joint.find('origin')
    return vector(origin.get('xyz')), vector(origin.get('rpy'))


@pytest.mark.parametrize(('arguments', 'expected'), [
    ({}, {DRIVER, FILTER, COLLISION_MONITOR}),
    ({'enable_lidar': 'false'}, set()),
    ({'lidar_source': 'external'}, {FILTER, COLLISION_MONITOR}),
])
def test_real_lidar_nodes(bringup_share, inspect_launch, arguments, expected):
    nodes, configs = inspect_launch(bringup_share / 'launch/real_orin.launch.py', **arguments)
    assert {DRIVER, FILTER, COLLISION_MONITOR} & nodes.keys() == expected
    assert configs['enable_lidar'] == arguments.get('enable_lidar', 'true')
    assert configs['lidar_source'] == arguments.get('lidar_source', 'unitree_l1')
    default_file = bringup_share / 'config/hardware/lidar_unitree_l1.yaml'
    if DRIVER in expected:
        assert node_overrides(nodes[DRIVER], DRIVER[1]) == (
            default_file, {'transport': 'serial', 'initialize_working_mode': True})
    if FILTER in expected:
        assert node_overrides(nodes[FILTER], FILTER[1]) == (default_file, {'backend': 'auto'})


def test_real_lidar_parameter_overrides(bringup_share, inspect_launch, tmp_path):
    params_file = tmp_path / 'custom_lidar.yaml'
    params_file.write_bytes((bringup_share / 'config/hardware/lidar_unitree_l1.yaml').read_bytes())
    nodes, _ = inspect_launch(
        bringup_share / 'launch/real_orin.launch.py',
        lidar_params_file=str(params_file), lidar_transport='udp', lidar_port='123',
        initialize_lidar_working_mode='false', perception_backend='cpu',
    )
    assert node_overrides(nodes[DRIVER], DRIVER[1]) == (
        params_file, {'transport': 'udp', 'initialize_working_mode': False, 'port': '123'})
    assert node_overrides(nodes[FILTER], FILTER[1]) == (params_file, {'backend': 'cpu'})


@pytest.mark.parametrize('overrides', [
    {'lidar_xyz': '0.12 -0.21 0.71'},
    {'lidar_rpy': '0.01 -0.02 0.31'},
    {'lidar_xyz': '0.12 -0.21 0.71', 'lidar_rpy': '0.01 -0.02 0.31'},
])
def test_real_lidar_mount_overrides(bringup_share, inspect_launch, overrides):
    calibration = load_yaml(Path(get_package_share_directory('usv_description')) /
                            'config/lidar_mount.yaml')
    mount = {**calibration, **overrides}
    nodes, _ = inspect_launch(bringup_share / 'launch/real_orin.launch.py', **overrides)
    xyz, rpy = fixed_pose(expanded_urdf(nodes), 'base_link', 'lidar_link')
    assert xyz == pytest.approx(vector(mount['lidar_xyz']))
    assert rpy == pytest.approx(vector(mount['lidar_rpy']))


@pytest.mark.skipif(not (SIM_SOURCE / 'package.xml').is_file(),
                    reason='usv_sim_bringup is absent from this checkout')
@pytest.mark.parametrize(('arguments', 'expected'), [
    ({}, set()),
    ({'enable_lidar': 'true'}, {FILTER, COLLISION_MONITOR}),
])
def test_sitl_lidar_nodes(inspect_launch, monkeypatch, arguments, expected):
    def find_share(package):
        if package == 'usv_sim_bringup':
            return str(SIM_SOURCE)
        return get_package_share_directory(package)

    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory', find_share)
    nodes, configs = inspect_launch(SIM_SOURCE / 'launch/sitl_nav2.launch.py', **arguments)
    assert configs['enable_lidar'] == arguments.get('enable_lidar', 'false')
    assert configs['lidar_source'] == 'external'
    assert {DRIVER, FILTER, COLLISION_MONITOR} & nodes.keys() == expected


def assert_real_mount(urdf):
    bottom_xyz, bottom_rpy = fixed_pose(urdf, 'base_link', 'boat_bottom')
    lidar_xyz, lidar_rpy = fixed_pose(urdf, 'base_link', 'lidar_link')
    assert bottom_rpy == pytest.approx((0.0, 0.0, 0.0))
    bottom_to_lidar = tuple(lidar - bottom for lidar, bottom in zip(lidar_xyz, bottom_xyz))
    assert bottom_to_lidar == pytest.approx((0.0, -0.10, 0.86))
    assert lidar_rpy == pytest.approx((0.0, 0.0, pi / 4))
    imu_xyz, imu_rpy = fixed_pose(urdf, 'lidar_link', 'lidar_imu_link')
    assert imu_xyz == pytest.approx((-0.007698, -0.014655, 0.00667))
    assert imu_rpy == pytest.approx((0.0, 0.0, 0.0))


def test_real_calibrated_lidar_mount(bringup_share, inspect_launch):
    nodes, _ = inspect_launch(bringup_share / 'launch/real_orin.launch.py')
    assert_real_mount(expanded_urdf(nodes))


def test_urdf_default_lidar_mount(bringup_share):
    model = Path(get_package_share_directory('usv_description')) / 'urdf/usv.urdf.xacro'
    document = xacro.process_file(str(model), mappings={
        'vehicle_params': str(bringup_share / 'config/usv_vehicle_params.yaml'),
    })
    assert_real_mount(ElementTree.fromstring(document.toxml()))


@pytest.mark.skipif(not (SIM_SOURCE / 'package.xml').is_file(),
                    reason='usv_sim_bringup is absent from this checkout')
def test_sim_lidar_mount_matches_sdf(inspect_launch, monkeypatch, tmp_path):
    def find_share(package):
        if package == 'usv_sim_bringup':
            return str(SIM_SOURCE)
        return get_package_share_directory(package)

    def find_prefix(package):
        if package == 'ros_gz_sim':
            return str(tmp_path)
        return get_package_prefix(package)

    # Evaluate the optional sim launch without needing an installed sim or Gazebo package.
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory', find_share)
    monkeypatch.setattr('ament_index_python.packages.get_package_prefix', find_prefix)
    nodes, _ = inspect_launch(SIM_SOURCE / 'launch/sim_nav2.launch.py', start_navigation='false')
    xyz, rpy = fixed_pose(expanded_urdf(nodes), 'base_link', 'lidar_link')
    sdf = ElementTree.parse(SIM_SOURCE / 'models/usv/model.sdf')
    sensor = sdf.find("model/link[@name='base_link']/sensor[@name='lidar']")
    assert sensor is not None
    assert sensor.findtext('gz_frame_id') == 'lidar_link'
    assert xyz + rpy == pytest.approx(vector(sensor.findtext('pose')))


def test_lidar_yaml_contract(bringup_share):
    params = load_yaml(bringup_share / 'config/hardware/lidar_unitree_l1.yaml')
    driver = params[DRIVER[1]]['ros__parameters']
    water = params[FILTER[1]]['ros__parameters']
    assert driver['cloud_topic'] == water['input_topic'] == '/lidar/points'
    assert driver['cloud_frame'] == 'lidar_link'
    assert driver['imu_frame'] == 'lidar_imu_link'
    assert driver['transport'] in ('serial', 'udp')
    assert driver['port'] and driver['lidar_ip'] and driver['local_ip']
    assert type(driver['initialize_working_mode']) is bool
    assert type(driver['publish_imu']) is bool
    assert type(driver['baudrate']) is int and driver['baudrate'] > 0
    for key in ('lidar_port', 'local_port', 'cloud_scan_num'):
        assert type(driver[key]) is int and 1 <= driver[key] <= 65535
    assert driver['stamp_source'] in ('sdk', 'ros')
    for key in ('rotate_yaw_bias', 'range_scale', 'range_bias', 'range_min', 'range_max',
                'max_stamp_skew_s'):
        assert type(driver[key]) is float and isfinite(driver[key])
    assert 0.0 <= driver['range_min'] < driver['range_max']
    assert driver['range_scale'] > 0.0 and driver['max_stamp_skew_s'] >= 0.0

    for key in ('min_range', 'max_range', 'hull_min_x', 'hull_max_x', 'hull_min_y', 'hull_max_y',
                'z_min', 'z_max', 'voxel_size', 'tf_tolerance'):
        assert type(water[key]) is float and isfinite(water[key])
    assert 0.0 <= water['min_range'] < water['max_range']
    assert water['hull_min_x'] <= water['hull_max_x']
    assert water['hull_min_y'] <= water['hull_max_y']
    assert water['z_min'] <= water['z_max']
    assert water['voxel_size'] > 0.0 and water['max_range'] / water['voxel_size'] <= 1e12
    assert water['tf_tolerance'] >= 0.0
    assert type(water['allow_latest_tf']) is bool
    assert type(water['scan_bins']) is int and 2 <= water['scan_bins'] <= 36000
    assert type(water['min_points_per_voxel']) is int and water['min_points_per_voxel'] > 0
    assert type(water['max_points']) is int and 1 <= water['max_points'] <= 4_000_000
    assert water['backend'] in ('auto', 'cuda', 'cpu')
