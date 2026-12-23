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
HULL_MASK = ('usv_perception', 'hull_mask_node')
MASKED_TOPIC = '/lidar/points_masked'
FILTER = ('usv_perception', 'water_cloud_filter_node')
DEFAULT_WATER = {
    'z_min': pytest.approx(-0.71667), 'z_max': pytest.approx(3.23333), 'guard_memory_s': 1.5,
}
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
    ({}, {DRIVER, HULL_MASK, FILTER, COLLISION_MONITOR}),
    ({'enable_lidar': 'false'}, set()),
    ({'lidar_source': 'external'}, {FILTER, COLLISION_MONITOR}),
])
def test_real_lidar_nodes(bringup_share, inspect_launch, arguments, expected):
    nodes, configs = inspect_launch(bringup_share / 'launch/real_orin.launch.py', **arguments)
    assert {DRIVER, HULL_MASK, FILTER, COLLISION_MONITOR} & nodes.keys() == expected
    assert configs['enable_lidar'] == arguments.get('enable_lidar', 'true')
    assert configs['lidar_source'] == arguments.get('lidar_source', 'unitree_l1')
    default_file = bringup_share / 'config/lidar_unitree_l1.yaml'
    if DRIVER in expected:
        assert node_overrides(nodes[DRIVER], DRIVER[1]) == (
            default_file, {'transport': 'serial', 'initialize_working_mode': True})
    if HULL_MASK in expected:
        mask_file, mask = node_overrides(nodes[HULL_MASK], HULL_MASK[1])
        assert mask_file == bringup_share / 'config/lidar_hull_mask.yaml'
        assert mask['sensor_frame'] == 'lidar_link' and mask['input_topic'] == '/lidar/points'
        params = load_yaml(mask_file)[HULL_MASK[1]]['ros__parameters']
        assert params['output_topic'] == MASKED_TOPIC
        assert params['boxes'] and len(params['boxes']) % 6 == 0
    if FILTER in expected:
        source = {'input_topic': MASKED_TOPIC} if HULL_MASK in expected else {}
        assert node_overrides(nodes[FILTER], FILTER[1]) == (
            default_file, {'backend': 'auto', **DEFAULT_WATER, **source})
        assert configs['waterline_filtered'] == 'true'


def test_real_lidar_parameter_overrides(bringup_share, inspect_launch, tmp_path):
    params_file = tmp_path / 'custom_lidar.yaml'
    params_file.write_bytes((bringup_share / 'config/lidar_unitree_l1.yaml').read_bytes())
    nodes, _ = inspect_launch(
        bringup_share / 'launch/real_orin.launch.py',
        lidar_params_file=str(params_file), lidar_transport='udp', lidar_port='123',
        initialize_lidar_working_mode='false', perception_backend='cpu',
    )
    assert node_overrides(nodes[DRIVER], DRIVER[1]) == (
        params_file, {'transport': 'udp', 'initialize_working_mode': False, 'port': '123'})
    assert node_overrides(nodes[FILTER], FILTER[1]) == (
        params_file, {'backend': 'cpu', 'input_topic': MASKED_TOPIC, **DEFAULT_WATER})


@pytest.mark.parametrize(('source', 'topic'), [
    ('unitree_l1', MASKED_TOPIC), ('external', '/lidar/points'),
])
def test_mapping_inputs_agree(bringup_share, inspect_launch, source, topic):
    nodes, _ = inspect_launch(
        bringup_share / 'launch/real_orin.launch.py', enable_mapping='true', lidar_source=source)
    _, mapper = node_overrides(nodes['my_mapping_launcher', 'boat_mapper'], 'boat_mapper')
    _, files = nodes['point_lio', 'pointlio_mapping']
    [lio] = load_yaml(files[-1]).values()
    assert lio['ros__parameters']['common.lid_topic'] == mapper['raw_cloud_topic'] == topic


def test_real_waterline_applies_to_both_filters(bringup_share, inspect_launch, tmp_path):
    vehicle = load_yaml(bringup_share / 'config/usv_vehicle_params.yaml')
    vehicle['waterline'].update(
        height_above_bottom_m=0.18, calibrated=True, min_height_m=0.08, max_height_m=1.20)
    path = tmp_path / 'vehicle.yaml'
    path.write_text(yaml.safe_dump(vehicle))
    nodes, _ = inspect_launch(
        bringup_share / 'launch/real_orin.launch.py', enable_dynamic_tracker='true',
        vehicle_params=str(path), lidar_xyz='0 0.1 0.3')
    _, realtime = node_overrides(nodes[FILTER], FILTER[1])
    _, dynamic = node_overrides(nodes['usv_cloud_filter', 'obstacle_filter'], 'obstacle_filter')
    assert realtime['input_topic'] == dynamic['raw_input_topic'] == MASKED_TOPIC
    for config, prefix in [(realtime, ''), (dynamic, 'raw_'), (dynamic, 'structure_'), (dynamic, '')]:
        assert config[prefix + 'z_min'] == pytest.approx(-0.60667)
        assert config[prefix + 'z_max'] == pytest.approx(0.51333)
    _, tracker = node_overrides(
        nodes['usv_navigation', 'dynamic_obstacle_tracker'], 'dynamic_obstacle_tracker')
    assert tracker['base_frame'] == 'base_stabilized'
    _, [file] = nodes['usv_navigation', 'fresh_forecast']
    [forecast] = load_yaml(file).values()
    assert forecast['ros__parameters']['min_obstacle_height'] < -10.
    assert forecast['ros__parameters']['max_obstacle_height'] > 10.


@pytest.mark.parametrize('invalid', [
    {'height_above_bottom_m': -0.1}, {'height_above_bottom_m': 0.9},
    {'calibrated': 'false'}, {'min_height_m': -0.05}, {'min_height_m': 4.0},
    {'max_height_m': float('nan')}, {'min_height_m': None},
])
def test_invalid_waterline_rejected(bringup_share, invalid):
    from usv_navigation.waterline import height_band

    vehicle = load_yaml(bringup_share / 'config/usv_vehicle_params.yaml')
    vehicle['waterline'].update(invalid)
    with pytest.raises(ValueError, match='waterline'):
        height_band(vehicle, {'boat_bottom_z': '-0.86667'})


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
    _, mask = node_overrides(nodes[HULL_MASK], HULL_MASK[1])
    assert mask['lidar_xyz'] == pytest.approx(xyz)
    assert mask['lidar_rpy'] == pytest.approx(rpy)


@pytest.mark.parametrize(('arguments', 'expected'), [
    ({}, set()),
    ({'enable_lidar': 'true'}, {FILTER, COLLISION_MONITOR}),
])
def test_sitl_lidar_nodes(bringup_share, inspect_launch, arguments, expected):
    nodes, configs = inspect_launch(bringup_share / 'launch/sitl_nav2.launch.py', **arguments)
    assert configs['enable_lidar'] == arguments.get('enable_lidar', 'false')
    assert configs['lidar_source'] == 'external'
    assert {DRIVER, FILTER, COLLISION_MONITOR} & nodes.keys() == expected


def assert_real_mount(urdf, expected_xyz=(0.0, 0.10, 0.86), expected_rpy=(0.0, 0.0, -pi / 4)):
    bottom_xyz, bottom_rpy = fixed_pose(urdf, 'base_link', 'boat_bottom')
    lidar_xyz, lidar_rpy = fixed_pose(urdf, 'base_link', 'lidar_link')
    assert bottom_rpy == pytest.approx((0.0, 0.0, 0.0))
    bottom_to_lidar = tuple(lidar - bottom for lidar, bottom in zip(lidar_xyz, bottom_xyz))
    assert bottom_to_lidar == pytest.approx(expected_xyz)
    assert lidar_rpy == pytest.approx(expected_rpy)
    imu_xyz, imu_rpy = fixed_pose(urdf, 'lidar_link', 'lidar_imu_link')
    assert imu_xyz == pytest.approx((-0.007698, -0.014655, 0.00667))
    assert imu_rpy == pytest.approx((0.0, 0.0, 0.0))


def test_real_calibrated_lidar_mount(bringup_share, inspect_launch):
    nodes, _ = inspect_launch(bringup_share / 'launch/real_orin.launch.py')
    mount = load_yaml(Path(get_package_share_directory('usv_description')) /
                      'config/lidar_mount.yaml')
    x, y, z = vector(mount['lidar_xyz'])
    assert_real_mount(expanded_urdf(nodes), (x, y, z - float(mount['boat_bottom_z'])),
                      vector(mount['lidar_rpy']))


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
    params = load_yaml(bringup_share / 'config/lidar_unitree_l1.yaml')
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
