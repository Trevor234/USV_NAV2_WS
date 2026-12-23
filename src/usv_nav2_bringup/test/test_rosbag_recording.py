from pathlib import Path
import re
import shutil
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import LogInfo
from launch.utilities import perform_substitutions
import pytest
import yaml

from test_lidar_integration import SIM_SOURCE, bringup_share, inspect_launch, load_yaml


MIB = 1024 ** 2
GIB = 1024 ** 3
RECORDER = ('rosbag2_transport', 'recorder')
ENTRY_POINTS = ('real_orin', 'real_usv', 'sitl_nav2', 'sim_nav2')
STACK_NODES = {
    ('mavros', 'mavros_node'),
    ('nav2_controller', 'controller_server'),
    ('nav2_planner', 'planner_server'),
    ('usv_fcu_bridge', 'fcu_bridge_node'),
}

MAVROS_TOPICS = {
    '/mavros/state', '/mavros/local_position/odom', '/mavros/imu/data', '/mavros/rc/in',
    '/mavros/rc/out', '/mavros/rc/override', '/mavros/setpoint_velocity/cmd_vel',
    '/mavros/battery', '/mavros/global_position/global', '/mavros/global_position/gp_origin',
    '/mavros/gpsstatus/gps1/raw', '/mavros/gps_rtk/send_rtcm',
    '/mavros/statustext/recv', '/mavros/esc_telemetry', '/mavros/estimator_status',
}
LIGHT_EXCLUDE = {
    '/usv/mapping/map', '/usv/mapping/path', '/usv/mapping/cloud',
    '/unilidar/cloud', '/cloud_registered', '/usv/safety_cloud', '/usv/raw_obstacle_cloud',
    '/lidar/points', '/lidar/points_masked', '/local_costmap/costmap', '/local_costmap/costmap_updates',
    '/global_costmap/costmap', '/global_costmap/costmap_updates',
    '/global_costmap/costmap_raw', '/global_costmap/costmap_raw_updates',
    '/local_costmap/obstacle_layer', '/local_costmap/obstacle_layer_raw',
    '/local_costmap/obstacle_layer_raw_updates', '/global_costmap/inflation_layer_updates',
}
LIGHT_TOPICS = MAVROS_TOPICS | {
    '/usv/mapping/status', '/usv/mapping/pose', '/odometry/fcu_3d',
    '/usv/shore_map', '/usv/shore_status',
    '/gps/status', '/usv/goal_status', '/usv/plan_execution',
    '/odometry/filtered', '/gps/fix', '/point_lio/tracking_status', '/unilidar/imu',
    '/mission/route', '/path/reference_profile', '/mpc/status', '/usv/rolling/checked',
    '/tf', '/tf_static', '/odom', '/robot_description', '/usv/localization_status',
    '/usv/ntrip_status',
    '/lidar/imu', '/usv/lidar_status', '/perception/obstacles_cloud', '/perception/scan',
    '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel', '/speed_limit', '/usv/mppi_thrust',
    '/usv/thrust/status', '/usv/fcu_bridge/status', '/mppi/optimal_trajectory', '/mppi/status',
    '/plan', '/plan_smoothed', '/local_plan', '/received_global_plan', '/transformed_global_plan',
    '/unsmoothed_plan', '/optimal_trajectory', '/lookahead_point', '/lookahead_collision_arc',
    '/carrot_arc',
    '/path/reference', '/planner_selector', '/controller_selector', '/goal_checker_selector',
    '/behavior_tree_log', '/collision_monitor_state', '/slowdown_polygon', '/stop_polygon',
    '/local_costmap/published_footprint', '/controller_server/transition_event',
    '/local_costmap/local_costmap/transition_event', '/goal_pose', '/initialpose',
    '/usv/mission/status', '/usv/mission/waypoints_local', '/usv/mission_adapter/status',
    '/usv/telemetry', '/rosout', '/diagnostics', '/diagnostics_agg', '/clock', '/sim/odometry',
}


@pytest.fixture(autouse=True)
def available_disk_space(monkeypatch):
    monkeypatch.setattr(shutil, 'disk_usage', lambda _: SimpleNamespace(free=10 * GIB))


@pytest.fixture
def launch_path(bringup_share, monkeypatch, tmp_path):
    def path(entry):
        if entry != 'sim_nav2':
            return bringup_share / 'launch' / f'{entry}.launch.py'
        if not (SIM_SOURCE / 'package.xml').is_file():
            pytest.skip('usv_sim_bringup is absent from this checkout')

        def find_share(package):
            return str(SIM_SOURCE) if package == 'usv_sim_bringup' else get_package_share_directory(package)

        def find_prefix(package):
            return str(tmp_path) if package == 'ros_gz_sim' else get_package_prefix(package)

        monkeypatch.setattr('ament_index_python.packages.get_package_share_directory', find_share)
        monkeypatch.setattr('ament_index_python.packages.get_package_prefix', find_prefix)
        return SIM_SOURCE / 'launch/sim_nav2.launch.py'

    return path


@pytest.fixture
def launch_log(monkeypatch):
    messages = []

    def capture(action, context):
        messages.append(perform_substitutions(context, action.msg))

    monkeypatch.setattr(LogInfo, 'execute', capture)
    return messages


@pytest.fixture
def write_rosbag_config(bringup_share, tmp_path):
    def write_config(**defaults):
        config = load_yaml(bringup_share / 'config/rosbag_record.yaml')
        config['defaults'].update(defaults)
        path = tmp_path / 'rosbag.yaml'
        path.write_text(yaml.safe_dump(config), encoding='utf-8')
        return str(path)

    return write_config


def recorder_parameters(nodes):
    name, [parameter_file] = nodes[RECORDER]
    assert name.rsplit('/', 1)[-1] == 'usv_bag_recorder'
    [config] = load_yaml(parameter_file).values()
    return config['ros__parameters']


def test_yaml_contract(bringup_share):
    config = load_yaml(bringup_share / 'config/rosbag_record.yaml')
    assert set(config) == {'defaults', 'topic_groups', 'always_exclude', 'profiles'}
    defaults = {
        'default_dir': '~/usv_nav2_bags', 'node_name': 'usv_bag_recorder', 'storage_id': 'mcap',
        'storage_preset_profile': 'zstd_fast', 'max_bagfile_size_mb': 1024,
        'max_bagfile_duration_s': 300, 'max_cache_size_bytes': 4194304, 'min_free_gb': 2.0,
        'topic_polling_interval_ms': 200,
    }
    assert config['defaults'] == defaults
    for key, value in defaults.items():
        assert type(config['defaults'][key]) is type(value)

    groups = config['topic_groups']
    assert set(groups) == {
        'fcu_mavros', 'localization_tf', 'lidar_raw', 'perception', 'control_chain',
        'nav2_planning_bt', 'nav2_costmaps', 'mission_telemetry', 'diagnostics_logs', 'simulation',
    }
    profiles = config['profiles']
    assert set(profiles) == {'full', 'light', 'all'}
    for name, profile in profiles.items():
        assert set(profile) == {'all_topics', 'include_groups', 'extra_exclude'}
        assert profile['all_topics'] is (name == 'all')
        assert isinstance(profile['include_groups'], list)
        assert sorted(profile['include_groups']) == ([] if name == 'all' else sorted(groups))
        assert len(profile['extra_exclude']) == (2 if name == 'light' else 0)

    assert len(config['always_exclude']) == 2
    assert all(groups.values())
    pattern_lists = [*groups.values(), config['always_exclude'],
                     *(profile['extra_exclude'] for profile in profiles.values())]
    for patterns in pattern_lists:
        assert isinstance(patterns, list)
        for pattern in patterns:
            assert isinstance(pattern, str) and pattern
            re.compile(pattern)


@pytest.mark.parametrize('profile', ['full', 'light', 'all'])
def test_topic_selection(profile, launch_path, inspect_launch, tmp_path):
    nodes, _ = inspect_launch(launch_path('rosbag_record'), rosbag_profile=profile, rosbag_dir=str(tmp_path))
    parameters = recorder_parameters(nodes)
    include = parameters['record.regex']
    exclude = re.compile(parameters['record.exclude_regex'])
    assert parameters['storage.custom_data'] == [f'rosbag_profile={profile}']
    assert parameters['record.all_topics'] is (profile == 'all')
    assert bool(include) is (profile != 'all')

    def selected(topic):
        return not exclude.search(topic) and (parameters['record.all_topics'] or re.search(include, topic))

    assert all(selected(topic) for topic in LIGHT_TOPICS)
    assert {topic for topic in LIGHT_EXCLUDE if selected(topic)} == (
        set() if profile == 'light' else LIGHT_EXCLUDE)
    assert all(exclude.search(topic) for topic in ('/parameter_events', '/events/write_split'))
    assert bool(selected('/camera/color/image_raw')) is (profile == 'all')


@pytest.mark.parametrize('entry', ENTRY_POINTS)
def test_recording_is_opt_in(entry, launch_path, inspect_launch, monkeypatch, tmp_path):
    monkeypatch.setenv('HOME', str(tmp_path))
    nodes, args = inspect_launch(launch_path(entry))
    assert args['enable_rosbag'] == 'false'
    assert RECORDER not in nodes
    assert not (tmp_path / 'usv_nav2_bags').exists()


@pytest.mark.parametrize('entry', ENTRY_POINTS)
def test_recording_defaults(entry, launch_path, inspect_launch, launch_log, monkeypatch, tmp_path):
    monkeypatch.setenv('HOME', str(tmp_path))
    nodes, _ = inspect_launch(launch_path(entry), enable_rosbag='true')
    parameters = recorder_parameters(nodes)
    sim = entry == 'sim_nav2'
    expected_metadata = {
        'launch_profile': entry, 'controller_id': 'FollowPath', 'planner_id': 'HybridAStar',
        'rosbag_profile': 'full',
    }
    if sim:
        expected_metadata.update(mppi_motion_model='lag_diffdrive', start_navigation='true')
    else:
        expected_metadata.update(
            output_mode='mavros_guided_vel', thrust_input_mode='inverse_dynamics',
            enable_lidar='true' if entry == 'real_orin' else 'false',
            lidar_source='external' if entry == 'sitl_nav2' else 'unitree_l1',
            enable_mapping='false',
            enable_shore_map='false',
            enable_dynamic_tracker='false',
            enable_ntrip='false',
            mppi_backend='cuda' if entry == 'real_usv' else 'auto',
            perception_backend='cuda' if entry == 'real_usv' else 'auto',
        )
    expected_parameters = {
        'use_sim_time': sim,
        'storage.storage_id': 'mcap',
        'storage.storage_preset_profile': 'zstd_fast',
        'storage.max_bagfile_size': 1024 * MIB,
        'storage.max_bagfile_duration': 300,
        'storage.max_cache_size': 4 * MIB,
        'storage.snapshot_mode': False,
        'storage.custom_data': [f'{key}={value}' for key, value in expected_metadata.items()],
        'record.all_topics': False,
        'record.all_services': False,
        'record.is_discovery_disabled': False,
        'record.topic_polling_interval.sec': 0,
        'record.topic_polling_interval.nsec': 200000000,
        'record.include_hidden_topics': False,
        'record.include_unpublished_topics': False,
        'record.ignore_leaf_topics': False,
        'record.disable_keyboard_controls': True,
        'record.start_paused': False,
    }
    for name, value in expected_parameters.items():
        if name == 'storage.custom_data':
            assert sorted(parameters[name]) == sorted(value)
        else:
            assert type(parameters[name]) is type(value)
            assert parameters[name] == value
    assert 'record.qos_profile_overrides_path' not in parameters
    uri = Path(parameters['storage.uri'])
    assert uri.parent == tmp_path / 'usv_nav2_bags'
    assert re.fullmatch(rf'{entry}_\d{{8}}_\d{{6}}', uri.name)
    assert uri.parent.is_dir() and not uri.exists()
    assert any(all(part in msg for part in (str(uri), 'profile=full', 'storage_id=mcap',
                                           '1024 MiB', '300 s')) for msg in launch_log)


@pytest.mark.parametrize('entry', ENTRY_POINTS)
def test_entry_point_overrides(entry, launch_path, write_rosbag_config, inspect_launch, monkeypatch, tmp_path):
    monkeypatch.setattr(shutil, 'disk_usage', lambda _: SimpleNamespace(free=0))
    custom_config = write_rosbag_config(
        max_cache_size_bytes=8 * MIB, topic_polling_interval_ms=1250,
        max_bagfile_size_mb=128, max_bagfile_duration_s=45, min_free_gb=1.25,
    )
    bag_dir = tmp_path / 'custom' / 'bags'
    nodes, _ = inspect_launch(
        launch_path(entry), enable_rosbag='true', rosbag_dir=str(bag_dir), rosbag_prefix='bench,run',
        rosbag_name='session.test', rosbag_profile='light', rosbag_storage='sqlite3',
        rosbag_preset='fastwrite', rosbag_max_size_mb='0', rosbag_max_duration_s='37',
        rosbag_min_free_gb='0', rosbag_start_paused='true', rosbag_config_file=custom_config,
    )
    parameters = recorder_parameters(nodes)
    assert parameters['storage.uri'] == str(bag_dir / 'session.test')
    assert parameters['storage.storage_id'] == 'sqlite3'
    assert parameters['storage.storage_preset_profile'] == ''
    assert parameters['storage.max_bagfile_size'] == 0
    assert parameters['storage.max_bagfile_duration'] == 37
    assert parameters['storage.max_cache_size'] == 8 * MIB
    assert parameters['record.topic_polling_interval.sec'] == 1
    assert parameters['record.topic_polling_interval.nsec'] == 250000000
    assert parameters['record.start_paused'] is True
    assert re.search(parameters['record.exclude_regex'], '/lidar/points')
    launch_profile = 'sim_nav2' if entry == 'sim_nav2' else 'bench,run'
    assert f'launch_profile={launch_profile}' in parameters['storage.custom_data']
    assert 'rosbag_profile=light' in parameters['storage.custom_data']


@pytest.mark.parametrize('entry', ('rosbag_record', *ENTRY_POINTS))
@pytest.mark.parametrize(('storage', 'expected_preset'), [('mcap', 'fastwrite'), ('sqlite3', '')])
def test_custom_yaml_defaults(entry, storage, expected_preset, launch_path, write_rosbag_config,
                              inspect_launch, monkeypatch, tmp_path):
    custom_config = write_rosbag_config(
        storage_id=storage, storage_preset_profile='fastwrite', max_bagfile_size_mb=256,
        max_bagfile_duration_s=91, min_free_gb=1.25,
    )
    arguments = {'rosbag_config_file': custom_config, 'rosbag_dir': str(tmp_path / 'bags')}
    if entry != 'rosbag_record':
        arguments['enable_rosbag'] = 'true'
    limit = 5 * GIB // 4

    monkeypatch.setattr(shutil, 'disk_usage', lambda _: SimpleNamespace(free=limit - 1))
    nodes, _ = inspect_launch(launch_path(entry), **arguments)
    assert RECORDER not in nodes

    monkeypatch.setattr(shutil, 'disk_usage', lambda _: SimpleNamespace(free=limit))
    nodes, _ = inspect_launch(launch_path(entry), **arguments)
    parameters = recorder_parameters(nodes)
    assert parameters['storage.storage_id'] == storage
    assert parameters['storage.storage_preset_profile'] == expected_preset
    assert parameters['storage.max_bagfile_size'] == 256 * MIB
    assert parameters['storage.max_bagfile_duration'] == 91


@pytest.mark.parametrize(('key', 'value', 'argument'), [
    ('storage_id', 'unknown', 'rosbag_storage'),
    ('storage_preset_profile', '', 'rosbag_preset'),
    ('storage_preset_profile', 'unknown', 'rosbag_preset'),
    ('max_bagfile_size_mb', 0.5, 'rosbag_max_size_mb'),
    ('max_bagfile_size_mb', 2 ** 43, 'rosbag_max_size_mb'),
    ('max_bagfile_duration_s', -1, 'rosbag_max_duration_s'),
    ('max_bagfile_duration_s', True, 'rosbag_max_duration_s'),
    ('min_free_gb', -0.1, 'rosbag_min_free_gb'),
    ('min_free_gb', float('nan'), 'rosbag_min_free_gb'),
])
def test_invalid_yaml_defaults(key, value, argument, launch_path, write_rosbag_config, inspect_launch, tmp_path):
    custom_config = write_rosbag_config(**{key: value})
    bag_dir = tmp_path / 'bags'
    with pytest.raises(ValueError, match=argument):
        inspect_launch(launch_path('rosbag_record'), rosbag_dir=str(bag_dir), rosbag_config_file=custom_config)
    assert not bag_dir.exists()


def test_standalone_metadata_qos_and_name_collision(launch_path, inspect_launch, tmp_path):
    qos_file = tmp_path / 'qos.yaml'
    qos_file.write_text('{}\n', encoding='utf-8')
    (tmp_path / 'session').mkdir()
    nodes, _ = inspect_launch(
        launch_path('rosbag_record'), rosbag_dir=str(tmp_path), rosbag_name='session',
        rosbag_preset='none', rosbag_max_duration_s='0', rosbag_qos_overrides=str(qos_file),
        rosbag_custom_data=' trial=bench, rosbag_profile=all, , notes=a=b, "run=bench,01", rosbag_profile =light, ',
    )
    parameters = recorder_parameters(nodes)
    assert parameters['storage.storage_id'] == 'mcap'
    assert parameters['storage.storage_preset_profile'] == ''
    assert parameters['storage.max_bagfile_duration'] == 0
    assert parameters['storage.uri'] == str(tmp_path / 'session_1')
    assert not (tmp_path / 'session_1').exists()
    assert parameters['storage.custom_data'] == ['trial=bench', 'notes=a=b', 'run=bench,01', 'rosbag_profile=light']
    assert parameters['record.qos_profile_overrides_path'] == str(qos_file)


@pytest.mark.parametrize(('argument', 'value'), [
    ('rosbag_prefix', '../escape'), ('rosbag_prefix', 'unsafe..prefix'),
    ('rosbag_name', '../escape'), ('rosbag_name', '/escape'), ('rosbag_name', r'unsafe\name'),
    ('rosbag_name', '.'), ('rosbag_name', 'invalid\x00name'),
    ('rosbag_max_size_mb', '-1'), ('rosbag_max_size_mb', '0.5'),
    ('rosbag_max_duration_s', '-1'), ('rosbag_max_duration_s', '1e3'),
    ('rosbag_min_free_gb', '-0.1'), ('rosbag_min_free_gb', 'nan'),
    ('rosbag_min_free_gb', 'inf'), ('rosbag_min_free_gb', 'invalid'),
    ('rosbag_qos_overrides', 'missing.yaml'),
    ('rosbag_custom_data', 'missing_separator'), ('rosbag_custom_data', '=missing_key'),
])
def test_invalid_arguments(argument, value, launch_path, inspect_launch, tmp_path):
    bag_dir = tmp_path / 'bags'
    if argument == 'rosbag_qos_overrides':
        value = str(tmp_path / value)
    with pytest.raises(ValueError, match=argument):
        inspect_launch(launch_path('rosbag_record'), rosbag_dir=str(bag_dir), **{argument: value})
    assert not bag_dir.exists()


def test_low_disk_space_leaves_stack_running(launch_path, inspect_launch, launch_log, monkeypatch, tmp_path):
    bag_dir = tmp_path / 'missing' / 'bags'

    def disk_usage(path):
        assert path == tmp_path and not bag_dir.parent.exists()
        return SimpleNamespace(free=2 * GIB - 1)

    monkeypatch.setattr(shutil, 'disk_usage', disk_usage)
    nodes, _ = inspect_launch(launch_path('real_orin'), enable_rosbag='true', rosbag_dir=str(bag_dir))
    assert STACK_NODES <= nodes.keys()
    assert RECORDER not in nodes
    assert not bag_dir.parent.exists()
    assert any('WARNING' in msg and 'GiB free' in msg and str(bag_dir) in msg for msg in launch_log)


def test_directory_error_leaves_stack_running(launch_path, inspect_launch, launch_log, tmp_path):
    bag_dir = tmp_path / 'file-instead-of-directory'
    bag_dir.touch()
    nodes, _ = inspect_launch(launch_path('real_orin'), enable_rosbag='true', rosbag_dir=str(bag_dir))
    assert STACK_NODES <= nodes.keys()
    assert RECORDER not in nodes
    assert bag_dir.is_file()
    assert any('WARNING' in msg and str(bag_dir) in msg for msg in launch_log)
