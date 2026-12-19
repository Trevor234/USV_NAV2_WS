"""
Real-boat launch for Unitree L1 + RTK + Point-LIO + Nav2.

The real-boat supervisor starts MAVROS, selects MPPI here, and enables the
GUIDED velocity bridge only after checking sensor and navigation readiness.
MAVROS provides the navigation state. Non-MAVROS bench deployments retain
their independent Jetson EKF and original Point-LIO world.
"""

import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetLaunchConfiguration, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import numpy as np
from usv_localization.rigid_body import quaternion_from_rpy, rotation_matrix
import yaml


def _configure_shore(context):
    """Give both Nav2 backends one session-local copy of the chart configuration."""
    chart = LaunchConfiguration('shore_map').perform(context)
    if not chart:
        return []
    if LaunchConfiguration('gps_protocol').perform(context) != 'mavros':
        raise ValueError('shore_map requires the real-boat MAVROS coordinate system')
    from usv_navigation.shore_config import enable_shore_layer
    from usv_navigation.shore_geometry import load_chart
    load_chart(chart)  # Reject malformed charts before opening any sensor ports.
    source = Path(LaunchConfiguration('nav2_params_file').perform(context))
    params = yaml.safe_load(source.read_text(encoding='utf-8'))
    enable_shore_layer(params)
    temp = TemporaryDirectory(prefix='usv_shore_')
    configured = Path(temp.name) / 'nav2_shore.yaml'
    configured.write_text(yaml.safe_dump(params), encoding='utf-8')
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: temp.cleanup())])),
        SetLaunchConfiguration('nav2_params_file', str(configured)),
    ]


def _static_tf(name, parent, child, x, y, z, roll, pitch, yaw, condition=None):
    """Create a configurable static sensor transform."""
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        output='screen',
        condition=condition,
        arguments=[
            '--x', x, '--y', y, '--z', z,
            '--roll', roll, '--pitch', pitch, '--yaw', yaw,
            '--frame-id', parent, '--child-frame-id', child,
        ],
        parameters=[{'use_sim_time': False}],
    )


def generate_launch_description():
    mounting_path = os.path.join(get_package_share_directory('my_mapping_launcher'),
                                 'config', 'sensor_mounting_real.yaml')
    with open(mounting_path, encoding='utf-8') as stream:
        mounting = yaml.safe_load(stream)
    lidar_rpy = np.radians(mounting['lidar']['rpy_deg'])
    # L1's internal axes are parallel; do not replace its factory extrinsic
    # with the external 45-degree boat mounting rotation.
    if any(mounting['lidar_in_imu']['rpy_deg']):
        raise ValueError('Non-parallel internal L1 axes require recalculating IMU RPY')
    imu_xyz = np.asarray(mounting['lidar']['xyz_m']) - rotation_matrix(
        quaternion_from_rpy(lidar_rpy)) @ np.asarray(mounting['lidar_in_imu']['xyz_m'])
    base_height = float(imu_xyz[2])
    base_origin = np.array([0.0, 0.0, base_height])
    mounting_defaults = {
        'lidar': (*map(float, np.asarray(mounting['lidar']['xyz_m']) - base_origin),
                  *map(float, lidar_rpy)),
        'imu': (*map(float, imu_xyz - base_origin), *map(float, lidar_rpy)),
        'gps': (0.0,) * 6,
    }
    lidar_port = LaunchConfiguration('lidar_port')
    gps_port = LaunchConfiguration('gps_port')
    gps_baud = LaunchConfiguration('gps_baud')
    gps_protocol = LaunchConfiguration('gps_protocol')
    mavros_enabled = PythonExpression(["'", gps_protocol, "' == 'mavros'"])

    def select_source(fcu, legacy):
        return PythonExpression([
            "'", fcu, "' if '", gps_protocol, "' == 'mavros' else '", legacy, "'"])

    request_stream = LaunchConfiguration('request_stream')
    heading_offset_deg = LaunchConfiguration('heading_offset_deg')
    heading_fallback_timeout_s = LaunchConfiguration(
        'heading_fallback_timeout_s')
    mission_upload_enabled = LaunchConfiguration('mission_upload_enabled')
    mission_path_topic = LaunchConfiguration('mission_path_topic')
    mission_frame = LaunchConfiguration('mission_frame')
    mission_altitude_m = LaunchConfiguration('mission_altitude_m')
    mission_acceptance_radius_m = LaunchConfiguration(
        'mission_acceptance_radius_m')
    enable_goal_gateway = LaunchConfiguration('enable_goal_gateway')
    rviz = LaunchConfiguration('rviz')
    enable_dynamic_tracker = LaunchConfiguration('enable_dynamic_tracker')
    target_port = LaunchConfiguration('target_port')
    target_baud = LaunchConfiguration('target_baud')
    target_input_via_mavlink = LaunchConfiguration('target_input_via_mavlink')
    mission_download_enabled = LaunchConfiguration('mission_download_enabled')
    path_output_port = LaunchConfiguration('path_output_port')
    path_output_baud = LaunchConfiguration('path_output_baud')

    lidar_frame = LaunchConfiguration('lidar_frame')
    imu_frame = LaunchConfiguration('imu_frame')
    gps_frame = LaunchConfiguration('gps_frame')
    base_frame = 'base_link'
    # The planar navigation pose and the deck share an origin. Only the
    # deck tilts. The non-MAVROS bench has no FCU tilt broadcaster.
    mount_frame = select_source('base_hull', base_frame)
    stabilized_tf = _static_tf(
        'base_to_stabilized', base_frame, 'base_stabilized',
        '0', '0', '0', '0', '0', '0', condition=IfCondition(mavros_enabled))

    # Boat-centred XY, X forward/Y left/Z up. Z=0 remains at L1 IMU height
    # for the planar LIO/EKF chain. The separate boat_bottom frame records the
    # operator's 0.86 m LiDAR height without claiming a waterline measurement.
    lidar_tf = [_static_tf(
        'base_to_unilidar_lidar', mount_frame, lidar_frame,
        LaunchConfiguration('lidar_x'), LaunchConfiguration('lidar_y'),
        LaunchConfiguration('lidar_z'), LaunchConfiguration('lidar_roll'),
        LaunchConfiguration('lidar_pitch'), LaunchConfiguration('lidar_yaw'))]
    imu_tf = [_static_tf(
        'base_to_unilidar_imu', mount_frame, imu_frame,
        LaunchConfiguration('imu_x'), LaunchConfiguration('imu_y'),
        LaunchConfiguration('imu_z'), LaunchConfiguration('imu_roll'),
        LaunchConfiguration('imu_pitch'), LaunchConfiguration('imu_yaw'))]
    gps_tf = [_static_tf(
        'base_to_gps', mount_frame, gps_frame,
        LaunchConfiguration('gps_x'), LaunchConfiguration('gps_y'),
        LaunchConfiguration('gps_z'), LaunchConfiguration('gps_roll'),
        LaunchConfiguration('gps_pitch'), LaunchConfiguration('gps_yaw'))]
    camera_xyz = np.asarray(mounting['camera']['xyz_m']) - base_origin
    camera_tf = _static_tf(
        'base_to_camera', mount_frame, mounting['camera']['frame'],
        *[str(float(v)) for v in camera_xyz],
        *[str(math.radians(v)) for v in mounting['camera']['rpy_deg']],
        condition=IfCondition(LaunchConfiguration('publish_mount_reference_tf')))
    bottom_tf = _static_tf(
        'base_to_boat_bottom', mount_frame, 'boat_bottom',
        '0.0', '0.0', str(-base_height), '0.0', '0.0', '0.0',
        condition=IfCondition(LaunchConfiguration('publish_mount_reference_tf')))

    lidar_node = Node(
        package='unitree_lidar_ros2',
        executable='unitree_lidar_ros2_node',
        name='unitree_lidar_ros2_node',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'port': lidar_port,
            'initialize_working_mode': ParameterValue(
                LaunchConfiguration('initialize_lidar_working_mode'), value_type=bool),
            'rotate_yaw_bias': 0.0,
            'range_scale': 0.001,
            'range_bias': 0.0,
            'range_max': 50.0,
            'range_min': 0.0,
            'cloud_frame': lidar_frame,
            'cloud_topic': '/unilidar/cloud',
            'cloud_scan_num': 18,
            'imu_frame': imu_frame,
            'imu_topic': '/unilidar/imu',
        }],
    )

    mapping_share = get_package_share_directory('point_lio')
    # Point-LIO publishes /cloud_registered_body in its IMU axes (frame "body").
    # Never interpret the drifting /cloud_registered world as FCU coordinates.
    body_tf = _static_tf(
        'base_to_lio_body_alias', imu_frame, 'body',
        '0', '0', '0', '0', '0', '0', condition=IfCondition(mavros_enabled))
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            mapping_share, 'launch', 'mapping_unilidar_l1.launch.py')),
        launch_arguments={
            'rviz': 'false',
            'lio_world_frame': select_source('lio_init', 'camera_init'),
            'publish_body_cloud': select_source('true', 'false'),
            'tracking_guard_enabled': LaunchConfiguration('tracking_guard_enabled'),
        }.items(),
    )

    boat_mapper = Node(
        package='my_mapping_launcher', executable='boat_mapper', name='boat_mapper',
        output='screen', condition=IfCondition(mavros_enabled),
        parameters=[os.path.join(get_package_share_directory('my_mapping_launcher'),
                                 'config', 'boat_mapper.yaml'),
                    {'lidar_frame': lidar_frame}])
    gps_share = get_package_share_directory('my_gps_driver')

    # ── GPS source select ────────────────────────────────────────────────
    # gps_protocol=mavros (default): MAVROS owns the FC UART. fcu_localization
    #   publishes the boat-centred /gps/fix. The adapter handles missions,
    #   GPS1 status, /gps/antenna_fix and the diagnostic /gps/heading.
    # gps_protocol=mavlink: the legacy hand-rolled MAVLink bridge, kept as a
    #   fallback for bench work when MAVROS is not running.
    mavlink_enabled = PythonExpression(["'", gps_protocol, "' == 'mavlink'"])
    gps = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            gps_share, 'launch', 'gps_driver.launch.py')),
        launch_arguments={
            'port': gps_port,
            'baud': gps_baud,
            'frame_id': gps_frame,
        }.items(),
        condition=IfCondition(PythonExpression(
            ["'", gps_protocol, "' == 'nmea'"])),
    )

    mavros_adapter = Node(
        package='usv_navigation',
        executable='mavros_adapter',
        name='mavros_adapter',
        output='screen',
        condition=IfCondition(mavros_enabled),
        parameters=[{
            'gps_raw_topic': '/mavros/gpsstatus/gps1/raw',
            'mission_topic': '/mavros/mission/waypoints',
            'fix_topic': '/gps/antenna_fix',
            'heading_topic': '/gps/heading',
            'heading_source_topic': '/gps/heading_source',
            'gps_status_topic': '/gps/status',
            'route_topic': '/target/geopath',
            'frame_id': gps_frame,
            'heading_offset_deg': ParameterValue(
                heading_offset_deg, value_type=float),
            'publish_mission_route': ParameterValue(
                mission_download_enabled, value_type=bool),
        }],
    )

    mavlink_config = os.path.join(
        get_package_share_directory('usv_navigation'), 'config',
        'mavlink_rtk_real.yaml')
    mavlink_rtk = Node(
        package='usv_navigation',
        executable='mavlink_rtk_bridge',
        name='mavlink_rtk_bridge',
        output='screen',
        condition=IfCondition(mavlink_enabled),
        parameters=[mavlink_config, {
            'port': gps_port,
            'baud': ParameterValue(gps_baud, value_type=int),
            'request_stream': ParameterValue(request_stream, value_type=bool),
            'heading_offset_deg': ParameterValue(
                heading_offset_deg, value_type=float),
            'heading_fallback_timeout_s': ParameterValue(
                heading_fallback_timeout_s, value_type=float),
            # The upload is left exactly as requested: with the one-shot
            # download the two compose, and the node holds the first upload
            # back until the operator's mission has been read.
            'mission_upload_enabled': ParameterValue(
                mission_upload_enabled, value_type=bool),
            'mission_path_topic': mission_path_topic,
            'mission_frame': ParameterValue(
                mission_frame, value_type=int),
            'mission_altitude_m': ParameterValue(
                mission_altitude_m, value_type=float),
            'mission_acceptance_radius_m': ParameterValue(
                mission_acceptance_radius_m, value_type=float),
            # Accept targets the FC pushes over this same UART. The serial
            # target reader below is disabled in that mode so only one node
            # produces /target/fix.
            'target_input_enabled': ParameterValue(
                target_input_via_mavlink, value_type=bool),
            # Mission read comes first, then the boat owns the FC mission.
            # mission_download_once makes these compose (the node indexes the
            # download before the first upload); continuous polling plus
            # upload would be a self-loop, so that is enforced as an error.
            'mission_download_enabled': ParameterValue(
                mission_download_enabled, value_type=bool),
        }],
    )

    cloud_filter_share = get_package_share_directory('usv_cloud_filter')
    cloud_filter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            cloud_filter_share, 'launch', 'cloud_filter.launch.py')),
        launch_arguments={
            'params_file': LaunchConfiguration('cloud_filter_params_file'),
            'body_cloud': select_source('true', 'false'),
            'independent_scans': select_source('true', 'false'),
        }.items(),
    )

    localization_share = get_package_share_directory('usv_localization')

    fcu_localization = Node(
        package='usv_navigation', executable='fcu_localization',
        name='fcu_localization', output='screen', condition=IfCondition(mavros_enabled))

    # Only the legacy EKF needs finite variances and throttling for LIO.
    # GPS fixes retain the covariance supplied by their own driver.
    covariance_injector = Node(
        condition=UnlessCondition(mavros_enabled),
        package='usv_localization',
        executable='covariance_injector',
        name='covariance_injector',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'odom_input_topic': '/aft_mapped_to_init',
            'odom_output_topic': '/aft_mapped_to_init/cov',
            'gps_input_topic': '',
            'gps_output_topic': '',
            'linear_velocity_in_world_frame': True,
            'odom_output_child_frame': base_frame,
            'transform_to_base': True,
            **{'imu_mount_' + axis: ParameterValue(
                LaunchConfiguration('imu_' + axis), value_type=float)
                for axis in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')},
            # MUST stay 0 on the real boat: this parameter exists to undo the
            # WAM-V's spawned-at-yaw=1.0 rad offset in VRX.  Non-zero here would
            # rotate every fused pose and silently destroy the heading.
            'spawn_yaw_offset': 0.0,
        }],
    )

    navsat = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            localization_share, 'launch', 'navsat_only.launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'gps_topic': '/gps/fix',
            'imu_topic': select_source('/mavros/imu/data', '/unilidar/imu'),
            'navsat_imu_topic': select_source('/mavros/imu/data', '/gps/heading_imu'),
            'use_rtk_heading': select_source('false', 'true'),
            'heading_topic': '/gps/heading',
            'heading_timeout_s': '2.5',
            'heading_body_frame': base_frame,
            'use_odometry_yaw': select_source('true', 'false'),
            'odometry_topic': select_source('/odometry/filtered', '/aft_mapped_to_init/cov'),
        }.items(),
    )

    # The legacy EKF initially uses LIO motion, then adds GPS and local-frame RTK yaw
    # after navsat establishes the UTM datum.
    ekf_fusion = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            localization_share, 'launch', 'ekf_fusion.launch.py')),
        condition=UnlessCondition(mavros_enabled),
        launch_arguments={
            'use_sim_time': 'false',
            'publish_tf': 'true',
        }.items(),
    )

    navigation_share = get_package_share_directory('usv_navigation')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            navigation_share, 'launch', 'navigation.launch.py')),
        condition=UnlessCondition(LaunchConfiguration('use_mppi')),
        launch_arguments={
            'use_sim_time': 'false',
            'params_file': LaunchConfiguration('nav2_params_file'),
            'dynamic_tracker_params_file': os.path.join(
                navigation_share, 'config', 'dynamic_obstacle_tracker_real.yaml'),
            'goal_guard_params_file': os.path.join(
                navigation_share, 'config', 'goal_guard_real.yaml'),
            'enable_dynamic_tracker': enable_dynamic_tracker,
            'enable_goal_gateway': enable_goal_gateway,
            # The path-only planner owns RViz /goal_pose -> MPC. Do not also
            # trigger BT Navigator's implicit NavigateToPose subscription.
            'nav2_goal_pose_topic': '/nav2/ui_goal_pose',
        }.items(),
    )

    # MPPI uses the same rolling planner and real sensor calibration.
    mppi_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            navigation_share, 'launch', 'mppi_navigation.launch.py')),
        condition=IfCondition(LaunchConfiguration('use_mppi')),
        launch_arguments={
            'params_file': LaunchConfiguration('nav2_params_file'),
            'filter_config': LaunchConfiguration('cloud_filter_params_file'),
            'dynamic_tracker_params_file': os.path.join(
                navigation_share, 'config', 'dynamic_obstacle_tracker_real.yaml'),
            'require_lio_tracking': select_source('false', 'true'),
            'json_missions': LaunchConfiguration('json_missions'),
            'enable_dynamic_tracker': enable_dynamic_tracker,
        }.items(),
    )

    # Both controllers receive only validated local plans in camera_init.
    # The paired speed profile is consumed by the legacy controller only.
    reference_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            navigation_share, 'launch', 'mpc_integration.launch.py')),
        launch_arguments={
            'expected_frame': 'camera_init',
            'publish_profile': PythonExpression([
                "'false' if '", LaunchConfiguration('use_mppi'), "' == 'true' else 'true'"]),
            'cruise_speed_mps': '1.0',
            'require_obstacle_cloud': select_source('true', 'false'),
            'json_missions': LaunchConfiguration('json_missions'),
        }.items(),
    )

    geodetic_share = get_package_share_directory('usv_navigation')
    mpc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('usv_bringup'), 'launch', 'real.launch.py'])),
        condition=IfCondition(PythonExpression([
            "'", gps_protocol, "' == 'mavros' and '",
            LaunchConfiguration('start_mpc'), "' == 'true' and '",
            LaunchConfiguration('use_mppi'), "' == 'false'"])),
        launch_arguments={
            'external_planner': 'true',
            'require_lio_tracking': 'false',
            'mavros_odom_topic': '/odometry/filtered',
            'mavros_imu_topic': '/mavros/imu/data',
            'path_frame': 'camera_init',
            'fcu_url': LaunchConfiguration('fcu_url'),
            'use_ntrip': LaunchConfiguration('use_ntrip'),
            'telemetry': 'false',
        }.items(),
    )
    geodetic_io = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            geodetic_share, 'launch', 'geodetic_io.launch.py')),
        launch_arguments={
            'target_port': target_port,
            'target_baud': target_baud,
            # 两个开关作用在不同话题上，不能一刀切：
            # 目标输入的三个开关，作用在不同话题上，不能一刀切：
            #   target_input_via_mavlink → 桥发 /target/fix，与串口的【单点】冲突
            #                              → 整个串口节点必须停
            #   mission_download_enabled → 桥发 /target/geopath（飞控任务），
            #                              与串口的【航线】输出冲突
            #
            # 为什么模式 B 下【连单点也一起关】：
            #   串口单点走 /target/fix → target_to_goal → /goal_pose，和飞控任务
            #   的 /target/geopath → target_waypoints_to_goals → /goal_poses
            #   最终都进规划器的同一个 _accept_route()。两条输入同时活跃时会互相
            #   覆盖（后到的赢），表现为航线与单点反复横跳。而且串口没有插线时会
            #   持续报"打不开设备"。所以默认在模式 B 下整体停掉。
            #   需要临时用串口单点调试时，显式加 target_serial_enabled:=true。
            # （条件表达式形式：裸比较会渲染成 't'/'f'，IfCondition 不接受）
            'target_serial_enabled': PythonExpression([
                "'true' if '", target_input_via_mavlink,
                "' != 'true' and '", mission_download_enabled,
                "' != 'true' else 'false'"]),
            'route_output_enabled': PythonExpression([
                "'true' if '", target_input_via_mavlink,
                "' != 'true' and '", mission_download_enabled,
                "' != 'true' else 'false'"]),
            'path_output_port': path_output_port,
            'path_output_baud': path_output_baud,
            'geo_path_topic': mission_path_topic,
            'shore_map': LaunchConfiguration('shore_map'),
            'goal_source': LaunchConfiguration('goal_source'),
            'json_missions': LaunchConfiguration('json_missions'),
            'execution_status_topic': LaunchConfiguration('execution_status_topic'),
            'require_lio_tracking': select_source(
                'false', LaunchConfiguration('tracking_guard_enabled')),
        }.items(),
    )

    # The supervisor already checks the serial ports before opening them.
    diagnostics_node = Node(
        package='usv_navigation',
        executable='system_diagnostics',
        name='system_diagnostics',
        output='screen',
        parameters=[{
            'publish_period_s': 2.0,
            'check_device_in_use': False,
            'gps_device': gps_port,
            'lidar_device': LaunchConfiguration('lidar_port'),
            'gps_protocol': gps_protocol,
            'use_mppi': ParameterValue(LaunchConfiguration('use_mppi'), value_type=bool),
            'json_missions': ParameterValue(LaunchConfiguration('json_missions'), value_type=bool),
            'enable_dynamic_tracker': ParameterValue(enable_dynamic_tracker, value_type=bool),
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='real_boat_rviz',
        output='screen',
        arguments=['-d', os.path.join(
            navigation_share, 'config', 'nav_view.rviz')],
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(rviz),
    )

    args = [
        DeclareLaunchArgument('goal_source', default_value='combined'),
        DeclareLaunchArgument('json_missions', default_value='false'),
        DeclareLaunchArgument('use_mppi', default_value='false'),
        DeclareLaunchArgument('execution_status_topic', default_value='/mpc/status'),
        DeclareLaunchArgument(
            'cloud_filter_params_file',
            default_value=os.path.join(
                cloud_filter_share, 'config', 'cloud_filter_params_real.yaml'),
            description='Cloud filter parameters; defaults to real-boat configuration'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(navigation_share, 'config', 'nav2_params_real.yaml'),
            description='Nav2 parameters; bench tests can use a separate map resolution'),
        DeclareLaunchArgument(
            'lidar_port', default_value='/dev/ttyUSB0',
            description='Unitree L1 serial device'),
        DeclareLaunchArgument(
            'initialize_lidar_working_mode', default_value='true',
            description='Switch L1 standby/normal at startup; false keeps a spinning L1 running'),
        DeclareLaunchArgument(
            'gps_protocol', default_value='mavros',
            description=(
                'GPS transport: mavros (FCU odometry, attitude and global fix '
                'with GPS1 quality checks), mavlink (legacy '
                'hand-rolled bridge, bench use), or nmea (NMEA driver)')),
        DeclareLaunchArgument(
            'start_mpc', default_value='true',
            description='Start MAVROS and MPC in external-Nav2 mode; false if already running'),
        DeclareLaunchArgument(
            'fcu_url', default_value='/dev/ttyTHS1:921600',
            description='MAVROS flight-controller connection'),
        DeclareLaunchArgument(
            'use_ntrip', default_value='false',
            description='Enable CORS correction injection when NTRIP credentials are configured'),
        DeclareLaunchArgument(
            'gps_port', default_value='/dev/ttyTHS1',
            description='Jetson GPIO UART connected to flight-controller MAVLink'),
        DeclareLaunchArgument(
            'gps_baud', default_value='115200',
            description='MAVLink UART baud rate (use NMEA baud only in nmea mode)'),
        DeclareLaunchArgument(
            'request_stream', default_value='false',
            description='Request GPS/heading MAVLink message intervals'),
        DeclareLaunchArgument(
            'heading_offset_deg', default_value='0.0',
            description='GPS baseline correction in degrees, diagnostic only in MAVROS mode'),
        DeclareLaunchArgument(
            'heading_fallback_timeout_s', default_value='2.0',
            description='Allow fallback heading only after RTK yaw is stale'),
        DeclareLaunchArgument(
            'mission_upload_enabled', default_value='true',
            description=(
                'Legacy gps_protocol=mavlink only: upload /plan_geodetic to FC. '
                'MAVROS/MPC mode uses /path/reference instead')),
        DeclareLaunchArgument(
            'mission_download_enabled', default_value='true',
            description=(
                'Read the FC mission as the Nav2 target route. MAVROS mode '
                'polls without uploading; legacy MAVLink mode reads once '
                'before enabling mission upload')),
        DeclareLaunchArgument(
            'mission_path_topic', default_value='/plan_geodetic',
            description='GeoPath topic consumed by the MAVLink mission uploader'),
        DeclareLaunchArgument(
            'mission_frame', default_value='3',
            description=(
                'MAVLink mission frame: 3=GLOBAL_RELATIVE_ALT, '
                '6=GLOBAL_RELATIVE_ALT_INT')),
        DeclareLaunchArgument(
            'mission_altitude_m', default_value='0.0',
            description='Mission altitude in metres (relative if frame 3/6)'),
        DeclareLaunchArgument(
            'mission_acceptance_radius_m', default_value='1.0',
            description='Mission waypoint acceptance radius in metres'),
        DeclareLaunchArgument(
            'enable_goal_gateway', default_value='false',
            description=(
                'Start NavigateToPose gateway; keep false for path-only output')),
        DeclareLaunchArgument(
            'target_port', default_value='/dev/ttyUSB2',
            description=(
                'OPTIONAL serial port for the older text target protocol. '
                'Not needed in the default configuration: with '
                'mission_download_enabled (default true) targets come from the '
                'flight-controller mission over /dev/ttyTHS1, and the serial '
                'reader is not started at all, so this device need not exist')),
        DeclareLaunchArgument(
            'target_input_via_mavlink', default_value='false',
            description=(
                'Accept targets pushed by the FC over the MAVLink UART '
                '(POSITION_TARGET_GLOBAL_INT) instead of the target_port '
                'serial text protocol; the FC UART replaces /dev/ttyUSB2')),
        DeclareLaunchArgument(
            'target_baud', default_value='115200',
            description='Target waypoint serial baud rate'),
        DeclareLaunchArgument(
            'path_output_port', default_value='',
            description='Optional serial port for JSON geodetic path output'),
        DeclareLaunchArgument(
            'path_output_baud', default_value='115200',
            description='Serial baud for geodetic path output'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz2'),
        DeclareLaunchArgument(
            'enable_dynamic_tracker', default_value='true',
            description='Enable dynamic obstacle prediction'),
        DeclareLaunchArgument(
            'lidar_frame', default_value='unilidar_lidar',
            description='Unitree L1 point-cloud frame'),
        DeclareLaunchArgument(
            'imu_frame', default_value='unilidar_imu',
            description='Unitree L1 IMU frame'),
        DeclareLaunchArgument(
            'gps_frame', default_value='gps_link',
            description='RTK antenna frame'),
    ]

    args.append(DeclareLaunchArgument(
        'shore_map', default_value='',
        description='Optional WGS84 GeoJSON shorelines and exclusion polygons'))
    args.append(DeclareLaunchArgument(
        'tracking_guard_enabled', default_value='true',
        description='Use Point-LIO scan quality to select the mapping source'))
    args.append(DeclareLaunchArgument(
        'publish_mount_reference_tf', default_value='true',
        description='Publish measured boat_bottom and camera_link mounting TFs'))
    # Physical installation in sensor_mounting_real.yaml; the same IMU values
    # feed the odometry conversion above. GPS remains unmeasured by default.
    for prefix, label in (
            ('lidar', 'L1'), ('imu', 'L1 IMU'), ('gps', 'RTK antenna')):
        default_x, default_y, default_z, roll, pitch, yaw = map(
            str, mounting_defaults[prefix])
        args.extend([
            DeclareLaunchArgument(
                f'{prefix}_x', default_value=default_x,
                description=f'{label} x offset (m)'),
            DeclareLaunchArgument(
                f'{prefix}_y', default_value=default_y,
                description=f'{label} y offset (m)'),
            DeclareLaunchArgument(
                f'{prefix}_z', default_value=default_z,
                description=f'{label} z offset (m)'),
            DeclareLaunchArgument(
                f'{prefix}_roll', default_value=roll,
                description=f'{label} roll (rad)'),
            DeclareLaunchArgument(
                f'{prefix}_pitch', default_value=pitch,
                description=f'{label} pitch (rad)'),
            DeclareLaunchArgument(
                f'{prefix}_yaw', default_value=yaw,
                description=f'{label} yaw (rad)'),
        ])

    return LaunchDescription([
        *args,
        OpaqueFunction(function=_configure_shore),
        lidar_node,
        stabilized_tf,
        *lidar_tf,
        *imu_tf,
        body_tf,
        *gps_tf,
        camera_tf,
        bottom_tf,
        mpc,
        mavros_adapter,
        mavlink_rtk,
        gps,
        TimerAction(period=2.0, actions=[mapping]),
        TimerAction(period=2.5, actions=[fcu_localization, covariance_injector, boat_mapper]),
        TimerAction(period=3.0, actions=[cloud_filter]),
        TimerAction(period=4.0, actions=[navsat]),
        # The non-MAVROS bench EKF still needs the navsat datum.
        TimerAction(period=4.5, actions=[ekf_fusion]),
        TimerAction(period=5.0, actions=[navigation, mppi_navigation]),
        # 5.2s: /plan -> /path/reference.  Started after Nav2 (needs /plan) and
        # before geodetic_io, which is what actually triggers a plan.
        TimerAction(period=5.2, actions=[reference_bridge]),
        # 5.5s：等 Nav2 起来再启地理 I/O。geodetic_goal_planner 虽然会无限重试
        # 等 action server，但提前启动只会刷一屏 "waiting for Nav2 action server"。
        TimerAction(period=5.5, actions=[geodetic_io]),
        # 自检节点不依赖任何 ROS 话题（只读 /proc、/dev、TF），可以立即启动
        diagnostics_node,
        TimerAction(period=7.0, actions=[rviz_node]),
    ])
