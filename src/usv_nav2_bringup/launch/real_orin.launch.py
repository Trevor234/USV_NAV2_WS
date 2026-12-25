from csv import writer
from io import StringIO
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    UnsetLaunchConfiguration,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from usv_nav2_bringup import contracts, param_builder, rosbag_args


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items(),
    )


def configure(context):
    share = Path(get_package_share_directory('usv_nav2_bringup'))
    config = share / 'config'

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    vehicle_file = arg('vehicle_params')
    params_file = arg('params_file')
    vehicle = param_builder.load_yaml(vehicle_file)
    mavros_file = config / 'hardware/mavros_orin.yaml'
    mavros_config = param_builder.load_yaml(mavros_file)
    mavros_transport = mavros_config['/mavros_node']['ros__parameters']

    mode = arg('output_mode')
    input_mode = arg('thrust_input_mode')
    controller = arg('controller_id')
    ppo_enabled = arg('ppo_enabled')
    gp_enabled = arg('gp_enabled')
    contracts.validate_real_orin_contracts(
        vehicle, mavros_config,
        output_mode=mode, thrust_input_mode=input_mode, controller_id=controller,
    )
    direct_thrust = mode == 'mavros_rc_thrust' and input_mode == 'mppi_thrust'

    mapping_enabled = arg('enable_mapping') == 'true'
    shore_enabled = arg('enable_shore_map') == 'true'
    shore_map_path = arg('shore_map').strip()
    dynamic_tracker_enabled = arg('enable_dynamic_tracker') == 'true'
    if shore_enabled:
        if not shore_map_path:
            raise ValueError('enable_shore_map:=true requires shore_map:=<geojson_path>')
        from usv_navigation.shore_geometry import load_chart
        load_chart(shore_map_path)

    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        params_file,
        sim_time=False,
        collision_monitor=arg('enable_lidar') == 'true',
        enable_shore_map=shore_enabled,
        enable_dynamic_tracker=dynamic_tracker_enabled,
        mppi_motion_model='fossen_3dof' if direct_thrust else 'lag_diffdrive',
        mppi_backend=arg('mppi_backend'),
        nmpc_ppo_enabled=ppo_enabled,
        nmpc_gp_enabled=gp_enabled,
    )
    global_cm = merged_nav2['global_costmap']['global_costmap']['ros__parameters']
    global_costmap_res = float(global_cm.get('resolution', 0.25))

    bridge = param_builder.build_fcu_bridge_params(
        vehicle,
        merged_nav2,
        output_mode=mode,
        thrust_input_mode=input_mode,
        require_battery_arg=arg('require_battery'),
    )

    description_args = {'use_sim_time': 'false', 'vehicle_params': vehicle_file}
    description_defaults = []
    for name in ('lidar_xyz', 'lidar_rpy'):
        value = arg(name)
        if value:
            description_args[name] = value
        else:
            # The included launch inherits configurations, including empty values.
            description_defaults.append(UnsetLaunchConfiguration(name))

    mission_file = config / 'mission_params.yaml'
    mission_defaults = param_builder.load_yaml(mission_file)['mission_adapter']['ros__parameters']
    mission = param_builder.build_mission_adapter_params(
        vehicle,
        mission_defaults,
        merged_nav2,
        auto_pull=arg('auto_pull') == 'true',
        mission_source=arg('mission_source'),
        enable_ws_gateway=arg('enable_ws_gateway') == 'true',
        ws_bind_address=arg('ws_bind_address'),
        ws_port=int(arg('ws_port')),
        enable_telemetry=arg('enable_telemetry') == 'true',
        telemetry_rate_hz=float(arg('telemetry_rate_hz')),
        lidar_enabled=arg('enable_lidar') == 'true',
        controller_id=controller,
    )

    actions = [
        # Keep the internal ROS node names used in mavros_orin.yaml.
        # MAVROS GCS UDP bridge is disabled; remote telemetry is served over 5G WebSocket.
        Node(
            package='mavros', executable='mavros_node', output='screen',
            parameters=[str(mavros_file), {
                'fcu_url': arg('fcu_url') or mavros_transport['fcu_url'],
                'gcs_url': '',
            }],
        ),
        GroupAction([
            *description_defaults,
            include('usv_description', 'description.launch.py', **description_args),
        ]),
        Node(
            package='usv_localization', executable='odom_tf_bridge_node', output='screen',
            parameters=[{
                'input_odom_topic': '/mavros/local_position/odom',
                'publish_mapping_odom': True,
                'publish_imu_stabilized_tf': True,
                'publish_gated_gps_fix': shore_enabled,
                'request_local_position_rate_hz': float(arg('local_position_rate_hz')),
                'bridge_ekf_status_report': True,
                'request_ekf_status_rate_hz': 2.0,
                'enable_gnss_quality_warnings': True,
            }],
        ),
        include(
            'usv_nav2_bringup', 'nav2_stack.launch.py', use_sim_time='false',
            vehicle_params=vehicle_file, params_file=params_file, controller_id=controller,
            planner_id=arg('planner_id'), enable_collision_monitor=arg('enable_lidar'),
            enable_shore_map=arg('enable_shore_map'),
            enable_dynamic_tracker=arg('enable_dynamic_tracker'),
            mppi_motion_model='fossen_3dof' if direct_thrust else 'lag_diffdrive',
            mppi_backend=arg('mppi_backend'),
            ppo_enabled=ppo_enabled,
            gp_enabled=gp_enabled,
        ),
        Node(
            package='usv_fcu_bridge', executable='fcu_bridge_node', output='screen',
            parameters=[bridge],
        ),
        Node(
            package='usv_mission_adapter', executable='mission_adapter_node', output='screen',
            parameters=[mission],
        ),
    ]
    if arg('enable_lidar') == 'true':
        lidar_params_file = arg('lidar_params_file')
        if arg('lidar_source') == 'unitree_l1':
            driver_overrides = {
                'transport': arg('lidar_transport'),
                'initialize_working_mode': arg('initialize_lidar_working_mode') == 'true',
            }
            port = arg('lidar_port')
            if port:
                driver_overrides['port'] = ParameterValue(port, value_type=str)
            actions.append(Node(
                package='usv_perception', executable='unitree_lidar_node',
                name='unitree_lidar_node', output='screen',
                parameters=[lidar_params_file, driver_overrides],
            ))
        actions.append(Node(
            package='usv_perception', executable='water_cloud_filter_node',
            name='water_cloud_filter_node', output='screen',
            parameters=[lidar_params_file, {'backend': arg('perception_backend')}],
        ))
    if mapping_enabled:
        actions.append(include(
            'my_mapping_launcher', 'mapping.launch.py', use_sim_time='false',
            lidar_frame='lidar_link', imu_frame='lidar_imu_link',
        ))
    if shore_enabled:
        actions.append(include(
            'usv_localization', 'navsat_only.launch.py', use_sim_time='false',
            gps_topic='/gps/fix', imu_topic='/mavros/imu/data',
            navsat_imu_topic='/mavros/imu/data', use_rtk_heading='false',
            use_odometry_yaw='true', odometry_topic='/odometry/fcu_3d', world_frame='map',
        ))
        actions.append(Node(
            package='usv_navigation', executable='shore_map_node',
            name='shore_map_node', output='screen',
            parameters=[{
                'shore_map': shore_map_path,
                'global_frame': 'map',
                'resolution': global_costmap_res,
                'gps_topic': '/gps/fix',
                'costmap_topic': '/global_costmap/costmap',
            }],
        ))
    if dynamic_tracker_enabled:
        cloud_filter_cfg = (
            Path(get_package_share_directory('usv_cloud_filter'))
            / 'config/cloud_filter_params_real.yaml'
        )
        tracker_cfg = (
            Path(get_package_share_directory('usv_navigation'))
            / 'config/dynamic_obstacle_tracker_real.yaml'
        )
        actions.extend([
            Node(
                package='usv_cloud_filter', executable='obstacle_filter',
                name='obstacle_filter', output='screen',
                parameters=[str(cloud_filter_cfg), {
                    'independent_scans': True,
                    'motion_compensation': True,
                }],
            ),
            Node(
                package='usv_navigation', executable='dynamic_obstacle_tracker',
                name='dynamic_obstacle_tracker', output='screen',
                parameters=[str(tracker_cfg)],
            ),
            Node(
                package='usv_navigation', executable='fresh_forecast',
                name='fresh_forecast', output='screen',
                parameters=[{
                    'world_frame': 'map',
                    'map_resolution': global_costmap_res,
                }],
            ),
        ])
    if arg('enable_ntrip') == 'true':
        ntrip_parameters = contracts.load_ntrip_parameters(
            arg('ntrip_params_file'), arg('ntrip_version'),
        )
        actions.append(Node(
            package='usv_fcu_bridge', executable='ntrip_rtcm_node',
            name='ntrip_rtcm_node', output='screen',
            parameters=ntrip_parameters,
        ))
    if arg('enable_rosbag') == 'true':
        metadata = {
            'launch_profile': arg('rosbag_prefix'),
            'output_mode': mode,
            'thrust_input_mode': input_mode,
            'enable_lidar': arg('enable_lidar'),
            'lidar_source': arg('lidar_source'),
            'enable_mapping': arg('enable_mapping'),
            'enable_shore_map': arg('enable_shore_map'),
            'enable_dynamic_tracker': arg('enable_dynamic_tracker'),
            'enable_ntrip': arg('enable_ntrip'),
            'controller_id': controller,
            'planner_id': arg('planner_id'),
            'mppi_backend': arg('mppi_backend'),
            'perception_backend': arg('perception_backend'),
        }
        metadata_csv = StringIO()
        writer(metadata_csv).writerow(f'{key}={value}' for key, value in metadata.items())
        actions.append(include(
            'usv_nav2_bringup', 'rosbag_record.launch.py', use_sim_time='false',
            rosbag_dir=arg('rosbag_dir'), rosbag_prefix=arg('rosbag_prefix'),
            rosbag_name=arg('rosbag_name'), rosbag_profile=arg('rosbag_profile'),
            rosbag_storage=arg('rosbag_storage'), rosbag_preset=arg('rosbag_preset'),
            rosbag_max_size_mb=arg('rosbag_max_size_mb'),
            rosbag_max_duration_s=arg('rosbag_max_duration_s'),
            rosbag_min_free_gb=arg('rosbag_min_free_gb'),
            rosbag_start_paused=arg('rosbag_start_paused'),
            rosbag_config_file=arg('rosbag_config_file'),
            rosbag_custom_data=metadata_csv.getvalue().rstrip('\r\n'),
        ))
    return actions


def generate_launch_description():
    config = Path(get_package_share_directory('usv_nav2_bringup')) / 'config'
    rosbag_arguments = rosbag_args.declare_rosbag_arguments(
        str(config / 'rosbag_record.yaml'),
        'real_orin',
    )
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_params', default_value=str(config / 'usv_vehicle_params.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(config / 'nav2/profiles/real_safe.yaml')),
        DeclareLaunchArgument('fcu_url', default_value=''),
        DeclareLaunchArgument('enable_lidar', default_value='true', choices=['false', 'true']),
        DeclareLaunchArgument('enable_mapping', default_value='false', choices=['false', 'true'],
                              description='Enable Point-LIO + boat_mapper 3D mapping sidecar'),
        DeclareLaunchArgument('enable_shore_map', default_value='false', choices=['false', 'true'],
                              description='Enable static WGS84 GeoJSON shoreline/exclusion layer'),
        DeclareLaunchArgument('shore_map', default_value='',
                              description='WGS84 GeoJSON file path when enable_shore_map:=true'),
        DeclareLaunchArgument('enable_dynamic_tracker', default_value='false',
                              choices=['false', 'true'],
                              description='Enable obstacle_filter + dynamic_obstacle_tracker + fresh_forecast'),
        DeclareLaunchArgument('lidar_source', default_value='unitree_l1',
                              choices=['unitree_l1', 'external']),
        DeclareLaunchArgument('lidar_transport', default_value='serial', choices=['serial', 'udp']),
        DeclareLaunchArgument('lidar_port', default_value=''),
        DeclareLaunchArgument('initialize_lidar_working_mode', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('lidar_params_file', default_value=str(config / 'hardware/lidar_unitree_l1.yaml')),
        DeclareLaunchArgument('perception_backend', default_value='auto', choices=['auto', 'cuda', 'cpu']),
        DeclareLaunchArgument('lidar_xyz', default_value=''),
        DeclareLaunchArgument('lidar_rpy', default_value=''),
        DeclareLaunchArgument('output_mode', default_value='mavros_guided_vel',
                              choices=['mavros_guided_vel', 'mavros_rc_thrust']),
        DeclareLaunchArgument('thrust_input_mode', default_value='inverse_dynamics',
                              choices=['inverse_dynamics', 'mppi_thrust']),
        DeclareLaunchArgument('require_battery', default_value='', choices=['', 'false', 'true']),
        DeclareLaunchArgument('controller_id', default_value='FollowPath',
                              choices=['FollowPath', 'FollowPathSafe', 'FollowPathCPU',
                                       'nmpc_controller']),
        DeclareLaunchArgument('ppo_enabled', default_value='',
                              choices=['', 'true', 'false']),
        DeclareLaunchArgument('gp_enabled', default_value='',
                              choices=['', 'true', 'false']),
        DeclareLaunchArgument('planner_id', default_value='HybridAStar',
                              choices=['HybridAStar', 'GridAStar2D']),
        DeclareLaunchArgument('mppi_backend', default_value='auto', choices=['auto', 'cuda', 'cpu']),
        DeclareLaunchArgument('local_position_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('auto_pull', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('mission_source', default_value='both',
                              choices=['both', 'json', 'mavros']),
        DeclareLaunchArgument('enable_ws_gateway', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('ws_bind_address', default_value='0.0.0.0'),
        DeclareLaunchArgument('ws_port', default_value='8765'),
        DeclareLaunchArgument('enable_telemetry', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('telemetry_rate_hz', default_value='5.0'),
        DeclareLaunchArgument('enable_ntrip', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('ntrip_params_file', default_value='',
                              description='External NTRIP YAML path; empty uses USV_NTRIP_* env vars'),
        DeclareLaunchArgument('ntrip_version', default_value='', choices=['', '1', '2'],
                              description='Optional NTRIP protocol version override (1 or 2)'),
        *rosbag_arguments,
        OpaqueFunction(function=configure),
    ])
