from csv import writer
from io import StringIO
from pathlib import Path
from typing import List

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
import yaml


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items(),
    )


def load(path):
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def load_ntrip_parameters(ntrip_params_file, ntrip_version):
    overrides = {}
    if ntrip_version:
        overrides['ntrip_version'] = int(ntrip_version)
    if not ntrip_params_file:
        return [overrides] if overrides else []
    path = Path(ntrip_params_file).expanduser()
    if not path.is_file():
        raise ValueError(f'ntrip_params_file does not exist: {path}')
    raw = load(path)
    if not isinstance(raw, dict):
        raise ValueError(f'ntrip_params_file must contain a YAML mapping: {path}')
    if 'ntrip_rtcm_node' in raw or '/**' in raw:
        return [str(path), overrides] if overrides else [str(path)]
    if isinstance(raw.get('ntrip'), dict):
        params = dict(raw['ntrip'])
        params.update(overrides)
        return [params]
    raise ValueError(
        f'ntrip_params_file must define ntrip_rtcm_node.ros__parameters or ntrip mapping: {path}'
    )


def configure(context):
    share = Path(get_package_share_directory('usv_nav2_bringup'))
    config = share / 'config'

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    vehicle_file = arg('vehicle_params')
    params_file = arg('params_file')
    vehicle = load(vehicle_file)
    mavros_file = config / 'mavros_orin.yaml'
    mavros_config = load(mavros_file)
    mavros_transport = mavros_config['/mavros_node']['ros__parameters']
    denylist = mavros_config['/mavros']['ros__parameters']['plugin_denylist']
    contract = vehicle['mavros_contract']
    if denylist != contract['plugin_denylist'] or 'sys_time' not in denylist:
        raise ValueError('MAVROS must deny sys_time on the /mavros UAS node')
    pwm_contract = (contract['rc_pwm_min'], contract['rc_pwm_center'], contract['rc_pwm_max'])
    thruster = vehicle['thruster']
    rc_override = vehicle['rc_override']
    if pwm_contract != (1000, 1500, 2000):
        raise ValueError('MAVROS RC PWM contract must be 1000/1500/2000 us')
    if (thruster['pwm_min'], thruster['pwm_center'], thruster['pwm_max']) != pwm_contract:
        raise ValueError('thruster PWM range must match mavros_contract (1000/1500/2000 us)')
    if (rc_override['rc_pwm_min'], rc_override['rc_pwm_center'], rc_override['rc_pwm_max']) != pwm_contract:
        raise ValueError('rc_override PWM range must match mavros_contract (1000/1500/2000 us)')

    mode = arg('output_mode')
    input_mode = arg('thrust_input_mode')
    controller = arg('controller_id')
    direct_thrust = mode == 'mavros_rc_thrust' and input_mode == 'mppi_thrust'
    if direct_thrust and controller != 'FollowPath':
        raise ValueError('mppi_thrust requires controller_id:=FollowPath')
    if direct_thrust and arg('enable_lidar') == 'true':
        print('[警告] MPPI 直推模式绕过 /cmd_vel，碰撞监控无法直接限制推进器。', flush=True)
    profile = load(params_file) or {}
    base_nav2 = load(config / 'nav2_params_base.yaml')
    smoother = dict(base_nav2['velocity_smoother']['ros__parameters'])
    smoother.update(profile.get('velocity_smoother', {}).get('ros__parameters', {}))
    global_cm = dict(base_nav2['global_costmap']['global_costmap']['ros__parameters'])
    global_cm.update(
        profile.get('global_costmap', {}).get('global_costmap', {}).get('ros__parameters', {})
    )
    global_costmap_res = float(global_cm.get('resolution', 0.25))
    global_costmap_width = float(global_cm.get('width', 120))
    global_costmap_height = float(global_cm.get('height', 120))

    mapping_enabled = arg('enable_mapping') == 'true'
    shore_enabled = arg('enable_shore_map') == 'true'
    shore_map_path = arg('shore_map').strip()
    dynamic_tracker_enabled = arg('enable_dynamic_tracker') == 'true'
    if arg('enable_lidar') == 'true' or dynamic_tracker_enabled:
        from usv_navigation.waterline import height_band, WORLD_Z_GUARD
        mount = load(Path(get_package_share_directory('usv_description')) / 'config/lidar_mount.yaml')
        water_z, low_z, high_z = height_band(vehicle, mount)
        water = vehicle['waterline']
        reference = '已实测' if water['calibrated'] else '标称值，待实测校准'
        print(f"[避障] 船底至静水线 {water['height_above_bottom_m']:g} m（{reference}），"
              f"水面以上保留 {water['min_height_m']:g} 至 {water['max_height_m']:g} m，"
              f"base_stabilized 水线 Z={water_z:.5f} m，保留 Z=[{low_z:.5f}, {high_z:.5f}] m",
              flush=True)
    if shore_enabled:
        if not shore_map_path:
            raise ValueError('enable_shore_map:=true requires shore_map:=<geojson_path>')
        from usv_navigation.shore_geometry import load_chart
        load_chart(shore_map_path)
    kinematic = vehicle['kinematic_limits']
    safety = vehicle['safety']
    safety_keys = (
        'state_timeout_s', 'odom_timeout_s', 'cmd_timeout_s', 'geofence_center_x',
        'geofence_center_y', 'geofence_radius', 'max_speed_mps', 'low_battery_v',
        'critical_battery_v', 'battery_timeout_s', 'require_battery',
    )
    bridge = {
        **{key: safety[key] for key in safety_keys},
        'output_mode': mode,
        'allowed_fcu_modes': vehicle['mavros_contract']['output_modes'][mode]['allowed_fcu_modes'],
        'auto_arm': False,
        'auto_mode_switch': False,
        'failsafe_mode': 'report',
        'vx_min': max(kinematic['u_min'], smoother['min_velocity'][0]),
        'vx_max': min(kinematic['u_max'], smoother['max_velocity'][0]),
        'max_override_vx': min(kinematic['u_max'], safety['max_speed_mps']),
        'hold_timeout_s': 1.0,
        'wz_max': min(kinematic['r_max'], smoother['max_velocity'][2], -smoother['min_velocity'][2]),
    }
    propulsion = vehicle.get('propulsion_monitor', {})
    if propulsion:
        bridge['propulsion_monitor_enabled'] = bool(propulsion.get('enabled', True))
        bridge['propulsion_fault_triggers_failsafe'] = bool(
            propulsion.get('fault_triggers_failsafe', True)
        )
        for key, value in propulsion.items():
            if key not in ('enabled', 'fault_triggers_failsafe'):
                bridge[f'propulsion_{key}'] = value
    if mode == 'mavros_rc_thrust':
        bridge.update(vehicle['rc_override'])
        bridge.update({key: vehicle['thruster'][key]
                       for key in ('T_max_forward', 'T_max_reverse', 'dT_max')})
        bridge.update({key: vehicle['hydrodynamics'][key] for key in ('Xu', 'Xuu', 'Nr', 'Nrr')})
        bridge.update({'d_thruster': vehicle['vehicle']['d_thruster'], 'thrust_input_mode': input_mode})
    battery = arg('require_battery')
    if battery:
        bridge['require_battery'] = battery == 'true'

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
    mission_defaults = load(mission_file)['mission_adapter']['ros__parameters']
    mission = dict(mission_defaults)
    mission.update({
        'auto_pull': arg('auto_pull') == 'true',
        'mission_source': arg('mission_source'),
        'enable_ws_gateway': arg('enable_ws_gateway') == 'true',
        'ws_bind_address': arg('ws_bind_address'),
        'ws_port': int(arg('ws_port')),
        'enable_telemetry': arg('enable_telemetry') == 'true',
        'telemetry_rate_hz': float(arg('telemetry_rate_hz')),
        'min_speed_mps': vehicle['cruise_safe_limits']['v_min'],
        'max_override_speed_mps': min(
            float(mission_defaults.get('max_override_speed_mps', 2.8)),
            float(safety['max_speed_mps']),
        ),
        'geofence_center_x': safety['geofence_center_x'],
        'geofence_center_y': safety['geofence_center_y'],
        'geofence_radius': safety['geofence_radius'],
        'global_costmap_half_width_m': global_costmap_width / 2.0,
        'global_costmap_half_height_m': global_costmap_height / 2.0,
        'battery_low_v': safety['low_battery_v'],
        'battery_critical_v': safety['critical_battery_v'],
    })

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
            waterline_filtered=arg('enable_lidar'),
            enable_shore_map=arg('enable_shore_map'),
            enable_dynamic_tracker=arg('enable_dynamic_tracker'),
            mppi_motion_model='fossen_3dof' if direct_thrust else 'lag_diffdrive',
            mppi_backend=arg('mppi_backend'),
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
    masked_topic = None
    if arg('enable_lidar') == 'true':
        from usv_navigation.waterline import obstacle_memory_s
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
            driver = load(lidar_params_file)['unitree_lidar_node']['ros__parameters']
            mask_file = config / 'lidar_hull_mask.yaml'
            masked_topic = load(mask_file)['hull_mask_node']['ros__parameters']['output_topic']
            # Use the same static mount (including launch overrides) as the robot URDF.
            # Filter before IMU deskew, while hull returns are fixed in the sensor frame.
            mask_mount = {
                key: ParameterValue(
                    list(map(float, (arg(key) or mount[key]).split())), value_type=List[float])
                for key in ('lidar_xyz', 'lidar_rpy')
            }
            actions.append(Node(
                package='usv_perception', executable='hull_mask_node',
                name='hull_mask_node', output='screen',
                parameters=[str(mask_file), {
                    'input_topic': driver['cloud_topic'], 'sensor_frame': driver['cloud_frame'],
                    **mask_mount,
                }],
            ))
        actions.append(Node(
            package='usv_perception', executable='water_cloud_filter_node',
            name='water_cloud_filter_node', output='screen',
            parameters=[lidar_params_file, {
                'backend': arg('perception_backend'), 'z_min': low_z, 'z_max': high_z,
                'guard_memory_s': obstacle_memory_s(vehicle),
                **({'input_topic': masked_topic} if masked_topic else {}),
            }],
        ))
    if mapping_enabled:
        actions.append(include(
            'my_mapping_launcher', 'mapping.launch.py', use_sim_time='false',
            lidar_frame='lidar_link', imu_frame='lidar_imu_link',
            **({'raw_cloud_topic': masked_topic} if masked_topic else {}),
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
                    **({'raw_input_topic': masked_topic} if masked_topic else {}),
                    'motion_compensation': True,
                    'raw_z_min': low_z, 'raw_z_max': high_z,
                    'structure_z_min': low_z, 'structure_z_max': high_z,
                    'z_min': low_z, 'z_max': high_z,
                }],
            ),
            Node(
                package='usv_navigation', executable='dynamic_obstacle_tracker',
                name='dynamic_obstacle_tracker', output='screen',
                parameters=[str(tracker_cfg), {'base_frame': 'base_stabilized'}],
            ),
            Node(
                package='usv_navigation', executable='fresh_forecast',
                name='fresh_forecast', output='screen',
                parameters=[{
                    'world_frame': 'map',
                    'map_resolution': global_costmap_res,
                    # These points encode predicted XY cells, not target heights.
                    **WORLD_Z_GUARD,
                }],
            ),
        ])
    if arg('enable_ntrip') == 'true':
        ntrip_parameters = load_ntrip_parameters(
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
    if arg('enable_rviz') == 'true':
        # Keep both viewers under the same launch service as the boat. Neither
        # viewer owns the driver or requests shutdown when its window closes.
        views = [('rviz_nav2', 'real_usv.rviz')]
        if mapping_enabled:
            views.append(('rviz_point_lio', 'point_lio.rviz'))
        for name, filename in views:
            path = config / filename
            if not path.is_file():
                raise FileNotFoundError(path)
            actions.append(Node(
                package='rviz2', executable='rviz2', name=name,
                arguments=['-d', str(path)], output='screen',
                remappings=[('/lidar/points', masked_topic)]
                if name == 'rviz_nav2' and masked_topic else [],
            ))
    return actions


def generate_launch_description():
    config = Path(get_package_share_directory('usv_nav2_bringup')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_params', default_value=str(config / 'usv_vehicle_params.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(config / 'nav2_params_real_safe.yaml')),
        DeclareLaunchArgument('fcu_url', default_value=''),
        DeclareLaunchArgument('enable_lidar', default_value='true', choices=['false', 'true']),
        DeclareLaunchArgument('enable_mapping', default_value='false', choices=['false', 'true'],
                              description='Enable Point-LIO + boat_mapper 3D mapping sidecar'),
        DeclareLaunchArgument('enable_rviz', default_value='false', choices=['false', 'true'],
                              description='Open Nav2 and, when mapping, Point-LIO in separate RViz windows'),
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
        DeclareLaunchArgument('lidar_params_file', default_value=str(config / 'lidar_unitree_l1.yaml')),
        DeclareLaunchArgument('perception_backend', default_value='auto', choices=['auto', 'cuda', 'cpu']),
        DeclareLaunchArgument('lidar_xyz', default_value=''),
        DeclareLaunchArgument('lidar_rpy', default_value=''),
        DeclareLaunchArgument('output_mode', default_value='mavros_guided_vel',
                              choices=['mavros_guided_vel', 'mavros_rc_thrust']),
        DeclareLaunchArgument('thrust_input_mode', default_value='inverse_dynamics',
                              choices=['inverse_dynamics', 'mppi_thrust']),
        DeclareLaunchArgument('require_battery', default_value='', choices=['', 'false', 'true']),
        DeclareLaunchArgument('controller_id', default_value='FollowPath',
                              choices=['FollowPath', 'FollowPathSafe', 'FollowPathCPU']),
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
        DeclareLaunchArgument('enable_rosbag', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('rosbag_dir', default_value=''),
        DeclareLaunchArgument('rosbag_prefix', default_value='real_orin'),
        DeclareLaunchArgument('rosbag_name', default_value=''),
        DeclareLaunchArgument('rosbag_profile', default_value='full', choices=['full', 'light', 'all']),
        DeclareLaunchArgument('rosbag_storage', default_value='', choices=['', 'mcap', 'sqlite3'],
                              description='Empty uses rosbag_record.yaml (shipped default mcap)'),
        DeclareLaunchArgument('rosbag_preset', default_value='',
                              choices=['', 'zstd_fast', 'fastwrite', 'zstd_small', 'none'],
                              description='Empty uses rosbag_record.yaml (shipped default zstd_fast)'),
        DeclareLaunchArgument('rosbag_max_size_mb', default_value='',
                              description='Empty uses rosbag_record.yaml (shipped default 1024 MiB)'),
        DeclareLaunchArgument('rosbag_max_duration_s', default_value='',
                              description='Empty uses rosbag_record.yaml (shipped default 300 s)'),
        DeclareLaunchArgument('rosbag_min_free_gb', default_value='',
                              description='Empty uses rosbag_record.yaml (shipped default 2.0 GiB)'),
        DeclareLaunchArgument('rosbag_start_paused', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('rosbag_config_file', default_value=str(config / 'rosbag_record.yaml')),
        OpaqueFunction(function=configure),
    ])
