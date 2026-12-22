"""One-command real-USV launch profile tailored to current onboard peripherals.

Hardware profile (Jetson Orin Nano Super, Ubuntu 24.04, ROS 2 Jazzy, Nav2 1.3.14):
- FCU: AET-H743-AIR-PRO running ArduRover 4.7.3 (DShot300 + BDShot EDT) on /dev/usv-fcu:921600
- Battery: 7S LiPo monitored via FCU power module (/mavros/battery, 25.2 V low / 24.5 V critical)
- Telemetry & GCS: 5G WebSocket on 0.0.0.0:8765/ws/mission (5 Hz telemetry, UDP gcs_url disabled)
- LiDAR (optional): Unitree L1 on /dev/ttyUSB0 (CP2104, 2 Mbps), disabled by default for
  no-LiDAR bench/water trials; pass enable_lidar:=true to enable Unitree L1 + water filter +
  Nav2 collision_monitor.
- Visualization (optional): pass enable_rviz:=true to open RViz2 with config/real_usv.rviz.
- RTK NTRIP (optional): pass enable_ntrip:=true (with USV_NTRIP_* env vars or ntrip_params_file:=...)
  to inject RTCM3 corrections into the FCU via /mavros/gps_rtk/send_rtcm.
- Recording (optional): pass enable_rosbag:=true to record to ~/usv_nav2_bags by default.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('usv_nav2_bringup'))
    real_orin_launch = share / 'launch' / 'real_orin.launch.py'
    default_rviz_config = share / 'config' / 'real_usv.rviz'
    real_safe_params = share / 'config' / 'nav2_params_real_safe.yaml'
    lake_trials_params = share / 'config' / 'nav2_params_lake_trials.yaml'
    large_lake_params = share / 'config' / 'nav2_params_large_lake.yaml'
    rosbag_arguments = [
        DeclareLaunchArgument('enable_rosbag', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('rosbag_dir', default_value=''),
        DeclareLaunchArgument('rosbag_prefix', default_value='real_usv'),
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
        DeclareLaunchArgument('rosbag_config_file', default_value=str(share / 'config/rosbag_record.yaml')),
    ]

    return LaunchDescription([
        # FCU & propulsion output mode
        DeclareLaunchArgument(
            'fcu_url',
            default_value='/dev/usv-fcu:921600',
            description='MAVROS FCU serial URL (default /dev/usv-fcu:921600 -> ttyTHS1)',
        ),
        DeclareLaunchArgument(
            'output_mode',
            default_value='mavros_guided_vel',
            choices=['mavros_guided_vel', 'mavros_rc_thrust'],
            description='FCU command interface: GUIDED velocity or MANUAL RC override (1000-2000 us)',
        ),
        DeclareLaunchArgument(
            'thrust_input_mode',
            default_value='inverse_dynamics',
            choices=['inverse_dynamics', 'mppi_thrust'],
            description='Used only when output_mode:=mavros_rc_thrust',
        ),
        DeclareLaunchArgument(
            'require_battery',
            default_value='',
            choices=['', 'false', 'true'],
            description='Override safety.require_battery from usv_vehicle_params.yaml if non-empty',
        ),

        # Optional Unitree L1 LiDAR (CP2104 USB-TTL, 2 Mbps)
        DeclareLaunchArgument(
            'enable_lidar',
            default_value='false',
            choices=['false', 'true'],
            description='Enable Unitree L1 driver, water cloud filter, and Nav2 collision_monitor',
        ),
        DeclareLaunchArgument(
            'lidar_port',
            default_value='/dev/ttyUSB0',
            description='Unitree L1 serial device (e.g. /dev/ttyUSB0 or /dev/usv-lidar)',
        ),

        # Optional 3D mapping, WGS84 shore exclusion chart, and dynamic obstacle forecast
        DeclareLaunchArgument(
            'enable_mapping',
            default_value='false',
            choices=['false', 'true'],
            description='Enable Point-LIO + boat_mapper 3D mapping sidecar',
        ),
        DeclareLaunchArgument(
            'enable_shore_map',
            default_value='false',
            choices=['false', 'true'],
            description='Enable static WGS84 GeoJSON shoreline/exclusion layer on global_costmap',
        ),
        DeclareLaunchArgument(
            'shore_map',
            default_value='',
            description='WGS84 GeoJSON chart path when enable_shore_map:=true',
        ),
        DeclareLaunchArgument(
            'enable_dynamic_tracker',
            default_value='false',
            choices=['false', 'true'],
            description='Enable obstacle_filter + dynamic_obstacle_tracker + zero-STVL forecast layer',
        ),

        # Nav2 trial profile & parameter overlay
        DeclareLaunchArgument(
            'trial_profile',
            default_value='real_safe',
            choices=['real_safe', 'lake_trials', 'large_lake'],
            description='Nav2 parameter overlay profile: real_safe, lake_trials, or large_lake',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value='',
            description='Nav2 parameter overlay file; empty resolves from trial_profile',
        ),

        # Nav2 & Orin CUDA compute backends
        DeclareLaunchArgument(
            'controller_id',
            default_value='FollowPath',
            choices=['FollowPath', 'FollowPathSafe', 'FollowPathCPU'],
            description='Nav2 controller plugin',
        ),
        DeclareLaunchArgument(
            'planner_id',
            default_value='HybridAStar',
            choices=['HybridAStar', 'GridAStar2D'],
            description='Nav2 global planner plugin',
        ),
        DeclareLaunchArgument(
            'mppi_backend',
            default_value='cuda',
            choices=['auto', 'cuda', 'cpu'],
            description='MPPI rollout backend (Orin Nano Super sm_87 uses cuda)',
        ),
        DeclareLaunchArgument(
            'perception_backend',
            default_value='cuda',
            choices=['auto', 'cuda', 'cpu'],
            description='Water cloud filter backend when enable_lidar:=true',
        ),

        # 5G WebSocket mission & 5 Hz telemetry gateway
        DeclareLaunchArgument(
            'mission_source',
            default_value='json',
            choices=['json', 'both', 'mavros'],
            description='Mission input source (default json over 5G WebSocket)',
        ),
        DeclareLaunchArgument(
            'ws_bind_address',
            default_value='0.0.0.0',
            description='5G WebSocket bind address',
        ),
        DeclareLaunchArgument(
            'ws_port',
            default_value='8765',
            description='5G WebSocket TCP port (forwarded via FRP)',
        ),
        DeclareLaunchArgument(
            'enable_telemetry',
            default_value='true',
            choices=['true', 'false'],
            description='Push real-time telemetry frames over 5G WebSocket',
        ),
        DeclareLaunchArgument(
            'telemetry_rate_hz',
            default_value='5.0',
            description='WebSocket telemetry push rate in Hz',
        ),

        # Optional NTRIP RTK differential injection into FCU (/mavros/gps_rtk/send_rtcm)
        DeclareLaunchArgument(
            'enable_ntrip',
            default_value='false',
            choices=['false', 'true'],
            description='Enable NTRIP RTCM3 client injecting corrections into FCU via MAVROS gps_rtk',
        ),
        DeclareLaunchArgument(
            'ntrip_params_file',
            default_value='',
            description='External deployment NTRIP YAML file; leave empty to use USV_NTRIP_* env vars',
        ),
        DeclareLaunchArgument(
            'ntrip_version',
            default_value='',
            choices=['', '1', '2'],
            description='Optional NTRIP protocol version override (1 or 2)',
        ),

        # Optional on-screen RViz2 visualization
        DeclareLaunchArgument(
            'enable_rviz',
            default_value='false',
            choices=['false', 'true'],
            description='Launch RViz2 visualization window on the local display',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=str(default_rviz_config),
            description='Path to RViz2 configuration file',
        ),
        *rosbag_arguments,

        # Delegate full safety-validated real-ship stack to real_orin.launch.py
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(real_orin_launch)),
            launch_arguments={
                'fcu_url': LaunchConfiguration('fcu_url'),
                'output_mode': LaunchConfiguration('output_mode'),
                'thrust_input_mode': LaunchConfiguration('thrust_input_mode'),
                'require_battery': LaunchConfiguration('require_battery'),
                'enable_lidar': LaunchConfiguration('enable_lidar'),
                'lidar_source': 'unitree_l1',
                'lidar_transport': 'serial',
                'lidar_port': LaunchConfiguration('lidar_port'),
                'enable_mapping': LaunchConfiguration('enable_mapping'),
                'enable_shore_map': LaunchConfiguration('enable_shore_map'),
                'shore_map': LaunchConfiguration('shore_map'),
                'enable_dynamic_tracker': LaunchConfiguration('enable_dynamic_tracker'),
                'controller_id': LaunchConfiguration('controller_id'),
                'planner_id': LaunchConfiguration('planner_id'),
                'mppi_backend': LaunchConfiguration('mppi_backend'),
                'perception_backend': LaunchConfiguration('perception_backend'),
                'params_file': PythonExpression([
                    "'", LaunchConfiguration('params_file'), "' or (",
                    "'", str(large_lake_params), "' if '",
                    LaunchConfiguration('trial_profile'), "' == 'large_lake' else (",
                    "'", str(lake_trials_params), "' if '",
                    LaunchConfiguration('trial_profile'), "' == 'lake_trials' else '",
                    str(real_safe_params), "'))",
                ]),
                'mission_source': LaunchConfiguration('mission_source'),
                'enable_ws_gateway': 'true',
                'ws_bind_address': LaunchConfiguration('ws_bind_address'),
                'ws_port': LaunchConfiguration('ws_port'),
                'enable_telemetry': LaunchConfiguration('enable_telemetry'),
                'telemetry_rate_hz': LaunchConfiguration('telemetry_rate_hz'),
                'enable_ntrip': LaunchConfiguration('enable_ntrip'),
                'ntrip_params_file': LaunchConfiguration('ntrip_params_file'),
                'ntrip_version': LaunchConfiguration('ntrip_version'),
                **{argument.name: LaunchConfiguration(argument.name) for argument in rosbag_arguments},
            }.items(),
        ),

        # Optional RViz2 node
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            condition=IfCondition(LaunchConfiguration('enable_rviz')),
        ),
    ])
