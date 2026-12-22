from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('usv_nav2_bringup'))
    rosbag_arguments = [
        DeclareLaunchArgument('enable_rosbag', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('rosbag_dir', default_value=''),
        DeclareLaunchArgument('rosbag_prefix', default_value='sitl_nav2'),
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
        DeclareLaunchArgument('fcu_url', default_value='tcp://127.0.0.1:5760'),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/nav2_params_sim_fast.yaml')),
        DeclareLaunchArgument('enable_lidar', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('lidar_source', default_value='external',
                              choices=['unitree_l1', 'external']),
        DeclareLaunchArgument('mission_source', default_value='both'),
        DeclareLaunchArgument('enable_ws_gateway', default_value='true'),
        DeclareLaunchArgument('ws_bind_address', default_value='127.0.0.1'),
        DeclareLaunchArgument('ws_port', default_value='8765'),
        DeclareLaunchArgument('enable_telemetry', default_value='true'),
        DeclareLaunchArgument('telemetry_rate_hz', default_value='5.0'),
        *rosbag_arguments,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/real_orin.launch.py')),
            launch_arguments={
                'fcu_url': LaunchConfiguration('fcu_url'),
                'params_file': LaunchConfiguration('params_file'),
                'enable_lidar': LaunchConfiguration('enable_lidar'),
                'lidar_source': LaunchConfiguration('lidar_source'),
                'mission_source': LaunchConfiguration('mission_source'),
                'enable_ws_gateway': LaunchConfiguration('enable_ws_gateway'),
                'ws_bind_address': LaunchConfiguration('ws_bind_address'),
                'ws_port': LaunchConfiguration('ws_port'),
                'enable_telemetry': LaunchConfiguration('enable_telemetry'),
                'telemetry_rate_hz': LaunchConfiguration('telemetry_rate_hz'),
                **{argument.name: LaunchConfiguration(argument.name) for argument in rosbag_arguments},
            }.items(),
        ),
    ])
