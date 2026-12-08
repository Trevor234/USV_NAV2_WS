from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('usv_nav2_bringup'))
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
            }.items(),
        ),
    ])
