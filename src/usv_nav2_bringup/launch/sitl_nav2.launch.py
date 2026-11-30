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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/real_orin.launch.py')),
            launch_arguments={
                'fcu_url': LaunchConfiguration('fcu_url'),
                'params_file': LaunchConfiguration('params_file'),
            }.items(),
        ),
    ])
