from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def generate_launch_description():
    config = Path(get_package_share_directory('usv_description')) / 'config/lidar_mount.yaml'
    calibration = yaml.safe_load(config.read_text(encoding='utf-8'))
    model = PathJoinSubstitution([FindPackageShare('usv_description'), 'urdf', 'usv.urdf.xacro'])
    vehicle = PathJoinSubstitution([
        FindPackageShare('usv_nav2_bringup'), 'config', 'usv_vehicle_params.yaml',
    ])
    description = Command([
        FindExecutable(name='xacro'), ' "', model, '"',
        ' vehicle_params:="', LaunchConfiguration('vehicle_params'), '"',
        ' boat_bottom_z:="', str(calibration['boat_bottom_z']), '"',
        ' lidar_xyz:="', LaunchConfiguration('lidar_xyz'), '"',
        ' lidar_rpy:="', LaunchConfiguration('lidar_rpy'), '"',
        ' lidar_imu_in_lidar_xyz:="', LaunchConfiguration('lidar_imu_in_lidar_xyz'), '"',
        ' lidar_imu_in_lidar_rpy:="', LaunchConfiguration('lidar_imu_in_lidar_rpy'), '"',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('vehicle_params', default_value=vehicle),
        DeclareLaunchArgument('lidar_xyz', default_value=calibration['lidar_xyz']),
        DeclareLaunchArgument('lidar_rpy', default_value=calibration['lidar_rpy']),
        DeclareLaunchArgument(
            'lidar_imu_in_lidar_xyz', default_value=calibration['lidar_imu_in_lidar_xyz']),
        DeclareLaunchArgument(
            'lidar_imu_in_lidar_rpy', default_value=calibration['lidar_imu_in_lidar_rpy']),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{
                'robot_description': ParameterValue(description, value_type=str),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
    ])
