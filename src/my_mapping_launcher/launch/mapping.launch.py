"""
Standalone real-boat 3D mapping launch (Point-LIO + BoatMapper).

Consumes the unified REP-105 FCU odometry (/odometry/fcu_3d in map -> base_hull)
and unified Unitree L1 driver (/lidar/points, /lidar/imu in lidar_link / lidar_imu_link).
Mapping runs in an isolated lio_init world and never broadcasts navigation TF.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mapping_share = get_package_share_directory('my_mapping_launcher')
    point_lio_share = get_package_share_directory('point_lio')
    mapper_config = os.path.join(mapping_share, 'config', 'boat_mapper.yaml')

    raw_cloud_topic = LaunchConfiguration('raw_cloud_topic')
    imu_topic = LaunchConfiguration('imu_topic')
    lidar_frame = LaunchConfiguration('lidar_frame')
    imu_frame = LaunchConfiguration('imu_frame')
    world_frame = LaunchConfiguration('world_frame')
    fcu_child_frame = LaunchConfiguration('fcu_child_frame')
    lio_world_frame = LaunchConfiguration('lio_world_frame')
    tracking_guard_enabled = LaunchConfiguration('tracking_guard_enabled')
    save_directory = LaunchConfiguration('save_directory')

    point_lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            point_lio_share, 'launch', 'mapping_unilidar_l1.launch.py')),
        launch_arguments={
            'rviz': 'false',
            'lid_topic': raw_cloud_topic,
            'imu_topic': imu_topic,
            'lio_world_frame': lio_world_frame,
            'publish_body_cloud': 'false',
            'tracking_guard_enabled': tracking_guard_enabled,
        }.items(),
    )

    boat_mapper = Node(
        package='my_mapping_launcher',
        executable='boat_mapper',
        name='boat_mapper',
        output='screen',
        parameters=[
            mapper_config,
            {
                'raw_cloud_topic': raw_cloud_topic,
                'lidar_frame': lidar_frame,
                'imu_frame': imu_frame,
                'world_frame': world_frame,
                'fcu_child_frame': fcu_child_frame,
                'save_directory': save_directory,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('raw_cloud_topic', default_value='/lidar/points'),
        DeclareLaunchArgument('imu_topic', default_value='/lidar/imu'),
        DeclareLaunchArgument('lidar_frame', default_value='lidar_link'),
        DeclareLaunchArgument('imu_frame', default_value='lidar_imu_link'),
        DeclareLaunchArgument('world_frame', default_value='map'),
        DeclareLaunchArgument('fcu_child_frame', default_value='base_hull'),
        DeclareLaunchArgument('lio_world_frame', default_value='lio_init'),
        DeclareLaunchArgument('tracking_guard_enabled', default_value='true'),
        DeclareLaunchArgument('save_directory', default_value='~/.ros/usv_maps'),
        point_lio,
        boat_mapper,
    ])
