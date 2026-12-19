"""Anchor a local odometry frame to geographic coordinates.

The real MAVROS launch supplies boat-centred FCU odometry and its yaw.
Standalone and bench callers can still provide LIO and a separate heading.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('usv_localization')
    navsat_params = os.path.join(pkg_share, 'config', 'navsat_real.yaml')

    use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use /clock; keep false for the real boat')
    gps_topic = DeclareLaunchArgument(
        'gps_topic', default_value='/gps/fix',
        description='RTK NavSatFix topic')
    imu_topic = DeclareLaunchArgument(
        'imu_topic', default_value='/unilidar/imu',
        description='Unitree L1 IMU topic')
    odometry_topic = DeclareLaunchArgument(
        'odometry_topic', default_value='/odom',
        description='Local odometry topic used to establish the geographic transform')
    world_frame = DeclareLaunchArgument(
        'world_frame', default_value='map',
        description='Target ENU frame anchored to utm by navsat_transform_node')
    navsat_imu_topic = DeclareLaunchArgument(
        'navsat_imu_topic', default_value='/gps/heading_imu',
        description='IMU topic consumed by navsat_transform; '
                    'use /gps/heading_imu for RTK yaw anchoring')
    use_rtk_heading = DeclareLaunchArgument(
        'use_rtk_heading', default_value='true',
        description='Start heading_to_imu and use RTK yaw for the GPS anchor')
    heading_topic = DeclareLaunchArgument(
        'heading_topic', default_value='/gps/heading',
        description='ENU yaw topic from the dual-antenna RTK bridge')
    heading_imu_topic = DeclareLaunchArgument(
        'heading_imu_topic', default_value='/gps/heading_imu',
        description='Combined IMU topic used by navsat_transform')
    heading_timeout_s = DeclareLaunchArgument(
        'heading_timeout_s', default_value='2.5',
        description='Stop publishing combined IMU when RTK heading is stale')
    heading_body_frame = DeclareLaunchArgument(
        'heading_body_frame', default_value='',
        description='RTK yaw describes this boat frame; empty retains IMU yaw semantics')
    use_odometry_yaw = DeclareLaunchArgument(
        'use_odometry_yaw', default_value='false',
        description='Use earth-referenced odometry yaw for the geographic transform')

    heading_imu = Node(
        package='usv_navigation',
        executable='heading_to_imu',
        name='heading_to_imu',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rtk_heading')),
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'imu_topic': LaunchConfiguration('imu_topic'),
            'heading_topic': LaunchConfiguration('heading_topic'),
            'heading_body_frame': LaunchConfiguration('heading_body_frame'),
            'output_topic': LaunchConfiguration('heading_imu_topic'),
            'local_output_topic': '/gps/heading_local_imu',
            'require_heading': True,
            'heading_timeout_s': ParameterValue(
                LaunchConfiguration('heading_timeout_s'), value_type=float),
        }],
    )

    # navsat_transform ignores this remap when using the FCU odometry yaw.
    navsat_imu = LaunchConfiguration('navsat_imu_topic')
    navsat = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        parameters=[
            navsat_params,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'map_frame': LaunchConfiguration('world_frame'),
                'world_frame': LaunchConfiguration('world_frame'),
                'use_odometry_yaw': ParameterValue(
                    LaunchConfiguration('use_odometry_yaw'), value_type=bool),
            },
        ],
        remappings=[
            ('imu', navsat_imu),
            ('gps/fix', LaunchConfiguration('gps_topic')),
            ('odometry/filtered', LaunchConfiguration('odometry_topic')),
        ],
    )

    return LaunchDescription([
        use_sim_time, gps_topic, imu_topic, odometry_topic, world_frame,
        navsat_imu_topic, use_rtk_heading, heading_topic, heading_imu_topic,
        heading_timeout_s, heading_body_frame, use_odometry_yaw, heading_imu, navsat,
    ])
