"""Start the optional fused odom -> base_link EKF odometry filter (REP-105).

Default real-boat MAVROS mode uses odom_tf_bridge_node directly. Use this launch
only when running the standalone Point-LIO + RTK EKF fusion path.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('usv_localization')
    ekf_params = os.path.join(pkg_share, 'config', 'ekf_real.yaml')

    use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use /clock; keep false for the real boat')
    publish_tf = DeclareLaunchArgument(
        'publish_tf', default_value='true',
        description='Make the EKF the owner of odom -> base_link')
    odom_frame = DeclareLaunchArgument(
        'odom_frame', default_value='odom',
        description='Odometry and world frame published by the EKF')

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_params,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'publish_tf': ParameterValue(
                    LaunchConfiguration('publish_tf'), value_type=bool),
                'odom_frame': LaunchConfiguration('odom_frame'),
                'world_frame': LaunchConfiguration('odom_frame'),
            },
        ],
    )

    return LaunchDescription([use_sim_time, publish_tf, odom_frame, ekf])
