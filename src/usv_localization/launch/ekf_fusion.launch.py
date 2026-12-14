"""Start the fused camera_init -> base_link odometry filter.

Point-LIO publishes a separate camera_init -> base_link_lio branch. Its relay
supplies boat-centre pose and body velocity; heading_to_imu supplies RTK yaw rotated into
camera_init after navsat establishes the datum. The EKF can start on LIO motion
while navsat is initializing. Both Nav2 and MPC consume /odometry/filtered.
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
        description='Make the EKF the owner of camera_init -> base_link')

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
            },
        ],
    )

    return LaunchDescription([use_sim_time, publish_tf, ekf])
