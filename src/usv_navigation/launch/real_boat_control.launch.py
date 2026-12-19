"""Start real MPC and its monitor after the one-command input check passes."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('usv_bringup')
    library_path = ':'.join(filter(None, [
        os.environ.get('LD_LIBRARY_PATH', ''),
        os.path.expanduser('~/acados/lib'),
        os.path.expanduser('~/.local/lib/python3.12/site-packages/casadi'),
    ]))
    return LaunchDescription([
        Node(
            package='usv_mpc_cpp', executable='mpc_node',
            name='mpc_controller_node', output='screen',
            additional_env={'LD_LIBRARY_PATH': library_path},
            parameters=[
                os.path.join(bringup, 'config', 'mpc_params_B.yaml'),
                os.path.join(bringup, 'config', 'usv_params_B.yaml'),
                {
                    'odom_topic': '/odometry/filtered',
                    'imu_topic': '/mavros/imu/data',
                    'state_topic': '/mavros/state',
                    'path_topic': '/path/reference',
                    'profile_topic': '/path/reference_profile',
                    'rc_override_topic': '/mavros/rc/override',
                    'path_frame': 'camera_init',
                    'strict_frame_check': True,
                    'require_profile': True,
                    'require_fcu_state': True,
                    # FCU odometry and the independent obstacle stream gate
                    # execution. Mapping quality is not a control input.
                    'require_lio_tracking': False,
                    'path_timeout_s': 3.0,
                },
            ]),
        Node(
            package='usv_safety_cpp', executable='mode_manager_node',
            name='mode_manager_node', output='screen',
            parameters=[
                os.path.join(bringup, 'config', 'safety_params.yaml'),
                {
                    'auto_arm': False,
                    'auto_mode_switch': False,
                    'state_topic': '/mavros/state',
                    'odom_topic': '/odometry/filtered',
                    'battery_topic': '/mavros/battery',
                    'path_topic': '/path/reference',
                    'set_mode_service': '/mavros/set_mode',
                    'arming_service': '/mavros/cmd/arming',
                },
            ]),
    ])
