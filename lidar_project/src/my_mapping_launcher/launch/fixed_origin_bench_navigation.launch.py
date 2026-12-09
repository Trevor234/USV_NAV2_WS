"""Fixed-origin preview: real LiDAR, synthetic pose/GNSS, isolated MPC output."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def static_tf(name, parent, child, xyz=(0.0, 0.0, 0.0)):
    return Node(
        package='tf2_ros', executable='static_transform_publisher', name=name,
        arguments=['--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '194':
        raise RuntimeError('Fixed-origin preview requires ROS_DOMAIN_ID=194')
    nav = get_package_share_directory('usv_navigation')
    bringup = get_package_share_directory('usv_bringup')
    params = RewrittenYaml(
        source_file=os.path.join(nav, 'config/nav2_params_bench.yaml'),
        param_rewrites={
            f'{name}.{name}.ros__parameters.{parameter}': value
            for name in ('global_costmap', 'local_costmap')
            for parameter, value in (
                ('resolution', '0.1'), ('width', '20'), ('height', '20'))},
        convert_types=True)
    libraries = ':'.join(filter(None, [
        os.environ.get('LD_LIBRARY_PATH', ''), os.path.expanduser('~/acados/lib'),
        os.path.expanduser('~/.local/lib/python3.12/site-packages/casadi')]))
    return LaunchDescription([
        Node(package='unitree_lidar_ros2', executable='unitree_lidar_ros2_node',
             name='unitree_lidar_ros2_node', output='screen', parameters=[{
                 'port': '/dev/unilidar-l1', 'initialize_working_mode': False,
                 'rotate_yaw_bias': 0.0, 'range_scale': 0.001, 'range_bias': 0.0,
                 'range_max': 50.0, 'range_min': 0.0, 'cloud_scan_num': 18,
                 'cloud_frame': 'unilidar_lidar', 'cloud_topic': '/unilidar/cloud',
                 'imu_frame': 'unilidar_imu', 'imu_topic': '/unilidar/imu',
                 'use_sim_time': False,
             }]),
        static_tf('fixed_preview_origin', 'camera_init', 'base_link'),
        static_tf('base_to_unilidar_lidar', 'base_link', 'unilidar_lidar',
                  (0.007698, 0.014655, -0.00667)),
        static_tf('base_to_unilidar_imu', 'base_link', 'unilidar_imu'),
        static_tf('base_to_gps', 'base_link', 'gps_link'),
        Node(package='usv_navigation', executable='fixed_bench_pose', output='screen'),
        Node(package='usv_navigation', executable='bench_inputs', output='screen',
             parameters=[{'odometry_topic': '/bench/fixed_odometry',
                          'odometry_source_label': 'fixed synthetic origin, no Point-LIO',
                          'goal_enabled': False}]),
        Node(package='usv_cloud_filter', executable='obstacle_filter',
             name='obstacle_filter', output='screen',
             parameters=[os.path.join(nav, 'config/cloud_filter_params_bench.yaml')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch/navigation.launch.py')),
            launch_arguments={
                'params_file': params, 'use_sim_time': 'false',
                'enable_dynamic_tracker': 'false', 'enable_goal_gateway': 'false',
                'nav2_goal_pose_topic': '/nav2/ui_goal_pose',
            }.items()),
        Node(package='usv_navigation', executable='geodetic_goal_planner',
             name='geodetic_goal_planner', output='screen',
             parameters=[os.path.join(nav, 'config/geodetic_io_real.yaml'),
                         {'require_lio_tracking': False}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch/mpc_integration.launch.py')),
            launch_arguments={
                'expected_frame': 'camera_init', 'publish_profile': 'true',
                'cruise_speed_mps': '1.0',
            }.items()),
        Node(package='usv_mpc_cpp', executable='mpc_node',
             name='mpc_controller_node', output='screen',
             additional_env={'LD_LIBRARY_PATH': libraries}, parameters=[
                 os.path.join(bringup, 'config/mpc_params_B.yaml'),
                 os.path.join(bringup, 'config/usv_params_B.yaml'), {
                     'odom_topic': '/odometry/filtered',
                     'imu_topic': '/bench/fixed_imu',
                     'state_topic': '/bench/fcu_state',
                     'path_topic': '/path/reference',
                     'profile_topic': '/path/reference_profile',
                     'path_frame': 'camera_init', 'strict_frame_check': True,
                     'require_profile': True, 'require_fcu_state': True,
                     'path_timeout_s': 3.0,
                     'rc_override_topic': '/bench/control/rc_override',
                 }]),
    ])
