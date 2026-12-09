"""Real L1/LIO/Nav2 with synthetic GNSS and isolated MPC control output."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '194':
        raise RuntimeError('Bench navigation requires ROS_DOMAIN_ID=194')
    mapping = get_package_share_directory('my_mapping_launcher')
    bringup = get_package_share_directory('usv_bringup')
    navigation = get_package_share_directory('usv_navigation')
    # Keep the measured boat footprint and every real obstacle. A finer,
    # smaller bench map avoids 0.5 m cells swallowing the 0.62 m wide hull.
    bench_nav_params = RewrittenYaml(
        source_file=os.path.join(navigation, 'config', 'nav2_params_bench.yaml'),
        param_rewrites={
            f'{name}.{name}.ros__parameters.{parameter}': value
            for name in ('global_costmap', 'local_costmap')
            for parameter, value in (
                ('resolution', '0.1'), ('width', '20'), ('height', '20'))
        },
        convert_types=True)
    ld_path = ':'.join(filter(None, [
        os.environ.get('LD_LIBRARY_PATH', ''),
        os.path.expanduser('~/acados/lib'),
        os.path.expanduser('~/.local/lib/python3.12/site-packages/casadi'),
    ]))
    system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            mapping, 'launch', 'real_boat_system.launch.py')),
        launch_arguments={
            'lidar_port': '/dev/unilidar-l1',
            'initialize_lidar_working_mode': 'false',
            # Preserve the separate, old bench coordinate convention and mask.
            'lidar_x': '0.007698', 'lidar_y': '0.014655', 'lidar_z': '-0.00667',
            'lidar_roll': '0.0', 'lidar_pitch': '0.0', 'lidar_yaw': '0.0',
            'imu_x': '0.0', 'imu_y': '0.0', 'imu_z': '0.0',
            'imu_roll': '0.0', 'imu_pitch': '0.0', 'imu_yaw': '0.0',
            'publish_mount_reference_tf': 'false',
            'tracking_guard_enabled': 'false',
            # No real GPS transport, MAVROS, serial mission reader or uploader.
            'gps_protocol': 'bench',
            'start_mpc': 'false',
            'mission_download_enabled': 'false',
            'mission_upload_enabled': 'false',
            'target_input_via_mavlink': 'true',
            'use_ntrip': 'false',
            'rviz': 'false',
            'nav2_params_file': bench_nav_params,
            'cloud_filter_params_file': os.path.join(
                navigation, 'config', 'cloud_filter_params_bench.yaml'),
        }.items())
    mpc = Node(
        package='usv_mpc_cpp', executable='mpc_node', name='mpc_controller_node',
        output='screen', additional_env={'LD_LIBRARY_PATH': ld_path},
        parameters=[
            os.path.join(bringup, 'config', 'mpc_params_B.yaml'),
            os.path.join(bringup, 'config', 'usv_params_B.yaml'),
            {
                'odom_topic': '/odometry/filtered',
                'imu_topic': '/unilidar/imu',
                'state_topic': '/bench/fcu_state',
                'path_topic': '/path/reference',
                'profile_topic': '/path/reference_profile',
                'path_frame': 'camera_init',
                'strict_frame_check': True,
                'require_profile': True,
                'require_fcu_state': True,
                'path_timeout_s': 3.0,
                'rc_override_topic': '/bench/control/rc_override',
            },
        ])
    return LaunchDescription([GroupAction(actions=[
        SetRemap(src='/gps/fix', dst='/bench/gps/fix'),
        SetRemap(src='/gps/heading', dst='/bench/gps/heading'),
        SetRemap(src='/target/geopath', dst='/bench/target/geopath'),
        system,
        Node(package='usv_navigation', executable='bench_inputs', output='screen'),
        TimerAction(period=6.0, actions=[mpc]),
    ])])
