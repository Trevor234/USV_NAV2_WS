"""Standalone Point-LIO test: L1 driver + Point-LIO, nothing else.

WHAT RUNS
---------
  unitree_lidar_ros2_node   the L1 driver  -> /unilidar/cloud, /unilidar/imu
  static_transform_publisher  base_link_test -> unilidar_lidar (identity)
  static_transform_publisher  base_link_test -> unilidar_imu   (identity)
  pointlio_mapping          Point-LIO      -> /aft_mapped_to_init, /cloud_registered
  rviz2                     (optional)     pre-loaded with the LIO view

WHAT DOES NOT RUN, DELIBERATELY
-------------------------------
No GPS, no RTK, no navsat_transform, no EKF, no Nav2, no MPC, no cloud filter.
Evaluating LiDAR-inertial odometry means isolating it: with the EKF running, a
drifting LIO would be silently corrected and the drift -- the very thing being
measured -- would be hidden.

TWO TFs, NOT ONE
----------------
Point-LIO publishes the odometry TF (camera_init -> base_link_test).  The
sensor frames (unilidar_lidar, unilidar_imu) are static children of base_link_test
and are declared here rather than in the boat launch, so this package has no
dependency on my_mapping_launcher.

WHAT TO LOOK FOR
----------------
  /aft_mapped_to_init     odometry; check it is finite and does not jump
  /cloud_registered       the map in camera_init; walls should stay put when
                          the boat is stationary
  /cloud_registered_body  the same cloud in the sensor frame, for quick checks
  PCD/scans.pcd           written on Ctrl-C (graceful shutdown) only

Run scripts/evaluate_lio.py in a second terminal for a pass/fail summary.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('point_lio_test')

    lidar_port = LaunchConfiguration('lidar_port')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    publish_body = LaunchConfiguration('publish_body_cloud')

    config_file = os.path.join(pkg_share, 'config', 'point_lio_test_l1.yaml')

    # The L1 driver.  cloud_topic/imu_topic keep the driver's own defaults
    # ("unilidar/cloud", "unilidar/imu"); ROS resolves those to the absolute
    # /unilidar/cloud and /unilidar/imu that Point-LIO subscribes to.
    lidar_node = Node(
        package='unitree_lidar_ros2',
        executable='unitree_lidar_ros2_node',
        name='unitree_lidar_ros2_node',
        output='screen',
        parameters=[{
            'port': lidar_port,
            'rotate_yaw_bias': 0.0,
            'range_scale': 0.001,
            'range_bias': 0.0,
            'range_max': 50.0,
            'range_min': 0.0,
            'cloud_frame': 'unilidar_lidar',
            'cloud_topic': 'unilidar/cloud',
            'cloud_scan_num': 18,
            'imu_frame': 'unilidar_imu',
            'imu_topic': 'unilidar/imu',
        }],
    )

    # Sensor frames hang off the bench frame.  Identity because the test
    # measures LIO on its own terms; mounting offsets belong to the boat config.
    sensor_tfs = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='test_base_to_lidar',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link_test',
                       '--child-frame-id', 'unilidar_lidar'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='test_base_to_imu',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link_test',
                       '--child-frame-id', 'unilidar_imu'],
            output='screen',
        ),
    ]

    point_lio_node = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laserMapping',
        output='screen',
        parameters=[
            config_file,
            {
                # These MUST mirror point_lio_ros2/launch/mapping_unilidar_l1.launch.py.
                # They are NOT in the YAML, so loading the YAML alone silently
                # falls back to the values in parameters.cpp -- and several of
                # those defaults differ enough to change behaviour completely
                # (see the table in README.md; use_imu_as_input alone swaps in a
                # different filter model and the odometry drifts).
                'use_sim_time': False,
                # false = the stable output-state model.  parameters.cpp defaults
                # this to true, which is a different (and here, drifting) filter.
                'use_imu_as_input': False,
                'prop_at_freq_of_imu': True,
                'check_satu': True,
                'init_map_size': 10,
                'point_filter_num': 1,
                'space_down_sample': True,
                'filter_size_surf': 0.1,
                'filter_size_map': 0.1,
                'cube_side_length': 1000.0,
                'runtime_pos_log_enable': False,
                'odom_header_frame_id': 'camera_init',
                # Differs from production on purpose: the boat's EKF owns
                # base_link, so a standalone test uses its own child frame and
                # can run alongside the real stack without a TF conflict.
                'odom_child_frame_id': 'base_link_test',
                'publish.scan_bodyframe_pub_en': publish_body,
            },
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='point_lio_test_rviz',
        arguments=['-d', rviz_config],
        condition=IfCondition(rviz),
        output='screen',
        # NOTE: no __NV_PRIME_RENDER_OFFLOAD / __GLX_VENDOR_LIBRARY_NAME here.
        # Those are hybrid-laptop variables (force a discrete GPU over an
        # integrated one).  This Jetson has a single NVIDIA GPU and `glxinfo`
        # already reports "OpenGL renderer string: NVIDIA Tegra Orin", so the
        # default is correct; setting the offload flags only caused RViz to
        # exit without ever mapping a window.
    )

    # Point-LIO flushes the PCD only on a graceful SIGINT, so say it out loud --
    # a `kill -9` here silently discards the map someone waited for.
    hint = ExecuteProcess(
        cmd=['echo',
             '\n[point_lio_test] 停止时请用 Ctrl-C（优雅退出才会写 PCD/scans.pcd），'
             '不要用 kill -9。\n'
             '[point_lio_test] 评估脚本：'
             'python3 <install>/point_lio_test/share/point_lio_test/scripts/evaluate_lio.py\n'],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_port', default_value='/dev/unilidar-l1',
            description='Unitree L1 serial device. Defaults to the stable udev '
                        'alias (99-unilidar-l1.rules in this package) because '
                        'the kernel ttyUSB<N> number changes on replug and the '
                        'driver aborts with SIGABRT when the path is wrong. '
                        'Override with lidar_port:=/dev/ttyUSB0 if the rule is '
                        'not installed. The driver exposes no baud parameter -- '
                        'the SDK fixes it internally'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz with the LIO view'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([pkg_share, 'rviz', 'lio_test.rviz']),
            description='RViz layout'),
        DeclareLaunchArgument(
            'publish_body_cloud', default_value='true',
            description='Publish /cloud_registered_body for bench checks'),

        hint,
        lidar_node,
        *sensor_tfs,
        point_lio_node,
        rviz_node,
    ])
