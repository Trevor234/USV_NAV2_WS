from launch import LaunchDescription
from launch.actions import GroupAction, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Declare the RViz argument
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Flag to launch RViz.')

    # Node parameters, including those from the YAML configuration file
    laser_mapping_params = [
        PathJoinSubstitution([
            FindPackageShare('point_lio'),
            'config', 'unilidar_l1.yaml'
        ]),
        PathJoinSubstitution([
            FindPackageShare('point_lio'), 'config', 'tracking_guard.yaml']),
        {
            'tracking_guard.enabled': ParameterValue(
                LaunchConfiguration('tracking_guard_enabled'), value_type=bool),
            'use_sim_time': False,
            'use_imu_as_input': False,  # IMU is still enabled by mapping.imu_en; use the stable output-state model
            'prop_at_freq_of_imu': True,
            'check_satu': True,
            'init_map_size': 10,
            'point_filter_num': 1,  # Options: 1, 3
            'space_down_sample': True,
            'filter_size_surf': 0.1,  # Options: 0.5, 0.3, 0.2, 0.15, 0.1
            'filter_size_map': 0.1,  # Options: 0.5, 0.3, 0.15, 0.1
            'cube_side_length': 1000.0,  # Option: 1000
            'runtime_pos_log_enable': False,  # Option: True
            # Unified Unitree L1 driver topics (overridable via launch args).
            'common.lid_topic': LaunchConfiguration('lid_topic'),
            'common.imu_topic': LaunchConfiguration('imu_topic'),
            # A separate LIO world avoids sharing the FCU map origin.
            'odom_header_frame_id': LaunchConfiguration('lio_world_frame'),
            'publish.body_point_time': ParameterValue(
                LaunchConfiguration('publish_body_cloud'), value_type=bool),
            'publish.scan_bodyframe_pub_en': ParameterValue(
                LaunchConfiguration('publish_body_cloud'), value_type=bool),
            'odom_child_frame_id': 'base_link_lio',
        }
    ]

    # Node definition for laserMapping with Point-LIO
    laser_mapping_node = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laserMapping',
        output='screen',
        parameters=laser_mapping_params,
        # prefix='gdb -ex run --args'
    )

    # Conditional RViz node launch
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('point_lio'),
            'rviz_cfg', 'loam_livox.rviz'
        ])],
        condition=IfCondition(LaunchConfiguration('rviz')),
        prefix='nice'
    )

    # Assemble the launch description
    ld = LaunchDescription([
        rviz_arg,
        DeclareLaunchArgument('lid_topic', default_value='/lidar/points'),
        DeclareLaunchArgument('imu_topic', default_value='/lidar/imu'),
        DeclareLaunchArgument('lio_world_frame', default_value='lio_init'),
        DeclareLaunchArgument('publish_body_cloud', default_value='false'),
        DeclareLaunchArgument('tracking_guard_enabled', default_value='false'),
        laser_mapping_node,
        GroupAction(
            actions=[rviz_node],
            condition=IfCondition(LaunchConfiguration('rviz'))
        ),
    ])

    return ld
