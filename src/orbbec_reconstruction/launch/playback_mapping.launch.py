"""离线回放建图 —— 用录好的 MCAP 复现重建，便于调参。

**为什么要这个入口**（第 8 节阶段 2）：同一份数据用不同参数反复处理，
才能判断"改这个参数到底有没有用"。实时跑一遍就无法复现上一轮。

关键点：
* **必须用仿真时钟**（`use_sim_time:=true`），并让 `ros2 bag play` 提供 /clock。
  否则节点按墙上时钟运行，而数据是历史时间戳 —— 同步会失败或乱序。
* 回放速率默认 1.0；调参时可以用更慢或更快，但**不要用来评估实时性**。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('orbbec_reconstruction')
    rtabmap_params = os.path.join(share, 'config', 'rtabmap_rgbd.yaml')

    bag_path = LaunchConfiguration('bag_path')
    rate = LaunchConfiguration('rate')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declared = [
        DeclareLaunchArgument(
            'bag_path', default_value='reconstruction_output/session/raw',
            description='rosbag2 directory (the one containing metadata.yaml)'),
        DeclareLaunchArgument(
            'rate', default_value='1.0',
            description='Playback speed. Do not use this to judge real-time performance'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description=(
                'Must stay true: the data carries historical timestamps, so '
                'nodes have to run on the bag clock, not wall time')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'session_name', default_value='replay',
            description='Database folder name for the replay result'),
        DeclareLaunchArgument(
            'output_root', default_value='reconstruction_output'),
        DeclareLaunchArgument(
            'color_topic', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument(
            'depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument(
            'color_info_topic', default_value='/camera/color/camera_info'),
    ]

    # 回放：--clock 让 bag 提供仿真时钟；--topics 只放 RGB-D 链路，
    # 避免把录制时的诊断话题也灌回来干扰。
    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag_path,
             '--clock', '--rate', rate,
             '--topics',
             '/camera/color/image_raw',
             '/camera/color/camera_info',
             '/camera/depth/image_raw',
             '/camera/depth/camera_info',
             '/tf', '/tf_static'],
        output='screen',
    )

    rgbd_sync = Node(
        package='rtabmap_sync', executable='rgbd_sync',
        name='rgbd_sync', output='screen',
        parameters=[rtabmap_params, {
            'use_sim_time': use_sim_time,
            'approx_sync': True,
        }],
        remappings=[
            ('rgb/image', LaunchConfiguration('color_topic')),
            ('depth/image', LaunchConfiguration('depth_topic')),
            ('rgb/camera_info', LaunchConfiguration('color_info_topic')),
        ],
    )

    rgbd_odometry = Node(
        package='rtabmap_odom', executable='rgbd_odometry',
        name='rgbd_odometry', output='screen',
        parameters=[rtabmap_params, {
            'use_sim_time': use_sim_time,
            'frame_id': 'camera_link',
        }],
        remappings=[
            ('rgb/image', LaunchConfiguration('color_topic')),
            ('depth/image', LaunchConfiguration('depth_topic')),
            ('rgb/camera_info', LaunchConfiguration('color_info_topic')),
        ],
    )

    rtabmap = Node(
        package='rtabmap_slam', executable='rtabmap',
        name='rtabmap', output='screen',
        parameters=[rtabmap_params, {
            'use_sim_time': use_sim_time,
            # 回放的结果写到独立的 replay 数据库，避免覆盖实时会话
            'database_path': [
                LaunchConfiguration('output_root'), '/',
                LaunchConfiguration('session_name'), '/session.db'],
        }],
        remappings=[
            ('rgb/image', LaunchConfiguration('color_topic')),
            ('depth/image', LaunchConfiguration('depth_topic')),
            ('rgb/camera_info', LaunchConfiguration('color_info_topic')),
        ],
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='reconstruction_rviz',
        output='screen',
        arguments=['-d', os.path.join(share, 'rviz', 'reconstruction.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        *declared,
        # 处理节点先起，再回放 —— 反过来会丢掉 bag 开头的一段。
        rgbd_sync,
        rgbd_odometry,
        rtabmap,
        TimerAction(period=4.0, actions=[play]),
        TimerAction(period=6.0, actions=[rviz_node]),
    ])
