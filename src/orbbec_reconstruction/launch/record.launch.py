"""仅录制原始数据 —— 不启动 SLAM。

**为什么单独一个入口**（第 4 节）：实时 SLAM 会占 CPU/GPU 并可能丢帧，
把采集质量拖下来。录制时只跑相机，SLAM 放到离线回放里做，
这样同一个 MCAP 可以反复用不同参数处理 —— 这正是"可复现"的前提。

录什么（第 8 节阶段 2）：RGB、深度、CameraInfo、TF、诊断话题。
**不录**点云：一帧点云几 MB，录了会让 MCAP 迅速膨胀，而点云可以由
RGB-D + 内参无损重建出来。

输出：<output_root>/<session_name>/raw.mcap
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('orbbec_reconstruction')

    session_dir = [LaunchConfiguration('output_root'), '/',
                   LaunchConfiguration('session_name')]
    bag_path = [*session_dir, '/raw']

    declared = [
        DeclareLaunchArgument('session_name', default_value='session'),
        DeclareLaunchArgument(
            'output_root', default_value='reconstruction_output'),
        DeclareLaunchArgument('camera_name', default_value='camera'),
        DeclareLaunchArgument(
            'record_all', default_value='false',
            description=(
                'true = record every topic (use only for short diagnostics; '
                'point clouds make the bag balloon)')),
        DeclareLaunchArgument(
            'extra_topics', default_value='',
            description='Colon-separated extra topics to record'),
    ]

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            share, 'launch', 'camera.launch.py')),
        launch_arguments={
            'camera_name': LaunchConfiguration('camera_name'),
            'rviz': 'false',
        }.items(),
    )

    # 只录必要话题。点云（/camera/*/points）刻意不在列表里。
    topics = [
        '/camera/color/image_raw',
        '/camera/color/camera_info',
        '/camera/depth/image_raw',
        '/camera/depth/camera_info',
        '/tf',
        '/tf_static',
        # 诊断：时间同步与掉帧的证据来源（第 11 节要求记录）
        '/diagnostics',
    ]

    record = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-s', 'mcap',
             '--output', bag_path, *topics],
        output='screen',
    )

    return LaunchDescription([
        *declared,
        camera,
        # 等相机出话题再开录，否则开头会是一段空 bag
        TimerAction(period=4.0, actions=[record]),
    ])
