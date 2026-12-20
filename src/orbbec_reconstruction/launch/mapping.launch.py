"""实时 RGB-D 建图 —— 相机 + RGB-D 同步 + 里程计 + RTAB-Map + RViz。

节点拆分为 `rgbd_sync -> rgbd_odometry -> rtabmap`（第 3 节）。
任何一个环节失效都应有独立诊断，**不用单个大而全的进程掩盖故障来源**。

坐标系（第 5 节）：
    map  --(RTAB-Map 图优化)-->  odom  --(里程计)-->  camera_link
`map` 与 `odom` 在首版里通常重合（RTAB-Map 未回环前），回环发生后 map 会跳。

输出：
    <output_root>/<session_name>/session.db   —— RTAB-Map 数据库
    该目录由 open3d_fusion.py / export_rtabmap.sh 消费。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('orbbec_reconstruction')
    rtabmap_params = os.path.join(share, 'config', 'rtabmap_rgbd.yaml')

    output_root = LaunchConfiguration('output_root')

    declared = [
        DeclareLaunchArgument(
            'session_name', default_value='session',
            description='Session folder name under output_root'),
        DeclareLaunchArgument(
            'output_root', default_value='reconstruction_output',
            description='Root directory for all reconstruction sessions'),
        DeclareLaunchArgument(
            'rviz', default_value='true'),
        DeclareLaunchArgument(
            'camera_name', default_value='camera'),
        DeclareLaunchArgument(
            'color_topic', default_value='/camera/color/image_raw',
            description='Verify against `ros2 topic list` before trusting it'),
        DeclareLaunchArgument(
            'depth_topic', default_value='/camera/depth/image_raw',
            description=(
                'With depth_registration:=true some driver versions publish '
                'depth_registered/image_raw instead -- check first')),
        DeclareLaunchArgument(
            'color_info_topic', default_value='/camera/color/camera_info'),
        DeclareLaunchArgument(
            'depth_info_topic', default_value='/camera/depth/camera_info'),
        DeclareLaunchArgument(
            'database_path', default_value='session.db',
            description='Database filename inside the session directory'),
    ]

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            share, 'launch', 'camera.launch.py')),
        launch_arguments={
            'camera_name': LaunchConfiguration('camera_name'),
            'rviz': 'false',
        }.items(),
    )

    # ① RGB-D 同步：把彩色与深度按时间戳打包成同步的 RGB-D。
    #    即便驱动做了硬件对齐（空间对齐），这里仍要做【时间】对齐 ——
    #    方案第 5 节明确禁止"最新 RGB + 最新深度"的无约束拼接。
    rgbd_sync = Node(
        package='rtabmap_sync', executable='rgbd_sync',
        name='rgbd_sync', output='screen',
        parameters=[rtabmap_params, {
            'use_sim_time': False,
            'approx_sync': True,
            'depth_scale': 1.0,
        }],
        remappings=[
            ('rgb/image', LaunchConfiguration('color_topic')),
            ('depth/image', LaunchConfiguration('depth_topic')),
            ('rgb/camera_info', LaunchConfiguration('color_info_topic')),
            ('depth/camera_info', LaunchConfiguration('depth_info_topic')),
        ],
    )

    # ② 里程计：只负责连续帧运动，不做回环。
    rgbd_odometry = Node(
        package='rtabmap_odom', executable='rgbd_odometry',
        name='rgbd_odometry', output='screen',
        parameters=[rtabmap_params, {
            'use_sim_time': False,
            'frame_id': 'camera_link',
            'publish_tf': True,
        }],
        remappings=[
            ('rgb/image', LaunchConfiguration('color_topic')),
            ('depth/image', LaunchConfiguration('depth_topic')),
            ('rgb/camera_info', LaunchConfiguration('color_info_topic')),
        ],
    )

    # ③ RTAB-Map：关键帧、回环检测、全局图优化、数据库。
    #    数据库路径由 launch 定到会话目录，避免默认写 ~/.ros 后找不到。
    rtabmap = Node(
        package='rtabmap_slam', executable='rtabmap',
        name='rtabmap', output='screen',
        parameters=[rtabmap_params, {
            'use_sim_time': False,
            # ⚠️ PathJoinSubstitution 不要再塞 '/'
            #    实测：加显式 '/' 组件会产出绝对路径 "/session.db"
            #    （前面的 output_root/session_name 被吃掉），
            #    rtabmap 于是报 "unable to open database file" 并崩溃。
            #    只列真实路径分量，让 PathJoinSubstitution 自己拼。
            'database_path': PathJoinSubstitution([
                LaunchConfiguration('output_root'),
                LaunchConfiguration('session_name'),
                LaunchConfiguration('database_path')]),
            # ⚠️ 刻意【不传 Mem/IncrementalMemory】。
            #
            # 实测教训：无论传 PythonExpression('true')、ParameterValue(bool)
            # 还是原生 True，rcltabmap 都会抛
            #   InvalidParameterTypeException:
            #   parameter {Mem/IncrementalMemory} is of type {string},
            #   setting it to {bool} is not allowed
            # 并【直接崩掉整个节点】（exit -6）。
            # 该参数在 rtabmap 内部以 INI 字符串形式存在，ROS 侧按 bool 传会冲突。
            #
            # RTAB-Map 的默认就是增量建图（true），所以不传 = 想要的行为，
            # 零收益却换来一个崩溃的风险不值得。
            #
            # 若将来要做"定位模式"，正确做法是写进数据库/INI 配置，
            # 而不是从 launch 传这个参数。
        }],
        remappings=[
            ('rgb/image', LaunchConfiguration('color_topic')),
            ('depth/image', LaunchConfiguration('depth_topic')),
            ('rgb/camera_info', LaunchConfiguration('color_info_topic')),
        ],
    )

    # RTAB-Map 不会创建数据库所在目录；不存在就直接 FATAL 崩溃。
    # 用 mkdir -p 保证会话目录就绪，且放在 rtabmap 启动之前。
    make_session_dir = ExecuteProcess(
        cmd=['mkdir', '-p', PathJoinSubstitution([
            LaunchConfiguration('output_root'),
            LaunchConfiguration('session_name')])],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='reconstruction_rviz',
        output='screen',
        arguments=['-d', os.path.join(share, 'rviz', 'reconstruction.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        *declared,
        camera,
        # 错开启动：相机先出话题，同步/里程计才有东西可订。
        # 里程计早于同步节点启动会一直等不到输入，日志刷屏掩盖真实问题。
        TimerAction(period=3.0, actions=[rgbd_sync]),
        TimerAction(period=5.0, actions=[rgbd_odometry]),
        TimerAction(period=6.0, actions=[make_session_dir, rtabmap]),
        TimerAction(period=8.0, actions=[rviz_node]),
    ])
