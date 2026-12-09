"""相机验收启动 —— 只起相机，便于硬件与数据质量检查（阶段 0 / M0）。

设计取舍：

* **不修改厂商驱动源码**（第 4 节）。本文件只做参数转发，转发不到的一律
  不硬塞——以 `ros2 param dump /camera` 的实测结果为准。
* **默认开硬件对齐**（`depth_registration:=true`、`align_mode:=HW`）。
  RGB-D 重建的前提是深度已对齐到彩色；没对齐的深度和彩图放一起会得到
  系统性错位的模型。
* **默认关点云**。点云由 RGB-D 里程计/RTAB-Map 生成，驱动再算一份只是
  白白占用 USB 带宽和 CPU —— 在 Jetson 上 USB 带宽是硬约束。
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared = [
        DeclareLaunchArgument(
            'camera_name', default_value='camera',
            description='Node/base namespace the driver publishes under'),
        DeclareLaunchArgument(
            'depth_registration', default_value='true',
            description=(
                'Align depth to colour. Must stay true for reconstruction: '
                'un-aligned depth produces a systematically offset model')),
        DeclareLaunchArgument(
            'align_mode', default_value='HW',
            description=(
                'HW or SW. Prefer HW; if this device/resolution cannot do HW '
                'alignment, switch to SW and record the cost (plan section 3)')),
        DeclareLaunchArgument(
            'enable_point_cloud', default_value='false',
            description=(
                'Driver-side point cloud. Off by default: the RGB-D pipeline '
                'generates its own, so this only burns USB bandwidth')),
        DeclareLaunchArgument(
            'enable_ir', default_value='false',
            description='IR stream. Off by default to save USB bandwidth'),
        DeclareLaunchArgument(
            'serial_number', default_value='',
            description='Select a specific device; empty = first found'),
        DeclareLaunchArgument('color_width', default_value='640'),
        DeclareLaunchArgument('color_height', default_value='480'),
        DeclareLaunchArgument('color_fps', default_value='30'),
        DeclareLaunchArgument('depth_width', default_value='640'),
        DeclareLaunchArgument('depth_height', default_value='480'),
        DeclareLaunchArgument('depth_fps', default_value='30'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Start RViz with the reconstruction layout'),
    ]

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('orbbec_camera'), 'launch',
            'astra_pro_plus.launch.py'])),
        launch_arguments={
            'camera_name': LaunchConfiguration('camera_name'),
            'depth_registration': LaunchConfiguration('depth_registration'),
            'align_mode': LaunchConfiguration('align_mode'),
            'enable_point_cloud': LaunchConfiguration('enable_point_cloud'),
            'enable_ir': LaunchConfiguration('enable_ir'),
            'serial_number': LaunchConfiguration('serial_number'),
            'color_width': LaunchConfiguration('color_width'),
            'color_height': LaunchConfiguration('color_height'),
            'color_fps': LaunchConfiguration('color_fps'),
            'depth_width': LaunchConfiguration('depth_width'),
            'depth_height': LaunchConfiguration('depth_height'),
            'depth_fps': LaunchConfiguration('depth_fps'),
        }.items(),
    )

    # 延迟起 RViz：RViz 很容易先于 TF/话题就绪启动，结果开局一片空白，
    # 让人误判相机没起来。
    rviz_node = TimerAction(period=5.0, actions=[Node(
        package='rviz2', executable='rviz2', name='reconstruction_rviz',
        output='screen',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('orbbec_reconstruction'), 'rviz',
            'reconstruction.rviz'])],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )])

    return LaunchDescription([*declared, camera, rviz_node])
