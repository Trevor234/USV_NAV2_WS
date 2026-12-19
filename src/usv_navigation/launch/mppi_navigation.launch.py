"""Run only the servers needed for the local rolling path, without a second BT."""

import os
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from usv_navigation.boat_addons import mppi_parameters
import yaml


def configure(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    config = Path(get_package_share_directory('usv_nav2_bringup')) / 'config'
    params, water = mppi_parameters(arg('params_file'), arg('filter_config'), config)
    temp = TemporaryDirectory(prefix='boat_nav2_')
    file = Path(temp.name) / 'mppi.yaml'
    file.write_text(yaml.safe_dump(params))
    # Select the exact binary without overlaying the other usv_perception package.
    filter_node = Path(os.environ['USV_PROJECT_ROOT']) / (
        'mppi_ws/install/usv_perception/lib/usv_perception/water_cloud_filter_node')
    nodes = {
        'planner_server': ('nav2_planner', [('plan', '/nav2/planner_plan')]),
        'controller_server': ('nav2_controller', [
            ('cmd_vel', '/usv/rolling/nav'), ('follow_path', '/usv/rolling/follow_path')]),
        'velocity_smoother': ('usv_nav2_bringup', [
            ('cmd_vel', '/usv/rolling/nav'), ('cmd_vel_smoothed', '/usv/rolling/smoothed')]),
        'collision_monitor': ('nav2_collision_monitor', []),
    }
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: temp.cleanup())])),
        Node(executable=str(filter_node), output='screen', parameters=[water]),
        Node(package='usv_navigation', executable='costmap_3d_markers', output='screen'),
        Node(package='usv_navigation', executable='dynamic_obstacle_tracker', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_dynamic_tracker')),
             parameters=[arg('dynamic_tracker_params_file') or str(
                 Path(arg('params_file')).parent / 'dynamic_obstacle_tracker_real.yaml')]),
        Node(package='usv_navigation', executable='fresh_forecast', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_dynamic_tracker'))),
        Node(package='usv_navigation', executable='rolling_mppi', output='screen',
             parameters=[{'json_missions': arg('json_missions') == 'true',
                          'require_lio_tracking': ParameterValue(
                              LaunchConfiguration('require_lio_tracking'), value_type=bool)}]),
    ]
    for name, (package, remaps) in nodes.items():
        executable = 'stamped_velocity_smoother' if name == 'velocity_smoother' else name
        actions.append(Node(package=package, executable=executable, name=name, output='screen',
                            parameters=[str(file)], remappings=remaps))
    # Give DDS discovery and the sensor TF publishers time to start before
    # lifecycle configuration competes with the driver and CUDA startup.
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'autostart': True, 'node_names': list(nodes)}])
    actions.append(TimerAction(period=3.0, actions=[manager]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('filter_config'),
        DeclareLaunchArgument('dynamic_tracker_params_file', default_value=''),
        DeclareLaunchArgument('enable_dynamic_tracker', default_value='true'),
        DeclareLaunchArgument('json_missions', default_value='false'),
        DeclareLaunchArgument('require_lio_tracking', default_value='false'),
        OpaqueFunction(function=configure),
    ])
