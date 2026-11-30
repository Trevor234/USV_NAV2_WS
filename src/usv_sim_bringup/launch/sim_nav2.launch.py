from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def include(package, launch_file, arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / launch_file
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items(),
    )


def launch_sim(context):
    sim = Path(get_package_share_directory('usv_sim_bringup'))
    bringup = Path(get_package_share_directory('usv_nav2_bringup'))
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    vehicle_file = LaunchConfiguration('vehicle_params').perform(context)
    if not vehicle_file:
        vehicle_file = str(bringup / 'config/usv_vehicle_params.yaml')
    with open(vehicle_file, encoding='utf-8') as stream:
        vehicle = yaml.safe_load(stream)
    model = LaunchConfiguration('mppi_motion_model').perform(context)
    controller = LaunchConfiguration('controller_id').perform(context)
    if model == 'fossen_3dof' and controller != 'FollowPath':
        raise ValueError('fossen_3dof simulation requires controller_id:=FollowPath')
    hydro = vehicle['hydrodynamics']
    thruster = vehicle['thruster']
    sim_time = {'use_sim_time': True}

    world = sim / 'worlds/usv_buoy_field.sdf'
    gz_bin = Path(get_package_prefix('ros_gz_sim')) / 'opt/gz_tools_vendor/bin/gz'
    gz = [str(gz_bin), 'sim', '--force-version', '8', '-r', '-v', '3']
    if headless:
        gz.extend(['-s', '--headless-rendering'])
    gz.append(str(world))
    actions = [
        ExecuteProcess(
            cmd=gz, name='gazebo', output='screen', on_exit=Shutdown(),
            additional_env={'GZ_SIM_RESOURCE_PATH': str(sim / 'models')},
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='sim_bridge',
            parameters=[{'config_file': str(sim / 'config/bridge.yaml')}], output='screen',
        ),
        include('usv_description', 'description.launch.py', {
            'use_sim_time': 'true', 'vehicle_params': vehicle_file,
            'lidar_xyz': '0.15 0.0 0.45', 'lidar_rpy': '0.0 0.0 0.0',
        }),
        Node(
            package='usv_localization', executable='odom_tf_bridge_node', output='screen',
            parameters=[sim_time, {'input_odom_topic': '/sim/odometry', 'imu_topic': '/sim/imu'}],
        ),
        Node(
            package='usv_perception', executable='water_cloud_filter_node', output='screen',
            parameters=[sim_time, {'backend': LaunchConfiguration('perception_backend')}],
        ),
    ]
    if LaunchConfiguration('start_navigation').perform(context) == 'true':
        if model == 'fossen_3dof':
            actions.append(Node(
                package='usv_sim_bringup', executable='sim_mppi_thrust.py', output='screen',
                parameters=[sim_time, {key: thruster[key]
                            for key in ('T_max_forward', 'T_max_reverse')}],
            ))
        else:
            actions.append(Node(
                package='usv_fcu_bridge', executable='fcu_bridge_node', output='screen',
                parameters=[sim_time, {
                    'output_mode': 'vrx_thrust',
                    'allowed_fcu_modes': ['SIM'],
                    'd_thruster': vehicle['vehicle']['d_thruster'],
                    'Xu': hydro['Xu'], 'Xuu': hydro['Xuu'],
                    'Nr': hydro['Nr'], 'Nrr': hydro['Nrr'],
                    'T_max_forward': thruster['T_max_forward'],
                    'T_max_reverse': thruster['T_max_reverse'],
                    'dT_max': thruster['dT_max'],
                    'odom_timeout': vehicle['safety']['odom_timeout_s'],
                }],
            ))
        actions.append(include('usv_nav2_bringup', 'nav2_stack.launch.py', {
            'use_sim_time': 'true', 'vehicle_params': vehicle_file,
            'planner_id': LaunchConfiguration('planner_id'),
            'controller_id': controller,
            'mppi_motion_model': model,
            'mppi_backend': LaunchConfiguration('mppi_backend'),
        }))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('planner_id', default_value='HybridAStar',
                              choices=['HybridAStar', 'GridAStar2D']),
        DeclareLaunchArgument('controller_id', default_value='FollowPath',
                              choices=['FollowPath', 'FollowPathSafe', 'FollowPathCPU']),
        DeclareLaunchArgument('mppi_motion_model', default_value='lag_diffdrive',
                              choices=['lag_diffdrive', 'fossen_3dof']),
        DeclareLaunchArgument('mppi_backend', default_value='auto',
                              choices=['auto', 'cuda', 'cpu']),
        DeclareLaunchArgument('perception_backend', default_value='auto',
                              choices=['auto', 'cuda', 'cpu']),
        DeclareLaunchArgument('vehicle_params', default_value=''),
        DeclareLaunchArgument('start_navigation', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=launch_sim),
    ])
