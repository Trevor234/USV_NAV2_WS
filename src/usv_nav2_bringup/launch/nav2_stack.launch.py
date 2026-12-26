from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from usv_nav2_bringup import param_builder


def configure(context):
    share = Path(get_package_share_directory('usv_nav2_bringup'))
    vehicle_path = LaunchConfiguration('vehicle_params').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    collision_monitor = LaunchConfiguration('enable_collision_monitor').perform(context) == 'true'
    enable_shore_map = LaunchConfiguration('enable_shore_map').perform(context) == 'true'
    enable_dynamic_tracker = (
        LaunchConfiguration('enable_dynamic_tracker').perform(context) == 'true'
    )
    sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    planner = LaunchConfiguration('planner_id').perform(context)
    controller = LaunchConfiguration('controller_id').perform(context)
    ppo_enabled = LaunchConfiguration('ppo_enabled').perform(context)
    gp_enabled = LaunchConfiguration('gp_enabled').perform(context)
    mppi_model = LaunchConfiguration('mppi_motion_model').perform(context)
    mppi_backend = LaunchConfiguration('mppi_backend').perform(context)
    with open(vehicle_path or share / 'config/usv_vehicle_params.yaml', encoding='utf-8') as stream:
        vehicle = yaml.safe_load(stream)

    params, nodes = param_builder.build_nav2_params(
        share,
        vehicle,
        params_file,
        sim_time=sim_time,
        collision_monitor=collision_monitor,
        enable_shore_map=enable_shore_map,
        enable_dynamic_tracker=enable_dynamic_tracker,
        mppi_motion_model=mppi_model,
        mppi_backend=mppi_backend,
        nmpc_ppo_enabled=ppo_enabled,
        nmpc_gp_enabled=gp_enabled,
    )

    working_dir = TemporaryDirectory(prefix='usv_nav2_')
    generated = Path(working_dir.name)
    bt_params = params['bt_navigator']['ros__parameters']
    for action in ('to_pose', 'through_poses'):
        tree_name = f'usv_nav_{action}.xml'
        tree = ElementTree.parse(share / 'behavior_trees' / tree_name)
        tree.find('.//PlannerSelector').set('default_planner', planner)
        tree.find('.//ControllerSelector').set('default_controller', controller)
        tree.write(generated / tree_name, encoding='utf-8')
        bt_params[f'default_nav_{action}_bt_xml'] = str(generated / tree_name)
    config = generated / 'nav2.yaml'
    config.write_text(yaml.safe_dump(params), encoding='utf-8')

    remaps = {
        'controller_server': [('cmd_vel', '/cmd_vel_nav')],
        'behavior_server': [('cmd_vel', '/cmd_vel_nav')],
        'velocity_smoother': [('cmd_vel', '/cmd_vel_nav')],
    }
    if not collision_monitor:
        remaps['velocity_smoother'].append(('cmd_vel_smoothed', '/cmd_vel'))
    gcm = params['global_costmap']['global_costmap']['ros__parameters']
    gcm_w = float(gcm.get('width', 120))
    gcm_h = float(gcm.get('height', 120))
    gcm_res = float(gcm.get('resolution', 0.25))
    plan_r = (
        params.get('planner_server', {})
        .get('ros__parameters', {})
        .get('HybridAStar', {})
        .get('minimum_turning_radius', 'n/a')
    )
    smooth_r = (
        params.get('smoother_server', {})
        .get('ros__parameters', {})
        .get('ConstrainedSmoother', {})
        .get('minimum_turning_radius', 'n/a')
    )
    mppi = params['controller_server']['ros__parameters'].get('FollowPath')
    smoother_params = params['velocity_smoother']['ros__parameters']
    mppi_log = ''
    if mppi:
        mppi_log = (
            f", MPPI cmd_acc=[{mppi.get('ax_min_cmd')}, {mppi.get('ax_max_cmd')}] m/s^2 "
            f"az_cmd={mppi.get('az_max_cmd')} rad/s^2 tau=[{mppi.get('tau_u')}, {mppi.get('tau_r')}] s"
        )
    actions = [
        LogInfo(
            msg=(
                f'[nav2] Effective overlay={params_file or "<base>"}, config={config}, '
                f'global_costmap={gcm_w:g}x{gcm_h:g} m @ {gcm_res:g} m/cell '
                f'(±{gcm_w / 2.0:g} x ±{gcm_h / 2.0:g} m), '
                f'HybridAStar/ConstrainedSmoother R={plan_r}/{smooth_r} m, '
                f'smoother={smoother_params.get("smoothing_frequency")} Hz '
                f'acc={smoother_params.get("max_accel")} dec={smoother_params.get("max_decel")}'
                f'{mppi_log}'
            )
        ),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _context: working_dir.cleanup()),
        ])),
    ]
    actions.extend(
        Node(
            package=package,
            executable='stamped_velocity_smoother' if name == 'velocity_smoother' else name,
            name=name, output='screen',
            parameters=[str(config)], remappings=remaps.get(name, []),
        )
        for name, package in nodes.items()
    )
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{
            'use_sim_time': sim_time, 'autostart': True, 'node_names': list(nodes),
        }],
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_collision_monitor', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('enable_shore_map', default_value='false',
                              choices=['false', 'true']),
        DeclareLaunchArgument('enable_dynamic_tracker', default_value='false',
                              choices=['false', 'true']),
        DeclareLaunchArgument('vehicle_params', default_value=''),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('planner_id', default_value='HybridAStar',
                              choices=['HybridAStar', 'GridAStar2D']),
        DeclareLaunchArgument('controller_id', default_value='FollowPath',
                              choices=['FollowPath', 'FollowPathSafe', 'FollowPathCPU',
                                       'nmpc_controller']),
        DeclareLaunchArgument('ppo_enabled', default_value='',
                              choices=['', 'true', 'false']),
        DeclareLaunchArgument('gp_enabled', default_value='',
                              choices=['', 'true', 'false']),
        DeclareLaunchArgument('mppi_motion_model', default_value='',
                              choices=['', 'lag_diffdrive', 'fossen_3dof']),
        DeclareLaunchArgument('mppi_backend', default_value='',
                              choices=['', 'auto', 'cuda', 'cpu']),
        OpaqueFunction(function=configure),
    ])
