import json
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


NAV2_NODES = {
    'controller_server': 'nav2_controller',
    'smoother_server': 'nav2_smoother',
    'planner_server': 'nav2_planner',
    'behavior_server': 'nav2_behaviors',
    'velocity_smoother': 'usv_nav2_bringup',
    'collision_monitor': 'nav2_collision_monitor',
    'bt_navigator': 'nav2_bt_navigator',
    'waypoint_follower': 'nav2_waypoint_follower',
}


def merge(base, overlay):
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value


def configure(context):
    share = Path(get_package_share_directory('usv_nav2_bringup'))
    vehicle_path = LaunchConfiguration('vehicle_params').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    collision_monitor = LaunchConfiguration('enable_collision_monitor').perform(context) == 'true'
    waterline_filtered = LaunchConfiguration('waterline_filtered').perform(context) == 'true'
    enable_shore_map = LaunchConfiguration('enable_shore_map').perform(context) == 'true'
    enable_dynamic_tracker = (
        LaunchConfiguration('enable_dynamic_tracker').perform(context) == 'true'
    )
    sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    planner = LaunchConfiguration('planner_id').perform(context)
    controller = LaunchConfiguration('controller_id').perform(context)
    mppi_model = LaunchConfiguration('mppi_motion_model').perform(context)
    mppi_backend = LaunchConfiguration('mppi_backend').perform(context)
    with (share / 'config/nav2_params_base.yaml').open(encoding='utf-8') as stream:
        params = yaml.safe_load(stream)
    overlay = {}
    if params_file:
        with open(params_file, encoding='utf-8') as stream:
            overlay = yaml.safe_load(stream) or {}
    with open(vehicle_path or share / 'config/usv_vehicle_params.yaml', encoding='utf-8') as stream:
        vehicle = yaml.safe_load(stream)

    controller_overlay = overlay.get('controller_server', {}).get('ros__parameters', {})
    mppi_overlay = controller_overlay.get('FollowPath', {})
    merge(params, overlay)
    mppi = params['controller_server']['ros__parameters'].get('FollowPath')
    mppi_plugin = mppi_overlay.get('plugin', mppi.get('plugin') if mppi else None)
    if mppi and mppi_plugin == 'usv_mppi_cuda::MppiController':
        hull = vehicle['vehicle']
        kinematics = vehicle['kinematic_limits']
        cruise = vehicle['cruise_safe_limits']
        safety = vehicle['safety']
        mppi.update({
            'mass': hull['mass'], 'Iz': hull['Iz'], 'xg': hull['xg'],
            'd_thruster': hull['d_thruster'],
            'half_length': hull['length'] / 2, 'half_beam': hull['beam'] / 2,
            'vx_min': kinematics['u_min'], 'vx_max': min(kinematics['u_max'], cruise['u_max']),
            'max_override_speed': min(kinematics['u_max'], safety['max_speed_mps']),
            'wz_max': min(kinematics['r_max'], cruise['r_max']),
            'tau_u': kinematics['tau_u'], 'tau_r': kinematics['tau_r'],
            'ax_min': -kinematics['du_max'], 'ax_max': kinematics['du_max'],
            'az_max': kinematics['dr_max'],
            'ax_min_cmd': -cruise['decel_max'], 'ax_max_cmd': cruise['accel_max'],
            'az_max_cmd': kinematics['dr_max'],
        })
        mppi.update({key: value for key, value in vehicle['hydrodynamics'].items()
                     if isinstance(value, (float, int))})
        mppi.update({key: vehicle['thruster'][key]
                     for key in ('T_max_forward', 'T_max_reverse', 'dT_max')})
        if sim_time:
            # Match the M1 speed chain and permit the tighter buoy-field turns.
            mppi.update(
                wz_max=min(kinematics['r_max'], 0.45),
                ax_min_cmd=-min(kinematics['du_max'], 0.65),
                ax_max_cmd=min(kinematics['du_max'], 0.60),
                az_max_cmd=min(kinematics['dr_max'], 0.70),
            )
        # An operational profile may override speed/acceleration limits after hull mapping.
        for key in (
            'vx_min', 'vx_max', 'wz_max', 'ax_min', 'ax_max',
            'ax_min_cmd', 'ax_max_cmd', 'az_max_cmd',
        ):
            if key in mppi_overlay:
                mppi[key] = mppi_overlay[key]
        if mppi_model:
            mppi['motion_model'] = mppi_model
        if mppi_backend:
            mppi['backend'] = mppi_backend

    if waterline_filtered:
        from usv_navigation.waterline import (
            configure_obstacle_layer, GUARD_SCAN_TOPIC, obstacle_memory_s,
        )
        memory_s = obstacle_memory_s(vehicle)
        monitor = params['collision_monitor']['ros__parameters']
        if (monitor['observation_sources'] != ['scan'] or monitor['scan']['type'] != 'scan'
                or monitor['scan']['topic'] != '/perception/scan'):
            raise ValueError('Waterline collision monitor requires /perception/scan as its source')
        monitor['scan']['topic'] = GUARD_SCAN_TOPIC

    for costmap in ('local_costmap', 'global_costmap'):
        node_params = params[costmap][costmap]['ros__parameters']
        node_params['footprint'] = json.dumps(vehicle['footprint']['polygon'])
        node_params['use_sim_time'] = sim_time
        if waterline_filtered:
            configure_obstacle_layer(node_params['obstacle_layer'], memory_s=memory_s)
        if not collision_monitor and 'obstacle_layer' in node_params:
            node_params['obstacle_layer']['enabled'] = False
    if enable_dynamic_tracker:
        from usv_navigation.shore_config import enable_forecast_layer
        enable_forecast_layer(params)
    if enable_shore_map:
        from usv_navigation.shore_config import enable_shore_layer
        enable_shore_layer(params, global_frame='map')
    nodes = dict(NAV2_NODES)
    if not collision_monitor:
        nodes.pop('collision_monitor')
    for name in nodes:
        params[name]['ros__parameters']['use_sim_time'] = sim_time
    smoother_params = params['velocity_smoother']['ros__parameters']
    smoother_params['max_override_vx'] = min(
        vehicle['kinematic_limits']['u_max'], vehicle['safety']['max_speed_mps'],
    )
    with (share / 'config/nav2_velocity_contract.yaml').open(encoding='utf-8') as stream:
        contract = yaml.safe_load(stream)
    for name in contract.keys() & NAV2_NODES.keys():
        params[name]['ros__parameters'].update(contract[name]['ros__parameters'])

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
    mppi_log = ''
    if mppi:
        mppi_log = (
            f", MPPI cmd_acc=[{mppi.get('ax_min_cmd')}, {mppi.get('ax_max_cmd')}] m/s^2 "
            f"az_cmd={mppi.get('az_max_cmd')} rad/s^2 tau=[{mppi.get('tau_u')}, {mppi.get('tau_r')}] s"
        )
    actions = [
        LogInfo(
            msg=(
                f'[nav2] Effective overlay={params_file or "<base>"}, '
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
        DeclareLaunchArgument('waterline_filtered', default_value='false', choices=['true', 'false'],
                              description='Both real boat obstacle sources already filter by waterline'),
        DeclareLaunchArgument('enable_shore_map', default_value='false',
                              choices=['false', 'true']),
        DeclareLaunchArgument('enable_dynamic_tracker', default_value='false',
                              choices=['false', 'true']),
        DeclareLaunchArgument('vehicle_params', default_value=''),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('planner_id', default_value='HybridAStar',
                              choices=['HybridAStar', 'GridAStar2D']),
        DeclareLaunchArgument('controller_id', default_value='FollowPath',
                              choices=['FollowPath', 'FollowPathSafe', 'FollowPathCPU']),
        DeclareLaunchArgument('mppi_motion_model', default_value='',
                              choices=['', 'lag_diffdrive', 'fossen_3dof']),
        DeclareLaunchArgument('mppi_backend', default_value='',
                              choices=['', 'auto', 'cuda', 'cpu']),
        OpaqueFunction(function=configure),
    ])
