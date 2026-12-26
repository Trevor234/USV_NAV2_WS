"""Build effective ROS parameter dictionaries for the USV bringup stack."""

from copy import deepcopy
import json
from pathlib import Path

import yaml


NAV2_NODES = {
    'controller_server': 'nav2_controller',
    'smoother_server': 'nav2_smoother',
    'planner_server': 'nav2_planner',
    'behavior_server': 'nav2_behaviors',
    'velocity_smoother': 'usv_fcu_bridge',
    'collision_monitor': 'nav2_collision_monitor',
    'bt_navigator': 'nav2_bt_navigator',
    'waypoint_follower': 'nav2_waypoint_follower',
}


def load_yaml(path):
    """Read one YAML file as UTF-8."""
    with Path(path).open(encoding='utf-8') as stream:
        return yaml.safe_load(stream)


def deep_merge(base, overlay):
    """Recursively merge overlay mappings into base without mutating either."""
    merged = deepcopy(base)
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = deep_merge(merged[key], value)
        else:
            merged[key] = deepcopy(value)
    return merged


def _strip_extends(value):
    if isinstance(value, dict):
        return {
            key: _strip_extends(item)
            for key, item in value.items()
            if key != '_extends'
        }
    if isinstance(value, list):
        return [_strip_extends(item) for item in value]
    return value


def load_nav2_overlay(path, *, _stack=()):
    """Load a Nav2 overlay and recursively resolve its top-level _extends."""
    current = Path(path).expanduser()
    resolved = current.resolve()
    if resolved in _stack:
        chain = ' -> '.join(str(item) for item in (*_stack, resolved))
        raise ValueError(f'Nav2 overlay inheritance cycle detected: {chain}')

    raw = load_yaml(current)
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError(f'Nav2 overlay must contain a YAML mapping: {current}')

    extends = raw.get('_extends', [])
    if extends is None:
        parents = []
    elif isinstance(extends, str):
        parents = [extends]
    elif isinstance(extends, list):
        parents = extends
    else:
        raise ValueError(f'Nav2 overlay _extends must be a path or list: {current}')

    merged = {}
    for parent in parents:
        if not isinstance(parent, str) or not parent:
            raise ValueError(f'Nav2 overlay _extends entries must be paths: {current}')
        parent_path = Path(parent).expanduser()
        if not parent_path.is_absolute():
            parent_path = current.parent / parent_path
        parent_overlay = load_nav2_overlay(parent_path, _stack=(*_stack, resolved))
        merged = deep_merge(merged, parent_overlay)

    own = {key: value for key, value in raw.items() if key != '_extends'}
    return _strip_extends(deep_merge(merged, own))


def load_merged_nav2_config(share_dir, params_file=''):
    """Return the base-plus-overlay Nav2 config and the effective overlay."""
    share = Path(share_dir)
    base = load_yaml(share / 'config/nav2/base.yaml') or {}
    overlay = load_nav2_overlay(params_file) if params_file else {}
    return deep_merge(base, overlay), overlay


def build_nav2_params(
    share_dir,
    vehicle,
    params_file,
    *,
    sim_time,
    collision_monitor,
    enable_shore_map,
    enable_dynamic_tracker,
    mppi_motion_model,
    mppi_backend,
    nmpc_ppo_enabled='',
    nmpc_gp_enabled='',
):
    """Compose the effective Nav2 parameter set and active node mapping."""
    share = Path(share_dir)
    params, overlay = load_merged_nav2_config(share, params_file)

    controller_overlay = (
        overlay.get('controller_server', {}).get('ros__parameters', {}) or {}
    )
    mppi_overlay = controller_overlay.get('FollowPath', {}) or {}
    mppi = params['controller_server']['ros__parameters'].get('FollowPath')
    mppi_plugin = mppi_overlay.get('plugin', mppi.get('plugin') if mppi else None)
    if mppi and mppi_plugin == 'usv_mppi_cuda::MppiController':
        hull = vehicle['vehicle']
        kinematics = vehicle['kinematic_limits']
        cruise = vehicle['cruise_safe_limits']
        safety = vehicle['safety']
        mppi.update({
            'mass': hull['mass'],
            'Iz': hull['Iz'],
            'xg': hull['xg'],
            'd_thruster': hull['d_thruster'],
            'half_length': hull['length'] / 2,
            'half_beam': hull['beam'] / 2,
            'vx_min': kinematics['u_min'],
            'vx_max': min(kinematics['u_max'], cruise['u_max']),
            'max_override_speed': min(kinematics['u_max'], safety['max_speed_mps']),
            'wz_max': min(kinematics['r_max'], cruise['r_max']),
            'tau_u': kinematics['tau_u'],
            'tau_r': kinematics['tau_r'],
            'ax_min': -kinematics['du_max'],
            'ax_max': kinematics['du_max'],
            'az_max': kinematics['dr_max'],
            'ax_min_cmd': -cruise['decel_max'],
            'ax_max_cmd': cruise['accel_max'],
            'az_max_cmd': kinematics['dr_max'],
        })
        mppi.update({
            key: value
            for key, value in vehicle['hydrodynamics'].items()
            if isinstance(value, (float, int))
        })
        mppi.update({
            key: vehicle['thruster'][key]
            for key in ('T_max_forward', 'T_max_reverse', 'dT_max')
        })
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
        if mppi_motion_model:
            mppi['motion_model'] = mppi_motion_model
        if mppi_backend:
            mppi['backend'] = mppi_backend

    nmpc_overlay = controller_overlay.get('nmpc_controller', {}) or {}
    nmpc = params['controller_server']['ros__parameters'].get('nmpc_controller')
    nmpc_plugin = nmpc_overlay.get('plugin', nmpc.get('plugin') if nmpc else None)
    if nmpc and nmpc_plugin == 'usv_nmpc_controller::NmpcController':
        hull = vehicle['vehicle']
        kinematics = vehicle['kinematic_limits']
        cruise = vehicle['cruise_safe_limits']
        safety = vehicle['safety']
        nmpc.update({
            'mass': hull['mass'],
            'Iz': hull['Iz'],
            'xg': hull['xg'],
            'd_thruster': hull['d_thruster'],
            'half_length': hull['length'] / 2,
            'half_beam': hull['beam'] / 2,
            'cruise_speed': min(kinematics['u_max'], cruise['u_max']),
            'max_override_speed': min(kinematics['u_max'], safety['max_speed_mps']),
            'wz_max': min(
                kinematics['r_max'],
                params['velocity_smoother']['ros__parameters']['max_velocity'][2],
            ),
            'accel_max': min(
                kinematics['du_max'],
                params['velocity_smoother']['ros__parameters']['max_accel'][0],
            ),
            'curvature_decel_mps2': cruise['decel_max'],
        })
        nmpc.update({
            key: value
            for key, value in vehicle['hydrodynamics'].items()
            if isinstance(value, (float, int))
        })
        nmpc.update({
            key: vehicle['thruster'][key]
            for key in ('T_max_forward', 'T_max_reverse', 'dT_max')
        })
        # MC-1: An operational profile may override behavior toggles/limits only;
        # hull, hydrodynamics, and thruster parameters always come from usv_vehicle_params.yaml.
        for key in (
            'eso_enabled', 'gp_enabled', 'ppo_enabled',
            'approach_distance', 'min_approach_speed',
            'approach_stop_distance', 'wz_max', 'accel_max',
            'curvature_speed_limit_enabled', 'lat_accel_max',
            'curvature_wz_margin', 'min_curvature_speed',
            'curvature_decel_mps2', 'inflation_slowdown_cost',
            'min_inflation_speed_scale',
            'transform_tolerance', 'enable_costmap_collision_check',
            'cruise_speed', 'max_override_speed',
            'cruise_max_reverse_thrust',
        ):
            if key in nmpc_overlay:
                nmpc[key] = nmpc_overlay[key]
        if nmpc_ppo_enabled:
            nmpc['ppo_enabled'] = nmpc_ppo_enabled == 'true'
        if nmpc_gp_enabled:
            nmpc['gp_enabled'] = nmpc_gp_enabled == 'true'

    for costmap in ('local_costmap', 'global_costmap'):
        node_params = params[costmap][costmap]['ros__parameters']
        node_params['footprint'] = json.dumps(vehicle['footprint']['polygon'])
        node_params['use_sim_time'] = sim_time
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
    hold_reverse = vehicle.get('hold_reverse', {})
    if hold_reverse and bool(hold_reverse.get('enabled', False)) and not sim_time:
        smoother_params['hold_reverse_enabled'] = True
        smoother_params['hold_reverse_min_vx'] = -abs(
            float(hold_reverse.get('max_reverse_speed_mps', 0.20))
        )
        smoother_params['hold_reverse_max_accel'] = float(
            hold_reverse.get('smoother_reverse_accel_mps2', 0.15)
        )
        smoother_params['hold_reverse_max_decel'] = -abs(
            float(hold_reverse.get('smoother_reverse_decel_mps2', -0.25))
        )
        smoother_params['hold_reverse_permit_timeout_s'] = float(
            hold_reverse.get('permit_timeout_s', 0.5)
        )
    else:
        smoother_params['hold_reverse_enabled'] = False
        smoother_params['hold_reverse_min_vx'] = 0.0

    contract = load_yaml(share / 'config/nav2/velocity_contract.yaml') or {}
    for name in contract.keys() & NAV2_NODES.keys():
        params[name]['ros__parameters'].update(contract[name]['ros__parameters'])

    return params, nodes


def build_fcu_bridge_params(
    vehicle,
    merged_nav2,
    *,
    output_mode,
    thrust_input_mode,
    require_battery_arg='',
):
    """Project vehicle and Nav2 limits into fcu_bridge_node parameters."""
    smoother = merged_nav2['velocity_smoother']['ros__parameters']
    kinematic = vehicle['kinematic_limits']
    safety = vehicle['safety']
    safety_keys = (
        'state_timeout_s', 'odom_timeout_s', 'cmd_timeout_s', 'geofence_center_x',
        'geofence_center_y', 'geofence_radius', 'max_speed_mps', 'low_battery_v',
        'critical_battery_v', 'battery_timeout_s', 'require_battery',
    )
    bridge = {
        **{key: safety[key] for key in safety_keys},
        'output_mode': output_mode,
        'allowed_fcu_modes': vehicle['mavros_contract']['output_modes'][output_mode][
            'allowed_fcu_modes'
        ],
        'auto_arm': False,
        'auto_mode_switch': False,
        'failsafe_mode': 'report',
        'vx_min': max(kinematic['u_min'], smoother['min_velocity'][0]),
        'vx_max': min(kinematic['u_max'], smoother['max_velocity'][0]),
        'max_override_vx': min(kinematic['u_max'], safety['max_speed_mps']),
        'hold_timeout_s': 1.0,
        'wz_max': min(
            kinematic['r_max'], smoother['max_velocity'][2], -smoother['min_velocity'][2]
        ),
    }

    propulsion = vehicle.get('propulsion_monitor', {})
    if propulsion:
        bridge['propulsion_monitor_enabled'] = bool(propulsion.get('enabled', True))
        bridge['propulsion_fault_triggers_failsafe'] = bool(
            propulsion.get('fault_triggers_failsafe', True)
        )
        for key, value in propulsion.items():
            if key not in ('enabled', 'fault_triggers_failsafe'):
                bridge[f'propulsion_{key}'] = value

    hold_reverse = vehicle.get('hold_reverse', {})
    if hold_reverse:
        bridge['hold_reverse_enabled'] = bool(hold_reverse.get('enabled', False))
        for key in (
            'max_reverse_speed_mps', 'min_reverse_speed_mps', 'soft_derate_speed_mps',
            'max_reverse_rpm', 'min_reverse_pwm', 'permit_timeout_s', 'pitch_lead_s',
            'soft_pitch_nose_up_delta_deg', 'soft_pitch_nose_up_pred_deg',
            'max_pitch_nose_up_delta_deg', 'max_pitch_nose_up_pred_deg',
            'max_pitch_nose_down_delta_deg', 'max_abs_nose_up_pitch_deg',
            'max_abs_nose_down_pitch_deg', 'max_abs_roll_deg',
            'baseline_min_pitch_deg', 'baseline_max_pitch_deg',
            'attitude_trip_persist_s', 'attitude_cooldown_s',
            'settle_pitch_delta_deg', 'settle_pitch_rate_degps', 'settle_duration_s',
        ):
            if key in hold_reverse:
                bridge[f'hold_reverse_{key}'] = hold_reverse[key]

    if output_mode == 'mavros_rc_thrust':
        bridge.update(vehicle['rc_override'])
        bridge.update({
            key: vehicle['thruster'][key]
            for key in ('T_max_forward', 'T_max_reverse', 'dT_max')
        })
        bridge.update({
            key: vehicle['hydrodynamics'][key]
            for key in ('Xu', 'Xuu', 'Nr', 'Nrr')
        })
        bridge.update({
            'd_thruster': vehicle['vehicle']['d_thruster'],
            'thrust_input_mode': thrust_input_mode,
        })
        if hold_reverse and 'max_reverse_thrust_n' in hold_reverse:
            bridge['hold_reverse_max_thrust_n'] = hold_reverse['max_reverse_thrust_n']
        if hold_reverse and 'spin_max_thrust_n' in hold_reverse:
            bridge['spin_max_thrust_n'] = hold_reverse['spin_max_thrust_n']

    if require_battery_arg:
        bridge['require_battery'] = require_battery_arg == 'true'
    return bridge


def build_mission_adapter_params(
    vehicle,
    mission_defaults,
    merged_nav2,
    *,
    auto_pull,
    mission_source,
    enable_ws_gateway,
    ws_bind_address,
    ws_port,
    enable_telemetry,
    telemetry_rate_hz,
    lidar_enabled,
    controller_id='',
):
    """Project vehicle, Nav2, and launch options into mission_adapter_node params."""
    global_cm = merged_nav2['global_costmap']['global_costmap']['ros__parameters']
    global_costmap_width = float(global_cm.get('width', 120))
    global_costmap_height = float(global_cm.get('height', 120))
    safety = vehicle['safety']
    hold_reverse = vehicle.get('hold_reverse', {})

    mission = dict(mission_defaults)
    mission.update({
        'auto_pull': auto_pull,
        'mission_source': mission_source,
        'enable_ws_gateway': enable_ws_gateway,
        'ws_bind_address': ws_bind_address,
        'ws_port': int(ws_port),
        'enable_telemetry': enable_telemetry,
        'telemetry_rate_hz': float(telemetry_rate_hz),
        'min_speed_mps': vehicle['cruise_safe_limits']['v_min'],
        'max_override_speed_mps': min(
            float(mission_defaults.get('max_override_speed_mps', 2.8)),
            float(safety['max_speed_mps']),
        ),
        'geofence_center_x': safety['geofence_center_x'],
        'geofence_center_y': safety['geofence_center_y'],
        'geofence_radius': safety['geofence_radius'],
        'global_costmap_half_width_m': global_costmap_width / 2.0,
        'global_costmap_half_height_m': global_costmap_height / 2.0,
        'battery_low_v': safety['low_battery_v'],
        'battery_critical_v': safety['critical_battery_v'],
    })
    if controller_id:
        mission['standard_controller_id'] = controller_id
    if hold_reverse:
        mission['enable_direct_hold_control'] = True
        mission['hold_reverse_enabled'] = bool(hold_reverse.get('enabled', False))
        mission['hold_reverse_max_speed_mps'] = float(
            hold_reverse.get('max_reverse_speed_mps', 0.20)
        )
        mission['hold_reverse_min_speed_mps'] = float(
            hold_reverse.get('min_reverse_speed_mps', 0.15)
        )
        mission['hold_reverse_max_accel_mps2'] = float(
            hold_reverse.get('max_reverse_accel_mps2', 0.12)
        )
        mission['hold_reverse_max_duration_s'] = float(
            hold_reverse.get('max_reverse_duration_s', 15.0)
        )
        base_rev_dist = float(hold_reverse.get('max_reverse_distance_m', 3.5))
        base_direct_dist = float(hold_reverse.get('max_direct_hold_distance_m', 6.0))
        mission['hold_reverse_max_distance_m'] = (
            min(base_rev_dist, 3.0) if lidar_enabled else base_rev_dist
        )
        mission['hold_direct_max_distance_m'] = (
            min(base_direct_dist, 3.5) if lidar_enabled else base_direct_dist
        )
    return mission
