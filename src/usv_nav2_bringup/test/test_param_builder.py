"""Unit tests for the shared Nav2 parameter and contract builders."""

from copy import deepcopy
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

from usv_nav2_bringup import contracts, param_builder


@pytest.fixture(scope='module')
def share():
    return Path(get_package_share_directory('usv_nav2_bringup'))


@pytest.fixture(scope='module')
def vehicle(share):
    return param_builder.load_yaml(share / 'config/usv_vehicle_params.yaml')


@pytest.fixture(scope='module')
def mavros_config(share):
    return param_builder.load_yaml(share / 'config/hardware/mavros_orin.yaml')


@pytest.fixture(scope='module')
def mission_defaults(share):
    return param_builder.load_yaml(
        share / 'config/mission_params.yaml'
    )['mission_adapter']['ros__parameters']


def _write_yaml(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
    return path


def _assert_no_extends(value):
    if isinstance(value, dict):
        assert '_extends' not in value
        for item in value.values():
            _assert_no_extends(item)
    elif isinstance(value, list):
        for item in value:
            _assert_no_extends(item)


def test_load_nav2_overlay_single_inheritance(tmp_path):
    parent = _write_yaml(tmp_path / 'parent.yaml', {
        'controller_server': {
            'ros__parameters': {
                'FollowPath': {'vx_max': 0.7, 'wz_max': 0.3},
            },
        },
    })
    child = _write_yaml(tmp_path / 'child.yaml', {
        '_extends': parent.name,
        'controller_server': {
            'ros__parameters': {
                'FollowPath': {'wz_max': 0.4},
            },
        },
    })

    overlay = param_builder.load_nav2_overlay(child)

    follow_path = overlay['controller_server']['ros__parameters']['FollowPath']
    assert follow_path == {'vx_max': 0.7, 'wz_max': 0.4}
    _assert_no_extends(overlay)


def test_load_nav2_overlay_multilevel_inheritance(tmp_path):
    base = _write_yaml(tmp_path / 'base.yaml', {
        'planner_server': {
            'ros__parameters': {
                'HybridAStar': {'minimum_turning_radius': 5.0, 'max_planning_time': 1.5},
            },
        },
    })
    mid = _write_yaml(tmp_path / 'mid.yaml', {
        '_extends': 'base.yaml',
        'planner_server': {
            'ros__parameters': {
                'HybridAStar': {'max_planning_time': 2.5},
            },
        },
    })
    leaf = _write_yaml(tmp_path / 'leaf.yaml', {
        '_extends': mid.name,
        'planner_server': {
            'ros__parameters': {
                'HybridAStar': {'minimum_turning_radius': 3.0},
            },
        },
    })

    overlay = param_builder.load_nav2_overlay(leaf)

    planner = overlay['planner_server']['ros__parameters']['HybridAStar']
    assert planner == {'minimum_turning_radius': 3.0, 'max_planning_time': 2.5}
    _assert_no_extends(overlay)


def test_load_nav2_overlay_parent_list_order(tmp_path):
    first = _write_yaml(tmp_path / 'first.yaml', {
        'velocity_smoother': {
            'ros__parameters': {
                'max_velocity': [0.6, 0.0, 0.3],
                'max_accel': [0.4, 0.0, 0.6],
            },
        },
    })
    second = _write_yaml(tmp_path / 'second.yaml', {
        'velocity_smoother': {
            'ros__parameters': {
                'max_velocity': [0.8, 0.0, 0.45],
            },
        },
    })
    child = _write_yaml(tmp_path / 'child.yaml', {
        '_extends': [first.name, second.name],
        'velocity_smoother': {
            'ros__parameters': {
                'max_accel': [0.5, 0.0, 0.8],
            },
        },
    })

    overlay = param_builder.load_nav2_overlay(child)

    smoother = overlay['velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'] == [0.8, 0.0, 0.45]
    assert smoother['max_accel'] == [0.5, 0.0, 0.8]
    _assert_no_extends(overlay)


def test_load_nav2_overlay_rejects_inheritance_cycle(tmp_path):
    a_path = tmp_path / 'a.yaml'
    b_path = tmp_path / 'b.yaml'
    _write_yaml(a_path, {'_extends': 'b.yaml', 'value': 1})
    _write_yaml(b_path, {'_extends': 'a.yaml', 'value': 2})

    with pytest.raises(ValueError, match='cycle'):
        param_builder.load_nav2_overlay(a_path)


def test_load_nav2_overlay_strips_nested_extends(tmp_path):
    parent = _write_yaml(tmp_path / 'parent.yaml', {
        'section': {'nested': {'_extends': 'ignored', 'value': 1}},
    })
    child = _write_yaml(tmp_path / 'child.yaml', {
        '_extends': parent.name,
        'section': {'nested': {'extra': {'_extends': [], 'value': 2}}},
    })

    overlay = param_builder.load_nav2_overlay(child)

    assert overlay == {
        'section': {'nested': {'value': 1, 'extra': {'value': 2}}},
    }


def test_validate_real_orin_contracts_accepts_valid_configs(vehicle, mavros_config):
    contracts.validate_real_orin_contracts(
        vehicle, mavros_config,
        output_mode='mavros_guided_vel',
        thrust_input_mode='inverse_dynamics',
        controller_id='FollowPath',
    )
    contracts.validate_real_orin_contracts(
        vehicle, mavros_config,
        output_mode='mavros_rc_thrust',
        thrust_input_mode='mppi_thrust',
        controller_id='FollowPath',
    )
    contracts.validate_real_orin_contracts(
        vehicle, mavros_config,
        output_mode='mavros_rc_thrust',
        thrust_input_mode='mppi_thrust',
        controller_id='nmpc_controller',
    )


def test_validate_real_orin_contracts_requires_sys_time_denylist(vehicle, mavros_config):
    bad_mavros = deepcopy(mavros_config)
    bad_mavros['/mavros']['ros__parameters']['plugin_denylist'] = ['param']

    with pytest.raises(ValueError, match='MAVROS must deny sys_time'):
        contracts.validate_real_orin_contracts(
            vehicle, bad_mavros,
            output_mode='mavros_guided_vel',
            thrust_input_mode='inverse_dynamics',
            controller_id='FollowPath',
        )


def test_validate_real_orin_contracts_rejects_bad_pwm_contract(vehicle, mavros_config):
    bad_vehicle = deepcopy(vehicle)
    bad_vehicle['mavros_contract']['rc_pwm_min'] = 1100

    with pytest.raises(ValueError, match='1000/1500/2000 us'):
        contracts.validate_real_orin_contracts(
            bad_vehicle, mavros_config,
            output_mode='mavros_guided_vel',
            thrust_input_mode='inverse_dynamics',
            controller_id='FollowPath',
        )


def test_validate_real_orin_contracts_rejects_thruster_pwm_mismatch(
    vehicle, mavros_config,
):
    bad_vehicle = deepcopy(vehicle)
    bad_vehicle['thruster']['pwm_max'] = 1900

    with pytest.raises(ValueError, match='thruster PWM range must match mavros_contract'):
        contracts.validate_real_orin_contracts(
            bad_vehicle, mavros_config,
            output_mode='mavros_guided_vel',
            thrust_input_mode='inverse_dynamics',
            controller_id='FollowPath',
        )


def test_validate_real_orin_contracts_rejects_rc_override_pwm_mismatch(
    vehicle, mavros_config,
):
    bad_vehicle = deepcopy(vehicle)
    bad_vehicle['rc_override']['rc_pwm_center'] = 1600

    with pytest.raises(ValueError, match='rc_override PWM range must match mavros_contract'):
        contracts.validate_real_orin_contracts(
            bad_vehicle, mavros_config,
            output_mode='mavros_guided_vel',
            thrust_input_mode='inverse_dynamics',
            controller_id='FollowPath',
        )


def test_validate_real_orin_contracts_rejects_unsupported_controller_for_mppi_thrust(
    vehicle, mavros_config,
):
    with pytest.raises(
        ValueError,
        match='mppi_thrust requires controller_id:=FollowPath or nmpc_controller',
    ):
        contracts.validate_real_orin_contracts(
            vehicle, mavros_config,
            output_mode='mavros_rc_thrust',
            thrust_input_mode='mppi_thrust',
            controller_id='FollowPathSafe',
        )


def test_build_nav2_params_projects_nmpc_controller_from_vehicle(share, vehicle):
    base = param_builder.load_yaml(share / 'config/nav2/base.yaml')
    base_params = base['controller_server']['ros__parameters']
    assert 'nmpc_controller' in base_params['controller_plugins']
    assert set(base_params['nmpc_controller']) == {
        'plugin', 'eso_enabled', 'gp_enabled', 'ppo_enabled', 'approach_distance',
        'min_approach_speed', 'approach_stop_distance',
        'curvature_speed_limit_enabled', 'lat_accel_max', 'curvature_wz_margin',
        'min_curvature_speed', 'curvature_decel_mps2', 'inflation_slowdown_cost',
        'min_inflation_speed_scale', 'transform_tolerance',
        'enable_costmap_collision_check', 'cruise_max_reverse_thrust',
    }
    base_nmpc = base_params['nmpc_controller']
    assert base_nmpc['approach_stop_distance'] == 0.50
    assert base_nmpc['curvature_speed_limit_enabled'] is True
    assert base_nmpc['lat_accel_max'] == 0.38
    assert base_nmpc['curvature_wz_margin'] == 0.80
    assert base_nmpc['min_curvature_speed'] == 0.35
    assert base_nmpc['curvature_decel_mps2'] == 0.25
    assert base_nmpc['inflation_slowdown_cost'] == 128
    assert base_nmpc['min_inflation_speed_scale'] == 0.45

    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        '',
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
    )
    nmpc = merged_nav2['controller_server']['ros__parameters']['nmpc_controller']
    hull = vehicle['vehicle']
    kinematics = vehicle['kinematic_limits']
    cruise = vehicle['cruise_safe_limits']
    safety = vehicle['safety']
    smoother = merged_nav2['velocity_smoother']['ros__parameters']
    expected_hydro = {
        'mass': hull['mass'],
        'Iz': hull['Iz'],
        'xg': hull['xg'],
        'd_thruster': hull['d_thruster'],
    }
    expected_hydro.update({
        key: value
        for key, value in vehicle['hydrodynamics'].items()
        if isinstance(value, (float, int))
    })
    assert len(expected_hydro) == 19
    for key, value in expected_hydro.items():
        assert nmpc[key] == value
    assert nmpc['Yr_dot'] == 0.0
    assert nmpc['Nv_dot'] == -0.363545
    assert 'legacy_nmpc' not in nmpc
    assert nmpc['half_length'] == hull['length'] / 2
    assert nmpc['half_beam'] == hull['beam'] / 2
    assert nmpc['cruise_speed'] == min(kinematics['u_max'], cruise['u_max'])
    assert nmpc['max_override_speed'] == min(kinematics['u_max'], safety['max_speed_mps'])
    assert nmpc['wz_max'] == min(kinematics['r_max'], smoother['max_velocity'][2])
    assert nmpc['accel_max'] == min(kinematics['du_max'], smoother['max_accel'][0])
    assert nmpc['curvature_decel_mps2'] == cruise['decel_max']
    for key in ('T_max_forward', 'T_max_reverse', 'dT_max'):
        assert nmpc[key] == vehicle['thruster'][key]
    assert nmpc['plugin'] == 'usv_nmpc_controller::NmpcController'
    assert nmpc['eso_enabled'] is True
    assert nmpc['gp_enabled'] is True
    assert nmpc['ppo_enabled'] is True
    assert nmpc['approach_distance'] == 3.5
    assert nmpc['min_approach_speed'] == 0.25
    assert nmpc['transform_tolerance'] == 0.25
    assert nmpc['enable_costmap_collision_check'] is True
    assert nmpc['cruise_max_reverse_thrust'] == 0.0


def test_build_nav2_params_preserves_nmpc_overlay_overrides(share, vehicle, tmp_path):
    overlay = _write_yaml(tmp_path / 'nmpc_overlay.yaml', {
        'controller_server': {
            'ros__parameters': {
                'nmpc_controller': {
                    'ppo_enabled': False,
                    'gp_enabled': False,
                    'eso_enabled': False,
                    'cruise_speed': 0.55,
                    'cruise_max_reverse_thrust': 3.0,
                    'approach_stop_distance': 0.41,
                    'wz_max': 0.37,
                    'accel_max': 0.29,
                    'curvature_speed_limit_enabled': False,
                    'lat_accel_max': 0.26,
                    'curvature_wz_margin': 0.65,
                    'min_curvature_speed': 0.31,
                    'curvature_decel_mps2': 0.19,
                    'inflation_slowdown_cost': 173,
                    'min_inflation_speed_scale': 0.55,
                },
            },
        },
    })
    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        str(overlay),
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
    )
    nmpc = merged_nav2['controller_server']['ros__parameters']['nmpc_controller']
    assert nmpc['ppo_enabled'] is False
    assert nmpc['gp_enabled'] is False
    assert nmpc['eso_enabled'] is False
    assert nmpc['cruise_speed'] == 0.55
    assert nmpc['cruise_max_reverse_thrust'] == 3.0
    assert nmpc['approach_stop_distance'] == 0.41
    assert nmpc['wz_max'] == 0.37
    assert nmpc['accel_max'] == 0.29
    assert nmpc['curvature_speed_limit_enabled'] is False
    assert nmpc['lat_accel_max'] == 0.26
    assert nmpc['curvature_wz_margin'] == 0.65
    assert nmpc['min_curvature_speed'] == 0.31
    assert nmpc['curvature_decel_mps2'] == 0.19
    assert nmpc['inflation_slowdown_cost'] == 173
    assert nmpc['min_inflation_speed_scale'] == 0.55
    assert nmpc['Nv_dot'] == -0.363545
    assert nmpc['T_max_forward'] == vehicle['thruster']['T_max_forward']
    assert nmpc['T_max_reverse'] == vehicle['thruster']['T_max_reverse']

    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        str(overlay),
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
        nmpc_ppo_enabled='true',
        nmpc_gp_enabled='true',
    )
    nmpc = merged_nav2['controller_server']['ros__parameters']['nmpc_controller']
    assert nmpc['ppo_enabled'] is True
    assert nmpc['gp_enabled'] is True
    assert nmpc['eso_enabled'] is False


def test_build_nav2_params_nmpc_overlay_cannot_override_vehicle_hydro_mc1(
    share, vehicle, tmp_path,
):
    overlay = _write_yaml(tmp_path / 'nmpc_mc1_overlay.yaml', {
        'controller_server': {
            'ros__parameters': {
                'nmpc_controller': {
                    'mass': 99.0,
                    'Iz': 99.0,
                    'Xu': -99.0,
                    'Nv_dot': -99.0,
                    'T_max_forward': 99.0,
                    'dT_max': 999.0,
                    'half_beam': 0.99,
                    'ppo_enabled': False,
                    'cruise_speed': 0.55,
                    'approach_stop_distance': 0.42,
                    'curvature_speed_limit_enabled': False,
                    'inflation_slowdown_cost': 190,
                },
            },
        },
    })
    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        str(overlay),
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
    )
    nmpc = merged_nav2['controller_server']['ros__parameters']['nmpc_controller']
    hull = vehicle['vehicle']
    expected_hull = {
        'mass': hull['mass'],
        'Iz': hull['Iz'],
        'xg': hull['xg'],
        'd_thruster': hull['d_thruster'],
        'half_length': hull['length'] / 2,
        'half_beam': hull['beam'] / 2,
    }
    expected_thruster = {
        key: vehicle['thruster'][key]
        for key in ('T_max_forward', 'T_max_reverse', 'dT_max')
    }
    expected_hydro = {
        key: value
        for key, value in vehicle['hydrodynamics'].items()
        if isinstance(value, (float, int))
    }
    for key, value in {**expected_hull, **expected_hydro, **expected_thruster}.items():
        assert nmpc[key] == value
    assert nmpc['mass'] == hull['mass']
    assert nmpc['Iz'] == hull['Iz']
    assert nmpc['Xu'] == vehicle['hydrodynamics']['Xu']
    assert nmpc['Nv_dot'] == vehicle['hydrodynamics']['Nv_dot']
    assert nmpc['T_max_forward'] == vehicle['thruster']['T_max_forward']
    assert nmpc['dT_max'] == vehicle['thruster']['dT_max']
    assert nmpc['half_beam'] == hull['beam'] / 2
    assert nmpc['ppo_enabled'] is False
    assert nmpc['cruise_speed'] == 0.55
    assert nmpc['approach_stop_distance'] == 0.42
    assert nmpc['curvature_speed_limit_enabled'] is False
    assert nmpc['inflation_slowdown_cost'] == 190


def test_build_nav2_params_large_lake_inherits_lake_trials(share, vehicle):
    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        str(share / 'config/nav2/profiles/large_lake.yaml'),
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
    )
    global_cm = merged_nav2['global_costmap']['global_costmap']['ros__parameters']
    assert (global_cm['width'], global_cm['height']) == (300, 300)
    planner = merged_nav2['planner_server']['ros__parameters']['HybridAStar']
    smoother = merged_nav2['smoother_server']['ros__parameters']['ConstrainedSmoother']
    assert planner['minimum_turning_radius'] == 3.8
    assert smoother['minimum_turning_radius'] == 5.0
    _assert_no_extends(merged_nav2)


def test_build_fcu_bridge_params_matches_merged_nav2(share, vehicle):
    merged_nav2, nodes = param_builder.build_nav2_params(
        share,
        vehicle,
        str(share / 'config/nav2/profiles/real_safe.yaml'),
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
    )
    assert 'velocity_smoother' in nodes

    smoother = merged_nav2['velocity_smoother']['ros__parameters']
    kinematic = vehicle['kinematic_limits']
    safety = vehicle['safety']
    bridge = param_builder.build_fcu_bridge_params(
        vehicle,
        merged_nav2,
        output_mode='mavros_guided_vel',
        thrust_input_mode='inverse_dynamics',
        require_battery_arg='true',
    )

    assert bridge['vx_min'] == max(kinematic['u_min'], smoother['min_velocity'][0])
    assert bridge['vx_max'] == min(kinematic['u_max'], smoother['max_velocity'][0])
    assert bridge['wz_max'] == min(
        kinematic['r_max'], smoother['max_velocity'][2], -smoother['min_velocity'][2]
    )
    assert bridge['max_override_vx'] == smoother['max_override_vx']
    assert bridge['max_override_vx'] == min(kinematic['u_max'], safety['max_speed_mps'])
    assert bridge['state_timeout_s'] == safety['state_timeout_s']
    assert bridge['geofence_radius'] == safety['geofence_radius']
    assert bridge['low_battery_v'] == safety['low_battery_v']
    assert bridge['require_battery'] is True


def test_build_fcu_bridge_params_projects_optional_fallback_thrust_caps(share, vehicle):
    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        str(share / 'config/nav2/profiles/real_safe.yaml'),
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
    )

    vehicle_with_caps = deepcopy(vehicle)
    vehicle_with_caps['hold_reverse']['max_reverse_thrust_n'] = 5.5
    vehicle_with_caps['hold_reverse']['spin_max_thrust_n'] = 7.5
    bridge = param_builder.build_fcu_bridge_params(
        vehicle_with_caps,
        merged_nav2,
        output_mode='mavros_rc_thrust',
        thrust_input_mode='mppi_thrust',
    )
    assert bridge['hold_reverse_max_thrust_n'] == 5.5
    assert bridge['spin_max_thrust_n'] == 7.5

    guided = param_builder.build_fcu_bridge_params(
        vehicle_with_caps,
        merged_nav2,
        output_mode='mavros_guided_vel',
        thrust_input_mode='inverse_dynamics',
    )
    assert 'hold_reverse_max_thrust_n' not in guided
    assert 'spin_max_thrust_n' not in guided

    vehicle_without_caps = deepcopy(vehicle)
    vehicle_without_caps['hold_reverse'].pop('max_reverse_thrust_n', None)
    vehicle_without_caps['hold_reverse'].pop('spin_max_thrust_n', None)
    bridge_without_caps = param_builder.build_fcu_bridge_params(
        vehicle_without_caps,
        merged_nav2,
        output_mode='mavros_rc_thrust',
        thrust_input_mode='mppi_thrust',
    )
    assert 'hold_reverse_max_thrust_n' not in bridge_without_caps
    assert 'spin_max_thrust_n' not in bridge_without_caps


def test_build_mission_adapter_params_matches_merged_nav2(
    share, vehicle, mission_defaults,
):
    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        str(share / 'config/nav2/profiles/real_safe.yaml'),
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
    )
    global_cm = merged_nav2['global_costmap']['global_costmap']['ros__parameters']
    safety = vehicle['safety']
    hold_reverse = vehicle['hold_reverse']

    mission_without_lidar = param_builder.build_mission_adapter_params(
        vehicle,
        mission_defaults,
        merged_nav2,
        auto_pull=True,
        mission_source='json',
        enable_ws_gateway=True,
        ws_bind_address='127.0.0.1',
        ws_port=9000,
        enable_telemetry=True,
        telemetry_rate_hz='5.0',
        lidar_enabled=False,
    )
    assert mission_without_lidar['global_costmap_half_width_m'] == global_cm['width'] / 2.0
    assert mission_without_lidar['global_costmap_half_height_m'] == global_cm['height'] / 2.0
    assert mission_without_lidar['min_speed_mps'] == vehicle['cruise_safe_limits']['v_min']
    assert mission_without_lidar['max_override_speed_mps'] == min(
        mission_defaults['max_override_speed_mps'], safety['max_speed_mps']
    )
    assert mission_without_lidar['geofence_center_x'] == safety['geofence_center_x']
    assert mission_without_lidar['geofence_center_y'] == safety['geofence_center_y']
    assert mission_without_lidar['geofence_radius'] == safety['geofence_radius']
    assert mission_without_lidar['battery_low_v'] == safety['low_battery_v']
    assert mission_without_lidar['battery_critical_v'] == safety['critical_battery_v']
    assert mission_without_lidar['auto_pull'] is True
    assert mission_without_lidar['mission_source'] == 'json'
    assert mission_without_lidar['ws_port'] == 9000
    assert mission_without_lidar['hold_reverse_max_distance_m'] == hold_reverse[
        'max_reverse_distance_m'
    ]
    assert mission_without_lidar['hold_direct_max_distance_m'] == hold_reverse[
        'max_direct_hold_distance_m'
    ]

    mission_with_lidar = param_builder.build_mission_adapter_params(
        vehicle,
        mission_defaults,
        merged_nav2,
        auto_pull=False,
        mission_source='both',
        enable_ws_gateway=False,
        ws_bind_address='0.0.0.0',
        ws_port='8765',
        enable_telemetry=False,
        telemetry_rate_hz=5.0,
        lidar_enabled=True,
    )
    assert mission_with_lidar['hold_reverse_max_distance_m'] == min(
        hold_reverse['max_reverse_distance_m'], 3.0
    )
    assert mission_with_lidar['hold_direct_max_distance_m'] == min(
        hold_reverse['max_direct_hold_distance_m'], 3.5
    )


def test_build_mission_adapter_params_uses_launch_controller_id(
    share, vehicle, mission_defaults,
):
    merged_nav2, _ = param_builder.build_nav2_params(
        share,
        vehicle,
        str(share / 'config/nav2/profiles/real_safe.yaml'),
        sim_time=False,
        collision_monitor=True,
        enable_shore_map=False,
        enable_dynamic_tracker=False,
        mppi_motion_model='lag_diffdrive',
        mppi_backend='auto',
    )
    mission = param_builder.build_mission_adapter_params(
        vehicle,
        mission_defaults,
        merged_nav2,
        auto_pull=False,
        mission_source='both',
        enable_ws_gateway=False,
        ws_bind_address='0.0.0.0',
        ws_port='8765',
        enable_telemetry=False,
        telemetry_rate_hz=5.0,
        lidar_enabled=False,
        controller_id='nmpc_controller',
    )
    assert mission['standard_controller_id'] == 'nmpc_controller'
    assert mission['cautious_controller_id'] == 'FollowPathSafe'
