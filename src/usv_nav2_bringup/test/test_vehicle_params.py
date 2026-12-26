"""Check the reviewed vehicle snapshot and the Milestone 0 package contracts."""

import math
from pathlib import Path
import re
from xml.etree import ElementTree

import numpy as np
import pytest
import yaml


PACKAGE_DIR = Path(__file__).resolve().parents[1]
SRC_DIR = PACKAGE_DIR.parent
CONFIG_DIR = PACKAGE_DIR / "config"

# Source values are pinned here so tests also work on an isolated Orin checkout.
# Keys moved out of the legacy files retain their original value and type.
EXPECTED = {
    # usv_params.yaml
    "vehicle": {
        "mass": 14.2, "Iz": 2.13, "xg": 0.12, "d_thruster": 0.25,
        "length": 1.21, "beam": 0.62, "draft": 0.10, "height": 0.30,
    },
    "hydrodynamics": {
        "Xu_dot": -2.0, "Yv_dot": -8.0, "Yr_dot": 0.0,
        "Nv_dot": -0.363545, "Nr_dot": -3.41,
        "Xu": -2.272063, "Yv": -2.629019, "Yr": 0.0, "Nv": 0.0, "Nr": -3.105,
        "Xuu": -11.571784, "Yvv": -0.05, "Yrr": 0.0, "Nvv": 0.0, "Nrr": -0.71,
        # mpc_params_B.yaml
        "legacy_nmpc": {
            "control_mode": "dynamic", "output_mode": "rc_override",
            "mpc_dt": 0.2, "horizon": 20, "publish_predicted": True,
            "max_solve_time_ms": 200.0, "odom_timeout_s": 3.0,
            "state_timeout_s": 5.0, "reference_start_offset": 8, "dt": 0.2,
            "Q": [20.0, 20.0, 50.0, 8.0, 1.0, 8.0], "R": [0.05, 0.05],
            "Rd": [0.2, 0.2], "Qf_scale": 8.0,
        },
    },
    # usv_params.yaml and the equivalent thrust bounds/rate in mpc_params_B.yaml
    "thruster": {
        "pwm_min": 1000, "pwm_center": 1500, "pwm_max": 2000,
        "T_max_forward": 25.0, "T_max_reverse": 25.0, "dT_max": 80.0,
    },
    # mpc_params_B.yaml (PWM unified to 1000-2000 us, center 1500 us)
    "rc_override": {
        "rc_steering_channel": 0, "rc_throttle_channel": 2,
        "rc_pwm_min": 1000, "rc_pwm_center": 1500, "rc_pwm_max": 2000,
        "steering_sign": -1.0, "throttle_sign": 1.0,
        "steering_gain": 0.4, "throttle_gain": 0.75,
    },
    # mpc_params_A.yaml (tau_r recalibrated 2026-12-21 to 0.40 s; legacy 1.78 s)
    "kinematic_limits": {
        "u_max": 3.3, "u_min": 0.0, "r_max": 1.25, "du_max": 1.3,
        "dr_max": 1.25, "tau_u": 0.8, "tau_r": 0.40,
        "legacy_mpc": {
            "scheme": "A", "control_mode": "kinematic", "backend": "acados",
            "mpc_dt": 0.2, "horizon": 20, "publish_predicted": True,
            "max_solve_time_ms": 200.0, "dt": 0.2, "Q": [10.0, 10.0, 50.0],
            "R": [1.0, 1.0], "Qf_scale": 10.0, "solution_constraint_tol": 0.005,
        },
    },
    # path_config.yaml
    "cruise_safe_limits": {
        "u_max": 0.8, "r_max": 0.18, "lat_accel_max": 0.12, "accel_max": 0.18,
        "decel_max": 0.25, "v_end": 0.0, "v_min": 0.2,
        "path": {
            "path_resolution": 0.5, "turn_radius": 12.0, "update_rate": 1.0,
            "waypoints_file": "", "path_topic": "/path/reference",
            "profile_topic": "/path/reference_profile",
            "dynamic_waypoints_topic": "/usv/mission/waypoints_local",
            "default_waypoint_radius": 2.0, "enable_curvature_opt": False,
            "curvature_opt_max_iter": 40, "curvature_opt_corridor": 1.0,
        },
    },
    # Hull dimensions and the base_link convention in vrx_model.py / vrx_model.yaml
    "footprint": {
        "frame_id": "base_link", "circumscribed_radius": 0.680,
        "polygon": [[0.605, 0.31], [0.605, -0.31], [-0.605, -0.31], [-0.605, 0.31]],
    },
    # safety_params.yaml (7S LiPo thresholds: 25.2 V low / 24.5 V critical)
    "safety": {
        "geofence_radius": 250.0, "geofence_center_x": 0.0, "geofence_center_y": 0.0,
        "low_battery_v": 25.2, "critical_battery_v": 24.5, "max_solver_failures": 5,
        "state_timeout_s": 3.0, "cmd_timeout_s": 0.5, "odom_timeout_s": 1.0,
        "battery_timeout_s": 3.0, "require_battery": False,
        "max_path_timeout_s": 5.0, "max_speed_mps": 3.0,
        "mpc_status_timeout_s": 1.0, "max_rtl_retries": 10, "failsafe_mode": "report",
    },
    # Milestone 0 contract and mpc_params_B.yaml's FCU state and MANUAL settings
    "mavros_contract": {
        "require_fcu_state": True, "auto_arm": False, "auto_mode_switch": False,
        "plugin_denylist": ["sys_time", "param"], "command_type": "geometry_msgs/msg/TwistStamped",
        "command_frame_id": "base_link",
        "rc_pwm_min": 1000, "rc_pwm_center": 1500, "rc_pwm_max": 2000,
        "output_modes": {
            "mavros_guided_vel": {"allowed_fcu_modes": ["GUIDED"]},
            "mavros_rc_thrust": {"allowed_fcu_modes": ["MANUAL"]},
        },
    },
    # 2026-12-21 water-trial calibrated propulsion fouling / jamming monitor
    "propulsion_monitor": {
        "enabled": True,
        "fault_triggers_failsafe": True,
        "esc_left_index": 0,
        "esc_right_index": 2,
        "rc_out_left_channel": 0,
        "rc_out_right_channel": 2,
        "pwm_center": 1500,
        "forward_pwm_deadband": 20,
        "nominal_voltage_v": 28.0,
        "window_s": 3.0,
        "persist_s": 2.0,
        "clear_s": 1.0,
        "esc_timeout_s": 3.0,
        "min_rpm_for_kq": 1800.0,
        "min_pwm_delta_for_eta": 150.0,
        "warn_min_current_a": 6.0,
        "warn_kq_threshold": 1.35,
        "warn_min_pwm_delta_for_eta": 200.0,
        "warn_eta_v_threshold": 8.8,
        "fault_min_current_a": 8.0,
        "fault_kq_threshold": 1.40,
        "fault_eta_v_threshold": 9.0,
        "straight_max_yaw_rate_radps": 0.20,
        "warn_asym_current_diff_a": 4.5,
        "warn_asym_current_ratio": 3.0,
        "fault_asym_current_diff_a": 10.0,
        "fault_asym_current_ratio": 5.0,
        "stall_min_pwm_delta": 150.0,
        "stall_min_current_a": 4.0,
        "stall_max_rpm": 800.0,
    },
    # 2026-12-22 hold-only speed/RPM/bow-up-guarded micro-reverse contract
    "hold_reverse": {
        "enabled": True,
        "max_reverse_speed_mps": 0.20,
        "min_reverse_speed_mps": 0.15,
        "soft_derate_speed_mps": 0.10,
        "max_reverse_accel_mps2": 0.12,
        "smoother_reverse_accel_mps2": 0.15,
        "smoother_reverse_decel_mps2": -0.25,
        "max_reverse_rpm": 1500.0,
        "min_reverse_pwm": 1360,
        "max_reverse_distance_m": 3.5,
        "max_direct_hold_distance_m": 6.0,
        "max_reverse_duration_s": 15.0,
        "permit_timeout_s": 0.5,
        "pitch_lead_s": 0.25,
        "soft_pitch_nose_up_delta_deg": 2.0,
        "soft_pitch_nose_up_pred_deg": 3.0,
        "max_pitch_nose_up_delta_deg": 3.5,
        "max_pitch_nose_up_pred_deg": 4.5,
        "max_pitch_nose_down_delta_deg": 6.0,
        "max_abs_nose_up_pitch_deg": -15.0,
        "max_abs_nose_down_pitch_deg": 12.0,
        "max_abs_roll_deg": 10.0,
        "baseline_min_pitch_deg": -13.0,
        "baseline_max_pitch_deg": 4.0,
        "attitude_trip_persist_s": 0.10,
        "attitude_cooldown_s": 5.0,
        "settle_pitch_delta_deg": 1.5,
        "settle_pitch_rate_degps": 3.0,
        "settle_duration_s": 1.0,
    },
}

EDGE_PACKAGE_DIRS = {
    "usv_description": ("usv_description", "ament_cmake"),
    "usv_localization": ("usv_localization", "ament_cmake"),
    "usv_perception": ("usv_perception", "ament_cmake"),
    "usv_cloud_filter": ("usv_cloud_filter", "ament_cmake"),
    "point_lio": ("point_lio_ros2", "ament_cmake"),
    "usv_mppi_cuda": ("usv_mppi_cuda", "ament_cmake"),
    "usv_nmpc_controller": ("usv_nmpc_controller", "ament_cmake"),
    "usv_fcu_bridge": ("usv_fcu_bridge", "ament_cmake"),
    "usv_mission_adapter": ("usv_mission_adapter", "ament_cmake"),
    "usv_navigation": ("usv_navigation", "ament_python"),
    "my_mapping_launcher": ("my_mapping_launcher", "ament_cmake"),
    "usv_nav2_bringup": ("usv_nav2_bringup", "ament_cmake"),
}
EDGE_PACKAGES = tuple(EDGE_PACKAGE_DIRS)
SIM_PACKAGE = "usv_sim_bringup"
SIM_DEPENDENCY = re.compile(
    r"gazebo|ignition|sdformat|vrx|usv_sim_bringup"
    r"|(?:^|[-_])(?:lib)?gz(?=[-_\d]|$)"
    r"|^nav2_bringup$|^nav2_minimal_.*_sim$",
    re.IGNORECASE,
)


class UniqueKeyLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep=deep)
        assert len(mapping) == len(node.value), f"Duplicate YAML key at {node.start_mark}"
        return mapping


@pytest.fixture(scope="module")
def params():
    with (CONFIG_DIR / "usv_vehicle_params.yaml").open(encoding="utf-8") as stream:
        return yaml.load(stream, Loader=UniqueKeyLoader)


def assert_exact(actual, expected, path):
    # Keep boolean, integer and double values distinct for typed ROS parameters.
    assert type(actual) is type(expected), f"{path}: expected {type(expected).__name__}"
    if isinstance(expected, dict):
        assert actual.keys() == expected.keys(), path
        for key, value in expected.items():
            assert_exact(actual[key], value, f"{path}.{key}")
    elif isinstance(expected, list):
        assert len(actual) == len(expected), path
        for index, value in enumerate(expected):
            assert_exact(actual[index], value, f"{path}[{index}]")
    else:
        assert actual == expected, path


@pytest.mark.parametrize("section", EXPECTED)
def test_parameter_source_values(params, section):
    assert params.keys() == EXPECTED.keys()
    assert_exact(params[section], EXPECTED[section], section)


def test_damping_is_dissipative_without_cross_coupling(params):
    model = params["hydrodynamics"]
    for coefficient in ("Xu", "Yv", "Nr", "Xuu", "Yvv", "Nrr"):
        assert model[coefficient] < 0.0, coefficient
    for coefficient in ("Yr", "Nv", "Yrr", "Nvv"):
        assert model[coefficient] == 0.0, coefficient


def test_mass_matrix_and_open_loop_stability(params):
    hull = params["vehicle"]
    model = params["hydrodynamics"]
    mass, inertia = hull["mass"], hull["Iz"]
    sway_yaw = mass * hull["xg"]
    rigid_body = np.array([
        [mass, 0.0, 0.0],
        [0.0, mass, sway_yaw],
        [0.0, sway_yaw, inertia],
    ])
    added = -np.array([
        [model["Xu_dot"], 0.0, 0.0],
        [0.0, model["Yv_dot"], model["Yr_dot"]],
        [0.0, model["Nv_dot"], model["Nr_dot"]],
    ])
    total = rigid_body + added
    # The measured cross derivatives differ. For any real z, zᵀ M z is given
    # by the symmetric part; retain the original M in the state equation.
    symmetric_part = (total + total.T) / 2.0
    assert np.all(np.linalg.eigvalsh(symmetric_part) > 0.0), symmetric_part
    # Linearize the unforced velocity dynamics at rest, where quadratic
    # damping and Coriolis forces have zero derivative. D = -diag(Xu,Yv,Nr).
    damping = -np.diag([model["Xu"], model["Yv"], model["Nr"]])
    open_loop = -np.linalg.solve(total, damping)
    eigenvalues = np.linalg.eigvals(open_loop)
    assert np.all(eigenvalues.real < 0.0), eigenvalues


def test_footprint_geometry(params):
    hull = params["vehicle"]
    footprint = params["footprint"]
    xs, ys = zip(*footprint["polygon"])
    length, beam = hull["length"], hull["beam"]
    assert (min(xs), max(xs)) == (-length / 2.0, length / 2.0)
    assert (min(ys), max(ys)) == (-beam / 2.0, beam / 2.0)
    assert max(xs) - min(xs) == pytest.approx(length) and length == 1.21
    assert max(ys) - min(ys) == pytest.approx(beam) and beam == 0.62
    assert (sum(xs), sum(ys)) == (0.0, 0.0)
    assert min(xs) < hull["xg"] == 0.12 < max(xs)
    assert min(ys) < 0.0 < max(ys)
    vertex_radius = max(math.hypot(x, y) for x, y in footprint["polygon"])
    assert footprint["circumscribed_radius"] >= vertex_radius >= math.hypot(length / 2, beam / 2)


def test_cruise_and_safety_limits(params):
    kinematic = params["kinematic_limits"]
    cruise = params["cruise_safe_limits"]
    safety = params["safety"]
    assert 0.0 <= kinematic["u_min"] <= cruise["v_end"] <= cruise["v_min"]
    assert cruise["v_min"] <= cruise["u_max"] <= safety["max_speed_mps"] <= kinematic["u_max"]
    assert 0.0 < cruise["r_max"] <= kinematic["r_max"]
    assert 0.0 < cruise["accel_max"] <= kinematic["du_max"]
    assert 0.0 < cruise["decel_max"] <= kinematic["du_max"]
    assert 0.0 < safety["critical_battery_v"] < safety["low_battery_v"]


def test_rc_pwm_contract(params):
    contract = params["mavros_contract"]
    thruster = params["thruster"]
    rc_override = params["rc_override"]
    expected = (1000, 1500, 2000)
    assert (contract["rc_pwm_min"], contract["rc_pwm_center"], contract["rc_pwm_max"]) == expected
    assert (thruster["pwm_min"], thruster["pwm_center"], thruster["pwm_max"]) == expected
    assert (rc_override["rc_pwm_min"], rc_override["rc_pwm_center"], rc_override["rc_pwm_max"]) == expected


def test_stamped_cmd_vel_on_each_nav2_node(params):
    with (CONFIG_DIR / "nav2/velocity_contract.yaml").open(encoding="utf-8") as stream:
        profile = yaml.load(stream, Loader=UniqueKeyLoader)
    nodes = (
        "controller_server", "behavior_server", "velocity_smoother",
        "collision_monitor", "docking_server",
    )
    assert set(profile) == set(nodes)
    for node in nodes:
        assert profile[node]["ros__parameters"]["enable_stamped_cmd_vel"] is True, node
    assert params["mavros_contract"]["command_frame_id"] == params["footprint"]["frame_id"]


def test_workspace_contains_expected_active_packages():
    manifests = {
        ElementTree.parse(path).getroot().findtext("name"): path.parent.name
        for path in SRC_DIR.glob("*/package.xml")
        if not (path.parent / "COLCON_IGNORE").exists()
    }
    expected = {name: directory for name, (directory, _) in EDGE_PACKAGE_DIRS.items()}
    if not ((SRC_DIR.parent / ".source-head").is_file() and not (SRC_DIR / SIM_PACKAGE).exists()):
        expected[SIM_PACKAGE] = SIM_PACKAGE
    assert manifests == expected
    expected_build_types = {
        name: build_type for name, (_, build_type) in EDGE_PACKAGE_DIRS.items()
    }
    expected_build_types[SIM_PACKAGE] = "ament_cmake"
    for name, directory in manifests.items():
        root = ElementTree.parse(SRC_DIR / directory / "package.xml").getroot()
        assert root.attrib["format"] == "3", name
        assert root.findtext("export/build_type") == expected_build_types[name], name


@pytest.mark.parametrize("package", EDGE_PACKAGES)
def test_edge_package_has_no_simulation_dependencies(package):
    directory, _ = EDGE_PACKAGE_DIRS[package]
    root = ElementTree.parse(SRC_DIR / directory / "package.xml").getroot()
    dependencies = {
        element.text.strip()
        for element in root
        if element.tag == "depend" or element.tag.endswith("_depend")
    }
    forbidden = sorted(name for name in dependencies if SIM_DEPENDENCY.search(name))
    assert not forbidden, f"{package}: simulation dependencies {forbidden}"


def test_mission_params_and_nav2_extensions_respect_safety_contracts(params):
    with (CONFIG_DIR / "mission_params.yaml").open(encoding="utf-8") as stream:
        mission = yaml.load(stream, Loader=UniqueKeyLoader)["mission_adapter"]["ros__parameters"]
    assert mission["default_hold_radius_m"] == 2.5
    assert mission["min_orbit_radius_m"] >= 4.0
    assert params["cruise_safe_limits"]["v_min"] < mission["max_override_speed_mps"] <= params["safety"]["max_speed_mps"]
    assert mission["ws_auth_token_env"] == "USV_MISSION_WS_TOKEN"
    assert "auth_token" not in mission and "password" not in mission
    assert mission["enable_telemetry"] is True
    assert 0.5 <= mission["telemetry_rate_hz"] <= 20.0
    assert mission["telemetry_stale_timeout_s"] > 0.0
    assert mission["battery_cells"] == 7
    assert mission["battery_full_v"] == 29.0
    assert params["safety"]["critical_battery_v"] < params["safety"]["low_battery_v"] < mission["battery_full_v"]

    with (CONFIG_DIR / "hardware/mavros_orin.yaml").open(encoding="utf-8") as stream:
        mavros_cfg = yaml.load(stream, Loader=UniqueKeyLoader)
    assert "gcs_url" not in mavros_cfg["/mavros_node"]["ros__parameters"]
    real_launch = (PACKAGE_DIR / "launch" / "real_orin.launch.py").read_text(encoding="utf-8")
    assert "DeclareLaunchArgument('gcs_url'" not in real_launch
    assert "'gcs_url': ''" in real_launch

    with (CONFIG_DIR / "nav2/base.yaml").open(encoding="utf-8") as stream:
        nav2 = yaml.load(stream, Loader=UniqueKeyLoader)
    ctrl = nav2["controller_server"]["ros__parameters"]
    assert ctrl["speed_limit_topic"] == "speed_limit"
    assert "hold_goal_checker" in ctrl["goal_checker_plugins"]
    assert ctrl["hold_goal_checker"]["xy_goal_tolerance"] < mission["default_hold_radius_m"]
    beh = nav2["behavior_server"]["ros__parameters"]
    assert "spin" in beh["behavior_plugins"]

    bt_dir = PACKAGE_DIR / "behavior_trees"
    for tree_name in ("usv_nav_to_pose.xml", "usv_nav_through_poses.xml"):
        tree = ElementTree.parse(bt_dir / tree_name)
        selector = tree.find(".//GoalCheckerSelector")
        assert selector is not None, tree_name
        assert selector.attrib["topic_name"] == "/goal_checker_selector"
