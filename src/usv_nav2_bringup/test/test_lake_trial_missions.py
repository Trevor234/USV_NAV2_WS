"""Validate lake-trial mission JSON, Nav2 lake overlay, BT, and launch wiring."""

import hashlib
import importlib.util
import json
import math
from pathlib import Path
from xml.etree import ElementTree

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml

from usv_nav2_bringup.param_builder import load_nav2_overlay


PACKAGE_DIR = Path(__file__).resolve().parents[1]
MISSIONS_DIR = PACKAGE_DIR / "missions" / "lake_trials"
JSON_DIR = MISSIONS_DIR / "json"
FENCE_DIR = MISSIONS_DIR / "fences"

EXPECTED_ROUTES = (
    "B1_fwd", "B1_rev", "B2_fwd", "B2_rev", "B3_fwd", "B3_rev",
    "B4", "B5", "B6", "B7", "B8", "S1", "S2", "S3", "S4",
)
LAKE_FENCES = {"大湖": "大湖围栏.plan", "小湖": "小湖围栏.plan"}
BIG_LAKE_HOME = (30.88765170565003, 121.89441797878798)
SMALL_LAKE_HOME = (30.888118829597772, 121.89523446596007)
EARTH_RADIUS_M = 6378137.0


class UniqueKeyLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep=deep)
        assert len(mapping) == len(node.value), f"Duplicate YAML key at {node.start_mark}"
        return mapping


def project(origin, point):
    lat0, lon0 = origin
    lat, lon = point
    return (
        math.radians(lon - lon0) * math.cos(math.radians(lat0)) * EARTH_RADIUS_M,
        math.radians(lat - lat0) * EARTH_RADIUS_M,
    )


def load_manifest():
    return json.loads((MISSIONS_DIR / "nav2_routes_manifest.json").read_text(encoding="utf-8"))


def load_fence(lake):
    path = FENCE_DIR / LAKE_FENCES[lake]
    plan = json.loads(path.read_text(encoding="utf-8"))
    polygons = [
        polygon for polygon in plan["geoFence"]["polygons"] if polygon.get("inclusion")
    ]
    assert polygons, lake
    return [project(SMALL_LAKE_HOME, tuple(point)) for point in polygons[0]["polygon"]]


def inside_polygon(point, polygon):
    x, y = point
    inside = False
    previous = len(polygon) - 1
    for current in range(len(polygon)):
        x1, y1 = polygon[current]
        x0, y0 = polygon[previous]
        if ((y1 > y) != (y0 > y)) and (
            x < (x0 - x1) * (y - y1) / (y0 - y1) + x1
        ):
            inside = not inside
        previous = current
    return inside


def test_nav2_routes_manifest_hashes_and_sizes():
    manifest = load_manifest()
    routes = manifest["routes"]
    assert manifest["route_count"] == len(EXPECTED_ROUTES)
    assert manifest["route_count"] == 15
    assert [route["route_id"] for route in routes]
    assert {route["route_id"] for route in routes} == set(EXPECTED_ROUTES)

    manifest_files = {Path(route["json_file"]).name for route in routes}
    assert {path.name for path in JSON_DIR.glob("*.json")} == manifest_files

    for route in routes:
        path = MISSIONS_DIR / route["json_file"]
        data = path.read_bytes()
        assert len(data) == route["json_bytes"], route["route_id"]
        assert len(data) < 65536, route["route_id"]
        assert hashlib.sha256(data).hexdigest() == route["sha256"], route["route_id"]


@pytest.mark.parametrize("route_id", EXPECTED_ROUTES)
def test_lake_trial_mission_matches_lake_contract(route_id):
    manifest = load_manifest()
    route = next(route for route in manifest["routes"] if route["route_id"] == route_id)
    data = json.loads((MISSIONS_DIR / route["json_file"]).read_text(encoding="utf-8"))

    assert data["type"] == "mission", route_id
    assert data["version"] == 1, route_id
    assert data["auto_start"] is False, route_id
    assert data["on_complete"] == "hold", route_id
    assert data["default_speed_mps"] in (0.7, 0.8), route_id

    waypoints = data["waypoints"]
    assert len(waypoints) <= 200, route_id
    assert waypoints, route_id

    fence = load_fence(route["lake"])
    for index, waypoint in enumerate(waypoints):
        assert waypoint["mode"] == "normal", (route_id, index)
        heading = waypoint["heading_deg"]
        assert 0.0 <= heading < 360.0, (route_id, index, heading)

        point = (waypoint["lat"], waypoint["lon"])
        assert inside_polygon(project(SMALL_LAKE_HOME, point), fence), (route_id, index)
        for home in (BIG_LAKE_HOME, SMALL_LAKE_HOME):
            east, north = project(home, point)
            assert math.hypot(east, north) < 250.0, (route_id, index)


def test_nav2_params_lake_trials_overlay():
    with (PACKAGE_DIR / "config" / "nav2" / "profiles" / "lake_trials.yaml").open(
        encoding="utf-8"
    ) as stream:
        params = yaml.load(stream, Loader=UniqueKeyLoader)

    global_costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert (
        global_costmap["width"],
        global_costmap["height"],
        global_costmap["resolution"],
    ) == (300, 300, 0.25)

    smoother = params["smoother_server"]["ros__parameters"]["ConstrainedSmoother"]
    assert smoother["minimum_turning_radius"] == 4.5
    assert smoother["path_downsampling_factor"] == 2
    assert smoother["path_upsampling_factor"] == 2

    tree = ElementTree.parse(
        PACKAGE_DIR / "behavior_trees" / "usv_nav_through_poses.xml"
    )
    smoother_fallbacks = [
        fallback for fallback in tree.findall(".//Fallback")
        if [child.tag for child in fallback] == ["SmoothPath", "SmoothPath"]
    ]
    assert len(smoother_fallbacks) == 1
    smoother_ids = [child.attrib["smoother_id"] for child in smoother_fallbacks[0]]
    assert smoother_ids == ["ConstrainedSmoother", "SimpleSmoother"]

    follow_path = params["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow_path["vx_max"] == 0.80


def test_nav_through_poses_removes_passed_goals_before_fallback():
    tree = ElementTree.parse(
        PACKAGE_DIR / "behavior_trees" / "usv_nav_through_poses.xml"
    )
    rate = tree.find(".//RateController")
    assert rate is not None
    children = list(rate)
    assert len(children) == 1 and children[0].tag == "Sequence"
    sequence_children = list(children[0])
    tags = [child.tag for child in sequence_children]
    assert tags[0] == "RemovePassedGoals"
    fallback_index = tags.index("Fallback")
    assert fallback_index > 0
    assert len(tree.findall(".//RemovePassedGoals")) == 1
    assert float(sequence_children[0].attrib["radius"]) >= 2.0
    assert sequence_children[fallback_index].find(".//RemovePassedGoals") is None


def test_real_usv_launch_declares_trial_profile_and_params_file():
    launch_path = PACKAGE_DIR / "launch" / "real_usv.launch.py"
    spec = importlib.util.spec_from_file_location("real_usv_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()

    declared = {
        entity.name: entity
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert "trial_profile" in declared
    assert "params_file" in declared
    assert declared["trial_profile"].choices == ["real_safe", "lake_trials", "large_lake"]

    context = LaunchContext()
    declared["trial_profile"].execute(context)
    declared["params_file"].execute(context)
    assert context.launch_configurations["trial_profile"] == "real_safe"
    assert context.launch_configurations["params_file"] == ""


def test_nav2_params_large_lake_matches_lake_trials_except_turning_radii():
    lake_path = PACKAGE_DIR / "config" / "nav2" / "profiles" / "lake_trials.yaml"
    large_path = PACKAGE_DIR / "config" / "nav2" / "profiles" / "large_lake.yaml"
    with large_path.open(encoding="utf-8") as stream:
        raw_large = yaml.load(stream, Loader=UniqueKeyLoader)
    assert raw_large == {
        "_extends": "lake_trials.yaml",
        "planner_server": {
            "ros__parameters": {"HybridAStar": {"minimum_turning_radius": 3.8}},
        },
        "smoother_server": {
            "ros__parameters": {"ConstrainedSmoother": {"minimum_turning_radius": 5.0}},
        },
    }
    lake = load_nav2_overlay(lake_path)
    large = load_nav2_overlay(large_path)

    plan_r = large["planner_server"]["ros__parameters"]["HybridAStar"]["minimum_turning_radius"]
    smooth_r = large["smoother_server"]["ros__parameters"]["ConstrainedSmoother"][
        "minimum_turning_radius"
    ]
    assert (plan_r, smooth_r) == (3.8, 5.0)
    assert smooth_r / plan_r <= 1.35

    # Prevent silent parameter drift between small-lake and large-lake overlays.
    large["planner_server"]["ros__parameters"]["HybridAStar"]["minimum_turning_radius"] = (
        lake["planner_server"]["ros__parameters"]["HybridAStar"]["minimum_turning_radius"]
    )
    large["smoother_server"]["ros__parameters"]["ConstrainedSmoother"][
        "minimum_turning_radius"
    ] = lake["smoother_server"]["ros__parameters"]["ConstrainedSmoother"][
        "minimum_turning_radius"
    ]
    assert large == lake


@pytest.mark.parametrize(
    "overlay_name",
    [
        "nav2/profiles/real_safe.yaml",
        "nav2/profiles/lake_trials.yaml",
        "nav2/profiles/large_lake.yaml",
    ],
)
def test_merged_nav2_profiles_enforce_inner_tight_outer_loose_limits(overlay_name):
    def merge_dicts(base, overlay):
        for key, value in overlay.items():
            if isinstance(value, dict) and isinstance(base.get(key), dict):
                merge_dicts(base[key], value)
            else:
                base[key] = value

    with (PACKAGE_DIR / "config" / "nav2" / "base.yaml").open(encoding="utf-8") as stream:
        params = yaml.load(stream, Loader=UniqueKeyLoader)
    overlay = load_nav2_overlay(PACKAGE_DIR / "config" / overlay_name)
    with (PACKAGE_DIR / "config" / "usv_vehicle_params.yaml").open(encoding="utf-8") as stream:
        vehicle = yaml.load(stream, Loader=UniqueKeyLoader)

    mppi_overlay = overlay.get("controller_server", {}).get("ros__parameters", {}).get(
        "FollowPath", {}
    )
    assert "ax_max" not in mppi_overlay and "ax_min" not in mppi_overlay

    merge_dicts(params, overlay)
    kinematics = vehicle["kinematic_limits"]
    cruise = vehicle["cruise_safe_limits"]
    mppi = params["controller_server"]["ros__parameters"]["FollowPath"]
    mppi.update({
        "ax_min": -kinematics["du_max"],
        "ax_max": kinematics["du_max"],
        "az_max": kinematics["dr_max"],
        "ax_min_cmd": -cruise["decel_max"],
        "ax_max_cmd": cruise["accel_max"],
        "az_max_cmd": kinematics["dr_max"],
        "tau_u": kinematics["tau_u"],
        "tau_r": kinematics["tau_r"],
    })
    for key in (
        "vx_min", "vx_max", "wz_max", "ax_min", "ax_max",
        "ax_min_cmd", "ax_max_cmd", "az_max_cmd",
    ):
        if key in mppi_overlay:
            mppi[key] = mppi_overlay[key]

    smoother = params["velocity_smoother"]["ros__parameters"]
    assert smoother["smoothing_frequency"] == 50.0
    assert mppi["ax_max"] == 1.3 and mppi["ax_min"] == -1.3
    assert mppi["tau_r"] == 0.40
    assert mppi["ax_max_cmd"] <= smoother["max_accel"][0]
    assert abs(mppi["ax_min_cmd"]) <= abs(smoother["max_decel"][0])
    assert mppi["az_max_cmd"] <= smoother["max_accel"][2]
    assert abs(mppi["az_max_cmd"]) <= abs(smoother["max_decel"][2])


def test_nav_to_pose_bt_has_goal_consistency_and_three_tier_smoother_fallback():
    tree = ElementTree.parse(PACKAGE_DIR / "behavior_trees" / "usv_nav_to_pose.xml")
    assert tree.find(".//GetPoseFromPath") is not None
    assert tree.find(".//ArePosesNear") is not None
    smoother_fallbacks = [
        fallback for fallback in tree.findall(".//Fallback")
        if [child.tag for child in fallback] == ["SmoothPath", "SmoothPath", "AlwaysSuccess"]
    ]
    assert len(smoother_fallbacks) == 1
    smoother_ids = [
        child.attrib["smoother_id"] for child in smoother_fallbacks[0] if child.tag == "SmoothPath"
    ]
    assert smoother_ids == ["ConstrainedSmoother", "SimpleSmoother"]


def test_collision_monitor_velocity_polygons_and_hold_reverse_contracts():
    with (PACKAGE_DIR / "config" / "nav2" / "base.yaml").open(encoding="utf-8") as stream:
        base = yaml.load(stream, Loader=UniqueKeyLoader)
    with (PACKAGE_DIR / "config" / "usv_vehicle_params.yaml").open(encoding="utf-8") as stream:
        vehicle = yaml.load(stream, Loader=UniqueKeyLoader)

    ctrl = base["controller_server"]["ros__parameters"]
    assert ctrl["hold_goal_checker"]["xy_goal_tolerance"] == 0.7
    assert ctrl["hold_goal_checker"]["xy_goal_tolerance"] > ctrl["FollowPath"]["approach_stop_distance"]

    cm = base["collision_monitor"]["ros__parameters"]
    assert cm["polygons"] == ["Slowdown", "ReverseLimit", "Stop", "ReverseStop"]
    assert cm["Slowdown"]["polygon_pub_topic"] == "slowdown_polygon"
    assert cm["Stop"]["polygon_pub_topic"] == "stop_polygon"
    assert cm["Stop"]["min_points"] == 2
    assert cm["ReverseStop"]["action_type"] == "stop"
    assert cm["ReverseStop"]["min_points"] >= 3
    assert cm["ReverseLimit"]["action_type"] == "limit"
    assert cm["ReverseLimit"]["linear_limit"] > 0.10  # Must exceed ArduRover ATC_STOP_SPEED
    for name in ("Slowdown", "ReverseLimit", "Stop", "ReverseStop"):
        assert cm[name]["type"] == "velocity_polygon"
        assert cm[name]["holonomic"] is False
    # High-speed forward override ceiling must stay within velocity_polygon bounds.
    assert cm["Stop"]["translation_forward"]["linear_max"] >= vehicle["kinematic_limits"]["u_max"]
    assert cm["Slowdown"]["translation_forward"]["linear_max"] >= vehicle["kinematic_limits"]["u_max"]

    # Regular navigation velocity bounds remain strictly non-negative.
    assert base["velocity_smoother"]["ros__parameters"]["min_velocity"][0] == 0.0
    assert vehicle["kinematic_limits"]["u_min"] == 0.0
    hr = vehicle["hold_reverse"]
    assert hr["max_reverse_accel_mps2"] < hr["smoother_reverse_accel_mps2"]
    assert hr["smoother_reverse_decel_mps2"] < 0.0
