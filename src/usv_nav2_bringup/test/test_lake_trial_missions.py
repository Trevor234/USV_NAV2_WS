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
    with (PACKAGE_DIR / "config" / "nav2_params_lake_trials.yaml").open(
        encoding="utf-8"
    ) as stream:
        params = yaml.load(stream, Loader=UniqueKeyLoader)

    global_costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert (
        global_costmap["width"],
        global_costmap["height"],
        global_costmap["resolution"],
    ) == (200, 200, 0.25)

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
    assert declared["trial_profile"].choices == ["real_safe", "lake_trials"]

    context = LaunchContext()
    declared["trial_profile"].execute(context)
    declared["params_file"].execute(context)
    assert context.launch_configurations["trial_profile"] == "real_safe"
    assert context.launch_configurations["params_file"] == ""
