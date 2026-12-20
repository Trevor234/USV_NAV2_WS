"""Static shore guidance with message-shaped values, no ROS runtime."""

import copy
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from usv_navigation import shore_route
from usv_navigation.route_horizon import horizon_goals
from usv_navigation.shore_route import ShoreRoute


def pose(x, y, yaw=0.0):
    return NS(pose=NS(position=NS(x=x, y=y, z=0.0),
                      orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))


def xy(goal):
    return goal.pose.position.x, goal.pose.position.y


@pytest.fixture
def island():
    # Raster covers x = [80, 180], y = [-60, 60]. A narrow shore at x=120
    # blocks the direct route. There is more room to pass to the south.
    mask = np.zeros((240, 200), dtype=np.uint8)
    mask[90:180, 80:81] = 1
    return ShoreRoute(80.0, -60.0, 0.5, mask)


def test_steer_early_for_land_beyond_rolling_window(island):
    start, end = pose(0.0, 0.0), pose(280.0, 0.0, 1.3)
    goals, partial = island.goals(start, [end], 25.0)
    assert partial and len(goals) == 1
    x, y = xy(goals[0])
    assert math.hypot(x, y) == pytest.approx(25.0)
    assert x > 0 and y < -2.0
    q = goals[0].pose.orientation
    assert 2 * math.atan2(q.z, q.w) == pytest.approx(math.atan2(y, x))
    assert end == pose(280.0, 0.0, 1.3)


def test_prefix_survives_detour_and_later_reentry_is_not_selected(island):
    route = [pose(4.0, 0.0, 1.0), pose(240.0, 0.0, 0.5), pose(8.0, 4.0)]
    original = copy.deepcopy(route)
    goals, partial = island.goals(pose(0.0, 0.0), route, 25.0)
    assert partial and len(goals) == 2
    assert goals[0] == route[0] and goals[0] is not route[0]
    assert math.hypot(*xy(goals[-1])) == pytest.approx(25.0)
    assert xy(goals[-1])[1] < -1.0
    assert route == original


@pytest.mark.parametrize('start,end,radius', [
    (pose(0, 38), pose(400, 38), 25.0),   # Unaffected long leg.
    (pose(110, 0), pose(130, 0, 0.7), 25.0),   # Nearby: Smac owns the detour.
    (pose(0, 0), pose(260, 0), 0.0),   # Horizon disabled.
])
def test_unchanged_clipping_for_unaffected_or_near_goals(island, start, end, radius):
    assert island.goals(start, [end], radius) == horizon_goals(start, [end], radius)


def test_reject_boat_or_any_mission_waypoint_in_exclusion(island):
    invalid = pose(120.25, 3.3)
    with pytest.raises(ValueError, match='boat'):
        island.goals(invalid, [pose(50, 0)], 25.0)
    with pytest.raises(ValueError, match='waypoint 1'):
        island.goals(pose(0, 0), [pose(300, 0), invalid], 25.0)


def test_search_resumes_between_ticks_and_reuses_result(island, monkeypatch):
    monkeypatch.setattr(shore_route, '_SEARCH_BATCH', 50)
    start, route = pose(0, 0), [pose(260, 0)]
    with pytest.raises(ValueError, match='in progress'):
        island.goals(start, route, 25.0)
    for _ in range(100):
        try:
            result = island.goals(start, route, 25.0)
            break
        except ValueError as exc:
            assert 'in progress' in str(exc)
    else:
        pytest.fail('coarse search failed to resume')
    assert island.goals(start, route, 25.0) == result


def test_moving_to_adjacent_cell_reuses_clear_detour(island, monkeypatch):
    route = [pose(120.0, 80.0)]
    first, _ = island.goals(pose(120.0, -52.0), route, 25.0)
    # Re-running a full search would require more than one batch.
    monkeypatch.setattr(shore_route, '_SEARCH_BATCH', 1)
    second, partial = island.goals(pose(120.0, -50.0), route, 25.0)
    assert partial and (xy(first[0])[0] - 120.0) * (xy(second[0])[0] - 120.0) > 0.0


def test_enclosed_far_goal_does_not_fall_back_to_direct_line():
    mask = np.zeros((160, 160), dtype=np.uint8)
    mask[40:121, (40, 120)] = 1
    mask[(40, 120), 40:121] = 1
    shore = ShoreRoute(50.0, -40.0, 0.5, mask)
    for _ in range(2):
        with pytest.raises(ValueError, match='no route'):
            shore.goals(pose(0.0, 0.0), [pose(90.0, 0.0)], 25.0)


@pytest.mark.parametrize('points', [
    [(0, 0), (300, 0)],                     # Both endpoints outside the raster.
    [(120.25, -80), (120.25, 75)],          # Vertical.
    [(90, -50), (90, 10), (190, -30)],      # Only the second leg crosses.
    [(270, 50), (0, -30)],                  # Descending in both axes.
    [(119, -14), (121, -16)],               # Single corner contact.
    [(120.25, 0)],                          # One point inside.
    [(math.nan, 0)],
])
def test_validate_whole_path_rejects_sparse_crossings(island, points):
    with pytest.raises(ValueError):
        island.validate_path(NS(poses=[pose(*p) for p in points]))


def test_clear_segments_despite_overlapping_bounding_box(island):
    points = [(0, 0), (150, -25), (195, 0)]
    island.validate_path(NS(poses=[pose(*p) for p in points]))


def test_validate_path_rejects_hull_overlap_with_clear_centerline(island):
    # Shore starts at y=-15. The centreline is 0.40 m south of it.
    with pytest.raises(ValueError, match='shore exclusion'):
        island.validate_path(NS(poses=[pose(100, -15.4), pose(140, -15.4)]))
    # The same corridor and endpoints farther from shore remain valid.
    island.validate_path(NS(poses=[pose(100, -15.8), pose(140, -15.8)]))


def test_validate_path_keeps_exterior_unmarked(island):
    island.validate_path(NS(poses=[pose(65, -100), pose(70, 100)]))
