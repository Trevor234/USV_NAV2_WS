"""Geometry regressions for ordered mission clipping."""

import math
from types import SimpleNamespace as NS

import pytest

from usv_navigation.route_horizon import horizon_goals


def pose(x, y):
    return NS(pose=NS(position=NS(x=x, y=y, z=0.0),
                      orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0)))


def xy(goals):
    return [(p.pose.position.x, p.pose.position.y) for p in goals]


def test_exit_of_bent_leg_not_skipping_to_later_reentry():
    route = [pose(10.0, 0.0), pose(10.0, 100.0), pose(0.0, 0.0)]
    goals, partial = horizon_goals(pose(0.0, 0.0), route, 25.0)
    assert partial and len(goals) == 2
    assert xy(goals)[0] == (10.0, 0.0)
    assert xy(goals)[1] == pytest.approx((10.0, math.sqrt(525.0)))
    assert goals[-1].pose.orientation.z == pytest.approx(math.sin(math.pi / 4))
    assert xy(route) == [(10.0, 0.0), (10.0, 100.0), (0.0, 0.0)]


def test_boundary_waypoint_is_not_duplicated():
    goals, partial = horizon_goals(pose(0.0, 0.0), [
        pose(25.0, 0.0), pose(200.0, 0.0)], 25.0)
    assert partial and xy(goals) == [(25.0, 0.0)]


def test_all_nearby_goals_preserve_order_and_terminal_orientation():
    route = [pose(10.0, 0.0), pose(10.0, 10.0), pose(-10.0, 10.0)]
    route[-1].pose.orientation.z = 1.0
    route[-1].pose.orientation.w = 0.0
    goals, partial = horizon_goals(pose(0.0, 0.0), route, 25.0)
    assert not partial and xy(goals) == xy(route)
    assert goals[-1].pose.orientation.z == 1.0


def test_disabled_horizon_returns_entire_route():
    route = [pose(200.0, 300.0)]
    goals, partial = horizon_goals(pose(0.0, 0.0), route, 0.0)
    assert not partial and xy(goals) == xy(route)
