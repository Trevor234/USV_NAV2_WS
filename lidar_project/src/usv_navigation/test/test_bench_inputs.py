"""Check synthetic-data isolation, coordinate conversion and stale-input gating."""

import time
from types import SimpleNamespace

from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.context import Context
from rclpy.parameter import Parameter

from usv_navigation.bench_inputs import BenchInputs
from usv_navigation.geodesy import lat_lon_to_utm


@pytest.fixture
def node():
    context = Context()
    rclpy.init(context=context, domain_id=196)
    instance = BenchInputs(context=context)
    yield instance
    instance.destroy_node()
    context.shutdown()


def odometry(x=2.0, y=-1.0):
    msg = Odometry()
    msg.header.frame_id = 'camera_init'
    msg.pose.pose.orientation.w = 1.0
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    return msg


def test_rejects_domain_zero_before_publishing():
    context = Context()
    rclpy.init(context=context, domain_id=0)
    try:
        with pytest.raises(RuntimeError, match='separate nonzero ROS domain'):
            BenchInputs(context=context)
    finally:
        context.shutdown()


def test_virtual_fix_tracks_lio_in_metres(node):
    node._on_odom(odometry())
    fix = node._make_fix(node.get_clock().now().to_msg())
    east, north, zone, northern = lat_lon_to_utm(fix.latitude, fix.longitude)
    assert east - node._east == pytest.approx(2.0, abs=0.002)
    assert north - node._north == pytest.approx(-1.0, abs=0.002)
    assert (zone, northern) == (node._zone, node._northern)


def test_missing_stale_and_invalid_lio_withhold_navigation_inputs(node):
    emitted = []
    for attr in ('fix_pub', 'heading_pub', 'state_pub', 'route_pub'):
        setattr(node, attr, SimpleNamespace(publish=emitted.append))
    node._tick()
    assert emitted == []
    invalid = odometry()
    invalid.header.frame_id = 'wrong_frame'
    node._on_odom(invalid)
    assert node._odom is None
    node._on_odom(odometry())
    node._tick()
    assert len(emitted) == 3
    emitted.clear()
    node._last_odom = time.monotonic() - 2.0
    node._tick()
    assert emitted == []


def test_repeated_goal_preserves_mission_identity(node):
    route = node._make_route(node.get_clock().now().to_msg())
    assert node._make_route(node.get_clock().now().to_msg()) is route
    assert route.header.frame_id == 'wgs84'
    assert len(route.poses) == 1
    node.set_parameters([Parameter('goal_x', value=4.0)])
    assert node._make_route(node.get_clock().now().to_msg()) is not route
    node.set_parameters([Parameter('goal_x', value=100.0)])
    assert node._make_route(node.get_clock().now().to_msg()) is None
