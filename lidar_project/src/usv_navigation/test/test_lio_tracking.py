"""Tracking loss must block planning even while fused odometry stays fresh."""

import copy
import time
from types import SimpleNamespace

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import ComputePathThroughPoses
import pytest
import rclpy
from rclpy.task import Future

from usv_navigation.geodetic_goal_planner import GeodeticGoalPlanner
from usv_navigation.lio_tracking import TrackingHealth


def heartbeat(state='TRACKING', stamp_ns=100_000_000_000, valid=None):
    good = state == 'TRACKING' if valid is None else valid
    msg = DiagnosticArray()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    msg.status = [DiagnosticStatus(name='point_lio/tracking', level=bytes([0 if good else 1]),
        values=[KeyValue(key='state', value=state),
                KeyValue(key='pose_valid', value=str(good).lower()),
                KeyValue(key='map_update_allowed', value=str(good).lower())])]
    return msg


@pytest.mark.parametrize('state', ['INITIALIZING', 'DEGRADED', 'LOST', 'UNKNOWN'])
def test_only_tracking_is_permitted(state):
    health = TrackingHealth()
    assert health.reason(100.)
    health.receive(heartbeat(state), 100_000_000_000, now=100.)
    assert health.reason(100.)


def test_tracking_recovers_from_degraded_but_never_from_lost():
    health = TrackingHealth()
    for state in ['TRACKING', 'DEGRADED', 'TRACKING', 'LOST', 'TRACKING']:
        health.receive(heartbeat(state), 100_000_000_000, now=100.)
        assert bool(health.reason(100.)) == (health.lost or state != 'TRACKING')


def test_fresh_receipt_cannot_hide_stale_timestamp_or_missing_validity_flags():
    health = TrackingHealth()
    health.receive(heartbeat(), 102_000_000_000, now=100.)
    assert health.reason(100.)
    health.receive(heartbeat(), 99_000_000_000, now=100.)
    assert health.reason(100.)
    health.receive(heartbeat(valid=False), 100_000_000_000, now=100.)
    assert health.reason(100.)
    health.receive(heartbeat(), 100_000_000_000, now=100.)
    assert not health.reason(100.)
    assert health.reason(101.01)


def test_dds_byte_level_is_accepted_after_serialization():
    from rclpy.serialization import serialize_message, deserialize_message
    received = deserialize_message(serialize_message(heartbeat()), DiagnosticArray)
    assert received.status[0].level == b'\x00'
    health = TrackingHealth()
    health.receive(received, 100_000_000_000, now=100.)
    assert not health.reason(100.)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(copy.deepcopy(msg))


@pytest.fixture
def planner():
    rclpy.init(args=['--ros-args', '-p', 'require_lio_tracking:=true'], domain_id=199)
    node = GeodeticGoalPlanner()
    node._path_pub = Publisher()
    node._mission_pub = Publisher()
    node._status_pub = Publisher()
    node._client.wait_for_server = lambda **_: True
    node._client.server_is_ready = lambda: True
    node.sent = []
    node._client.send_goal_async = lambda goal: (node.sent.append(goal) or Future())
    goals = PoseArray()
    goals.header.frame_id = 'camera_init'
    goals.header.stamp.sec = 1
    for x in (5., 10.):
        pose = Pose()
        pose.position.x = x
        pose.orientation.w = 1.
        goals.poses.append(pose)
    node._on_goal_poses(goals)
    node._next_waypoint = 1
    odom = Odometry()
    odom.header.frame_id = 'camera_init'
    odom.pose.pose.orientation.w = 1.
    node._on_odom(odom)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def update(node, state):
    node._on_lio_tracking(heartbeat(state, node.get_clock().now().nanoseconds))


def test_planner_retains_mission_but_rejects_late_result_during_loss(planner):
    planner._tick()
    assert not planner.sent  # Missing quality status blocks otherwise fresh odometry.
    update(planner, 'TRACKING')
    planner._tick()
    assert len(planner.sent) == 1
    old_generation = planner._generation
    update(planner, 'DEGRADED')
    assert not planner._path_pub.messages[-1].poses
    assert len(planner._route) == 2 and planner._next_waypoint == 1
    result = Future()
    result.set_result(SimpleNamespace(status=4, result=ComputePathThroughPoses.Result(
        path=Path(header=planner._route[0].header, poses=planner._route))))
    planner._on_result(result, old_generation, None)
    assert not planner._path_pub.messages[-1].poses
    update(planner, 'TRACKING')
    planner._tick()
    assert len(planner.sent) == 2
    assert [p.pose.position.x for p in planner.sent[-1].goals] == [10.]
    planner._on_result(result, old_generation, None)
    assert not planner._path_pub.messages[-1].poses
    update(planner, 'LOST')
    update(planner, 'TRACKING')  # Restarting only Point-LIO must not resume an old datum.
    planner._tick()
    assert len(planner.sent) == 2
    assert planner._next_waypoint == 1


def test_status_timeout_blocks_despite_fresh_fused_odometry(planner):
    update(planner, 'TRACKING')
    planner._tick()
    planner._lio_tracking.received = time.monotonic() - 2.
    planner._tick()
    assert not planner._path_pub.messages[-1].poses
    assert planner._route and planner._next_waypoint == 1
