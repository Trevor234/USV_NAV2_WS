"""Regressions for the MAVROS -> Nav2 -> MPC handoff, on an isolated ROS domain."""

import copy
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, TransformStamped
from mavros_msgs.msg import GPSRAW, Waypoint, WaypointList
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from nav2_msgs.action import ComputePathThroughPoses
from action_msgs.msg import GoalStatus
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Empty, Float64, String

sys.path.insert(0, str(Path(__file__).parents[1]))

from usv_navigation.geodetic_goal_planner import GeodeticGoalPlanner
from usv_navigation.heading_to_imu import HeadingToImu
from usv_navigation.mavros_adapter import MavrosAdapter
from usv_navigation.path_to_mpc_bridge import PathToMpcBridge
from usv_navigation.target_waypoints_to_goals import TargetWaypointsToGoals


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(copy.deepcopy(msg))


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    config = Path(__file__).parents[1] / 'config/geodetic_io_real.yaml'
    rclpy.init(args=['--ros-args', '--params-file', str(config)], domain_id=191)
    yield
    rclpy.shutdown()


@pytest.fixture
def nodes():
    created = []

    def create(node_type, publishers=()):
        node = node_type()
        for name in publishers:
            setattr(node, name, Publisher())
        if isinstance(node, GeodeticGoalPlanner):
            # These geometry/mission tests have healthy localization. Feed the
            # real gate a heartbeat, as hardware would, including during spins.
            from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

            def tracking():
                msg = DiagnosticArray()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.status = [DiagnosticStatus(name='point_lio/tracking', level=bytes([0]), values=[
                    KeyValue(key='state', value='TRACKING'),
                    KeyValue(key='pose_valid', value='true'),
                    KeyValue(key='map_update_allowed', value='true')])]
                node._on_lio_tracking(msg)

            tracking()
            node.create_timer(0.2, tracking)
        created.append(node)
        return node

    yield create
    for node in reversed(created):
        node.destroy_node()


def pose(x, y=0.0, stamp=10):
    msg = PoseStamped()
    msg.header.frame_id = 'camera_init'
    msg.header.stamp.sec = stamp
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.orientation.w = 1.0
    return msg


def odom(x, speed=0.0):
    msg = Odometry()
    msg.header = pose(x).header
    msg.pose.pose = pose(x).pose
    msg.twist.twist.linear.x = speed
    return msg


def path():
    msg = NavPath()
    msg.header = pose(0).header
    msg.poses = [pose(0), pose(1), pose(2, 1), pose(3, 1)]
    return msg


def costmap(x=-50.0, y=-50.0, width=100, height=100):
    msg = OccupancyGrid()
    msg.header.frame_id = 'camera_init'
    msg.info.origin.position.x = x
    msg.info.origin.position.y = y
    msg.info.origin.orientation.w = 1.0
    msg.info.resolution = 1.0
    msg.info.width = width
    msg.info.height = height
    return msg


def planner(nodes):
    node = nodes(GeodeticGoalPlanner, ('_path_pub', '_status_pub', '_mission_pub'))
    node._on_costmap(costmap())
    node._require_execution = True
    node._on_execution_status(String(data=json.dumps({'state': 'ACTIVE', 'success': True})))
    node._client = SimpleNamespace(
        server_is_ready=lambda: True,
        send_goal_async=lambda goal: Future())
    node._accept_route([pose(10), pose(20)], 'multi-goal')
    return node


def test_gps_volatile_best_effort_input_and_quality_preserved(nodes):
    node = nodes(MavrosAdapter, ('_fix_pub', '_heading_pub', '_status_pub'))
    sub = next(s for s in node.subscriptions if s.topic_name == node._gps_raw_topic)
    assert sub.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
    assert sub.qos_profile.durability == DurabilityPolicy.VOLATILE
    raw = GPSRAW(lat=312000000, lon=1215000000, alt=10000,
                 fix_type=6, h_acc=25, v_acc=40, yaw=9000)
    node._on_gps_raw(raw)
    assert node._fix_pub.messages[-1].latitude == pytest.approx(31.2)
    assert node._fix_pub.messages[-1].position_covariance[0] == pytest.approx(0.025**2)
    assert node._heading_pub.messages[-1].data == pytest.approx(0.0)
    assert node._last_fix_data['fix_type'] == 6


def test_mission_heading_change_republished_and_invalid_route_cleared(nodes):
    node = nodes(MavrosAdapter, ('_route_pub',))
    msg = WaypointList(waypoints=[Waypoint(command=16), Waypoint(
        command=16, x_lat=31.2, y_long=121.5, z_alt=0.0, param4=0.0)])
    node._on_mission(msg)
    node._on_mission(msg)
    assert len(node._route_pub.messages) == 1
    msg.waypoints[1].param4 = 90.0
    node._on_mission(msg)
    assert len(node._route_pub.messages) == 2
    msg.waypoints[1].x_lat = float('nan')
    node._on_mission(msg)
    assert not node._route_pub.messages[-1].poses


def test_late_waypoint_converter_receives_the_retained_mission(nodes):
    adapter = nodes(MavrosAdapter)
    adapter._on_mission(WaypointList(waypoints=[Waypoint(command=16), Waypoint(
        command=16, x_lat=31.2, y_long=121.5, z_alt=0.0)]))
    converter = nodes(TargetWaypointsToGoals, ('_goals_pub',))
    sub = next(s for s in converter.subscriptions if s.topic_name == '/target/geopath')
    assert sub.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
    deadline = time.monotonic() + 3.0
    while converter._last_waypoints is None and time.monotonic() < deadline:
        rclpy.spin_once(converter, timeout_sec=0.05)
    assert converter._last_waypoints is not None
    assert converter._last_waypoints.poses[0].pose.position.latitude == pytest.approx(31.2)


def test_absolute_rtk_yaw_rotated_into_local_world(nodes):
    node = nodes(HeadingToImu, ('_pub',))
    node._local_pub = Publisher()
    transform = TransformStamped()
    transform.header.frame_id = 'camera_init'
    transform.child_frame_id = 'utm'
    transform.transform.rotation.z = math.sin(-math.pi / 4)
    transform.transform.rotation.w = math.cos(-math.pi / 4)
    node._tf.set_transform_static(transform, 'test')
    node._on_heading(Float64(data=math.pi / 2))
    imu = Imu()
    imu.header.frame_id = 'unilidar_imu'
    imu.orientation.w = 1.0
    node._on_imu(imu)
    assert node._pub.messages[-1].orientation.z == pytest.approx(math.sin(math.pi / 4))
    assert node._local_pub.messages[-1].orientation.z == pytest.approx(0.0, abs=1e-12)
    node._heading_time -= 3
    node._on_imu(imu)
    assert len(node._local_pub.messages) == 1


def test_rtk_bow_heading_includes_lidar_mount_once(nodes):
    from usv_navigation.heading_to_imu import _multiply, _quaternion_from_rpy
    node = nodes(HeadingToImu, ('_pub',))
    node._local_pub = Publisher()
    node._heading_body_frame = 'base_link'
    mount = TransformStamped()
    mount.header.frame_id = 'base_link'
    mount.child_frame_id = 'unilidar_imu'
    mount.transform.rotation = _quaternion_from_rpy(0., 0., math.pi / 4)
    datum = TransformStamped()
    datum.header.frame_id = 'camera_init'
    datum.child_frame_id = 'utm'
    datum.transform.rotation = _quaternion_from_rpy(0., 0., -0.6)
    node._tf.set_transform_static(mount, 'test')
    node._tf.set_transform_static(datum, 'test')
    node._on_heading(Float64(data=1.2))
    imu = Imu()
    imu.header.frame_id = 'unilidar_imu'
    # Tilted boat; IMU local yaw is arbitrary and must not replace RTK yaw.
    imu.orientation = _multiply(
        _quaternion_from_rpy(0.1, -0.2, 0.4), mount.transform.rotation)
    imu.angular_velocity.z = 0.3
    node._on_imu(imu)
    for out, yaw in [(node._pub.messages[-1], 1.2),
                     (node._local_pub.messages[-1], 0.6)]:
        # Synthetic heading is already at the boat frame: no second mounting
        # correction in navsat/EKF, including when the boat is tilted.
        body = out.orientation
        expected = _quaternion_from_rpy(0.1, -0.2, yaw)
        assert [body.x, body.y, body.z, body.w] == pytest.approx(
            [expected.x, expected.y, expected.z, expected.w], abs=1e-12)
        assert out.header.frame_id == 'base_link'
        assert out.angular_velocity_covariance[0] == -1.0
        assert out.linear_acceleration_covariance[0] == -1.0


def test_missing_mount_does_not_publish_mislabelled_rtk_heading(nodes):
    node = nodes(HeadingToImu, ('_pub',))
    node._heading_body_frame = 'base_link'
    node._on_heading(Float64(data=0.0))
    imu = Imu()
    imu.header.frame_id = 'unilidar_imu'
    imu.orientation.w = 1.0
    node._on_imu(imu)
    assert not node._pub.messages


def test_replan_excludes_reached_waypoints(nodes):
    node = planner(nodes)
    sent = []
    node._client.send_goal_async = lambda goal: (sent.append(goal) or Future())
    node._on_odom(odom(10, 0.5))
    node._tick()
    assert node._next_waypoint == 1
    assert [p.pose.position.x for p in sent[-1].goals] == [20.0]


def test_reprojection_preserves_progress_and_mission_identity(nodes):
    node = planner(nodes)
    node._on_odom(odom(10, 0.5))
    node._update_progress()
    node._accept_route([pose(10.01), pose(20.01)], 'multi-goal')
    assert node._next_waypoint == 1
    node._accept_route([pose(10, stamp=11), pose(20, stamp=11)], 'multi-goal')
    assert node._next_waypoint == 0


def test_completion_requires_execution_and_stopping_and_does_not_restart(nodes):
    node = planner(nodes)
    node._on_odom(odom(10))
    node._update_progress()
    node._on_odom(odom(20, 1.0))
    node._update_progress()
    assert node._route
    node._on_odom(odom(20))
    node._execution_active = False
    node._update_progress()
    assert node._route
    node._execution_active = True
    node._update_progress()
    assert not node._route
    assert not node._path_pub.messages[-1].poses
    assert 'SUCCEEDED' in node._status_pub.messages[-1].data
    node._accept_route([pose(10.01), pose(20.01)], 'multi-goal')
    assert not node._route


def test_cancel_and_late_action_result_cannot_resurrect_path(nodes):
    node = planner(nodes)
    generation = node._generation
    node._on_cancel(Empty())
    future = Future()
    future.set_result(SimpleNamespace(result=SimpleNamespace(path=path())))
    node._on_result(future, generation, None)
    assert all(not p.poses for p in node._path_pub.messages)
    node._accept_route([pose(10.01), pose(20.01)], 'multi-goal')
    assert not node._route


@pytest.mark.parametrize('terminal', ['CANCELED', 'SUCCEEDED', 'ABORTED'])
def test_lio_loss_does_not_overwrite_terminal_mission_status(nodes, terminal):
    from diagnostic_msgs.msg import DiagnosticArray

    node = planner(nodes)
    if terminal == 'CANCELED':
        node._on_lio_tracking(DiagnosticArray())
        assert node._status_pub.messages[-1].data.startswith('WAITING_LIO')
        node._on_cancel(Empty())
    elif terminal == 'SUCCEEDED':
        for x in (10, 20):
            node._on_odom(odom(x))
            node._update_progress()
    else:
        node._abort_route('invalid route')

    status = node._status_pub.messages[-1].data
    assert status.startswith(terminal)
    node._on_lio_tracking(DiagnosticArray())
    node._tick()
    assert node._status_pub.messages[-1].data == status
    assert not node._route and not node._path_pub.messages[-1].poses


def test_stale_odometry_clears_execution_path(nodes):
    node = planner(nodes)
    node._on_odom(odom(0))
    node._odom_time -= 2
    node._tick()
    assert not node._path_pub.messages[-1].poses
    assert not node._busy


def mission(*latitudes):
    return WaypointList(waypoints=[Waypoint(command=16)] + [
        Waypoint(command=16, frame=3, x_lat=lat, y_long=121.5,
                 param4=float('nan')) for lat in latitudes])


def boat_fix(latitude=31.2, longitude=121.5):
    return NavSatFix(status=NavSatStatus(status=NavSatStatus.STATUS_FIX),
                     latitude=latitude, longitude=longitude)


def test_append_replace_clear_and_identical_mission_is_unchanged(nodes):
    node = nodes(MavrosAdapter, ('_route_pub',))
    node._on_mission(mission(31.2, 31.201))
    original_stamp = copy.deepcopy(node._route_pub.messages[-1].header.stamp)
    # FC progress reports and periodic pulls must not reset the MPC's route.
    same = mission(31.2, 31.201)
    same.current_seq = 2
    node._on_mission(same)
    assert len(node._route_pub.messages) == 1
    node._on_mission(mission(31.2, 31.201, 31.202))
    assert node._route_pub.messages[-1].header.stamp == original_stamp
    assert node._mission_update == 'appended'
    node._on_mission(mission(31.203, 31.204))
    replacement_stamp = copy.deepcopy(node._route_pub.messages[-1].header.stamp)
    assert replacement_stamp != original_stamp
    assert node._mission_update == 'replaced'
    published = len(node._route_pub.messages)
    node._on_mission(mission(31.203, 31.204))
    assert len(node._route_pub.messages) == published
    assert node._route_pub.messages[-1].header.stamp == replacement_stamp
    node._on_mission(WaypointList())
    assert not node._route_pub.messages[-1].poses
    node._on_mission(WaypointList())
    assert not node._route_pub.messages[-1].poses


def test_clear_then_immediate_identical_upload_is_a_new_mission(nodes):
    """Both FC updates arrive before the adapter's executor is scheduled."""
    node = nodes(MavrosAdapter, ('_route_pub',))
    original = mission(31.2, 31.201)
    node._on_mission(original)
    before = node._mission_stamp_ns
    fc = node.create_publisher(WaypointList, node._mission_topic, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic() + 2.0
    while not fc.get_subscription_count() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert fc.get_subscription_count()
    for table in (WaypointList(), original, original):
        fc.publish(table)
        assert fc.wait_for_all_acked(Duration(seconds=1.0))
    deadline = time.monotonic() + 1.0
    while node._mission_revision < 3 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert [len(route.poses) for route in node._route_pub.messages] == [2, 0, 2]
    assert node._mission_stamp_ns > before
    assert node._mission_update == 'replaced'


def test_adapter_has_no_manual_mission_restart_interface(nodes):
    node = nodes(MavrosAdapter)
    assert not node.has_parameter('mission_restart_topic')
    assert all(sub.topic_name != '/mission/restart' for sub in node.subscriptions)


def test_zero_position_in_nav_item_must_not_silently_skip_a_leg(nodes):
    node = nodes(MavrosAdapter, ('_route_pub', '_status_pub'))
    msg = mission(31.2, 31.201)
    msg.waypoints.insert(2, Waypoint(command=178))  # DO_CHANGE_SPEED is not a point.
    node._on_mission(msg)
    assert len(node._route_pub.messages[-1].poses) == 2
    msg.waypoints[2].command = 16
    node._on_mission(msg)
    assert not node._route_pub.messages[-1].poses
    node._publish_status()
    status = json.loads(node._status_pub.messages[-1].data)
    assert status['mission_observation'] == 'rejected'
    assert status['mission_update'] == 'cleared'
    assert '2' in status['mission_error']


def test_mission_status_distinguishes_polls_from_new_revisions(nodes):
    node = nodes(MavrosAdapter, ('_route_pub', '_status_pub'))

    def observe(msg):
        node._on_mission(msg)
        node._publish_status()
        return json.loads(node._status_pub.messages[-1].data)

    original = observe(mission(31.2, 31.201))
    same = mission(31.2, 31.201)
    same.current_seq = 2
    unchanged = observe(same)
    assert unchanged['mission_list_age_s'] >= 0.0
    assert unchanged['mission_observation'] == 'unchanged'
    assert unchanged['mission_update'] == original['mission_update'] == 'replaced'
    assert unchanged['mission_revision'] == original['mission_revision'] == 1
    appended = observe(mission(31.2, 31.201, 31.202))
    assert appended['mission_observation'] == 'appended'
    assert appended['mission_revision'] == 2
    assert appended['mission_id_ns'] == original['mission_id_ns']
    replaced = observe(mission(31.2, 31.203, 31.202))
    assert replaced['mission_revision'] == 3
    assert replaced['mission_id_ns'] != original['mission_id_ns']
    cleared = observe(WaypointList())
    assert cleared['mission_revision'] == 4
    assert observe(WaypointList())['mission_revision'] == 4


@pytest.fixture
def mission_chain(nodes):
    """Forward the adapter and converter outputs to the planner in order."""
    from usv_navigation.geodesy import lat_lon_to_utm

    adapter = nodes(MavrosAdapter, ('_route_pub',))
    converter = nodes(TargetWaypointsToGoals, ('_goals_pub',))
    planner_node = nodes(GeodeticGoalPlanner, (
        '_path_pub', '_status_pub', '_mission_pub'))
    # This test checks complete waypoint order; rolling clipping has its own
    # geometry tests and the real Nav2 integration test.
    planner_node._horizon = 0.0
    sent = []
    planner_node._client = SimpleNamespace(
        server_is_ready=lambda: True,
        send_goal_async=lambda goal: (sent.append(goal) or Future()))
    transform = TransformStamped()
    transform.header.frame_id = 'camera_init'
    transform.child_frame_id = 'utm'
    transform.transform.rotation.w = 1.0
    east, north, _, _ = lat_lon_to_utm(31.2, 121.5)
    transform.transform.translation.x = -east
    transform.transform.translation.y = -north
    converter._tf.set_transform_static(transform, 'test')
    converter._on_boat(boat_fix())

    def deliver(table):
        before = len(adapter._route_pub.messages)
        adapter._on_mission(table)
        for route in adapter._route_pub.messages[before:]:
            goals_before = len(converter._goals_pub.messages)
            converter._on_waypoints(route)
            for goals in converter._goals_pub.messages[goals_before:]:
                planner_node._on_goal_poses(goals)
        return len(adapter._route_pub.messages) - before

    return SimpleNamespace(adapter=adapter, planner=planner_node, deliver=deliver,
                           sent=sent, east=east, north=north)


@pytest.mark.parametrize('new_indices, expected_update, expected_next', [
    ([0, 1, 2], 'unchanged', 1),
    ([0, 1, 2, 3, 4], 'appended', 1),
    ([3, 4], 'replaced', 0),
    ([0, 3, 4], 'replaced', 0),  # Same first point cannot identify a mission.
    ([0, 2], 'replaced', 0),
    ([0, 2, 1], 'replaced', 0),
    ([0, 3, 1, 2], 'replaced', 0),  # Insertion is not a tail append.
    ([], 'cleared', 0),
])
def test_sequence_update_through_converter_preserves_or_resets_progress(
        mission_chain, new_indices, expected_update, expected_next):
    """Exercise FC list -> geodetic conversion -> ordered Nav2 action goals."""
    from usv_navigation.geodesy import lat_lon_to_utm

    adapter, planner_node = mission_chain.adapter, mission_chain.planner
    sent, east, north = mission_chain.sent, mission_chain.east, mission_chain.north
    latitudes = [31.2001 + index * 0.0001 for index in range(5)]

    def deliver(indices):
        return mission_chain.deliver(mission(*(latitudes[index] for index in indices)))

    deliver([0, 1, 2])
    old_route = copy.deepcopy(planner_node._route)
    original_id = planner_node._route_id
    planner_node._on_execution_status(String(data=json.dumps({
        'state': 'ACTIVE', 'success': True})))
    boat = Odometry()
    boat.header = copy.deepcopy(old_route[0].header)
    boat.pose.pose = copy.deepcopy(old_route[0].pose)
    boat.twist.twist.linear.y = 0.5
    planner_node._on_odom(boat)
    planner_node._update_progress()
    assert planner_node._next_waypoint == 1
    # Now travelling between A and B, so a replacement beginning at A must
    # explicitly include A instead of silently keeping the previous progress.
    boat.pose.pose.position.y += 3.0
    planner_node._on_odom(boat)
    planner_node._path_pub.messages.clear()

    count = deliver(new_indices)
    if expected_update == 'unchanged':
        assert count == 0
        assert not planner_node._path_pub.messages
    else:
        assert count == 1
        assert adapter._mission_update == expected_update
        assert planner_node._path_pub.messages
        assert not planner_node._path_pub.messages[-1].poses
    if expected_update == 'cleared':
        assert not planner_node._route
        planner_node._tick()
        assert not sent
        return
    if expected_update in ('unchanged', 'appended'):
        assert planner_node._route_id == original_id
    else:
        assert planner_node._route_id != original_id
    assert planner_node._next_waypoint == expected_next
    planner_node._tick()
    expected_positions = [lat_lon_to_utm(latitudes[index], 121.5)[:2]
                          for index in new_indices[expected_next:]]
    actual_positions = [(p.pose.position.x + east, p.pose.position.y + north)
                        for p in sent[-1].goals]
    assert len(actual_positions) == len(expected_positions)
    for actual, expected in zip(actual_positions, expected_positions):
        assert actual == pytest.approx(expected, abs=1e-6)


@pytest.mark.parametrize('state', ['active', 'cancelled', 'completed'])
@pytest.mark.parametrize('append', [False, True])
def test_invalid_update_then_corrected_prefix_preserves_mission(mission_chain, state, append):
    adapter, node, deliver = mission_chain.adapter, mission_chain.planner, mission_chain.deliver
    initial = mission(31.2001, 31.2002)
    deliver(initial)
    original_id = node._route_id
    node._on_execution_status(String(data='{"state":"ACTIVE","success":true}'))
    for target in node._route[:2 if state == 'completed' else 1]:
        boat = Odometry()
        boat.header, boat.pose.pose = target.header, target.pose
        node._on_odom(boat)
        node._update_progress()
    if state == 'cancelled':
        node._on_cancel(Empty())

    invalid = mission(31.2001, 31.2002, math.nan)
    assert deliver(invalid) == 1
    assert not node._route and not node._path_pub.messages[-1].poses
    assert deliver(invalid) == 0
    corrected = mission(31.2001, 31.2002, 31.2003) if append else initial
    assert deliver(corrected) == 1
    assert adapter._mission_update == ('appended' if append else 'restored')
    assert node._route_id == original_id
    if state == 'cancelled' or (state == 'completed' and not append):
        assert not node._route
    else:
        assert len(node._route) == (3 if append else 2)
        assert node._next_waypoint == (2 if state == 'completed' else 1)
    assert deliver(corrected) == 0


@pytest.mark.parametrize('clear', [False, True])
def test_replacement_after_invalid_update_starts_new_mission(mission_chain, clear):
    node, deliver = mission_chain.planner, mission_chain.deliver
    initial = mission(31.2001, 31.2002)
    deliver(initial)
    original_id = node._route_id
    node._on_cancel(Empty())
    deliver(mission(31.2001, math.nan))
    if clear:
        deliver(WaypointList())
    deliver(initial if clear else mission(31.2004, 31.2005))
    assert node._route and node._route_id != original_id
    assert node._next_waypoint == 0


def test_first_empty_download_clears_stale_downstream_route_after_adapter_restart(nodes):
    node = nodes(MavrosAdapter, ('_route_pub',))
    node._on_mission(WaypointList())
    node._on_mission(WaypointList())
    assert len(node._route_pub.messages) == 1
    assert not node._route_pub.messages[-1].poses


def test_append_preserves_progress_but_new_identity_restarts_identical_points(nodes):
    node = planner(nodes)
    node._on_odom(odom(10, 0.5))
    node._update_progress()
    node._accept_route([pose(10), pose(20), pose(200)], 'multi-goal')
    assert node._next_waypoint == 1
    assert len(node._mission_pub.messages[-1].poses) == 4  # Start plus mission goals.
    assert not node._path_pub.messages[-1].poses
    node._accept_route([pose(10, stamp=11), pose(20, stamp=11),
                        pose(200, stamp=11)], 'multi-goal')
    assert node._next_waypoint == 0


def test_append_after_completion_resumes_tail_but_cancel_remains_cancelled(nodes):
    node = planner(nodes)
    node._on_odom(odom(10))
    node._update_progress()
    node._on_odom(odom(20))
    node._update_progress()
    assert not node._route
    node._accept_route([pose(10), pose(20), pose(100)], 'multi-goal')
    assert node._next_waypoint == 2
    node._on_cancel(Empty())
    node._accept_route([pose(10), pose(20), pose(100), pose(200)], 'multi-goal')
    assert not node._route


def test_distant_mission_kept_whole_local_goal_advances_and_never_completes_it(nodes):
    node = planner(nodes)
    sent = []
    node._client.send_goal_async = lambda goal: (sent.append(goal) or Future())
    node._accept_route([pose(10), pose(200), pose(300)], 'multi-goal')
    node._on_odom(odom(0))
    node._tick()
    assert [p.pose.position.x for p in sent[-1].goals] == [10.0, 25.0]
    assert [p.pose.position.x for p in node._mission_pub.messages[-1].poses] == [
        0.0, 10.0, 200.0, 300.0]
    node._on_odom(odom(10, 0.5))
    node._tick()
    assert node._next_waypoint == 1
    assert [p.pose.position.x for p in sent[-1].goals] == [35.0]
    node._on_odom(odom(35, 0.5))
    node._on_costmap(costmap(x=-15.0))
    node._cancel_active_goal()
    node._tick()
    assert node._next_waypoint == 1  # Temporary target is not a mission point.
    assert sent[-1].goals[-1].pose.position.x == pytest.approx(60.0)


def test_local_goal_respects_costmap_bounds_and_stale_map_clears_path(nodes):
    node = planner(nodes)
    node._accept_route([pose(200)], 'multi-goal')
    node._on_odom(odom(0))
    node._on_costmap(costmap(x=-10.0, y=-10.0, width=20, height=20))
    selected, partial = node._local_goals()
    assert partial
    assert selected[-1].pose.position.x == pytest.approx(8.0)
    node._busy = True
    node._costmap_time -= 4.0
    generation = node._generation
    node._tick()
    assert not node._busy and node._generation > generation
    assert not node._path_pub.messages[-1].poses
    assert node._route


def test_planning_failure_retains_mission_but_clears_reference_and_retries(nodes):
    node = planner(nodes)
    node._on_odom(odom(0))
    node._path_pub.publish(path())
    result = ComputePathThroughPoses.Result()
    result.error_code = result.NO_VALID_PATH
    result.error_msg = 'blocked'
    future = Future()
    future.set_result(SimpleNamespace(status=GoalStatus.STATUS_ABORTED, result=result))
    node._on_result(future, node._generation, None)
    assert node._route and not node._path_pub.messages[-1].poses
    assert 'BLOCKED' in node._status_pub.messages[-1].data
    sent = []
    node._client.send_goal_async = lambda goal: (sent.append(goal) or Future())
    node._retry_at = 0.0
    node._tick()
    assert sent


def test_missing_planner_clears_old_path_and_retries_from_next_waypoint(nodes):
    node = planner(nodes)
    node._on_odom(odom(10., 0.5))
    node._path_pub.publish(path())
    node._client.server_is_ready = lambda: False
    node._tick()
    assert not node._path_pub.messages[-1].poses
    assert 'planner unavailable' in node._status_pub.messages[-1].data
    assert node._route and node._next_waypoint == 1 and not node._busy
    assert node._retry_at > time.monotonic()
    sent = []
    node._client.server_is_ready = lambda: True
    node._client.send_goal_async = lambda goal: (sent.append(goal) or Future())
    node._retry_at = 0.0
    node._tick()
    assert [p.pose.position.x for p in sent[-1].goals] == [20.]


def test_replaced_mission_ignores_old_successful_planner_result(nodes):
    node = planner(nodes)
    old_generation = node._generation
    node._accept_route([pose(300, stamp=11)], 'multi-goal')
    node._busy = True
    result = ComputePathThroughPoses.Result()
    result.path = path()
    future = Future()
    future.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=result))
    node._on_result(future, old_generation, None)
    assert node._busy
    assert all(not message.poses for message in node._path_pub.messages)


@pytest.mark.parametrize('waiting_for', ['acceptance', 'result'])
@pytest.mark.parametrize('change', ['append', 'replace', 'clear', 'cancel'])
def test_mission_change_during_nav2_request(nodes, waiting_for, change):
    node = planner(nodes)
    node._on_odom(odom(0))
    requests = []
    cancelled = []

    def send(goal):
        response = Future()
        requests.append((goal, response))
        return response

    node._client.send_goal_async = send
    node._tick()
    old_response = requests[0][1]
    old_result = Future()
    old_handle = SimpleNamespace(
        accepted=True, cancel_goal_async=lambda: cancelled.append('old'),
        get_result_async=lambda: old_result)
    if waiting_for == 'result':
        old_response.set_result(old_handle)
    if change == 'append':
        node._accept_route([pose(10), pose(20), pose(23)], 'multi-goal')
    elif change == 'replace':
        node._accept_route([pose(17, stamp=11)], 'multi-goal')
    elif change == 'clear':
        node._on_goal_poses(PoseArray())
    else:
        node._on_cancel(Empty())
    node._tick()
    active = change in ('append', 'replace')
    assert len(requests) == (2 if active else 1)
    if active:
        current_goal, current_response = requests[-1]
        assert current_goal.goals[-1].pose.position.x == (23 if change == 'append' else 17)
        current_result = Future()
        current_handle = SimpleNamespace(accepted=True, get_result_async=lambda: current_result)
        current_response.set_result(current_handle)
    if waiting_for == 'acceptance':
        old_response.set_result(old_handle)
    success = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                              result=ComputePathThroughPoses.Result(path=path()))
    old_result.set_result(success)
    assert cancelled == ['old']
    assert not any(msg.poses for msg in node._path_pub.messages)
    assert node._busy == active and node._plan_sequence == 0
    if active:
        assert node._goal_handle is current_handle
        current_result.set_result(success)
        assert node._plan_sequence == 1 and node._path_pub.messages[-1].poses
    else:
        assert not node._route and node._goal_handle is None


def deliver_success(node, planned_path=None):
    result = ComputePathThroughPoses.Result(path=path() if planned_path is None else planned_path)
    future = Future()
    future.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=result))
    node._on_result(future, node._generation, None)


def test_shore_gate_before_arrival_and_after_planning(nodes):
    import numpy as np
    from usv_navigation.shore_route import ShoreRoute

    node = planner(nodes)
    node._horizon = 25.
    mask = np.zeros((40, 60), dtype=np.uint8)
    mask[19:21, 20] = 1  # x in [10, 10.5], y in [-0.5, 0.5]
    node._shore = SimpleNamespace(route=ShoreRoute(0., -10., .5, mask), problem=lambda: '')
    node._on_odom(odom(9.75))
    node._tick()
    assert node._next_waypoint == 0 and not node._busy
    assert 'inside shore exclusion' in node._status_pub.messages[-1].data
    node._on_odom(odom(0.))
    node._accept_route([pose(20, stamp=11)], 'multi-goal')
    node._tick()
    assert node._busy
    crossing = path()
    crossing.poses = [pose(0.), pose(20.)]
    deliver_success(node, crossing)
    assert not node._path_pub.messages[-1].poses and node._plan_sequence == 0
    assert 'static chart rejected' in node._status_pub.messages[-1].data
    node._retry_at = 0.
    node._tick()
    assert node._busy
    node._shore.problem = lambda: 'static layer unavailable'
    deliver_success(node)
    assert not node._path_pub.messages[-1].poses and node._plan_sequence == 0
    assert 'static layer unavailable' in node._status_pub.messages[-1].data


@pytest.mark.parametrize('xs', [(0.,), (0., 0.), (0., 1e-7), (0., math.nan)])
def test_unusable_successful_nav2_path_clears_reference_without_counting_plan(nodes, xs):
    node = planner(nodes)
    node._on_odom(odom(0))
    node._path_pub.publish(path())
    node._tick()
    invalid = path()
    invalid.poses = [pose(x) for x in xs]
    deliver_success(node, invalid)
    assert node._route and not node._busy and node._retry_at > time.monotonic()
    assert not node._path_pub.messages[-1].poses
    status = node._status_pub.messages[-1].data
    assert status.startswith('BLOCKED') and 'unusable Nav2 path' in status
    assert 'plan_seq=0;' in status


@pytest.mark.parametrize('expired', ['odometry', 'costmap', 'request'])
def test_inputs_expiring_before_nav2_result_never_publish_a_path(nodes, expired):
    node = planner(nodes)
    node._on_odom(odom(0))
    node._tick()
    assert node._busy
    if expired == 'odometry':
        node._odom_time -= node._odom_timeout + 0.01
    elif expired == 'costmap':
        node._costmap_time -= node._costmap_timeout + 0.01
    else:
        node._action_sent_at -= node._server_timeout + 0.01
    # The action's callback may run immediately before the next watchdog tick.
    deliver_success(node)
    assert node._route and not node._busy
    assert not node._path_pub.messages[-1].poses
    assert 'PLANNED' not in node._status_pub.messages[-1].data


def test_plan_sequence_counts_replans_independently_of_mission_changes(nodes):
    node = planner(nodes)
    node._on_odom(odom(0))
    for expected in (1, 2):
        node._retry_at = 0.0
        node._tick()
        deliver_success(node)
        status = node._status_pub.messages[-1].data
        assert status.startswith('PLANNED')
        assert f'plan_seq={expected};' in status
        assert 'route_stamp_ns=10000000000;' in status
        assert 'length_m=3.41;' in status
        assert 'end_x=3.00; end_y=1.00;' in status
        assert node._next_waypoint == 0


def test_replacement_clears_old_goals_while_tf_is_unavailable(nodes):
    from geographic_msgs.msg import GeoPath, GeoPoseStamped
    node = nodes(TargetWaypointsToGoals, ('_goals_pub',))
    node._on_boat(boat_fix())
    geo = GeoPath()
    geo.header.stamp.sec = 42
    point = GeoPoseStamped()
    point.pose.position.latitude = 31.2
    point.pose.position.longitude = 121.5
    geo.poses = [point]
    node._last_waypoints = copy.deepcopy(geo)
    geo.header.stamp.sec = 43
    node._on_waypoints(geo)
    assert node._goals_pub.messages and not node._goals_pub.messages[-1].poses


@pytest.mark.parametrize('limit,reject_zone,latitude,longitude,accepted', [
    (5000., False, 31.3, 121.5, False),
    (0., True, 31.2, 127.5, False),
    (5000., True, 31.2, 121.5, True),
])
def test_retained_tf_cannot_bypass_boat_fix_validation(
        nodes, limit, reject_zone, latitude, longitude, accepted):
    adapter = nodes(MavrosAdapter, ('_route_pub',))
    adapter._on_mission(mission(31.201))
    route = adapter._route_pub.messages[-1]
    node = nodes(TargetWaypointsToGoals, ('_goals_pub',))
    node._max_waypoint_dist = limit
    node._reject_zone = reject_zone
    transform = TransformStamped()
    transform.header.frame_id = 'camera_init'
    transform.child_frame_id = 'utm'
    node._tf.set_transform_static(transform, 'test')
    node._on_waypoints(route)
    node._on_boat(NavSatFix(status=NavSatStatus(status=NavSatStatus.STATUS_NO_FIX)))
    node._on_boat(boat_fix(float('nan')))
    node._retry_latest_waypoints()
    assert node._last_waypoints and node._last_goal_key is None
    assert len(node._goals_pub.messages) == 1
    assert not node._goals_pub.messages[-1].poses
    node._on_boat(boat_fix(latitude, longitude))
    assert bool(node._goals_pub.messages[-1].poses) == accepted
    assert bool(node._last_waypoints) == accepted
    if accepted:
        assert node._goals_pub.messages[-1].header.stamp == route.header.stamp


def test_500m_mission_accepted_beyond_old_45m_limit(nodes):
    from geographic_msgs.msg import GeoPath, GeoPoseStamped
    from usv_navigation.geodesy import lat_lon_to_utm
    node = nodes(TargetWaypointsToGoals, ('_goals_pub',))
    boat = boat_fix()
    node._on_boat(boat)
    easting, northing, _, _ = lat_lon_to_utm(boat.latitude, boat.longitude)
    transform = TransformStamped()
    transform.header.frame_id = 'camera_init'
    transform.child_frame_id = 'utm'
    transform.transform.rotation.w = 1.0
    transform.transform.translation.x = -easting
    transform.transform.translation.y = -northing
    node._tf.set_transform_static(transform, 'test')
    geo = GeoPath()
    geo.header.stamp.sec = 42
    point = GeoPoseStamped()
    point.pose.position.latitude = 31.205
    point.pose.position.longitude = 121.5
    geo.poses = [point]
    node._on_waypoints(geo)
    assert node._goals_pub.messages[-1].poses[0].position.y > 500.0


def test_source_route_stamp_survives_metric_reprojection(nodes):
    node = nodes(TargetWaypointsToGoals, ('_goals_pub',))
    # Bench deployments may explicitly disable both boat-relative checks.
    node._max_waypoint_dist = 0.
    node._reject_zone = False
    from geographic_msgs.msg import GeoPath, GeoPoseStamped
    geo = GeoPath()
    geo.header.stamp.sec = 42
    point = GeoPoseStamped()
    point.pose.position.latitude = 31.2
    point.pose.position.longitude = 121.5
    geo.poses = [point]
    transform = TransformStamped()
    transform.header.frame_id = 'camera_init'
    transform.child_frame_id = 'utm'
    transform.transform.rotation.w = 1.0
    node._tf.set_transform_static(transform, 'test')
    node._on_waypoints(geo)
    assert node._goals_pub.messages[-1].header.stamp.sec == 42


def test_bridge_profile_matches_path_and_brakes_to_stop(nodes):
    node = nodes(PathToMpcBridge, ('_path_pub', '_profile_pub'))
    node._on_path(path())
    profile = node._profile_pub.messages[-1]
    assert len(profile.data) == 4 * len(path().poses)
    assert profile.data[-4] == 0.0
    assert [d.label for d in profile.layout.dim] == ['stamp_sec:10', 'stamp_nanosec:0']
    assert all(math.isfinite(v) for v in profile.data)


@pytest.mark.parametrize('failure', ['frame', 'nan', 'quaternion', 'cancel', 'timeout'])
def test_bridge_invalid_or_expired_plan_clears_old_reference(nodes, failure):
    node = nodes(PathToMpcBridge, ('_path_pub', '_profile_pub'))
    node._on_path(path())
    msg = path()
    if failure == 'frame':
        msg.header.frame_id = 'map'
    elif failure == 'nan':
        msg.poses[0].pose.position.x = float('nan')
    elif failure == 'quaternion':
        msg.poses[0].pose.orientation.w = 0.0
    elif failure == 'cancel':
        msg = NavPath()
    else:
        node._last_plan_time -= 4
        node._watchdog()
    if failure != 'timeout':
        node._on_path(msg)
    assert not node._path_pub.messages[-1].poses
    assert not node._profile_pub.messages[-1].data


def test_low_speed_floor_does_not_override_cornering_or_braking(nodes):
    node = nodes(PathToMpcBridge)
    node._v_min = 0.8
    node._a_lat = 0.01
    speeds = node._speed_profile([0.0, 0.1, 0.2], [10.0, 10.0, 0.0])
    assert speeds[0] <= math.sqrt(0.01 / 10)
    assert speeds[-1] == 0.0


def test_reeds_shepp_reverse_segment_has_signed_speed(nodes):
    node = nodes(PathToMpcBridge, ('_path_pub', '_profile_pub'))
    msg = path()
    msg.poses = [pose(0), pose(-1), pose(-2)]
    node._on_path(msg)
    data = node._profile_pub.messages[-1].data
    assert data[0] < 0.0
    assert data[-4] == 0.0
    assert data[3] < data[7] < data[11]


def test_cancel_before_utm_conversion_blocks_delayed_route(nodes):
    planner = nodes(GeodeticGoalPlanner, ('_path_pub', '_status_pub', '_mission_pub'))
    planner._on_cancel(Empty())
    planner._accept_route([pose(50, stamp=10)], 'multi-goal')
    assert not planner._route
    replacement = pose(70)
    replacement.header.stamp = rclpy.time.Time(nanoseconds=planner._cancelled_at_ns + 1).to_msg()
    planner._accept_route([replacement], 'multi-goal')
    assert len(planner._route) == 1
