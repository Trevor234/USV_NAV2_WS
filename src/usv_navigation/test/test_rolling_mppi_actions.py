"""Exercise FollowPath ordering and velocity gating without a ROS graph."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Path
import pytest

from usv_navigation import rolling_mppi


def path(second):
    msg = Path(poses=[PoseStamped(), PoseStamped()])
    msg.header.frame_id = 'camera_init'
    msg.header.stamp.sec = second
    msg.poses[1].pose.position.x = 1.0
    return msg


def command(second):
    msg = TwistStamped()
    msg.header.frame_id = 'base_link'
    msg.header.stamp.sec = second
    msg.twist.linear.x = 0.5
    msg.twist.angular.z = -0.2
    return msg


def accepted(second):
    return SimpleNamespace(accepted=True, goal_id=object(), stamp=path(second).header.stamp,
                           cancel_goal_async=Mock(), get_result_async=Mock(return_value=Future()))


def mission_status(state, second, revision=1):
    return SimpleNamespace(header=path(second).header, state=state, mission_id='route',
                           revision=revision, estop_active=False, speed_limit_active=False,
                           nav_profile='normal')


def heartbeat(second, state):
    status = DiagnosticStatus(name='point_lio/tracking', values=[
        KeyValue(key='state', value=state), KeyValue(key='pose_valid', value='true'),
        KeyValue(key='map_update_allowed', value='true')])
    return DiagnosticArray(header=path(second).header, status=[status])


@pytest.fixture
def gate(monkeypatch, request):
    # Use the real command state, substituting local handles for all ROS I/O.
    cls = rolling_mppi.RollingMppi
    monkeypatch.setattr(rolling_mppi.Node, '__init__', lambda *args: None)
    monkeypatch.setattr(rolling_mppi, 'ActionClient', Mock())
    for name in ('create_subscription', 'create_timer', 'create_publisher', 'get_logger'):
        monkeypatch.setattr(cls, name, Mock())
    overrides = getattr(request, 'param', {'require_lio_tracking': False})
    monkeypatch.setattr(cls, 'declare_parameter', lambda self, name, default:
                        SimpleNamespace(value=overrides.get(name, default)))
    clock = SimpleNamespace(now=100)
    monkeypatch.setattr(rolling_mppi, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    node = cls()
    node.execution = Mock()
    node.now_ns = lambda: clock.now * 10**9
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        to_msg=lambda: path(clock.now).header.stamp))
    node.requests = []

    def send(goal, feedback_callback=None):
        response = Future()
        response.feedback = feedback_callback
        node.requests.append((goal, response))
        return response

    node.client.send_goal_async.side_effect = send

    def at(second):
        clock.now = second
        node.odom_time = node.attitude_time = node.scan_time = node.cloud_time = second

    node.at = at
    node.at(100)
    return node


@pytest.mark.parametrize('gate', [{}, {'require_lio_tracking': True}], indirect=True)
def test_lio_mode_requires_health_and_a_new_plan_after_recovery(gate):
    gate.plan(path(100))
    assert not gate.requests
    gate.at(101)
    gate.receive_tracking(heartbeat(101, 'TRACKING'))
    gate.plan(path(101))
    assert not gate.requests
    gate.at(102)
    gate.receive_tracking(heartbeat(102, 'TRACKING'))
    gate.plan(path(102))
    active = accepted(102)
    gate.requests[-1][1].set_result(active)
    gate.receive_tracking(heartbeat(102, 'DEGRADED'))
    active.cancel_goal_async.assert_called_once()
    assert gate.output.publish.call_args.args[0].twist == TwistStamped().twist


@pytest.mark.parametrize('field', ['attitude_time', 'odom_time', 'scan_time', 'cloud_time'])
def test_fcu_localization_ignores_mapping_loss_but_requires_live_sensors(gate, field):
    assert all(call.args[1] != '/point_lio/tracking_status'
               for call in gate.create_subscription.call_args_list)
    gate.plan(path(100))
    active = accepted(100)
    gate.requests[-1][1].set_result(active)
    gate.receive_tracking(heartbeat(100, 'LOST'))
    gate.velocity(command(100))
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.5
    gate.at(101)
    setattr(gate, field, 100.)
    gate.check()
    active.cancel_goal_async.assert_called_once()
    assert gate.output.publish.call_args.args[0].twist == TwistStamped().twist
    gate.plan(path(101))
    assert len(gate.requests) == 1


def test_cancel_discards_queued_path_and_late_response(gate):
    gate.plan(path(100))
    gate.at(101)
    gate.stop()
    gate.plan(path(100))
    assert len(gate.requests) == 1
    gate.at(102)
    gate.plan(path(102))
    assert len(gate.requests) == 2
    stale = accepted(100)
    gate.requests[0][1].set_result(stale)
    stale.cancel_goal_async.assert_called_once()
    assert gate.pending and gate.active_goal is None
    current = accepted(102)
    gate.requests[1][1].set_result(current)
    assert gate.active_goal is current
    delayed = command(101)
    delayed.header.stamp.nanosec = 950000000
    gate.velocity(delayed)
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.0
    # Nav2 may still be finishing the previous control cycle after accepting
    # the new goal. A recent Twist or feedback for the old UUID is insufficient.
    gate.velocity(command(102))
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.0
    feedback = gate.requests[-1][1].feedback
    feedback(SimpleNamespace(goal_id=stale.goal_id))
    gate.velocity(command(102))
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.0
    feedback(SimpleNamespace(goal_id=current.goal_id))
    gate.velocity(command(102))
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.0
    after_feedback = command(102)
    after_feedback.header.stamp.nanosec = 1
    gate.velocity(after_feedback)
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.5


def test_delayed_clear_allows_queued_replacement_and_ignores_older_clear(gate):
    gate.plan(path(100))
    old = accepted(100)
    gate.requests[0][1].set_result(old)
    gate.at(103)
    clear = Path(header=path(101).header)
    gate.plan(clear)
    old.cancel_goal_async.assert_called_once()
    gate.plan(path(101))
    assert len(gate.requests) == 1
    gate.plan(path(102))  # Newer than the clear, older than its receipt.
    assert len(gate.requests) == 2
    gate.plan(clear)
    assert gate.pending
    current = accepted(103)
    gate.requests[-1][1].set_result(current)
    gate.plan(clear)
    assert gate.active_goal is current
    current.cancel_goal_async.assert_not_called()
    # Queuing the replacement never relaxes the post-cancel feedback gate.
    gate.velocity(command(103))
    assert gate.output.publish.call_args.args[0].twist == TwistStamped().twist
    gate.requests[-1][1].feedback(SimpleNamespace(goal_id=current.goal_id))
    fresh = command(103)
    fresh.header.stamp.nanosec = 1
    gate.velocity(fresh)
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.5


def test_same_stamp_clear_revokes_pending_request_and_queued_replan(gate):
    gate.plan(path(100))
    gate.at(102)
    gate.plan(path(101))
    gate.plan(Path(header=path(101).header))
    gate.plan(path(101))
    assert not gate.pending and gate.queued_plan is None
    obsolete = accepted(102)
    gate.requests[0][1].set_result(obsolete)
    obsolete.cancel_goal_async.assert_called_once()
    assert len(gate.requests) == 1
    gate.plan(path(102))
    assert len(gate.requests) == 2


@pytest.mark.parametrize('source', ['unstamped', 'future', 'explicit', 'sensor_timeout'])
def test_untrusted_clear_or_local_stop_uses_receipt_time(gate, source):
    gate.plan(path(100))
    active = accepted(100)
    gate.requests[0][1].set_result(active)
    gate.at(102)
    if source == 'explicit':
        callback = next(call.args[2] for call in gate.create_subscription.call_args_list
                        if call.args[1] == '/cancel_navigation')
        callback(rolling_mppi.Empty())
    elif source == 'sensor_timeout':
        gate.cloud_time = 101.
        gate.check()
        gate.at(102)
    else:
        gate.plan(Path() if source == 'unstamped' else Path(header=path(999).header))
    active.cancel_goal_async.assert_called_once()
    gate.plan(Path(header=path(101).header))
    gate.plan(path(102))
    assert len(gate.requests) == 1
    gate.at(103)
    gate.plan(path(103))
    assert len(gate.requests) == 2


def test_latest_replan_preempts_without_canceling_controller(gate):
    gate.plan(path(100))
    for second in (101, 102):
        gate.at(second)
        gate.plan(path(second))
    assert len(gate.requests) == 1
    previous, current = accepted(100), accepted(102)
    gate.requests[0][1].set_result(previous)
    assert [goal.path.header.stamp.sec for goal, _ in gate.requests] == [100, 102]
    gate.requests[1][1].set_result(current)
    previous.get_result_async.return_value.set_result(None)
    assert gate.active_goal is current
    previous.cancel_goal_async.assert_not_called()
    current.cancel_goal_async.assert_not_called()
    gate.velocity(command(102))
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.5


def test_pending_request_timeout_never_revives_old_goal(gate):
    gate.plan(path(100))
    gate.at(102)
    gate.plan(path(102))
    gate.at(104)
    gate.check()
    assert not gate.pending and gate.active_goal is None
    gate.at(105)
    gate.plan(path(105))
    assert [goal.path.header.stamp.sec for goal, _ in gate.requests] == [100, 105]
    gate.requests[0][1].set_exception(RuntimeError('obsolete response'))
    assert gate.pending


def test_stop_cancels_all_unfinished_handles_during_preemption(gate):
    handles = []
    for second in (100, 101, 102):
        gate.at(second)
        gate.plan(path(second))
        handles.append(accepted(second))
        gate.requests[-1][1].set_result(handles[-1])
    gate.stop()
    for handle in handles:
        handle.cancel_goal_async.assert_called_once()
        handle.get_result_async.return_value.set_result(None)
    assert gate.active_goal is None


def test_failed_result_future_closes_active_gate(gate):
    gate.plan(path(100))
    active = accepted(100)
    gate.requests[-1][1].set_result(active)
    gate.velocity(command(100))
    active.get_result_async.return_value.set_exception(RuntimeError('result lost'))
    active.cancel_goal_async.assert_called_once()
    assert gate.active_goal is None
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.0


def test_invalid_twist_never_reaches_bridge(gate):
    gate.plan(path(100))
    gate.requests[-1][1].set_result(accepted(100))
    bad = command(100)
    bad.twist.linear.y = float('nan')
    gate.velocity(bad)
    assert gate.output.publish.call_args.args[0].twist == TwistStamped().twist


@pytest.mark.parametrize('failure', ['send', 'response', 'monitor', 'cancel'])
def test_action_errors_close_gate_and_publish_zero(gate, failure):
    gate.plan(path(100))
    active = accepted(100)
    gate.requests[0][1].set_result(active)
    gate.velocity(command(100))
    gate.at(101)
    if failure == 'cancel':
        active.cancel_goal_async.side_effect = RuntimeError('transport lost')
        gate.stop()
    elif failure == 'send':
        gate.client.send_goal_async.side_effect = RuntimeError('transport lost')
        gate.plan(path(101))
    elif failure == 'response':
        gate.plan(path(101))
        gate.requests[-1][1].set_exception(RuntimeError('transport lost'))
    else:
        gate.plan(path(101))
        broken = accepted(101)
        broken.get_result_async.side_effect = RuntimeError('transport lost')
        gate.requests[-1][1].set_result(broken)
        broken.cancel_goal_async.assert_called_once()
    assert not gate.pending and gate.active_goal is None
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.0


def test_delayed_or_duplicate_path_cannot_extend_deadline(gate):
    gate.plan(path(98))
    active = accepted(100)
    gate.requests[0][1].set_result(active)
    gate.at(101)
    gate.plan(path(98))
    assert len(gate.requests) == 1
    gate.at(102)
    gate.check()
    active.cancel_goal_async.assert_called_once()
    assert gate.active_goal is None


def test_pause_immediately_blocks_even_before_cancel_response(gate):
    gate.plan(path(100))
    active = accepted(100)
    gate.requests[0][1].set_result(active)
    status = SimpleNamespace(header=path(100).header, state='PAUSED', estop_active=False,
                             speed_limit_active=False, nav_profile='normal')
    gate.mission(status)
    gate.velocity(command(100))
    active.cancel_goal_async.assert_called_once()
    assert gate.output.publish.call_args.args[0].twist.linear.x == 0.0
    gate.at(101)
    gate.plan(path(101))
    assert len(gate.requests) == 1


def test_resume_requires_a_plan_created_after_resumption(gate):
    gate.mission(mission_status('PAUSED', 100))
    gate.at(101)
    gate.mission(mission_status('NAVIGATING', 101))
    late = path(100)
    late.header.stamp.nanosec = 500000000
    gate.plan(late)
    gate.plan(path(101))
    assert not gate.requests
    gate.at(102)
    gate.mission(mission_status('NAVIGATING', 102))
    # Ordinary status heartbeats must not invalidate a valid delayed replan.
    valid = path(101)
    valid.header.stamp.nanosec = 500000000
    gate.plan(valid)
    assert len(gate.requests) == 1


@pytest.mark.parametrize('state', ['PAUSED', 'CLEARED', 'CANCELING'])
def test_older_or_simultaneous_moving_status_cannot_undo_stop(gate, state):
    gate.mission(mission_status('NAVIGATING', 99))
    gate.mission(mission_status(state, 100))
    gate.mission(mission_status('NAVIGATING', 99))
    gate.mission(mission_status('NAVIGATING', 100))
    gate.at(101)
    gate.plan(path(101))
    assert not gate.requests


def test_new_mission_revision_revokes_outstanding_follow_path(gate):
    gate.mission(mission_status('NAVIGATING', 99))
    gate.plan(path(100))
    old = accepted(100)
    gate.requests[-1][1].set_result(old)
    gate.at(101)
    gate.mission(mission_status('NAVIGATING', 101, revision=2))
    old.cancel_goal_async.assert_called_once()
    gate.plan(path(101))
    assert len(gate.requests) == 1
    gate.at(102)
    gate.plan(path(102))
    assert len(gate.requests) == 2


@pytest.mark.parametrize('defect', ['nan', 'frame', 'orientation', 'empty', 'zero_stamp'])
def test_invalid_path_closes_existing_goal(gate, defect):
    gate.plan(path(100))
    active = accepted(100)
    gate.requests[0][1].set_result(active)
    gate.at(101)
    msg = path(101)
    if defect == 'nan':
        msg.poses[-1].pose.position.x = float('nan')
    elif defect == 'frame':
        msg.poses[-1].header.frame_id = 'lio_init'
    elif defect == 'orientation':
        msg.poses[-1].pose.orientation.w = 0.0
    elif defect == 'empty':
        msg.poses = []
    else:
        msg.header.stamp.sec = 0
    gate.plan(msg)
    assert len(gate.requests) == 1
    active.cancel_goal_async.assert_called_once()
    assert gate.active_goal is None


def test_transport_delay_does_not_extend_sensor_deadlines(gate):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan, PointCloud2
    from std_msgs.msg import Header

    def delayed(frame):
        header = Header(frame_id=frame)
        header.stamp.sec = 99
        header.stamp.nanosec = 600_000_000
        return header

    gate.imu(Imu(header=delayed('base_link')))
    gate.odometry(Odometry(header=delayed('camera_init'), child_frame_id='base_link'))
    gate.scan(LaserScan(header=delayed('base_stabilized'), ranges=[2.0]))
    gate.cloud(PointCloud2(header=delayed('base_link')))
    for t in (gate.attitude_time, gate.odom_time, gate.scan_time, gate.cloud_time):
        assert t == pytest.approx(99.6)
