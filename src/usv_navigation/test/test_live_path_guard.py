"""Exercise the real path bridge's plan ordering and timeouts without starting ROS."""

from types import SimpleNamespace
from unittest.mock import Mock

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import pytest
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

from usv_navigation import path_to_mpc_bridge as bridge


def stamp(ms):
    sec, remainder = divmod(ms, 1000)
    return Time(sec=100 + sec, nanosec=remainder * 1_000_000)


def plan(ms, clear=False):
    msg = Path(header=Header(stamp=stamp(ms), frame_id='camera_init'))
    if not clear:
        msg.poses = [PoseStamped(), PoseStamped()]
        msg.poses[-1].pose.position.x = 2.
    return msg


def cloud(ms, empty=False):
    fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate('xyz')]
    size = 0 if empty else 12
    return PointCloud2(header=Header(stamp=stamp(ms), frame_id='base_link'),
                       fields=fields, width=int(not empty), height=1, point_step=12,
                       row_step=size, data=bytes(size))


@pytest.fixture
def gate(monkeypatch, request):
    """Use a ROS clock and a distinct steady clock with deterministic elapsed times."""
    cls = bridge.PathToMpcBridge
    params = {'require_obstacle_cloud': True, **getattr(request, 'param', {})}
    clock = SimpleNamespace(ms=0)

    def now():
        return SimpleNamespace(nanoseconds=(100_000 + clock.ms) * 1_000_000,
                               to_msg=lambda: stamp(clock.ms))

    def parameter(self, name, default=None):
        return SimpleNamespace(value=params.setdefault(name, default))

    def publisher(*args):
        messages = []
        return SimpleNamespace(messages=messages, publish=messages.append)

    monkeypatch.setattr(bridge, 'time', SimpleNamespace(monotonic=lambda: 10. + clock.ms / 1000))
    monkeypatch.setattr(bridge.Node, '__init__', lambda *args: None)
    monkeypatch.setattr(cls, 'declare_parameter', parameter)
    monkeypatch.setattr(cls, 'get_parameter', parameter)
    monkeypatch.setattr(cls, 'create_publisher', publisher)
    monkeypatch.setattr(cls, 'get_clock', lambda self: SimpleNamespace(now=now))
    for name in ('create_subscription', 'create_timer', 'get_logger'):
        monkeypatch.setattr(cls, name, Mock())
    node = cls()
    node.at = lambda ms: setattr(clock, 'ms', ms)
    if params['require_obstacle_cloud']:
        node._obstacles(cloud(0))
    return node


def assert_stopped(gate):
    assert not gate._path_pub.messages[-1].poses
    if gate._profile_pub is not None:
        assert not gate._profile_pub.messages[-1].data


def test_replay_cannot_extend_the_original_plan_deadline(gate):
    for ms in range(500, 2501, 500):
        gate.at(ms)
        gate._obstacles(cloud(ms))
    gate._on_path(plan(200))  # 2.3 seconds in transit, 0.7 seconds remaining.
    gate.at(3000)
    gate._obstacles(cloud(3000))
    gate._on_path(plan(200))
    gate._on_path(plan(150))
    assert len(gate._path_pub.messages) == len(gate._profile_pub.messages) == 1
    assert gate._path_pub.messages[-1].poses
    gate.at(3201)
    gate._watchdog()
    assert_stopped(gate)
    gate._on_path(plan(200))
    assert_stopped(gate)


def test_expired_first_delivery_cannot_start_motion(gate):
    for ms in range(500, 3501, 500):
        gate.at(ms)
        gate._obstacles(cloud(ms))
    gate._on_path(plan(100))
    assert_stopped(gate)
    gate._on_path(plan(3400))
    assert gate._path_pub.messages[-1].poses


@pytest.mark.parametrize('source', ['plan', 'cloud'])
def test_expiry_during_profile_generation_releases_neither_half(gate, source):
    for ms in range(500, 3001, 500):
        gate.at(ms)
        gate._obstacles(cloud(ms))
    build = gate._build_profile

    def delayed_profile(msg, arc):
        profile = build(msg, arc)
        gate.at(3101 if source == 'plan' else 3601)
        return profile

    gate._build_profile = delayed_profile
    gate._on_path(plan(100 if source == 'plan' else 3000))
    assert len(gate._path_pub.messages) == len(gate._profile_pub.messages) == 1
    assert_stopped(gate)


@pytest.mark.parametrize('gate', [{'publish_profile': True}, {'publish_profile': False}],
                         indirect=True)
def test_delayed_cancel_and_replacement_are_ordered_by_planner_time(gate):
    gate.at(500)
    gate._on_path(plan(100))
    gate._on_path(plan(200, clear=True))
    gate._on_path(plan(150))
    assert_stopped(gate)
    assert gate._path_pub.messages[-1].header.stamp == stamp(200)
    # Both events were already queued at the bridge when the clear was read.
    new = plan(300)
    gate._on_path(new)
    gate._on_path(plan(200, clear=True))
    gate._on_path(plan(250))
    assert gate._path_pub.messages[-1] is new
    if gate._profile_pub is not None:
        labels = [d.label for d in gate._profile_pub.messages[-1].layout.dim]
        assert labels == ['stamp_sec:100', 'stamp_nanosec:300000000']
    gate._on_path(plan(300, clear=True))
    gate._on_path(new)
    assert_stopped(gate)


@pytest.mark.parametrize('clear', [True, False])
@pytest.mark.parametrize('bad_stamp', [Time(), stamp(5000), Time(sec=99, nanosec=1_200_000_000)])
def test_invalid_time_stops_but_does_not_poison_recovery(gate, clear, bad_stamp):
    gate.at(200)
    gate._on_path(plan(100))
    invalid = plan(200, clear)
    invalid.header.stamp = bad_stamp
    gate._on_path(invalid)
    gate._on_path(plan(150))
    assert_stopped(gate)
    gate.at(300)
    gate._on_path(plan(300))
    assert gate._path_pub.messages[-1].poses


@pytest.mark.parametrize('defect', ['frame', 'zero', 'future', 'stale', 'truncated', 'no_xyz'])
def test_bad_cloud_cannot_refresh_watchdog(gate, defect):
    gate.at(100)
    gate._on_path(plan(100))
    gate.at(500)
    invalid = cloud(500)
    if defect == 'frame':
        invalid.header.frame_id = 'lio_init'
    elif defect == 'zero':
        invalid.header.stamp = Time()
    elif defect == 'future':
        invalid.header.stamp = stamp(900)
    elif defect == 'stale':
        invalid.header.stamp = stamp(-500)
    elif defect == 'truncated':
        invalid.data = bytes(4)
    else:
        invalid.fields = []
    gate._obstacles(invalid)
    gate.at(610)
    gate._watchdog()
    assert_stopped(gate)
    gate._on_path(plan(610))
    assert_stopped(gate)


def test_clear_water_after_dropout_requires_replanning_even_before_watchdog_tick(gate):
    gate.at(100)
    gate._on_path(plan(100))
    gate.at(650)
    gate._obstacles(cloud(640, empty=True))
    assert_stopped(gate)
    gate._on_path(plan(620))
    assert_stopped(gate)
    gate.at(700)
    gate._on_path(plan(700))
    assert gate._path_pub.messages[-1].poses
    gate.at(1245)
    gate._watchdog()  # Source age is 605 ms despite only 595 ms since delivery.
    assert_stopped(gate)


@pytest.mark.parametrize('gate', [{'require_obstacle_cloud': False}], indirect=True)
def test_bench_mode_still_accepts_unstamped_plans_without_cloud(gate):
    msg = plan(100)
    msg.header.stamp = Time()
    gate._on_path(msg)
    assert gate._path_pub.messages[-1].poses
    assert gate._profile_pub.messages[-1].data
