"""Check optional mission/control wiring without touching serial ports."""

import math
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
import pytest

from usv_navigation.boat_addons import mppi_parameters, read_yaml
from usv_navigation.geodesy import lat_lon_to_utm
from usv_navigation.heading_to_imu import _multiply, _quaternion_from_rpy
from usv_navigation.mission_actions import MissionActions, project, unproject
from usv_navigation.real_boat_runner import build_commands, parse_args, preflight, recorder_name
from usv_navigation.fcu_localization import hull_rotation
from usv_navigation.rolling_mppi import RollingMppi


ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize('source', ['rviz', 'mission', 'json'])
@pytest.mark.parametrize('controller', ['mpc', 'mppi'])
def test_one_controller_one_task_source(source, controller):
    commands = build_commands(ROOT, parse_args([
        '--controller', controller, '--goal-source', source, '--record', 'light']))
    sensors = commands['sensors_navigation']
    assert 'start_mpc:=false' in sensors
    assert 'mission_upload_enabled:=false' in sensors
    assert ('mission_download_enabled:=true' in sensors) == (source == 'mission')
    assert ('json_missions:=true' in sensors) == (source == 'json')
    assert ('mission' in commands) == (source == 'json')
    if source == 'json':
        mission = commands['mission']
        assert 'mission_source:=json' in mission and 'ws_bind_address:=127.0.0.1' in mission
        assert 'allow_spin:=false' in mission
        assert 'navigate_through_poses:=/usv/rolling/navigate_through_poses' in mission
    assert ('real_boat_control.launch.py' in commands['control']) == (controller == 'mpc')
    assert ('fcu_bridge_node' in commands['control']) == (controller == 'mppi')
    assert ('use_mppi:=true' in sensors) == (controller == 'mppi')
    assert ('use_mppi:=true' in commands['mavros']) == (controller == 'mppi')
    assert 'rosbag_profile:=light' in commands['recorder']
    assert f'rosbag_node_name:={recorder_name()}' in commands['recorder']


def test_default_routes_local_goals_to_mppi_and_one_guided_bridge():
    commands = build_commands(ROOT, parse_args([]))
    assert set(commands) == {'mavros', 'sensors_navigation', 'control', 'rviz'}
    assert 'addon_mavros.launch.py' in commands['mavros']
    assert 'use_mppi:=true' in commands['mavros']
    assert 'mission_download_enabled:=false' in commands['sensors_navigation']
    assert 'use_mppi:=true' in commands['sensors_navigation']
    assert 'start_mpc:=false' in commands['sensors_navigation']
    assert 'output_mode:=mavros_guided_vel' in commands['control']
    assert '/cmd_vel:=/usv/rolling/velocity' in commands['control']
    assert '/odom:=/odometry/filtered' in commands['control']


def test_public_listener_requires_token_and_never_passes_it_on_cli(monkeypatch):
    args = parse_args(['--goal-source', 'json', '--ws-bind', '0.0.0.0'])
    monkeypatch.delenv('USV_MISSION_WS_TOKEN', raising=False)
    errors = preflight(ROOT, args, hardware=False)
    assert any('USV_MISSION_WS_TOKEN' in e for e in errors)
    monkeypatch.setenv('USV_MISSION_WS_TOKEN', 'temporary-test-value')
    assert 'temporary-test-value' not in repr(build_commands(ROOT, args))


def test_mppi_keeps_real_costmaps_and_mask():
    nav = ROOT / 'src/usv_navigation/config/nav2_params_real.yaml'
    params, water = mppi_parameters(
        nav, ROOT / 'src/usv_cloud_filter/config/cloud_filter_params_real.yaml',
        ROOT / 'mppi_ws/src/usv_nav2_bringup/config')
    for name in ('local_costmap', 'global_costmap'):
        assert params[name] == read_yaml(nav)[name]
    assert water['input_topic'] == '/unilidar/cloud'
    assert water['hull_min_x'] == -0.605 and water['hull_max_y'] == 0.31
    assert water['z_min'] == -0.1 and water['z_max'] == 4.0
    controller = params['controller_server']['ros__parameters']['FollowPath']
    assert (controller['half_length'], controller['half_beam']) == (0.605, 0.31)
    assert controller['vx_max'] == 0.8 and controller['vx_min'] == 0.0
    assert controller['plugin'] == 'usv_mppi_cuda::MppiController'
    assert params['planner_server']['ros__parameters']['GridBased'][
        'motion_model_for_search'] == 'DUBIN'


def test_mission_projection_accounts_for_rotated_local_map():
    origin = (30.89, 121.892)
    x, y, zone, north = lat_lon_to_utm(*origin)
    transform = TransformStamped()
    transform.header.frame_id = 'camera_init'
    transform.child_frame_id = 'utm'
    transform.transform.translation.x = y
    transform.transform.translation.y = -x
    transform.transform.rotation = _quaternion_from_rpy(0.0, 0.0, math.pi / 2)
    fake = SimpleNamespace(
        _tf=SimpleNamespace(lookup_transform=lambda *_: transform),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: transform.header.stamp)))
    adapter = MissionActions.__new__(MissionActions)
    adapter.node, adapter.origin, adapter.zone = fake, origin, (zone, north)
    target = PoseStamped()
    target.header.frame_id = 'map'
    target.pose.orientation.w = 1.0
    target.pose.position.x = 50.0
    lat, lon = unproject(origin, 50, 0)
    assert project(origin, lat, lon) == pytest.approx((50, 0))
    local = adapter.convert([target])[0]
    assert local.header.frame_id == 'camera_init'
    assert local.pose.position.y == pytest.approx(50, abs=0.10)
    assert abs(local.pose.position.x) < 1
    assert local.pose.orientation.z == pytest.approx(math.sin(math.pi / 4))
    adapter.zone = (zone + 1, north)
    with pytest.raises(ValueError, match='zone'):
        adapter.convert([target])


def test_stabilized_frame_preserves_bow_heading():
    q = _quaternion_from_rpy(0.16, -0.07, 1.25)
    level = _quaternion_from_rpy(0.0, 0.0, 1.25)
    deck = _multiply(level, hull_rotation(q))
    assert [deck.x, deck.y, deck.z, deck.w] == pytest.approx([q.x, q.y, q.z, q.w])


def test_mppi_clamps_speed_and_stops_on_invalid_tracking():
    output = []
    gate = SimpleNamespace(active_goal=object(), speed_cap=0.4, valid=lambda: True,
                           fresh=lambda *_: True, zero=lambda: output.append(None),
                           output=SimpleNamespace(publish=output.append))
    msg = TwistStamped()
    msg.header.frame_id = 'base_link'
    msg.twist.linear.x = 0.75
    RollingMppi.velocity(gate, msg)
    assert output[-1].twist.linear.x == 0.4
    gate.valid = lambda: False
    RollingMppi.velocity(gate, msg)
    assert output[-1] is None


def test_mppi_recovery_rejects_queued_plan_but_honors_cancel():
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from nav_msgs.msg import Path as NavPath
    from usv_navigation.lio_tracking import TrackingHealth

    stops = []
    gate = SimpleNamespace(tracking=TrackingHealth(), path_time=1.0,
                           now_ns=lambda: 10**9, stop=lambda: stops.append(True))
    heartbeat = DiagnosticArray()
    heartbeat.header.stamp.sec = 1
    heartbeat.status = [DiagnosticStatus(name='point_lio/tracking', values=[
        KeyValue(key='state', value='TRACKING'), KeyValue(key='pose_valid', value='true'),
        KeyValue(key='map_update_allowed', value='true')])]
    RollingMppi.receive_tracking(gate, heartbeat)
    assert gate.tracking_recovered_ns == 10**9 and len(stops) == 1
    old_plan = NavPath(poses=[PoseStamped(), PoseStamped()])
    old_plan.header.frame_id = 'camera_init'
    old_plan.header.stamp.nanosec = 999999999
    RollingMppi.plan(gate, old_plan)
    assert len(stops) == 1
    RollingMppi.plan(gate, NavPath())
    assert len(stops) == 2


def test_json_gateway_pause_replace_and_dropout(monkeypatch, tmp_path):
    """Exercise a real gateway over loopback with no FCU, drivers or controller."""
    import os
    import signal
    import socket
    import subprocess
    import time

    from nav_msgs.msg import Odometry
    import rclpy
    from sensor_msgs.msg import NavSatFix, NavSatStatus

    from usv_navigation.geodetic_goal_planner import GeodeticGoalPlanner

    binary = ROOT / 'mppi_ws/install/usv_mission_adapter/lib/usv_mission_adapter/mission_adapter_node'
    if not binary.exists():
        pytest.skip('optional gateway has not been built')
    messages = pytest.importorskip('usv_mission_adapter.msg')
    monkeypatch.syspath_prepend(str(ROOT / 'mppi_ws/scripts'))
    from gcs_ws_mission import SimpleWsClient
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('USV_MISSION_WS_TOKEN', os.urandom(16).hex())
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    args = parse_args(['--goal-source', 'json', '--ws-port', str(port)])
    command = build_commands(ROOT, args)['mission']
    rclpy.init(args=['--ros-args', '-p', 'json_missions:=true'], domain_id=178)
    node = GeodeticGoalPlanner()
    states = []
    node.create_subscription(messages.MissionStatus, '/usv/mission/status',
                             lambda msg: states.append(msg.state), 1)
    origin = (30.89, 121.892)
    x, y, _, _ = lat_lon_to_utm(*origin)
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'utm', 'camera_init'
    tf.transform.translation.x, tf.transform.translation.y = x, y
    tf.transform.rotation.w = 1.0
    node._tf.set_transform_static(tf, 'test')
    node._json.fix(NavSatFix(status=NavSatStatus(status=NavSatStatus.STATUS_GBAS_FIX),
                             latitude=origin[0], longitude=origin[1]))
    odom = Odometry(child_frame_id='base_link')
    odom.header.frame_id = 'camera_init'
    odom.pose.pose.orientation.w = 1.0
    node.create_timer(0.1, lambda: node._on_odom(odom))
    log = tmp_path / 'mission.log'
    with log.open('w') as output:
        child = subprocess.Popen([str(binary), *command[4:]], stdout=output,
                                 stderr=subprocess.STDOUT, env=dict(os.environ, ROS_DOMAIN_ID='178'))
    client = None

    def wait_for(condition, timeout=5):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.03)
        assert condition(), log.read_text()[-1800:]

    def send(seq, **fields):
        client.send_json(dict(version=1, seq=seq, **fields))
        ack = client.recv_ack(seq)
        assert ack['result'] == 'accepted', ack

    try:
        wait_for(lambda: node._json.last_status > 0, 10)
        client = SimpleWsClient(f'ws://127.0.0.1:{port}/ws/mission',
                                token=os.environ['USV_MISSION_WS_TOKEN'])
        waypoints = []
        for index, distance in enumerate([12.0, 50.0]):
            lat, lon = unproject(origin, distance, 0.0)
            waypoints.append(dict(id=index+1, lat=lat, lon=lon, speed_mps=0.45))
        send(1, type='mission', mission_id='one', waypoints=waypoints)
        wait_for(lambda: len(node._route) == 2)
        assert node._route[-1].pose.position.x == pytest.approx(50, abs=0.2)
        generation = node._generation
        send(1, type='mission', mission_id='one', waypoints=waypoints)
        until = time.monotonic() + 0.3
        wait_for(lambda: time.monotonic() > until)
        assert node._generation == generation
        send(2, type='command', command='pause')
        wait_for(lambda: not node._route and states[-1:] == ['PAUSED'])
        send(3, type='command', command='resume')
        wait_for(lambda: len(node._route) == 2)
        send(4, type='mission', mission_id='two', waypoints=waypoints[:1])
        wait_for(lambda: len(node._route) == 1)
        assert node._route[0].pose.position.x == pytest.approx(12, abs=0.2)
        child.send_signal(signal.SIGINT)
        child.wait(timeout=5)
        wait_for(lambda: not node._route and not node._json.busy)
    finally:
        if client is not None:
            client.close()
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
