"""Exercise startup gating, real command wiring and owned-process cleanup."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

from usv_navigation.real_boat_readiness import InputHealth, ReadinessProbe
from usv_navigation import real_boat_runner as runner


def healthy_inputs():
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    health = InputHealth()
    status = DiagnosticArray()
    status.header.stamp.sec = 100
    status.status = [DiagnosticStatus(name='point_lio/tracking', level=bytes([0]), values=[
        KeyValue(key='state', value='TRACKING'), KeyValue(key='pose_valid', value='true'),
        KeyValue(key='map_update_allowed', value='true')])]
    health.tracking.receive(status, 100_000_000_000, now=100.)
    for key in ['fix', 'fcu_imu', 'fcu_odom', 'fcu_global', 'cloud', 'imu', 'lio', 'odom',
                'gps_odom', 'global_map', 'local_map', 'raw_obstacles']:
        health.update(key, True, 100.)
    health.update('fcu', {'connected': True, 'armed': False}, 100.)
    health.update('rtk', {'fix_type': 6, 'yaw': 36000}, 100.)
    health.first_cloud = 70.
    return health


def test_fresh_fixed_rtk_and_warmed_lio_are_ready():
    assert healthy_inputs().evaluate(100.) == {}


def test_active_lidar_and_costmaps_cannot_mask_lost_levelled_scans():
    health = healthy_inputs()
    health.update('raw_obstacles', True, 99.3)
    assert list(health.evaluate(100.)) == ['raw_obstacles']
    health.update('raw_obstacles', False, 100.)
    assert list(health.evaluate(100.)) == ['raw_obstacles']


def test_recorders_cannot_substitute_for_a_controller_or_mavros():
    node = SimpleNamespace(
        get_publishers_info_by_topic=lambda t: [SimpleNamespace(node_name='usv_fcu_bridge')],
        get_subscriptions_info_by_topic=lambda t: [SimpleNamespace(node_name='usv_bag_recorder')],
        count_publishers=lambda t: 1)
    probe = SimpleNamespace(node=node)
    errors = ReadinessProbe.mppi_connections(probe, True)
    assert 'rc_override' in errors
    assert '/path/reference' in errors
    assert 'setpoint_velocity' in errors['/mavros/setpoint_velocity/cmd_vel']
    assert '/mavros/setpoint_velocity/cmd_vel' not in ReadinessProbe.mppi_connections(probe, False)


def test_bridge_faults_block_but_disarmed_ready_is_allowed():
    probe = SimpleNamespace(controller='mppi')
    for state, reasons, expected in [
            ('STANDBY', ['fcu_disarmed', 'fcu_mode_mismatch'], []),
            ('FAILSAFE', ['critical_battery'], ['critical_battery']),
            ('FAILSAFE', [], ['FAILSAFE'])]:
        msg = SimpleNamespace(data=json.dumps({'state': state, 'reasons': reasons}))
        ReadinessProbe._control_status(probe, msg)
        assert probe.control_state == state
        assert probe.bridge_faults == expected


def test_stale_input_cannot_pass_even_when_its_last_value_was_valid():
    errors = healthy_inputs().evaluate(104.)
    assert {'fcu', 'rtk', 'fix', 'fcu_imu', 'fcu_odom', 'fcu_global', 'cloud', 'raw_obstacles',
            'odom', 'gps_odom', 'global_map', 'local_map'}.issubset(errors)


@pytest.mark.parametrize('yaw', [0, 65535, 36001])
def test_invalid_baseline_heading_is_rejected(yaw):
    health = healthy_inputs()
    health.update('rtk', {'fix_type': 6, 'yaw': yaw}, 100.)
    assert 'rtk_heading' in health.evaluate(100.)


def test_float_rtk_and_unwarmed_lio_do_not_pass():
    health = healthy_inputs()
    health.update('rtk', {'fix_type': 5, 'yaw': 9000}, 100.)
    health.first_cloud = 99.
    assert {'rtk_fixed', 'lio_warmup'}.issubset(health.evaluate(100.))


def test_arming_is_forbidden_during_startup_but_not_during_operation():
    health = healthy_inputs()
    health.update('fcu', {'connected': True, 'armed': True}, 100.)
    assert 'fcu_disarmed' in health.evaluate(100.)
    assert health.evaluate(100., initializing=False) == {}


@pytest.mark.parametrize('source', ['rviz', 'mission'])
def test_commands_use_real_parameters_and_one_owner_per_transport(source):
    root = Path('/workspace')
    commands = runner.build_commands(root, runner.parse_args([
        '--goal-source', source, '--gps-offset', '0.2', '-0.1', '0.3']))
    sensors = commands['sensors_navigation']
    assert 'start_mpc:=false' in sensors
    assert 'gps_protocol:=mavros' in sensors
    assert 'mission_upload_enabled:=false' in sensors
    assert f'goal_source:={source}' in sensors
    assert f'mission_download_enabled:={str(source == "mission").lower()}' in sensors
    assert 'gps_x:=0.2' in sensors
    assert 'gps_y:=-0.1' in sensors
    assert all('bench' not in part for command in commands.values() for part in command)
    assert 'fcu_url:=/dev/ttyTHS1:921600' in commands['mavros']
    assert 'use_mppi:=true' in sensors
    assert 'execution_status_topic:=/usv/fcu_bridge/status' in sensors
    assert 'fcu_bridge_node' in commands['control']
    assert 'output_mode:=mavros_guided_vel' in commands['control']
    assert 'real_boat_control.launch.py' not in commands['control']


def test_pid_identity_prevents_stale_state_from_signalling_another_process(tmp_path, monkeypatch):
    record = {'pid': os.getpid(), 'identity': ['stale-boot', '0']}
    assert not runner.owned_process(record)
    state_path = tmp_path / 'state.json'
    state_path.write_text(json.dumps(dict(record, children=[record])))
    killed = []
    monkeypatch.setattr(runner.os, 'killpg', lambda *args: killed.append(args))
    assert runner.stop_session(state_path) == 0
    assert killed == []


def test_missing_and_regular_file_devices_are_rejected_without_opening(tmp_path):
    assert runner.device_errors(str(tmp_path / 'absent'))
    file = tmp_path / 'ordinary.txt'
    file.write_text('not a serial device')
    assert '不是字符设备' in runner.device_errors(str(file))[0]


def test_session_shutdown_only_stops_its_owned_children(tmp_path):
    unrelated = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
    session = runner.Session(tmp_path, {'children': []})
    try:
        session.spawn('sensors', [sys.executable, '-c', 'import time; time.sleep(30)'])
        session.spawn('control', [sys.executable, '-c', 'import time; time.sleep(30)'])
        session.close()
        assert all(p.poll() is not None for p, _ in session.children)
        assert unrelated.poll() is None
    finally:
        unrelated.terminate()
        unrelated.wait(timeout=5)
        session.close()


def test_cleanup_reaches_child_after_its_launch_parent_exits(tmp_path):
    session = runner.Session(tmp_path, {'children': []})
    code = ('import subprocess, sys, time; '
            'subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"]); '
            'time.sleep(1)')
    session.spawn('parent', [sys.executable, '-c', code])
    child, entry = session.children[0]
    deadline = time.monotonic() + 3
    while len(runner.owned_group_members(entry)) < 2 and time.monotonic() < deadline:
        time.sleep(0.05)
    members = list(entry.get('members', []))
    try:
        assert len(members) == 2
        child.wait(timeout=3)
        assert any(runner.owned_process(m) for m in members)
        session.close()
        assert not any(runner.owned_process(m) for m in members)
    finally:
        session.close()


def test_restart_dry_run_never_stops_an_existing_session(tmp_path, monkeypatch):
    stopped = []
    monkeypatch.setenv('USV_PROJECT_ROOT', str(tmp_path))
    monkeypatch.setattr(runner, 'preflight', lambda *_a, **_k: [])
    monkeypatch.setattr(runner, 'stop_session', lambda *_a: stopped.append(True))
    assert runner.main(['restart', '--dry-run']) == 0
    assert stopped == []


@pytest.mark.parametrize('scenario,expect_control', [
    ('missing_rtk', False), ('armed', False), ('healthy', True),
    ('conflicting_stack', False), ('other_controller', False)])
def test_supervisor_stages_control_after_inputs_only(
        tmp_path, monkeypatch, scenario, expect_control):
    import rclpy
    from usv_navigation import real_boat_readiness

    clock = [0.]
    spawned = []
    phases = []
    cancelled = []

    class Probe:
        def __init__(self, controller, json_missions):
            assert controller == 'mppi' and not json_missions
            self.node = SimpleNamespace(
                count_publishers=lambda topic: int(scenario == 'other_controller'),
                get_node_names=lambda: ['planner_server']
                if scenario == 'conflicting_stack' else [])

        def spin(self):
            clock[0] += 1.
            if scenario == 'healthy' and clock[0] > 20:
                raise RuntimeError('test complete')

        def snapshot(self, initializing=True, require_control=False):
            assert require_control == ('control' in spawned)
            return {'ready': scenario == 'healthy',
                    'fcu': {'armed': scenario == 'armed'},
                    'waiting_for': {} if scenario == 'healthy' else {'rtk': 'missing'}}

        def cancel(self):
            cancelled.append(True)

        def close(self):
            pass

    class Session:
        def __init__(self, *_args):
            pass

        def spawn(self, name, *_args, **_kwargs):
            spawned.append(name)

        def check_children(self):
            pass

        def close(self, node=None):
            assert node is not None

    original_write = runner.write_state

    def write_state(path, state):
        phases.append(state['phase'])
        original_write(path, state)

    monkeypatch.setattr(runner, 'preflight', lambda *_args: [])
    monkeypatch.setattr(runner, 'Session', Session)
    monkeypatch.setattr(runner, 'write_state', write_state)
    monkeypatch.setattr(runner.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(runner.signal, 'signal', lambda *_args: None)
    monkeypatch.setattr(rclpy, 'init', lambda: None)
    monkeypatch.setattr(rclpy, 'ok', lambda: False)
    monkeypatch.setattr(real_boat_readiness, 'ReadinessProbe', Probe)
    args = runner.parse_args(['--startup-timeout', '30', '--headless'])
    assert runner.supervise(tmp_path, tmp_path, tmp_path / 'state.json', args) == 1
    assert ('control' in spawned) == expect_control
    assert bool(cancelled) == ('sensors_navigation' in spawned)
    if expect_control:
        assert spawned.index('control') > spawned.index('sensors_navigation')
        assert 'READY' in phases
    else:
        assert 'READY' not in phases


def test_missing_mapper_does_not_substitute_for_lost_fcu_imu():
    health = healthy_inputs()
    health.samples.pop('lio')
    health.samples.pop('imu')
    health.tracking.lost = True
    assert health.evaluate(100.) == {}
    health.update('fcu_imu', False, 100.)
    assert 'fcu_imu' in health.evaluate(100.)
