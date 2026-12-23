"""Offline entry-point tests. No ROS hardware or actuator processes."""

import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

import orin_entry as launch


@pytest.mark.parametrize('args', [
    [], ['start'], ['restart', '--dry-run'], ['check', '--lidar-port', '/dev/test'],
    ['start', '--headless'], ['stop'], ['status'], ['logs'],
])
def test_local_shortcut_from_another_directory(tmp_path, args):
    root = tmp_path / 'workspace with spaces'
    root.mkdir()
    script = shutil.copy2(launch.WORKSPACE / '启动实船.sh', root)
    stub = root / 'start_real_boat.sh'
    stub.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    stub.chmod(0o700)
    result = subprocess.run([script, *args], cwd=tmp_path, check=True, capture_output=True,
                            env={**os.environ, 'USV_NAV2_ROOT': str(tmp_path)}, text=True)
    action = args[0] if args else 'start'
    expected = [action]
    if action in ('start', 'restart', 'check'):
        expected += ['--goal-source', 'json', '--mapping', '--dynamic-tracker', '--rviz']
    assert result.stdout.splitlines() == expected + args[1:]


def test_default_launch_uses_cuda_and_only_local_ws():
    _, options = launch.parse([])
    assert launch.LAUNCH[2:] == ['usv_nav2_bringup', 'real_orin.launch.py']
    assert options['mppi_backend'] == 'cuda'
    assert options['ws_bind_address'] == '127.0.0.1'
    assert 'params_file' not in options and 'vehicle_params' not in options
    assert 'mission_source' not in options and 'enable_mapping' not in options
    assert 'enable_rviz' not in options


def test_headless_disables_only_the_windows():
    profile = ['--goal-source', 'json', '--mapping', '--dynamic-tracker', '--rviz']
    options = launch.parse(profile)[1]
    assert options.pop('enable_rviz') == 'true'
    assert launch.parse([*profile, '--headless'])[1] == options


def test_no_desktop_prevents_hidden_restart(monkeypatch, tmp_path):
    monkeypatch.delenv('DISPLAY', raising=False)
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    monkeypatch.setattr(launch, 'STATE', tmp_path / 'must-not-exist')
    monkeypatch.setattr(launch, 'inspect_launch',
                        lambda opts: dict(opts, enable_ws_gateway='false'))
    with pytest.raises(RuntimeError, match='--headless'):
        launch.main(['restart', '--rviz'])
    assert not launch.STATE.exists()


def test_existing_mission_command_and_native_overrides(tmp_path):
    args, options = launch.parse(['start', '--goal-source', 'mission', '--record', 'full',
                                 '--controller', 'mppi', '--mapping', '--dynamic-tracker',
                                 '--fcu-port', '/dev/test', '--baud', '115200', '--dry-run',
                                 '--shore-map', str(tmp_path / 'lake.geojson'),
                                 'auto_pull:=false', 'lidar_port:=/dev/our_lidar'])
    assert args.dry_run
    assert options['mission_source'] == 'mavros' and options['auto_pull'] == 'false'
    assert options['fcu_url'] == '/dev/test:115200'
    assert options['enable_rosbag'] == 'true' and options['rosbag_profile'] == 'full'
    for switch in ('enable_mapping', 'enable_dynamic_tracker', 'enable_shore_map'):
        assert options[switch] == 'true'
    options.update(enable_lidar='true', lidar_source='unitree_l1', lidar_transport='serial')
    assert launch.devices(options) == ['/dev/test', '/dev/our_lidar']
    options['lidar_source'] = 'external'
    assert launch.devices(options) == ['/dev/test']


def test_mission_pulls_but_json_does_not():
    assert launch.parse(['--goal-source', 'mission'])[1]['auto_pull'] == 'true'
    js = launch.parse(['--goal-source', 'json'])[1]
    assert js['mission_source'] == 'json'
    assert 'auto_pull' not in js


def test_dry_run_never_restarts_or_opens_a_device(monkeypatch, tmp_path):
    monkeypatch.setattr(launch, 'STATE', tmp_path / 'must-not-exist')
    monkeypatch.setattr(launch, 'inspect_launch', lambda options: {'enable_ws_gateway': 'false'})
    monkeypatch.setattr(launch, 'devices', lambda _: pytest.fail('device access'))
    monkeypatch.setattr(launch, 'start', lambda *_: pytest.fail('unexpected start'))
    assert launch.main(['restart', '--dry-run']) == 0
    assert not launch.STATE.exists()


def test_old_controller_is_never_selected_silently():
    with pytest.raises(SystemExit):
        launch.parse(['--controller', 'mpc'])


def test_unrelated_pid_is_never_signalled(monkeypatch):
    monkeypatch.setattr(os, 'kill', lambda *_: pytest.fail('unexpected signal'))
    launch.stop({'pid': os.getpid(), 'identity': ['another-boot', '999']})


def test_stop_only_matching_session(tmp_path, monkeypatch):
    # A private stand-in with the launch argv exercises ownership without running ROS.
    monkeypatch.setattr(launch, 'WORKSPACE', tmp_path)
    monkeypatch.setattr(launch, 'STATE', tmp_path)
    script = tmp_path / 'stand-in'
    script.write_text('#!/usr/bin/python3\nimport time\ntime.sleep(15)\n')
    script.chmod(0o700)
    children = []
    popen = subprocess.Popen

    def spawn(command, **options):
        assert command[0] == str(script)
        children.append(popen(command, **options))
        return children[-1]

    monkeypatch.setattr(subprocess, 'Popen', spawn)
    state = tmp_path / 'session.json'
    try:
        launch.start([str(script), *launch.LAUNCH[1:]], state)
        record = json.loads(state.read_text())
        assert launch.process_identity(record['pid']) == record['identity']
        assert launch.main(['status']) == 0
        assert launch.main(['stop']) == 0
        assert launch.process_identity(record['pid']) is None
    finally:
        for child in children:
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=5)
