"""Test shutdown with synthetic snapshots and explicitly owned subprocesses."""

from dataclasses import replace
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

from usv_navigation import stop_all as shutdown


def process(pid=100001, exe='/usr/bin/python3', argv=None, **fields):
    return shutdown.Process(pid, fields.pop('ppid', 1), '123',
                            fields.pop('uid', os.getuid()), 'S', fields.pop('tty', 0),
                            exe, tuple(argv or [exe]), **fields)


@pytest.mark.parametrize('exe,argv,expected', [
    ('/usr/bin/python3', ['python3', '/opt/ros/jazzy/bin/ros2', 'launch', 'pkg', 'x.py'], 'ros'),
    ('/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher', None, 'ros'),
    ('/usr/bin/python3', ['python3', '/workspace/install/p/lib/p/node'], 'project'),
    ('/usr/bin/python3', ['python3', '/water/install/p/lib/p/node'], 'project'),
    ('/workspace/mppi_ws/build/usv_fcu_bridge/fcu_bridge_node', None, 'control'),
    ('/workspace/mppi_ws/build/usv_mission_adapter/mission_adapter_node', None, 'project'),
    ('/usr/bin/python3', ['python3', '/workspace/src/usv/real_boat_runner.py', '_run'], 'supervisor'),
    ('/usr/bin/python3', ['python3', '-c', 'print("ros2 launch mpc_node")'], None),
    ('/usr/bin/bash', ['bash', '-c', 'echo /opt/ros/jazzy/bin/ros2'], None),
    ('/usr/bin/rg', ['rg', 'mpc_node', '/workspace'], None),
    ('/usr/bin/python3', ['python3', '/tmp/unrelated.py', '/workspace/install/p/node'], None),
    ('/usr/bin/python3', ['python3', '/workspace/src/usv/stop_all.py'], None),
    ('/usr/bin/python3', [
        'python3', '-c', 'from ros2cli.daemon.daemonize import main; main()',
        '--name', 'ros2-daemon'], 'ros'),
    ('/usr/bin/python3', ['python3', '-m', 'usv_navigation.mavros_adapter'], 'ros'),
])
def test_select_programs_without_matching_incidental_command_text(exe, argv, expected):
    assert shutdown.reason_for(process(exe=exe, argv=argv),
                               [Path('/workspace'), Path('/water')], True) == expected


def test_terminal_closure_is_optional_and_preserves_other_users(monkeypatch):
    terminal = process(exe='/usr/libexec/gnome-terminal-server')
    child = process(100002, exe='/usr/bin/bash', ppid=terminal.pid, tty=1)
    other = process(100003, exe='/usr/bin/konsole', uid=os.getuid() + 1)
    background = process(100004, exe='/usr/bin/firefox')
    snapshot = {p.pid: p for p in (terminal, child, other, background)}
    monkeypatch.setattr(shutdown, 'processes', lambda: snapshot)
    cleaner = shutdown.Cleaner([Path('/workspace')])
    assert set(cleaner.scan()) == {terminal.pid, child.pid}
    assert shutdown.Cleaner([Path('/workspace')], keep_terminals=True).scan() == {}


def test_relative_script_paths_use_the_process_working_directory():
    script = process(argv=['python3', 'src/pkg/node.py'], cwd='/workspace')
    wrapper = process(exe='/usr/bin/bash', argv=['bash', './usv.sh'], cwd='/workspace')
    assert shutdown.reason_for(script, [Path('/workspace')], True) == 'project'
    assert shutdown.reason_for(wrapper, [Path('/workspace')], True) == 'launcher'


def test_orphan_from_another_workspace_is_found_by_its_ros_runtime(monkeypatch):
    orphan = process(exe='/other_workspace/bin/custom_node')
    unrelated = process(100002, exe='/usr/bin/python3')
    monkeypatch.setattr(shutdown, 'processes', lambda: {
        p.pid: p for p in (orphan, unrelated)})
    monkeypatch.setattr(shutdown, 'has_ros_runtime', lambda pid: pid == orphan.pid)
    assert set(shutdown.Cleaner([], keep_terminals=True).scan()) == {orphan.pid}


def test_orphans_remain_tracked_and_reused_pids_do_not(monkeypatch):
    parent = process(exe='/opt/ros/jazzy/bin/ros2')
    child = process(100002, exe='/usr/bin/sleep', ppid=parent.pid)
    snapshot = {parent.pid: parent, child.pid: child}
    monkeypatch.setattr(shutdown, 'processes', lambda: snapshot)
    cleaner = shutdown.Cleaner([], keep_terminals=True)
    assert set(cleaner.scan()) == set(snapshot)
    del snapshot[parent.pid]
    snapshot[child.pid] = replace(child, ppid=1)
    assert child.pid in cleaner.scan()
    snapshot[child.pid] = replace(child, ppid=1, start='456')
    assert cleaner.scan() == {}


def test_stale_pid_record_cannot_signal_live_unrelated_process():
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        saved = shutdown.read_process(child.pid)
        shutdown.send_signal(replace(saved, start='wrong-start'), signal.SIGKILL)
        assert child.poll() is None
    finally:
        child.terminate()
        child.wait(timeout=3)


def wait_for_file(path):
    deadline = time.monotonic() + 3
    while not path.exists() and time.monotonic() < deadline:
        time.sleep(.02)
    assert path.exists()


def test_escalation_stops_stubborn_child_but_preserves_unrelated_process(tmp_path, monkeypatch):
    marker = tmp_path / 'ready'
    script = tmp_path / 'install/stubborn.py'
    script.parent.mkdir()
    script.write_text('import signal, time, pathlib, sys\n'
                      'signal.signal(signal.SIGINT, signal.SIG_IGN)\n'
                      'signal.signal(signal.SIGTERM, signal.SIG_IGN)\n'
                      'pathlib.Path(sys.argv[1]).touch()\n'
                      'time.sleep(30)\n')
    target = subprocess.Popen([sys.executable, str(script), str(marker)])
    other = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        wait_for_file(marker)
        # Only fixture-owned PIDs are visible to this test's cleanup scan.
        monkeypatch.setattr(shutdown, 'processes', lambda: {
            p.pid: p for pid in (target.pid, other.pid)
            if (p := shutdown.read_process(pid))})
        cleaner = shutdown.Cleaner([tmp_path], keep_terminals=True)
        cleaner.phase(None, [(signal.SIGINT, .25), (signal.SIGTERM, .25),
                             (signal.SIGKILL, 1)])
        target.wait(timeout=2)
        assert target.returncode == -signal.SIGKILL
        assert other.poll() is None
        assert cleaner.scan() == {}
    finally:
        for child in (target, other):
            if child.poll() is None:
                child.kill()
            child.wait(timeout=3)


def test_polite_exit_precedes_force_and_releases_test_device(tmp_path, monkeypatch):
    master, slave = os.openpty()
    device = os.ttyname(slave)
    ready, stopped = tmp_path / 'ready', tmp_path / 'stopped'
    code = ('import os, signal, pathlib, sys, time\n'
            'fd = os.open(sys.argv[1], os.O_RDWR)\n'
            'def stop(*_):\n'
            '    os.close(fd)\n'
            '    pathlib.Path(sys.argv[3]).touch()\n'
            '    sys.exit(0)\n'
            'signal.signal(signal.SIGINT, stop)\n'
            'pathlib.Path(sys.argv[2]).touch()\n'
            'time.sleep(30)\n')
    child = subprocess.Popen([sys.executable, '-c', code, device, str(ready), str(stopped)])
    try:
        wait_for_file(ready)
        monkeypatch.setattr(shutdown, 'processes', lambda: {
            p.pid: p for pid in (child.pid,) if (p := shutdown.read_process(pid))})
        cleaner = shutdown.Cleaner([], [device], keep_terminals=True)
        assert cleaner.scan()[child.pid][1] == 'serial_device'
        cleaner.phase(None, [(signal.SIGINT, 2), (signal.SIGKILL, 1)])
        child.wait(timeout=2)
        assert child.returncode == 0 and stopped.exists()
        assert cleaner.scan() == {}
    finally:
        if child.poll() is None:
            child.kill()
        child.wait(timeout=3)
        os.close(slave)
        os.close(master)


def test_service_stop_targets_only_selected_main_process(monkeypatch):
    target = process(exe='/opt/ros/jazzy/bin/ros2')
    calls = []
    monkeypatch.setattr(shutdown, 'user_service', lambda pid, uid:
                        'ros.service' if pid == target.pid else 'desktop.service')
    monkeypatch.setattr(shutdown, 'service_property', lambda unit, name: str(target.pid))
    monkeypatch.setattr(shutdown.subprocess, 'run', lambda command, **kwargs:
                        calls.append(command) or subprocess.CompletedProcess(command, 0))
    cleaner = shutdown.Cleaner([])
    cleaner.stop_services({target.pid: (target, 'ros')})
    assert len(calls) == 1 and calls[0][-2:] == ['stop', 'ros.service']
    assert cleaner.services == {'ros.service'}
    calls.clear()
    cleaner = shutdown.Cleaner([])
    monkeypatch.setattr(shutdown, 'service_property', lambda unit, name: '999999')
    cleaner.stop_services({target.pid: (target, 'ros')})
    assert calls == []  # Do not stop an entire desktop service for a ROS child.


def test_control_is_stopped_before_transport_and_terminals(monkeypatch):
    calls = []
    cleaner = shutdown.Cleaner([])
    monkeypatch.setattr(cleaner, 'phase', lambda reasons, stages: calls.append(reasons))
    monkeypatch.setattr(cleaner, 'scan', lambda: {})
    monkeypatch.setattr(cleaner, 'stop_services', lambda *_a, **_k: None)
    assert cleaner.stop() == {}
    assert calls[0] == {'control', 'supervisor'}
    assert 'ros' in calls[1]
    assert calls[2] == {'terminal'}
    assert calls[3] is None


def test_preview_does_not_send_signals_or_stop_services(monkeypatch):
    monkeypatch.setattr(shutdown.Cleaner, 'scan', lambda _: {})
    monkeypatch.setattr(shutdown, 'send_signal', lambda *_: pytest.fail('sent a signal'))
    monkeypatch.setattr(shutdown.subprocess, 'run', lambda *_a, **_k:
                        pytest.fail('ran a service command'))
    assert shutdown.main(['--dry-run']) == 0
    assert shutdown.main(['--check', '--keep-terminals']) == 0
