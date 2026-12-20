"""Stop local boat/ROS jobs and terminals; verify actual process identities."""

import argparse
from dataclasses import dataclass
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import stat
import subprocess
import sys
import time


TERMINALS = {
    'gnome-terminal-server', 'gnome-terminal', 'xfce4-terminal', 'konsole',
    'xterm', 'uxterm', 'mate-terminal', 'tilix', 'terminator', 'kitty',
    'alacritty', 'qterminal', 'wezterm-gui', 'tmux', 'screen',
}
SHELLS = {'bash', 'sh', 'dash', 'zsh', 'fish', 'ksh', 'tcsh'}
CONTROL = {'mpc_node', 'fcu_bridge_node', 'rolling_mppi', 'mode_manager_node'}
WRAPPERS = {
    'real_boat_runner.py', 'test_navigation_virtual.py', 'start_real_boat.sh',
    'real_boat.sh', 'bench_navigation.sh', 'test_navigation.sh', 'usv.sh',
    'sim.sh', 'lio.sh', 'nav.sh', 'bridge.sh', 'view_hardware.sh',
    'field_startup_check.sh', 'field_small_lake_test.sh', 'field_large_lake_test.sh',
}
ROS_NAMES = {
    'ros2', 'rviz2', 'gzserver', 'gzclient', 'pointlio_mapping', 'laserMapping',
    'unitree_lidar_node', 'water_cloud_filter_node', 'odom_tf_bridge_node',
    'fcu_bridge_node', 'ntrip_rtcm_node',
    'mavros_node', 'mpc_node', 'mode_manager_node',
}


@dataclass(frozen=True)
class Process:
    """Snapshot sufficient for classification and PID reuse protection."""

    pid: int
    ppid: int
    start: str
    uid: int
    state: str
    tty: int
    exe: str
    argv: tuple
    cwd: str = ''

    @property
    def key(self):
        return self.pid, self.start

    @property
    def program(self):
        """Extract executable/script only, never match arbitrary command text."""
        name = Path(self.exe).name
        if re.fullmatch(r'python[\d.]*|ruby|bash|sh|dash|zsh', name):
            for argument in self.argv[1:]:
                if argument in ('-c', '-m'):
                    return self.exe
                if not argument.startswith('-'):
                    if not Path(argument).is_absolute() and self.cwd:
                        return os.path.normpath(str(Path(self.cwd) / argument))
                    return argument
        return self.exe


def read_process(pid):
    """Read one Linux process; start ticks disambiguate reused PIDs."""
    base = Path('/proc') / str(pid)
    try:
        fields = (base / 'stat').read_text().rsplit(') ', 1)[1].split()
        argv = tuple(x.decode(errors='replace') for x in
                     (base / 'cmdline').read_bytes().split(b'\0') if x)
        try:
            executable = os.readlink(base / 'exe').removesuffix(' (deleted)')
        except (PermissionError, FileNotFoundError):
            executable = argv[0] if argv else ''
        try:
            cwd = os.readlink(base / 'cwd')
        except (PermissionError, FileNotFoundError):
            cwd = ''
        return Process(int(pid), int(fields[1]), fields[19], base.stat().st_uid,
                       fields[0], int(fields[4]), executable, argv, cwd)
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return None


def processes():
    return {p.pid: p for path in Path('/proc').glob('[0-9]*')
            if (p := read_process(path.name)) is not None}


def beneath(path, root):
    return Path(path).is_absolute() and Path(path).is_relative_to(root)


def reason_for(process, roots, keep_terminals=False):
    """Recognize actual programs, not words in grep, editors or shell -c."""
    program = process.program
    name = Path(program).name
    if name == Path(__file__).name or name == 'stop_all.sh':
        return None
    if not keep_terminals and (Path(process.exe).name in TERMINALS or
                               (Path(process.exe).name in SHELLS and process.tty)):
        return 'terminal'
    if name in WRAPPERS and any(beneath(program, root) for root in roots):
        return 'supervisor' if name == 'real_boat_runner.py' else 'launcher'
    if name in ROS_NAMES or beneath(program, '/opt/ros'):
        if name in CONTROL or any(Path(a).name in CONTROL for a in process.argv[1:]):
            return 'control'
        return 'ros'
    if any(beneath(program, root / subdir) for root in roots
           for subdir in ('src', 'build', 'install', 'scripts')):
        return 'control' if name in CONTROL else 'project'
    if name == 'gz' and 'sim' in process.argv[1:3]:
        return 'ros'
    if '-m' in process.argv[1:3] and re.fullmatch(r'python[\d.]*', Path(process.exe).name):
        index = process.argv.index('-m') + 1
        module = process.argv[index].split('.')[0] if index < len(process.argv) else ''
        if module in {'ros2cli', 'usv_navigation', 'usv_localization',
                      'river_reflection', 'water_detect_preprocessing', 'lidar_camera_fusion'}:
            return 'ros'
    # ros2 daemon is launched as python -c; recognize its exact entry point.
    if ('--name' in process.argv and 'ros2-daemon' in process.argv and
            any(a.startswith('from ros2cli.daemon.daemonize import main')
                for a in process.argv)):
        return 'ros'
    return None


def device_numbers(paths):
    result = {}
    for path in paths:
        try:
            info = Path(path).stat()
            if stat.S_ISCHR(info.st_mode):
                result[info.st_rdev] = str(path)
        except FileNotFoundError:
            pass
    return result


def has_ros_runtime(pid):
    """Recognize orphan nodes from other workspaces by their loaded ROS runtime."""
    try:
        with Path(f'/proc/{pid}/maps').open() as stream:
            for line in stream:
                if '/opt/ros/' in line and any(name in line for name in (
                        '/librcl.so', '/librclcpp.so', '/_rclpy_pybind11.')):
                    return True
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        pass
    return False


def device_users(snapshot, numbers):
    """Find accessible device descriptors, without opening any serial device."""
    found = {}
    if not numbers:
        return found
    for process in snapshot.values():
        if process.state == 'Z':
            continue
        try:
            for fd in (Path('/proc') / str(process.pid) / 'fd').iterdir():
                try:
                    info = fd.stat()
                    if stat.S_ISCHR(info.st_mode) and info.st_rdev in numbers:
                        found.setdefault(process.key, []).append(numbers[info.st_rdev])
                except (FileNotFoundError, ProcessLookupError, PermissionError):
                    pass
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            pass
    return found


def send_signal(process, signum):
    """Signal the saved process identity; pidfd closes the PID reuse race."""
    descriptor = None
    try:
        if hasattr(os, 'pidfd_open') and hasattr(signal, 'pidfd_send_signal'):
            descriptor = os.pidfd_open(process.pid)
        current = read_process(process.pid)
        if current is None or current.key != process.key or current.state == 'Z':
            return
        if descriptor is not None:
            signal.pidfd_send_signal(descriptor, signum)
        else:
            os.kill(process.pid, signum)
    except ProcessLookupError:
        pass
    finally:
        if descriptor is not None:
            os.close(descriptor)


def user_service(pid, uid):
    """Find a leaf user service without selecting the whole user manager."""
    try:
        cgroup = Path(f'/proc/{pid}/cgroup').read_text()
    except (FileNotFoundError, PermissionError):
        return None
    marker = f'/user@{uid}.service/'
    for line in cgroup.splitlines():
        if marker in line:
            tail = line.split(marker, 1)[1].split('/')
            return next((part for part in reversed(tail) if part.endswith('.service')), None)
    return None


def service_property(unit, name):
    result = subprocess.run(
        ['systemctl', '--user', '--no-ask-password', 'show', unit,
         f'--property={name}', '--value'], capture_output=True, text=True, timeout=3)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or f'无法读取服务 {unit}')
    return result.stdout.strip()


class Cleaner:
    """Track descendants before parents exit, and repeatedly rescan for jobs."""

    def __init__(self, roots, devices=(), keep_terminals=False):
        self.roots = roots
        self.devices = devices
        self.keep_terminals = keep_terminals
        self.uid = os.getuid()
        self.tracked = {}
        self.errors = set()
        self.services = set()

    def scan(self):
        snapshot = processes()
        numbers = device_numbers(self.devices)
        holders = device_users(snapshot, numbers)
        selected = {}
        for process in snapshot.values():
            if process.pid in (1, os.getpid()) or process.state == 'Z':
                continue
            if Path(process.program).name in ('stop_all.py', 'stop_all.sh'):
                continue
            reason = self.tracked.get(process.key) or reason_for(
                process, self.roots, self.keep_terminals)
            if not reason and has_ros_runtime(process.pid):
                reason = 'ros'
            if process.key in holders and reason != 'terminal':
                reason = reason or 'serial_device'
            # Never close another user's terminals or unrelated descendants.
            if reason == 'terminal' and process.uid != self.uid:
                continue
            if reason:
                selected[process.pid] = (process, reason)
        changed = True
        while changed:
            changed = False
            for process in snapshot.values():
                if (process.pid in selected or process.pid in (1, os.getpid()) or
                        process.state == 'Z' or process.uid != self.uid or
                        Path(process.program).name in ('stop_all.py', 'stop_all.sh')):
                    continue
                if process.ppid in selected:
                    selected[process.pid] = (process, selected[process.ppid][1])
                    changed = True
        self.tracked.update({p.key: why for p, why in selected.values()})
        return selected

    def stop_services(self, selected, terminals=False):
        """Stop service managers first so Restart=always cannot resurrect nodes."""
        candidates = set()
        for process, why in selected.values():
            if process.uid == self.uid and (why == 'terminal') == terminals:
                unit = user_service(process.pid, self.uid)
                if unit:
                    candidates.add(unit)
        for unit in candidates - self.services:
            try:
                if unit == user_service(os.getpid(), self.uid):
                    # A fallback worker may share a caller service. Never
                    # stop that cgroup out from under the cleanup task.
                    continue
                main_pid = int(service_property(unit, 'MainPID') or '0')
                # A ROS descendant of a desktop/session service does not
                # authorize stopping that entire service.
                if main_pid not in selected:
                    continue
                process, why = selected[main_pid]
                if (why == 'terminal') != terminals or process.uid != self.uid:
                    continue
                print(f'停止用户服务：{unit}', flush=True)
                result = subprocess.run(
                    ['systemctl', '--user', '--no-ask-password', '--no-block', 'stop', unit],
                    capture_output=True, text=True, timeout=3)
                if result.returncode:
                    raise RuntimeError(result.stderr.strip())
                self.services.add(unit)
            except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
                self.errors.add(f'{unit}: {exc}')

    def phase(self, reasons, stages):
        """Bound waits and recheck identity immediately before every signal."""
        for signum, duration in stages:
            sent = set()
            deadline = time.monotonic() + duration
            quiet_since = None
            while time.monotonic() < deadline:
                active = [(p, why) for p, why in self.scan().values()
                          if reasons is None or why in reasons]
                if not active:
                    quiet_since = quiet_since or time.monotonic()
                    if time.monotonic() - quiet_since >= 0.5:
                        return
                else:
                    quiet_since = None
                for process, why in active:
                    if process.key in sent or process.uid != self.uid:
                        continue
                    sent.add(process.key)
                    print(f'{signal.Signals(signum).name}: PID {process.pid} '
                          f'{Path(process.program).name} ({why})', flush=True)
                    try:
                        if process.state in ('T', 't'):
                            send_signal(process, signal.SIGCONT)
                        send_signal(process, signum)
                    except (PermissionError, OSError) as exc:
                        self.errors.add(f'PID {process.pid}: {exc}')
                time.sleep(0.15)

    def stop(self):
        # Release MPC's RC override while MAVROS is still available. A managed
        # session also cancels its route through its own supervisor shutdown.
        self.phase({'supervisor', 'control'}, [(signal.SIGINT, 6)])
        self.stop_services(self.scan())
        jobs = {'supervisor', 'control', 'launcher', 'ros', 'project', 'serial_device'}
        self.phase(jobs, [(signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 3)])
        if not self.keep_terminals:
            self.stop_services(self.scan(), terminals=True)
            self.phase({'terminal'}, [(signal.SIGTERM, 4), (signal.SIGKILL, 3)])
        # Catch orphaned descendants and late respawns after terminal closure.
        self.phase(None, [(signal.SIGTERM, 3), (signal.SIGKILL, 3)])
        return self.scan()

    def remaining_services(self):
        remaining = []
        for unit in sorted(self.services):
            try:
                state = service_property(unit, 'ActiveState')
                if state not in ('inactive', 'failed'):
                    remaining.append({'unit': unit, 'state': state})
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                remaining.append({'unit': unit, 'state': str(exc)})
        return remaining


def describe(selected):
    return [{'pid': p.pid, 'start': p.start, 'uid': p.uid, 'state': p.state,
             'program': p.program, 'reason': why} for p, why in selected.values()]


def write_report(path, report):
    temporary = path.with_suffix(f'.{os.getpid()}.tmp')
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    temporary.replace(path)


def main(argv=None):
    parser = argparse.ArgumentParser(description='停止 ROS/项目进程及当前用户所有终端')
    parser.add_argument('--dry-run', action='store_true', help='仅预览，不发送任何信号')
    parser.add_argument('--check', action='store_true', help='复查残留；存在时返回非零')
    parser.add_argument('--status', action='store_true', help='读取上一次清理报告')
    parser.add_argument('--keep-terminals', action='store_true', help='保留终端和非 ROS 终端任务')
    parser.add_argument('--device', action='append', default=[], help='额外需要释放的串口')
    parser.add_argument('--_worker', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--_log', default='', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    root = Path(__file__).resolve().parents[3]
    runtime = root / '.usv_logs/stop_all'
    report_path = runtime / 'latest.json'
    if args.status:
        if not report_path.exists():
            print('尚无清理报告。')
            return 1
        print(report_path.read_text())
        return 0
    if os.geteuid() == 0:
        parser.error('请以 jetson 用户运行，不要 sudo；本脚本关闭当前用户的终端。')
    roots = [root, Path.home() / 'water_detect', Path.home() / 'water_detcet']
    devices = ['/dev/ttyTHS1', '/dev/unilidar-l1', *args.device]
    state_path = root / '.usv_logs/real_boat/state.json'
    if state_path.exists():
        try:
            options = json.loads(state_path.read_text()).get('options', {})
            devices.extend(options[k] for k in ('fcu_port', 'lidar_port') if k in options)
        except (ValueError, OSError):
            pass
    cleaner = Cleaner(roots, devices, args.keep_terminals)
    if args.dry_run or args.check:
        selected = describe(cleaner.scan())
        print(json.dumps(selected, ensure_ascii=False, indent=2))
        print(f'发现 {len(selected)} 个待清理进程；未发送信号。')
        return int(args.check and bool(selected))
    runtime.mkdir(parents=True, exist_ok=True)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    if not args._worker:
        log = runtime / (time.strftime('%Y%m%d_%H%M%S') + f'_{os.getpid()}.log')
        command = [sys.executable, str(Path(__file__).resolve()), '--_worker', '--_log', str(log)]
        if args.keep_terminals:
            command.append('--keep-terminals')
        for device in args.device:
            command.extend(['--device', device])
        # setsid alone does not escape a terminal service's systemd cgroup.
        # A separate transient user service survives terminal service shutdown.
        if shutil.which('systemd-run') and Path(f'/run/user/{os.getuid()}/bus').exists():
            command = [
                'systemd-run', '--user', '--quiet', '--collect', '--wait', '--pipe',
                '--service-type=exec', f'--unit=usv-stop-all-{os.getpid()}', *command]
        elif not args.keep_terminals and user_service(os.getpid(), os.getuid()):
            print('无法隔离清理任务与终端服务；请使用 --keep-terminals。', file=sys.stderr)
            return 1
        terminal_note = ('保留终端。' if args.keep_terminals else
                         '当前用户的全部终端窗口也会关闭。')
        print('开始清理。' + terminal_note, flush=True)
        print(f'清理日志：{log}\n结果报告：{report_path}', flush=True)
        with log.open('w') as stream:
            worker = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stream,
                                      stderr=subprocess.STDOUT, start_new_session=True)
        return worker.wait()
    with (runtime / 'cleanup.lock').open('a+') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('已有清理任务在运行，请查看最新报告。', flush=True)
            return 2
        report = {'phase': 'STOPPING', 'pid': os.getpid(), 'log': args._log,
                  'keep_terminals': args.keep_terminals, 'started_at': time.time()}
        write_report(report_path, report)
        try:
            remaining = cleaner.stop()
            remaining_units = cleaner.remaining_services()
            report.update(phase='FAILED' if remaining or remaining_units else 'CLEAN',
                          remaining=describe(remaining), errors=sorted(cleaner.errors),
                          stopped_services=sorted(cleaner.services),
                          remaining_services=remaining_units,
                          devices_checked=devices, finished_at=time.time())
        except Exception as exc:
            report.update(phase='FAILED', error=str(exc), finished_at=time.time())
        write_report(report_path, report)
        print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
        return int(report['phase'] != 'CLEAN')


if __name__ == '__main__':
    sys.exit(main())
