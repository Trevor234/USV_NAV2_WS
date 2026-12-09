"""Manage an owned real-boat test session and its startup diagnostics."""

import argparse
import datetime
import fcntl
import json
import os
from pathlib import Path
import signal
import stat
import subprocess
import sys
import time


def process_identity(pid):
    """Bind process ownership to boot ID and start time, not a reusable PID."""
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().split(') ', 1)[1].split()
        if fields[0] == 'Z':
            return None
        return [Path('/proc/sys/kernel/random/boot_id').read_text().strip(), fields[19]]
    except (FileNotFoundError, ProcessLookupError):
        return None


def owned_process(record):
    return bool(record and record.get('identity') and
                process_identity(record['pid']) == record['identity'])


def owned_group_members(record):
    """Find descendants only while a saved identity still owns the session."""
    anchors = [record, *record.get('members', [])]
    if not any(owned_process(anchor) for anchor in anchors):
        return []
    members = []
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            fields = path.read_text().split(') ', 1)[1].split()
            if (fields[0] != 'Z' and int(fields[2]) == record['pid'] and
                    int(fields[3]) == record['pid']):
                pid = int(path.parent.name)
                members.append({'pid': pid, 'identity': process_identity(pid)})
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    record['members'] = members
    return members


def stop_owned_group(record):
    """Wait for owned descendants, including those whose launch parent exited."""
    for sig, timeout in [(signal.SIGINT, 12), (signal.SIGTERM, 3),
                         (signal.SIGKILL, 3)]:
        if not owned_group_members(record):
            return
        try:
            os.killpg(record['pid'], sig)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not owned_group_members(record):
                return
            time.sleep(0.1)
    raise RuntimeError(f"子进程组仍未退出：{record['pid']}")


def write_state(path, state):
    temp = path.with_suffix(f'.{os.getpid()}.tmp')
    temp.write_text(json.dumps(state, ensure_ascii=False, indent=2))
    temp.replace(path)


def read_state(path):
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, ValueError):
        return {}


def device_errors(path):
    """Check device presence and ownership without opening the serial port."""
    p = Path(path)
    if not p.exists():
        return [f'设备不存在：{path}']
    if not stat.S_ISCHR(p.stat().st_mode):
        return [f'不是字符设备：{path}']
    if not os.access(p, os.R_OK | os.W_OK):
        return [f'串口无读写权限：{path}（检查 dialout 组）']
    result = subprocess.run(['fuser', str(p)], capture_output=True, text=True)
    if result.returncode == 0:
        return [f'串口已被进程占用：{path}，PID {result.stdout.strip()}']
    if result.stderr.strip():
        return [f'无法核对串口占用：{result.stderr.strip()}']
    return []


def build_commands(root, args):
    """Use the existing real YAML and true FC state; never load bench inputs."""
    nav = root / 'src/usv_navigation/config'
    sensor_args = [
        'ros2', 'launch', 'my_mapping_launcher', 'real_boat_system.launch.py',
        f'lidar_port:={args.lidar_port}',
        'initialize_lidar_working_mode:=false',
        'gps_protocol:=mavros', 'start_mpc:=false', 'use_ntrip:=false',
        'mission_upload_enabled:=false',
        f'mission_download_enabled:={str(args.goal_source == "mission").lower()}',
        'target_input_via_mavlink:=true', 'rviz:=false',
        f'nav2_params_file:={nav / "nav2_params_real.yaml"}',
        'cloud_filter_params_file:=' + str(
            root / 'src/usv_cloud_filter/config/cloud_filter_params_real.yaml'),
        f'heading_offset_deg:={args.heading_offset_deg}',
    ]
    for axis, value in zip('xyz', args.gps_offset):
        sensor_args.append(f'gps_{axis}:={value}')
    commands = {
        'mavros': ['ros2', 'launch', 'usv_bringup', 'mavros.launch.py',
                   f'fcu_url:={args.fcu_port}:{args.baud}',
                   f'gcs_url:={args.gcs_url or chr(39) + chr(39)}'],
        'sensors_navigation': sensor_args,
        'control': ['ros2', 'launch', 'usv_navigation',
                    'real_boat_control.launch.py'],
        'rviz': ['rviz2', '-d', str(nav / 'real_boat_test.rviz')],
    }
    if args.ntrip:
        commands['ntrip'] = ['ros2', 'launch', 'usv_bringup', 'ntrip.launch.py']
    return commands


def preflight(root, args, hardware=True):
    from ament_index_python.packages import get_package_prefix

    errors = []
    expected = {
        'unitree_lidar_ros2': root / 'install/real_boat_integration/unitree_lidar_ros2',
        'usv_navigation': root / 'install/real_boat_integration/usv_navigation',
        'usv_localization': root / 'install/real_boat_integration/usv_localization',
        'my_mapping_launcher': root / 'install/real_boat_integration/my_mapping_launcher',
    }
    for package, prefix in expected.items():
        try:
            if Path(get_package_prefix(package)).resolve() != prefix.resolve():
                errors.append(f'{package} 未加载实船构建，请运行 ./build_real_boat.sh')
        except LookupError:
            errors.append(f'缺少包 {package}，请运行 ./build_real_boat.sh')
    for package, executable in [('unitree_lidar_ros2', 'unitree_lidar_ros2_node'),
                                ('point_lio', 'pointlio_mapping'),
                                ('usv_cloud_filter', 'obstacle_filter'),
                                ('usv_mpc_cpp', 'mpc_node'),
                                ('usv_safety_cpp', 'mode_manager_node')]:
        try:
            path = Path(get_package_prefix(package)) / 'lib' / package / executable
            if not os.access(path, os.X_OK):
                errors.append(f'缺少可执行程序 {path}')
        except LookupError:
            errors.append(f'缺少包 {package}')
    nav_share = root / 'install/real_boat_integration/usv_navigation/share/usv_navigation'
    if not (nav_share / 'launch/real_boat_control.launch.py').exists():
        errors.append('尚未安装实船控制启动文件，请运行 ./build_real_boat.sh')
    if os.environ.get('ROS_DOMAIN_ID') != '0':
        errors.append('本入口必须使用实船 ROS_DOMAIN_ID=0')
    if hardware:
        for device in (args.fcu_port, args.lidar_port):
            errors.extend(device_errors(device))
        if Path(args.fcu_port).resolve() == Path(args.lidar_port).resolve():
            errors.append('飞控和雷达不能使用同一个串口')
    return errors


class Session:
    """Own only the child process groups created by this invocation."""

    def __init__(self, directory, record, state_path=None):
        self.directory = directory
        self.record = record
        self.children = []
        self.state_path = state_path
        self.last_members_refresh = 0.0

    def spawn(self, name, command, critical=True):
        log = self.directory / f'{name}.log'
        with log.open('w') as stream:
            child = subprocess.Popen(command, stdin=subprocess.DEVNULL,
                                     stdout=stream, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        entry = {'name': name, 'pid': child.pid,
                 'identity': process_identity(child.pid), 'log': str(log),
                 'critical': critical}
        self.children.append((child, entry))
        self.record['children'].append(entry)
        owned_group_members(entry)
        if self.state_path is not None:
            write_state(self.state_path, self.record)

    def check_children(self):
        now = time.monotonic()
        refresh_members = now - self.last_members_refresh >= 1.0
        for child, entry in self.children:
            if refresh_members:
                owned_group_members(entry)
            code = child.poll()
            if entry['critical'] and code is not None:
                raise RuntimeError(
                    f"{entry['name']} 已退出（{code}），日志：{entry['log']}")
        if refresh_members:
            self.last_members_refresh = now

    def close(self):
        # Stop control before MAVROS; its shutdown releases RC override while
        # the MAVLink transport is still alive. Then stop mapping gracefully.
        errors = []
        for child, entry in reversed(self.children):
            try:
                stop_owned_group(entry)
                child.wait(timeout=1)
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError('; '.join(errors))


def supervise(root, directory, state_path, args):
    import rclpy
    from usv_navigation.real_boat_readiness import ReadinessProbe

    lock = (state_path.parent / 'session.lock').open('a+')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('实船启动器已经运行，请使用 status 查看。', flush=True)
        return 2
    record = {'pid': os.getpid(), 'identity': process_identity(os.getpid()),
              'phase': 'STARTING', 'log_dir': str(directory), 'children': [],
              'options': {k: v for k, v in vars(args).items() if not k.startswith('_')},
              'ros_domain_id': 0, 'updated_at': time.time()}
    session = Session(directory, record, state_path)
    stopping = False
    navigation_started = False

    def stop_requested(_signum, _frame):
        nonlocal stopping
        stopping = True

    probe = None
    initialized = False
    exit_code = 0
    try:
        signal.signal(signal.SIGINT, stop_requested)
        signal.signal(signal.SIGTERM, stop_requested)
        write_state(state_path, record)
        errors = preflight(root, args)
        if errors:
            raise RuntimeError('\n'.join(errors))
        rclpy.init()
        initialized = True
        # Reinstall handlers after rclpy initialization so Ctrl+C can cancel
        # the route before tearing down ROS publishers.
        signal.signal(signal.SIGINT, stop_requested)
        signal.signal(signal.SIGTERM, stop_requested)
        probe = ReadinessProbe()
        discovery_until = time.monotonic() + 2.0
        while not stopping and time.monotonic() < discovery_until:
            probe.spin()
        conflicts = set(probe.node.get_node_names()) & {
            'bench_inputs', 'laserMapping', 'planner_server', 'ekf_filter_node',
            'mpc_controller_node', 'mavros_adapter', 'unitree_lidar_ros2_node'}
        if conflicts:
            raise RuntimeError('ROS 域 0 已有导航节点：' + ', '.join(sorted(conflicts)))
        if stopping:
            return 0
        commands = build_commands(root, args)
        session.spawn('mavros', commands['mavros'])
        if args.ntrip:
            session.spawn('ntrip', commands['ntrip'])
        session.spawn('sensors_navigation', commands['sensors_navigation'])
        navigation_started = True
        if not args.headless and os.environ.get('DISPLAY'):
            session.spawn('rviz', commands['rviz'], critical=False)
        elif not args.headless:
            record['display_note'] = '无 DISPLAY，已使用无界面模式'
        record['phase'] = 'WAITING_INPUTS'
        deadline = time.monotonic() + args.startup_timeout
        ready_since = None
        control_started = False
        startup_complete = False
        last_report = 0.0
        while not stopping:
            probe.spin()
            session.check_children()
            now = time.monotonic()
            health = probe.snapshot(initializing=not startup_complete,
                                    require_mpc=control_started)
            # An armed FC is a startup failure, not permission to start MPC.
            if not startup_complete and health['fcu'].get('armed'):
                raise RuntimeError('飞控已解锁：本次启动已取消，请先解除解锁再启动。')
            if not startup_complete:
                if health['ready']:
                    ready_since = now if ready_since is None else ready_since
                    if now - ready_since >= 3.0:
                        if not control_started:
                            session.spawn('control', commands['control'])
                            control_started = True
                            record['phase'] = 'STARTING_CONTROL'
                            ready_since = None
                        else:
                            startup_complete = True
                            record['phase'] = 'READY'
                else:
                    ready_since = None
                if now > deadline:
                    raise RuntimeError('启动等待超时：' + '; '.join(
                        health['waiting_for'].values()))
            else:
                record['phase'] = 'READY' if health['ready'] else 'DEGRADED'
            if now - last_report >= 1.0:
                record['health'] = health
                record['updated_at'] = time.time()
                write_state(state_path, record)
                last_report = now
    except Exception as exc:
        exit_code = 1
        record['error'] = str(exc)
        print(str(exc), flush=True)
    finally:
        if probe is not None and navigation_started:
            try:
                probe.cancel()
            except Exception:
                pass
        record['phase'] = 'STOPPING'
        record['updated_at'] = time.time()
        write_state(state_path, record)
        try:
            session.close()
        except Exception as exc:
            exit_code = 1
            record['error'] = record.get('error', '') + f' 清理失败：{exc}'
        if probe is not None:
            probe.close()
        if initialized and rclpy.ok():
            rclpy.shutdown()
        record['phase'] = 'FAILED' if exit_code else 'STOPPED'
        record['updated_at'] = time.time()
        write_state(state_path, record)
        lock.close()
    return exit_code


def show_status(record):
    live = owned_process(record)
    phase = record.get('phase', 'NOT_STARTED')
    if not live and phase not in ('NOT_STARTED', 'STOPPED', 'FAILED'):
        phase = 'EXITED'
    print(f"实船测试：{phase} | ROS_DOMAIN_ID=0")
    if record.get('log_dir'):
        print('日志：' + record['log_dir'])
    if record.get('error'):
        print(record['error'])
    health = record.get('health', {})
    if live and time.time() - record.get('updated_at', 0) > 5:
        print('状态报告已超过 5 秒未更新，请检查 supervisor.log')
    if health:
        print('飞控：' + str(health.get('fcu', {})))
        print('RTK：' + str(health.get('rtk', {})))
        for reason in health.get('waiting_for', {}).values():
            print('  等待：' + reason)


def stop_session(state_path):
    record = read_state(state_path)
    if not owned_process(record):
        # A killed supervisor may have left children. Only act on saved,
        # identity-matched process groups, never broad pkill patterns.
        for child in reversed(record.get('children', [])):
            stop_owned_group(child)
        print('主启动器未运行；已清理仍存活的本次子进程。')
        return 0
    os.kill(record['pid'], signal.SIGINT)
    deadline = time.monotonic() + 90.0
    while time.monotonic() < deadline:
        if not owned_process(record):
            print('本次实船测试进程已停止。')
            return 0
        time.sleep(0.2)
    print('停止仍未完成，请查看日志；没有终止其他会话的进程。', file=sys.stderr)
    return 1


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description='实船测试一键启动；默认 start')
    parser.add_argument('command', nargs='?', default='start',
                        choices=['start', 'stop', 'restart', 'status', 'check', 'logs', '_run'])
    parser.add_argument('--fcu-port', default='/dev/ttyTHS1')
    parser.add_argument('--baud', type=int, default=921600)
    parser.add_argument('--lidar-port', default='/dev/unilidar-l1')
    parser.add_argument('--goal-source', choices=['rviz', 'mission'], default='rviz')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--ntrip', action='store_true', help='使用已有 NTRIP 配置注入差分')
    parser.add_argument('--gcs-url', default='', help='可选 MAVLink 地面站转发地址')
    parser.add_argument('--gps-offset', nargs=3, type=float, default=[0., 0., 0.],
                        metavar=('X', 'Y', 'Z'), help='RTK 天线相对 base_link 的实测偏移（米）')
    parser.add_argument('--heading-offset-deg', type=float, default=0.)
    parser.add_argument('--startup-timeout', type=float, default=180.)
    parser.add_argument('--dry-run', action='store_true', help='仅显示命令和构建检查，不打开设备')
    parser.add_argument('--_log-dir', default='', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if not 1 <= args.baud <= 4000000 or args.startup_timeout < 30:
        parser.error('波特率必须有效，启动超时至少 30 秒')
    import math
    if not all(math.isfinite(x) for x in [*args.gps_offset, args.heading_offset_deg]):
        parser.error('安装偏移和航向修正必须是有限数值')
    return args


def main(argv=None):
    args = parse_args(argv)
    root = Path(os.environ.get('USV_PROJECT_ROOT', Path(__file__).resolve().parents[3]))
    runtime = root / '.usv_logs/real_boat'
    runtime.mkdir(parents=True, exist_ok=True)
    state_path = runtime / 'state.json'
    if args.dry_run:
        errors = preflight(root, args, hardware=False)
        for error in errors:
            print(error, file=sys.stderr)
        print(json.dumps(build_commands(root, args), ensure_ascii=False, indent=2))
        return 1 if errors else 0
    if args.command == '_run':
        return supervise(root, Path(args._log_dir), state_path, args)
    if args.command == 'status':
        show_status(read_state(state_path))
        return 0
    if args.command == 'logs':
        state = read_state(state_path)
        if not state.get('log_dir'):
            print('尚无实船启动日志。')
            return 1
        print('日志目录：' + state['log_dir'])
        for file in sorted(Path(state['log_dir']).glob('*.log')):
            print('\n' + file.name)
            print('\n'.join(file.read_text(errors='replace').splitlines()[-12:]))
        return 0
    if args.command == 'stop':
        return stop_session(state_path)
    if args.command == 'restart' and stop_session(state_path):
        return 1
    if args.command == 'check':
        errors = preflight(root, args)
        for error in errors:
            print(error, file=sys.stderr)
        print('设备/构建检查' + ('未通过。' if errors else '通过；启动后继续检查实时输入。'))
        return 1 if errors else 0
    record = read_state(state_path)
    if owned_process(record):
        show_status(record)
        print('已经运行，没有重复启动。')
        return 0
    directory = runtime / datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    directory.mkdir()
    command = [sys.executable, str(Path(__file__).resolve()), '_run',
               '--_log-dir', str(directory), '--fcu-port', args.fcu_port,
               '--baud', str(args.baud), '--lidar-port', args.lidar_port,
               '--goal-source', args.goal_source,
               '--heading-offset-deg', str(args.heading_offset_deg),
               '--startup-timeout', str(args.startup_timeout),
               '--gps-offset', *map(str, args.gps_offset)]
    if args.gcs_url:
        command.extend(['--gcs-url', args.gcs_url])
    for name in ['headless', 'ntrip']:
        if getattr(args, name):
            command.append('--' + name)
    with (directory / 'supervisor.log').open('w') as stream:
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL,
                                   stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
    print('实船启动中，保持未解锁和雷达静止。日志：' + str(directory), flush=True)
    try:
        next_print = 0.0
        while process.poll() is None:
            state = read_state(state_path)
            if state.get('pid') == process.pid:
                if state.get('phase') == 'READY':
                    show_status(state)
                    print('输入已就绪。由操作员确认目标，并通过遥控器/地面站选择 GUIDED 和解锁。')
                    return 0
                if time.monotonic() > next_print:
                    show_status(state)
                    next_print = time.monotonic() + 5.0
            time.sleep(0.2)
    except KeyboardInterrupt:
        os.kill(process.pid, signal.SIGINT)
        print('\n正在取消本次启动。')
        process.wait(timeout=90)
        return 130
    show_status(read_state(state_path))
    print((directory / 'supervisor.log').read_text(errors='replace')[-2000:])
    return process.returncode or 1


if __name__ == '__main__':
    sys.exit(main())
