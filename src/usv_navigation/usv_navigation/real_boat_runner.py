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


def recorder_name():
    return f'usv_bag_recorder_{os.getpid()}'


def finish_recording(node):
    """Flush this session's recorder while its ROS context is still available."""
    import rclpy
    from rosbag2_interfaces.srv import Stop

    client = node.create_client(Stop, f'/{recorder_name()}/stop')
    try:
        if not client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError('录包停止服务不可用')
        future = client.call_async(Stop.Request())
        if node.executor is None:
            rclpy.spin_until_future_complete(node, future, timeout_sec=4.0)
        else:
            node.executor.spin_until_future_complete(future, timeout_sec=4.0)
        if not future.done() or future.result() is None:
            raise RuntimeError('未收到录包停止回执')
    finally:
        node.destroy_client(client)


def build_commands(root, args):
    """Use the existing real YAML and true FC state; never load bench inputs."""
    nav = root / 'src/usv_navigation/config'
    sensor_args = [
        'ros2', 'launch', 'my_mapping_launcher', 'real_boat_system.launch.py',
        f'lidar_port:={args.lidar_port}',
        f'gps_port:={args.fcu_port}',
        'initialize_lidar_working_mode:=false',
        'gps_protocol:=mavros', 'start_mpc:=false', 'use_ntrip:=false',
        'mission_upload_enabled:=false', f'goal_source:={args.goal_source}',
        f'mission_download_enabled:={str(args.goal_source == "mission").lower()}',
        'target_input_via_mavlink:=true', 'rviz:=false',
        f'nav2_params_file:={nav / "nav2_params_real.yaml"}',
        'cloud_filter_params_file:=' + str(
            root / 'src/usv_cloud_filter/config/cloud_filter_params_real.yaml'),
        f'heading_offset_deg:={args.heading_offset_deg}',
    ]
    if args.shore_map:
        sensor_args.append(f'shore_map:={args.shore_map}')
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
    config = root / 'mppi_ws/src/usv_nav2_bringup/config'
    if args.controller == 'mppi' or args.goal_source == 'json':
        commands['mavros'][2:4] = ['usv_navigation', 'addon_mavros.launch.py']
    status = '/mpc/status'
    if args.controller == 'mppi':
        status = '/usv/fcu_bridge/status'
        sensor_args.extend(['use_mppi:=true', f'execution_status_topic:={status}'])
        commands['mavros'].append('use_mppi:=true')
        commands['control'] = [
            'ros2', 'run', 'usv_fcu_bridge', 'fcu_bridge_node', '--ros-args',
            '-p', 'output_mode:=mavros_guided_vel', '-p', 'odom_frame:=camera_init',
            '-p', 'fence_frame:=camera_init', '-p', 'vx_max:=0.8', '-p', 'wz_max:=0.45',
            '-r', '/odom:=/odometry/filtered', '-r', '/cmd_vel:=/usv/rolling/velocity',
        ]
    if args.goal_source == 'json':
        sensor_args.append('json_missions:=true')
        speed = 0.8 if args.controller == 'mppi' else 1.0
        commands['mission'] = [
            'ros2', 'run', 'usv_mission_adapter', 'mission_adapter_node', '--ros-args',
            '--params-file', str(config / 'mission_params.yaml'),
            '-p', 'mission_source:=json', '-p', 'allow_spin:=false',
            '-p', f'ws_bind_address:={args.ws_bind}', '-p', f'ws_port:={args.ws_port}',
            '-p', f'max_override_speed_mps:={speed}', '-p', 'min_orbit_radius_m:=7.0',
            '-p', 'standard_planner_id:=GridBased', '-p', 'cautious_planner_id:=GridBased',
            '-p', 'cautious_controller_id:=FollowPath',
            '-r', '/mavros/global_position/gp_origin:=/usv/rolling/origin',
            '-r', '/odom:=/usv/rolling/odom', '-r', f'/usv/fcu_bridge/status:={status}',
            '-r', 'navigate_to_pose:=/usv/rolling/navigate_to_pose',
            '-r', 'navigate_through_poses:=/usv/rolling/navigate_through_poses',
            '-r', 'spin:=/usv/rolling/disabled_spin',
        ]
    if args.record:
        commands['recorder'] = [
            'ros2', 'launch', 'usv_nav2_bringup', 'rosbag_record.launch.py',
            'rosbag_prefix:=lidar_project', f'rosbag_profile:={args.record}',
            f'rosbag_node_name:={recorder_name()}',
            f'rosbag_dir:={root / "data/real_boat_bags"}',
        ]
    if args.ntrip:
        commands['ntrip'] = ['ros2', 'launch', 'usv_bringup', 'ntrip.launch.py']
    return commands


def preflight(root, args, hardware=True):
    from ament_index_python.packages import get_package_prefix

    errors = []
    if args.shore_map:
        try:
            from usv_navigation.shore_geometry import load_chart
            load_chart(args.shore_map)
        except (ValueError, OSError, ImportError) as exc:
            errors.append(f'岸线或禁航区文件无效 {args.shore_map}，{exc}')
    expected = {
        'unitree_lidar_ros2': root / 'install/real_boat_integration/unitree_lidar_ros2',
        'usv_navigation': root / 'install/real_boat_integration/usv_navigation',
        'usv_localization': root / 'install/real_boat_integration/usv_localization',
        'my_mapping_launcher': root / 'install/real_boat_integration/my_mapping_launcher',
    }
    extras = set()
    if args.goal_source == 'json':
        extras.add('usv_mission_adapter')
        if args.ws_bind != '127.0.0.1' and not os.environ.get('USV_MISSION_WS_TOKEN', '').strip():
            errors.append('非本机任务入口需要环境变量 USV_MISSION_WS_TOKEN')
    if args.record:
        extras.add('usv_nav2_bringup')
    if args.controller == 'mppi':
        extras.update(['usv_fcu_bridge', 'usv_mppi_cuda', 'usv_nav2_bringup'])
        water = root / 'mppi_ws/install/usv_perception/lib/usv_perception/water_cloud_filter_node'
        if not os.access(water, os.X_OK):
            errors.append('缺少水面点云过滤器，请执行 ./build_real_boat.sh --addons')
    for package in sorted(extras):
        try:
            if Path(get_package_prefix(package)).resolve() != (
                    root / 'mppi_ws/install' / package).resolve():
                errors.append(f'{package} 来源错误，请检查 real_boat_env.sh')
        except LookupError:
            errors.append(f'缺少 {package}，请执行 ./build_real_boat.sh --addons')
    for package, prefix in expected.items():
        try:
            if Path(get_package_prefix(package)).resolve() != prefix.resolve():
                errors.append(f'{package} 未加载实船构建，请运行 ./build_real_boat.sh')
        except LookupError:
            errors.append(f'缺少包 {package}，请运行 ./build_real_boat.sh')
    executables = [('unitree_lidar_ros2', 'unitree_lidar_ros2_node'),
                   ('usv_navigation', 'fcu_localization'),
                   ('my_mapping_launcher', 'boat_mapper'),
                   ('point_lio', 'pointlio_mapping'),
                   ('usv_cloud_filter', 'obstacle_filter')]
    if args.controller == 'mpc':
        executables += [('usv_mpc_cpp', 'mpc_node'), ('usv_safety_cpp', 'mode_manager_node')]
    else:
        executables += [('usv_fcu_bridge', 'fcu_bridge_node'),
                        ('usv_navigation', 'rolling_mppi'),
                        ('usv_nav2_bringup', 'stamped_velocity_smoother'),
                        ('nav2_collision_monitor', 'collision_monitor')]
        if not (root / 'mppi_ws/install/usv_mppi_cuda/lib/libusv_mppi_controller.so').exists():
            errors.append('缺少 MPPI 插件，请执行 ./build_real_boat.sh --addons')
    if args.goal_source == 'json':
        executables.append(('usv_mission_adapter', 'mission_adapter_node'))
    if args.record:
        executables.append(('rosbag2_transport', 'recorder'))
    for package, executable in executables:
        try:
            path = Path(get_package_prefix(package)) / 'lib' / package / executable
            if not os.access(path, os.X_OK):
                errors.append(f'缺少可执行程序 {path}')
        except LookupError:
            errors.append(f'缺少包 {package}')
    nav_share = root / 'install/real_boat_integration/usv_navigation/share/usv_navigation'
    if args.controller == 'mpc' and not (nav_share / 'launch/real_boat_control.launch.py').exists():
        errors.append('尚未安装实船控制启动文件，请运行 ./build_real_boat.sh')
    if args.controller == 'mppi' and not (nav_share / 'launch/mppi_navigation.launch.py').exists():
        errors.append('缺少 MPPI 启动文件，请执行 ./build_real_boat.sh --addons')
    if args.controller == 'mppi' or args.goal_source == 'json':
        if not (nav_share / 'launch/addon_mavros.launch.py').exists():
            errors.append('请更新实船启动文件，执行 ./build_real_boat.sh --addons')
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
            if entry['name'] == 'recorder' and code is not None:
                self.record['recording_error'] = f"录包已退出（{code}），查看 {entry['log']}"
            if entry['critical'] and code is not None:
                raise RuntimeError(
                    f"{entry['name']} 已退出（{code}），日志：{entry['log']}")
        if refresh_members:
            self.last_members_refresh = now

    def close(self, node=None):
        # Stop control before MAVROS; its shutdown releases RC override while
        # the MAVLink transport is still alive. Then stop mapping gracefully.
        errors = []
        for child, entry in reversed(self.children):
            if (entry['name'] == 'recorder' and node is not None and
                    child.poll() is None and owned_process(entry)):
                try:
                    finish_recording(node)
                except Exception as exc:
                    self.record['recording_error'] = f'{exc}，改用信号停止，请核对录包。'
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
        probe = ReadinessProbe(controller=args.controller, json_missions=args.goal_source == 'json')
        if args.shore_map:
            probe.require_shore()
        discovery_until = time.monotonic() + 2.0
        while not stopping and time.monotonic() < discovery_until:
            probe.spin()
        conflicts = set(probe.node.get_node_names()) & {
            'bench_inputs', 'laserMapping', 'boat_mapper', 'planner_server', 'ekf_filter_node',
            'fcu_localization', 'navsat_transform_node', 'heading_to_imu',
            'mpc_controller_node', 'mavros_adapter', 'unitree_lidar_ros2_node',
            'usv_fcu_bridge', 'mission_adapter', 'rolling_mppi', 'controller_server',
            'geodetic_goal_planner', 'mavros', 'mavros_node', 'water_cloud_filter_node'}
        if conflicts:
            raise RuntimeError('ROS 域 0 已有导航节点：' + ', '.join(sorted(conflicts)))
        for topic in ('/mavros/setpoint_velocity/cmd_vel', '/mavros/rc/override'):
            if probe.node.count_publishers(topic):
                raise RuntimeError(f'已有控制节点正在发布 {topic}，本次启动已取消')
        if stopping:
            return 0
        commands = build_commands(root, args)
        if args.record:
            session.spawn('recorder', commands['recorder'], critical=False)
        session.spawn('mavros', commands['mavros'])
        if args.ntrip:
            session.spawn('ntrip', commands['ntrip'])
        session.spawn('sensors_navigation', commands['sensors_navigation'])
        navigation_started = True
        if args.goal_source == 'json':
            session.spawn('mission', commands['mission'])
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
                                    require_control=control_started)
            # Both control backends require an unarmed FC during startup.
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
            session.close(probe.node if probe is not None else None)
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
    options = record.get('options', {})
    if options:
        print(f"控制器 {options.get('controller', 'mpc').upper()} | "
              f"任务源 {options.get('goal_source', 'rviz')} | 录包 {options.get('record') or '关闭'}")
        if options.get('shore_map'):
            print('静态岸线与禁航区文件 ' + options['shore_map'])
    if record.get('log_dir'):
        print('日志：' + record['log_dir'])
    if record.get('error'):
        print(record['error'])
    if record.get('recording_error'):
        print(record['recording_error'])
    health = record.get('health', {})
    if live and time.time() - record.get('updated_at', 0) > 5:
        print('状态报告已超过 5 秒未更新，请检查 supervisor.log')
    if health:
        if 'control_state' in health:
            print('控制状态 ' + health['control_state'])
        if health.get('shore'):
            shore = health['shore']
            print(f"静态图层 {shore['state']} | 图形 {shore.get('features', 0)} | "
                  f"禁入栅格 {shore.get('occupied', 0)}")
        if 'mapping' in health:
            mapping = health['mapping']
            print(f"建图 {mapping['source']} | {mapping.get('reason', '')} | "
                  f"已占用体素 {mapping.get('voxels', 0)}")
            if mapping.get('map_full'):
                print('建图已到体素上限，请保存当前地图')
        if 'lifecycle' in health:
            print('Nav2 ' + '  '.join(f'{k}={v}' for k, v in health['lifecycle'].items()))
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
    parser.add_argument('--goal-source', choices=['rviz', 'mission', 'json'], default='rviz')
    parser.add_argument('--shore-map', type=lambda s: str(Path(s).expanduser().resolve()),
                        metavar='FILE', help='实船 WGS84 GeoJSON 岸线和禁航区文件')
    parser.add_argument('--controller', choices=['mppi', 'mpc'], default='mppi',
                        help='默认用 MPPI 跟踪滚动路径并输出 GUIDED 速度，mpc 选择原 RC 控制器')
    parser.add_argument('--record', choices=['full', 'light', 'all'])
    parser.add_argument('--ws-bind', default='127.0.0.1')
    parser.add_argument('--ws-port', type=int, default=8765)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--ntrip', action='store_true', help='使用已有 NTRIP 配置注入差分')
    parser.add_argument('--gcs-url', default='', help='可选 MAVLink 地面站转发地址')
    parser.add_argument('--gps-offset', nargs=3, type=float, default=[0., 0., 0.],
                        metavar=('X', 'Y', 'Z'), help='仅标记天线 TF，飞控已输出船中心位置')
    parser.add_argument('--heading-offset-deg', type=float, default=0.,
                        help='仅修正 GPS1 基线诊断航向，不修改飞控融合姿态')
    parser.add_argument('--startup-timeout', type=float, default=180.)
    parser.add_argument('--dry-run', action='store_true', help='仅显示命令和构建检查，不打开设备')
    parser.add_argument('--_log-dir', default='', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    from ipaddress import IPv4Address
    try:
        IPv4Address(args.ws_bind)
    except ValueError:
        parser.error('--ws-bind 必须为 IPv4 地址')
    if not 1 <= args.ws_port <= 65535:
        parser.error('--ws-port 必须在 1 到 65535 之间')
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
               '--goal-source', args.goal_source, '--controller', args.controller,
               '--ws-bind', args.ws_bind, '--ws-port', str(args.ws_port),
               '--heading-offset-deg', str(args.heading_offset_deg),
               '--startup-timeout', str(args.startup_timeout),
               '--gps-offset', *map(str, args.gps_offset)]
    if args.record:
        command.extend(['--record', args.record])
    if args.shore_map:
        command.extend(['--shore-map', args.shore_map])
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
