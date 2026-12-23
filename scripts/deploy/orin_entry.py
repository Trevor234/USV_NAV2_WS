"""Local device selection and process ownership for the upstream real_orin launch."""

import argparse
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time


WORKSPACE = Path(__file__).resolve().parents[2]
STATE = Path.home() / '.local/state/usv-nav2'
LAUNCH = ['ros2', 'launch', 'usv_nav2_bringup', 'real_orin.launch.py']
EDGE = ('usv_description', 'usv_localization', 'usv_perception', 'usv_cloud_filter',
        'point_lio', 'usv_mppi_cuda', 'usv_fcu_bridge', 'usv_mission_adapter',
        'usv_navigation', 'my_mapping_launcher', 'usv_nav2_bringup')


def device(*paths):
    return next((p for p in paths if Path(p).exists()), paths[-1])


def parse(argv):
    parser = argparse.ArgumentParser(
        prog='start_real_boat.sh',
        description='使用 USV_NAV2_WS 的 real_orin.launch.py。可追加原生 name:=value 参数。',
        epilog='WebSocket 航点、建图和动态跟踪用 start --goal-source json --mapping --dynamic-tracker',
        allow_abbrev=False)
    parser.add_argument('action', nargs='?', default='start',
                        choices=('start', 'restart', 'stop', 'status', 'logs', 'check'))
    parser.add_argument('--dry-run', action='store_true', help='仅解析启动配置，不启动任何节点')
    parser.add_argument('--controller', choices=['mppi'], help='使用同事的 Nav2 控制器')
    parser.add_argument('--goal-source', choices=('mission', 'mavros', 'json', 'both'))
    parser.add_argument('--fcu-port')
    parser.add_argument('--baud', type=int, default=921600)
    parser.add_argument('--lidar-port')
    parser.add_argument('--shore-map')
    parser.add_argument('--mapping', action='store_true')
    parser.add_argument('--dynamic-tracker', action='store_true')
    parser.add_argument('--ntrip', action='store_true')
    parser.add_argument('--record', choices=('full', 'light', 'all'))
    parser.add_argument('--ws-bind', default='127.0.0.1')
    parser.add_argument('--ws-port', type=int)
    parser.add_argument('--rviz', action='store_true', help='打开 Nav2 及已启用的 Point-LIO 视图')
    parser.add_argument('--headless', action='store_false', dest='rviz', help='不启动 RViz')
    native = [a for a in argv if ':=' in a and not a.startswith('-')]
    args = parser.parse_args([a for a in argv if a not in native])
    fcu = args.fcu_port or device('/dev/usv-fcu', '/dev/ttyTHS1')
    lidar = args.lidar_port or device('/dev/usv-lidar', '/dev/unilidar-l1', '/dev/ttyUSB0')
    options = dict(fcu_url=f'{fcu}:{args.baud}', lidar_port=lidar,
                   mppi_backend='cuda', ws_bind_address=args.ws_bind)
    if args.goal_source:
        mavros = args.goal_source in ('mavros', 'mission')
        options['mission_source'] = 'mavros' if mavros else args.goal_source
        if mavros:
            options['auto_pull'] = 'true'
    if args.shore_map:
        options.update(enable_shore_map='true', shore_map=str(Path(args.shore_map).expanduser().resolve()))
    if args.record:
        options.update(enable_rosbag='true', rosbag_profile=args.record)
    if args.ws_port is not None:
        options['ws_port'] = str(args.ws_port)
    for name in ('mapping', 'dynamic_tracker', 'ntrip'):
        if getattr(args, name):
            options['enable_' + name] = 'true'
    if args.rviz:
        options['enable_rviz'] = 'true'
    for item in native:
        key, value = item.split(':=', 1)
        options[key] = value
    if not 1 <= int(options.get('ws_port', '8765')) <= 65535:
        parser.error('WebSocket 端口无效')
    return args, options


def inspect_launch(options):
    """Resolve the upstream launch parameters without visiting any Node actions."""
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    for pkg in EDGE:
        installed = Path(get_package_prefix(pkg)).resolve()
        if installed != (WORKSPACE / 'install' / pkg).resolve():
            raise RuntimeError(f'{pkg} 来自另一工作区 {installed}')
    path = Path(get_package_share_directory(LAUNCH[2])) / 'launch' / LAUNCH[3]
    spec = importlib.util.spec_from_file_location('real_orin', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ctx = LaunchContext()
    ctx.launch_configurations.update(options)
    actions = module.generate_launch_description().entities
    params = {a.name: a for a in actions if isinstance(a, DeclareLaunchArgument)}
    unknown = set(options) - params.keys()
    if unknown:
        raise ValueError('real_orin 不支持参数 ' + ', '.join(sorted(unknown)))
    for arg in params.values():
        arg.execute(ctx)
    for action in actions:
        if isinstance(action, OpaqueFunction):
            action.execute(ctx)
    return ctx.launch_configurations


def devices(cfg):
    paths = []
    if cfg['fcu_url'].startswith('/'):
        paths.append(cfg['fcu_url'].rsplit(':', 1)[0])
    if (cfg['enable_lidar'] == 'true' and cfg['lidar_source'] == 'unitree_l1'
            and cfg['lidar_transport'] == 'serial'):
        paths.append(cfg['lidar_port'])
    return paths


def process_identity(pid):
    """Only manage the exact launch process from this boot, never an arbitrary PID."""
    try:
        proc = Path('/proc') / str(pid)
        fields = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
        cmd = (proc / 'cmdline').read_bytes().split(b'\0')
        if (fields[0] == 'Z' or int(fields[3]) != pid or
                not all(x.encode() in cmd for x in LAUNCH[1:])):
            return None
        return [Path('/proc/sys/kernel/random/boot_id').read_text().strip(), fields[19]]
    except (OSError, ValueError, IndexError):
        return None


def stop(record):
    pid = record['pid']
    if process_identity(pid) != record['identity']:
        return
    os.kill(pid, signal.SIGINT)
    for _ in range(300):
        if process_identity(pid) != record['identity']:
            print('本机 real_orin 启动进程已退出')
            return
        time.sleep(0.1)
    raise RuntimeError('进程尚未退出，请查看 logs，本次不再启动新进程')


def start(command, state_file):
    log = STATE / (time.strftime('%Y%m%d-%H%M%S') + '.log')
    # A second instance could claim the same UART or publish duplicate setpoints.
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            words = path.read_bytes().split(b'\0')
        except OSError:
            continue
        if (b'real_orin.launch.py' in words or b'real_usv.launch.py' in words
                or words[0].endswith((b'/mavros_node', b'/fcu_bridge_node'))):
            raise RuntimeError('检测到已有实船或 MAVROS 进程，未重复启动')
    with log.open('a') as output:
        child = subprocess.Popen(command, cwd=WORKSPACE, start_new_session=True,
                                 stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT)
    try:
        identity = process_identity(child.pid)
        if not identity:
            raise RuntimeError(f'无法确认启动进程，请检查 {log}')
        tmp = state_file.with_suffix('.tmp')
        tmp.write_text(json.dumps(dict(pid=child.pid, identity=identity, log=log.name)))
        tmp.replace(state_file)
    except BaseException:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        raise
    time.sleep(1)
    if child.poll() is not None:
        raise RuntimeError(f'启动进程已退出，日志 {log}')
    print(f'real_orin 正在启动，PID {child.pid}。请在监控界面核对实际数据。日志 {log}')


def main(argv):
    args, options = parse(argv)
    action = args.action
    if action in ('start', 'restart', 'check') or args.dry_run:
        cfg = inspect_launch(options)
        command = LAUNCH + [f'{k}:={v}' for k, v in options.items()]
        print(shlex.join(command))
        if (cfg['enable_ws_gateway'] == 'true' and cfg['mission_source'] != 'mavros'
                and cfg['ws_bind_address'] != '127.0.0.1'
                and not os.environ.get('USV_MISSION_WS_TOKEN')):
            print('警告：非回环 WebSocket 未配置 USV_MISSION_WS_TOKEN。', file=sys.stderr)
        if args.dry_run:
            print('11 个端侧包与启动配置已核对。未启动节点，未打开串口。')
            return 0
        if cfg['enable_rviz'] == 'true' and not (
                os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            raise RuntimeError('找不到图形桌面，请在桌面终端运行，或用 --headless 无界面启动')
        for port in devices(cfg):
            if not Path(port).is_char_device() or not os.access(port, os.R_OK | os.W_OK):
                raise RuntimeError(f'串口不存在或无法读写 {port}')
        if action == 'check':
            print('工作区、启动参数和串口路径检查通过，未验证实时遥测。')
            return 0

    STATE.mkdir(parents=True, exist_ok=True, mode=0o700)
    state_file = STATE / 'session.json'
    with (STATE / 'lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        record = json.loads(state_file.read_text()) if state_file.exists() else {}
        live = record.get('identity') and process_identity(record['pid']) == record['identity']
        if action == 'logs':
            if not record:
                raise RuntimeError('尚无本机 real_orin 启动记录')
            print((STATE / record['log']).read_text(errors='replace')[-6000:])
        elif action == 'status' or (action == 'start' and live):
            print(f"本机 real_orin 启动进程正在运行，PID {record['pid']}" if live
                  else '此入口没有运行中的 real_orin 会话')
        else:
            if live:
                stop(record)
            if action != 'stop':
                start(command, state_file)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main(sys.argv[1:]))
    except (RuntimeError, ValueError, OSError, KeyError, ImportError) as error:
        sys.exit(f'启动检查失败：{error}')
