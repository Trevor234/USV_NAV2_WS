#!/usr/bin/env python3
"""Shared preflight checker and sequential lake-trial mission runner for real-USV experiments.

Subcommands:
  check  - Inspect FCU link, ROS nodes/parameters, safety contracts, RTK/NTRIP, TF/odom, and telemetry.
  run    - Wait for stack warmup, sequentially inject lake-trial routes, wait between cycles, and loop.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import time
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from gcs_ws_mission import (  # noqa: E402
    SimpleWsClient,
    load_route_manifest,
    load_route_payload,
    resolve_missions_dir,
)

FIX_TYPE_NAMES = {
    0: 'NO_GPS',
    1: 'NO_FIX',
    2: '2D_FIX',
    3: '3D_FIX',
    4: 'DGPS',
    5: 'RTK_FLOAT',
    6: 'RTK_FIXED',
    7: 'STATIC',
    8: 'PPP',
}

COLOR_GREEN = '\033[32m'
COLOR_YELLOW = '\033[33m'
COLOR_RED = '\033[31m'
COLOR_CYAN = '\033[36m'
COLOR_BOLD = '\033[1m'
COLOR_RESET = '\033[0m'


def _use_color() -> bool:
    return sys.stdout.isatty() and os.environ.get('NO_COLOR') is None


def _badge(level: str) -> str:
    if not _use_color():
        return f'[{level}]'
    palette = {
        'PASS': COLOR_GREEN,
        'WARN': COLOR_YELLOW,
        'FAIL': COLOR_RED,
        'INFO': COLOR_CYAN,
    }
    return f'{palette.get(level, "")}{COLOR_BOLD}[{level}]{COLOR_RESET}'


def _log(level: str, message: str) -> None:
    stamp = time.strftime('%H:%M:%S')
    print(f'{stamp} {_badge(level)} {message}', flush=True)


def _check_serial_device(path_str: str) -> tuple[str, str]:
    path = Path(path_str)
    if not path.exists():
        return 'FAIL', f'{path_str} 不存在'
    resolved = path.resolve()
    readable = os.access(path, os.R_OK)
    writable = os.access(path, os.W_OK)
    if readable and writable:
        target = f' -> {resolved}' if path.is_symlink() else ''
        return 'PASS', f'{path_str}{target} (read=yes, write=yes)'
    return 'FAIL', f'{path_str} 权限不足 (read={readable}, write={writable})'


def _extract_param_value(pv: Any) -> Any:
    """Convert rcl_interfaces/msg/ParameterValue to a native Python value."""
    ptype = int(pv.type)
    if ptype == 1:
        return bool(pv.bool_value)
    if ptype == 2:
        return int(pv.integer_value)
    if ptype == 3:
        return float(pv.double_value)
    if ptype == 4:
        return str(pv.string_value)
    if ptype == 9:
        return list(pv.string_array_value)
    return None


def _get_node_params(node: Any, target_node: str, names: list[str], timeout_s: float = 3.0) -> dict[str, Any]:
    """Query multiple ROS 2 parameters directly via GetParameters service (fast, no CLI subprocess)."""
    import rclpy
    from rcl_interfaces.srv import GetParameters

    service_name = f'{target_node.rstrip("/")}/get_parameters'
    client = node.create_client(GetParameters, service_name)
    try:
        if not client.wait_for_service(timeout_sec=timeout_s):
            return {name: None for name in names}
        req = GetParameters.Request()
        req.names = list(names)
        future = client.call_async(req)
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not future.done() or future.result() is None:
            return {name: None for name in names}
        values = future.result().values
        return {
            name: (_extract_param_value(values[i]) if i < len(values) else None)
            for i, name in enumerate(names)
        }
    finally:
        node.destroy_client(client)


def _check_ws_port(host: str, port: int, timeout_s: float = 1.5) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout_s):
            return True
    except OSError:
        return False


def run_preflight_check(args: argparse.Namespace) -> int:
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from geographic_msgs.msg import GeoPointStamped
    from mavros_msgs.msg import GPSRAW, HomePosition, RTCM, State as MavrosState
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, NavSatFix
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener
    from usv_mission_adapter.msg import MissionStatus

    results: list[tuple[str, str, str]] = []

    def record(level: str, item: str, detail: str) -> None:
        results.append((level, item, detail))
        _log(level, f'{item}: {detail}')

    print(f'\n========== USV 实船启动前全面检查 ({time.strftime("%Y-%m-%d %H:%M:%S")}) ==========', flush=True)

    # 1. Host hardware & environment checks
    fcu_dev = args.fcu_url.split(':', 1)[0] if args.fcu_url.startswith('/') else ''
    if fcu_dev:
        lvl, detail = _check_serial_device(fcu_dev)
        record(lvl, '飞控串口设备', detail)
    else:
        record('INFO', '飞控连接地址', args.fcu_url)

    if args.enable_lidar:
        lvl, detail = _check_serial_device(args.lidar_port)
        record(lvl, '激光雷达串口', detail)
    else:
        record('INFO', '激光雷达', '未启用 (enable_lidar=false)')

    disk = shutil.disk_usage(str(Path.home()))
    free_gb = disk.free / (1024 ** 3)
    record('PASS' if free_gb >= 5.0 else ('WARN' if free_gb >= 2.0 else 'FAIL'),
           '磁盘剩余空间', f'{free_gb:.2f} GiB (HOME={Path.home()})')

    token_set = bool(os.environ.get('USV_MISSION_WS_TOKEN'))
    record('PASS' if token_set else 'WARN', 'WebSocket 鉴权令牌',
           'USV_MISSION_WS_TOKEN 已设置' if token_set else '未设置（本地免令牌模式）')

    # 2. Live ROS 2 topic/node/TF sampling
    rclpy.init()
    samples: dict[str, Any] = {
        'mavros_state': None,
        'battery': None,
        'gp_origin': None,
        'home': None,
        'gps_raw': None,
        'navsat': None,
        'ntrip_status': None,
        'fcu_bridge_status': None,
        'loc_status': None,
        'mission_status': None,
        'telemetry': None,
        'odom_count': 0,
        'odom_last': None,
        'rtcm_count': 0,
        'rtcm_bytes': 0,
    }
    try:
        node = rclpy.create_node('usv_field_preflight_checker')
        tf_buffer = Buffer()
        _tf_listener = TransformListener(tf_buffer, node)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        node.create_subscription(MavrosState, '/mavros/state',
                                 lambda m: samples.__setitem__('mavros_state', m), reliable_qos)
        node.create_subscription(BatteryState, '/mavros/battery',
                                 lambda m: samples.__setitem__('battery', m), qos_profile_sensor_data)
        node.create_subscription(GeoPointStamped, '/mavros/global_position/gp_origin',
                                 lambda m: samples.__setitem__('gp_origin', m), latched_qos)
        node.create_subscription(GeoPointStamped, '/mavros/global_position/gp_origin',
                                 lambda m: samples.__setitem__('gp_origin', m), qos_profile_sensor_data)
        node.create_subscription(HomePosition, '/mavros/home_position/home',
                                 lambda m: samples.__setitem__('home', m), latched_qos)
        node.create_subscription(HomePosition, '/mavros/home_position/home',
                                 lambda m: samples.__setitem__('home', m), qos_profile_sensor_data)
        node.create_subscription(GPSRAW, '/mavros/gpsstatus/gps1/raw',
                                 lambda m: samples.__setitem__('gps_raw', m), qos_profile_sensor_data)
        node.create_subscription(NavSatFix, '/mavros/global_position/global',
                                 lambda m: samples.__setitem__('navsat', m), qos_profile_sensor_data)
        node.create_subscription(String, '/usv/ntrip_status',
                                 lambda m: samples.__setitem__('ntrip_status', m.data), reliable_qos)
        node.create_subscription(String, '/usv/fcu_bridge/status',
                                 lambda m: samples.__setitem__('fcu_bridge_status', m.data), latched_qos)
        node.create_subscription(String, '/usv/localization_status',
                                 lambda m: samples.__setitem__('loc_status', m.data), reliable_qos)
        node.create_subscription(MissionStatus, '/usv/mission/status',
                                 lambda m: samples.__setitem__('mission_status', m), latched_qos)
        node.create_subscription(String, '/usv/telemetry',
                                 lambda m: samples.__setitem__('telemetry', m.data), reliable_qos)

        def _on_odom(msg: Odometry) -> None:
            samples['odom_count'] += 1
            samples['odom_last'] = msg

        def _on_rtcm(msg: RTCM) -> None:
            samples['rtcm_count'] += 1
            samples['rtcm_bytes'] += len(msg.data)

        node.create_subscription(Odometry, '/odom', _on_odom, reliable_qos)
        node.create_subscription(RTCM, '/mavros/gps_rtk/send_rtcm', _on_rtcm, reliable_qos)

        if args.ready_timeout > 0:
            _log('INFO', f'等待 MAVROS 完成插件初始化并连接飞控（最长 {args.ready_timeout:.0f} s）...')
            wait_deadline = time.monotonic() + args.ready_timeout
            while time.monotonic() < wait_deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
                st_now = samples['mavros_state']
                if st_now is not None and st_now.connected:
                    _log('INFO', 'MAVROS 已就绪，开始正式采样...')
                    break
            # Reset counters so rate measurements reflect only the formal sampling window.
            samples['odom_count'] = 0
            samples['rtcm_count'] = 0
            samples['rtcm_bytes'] = 0

        _log('INFO', f'正在采样 ROS 2 实时状态（{args.sample_seconds:.1f} s）...')
        start_t = time.monotonic()
        end_t = start_t + args.sample_seconds
        while time.monotonic() < end_t:
            rclpy.spin_once(node, timeout_sec=0.1)
        elapsed_s = max(0.1, time.monotonic() - start_t)

        # Active ROS nodes
        active_nodes = {name for name, _ns in node.get_node_names_and_namespaces()}
        required_nodes = [
            'odom_tf_bridge_node', 'usv_fcu_bridge', 'mission_adapter',
            'controller_server', 'planner_server', 'smoother_server',
            'behavior_server', 'velocity_smoother', 'bt_navigator',
        ]
        if args.enable_ntrip:
            required_nodes.append('ntrip_rtcm_node')
        if args.enable_lidar:
            required_nodes.extend(['unitree_lidar_node', 'water_cloud_filter_node', 'collision_monitor'])
        missing_nodes = [n for n in required_nodes if n not in active_nodes]
        if 'mavros' not in active_nodes and 'mavros_node' not in active_nodes:
            missing_nodes.insert(0, 'mavros')
        total_required = len(required_nodes) + 1
        if not missing_nodes:
            record('PASS', 'ROS 2 核心节点', f'全部 {total_required} 个节点在线')
        else:
            record('FAIL', 'ROS 2 核心节点', f'缺失节点: {", ".join(missing_nodes)}')

        # TF checks
        tf_pairs = [('map', 'odom'), ('odom', 'base_link'), ('base_link', 'base_stabilized')]
        if args.enable_lidar:
            tf_pairs.append(('base_stabilized', 'lidar_link'))
        tf_missing = []
        for parent, child in tf_pairs:
            try:
                tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            except TransformException:
                tf_missing.append(f'{parent}->{child}')
        if not tf_missing:
            record('PASS', 'TF 坐标树', ', '.join(f'{a}->{b}' for a, b in tf_pairs))
        else:
            record('FAIL', 'TF 坐标树', f'不可用变换: {", ".join(tf_missing)}')

        # 3. Parameter & safety contract checks (via native GetParameters service)
        mavros_params = _get_node_params(node, '/mavros', ['plugin_denylist'])
        bridge_params = _get_node_params(
            node,
            '/usv_fcu_bridge',
            ['auto_arm', 'auto_mode_switch', 'failsafe_mode', 'output_mode', 'allowed_fcu_modes'],
        )
        ctrl_params = _get_node_params(node, '/controller_server', ['enable_stamped_cmd_vel'])
        smooth_params = _get_node_params(node, '/velocity_smoother', ['enable_stamped_cmd_vel'])

        node.destroy_node()
    finally:
        rclpy.shutdown()

    denylist = mavros_params.get('plugin_denylist')
    if isinstance(denylist, list) and 'sys_time' in denylist:
        record('PASS', 'MAVROS plugin_denylist', str(denylist))
    else:
        record('FAIL', 'MAVROS plugin_denylist', f'未包含 sys_time (当前: {denylist})')

    auto_arm = bridge_params.get('auto_arm')
    auto_mode = bridge_params.get('auto_mode_switch')
    failsafe = bridge_params.get('failsafe_mode')
    out_mode = bridge_params.get('output_mode')
    allowed_modes = bridge_params.get('allowed_fcu_modes')
    if auto_arm is False and auto_mode is False and failsafe == 'report':
        record('PASS', '飞控安全契约',
               f'auto_arm=False, auto_mode_switch=False, failsafe=report, output={out_mode}, allowed={allowed_modes}')
    else:
        record('FAIL', '飞控安全契约',
               f'契约不符: auto_arm={auto_arm}, auto_mode_switch={auto_mode}, failsafe={failsafe}, output={out_mode}')

    stamped_ctrl = ctrl_params.get('enable_stamped_cmd_vel')
    stamped_smooth = smooth_params.get('enable_stamped_cmd_vel')
    if stamped_ctrl is True and stamped_smooth is True:
        record('PASS', 'Nav2 速度接口契约', 'controller_server & velocity_smoother 均已启用 enable_stamped_cmd_vel=True')
    else:
        record('FAIL', 'Nav2 速度接口契约', f'controller_server={stamped_ctrl}, velocity_smoother={stamped_smooth}')

    # 4. FCU link, battery, bridge status, origin/home
    st = samples['mavros_state']
    if st is None:
        record('FAIL', '飞控 MAVROS 连接', '未收到 /mavros/state')
    elif not st.connected:
        record('FAIL', '飞控 MAVROS 连接', f'未连接 (connected=false, mode={st.mode})')
    else:
        arm_text = '已解锁(ARMED)' if st.armed else '未解锁(DISARMED)'
        record('PASS', '飞控 MAVROS 连接', f'connected=True, mode={st.mode}, {arm_text}, system_status={st.system_status}')

    bridge_raw = samples['fcu_bridge_status']
    if bridge_raw:
        try:
            b = json.loads(bridge_raw)
            reasons = b.get('reasons', [])
            b_state = b.get('state', 'UNKNOWN')
            lvl = 'PASS' if b_state == 'ACTIVE' else 'WARN'
            record(lvl, 'FCU Bridge 状态',
                   f'state={b_state}, fcu_mode={b.get("fcu_mode")}, armed={b.get("armed")}, reasons={reasons}')
        except json.JSONDecodeError:
            record('WARN', 'FCU Bridge 状态', f'JSON 解析失败: {bridge_raw[:120]}')
    else:
        record('FAIL', 'FCU Bridge 状态', '未收到 /usv/fcu_bridge/status')

    bat = samples['battery']
    if bat is None or not math.isfinite(bat.voltage) or bat.voltage <= 0.1:
        record('WARN', '7S 电池状态', '未收到有效 /mavros/battery 电压')
    else:
        pct = f'{bat.percentage * 100.0:.0f}%' if math.isfinite(bat.percentage) and bat.percentage >= 0 else '--'
        cur = f'{bat.current:.2f} A' if math.isfinite(bat.current) else '--'
        lvl = 'PASS' if bat.voltage >= 25.2 else ('WARN' if bat.voltage >= 24.5 else 'FAIL')
        record(lvl, '7S 电池状态', f'{bat.voltage:.2f} V, 电流={cur}, 电量={pct} (阈值: 低电 25.2 V / 危急 24.5 V)')

    origin = samples['gp_origin']
    if origin is not None and (abs(origin.position.latitude) > 1e-6 or abs(origin.position.longitude) > 1e-6):
        record('PASS', '飞控 GPS 原点 (gp_origin)',
               f'lat={origin.position.latitude:.7f}, lon={origin.position.longitude:.7f}, alt={origin.position.altitude:.2f} m')
    else:
        record('FAIL', '飞控 GPS 原点 (gp_origin)', '尚未就绪（任务航点投影依赖 /mavros/global_position/gp_origin）')

    home = samples['home']
    if home is not None and (abs(home.geo.latitude) > 1e-6 or abs(home.geo.longitude) > 1e-6):
        record('PASS', '飞控 Home 点',
               f'lat={home.geo.latitude:.7f}, lon={home.geo.longitude:.7f}, alt={home.geo.altitude:.2f} m')
    else:
        record('WARN', '飞控 Home 点', '尚未收到 /mavros/home_position/home（解锁或 GPS 收敛后自动设置）')

    # 5. RTK & NTRIP checks
    if args.enable_ntrip:
        ntrip_raw = samples['ntrip_status']
        if not ntrip_raw:
            record('FAIL', 'NTRIP 差分服务', '未收到 /usv/ntrip_status')
        else:
            try:
                ns = json.loads(ntrip_raw)
                connected = bool(ns.get('connected'))
                frames = int(ns.get('rtcm_frames', 0))
                rate = float(ns.get('rtcm_rate_Bps', 0.0))
                bad_crc = int(ns.get('bad_crc_count', 0))
                gga = int(ns.get('gga_sent', 0))
                err = ns.get('last_error', '')
                if connected and frames > 0:
                    lvl = 'PASS'
                elif connected:
                    lvl = 'WARN'
                else:
                    lvl = 'FAIL'
                record(
                    lvl,
                    'NTRIP 差分服务',
                    f'state={ns.get("state")}, host={ns.get("host")}:{ns.get("port")}/{ns.get("mountpoint")}, '
                    f'frames={frames}, rate={rate:.1f} B/s, bad_crc={bad_crc}, gga_sent={gga}, '
                    f'sampled_rtcm_msgs={samples["rtcm_count"]} ({samples["rtcm_bytes"]} B)'
                    + (f', err={err}' if err else ''),
                )
            except json.JSONDecodeError:
                record('FAIL', 'NTRIP 差分服务', f'状态 JSON 异常: {ntrip_raw[:120]}')
    else:
        record('INFO', 'NTRIP 差分服务', '未启用 (enable_ntrip=false)')

    gps_raw = samples['gps_raw']
    if gps_raw is None:
        record('FAIL', 'RTK / GNSS 定位', '未收到 /mavros/gpsstatus/gps1/raw')
    else:
        ft = int(gps_raw.fix_type)
        ft_name = FIX_TYPE_NAMES.get(ft, f'UNKNOWN({ft})')
        sats = int(gps_raw.satellites_visible)
        hdop = gps_raw.eph * 0.01 if gps_raw.eph not in (0, 65535) else float('nan')
        lat = gps_raw.lat * 1e-7
        lon = gps_raw.lon * 1e-7
        alt_msl = gps_raw.alt * 1e-3
        if ft == 6:
            lvl = 'PASS'
        elif ft in (4, 5):
            lvl = 'WARN' if args.require_rtk_fixed else 'PASS'
        elif ft == 3:
            lvl = 'WARN'
        else:
            lvl = 'FAIL'
        hdop_s = f'{hdop:.2f}' if math.isfinite(hdop) else '--'
        record(
            lvl,
            'RTK / GNSS 定位',
            f'fix_type={ft}({ft_name}), sats={sats}, hdop={hdop_s}, '
            f'lat={lat:.7f}, lon={lon:.7f}, alt={alt_msl:.2f} m',
        )

    # 6. Odometry, Mission Adapter & WebSocket gateway
    odom_hz = samples['odom_count'] / elapsed_s
    odom_last = samples['odom_last']
    if odom_last is None:
        record('FAIL', '里程计 /odom', '未收到 /odom 消息')
    else:
        frame_ok = odom_last.child_frame_id == 'base_link'
        lvl = 'PASS' if (odom_hz >= 5.0 and frame_ok) else 'WARN'
        record(lvl, '里程计 /odom',
               f'rate={odom_hz:.1f} Hz, frame={odom_last.header.frame_id}->{odom_last.child_frame_id}, '
               f'vx={odom_last.twist.twist.linear.x:.2f} m/s, wz={odom_last.twist.twist.angular.z:.2f} rad/s')

    ms = samples['mission_status']
    if ms is not None:
        record('PASS', '任务适配器 (mission_adapter)',
               f'state={ms.state}, home_available={ms.home_available}, '
               f'estop={ms.estop_active}, bridge={ms.fcu_bridge_state}')
    else:
        record('FAIL', '任务适配器 (mission_adapter)', '未收到 /usv/mission/status')

    ws_ok = _check_ws_port('127.0.0.1', args.ws_port)
    record('PASS' if ws_ok else 'FAIL', 'WebSocket 任务网关',
           f'127.0.0.1:{args.ws_port} {"监听正常" if ws_ok else "无法连接"}')

    telem_ok = samples['telemetry'] is not None
    record('PASS' if telem_ok else 'WARN', '遥测流 /usv/telemetry',
           '正常接收' if telem_ok else '采样窗口内未收到')

    # Summary
    counts = {k: sum(1 for lvl, _, _ in results if lvl == k) for k in ('PASS', 'WARN', 'FAIL', 'INFO')}
    print('\n==================== 检查汇总 ====================', flush=True)
    print(f'PASS={counts["PASS"]}  WARN={counts["WARN"]}  FAIL={counts["FAIL"]}  INFO={counts["INFO"]}', flush=True)
    if counts['FAIL'] > 0:
        print('结论: 存在 FAIL 项，请先排查后再切 GUIDED / 解锁下水！', flush=True)
        return 1
    if counts['WARN'] > 0:
        print('结论: 核心链路已通，存在 WARN 项（如尚未 RTK Fixed / 未解锁 / 电量提示），请现场确认后开始实验。', flush=True)
        return 0
    print('结论: 全部检查通过，可由操作员确认安全后切 GUIDED 并解锁开始实船实验！', flush=True)
    return 0


def select_lake_routes(missions_dir: Path, lake: str, explicit_routes: str) -> list[dict]:
    manifest = load_route_manifest(missions_dir)
    if explicit_routes.strip():
        wanted = [item.strip() for item in explicit_routes.split(',') if item.strip()]
        by_lower = {str(r['route_id']).lower(): r for r in manifest}
        selected = []
        for rid in wanted:
            key = rid.lower()
            if key not in by_lower:
                raise ValueError(f'未知路径 ID: {rid}')
            selected.append(by_lower[key])
        return selected

    lake_label = {'small': '小湖', 'large': '大湖', '小湖': '小湖', '大湖': '大湖'}.get(lake, lake)
    selected = [r for r in manifest if r.get('lake') == lake_label]
    if not selected:
        raise ValueError(f'在 {missions_dir} 中未找到湖区 "{lake}" 的路径')
    return selected


def build_mission_payload(
    missions_dir: Path,
    route_id: str,
    mission_id: str,
    seq: int,
    on_complete: str,
    speed_override: float | None,
) -> dict:
    payload = load_route_payload(missions_dir, route_id)
    payload['type'] = 'mission'
    payload['version'] = 1
    payload['mission_id'] = mission_id
    payload['seq'] = seq
    payload['auto_start'] = True
    payload['on_complete'] = on_complete
    if speed_override is not None:
        payload['default_speed_mps'] = speed_override
    return payload


def _connect_ws_with_retry(url: str, token: str, timeout_s: float, stop_flag: list[bool]) -> SimpleWsClient:
    deadline = time.monotonic() + timeout_s
    last_err: Exception | None = None
    while time.monotonic() < deadline and not stop_flag[0]:
        try:
            return SimpleWsClient(url, token=token, timeout=5.0)
        except OSError as exc:
            last_err = exc
            time.sleep(0.5)
    raise ConnectionError(f'无法连接 WebSocket {url}: {last_err}')


def _sleep_interruptible(
    seconds: float,
    stop_flag: list[bool],
    label: str | None = None,
    ws: SimpleWsClient | None = None,
    critical_battery_v: float = 24.5,
) -> tuple[bool, str | None]:
    """Interruptible sleep that drains WS frames and watches for ESTOP / critical battery.

    Returns (completed, abort_reason).
    """
    if seconds <= 0:
        return (not stop_flag[0]), None
    deadline = time.monotonic() + seconds
    last_announced = -1
    while not stop_flag[0]:
        rem = deadline - time.monotonic()
        if rem <= 0:
            return True, None
        if label:
            whole = int(math.ceil(rem))
            if whole != last_announced and (whole <= 5 or whole % 10 == 0 or last_announced == -1):
                _log('INFO', f'{label}: 剩余 {whole} s...')
                last_announced = whole
        if ws is not None:
            try:
                msg = ws.poll_json(timeout=min(0.2, rem))
                if msg:
                    mtype = msg.get('type')
                    if mtype == 'status' and (msg.get('state') == 'ESTOP' or msg.get('estop_active')):
                        return False, 'estop'
                    if mtype == 'telemetry':
                        bat_v = (msg.get('battery') or {}).get('voltage_v')
                        if isinstance(bat_v, (int, float)) and bat_v > 0.1 and bat_v < critical_battery_v:
                            return False, f'critical_battery:{bat_v:.2f}V'
            except (ConnectionError, OSError):
                time.sleep(min(0.2, rem))
        else:
            time.sleep(min(0.2, rem))
    return False, None


def _send_abort_best_effort(ws: SimpleWsClient | None, seq: int) -> None:
    if ws is None:
        return
    try:
        ws.send_json({
            'type': 'command',
            'version': 1,
            'seq': seq,
            'command': 'abort',
        })
    except OSError:
        pass


def _ensure_nav2_active(timeout_s: float = 15.0) -> bool:
    """Verify Nav2 lifecycle_manager_navigation is active; auto-startup if stuck inactive."""
    try:
        import rclpy
        from nav2_msgs.srv import ManageLifecycleNodes
        from std_srvs.srv import Trigger
    except ImportError as exc:
        _log('WARN', f'无法导入 Nav2 服务接口，跳过 Nav2 激活检查 ({exc})')
        return True

    rclpy.init()
    try:
        node = rclpy.create_node('usv_nav2_lifecycle_guard')
        is_active_cli = node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
        manage_cli = node.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')

        def _call(client: Any, req: Any, call_timeout: float) -> Any:
            if not client.wait_for_service(timeout_sec=min(5.0, call_timeout)):
                return None
            fut = client.call_async(req)
            deadline = time.monotonic() + call_timeout
            while not fut.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            return fut.result() if fut.done() else None

        res = _call(is_active_cli, Trigger.Request(), min(6.0, timeout_s))
        if res is not None and res.success:
            _log('PASS', 'Nav2 lifecycle_manager_navigation 已激活 (active)')
            return True

        _log('WARN', 'Nav2 尚未激活 (inactive/unready)，正在自动调用 manage_nodes(STARTUP) 唤醒...')
        req = ManageLifecycleNodes.Request()
        req.command = ManageLifecycleNodes.Request.STARTUP
        wake = _call(manage_cli, req, timeout_s)
        if wake is not None and wake.success:
            res2 = _call(is_active_cli, Trigger.Request(), 5.0)
            if res2 is not None and res2.success:
                _log('PASS', 'Nav2 已自动唤醒并全部激活 (active)')
                return True
        _log('FAIL', 'Nav2 自动唤醒失败，请检查 TF/costmap 日志后再开始测试！')
        return False
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()


def run_lake_loop(args: argparse.Namespace) -> int:
    missions_dir = resolve_missions_dir(args.missions_dir)
    routes = select_lake_routes(missions_dir, args.lake, args.routes)
    token = os.environ.get(args.token_env, '')

    stop_flag = [False]

    def _on_signal(_signum: int, _frame: Any) -> None:
        if not stop_flag[0]:
            _log('WARN', '收到停止信号，正在安全中止当前任务...')
            stop_flag[0] = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    route_names = ', '.join(str(r['route_id']) for r in routes)
    _log('INFO', f'湖区测试启动: lake={args.lake}, 路径序列=[{route_names}] (共 {len(routes)} 条)')
    _log('INFO', f'参数: 预热={args.warmup_s:.0f}s, 路径间隔={args.route_gap_s:.0f}s, '
                 f'轮次冷却={args.loop_pause_s:.0f}s, 终点动作={args.on_complete}, '
                 f'期望飞控模式={args.expected_fcu_mode}, '
                 f'要求RTK固定={args.require_rtk_fixed}, 等待解锁={args.wait_fcu_ready}, '
                 f'最大轮次={"无限" if args.max_loops == 0 else args.max_loops}')

    ok, _ = _sleep_interruptible(args.warmup_s, stop_flag, label='等待 ROS 栈与定位系统稳定')
    if not ok:
        return 130

    ws: SimpleWsClient | None = None
    seq = int(time.time())
    try:
        _log('INFO', f'正在连接任务网关 {args.url} ...')
        ws = _connect_ws_with_retry(args.url, token, timeout_s=args.connect_timeout_s, stop_flag=stop_flag)
        _log('PASS', '任务网关 WebSocket 已连接')

        # Wait for telemetry readiness (GPS origin, optional RTK Fixed, optional FCU mode+armed).
        need_gate = args.wait_origin_s > 0 or args.require_rtk_fixed or args.wait_fcu_ready
        if need_gate:
            gate_timeout = args.wait_origin_s
            if args.require_rtk_fixed or args.wait_fcu_ready:
                gate_timeout = max(gate_timeout, 300.0)
            origin_deadline = time.monotonic() + gate_timeout
            ready = False
            last_hint = 0.0
            while not stop_flag[0] and time.monotonic() < origin_deadline:
                msg = ws.poll_json(timeout=0.2)
                if not msg:
                    continue
                if msg.get('type') == 'telemetry':
                    pos = msg.get('position') or {}
                    gnss = msg.get('gnss') or {}
                    fcu = msg.get('fcu') or {}
                    bat = msg.get('battery') or {}
                    att = msg.get('attitude') or {}
                    safety = msg.get('safety') or {}

                    bat_v = bat.get('voltage_v')
                    if isinstance(bat_v, (int, float)) and bat_v > 0.1 and bat_v < args.critical_battery_v:
                        _log('FAIL', f'起航前检测到电池电压危急 ({bat_v:.2f} V < {args.critical_battery_v:.2f} V)，中止测试！')
                        return 3
                    if safety.get('estop_active'):
                        _log('FAIL', '起航前检测到软件急停 ESTOP，中止测试！')
                        return 4

                    has_pos = pos.get('source') in ('gnss', 'local_projected') and pos.get('lat') is not None
                    ft = gnss.get('fix_type')
                    rtk_ok = (not args.require_rtk_fixed) or (ft == 6)
                    fcu_mode = str(fcu.get('mode') or '')
                    fcu_armed = bool(fcu.get('armed'))
                    fcu_ok = (not args.wait_fcu_ready) or (fcu_armed and fcu_mode == args.expected_fcu_mode)

                    if has_pos and rtk_ok and fcu_ok:
                        hdg = att.get('heading_deg')
                        hdg_s = f'{hdg:.1f}°' if isinstance(hdg, (int, float)) else '--'
                        bat_s = f'{bat_v:.2f}V' if isinstance(bat_v, (int, float)) else '--'
                        _log(
                            'PASS',
                            f'起航前遥测就绪: fix_type={ft}({FIX_TYPE_NAMES.get(ft, "?")}), '
                            f'sats={gnss.get("satellites")}, hdop={gnss.get("hdop")}, '
                            f'heading={hdg_s}, bat={bat_s}, fcu={fcu_mode}/armed={fcu_armed}, '
                            f'bridge={safety.get("bridge_state")}',
                        )
                        if not fcu_armed or fcu_mode != args.expected_fcu_mode:
                            _log(
                                'WARN',
                                f'注意：当前飞控为 {fcu_mode} / armed={fcu_armed}（期望 {args.expected_fcu_mode} + 已解锁），'
                                '在遥控端切模式并解锁前船体不会推进。',
                            )
                        ready = True
                        break

                    if time.monotonic() - last_hint >= 5.0:
                        waiting_on = []
                        if not has_pos:
                            waiting_on.append(f'GPS定位(source={pos.get("source")})')
                        if not rtk_ok:
                            waiting_on.append(f'RTK_FIXED(当前fix_type={ft})')
                        if not fcu_ok:
                            waiting_on.append(f'遥控切{args.expected_fcu_mode}并解锁(当前{fcu_mode}/armed={fcu_armed})')
                        _log('WARN', f'等待起航条件就绪: {", ".join(waiting_on)} ...')
                        last_hint = time.monotonic()
            if not ready and not stop_flag[0]:
                if args.require_rtk_fixed or args.wait_fcu_ready:
                    _log('FAIL', '在等待窗口内未满足起航安全门禁（RTK Fixed / 飞控模式与解锁），安全退出！')
                    return 5
                _log('WARN', '未在等待窗口内确认 telemetry 定位，将直接尝试注入首条路径（若无 gp_origin 任务将停在 WAITING_ORIGIN）')

        if args.ensure_nav2_active and not stop_flag[0]:
            if not _ensure_nav2_active(timeout_s=20.0):
                return 6

        loop_idx = 0
        while not stop_flag[0]:
            loop_idx += 1
            if args.max_loops > 0 and loop_idx > args.max_loops:
                _log('PASS', f'已完成全部 {args.max_loops} 轮循环测试，正常退出')
                return 0

            _log('INFO', f'================ 开始第 {loop_idx} 轮 [{args.lake}] 路径循环测试 ================')
            for route_pos, route in enumerate(routes, start=1):
                if stop_flag[0]:
                    break
                route_id = str(route['route_id'])
                length_m = float(route.get('total_length_m') or 50.0)
                speed_mps = float(args.speed if args.speed is not None else (route.get('default_speed_mps') or 0.7))
                route_timeout_s = args.route_timeout_s if args.route_timeout_s > 0 else max(
                    180.0, (length_m / max(0.25, speed_mps)) * 3.5 + 90.0
                )

                seq += 1
                mission_id = f'{args.lake}-r{loop_idx}-{route_id}'
                payload = build_mission_payload(
                    missions_dir=missions_dir,
                    route_id=route_id,
                    mission_id=mission_id,
                    seq=seq,
                    on_complete=args.on_complete,
                    speed_override=args.speed,
                )

                _log('INFO',
                     f'[轮次 {loop_idx} | {route_pos}/{len(routes)}] 注入路径 {route_id} '
                     f'({route.get("desc", "")}, 长 {length_m:.1f} m, 限速 {speed_mps:.2f} m/s, 超时 {route_timeout_s:.0f} s)')

                # Reconnect automatically if socket dropped while idle.
                try:
                    ws.send_json(payload)
                    ack = ws.recv_ack(seq, timeout=5.0)
                except (ConnectionError, OSError, TimeoutError) as exc:
                    _log('WARN', f'WebSocket 通信中断 ({exc})，尝试重连后重发 {route_id}...')
                    try:
                        ws.close()
                    except OSError:
                        pass
                    ws = _connect_ws_with_retry(args.url, token, timeout_s=args.connect_timeout_s, stop_flag=stop_flag)
                    seq += 1
                    payload['seq'] = seq
                    ws.send_json(payload)
                    ack = ws.recv_ack(seq, timeout=5.0)

                result = ack.get('result')
                if result not in ('accepted', 'accepted_with_warnings'):
                    _log('FAIL', f'路径 {route_id} 被拒收: {json.dumps(ack, ensure_ascii=False)}')
                    if args.stop_on_failure:
                        return 2
                    continue
                if result == 'accepted_with_warnings':
                    _log('WARN', f'路径 {route_id} 带告警接收: {json.dumps(ack.get("warnings"), ensure_ascii=False)}')
                else:
                    _log('PASS', f'路径 {route_id} 已接收并启动 (mission_id={mission_id})')

                # Monitor mission execution until completion, failure, estop, or timeout.
                started_at = time.monotonic()
                last_progress_log = 0.0
                latest_telemetry: dict[str, Any] = {}
                route_done = False
                route_failed = False
                nav2_reject_warned = False

                while not stop_flag[0]:
                    elapsed = time.monotonic() - started_at
                    if elapsed > route_timeout_s:
                        _log('FAIL', f'路径 {route_id} 执行超时 ({elapsed:.0f}s > {route_timeout_s:.0f}s)')
                        seq += 1
                        _send_abort_best_effort(ws, seq)
                        route_failed = True
                        break

                    try:
                        msg = ws.poll_json(timeout=0.25)
                    except (ConnectionError, OSError) as exc:
                        _log('WARN', f'监控期间 WebSocket 断开 ({exc})，正在重连...')
                        try:
                            ws.close()
                        except OSError:
                            pass
                        ws = _connect_ws_with_retry(args.url, token, timeout_s=args.connect_timeout_s, stop_flag=stop_flag)
                        continue

                    if not msg:
                        continue
                    mtype = msg.get('type')
                    if mtype == 'telemetry':
                        latest_telemetry = msg
                        bat_v = (msg.get('battery') or {}).get('voltage_v')
                        if isinstance(bat_v, (int, float)) and bat_v > 0.1 and bat_v < args.critical_battery_v:
                            _log('FAIL', f'电池电压危急 ({bat_v:.2f} V < {args.critical_battery_v:.2f} V)，立即中止循环测试！')
                            seq += 1
                            _send_abort_best_effort(ws, seq)
                            return 3
                        continue

                    if mtype != 'status':
                        continue
                    if msg.get('mission_id') != mission_id:
                        continue

                    state = str(msg.get('state', ''))
                    wp_idx = msg.get('current_index', -1)
                    wp_cnt = msg.get('waypoint_count', 0)
                    bridge_state = msg.get('fcu_bridge_state', '')

                    if state == 'ESTOP' or msg.get('estop_active'):
                        _log('FAIL', '检测到软件急停 ESTOP，立即中止全部测试循环！')
                        return 4

                    hold_rem = float(msg.get('hold_remaining_s', 0.0) or 0.0)
                    if state == 'SUCCEEDED' or (
                        state == 'HOLDING' and args.on_complete == 'hold' and hold_rem <= 0.0
                    ):
                        _log('PASS', f'路径 {route_id} 完成 (state={state}, 用时 {elapsed:.1f} s)')
                        route_done = True
                        break

                    if state == 'FAILED':
                        _log('FAIL', f'路径 {route_id} 执行失败: error="{msg.get("error", "")}"')
                        route_failed = True
                        break

                    goals_sent = int(msg.get('goals_sent', 0) or 0)
                    goals_acc = int(msg.get('goals_accepted', 0) or 0)
                    if not nav2_reject_warned and goals_sent >= 5 and goals_acc == 0:
                        nav2_reject_warned = True
                        _log(
                            'WARN',
                            f'检测到 mission_adapter 已发 {goals_sent} 次 Goal 但 Nav2 均未接受 (goals_accepted=0)，'
                            'Nav2 可能处于 inactive！',
                        )
                        if args.ensure_nav2_active:
                            _ensure_nav2_active(timeout_s=15.0)

                    if time.monotonic() - last_progress_log >= args.progress_interval_s:
                        fcu = latest_telemetry.get('fcu') or {}
                        gnss = latest_telemetry.get('gnss') or {}
                        vel = latest_telemetry.get('velocity') or {}
                        bat = latest_telemetry.get('battery') or {}
                        ft = gnss.get('fix_type')
                        ft_s = f'{ft}({FIX_TYPE_NAMES.get(ft, "?")})' if ft is not None else '--'
                        bat_s = f'{bat["voltage_v"]:.2f}V' if isinstance(bat.get('voltage_v'), (int, float)) else '--'
                        spd_s = f'{vel["ground_speed_mps"]:.2f}m/s' if isinstance(vel.get('ground_speed_mps'), (int, float)) else '--'
                        _log(
                            'INFO',
                            f'进度 {route_id}: state={state}, wp={wp_idx + 1 if isinstance(wp_idx, int) and wp_idx >= 0 else 0}/{wp_cnt}, '
                            f'bridge={bridge_state}, fcu={fcu.get("mode", "--")}/armed={fcu.get("armed", "--")}, '
                            f'rtk={ft_s}, spd={spd_s}, bat={bat_s}, elapsed={elapsed:.0f}s',
                        )
                        last_progress_log = time.monotonic()

                if stop_flag[0]:
                    seq += 1
                    _send_abort_best_effort(ws, seq)
                    break

                if route_failed and args.stop_on_failure:
                    _log('FAIL', f'路径 {route_id} 失败且已开启 --stop-on-failure，停止后续测试')
                    return 2

                if route_done and route_pos < len(routes) and args.route_gap_s > 0:
                    ok, reason = _sleep_interruptible(
                        args.route_gap_s,
                        stop_flag,
                        label=f'准备切换下一条路径 ({routes[route_pos]["route_id"]})',
                        ws=ws,
                        critical_battery_v=args.critical_battery_v,
                    )
                    if not ok:
                        if reason == 'estop':
                            _log('FAIL', '路径切换等待期间检测到 ESTOP，中止测试循环！')
                            return 4
                        if reason and reason.startswith('critical_battery:'):
                            _log('FAIL', f'路径切换等待期间电池电压危急 ({reason})，中止测试循环！')
                            seq += 1
                            _send_abort_best_effort(ws, seq)
                            return 3
                        seq += 1
                        _send_abort_best_effort(ws, seq)
                        break

            if stop_flag[0]:
                break

            if args.max_loops > 0 and loop_idx >= args.max_loops:
                _log('PASS', f'已完成全部 {args.max_loops} 轮 [{args.lake}] 循环测试')
                return 0

            _log('PASS', f'第 {loop_idx} 轮 [{args.lake}] 全部 {len(routes)} 条路径完成！'
                         f'等待 {args.loop_pause_s:.0f} s 后开始第 {loop_idx + 1} 轮循环...')
            ok, reason = _sleep_interruptible(
                args.loop_pause_s,
                stop_flag,
                label='轮次循环等待（船体保持控位）',
                ws=ws,
                critical_battery_v=args.critical_battery_v,
            )
            if not ok:
                if reason == 'estop':
                    _log('FAIL', '轮次冷却期间检测到 ESTOP，中止测试循环！')
                    return 4
                if reason and reason.startswith('critical_battery:'):
                    _log('FAIL', f'轮次冷却期间电池电压危急 ({reason})，中止测试循环！')
                    seq += 1
                    _send_abort_best_effort(ws, seq)
                    return 3
                seq += 1
                _send_abort_best_effort(ws, seq)
                break

        return 130 if stop_flag[0] else 0
    finally:
        if ws is not None:
            try:
                ws.close()
            except OSError:
                pass


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description='USV real-ship preflight checker & lake-trial runner')
    sub = parser.add_subparsers(dest='cmd', required=True)

    p_check = sub.add_parser('check', help='Run real-ship ROS/FCU/RTK/Nav2 health check')
    p_check.add_argument('--fcu-url', default='/dev/usv-fcu:921600')
    p_check.add_argument('--enable-lidar', action='store_true')
    p_check.add_argument('--lidar-port', default='/dev/ttyUSB0')
    p_check.add_argument('--enable-ntrip', action='store_true')
    p_check.add_argument('--require-rtk-fixed', action='store_true')
    p_check.add_argument('--ws-port', type=int, default=8765)
    p_check.add_argument('--ready-timeout', type=float, default=35.0)
    p_check.add_argument('--sample-seconds', type=float, default=6.0)

    p_run = sub.add_parser('run', help='Sequentially execute lake-trial routes in a loop')
    p_run.add_argument('--lake', required=True, choices=['small', 'large'])
    p_run.add_argument('--routes', default='', help='Comma-separated route IDs (empty = all routes for lake)')
    p_run.add_argument('--missions-dir', default=None)
    p_run.add_argument('--url', default='ws://127.0.0.1:8765/ws/mission')
    p_run.add_argument('--token-env', default='USV_MISSION_WS_TOKEN')
    p_run.add_argument('--warmup-s', type=float, default=30.0)
    p_run.add_argument('--wait-origin-s', type=float, default=20.0)
    p_run.add_argument('--route-gap-s', type=float, default=5.0)
    p_run.add_argument('--loop-pause-s', type=float, default=60.0)
    p_run.add_argument('--route-timeout-s', type=float, default=0.0,
                       help='Per-route timeout seconds (0 = auto estimate from route length)')
    p_run.add_argument('--connect-timeout-s', type=float, default=20.0)
    p_run.add_argument('--progress-interval-s', type=float, default=5.0)
    p_run.add_argument('--on-complete', choices=['hold', 'idle'], default='hold')
    p_run.add_argument('--speed', type=float, default=None)
    p_run.add_argument('--max-loops', type=int, default=0, help='0 = loop indefinitely')
    p_run.add_argument('--critical-battery-v', type=float, default=24.5)
    p_run.add_argument('--stop-on-failure', action='store_true')
    p_run.add_argument('--expected-fcu-mode', default='GUIDED')
    p_run.add_argument('--require-rtk-fixed', action='store_true')
    p_run.add_argument('--wait-fcu-ready', action='store_true')
    p_run.add_argument('--ensure-nav2-active', action='store_true')

    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.cmd == 'check':
        return run_preflight_check(args)
    if args.cmd == 'run':
        return run_lake_loop(args)
    return 2


if __name__ == '__main__':
    sys.exit(main())
