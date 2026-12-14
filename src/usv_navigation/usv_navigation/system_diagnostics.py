#!/usr/bin/env python3
"""Publish pre-flight and system health as ROS topics for the web monitor.

rosbridge can only see ROS topics, so the ``/usv/system_status`` panel cannot
show whether a serial device exists, is held by another process, or whether a
node is actually alive.  This node closes that gap: it samples the machine and
publishes one JSON blob that a browser can render directly.

Published interfaces:
  /usv/system_status   std_msgs/String, JSON (see ``build_status`` for the shape)
  /usv/preflight_ok    std_msgs/Bool, True only when every blocking check passes

Besides machine checks it also reports two things the web monitor needs but
cannot compute in a browser:
  * TF connectivity (``camera_init`` -> ``base_link``) -- the single most common
    real-boat failure is a broken TF tree, and a browser cannot query TF.
  * Obstacle-cloud point counts.  A PointCloud2 can be megabytes per frame, so
    the browser must never subscribe to these directly (that would saturate the
    tunnel); only the derived counts are published.

The individual checks are module-level pure functions so they can be unit
tested without a ROS graph, matching the rest of this package.
"""

import json
import os
import subprocess
import time
from typing import Dict, List, Optional, Sequence

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
import tf2_ros


# Severity ordering: a check is only "ok" if it is True.
LEVEL_OK = 'ok'
LEVEL_WARN = 'warn'
LEVEL_ERROR = 'error'


def _result(check_id: str, label: str, ok: bool, detail: str,
            level: Optional[str] = None, blocking: bool = True) -> Dict:
    """Build one check entry.  ``blocking`` checks gate the pre-flight total."""
    if level is None:
        level = LEVEL_OK if ok else (LEVEL_ERROR if blocking else LEVEL_WARN)
    return {
        'id': check_id,
        'label': label,
        'ok': bool(ok),
        'level': level,
        'blocking': bool(blocking),
        'detail': detail,
    }


def check_device(path: str) -> Dict:
    """Check that a serial device node exists."""
    if not path:
        return _result('device:' + path, f'设备 {path}', False,
                       '未配置路径')
    if os.path.exists(path):
        readable = os.access(path, os.R_OK)
        writable = os.access(path, os.W_OK)
        if readable and writable:
            return _result('device:' + path, f'设备 {path}', True, '存在且可读写')
        return _result(
            'device:' + path, f'设备 {path}', False,
            f'存在但权限不足（读={readable} 写={writable}）；账号需在 dialout 组')
    return _result('device:' + path, f'设备 {path}', False, '设备不存在')


def parse_fuser_output(text: str) -> List[int]:
    """Extract PIDs from ``fuser``/``lsof`` style output.

    Kept separate from the subprocess call so the parsing is testable.
    """
    pids = []
    for token in text.split():
        token = token.strip()
        if token.isdigit():
            pids.append(int(token))
    return pids


def check_device_in_use(path: str, exclude_pids: Sequence[int] = ()) -> Dict:
    """Check whether another process currently holds the serial device.

    Two nodes reading one UART corrupt each other's framing, so this is a
    blocking check.  ``lsof`` is tried first (clearer output), then ``fuser``.
    """
    if not path or not os.path.exists(path):
        return _result('inuse:' + path, f'{path} 未被占用', True,
                       '设备不存在，跳过占用检查', blocking=False)
    pids: List[int] = []
    for cmd in (['lsof', '-t', path], ['fuser', path]):
        try:
            proc = subprocess.run(
                cmd, capture_output=True, text=True, timeout=3.0)
        except (OSError, subprocess.SubprocessError):
            continue
        pids = parse_fuser_output(proc.stdout) + parse_fuser_output(proc.stderr)
        if pids:
            break
    pids = [p for p in pids if p not in set(exclude_pids)]
    if pids:
        return _result('inuse:' + path, f'{path} 未被占用', False,
                       f'已被进程占用: {", ".join(str(p) for p in pids)}')
    return _result('inuse:' + path, f'{path} 未被占用', True, '无占用进程')


def read_process_names() -> Dict[int, str]:
    """Map pid -> comm for every running process, via /proc (no psutil)."""
    names: Dict[int, str] = {}
    try:
        entries = os.listdir('/proc')
    except OSError:
        return names
    for entry in entries:
        if not entry.isdigit():
            continue
        try:
            with open(f'/proc/{entry}/comm', 'r') as handle:
                names[int(entry)] = handle.read().strip()
        except OSError:
            continue
    return names


def check_processes(patterns: Sequence[str],
                    names: Optional[Dict[int, str]] = None,
                    exclude_pids: Sequence[int] = ()) -> List[Dict]:
    """Check that each expected process pattern has at least one match.

    A pattern matches when it appears as a substring of a process comm name.
    """
    if names is None:
        names = read_process_names()
    skip = set(exclude_pids)
    results = []
    for pattern in patterns:
        hits = [pid for pid, name in names.items()
                if pattern in name and pid not in skip]
        results.append(_result(
            'process:' + pattern, f'进程 {pattern}', bool(hits),
            f'运行中 (pid {hits[0]})' if hits else '未发现运行中的进程',
            blocking=False,
        ))
    return results


def read_memory_percent() -> Optional[float]:
    """Used RAM as a percentage, from /proc/meminfo."""
    try:
        values = {}
        with open('/proc/meminfo', 'r') as handle:
            for line in handle:
                key, _, rest = line.partition(':')
                values[key.strip()] = float(rest.split()[0])
        total = values.get('MemTotal')
        available = values.get('MemAvailable')
        if not total or available is None:
            return None
        return round(100.0 * (total - available) / total, 1)
    except (OSError, ValueError, IndexError):
        return None


def read_load_average() -> Optional[List[float]]:
    """1/5/15-minute load averages."""
    try:
        return [round(v, 2) for v in os.getloadavg()]
    except OSError:
        return None


def read_thermal_c() -> Optional[float]:
    """Hottest thermal zone in Celsius (Jetson has no psutil sensor access)."""
    hottest = None
    base = '/sys/devices/virtual/thermal'
    try:
        zones = sorted(os.listdir(base))
    except OSError:
        return None
    for zone in zones:
        if not zone.startswith('thermal_zone'):
            continue
        try:
            with open(f'{base}/{zone}/temp', 'r') as handle:
                milli = float(handle.read().strip())
        except (OSError, ValueError):
            continue
        celsius = milli / 1000.0
        if hottest is None or celsius > hottest:
            hottest = celsius
    return round(hottest, 1) if hottest is not None else None


def read_disk_percent(path: str = '/') -> Optional[float]:
    """Used space on the filesystem holding ``path``."""
    try:
        stats = os.statvfs(path)
    except OSError:
        return None
    if stats.f_blocks == 0:
        return None
    used = stats.f_blocks - stats.f_bfree
    return round(100.0 * used / stats.f_blocks, 1)


def classify_staleness(age: Optional[float], warn_after_s: float,
                       error_after_s: float) -> str:
    """Bucket a message age into ok/warn/error.

    A topic with no data at all is ``error``: on the real boat an absent cloud
    means the filter or TF is broken, not merely quiet.
    """
    if age is None:
        return LEVEL_ERROR
    if age > error_after_s:
        return LEVEL_ERROR
    if age > warn_after_s:
        return LEVEL_WARN
    return LEVEL_OK


def classify_cloud(points: Optional[int], age: Optional[float],
                   frozen: bool, warn_after_s: float,
                   error_after_s: float) -> str:
    """Bucket one cloud topic's health.

    ``frozen`` marks topics that stop publishing by design once they converge
    (structure_map_cloud freezes).  For those, receiving anything at all is
    success -- otherwise their ever-growing age would read as a permanent
    failure on a healthy boat.

    A zero-point cloud is also an error even when it arrives on time: a filter
    that publishes an empty cloud is failing (TF missing, everything cropped,
    upstream dead), not healthy.  Only the age used to decide otherwise, so an
    all-empty stream showed as 正常.
    """
    if points is None:
        return LEVEL_ERROR
    if points == 0:
        return LEVEL_ERROR
    if frozen:
        return LEVEL_OK
    return classify_staleness(age, warn_after_s, error_after_s)


def summarize_tf(lookup_fn, target: str, source: str) -> Dict:
    """Report whether a TF chain resolves, and the resulting translation.

    ``lookup_fn`` is ``(target, source) -> (ok, detail, translation)`` so the
    formatting is testable without a live buffer.
    """
    try:
        ok, detail, translation = lookup_fn(target, source)
    except Exception as exc:  # a broken tree raises rather than returning
        return {'ok': False, 'detail': f'异常: {exc}', 'translation': None}
    return {'ok': bool(ok), 'detail': detail, 'translation': translation}


def format_translation(translation: Optional[Sequence[float]]) -> str:
    """Render a translation triple, tolerating None/odd input."""
    if not translation or len(translation) < 3:
        return '—'
    return ', '.join(f'{float(v):.2f}' for v in translation[:3])


def collect_system_metrics() -> Dict:
    """Machine-level metrics shown alongside the pass/fail checks."""
    return {
        'memory_percent': read_memory_percent(),
        'load_average': read_load_average(),
        'temperature_c': read_thermal_c(),
        'disk_percent': read_disk_percent(),
    }


def build_status(checks: Sequence[Dict], metrics: Dict, stamp: float) -> Dict:
    """Assemble the JSON payload published on /usv/system_status."""
    blocking = [c for c in checks if c['blocking']]
    failed = [c for c in blocking if not c['ok']]
    return {
        'stamp': stamp,
        'preflight_ok': not failed,
        'blocking_failures': [c['id'] for c in failed],
        'counts': {
            'total': len(checks),
            'ok': sum(1 for c in checks if c['ok']),
            'error': sum(1 for c in checks if c['level'] == LEVEL_ERROR),
            'warn': sum(1 for c in checks if c['level'] == LEVEL_WARN),
        },
        'checks': list(checks),
        'system': metrics,
    }


class SystemDiagnostics(Node):
    """Sample serial devices, processes and machine health on a timer."""

    def __init__(self):
        super().__init__('system_diagnostics')
        self.declare_parameter('publish_period_s', 2.0)
        self.declare_parameter('status_topic', '/usv/system_status')
        self.declare_parameter('preflight_topic', '/usv/preflight_ok')
        # Blocking: an absent or already-held device makes the run unsafe.
        gps = self.declare_parameter('gps_device', '/dev/ttyTHS1').value
        lidar = self.declare_parameter('lidar_device', '/dev/ttyUSB0').value
        self.declare_parameter('serial_devices', [gps, lidar])
        mavros = self.declare_parameter('gps_protocol', 'mavlink').value == 'mavros'
        mppi = self.declare_parameter('use_mppi', False).value
        gateway = self.declare_parameter('json_missions', False).value
        tracking = self.declare_parameter('enable_dynamic_tracker', True).value
        # Advisory only: these are started by different launch files.
        #
        # 优先用 expected_nodes（ROS 图查询），它比进程名准确：
        # 进程名（comm）和节点名并不一致（例如可执行文件 pointlio_mapping
        # 的节点名是 /laserMapping），而 ROS 图直接给出真实节点名与存活状态。
        # 默认留空以免与 expected_nodes 重复出现两行；
        # 需要监控非 ROS 进程时再填。
        self.declare_parameter('process_patterns', [])
        # 期望存在的 ROS 节点（real_boat_system.launch.py 的完整清单）。
        # 任一缺失会单独列一行；总数在面板上一眼可见。
        self.declare_parameter('expected_nodes', [
            '/unitree_lidar_ros2_node',
            '/mavros_adapter' if mavros else '/mavlink_rtk_bridge',
            '/laserMapping',
            '/obstacle_filter',
            '/heading_to_imu',
            '/navsat_transform_node',
            '/controller_server',
            '/planner_server',
            *(['/water_cloud_filter_node', '/rolling_mppi', '/collision_monitor',
               '/usv_fcu_bridge'] if mppi else
              ['/smoother_server', '/behavior_server', '/bt_navigator', '/waypoint_follower']),
            '/velocity_smoother',
            '/local_costmap/local_costmap',
            '/global_costmap/global_costmap',
            '/lifecycle_manager_navigation',
            # 注意：不含 /target_waypoint_serial。
            # 该节点由 geodetic_io 的 target_serial_enabled 控制，而默认配置
            # （mission_download_enabled=true）下它是关闭的 —— 目标点走飞控任务。
            # 把它列为期望节点会让页面在健康状态下永久报"缺少 1 个节点"。
            # 需要监控它时，用 -p expected_nodes:=[...] 显式覆盖。
            *(['/mission_adapter'] if gateway else ['/target_to_goal', '/target_waypoints_to_goals']),
            '/geodetic_goal_planner',
            '/geodetic_path_publisher',
            *(['/dynamic_obstacle_tracker'] if tracking else []),
            '/system_diagnostics',
        ])
        self.declare_parameter('check_device_in_use', True)
        self.declare_parameter('memory_warn_percent', 90.0)
        self.declare_parameter('disk_warn_percent', 90.0)
        self.declare_parameter('temperature_warn_c', 80.0)
        # TF: the real-boat tree is camera_init -> base_link (Point-LIO publishes
        # it directly; there is no aft_mapped frame on the real boat).  A broken
        # tree is the most common failure and a browser cannot query TF.
        self.declare_parameter('tf_target_frame', 'camera_init')
        self.declare_parameter('tf_source_frame', 'base_link')
        self.declare_parameter('tf_warn_age_s', 2.0)
        # Cloud point counts.  The browser must never subscribe to these topics
        # directly; only the derived counts cross the wire.
        self.declare_parameter('cloud_topics', [
            '/unilidar/cloud',
            '/cloud_registered',
            '/usv/raw_obstacle_cloud',
            '/usv/safety_cloud',
            '/usv/structure_cloud',
            '/usv/structure_map_cloud',
        ])
        self.declare_parameter('cloud_warn_age_s', 3.0)
        self.declare_parameter('cloud_error_age_s', 10.0)
        # Topics that stop publishing by design once they have converged.
        # structure_map_cloud freezes after structure_map_freeze_after_s, so its
        # age grows forever: flagging that as stale would show a permanent false
        # failure on a healthy boat.  For these, receiving anything at all is
        # the success condition.
        self.declare_parameter('cloud_frozen_topics', ['/usv/structure_map_cloud'])

        self._period = max(0.5, float(
            self.get_parameter('publish_period_s').value))
        self._devices = [str(p) for p in
                         self.get_parameter('serial_devices').value]
        self._patterns = [str(p) for p in
                          self.get_parameter('process_patterns').value]
        self._expected_nodes = [str(n) for n in
                                self.get_parameter('expected_nodes').value]
        self._check_in_use = bool(
            self.get_parameter('check_device_in_use').value)
        self._memory_warn = float(
            self.get_parameter('memory_warn_percent').value)
        self._disk_warn = float(self.get_parameter('disk_warn_percent').value)
        self._temp_warn = float(self.get_parameter('temperature_warn_c').value)
        self._tf_target = str(self.get_parameter('tf_target_frame').value)
        self._tf_source = str(self.get_parameter('tf_source_frame').value)
        self._tf_warn_age = float(
            self.get_parameter('tf_warn_age_s').value)
        self._cloud_topics = [str(t) for t in
                              self.get_parameter('cloud_topics').value]
        self._cloud_warn_age = float(
            self.get_parameter('cloud_warn_age_s').value)
        self._cloud_error_age = float(
            self.get_parameter('cloud_error_age_s').value)
        self._cloud_frozen = set(
            self.get_parameter('cloud_frozen_topics').value)
        self._own_pid = os.getpid()

        # Cloud bookkeeping: {topic: {'points': int, 'stamp': float}}
        self._clouds: Dict[str, Dict] = {
            t: {'points': None, 'stamp': 0.0} for t in self._cloud_topics}

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(
            String, str(self.get_parameter('status_topic').value), qos)
        self._ok_pub = self.create_publisher(
            Bool, str(self.get_parameter('preflight_topic').value), qos)

        # Cloud topics publish on SensorDataQoS (best effort) but the monitor
        # must not depend on receiving every frame, only on ever receiving one.
        for topic in self._cloud_topics:
            self.create_subscription(
                PointCloud2, topic,
                lambda msg, t=topic: self._on_cloud(t, msg),
                qos_profile_sensor_data)

        # TF is sampled on demand in _tick via this buffer.
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer, self, spin_thread=False)

        self.create_timer(self._period, self._tick)
        self.get_logger().info(
            f'system diagnostics: watching {self._devices} every '
            f'{self._period:.1f}s; TF {self._tf_target} -> {self._tf_source}; '
            f'{len(self._cloud_topics)} cloud topics')

    def _on_cloud(self, topic: str, msg: PointCloud2):
        """Record the point count only -- never republish the cloud."""
        entry = self._clouds.get(topic)
        if entry is None:
            return
        entry['points'] = int(msg.width) * int(msg.height)
        entry['stamp'] = time.monotonic()

    def _cloud_report(self) -> Dict:
        """Per-topic point count and age, for the monitor."""
        now = time.monotonic()
        report = {}
        for topic, entry in self._clouds.items():
            age = (now - entry['stamp']) if entry['stamp'] > 0.0 else None
            level = classify_cloud(
                entry['points'], age, topic in self._cloud_frozen,
                self._cloud_warn_age, self._cloud_error_age)
            report[topic] = {
                'points': entry['points'],
                'age_s': age,
                'level': level,
                'frozen': topic in self._cloud_frozen,
            }
        return report

    def _tf_report(self) -> Dict:
        """Resolve the TF chain on demand; returns status + translation."""
        def lookup(target, source):
            try:
                transform = self._tf_buffer.lookup_transform(
                    target, source, rclpy.time.Time())
            except Exception as exc:
                return False, f'查不到 TF: {exc}', None
            t = transform.transform.translation
            return True, 'TF 正常', [t.x, t.y, t.z]

        return summarize_tf(lookup, self._tf_target, self._tf_source)

    def _tick(self):
        # Guarded: a timer callback that raises is logged by the executor but
        # never re-armed, which would silently stop diagnostics and freeze
        # /usv/preflight_ok at its last value.
        try:
            self._tick_inner()
        except Exception as exc:
            self.get_logger().error(f'diagnostics tick failed: {exc}')

    def _tick_inner(self):
        checks: List[Dict] = []
        for path in self._devices:
            checks.append(check_device(path))
            if self._check_in_use:
                checks.append(
                    check_device_in_use(path, exclude_pids=[self._own_pid]))
        checks.extend(check_processes(
            self._patterns, exclude_pids=[self._own_pid]))
        checks.extend(self._node_checks())
        tf_report = self._tf_report()
        checks.extend(self._link_checks(tf_report))
        # Sample metrics once: _threshold_checks and the system block used to
        # sample separately, so the same payload could report two different
        # values for one metric near a threshold.
        metrics = collect_system_metrics()
        checks.extend(self._threshold_checks(metrics))
        status = build_status(checks, metrics, time.time())
        status['tf'] = {
            'target': self._tf_target,
            'source': self._tf_source,
            'ok': tf_report['ok'],
            'translation': tf_report['translation'],
            'detail': tf_report['detail'],
        }
        status['clouds'] = self._cloud_report()
        self._status_pub.publish(String(data=json.dumps(
            status, separators=(',', ':'), ensure_ascii=False)))
        self._ok_pub.publish(Bool(data=status['preflight_ok']))

    def _node_checks(self) -> List[Dict]:
        """One check per expected ROS node, plus a summary row.

        Querying the ROS graph is strictly better than matching /proc process
        names: a node's graph name is what everything else addresses, and a
        crashed node disappears from the graph immediately.

        Advisory, not blocking: which nodes exist depends on which launch files
        are running (the VRX sim and the real-boat chain differ), so a missing
        node must not alone declare the boat unready.  The summary row makes the
        count visible either way.
        """
        if not self._expected_nodes:
            return []
        try:
            # get_node_names() returns names WITHOUT the leading slash
            # ('foo', not '/foo') and does NOT include the calling node, so
            # normalise both sides and add self explicitly.  Without this the
            # comparison never matches and this node reports itself missing.
            present = {n.lstrip('/') for n in self.get_node_names()}
            present.add(self.get_fully_qualified_name().lstrip('/'))
        except Exception as exc:
            return [_result('nodes', 'ROS 节点', False,
                            f'无法查询 ROS 图: {exc}', blocking=False)]
        missing = [n for n in self._expected_nodes
                   if n.lstrip('/') not in present]
        checks = [_result(
            'nodes', 'ROS 节点齐备', not missing,
            (f'{len(self._expected_nodes)}/{len(self._expected_nodes)} 已启动'
             if not missing else
             f'缺少 {len(missing)} 个: {" ".join(missing[:4])}'
             + (' …' if len(missing) > 4 else '')),
            blocking=False)]
        # List each missing node individually so the panel names them all
        # without forcing the summary row to be truncated.
        for name in missing:
            checks.append(_result(
                'node:' + name, f'节点 {name}', False, '未启动',
                level=LEVEL_WARN, blocking=False))
        return checks

    def _link_checks(self, tf_report: Dict) -> List[Dict]:
        """TF and cloud-link checks.

        TF is advisory here: whether it resolves depends on which launch files
        are up, so it must not gate pre-flight.  The monitor surfaces it as a
        dedicated indicator instead.
        """
        checks = [_result(
            'tf', f'TF {self._tf_target} → {self._tf_source}', tf_report['ok'],
            (f"正常（{format_translation(tf_report['translation'])}）"
             if tf_report['ok'] else tf_report['detail']),
            blocking=False)]
        for topic, info in self._cloud_report().items():
            points = info['points']
            if points is None:
                detail = '未收到点云'
            else:
                detail = f"{points} 点，{info['age_s']:.1f}s 前"
            checks.append(_result(
                'cloud:' + topic, f'点云 {topic}', info['level'] != LEVEL_ERROR,
                detail, level=info['level'], blocking=False))
        return checks

    def _threshold_checks(self, metrics: Dict) -> List[Dict]:
        """Resource warnings.  Non-blocking: they never gate pre-flight."""
        checks = []
        temperature = metrics.get('temperature_c')
        if temperature is not None:
            checks.append(_result(
                'temp', 'SoC 温度', temperature < self._temp_warn,
                f'{temperature} °C（阈值 {self._temp_warn} °C）',
                blocking=False))
        memory = metrics.get('memory_percent')
        if memory is not None:
            checks.append(_result(
                'memory', '内存占用', memory < self._memory_warn,
                f'{memory} %（阈值 {self._memory_warn} %）', blocking=False))
        disk = metrics.get('disk_percent')
        if disk is not None:
            checks.append(_result(
                'disk', '磁盘占用', disk < self._disk_warn,
                f'{disk} %（阈值 {self._disk_warn} %）', blocking=False))
        return checks


def main(args=None):
    rclpy.init(args=args)
    node = SystemDiagnostics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
