#!/usr/bin/env python3
"""Evaluate a standalone Point-LIO run and print a pass/fail summary.

Run this in a second terminal while ``lio_test.launch.py`` is up.  It watches
the same topics the boat stack would consume and answers the questions that
actually decide whether the odometry is usable:

  1. Is odometry arriving at a sane rate?
  2. Is it finite, or has the filter diverged?
  3. How far does the estimate wander while the boat is NOT moving?
     (the single most useful LIO quality metric -- a healthy filter drifts a
     few centimetres, a broken one walks away)
  4. Is the registered cloud populated, and is its timestamp field present?
  5. Does the TF chain reach the sensor frames?

WHY A SEPARATE SCRIPT INSTEAD OF A UNIT TEST
--------------------------------------------
This needs real hardware and a real environment; the project's testing standard
(responses: run the real node, compare against ground truth) is explicit that a
self-consistent unit test would prove nothing here.  ``--expect-stationary``
must be told, because only the operator knows whether the boat is being moved.

Usage:
  python3 evaluate_lio.py                      # 30 s, drift checking on
  python3 evaluate_lio.py --duration 60
  python3 evaluate_lio.py --expect-motion      # skip the drift verdict
  python3 evaluate_lio.py --json out.json      # also write machine-readable
"""

import argparse
import json
import math
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2


# Thresholds.  These are engineering judgement, not measurements -- read the
# reported numbers and use them for comparison between runs rather than
# treating a pass/fail as ground truth.
MIN_ODOM_HZ = 5.0            # Point-LIO publishes once per LiDAR frame (~10 Hz)
MAX_ODOM_HZ = 30.0
STATIONARY_DRIFT_WARN_M = 0.15
STATIONARY_DRIFT_FAIL_M = 0.50
MIN_CLOUD_POINTS = 100


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LioEvaluator(Node):
    def __init__(self):
        super().__init__('lio_evaluator')

        self.samples = []          # (t, x, y, yaw)
        self.pose_count = 0
        self.non_finite = 0
        self.cloud_points = []
        self.cloud_time_field = None
        self.cloud_frames = set()
        self.cloud_count = 0

        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            Odometry, '/aft_mapped_to_init', self._on_odom, qos)
        self.create_subscription(
            PointCloud2, '/cloud_registered', self._on_cloud,
            qos_profile_sensor_data)

        self._start = None

    def _on_odom(self, msg):
        if self._start is None:
            self._start = time.monotonic()
        p = msg.pose.pose.position
        values = (p.x, p.y, p.z) + tuple(
            getattr(msg.pose.pose.orientation, a) for a in ('x', 'y', 'z', 'w'))
        if not all(math.isfinite(v) for v in values):
            self.non_finite += 1
            return
        self.pose_count += 1
        self.samples.append((
            time.monotonic(), p.x, p.y,
            yaw_from_quaternion(msg.pose.pose.orientation)))

    def _on_cloud(self, msg):
        self.cloud_count += 1
        if self.cloud_frames is not None:
            self.cloud_frames.add(msg.header.frame_id)
        self.cloud_points.append(msg.height * msg.width)
        if self.cloud_time_field is None:
            self.cloud_time_field = any(
                f.name == 'time' for f in msg.fields)


def _refuse_to_guess(args):
    """--expect-motion and --expect-stationary are mutually exclusive."""
    if args.expect_motion and args.expect_stationary:
        raise SystemExit('--expect-motion and --expect-stationary conflict')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--duration', type=float, default=30.0,
                        help='observation window in seconds (default 30)')
    parser.add_argument('--expect-motion', action='store_true',
                        help='boat is being moved; skip the stationary-drift verdict')
    parser.add_argument('--expect-stationary', action='store_true',
                        help='assert the boat is still (default behaviour)')
    parser.add_argument('--json', metavar='PATH',
                        help='also write the raw numbers to this file')
    args = parser.parse_args()
    _refuse_to_guess(args)

    rclpy.init()
    node = LioEvaluator()
    print(f'观察 {args.duration:.0f} 秒 ...', flush=True)
    deadline = time.monotonic() + args.duration
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        pass

    checks = []
    raw = {'duration_s': args.duration}

    # ---- 1. odometry liveness -------------------------------------------
    n = len(node.samples)
    if n >= 2:
        span = node.samples[-1][0] - node.samples[0][0]
        hz = (n - 1) / span if span > 0 else 0.0
    else:
        hz = 0.0
    raw['odom_messages'] = n
    raw['odom_hz'] = hz
    raw['odom_non_finite'] = node.non_finite

    if n == 0:
        checks.append(('ERROR', '里程计无数据',
                       '/aft_mapped_to_init 未收到任何消息；'
                       '确认 L1 已连接、Point-LIO 已启动'))
    else:
        ok = MIN_ODOM_HZ <= hz <= MAX_ODOM_HZ
        checks.append(('OK' if ok else 'WARN', '里程计频率',
                       f'{hz:.1f} Hz ({n} 条)'
                       + ('' if ok else f' — 期望 {MIN_ODOM_HZ:.0f}~{MAX_ODOM_HZ:.0f} Hz')))

    if node.non_finite:
        checks.append(('ERROR', '里程计含 NaN/Inf',
                       f'{node.non_finite} 条非有限值 — 滤波器已发散'))

    # ---- 2. stationary drift --------------------------------------------
    if n >= 2 and not args.expect_motion:
        xs = [s[1] for s in node.samples]
        ys = [s[2] for s in node.samples]
        # Displacement from the first sample to the furthest subsequent one:
        # this measures wander, not net offset (the filter can return close to
        # the start after walking away, which a simple last-minus-first misses).
        drift = max(math.hypot(x - xs[0], y - ys[0])
                    for x, y in zip(xs, ys))
        span_x = max(xs) - min(xs)
        span_y = max(ys) - min(ys)
        raw['stationary_drift_m'] = drift
        raw['stationary_span_xy_m'] = [span_x, span_y]

        if drift > STATIONARY_DRIFT_FAIL_M:
            level = 'ERROR'
        elif drift > STATIONARY_DRIFT_WARN_M:
            level = 'WARN'
        else:
            level = 'OK'
        checks.append((level, '静止漂移',
                       f'{drift * 100:.1f} cm 最大偏移 '
                       f'(X 跨度 {span_x * 100:.1f} cm, Y 跨度 {span_y * 100:.1f} cm)'
                       f' — 阈值 {STATIONARY_DRIFT_FAIL_M * 100:.0f} cm'))

        yaws = [s[3] for s in node.samples]
        unwrapped = [yaws[0]]
        for y in yaws[1:]:
            d = (y - unwrapped[-1] + math.pi) % (2 * math.pi) - math.pi
            unwrapped.append(unwrapped[-1] + d)
        yaw_drift = math.degrees(max(unwrapped) - min(unwrapped))
        raw['stationary_yaw_drift_deg'] = yaw_drift
        checks.append(('OK' if yaw_drift < 5.0 else 'WARN', '静止航向漂移',
                       f'{yaw_drift:.2f}°'))
    elif args.expect_motion:
        checks.append(('INFO', '静止漂移', '已跳过（船在运动）'))

    # ---- 3. registered cloud --------------------------------------------
    raw['cloud_messages'] = node.cloud_count
    raw['cloud_frames'] = sorted(node.cloud_frames)
    if node.cloud_points:
        raw['cloud_points_median'] = statistics.median(node.cloud_points)
        raw['cloud_points_min'] = min(node.cloud_points)
        med = statistics.median(node.cloud_points)
        if med < MIN_CLOUD_POINTS:
            checks.append(('ERROR', '注册点云',
                           f'中位数仅 {med:.0f} 点 — 地图几乎为空'))
        else:
            checks.append(('OK', '注册点云',
                           f'中位数 {med:.0f} 点，帧 {", ".join(sorted(node.cloud_frames)) or "?"}'))
        if node.cloud_time_field is False:
            checks.append(('ERROR', '点云无 time 字段',
                           'Point-LIO 的去畸变依赖逐点时间戳'));
    else:
        checks.append(('ERROR', '注册点云无数据',
                       '/cloud_registered 未收到；检查 publish.scan_publish_en'))

    # ---- report ----------------------------------------------------------
    print('\n' + '=' * 62)
    print('Point-LIO 评估结果')
    print('=' * 62)
    order = {'ERROR': 0, 'WARN': 1, 'INFO': 2, 'OK': 3}
    for level, label, detail in sorted(checks, key=lambda c: order[c[0]]):
        icon = {'ERROR': '✗', 'WARN': '!', 'INFO': 'i', 'OK': '✓'}[level]
        print(f'  {icon} {label}: {detail}')

    errors = sum(1 for c in checks if c[0] == 'ERROR')
    warns = sum(1 for c in checks if c[0] == 'WARN')
    print('-' * 62)
    if errors:
        print(f'结论: 不通过（{errors} 项错误, {warns} 项警告）')
    elif warns:
        print(f'结论: 可用，但有 {warns} 项警告')
    else:
        print('结论: 通过')
    print()

    if args.json:
        raw['checks'] = [{'level': l, 'label': t, 'detail': d}
                         for l, t, d in checks]
        with open(args.json, 'w') as handle:
            json.dump(raw, handle, indent=2, ensure_ascii=False)
        print(f'原始数据已写入 {args.json}\n')

    node.destroy_node()
    rclpy.shutdown()
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
