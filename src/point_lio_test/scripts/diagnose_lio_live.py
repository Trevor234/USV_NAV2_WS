#!/usr/bin/env python3
"""Diagnose why RViz shows no map: is Point-LIO actually producing output?

WHY THIS EXISTS
---------------
"RViz shows nothing" has several very different causes that look identical on
screen, and guessing between them wastes time:

  * the LiDAR driver is not publishing (device, permissions, baud)
  * the driver publishes but Point-LIO never initialises (IMU not flowing,
    too little motion, gravity alignment never converging)
  * Point-LIO publishes odometry but no TF, so RViz's Fixed Frame
    (camera_init) does not exist in the tree and EVERY display is dropped
  * Point-LIO publishes everything and the problem is purely in RViz config

This script separates them by watching each stage independently.  Run it with
the launch already up, in a second terminal.

Usage:
  python3 diagnose_lio_live.py            # 20 s observation
  python3 diagnose_lio_live.py -d 40
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
import tf2_ros


class Diag(Node):
    def __init__(self):
        super().__init__('lio_diag')
        self.counts = {'cloud': 0, 'imu': 0, 'odom': 0, 'registered': 0}
        self.cloud_frames = set()
        self.registered_frames = set()
        self.odom_frame = None
        self.odom_child = None
        self.last_odom = None
        self.first_odom_time = None

        # Raw driver outputs
        self.create_subscription(PointCloud2, '/unilidar/cloud',
                                 self._cloud, qos_profile_sensor_data)
        self.create_subscription(Imu, '/unilidar/imu',
                                 self._imu, qos_profile_sensor_data)
        # Point-LIO outputs
        self.create_subscription(Odometry, '/aft_mapped_to_init',
                                 self._odom, 10)
        self.create_subscription(PointCloud2, '/cloud_registered',
                                 self._registered, qos_profile_sensor_data)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _cloud(self, m):
        self.counts['cloud'] += 1
        self.cloud_frames.add(m.header.frame_id)

    def _imu(self, m):
        self.counts['imu'] += 1

    def _odom(self, m):
        self.counts['odom'] += 1
        if self.first_odom_time is None:
            self.first_odom_time = time.monotonic()
        self.odom_frame = m.header.frame_id
        self.odom_child = m.child_frame_id
        p = m.pose.pose.position
        self.last_odom = (p.x, p.y, p.z)

    def _registered(self, m):
        self.counts['registered'] += 1
        self.registered_frames.add(m.header.frame_id)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-d', '--duration', type=float, default=20.0)
    args = ap.parse_args()

    rclpy.init()
    node = Diag()
    print(f'观测 {args.duration:.0f} 秒 ...\n', flush=True)
    end = time.monotonic() + args.duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)

    c = node.counts
    print('=' * 64)
    print('逐级检查（每级依赖上一级）')
    print('=' * 64)

    # Stage 1: driver
    ok = c['cloud'] > 0
    print(f'  [1] L1 点云 /unilidar/cloud      : {c["cloud"]:>6} 条  '
          f'{"✓" if ok else "✗ 驱动没出数据"}')
    if node.cloud_frames:
        print(f'      frame_id = {sorted(node.cloud_frames)}')

    ok_imu = c['imu'] > 0
    print(f'  [2] L1 IMU  /unilidar/imu        : {c["imu"]:>6} 条  '
          f'{"✓" if ok_imu else "✗ 无 IMU（Point-LIO 不会启动）"}')

    # Stage 2: Point-LIO odometry
    ok_odom = c['odom'] > 0
    print(f'  [3] 里程计 /aft_mapped_to_init   : {c["odom"]:>6} 条  '
          f'{"✓" if ok_odom else "✗ Point-LIO 未初始化"}')
    if node.odom_frame:
        print(f'      {node.odom_frame} -> {node.odom_child}')
    if node.last_odom:
        print(f'      pose = ({node.last_odom[0]:.3f}, '
              f'{node.last_odom[1]:.3f}, {node.last_odom[2]:.3f})')

    # Stage 3: registered cloud
    ok_reg = c['registered'] > 0
    print(f'  [4] 注册点云 /cloud_registered   : {c["registered"]:>6} 条  '
          f'{"✓" if ok_reg else "✗ 无地图可显示"}')
    if node.registered_frames:
        print(f'      frame_id = {sorted(node.registered_frames)}')

    # Stage 4: TF -- this is the one that produces "Fixed Frame does not exist"
    print()
    print('=' * 64)
    print('TF 树（RViz 的 Fixed Frame 必须在这里，否则所有显示都会被丢弃）')
    print('=' * 64)
    all_frames = set()
    try:
        all_frames = set(node.tf_buffer.all_frames_as_yaml().split('\n')) \
            if hasattr(node.tf_buffer, 'all_frames_as_yaml') else set()
    except Exception:
        pass
    yaml_text = ''
    try:
        yaml_text = node.tf_buffer.all_frames_as_yaml()
    except Exception as exc:
        print(f'  无法读取 TF 树: {exc}')

    if yaml_text.strip():
        for line in yaml_text.splitlines():
            if line and not line.startswith(' '):
                print(f'  {line.rstrip(":")}')
    else:
        print('  （TF 树为空）')

    print()
    for frame in ('camera_init', 'base_link_test', 'unilidar_lidar',
                  'unilidar_imu'):
        try:
            node.tf_buffer.lookup_transform('camera_init', frame, rclpy.time.Time())
            # NOTE: looking up camera_init -> camera_init always succeeds; the
            # informative check is whether the *child* frames resolve.
        except Exception:
            pass

    def reachable(child):
        try:
            node.tf_buffer.lookup_transform('camera_init', child,
                                            rclpy.time.Time(),
                                            timeout=rclpy.duration.Duration(seconds=0.5))
            return True
        except Exception:
            return False

    has_camera_init = bool(yaml_text.strip())
    if not has_camera_init:
        print('  ✗ TF 树为空 —— RViz 的 Fixed Frame「camera_init」不存在，')
        print('    因此它会报 frame 错误并丢弃所有显示。这不是 RViz 配置问题。')
        print('    根因在上面 [3]：Point-LIO 没发布里程计就不会发布 TF。')
    else:
        for f in ('base_link_test', 'unilidar_lidar', 'unilidar_imu'):
            print(f'  camera_init -> {f}: {"✓ 可达" if reachable(f) else "✗ 不可达"}')

    print()
    print('=' * 64)
    if not ok:
        verdict = 'L1 驱动没有输出 —— 检查设备/权限/供电'
    elif not ok_imu:
        verdict = 'IMU 无数据 —— Point-LIO 依赖它做重力对齐，不会启动'
    elif not ok_odom:
        verdict = ('L1 有数据但 Point-LIO 未出里程计 —— 常见原因：'
                   '静止时重力对齐未收敛，或点云太少')
    elif not ok_reg:
        verdict = '里程计有但注册点云没有 —— 检查 publish.scan_publish_en'
    elif not has_camera_init:
        verdict = 'TF 树为空（异常）'
    else:
        verdict = '数据链路正常 —— 问题在 RViz 侧（Fixed Frame 或显示项配置）'
    print(f'结论: {verdict}')
    print()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
