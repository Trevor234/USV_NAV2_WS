#!/usr/bin/env python3
"""用驱动自己的点云反推 depth_scale —— 不靠"房间应该多大"的猜测。

原理：
  ob_camera_node.cpp 里
      float depth_scale = depth_frame->getValueScale();
      depth_point_cloud_filter_.setPositionDataScaled(depth_scale);
  驱动把 SDK 给出的 scale 直接用在点云上。所以

      /camera/depth/points 的 Z 已经是【米】
      同一帧 /camera/depth/image_raw 的像素是【整数】

  两者相除就是 SDK 的权威 scale —— 这是实测，不是推断。

用法（需先以 enable_point_cloud:=true 启动相机）：
    python3 measure_depth_scale.py
"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2


class Probe(Node):
    def __init__(self):
        super().__init__('measure_depth_scale')
        self.depth = None
        self.cloud = None
        self.create_subscription(Image, '/camera/depth/image_raw',
                                 self._on_depth, 5)
        self.create_subscription(PointCloud2, '/camera/depth/points',
                                 self._on_cloud, 5)

    def _on_depth(self, m):
        self.depth = np.frombuffer(m.data, dtype=np.uint16).reshape(
            m.height, m.width)

    def _on_cloud(self, m):
        # 只取 z，避免解析 x/y 的开销
        pts = list(point_cloud2.read_points(m, field_names=('z',),
                                            skip_nans=True))
        if pts:
            self.cloud = np.array([p[0] for p in pts], dtype=np.float64)


def main() -> int:
    rclpy.init()
    n = Probe()

    # 采集若干组，每组用同一时刻的深度图与点云
    ratios = []
    t0 = time.time()
    while time.time() - t0 < 20 and len(ratios) < 8:
        rclpy.spin_once(n, timeout_sec=0.2)
        if n.depth is None or n.cloud is None:
            continue
        raw = n.depth[n.depth > 0]
        z = n.cloud[n.cloud > 0]
        if raw.size < 1000 or z.size < 1000:
            continue
        # 同一场景的静态帧：两个中位数对应同一批表面
        ratio = float(np.median(z) / np.median(raw))
        if 1e-6 < ratio < 1.0:
            ratios.append(ratio)
        time.sleep(0.3)

    if not ratios:
        print('未取到有效样本。确认相机以 enable_point_cloud:=true 启动，'
              '且 /camera/depth/points 有数据。', file=sys.stderr)
        return 1

    arr = np.array(ratios)
    med = float(np.median(arr))
    print(f'样本数      : {len(arr)}')
    print(f'depth_scale : {med:.8f}   (SDK 权威值，散度 '
          f'{(arr.max()-arr.min())/med*100:.3f}%)')
    if abs(med - 0.001) < 0.0005:
        print('→ 与配置里的 0.001 一致 ✅')
    else:
        print(f'→ ⚠️ 与配置里的 0.001 不一致，应改为 {med:.6f}')

    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
