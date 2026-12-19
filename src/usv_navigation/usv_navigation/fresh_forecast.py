"""Forward only fresh, strictly increasing forecast timestamps to Nav2.

In addition to republishing fresh ``PointCloud2`` messages on
``/usv/dynamic_obstacle_cloud_fresh``, this node maintains a time-decaying
world-frame ``OccupancyGrid`` on ``/usv/dynamic_obstacle_map_fresh`` so Nav2's
built-in ``PluginContainerLayer`` + ``StaticLayer`` can consume dynamic
obstacle forecasts without depending on ``spatio_temporal_voxel_layer``.
"""

from array import array
import math
import time
from typing import Dict, Optional, Tuple

import numpy as np
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


Cell = Tuple[int, int]


def _finite_xyz(msg: PointCloud2):
    raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'))
    x = raw['x'].astype(np.float64, copy=False)
    y = raw['y'].astype(np.float64, copy=False)
    z = raw['z'].astype(np.float64, copy=False)
    finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    if finite.all():
        return x, y, z
    return x[finite], y[finite], z[finite]


def _transform_xyz(x, y, z, transform):
    t = transform.transform.translation
    q = transform.transform.rotation
    qx, qy, qz, qw = float(q.x), float(q.y), float(q.z), float(q.w)
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r02 = 2.0 * (qx * qz + qy * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qx * qw)
    r20 = 2.0 * (qx * qz - qy * qw)
    r21 = 2.0 * (qy * qz + qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    wx = float(t.x) + r00 * x + r01 * y + r02 * z
    wy = float(t.y) + r10 * x + r11 * y + r12 * z
    wz = float(t.z) + r20 * x + r21 * y + r22 * z
    return wx, wy, wz


class FreshForecast(Node):
    def __init__(self):
        super().__init__('fresh_forecast')
        self.declare_parameter('input_topic', '/usv/dynamic_obstacle_cloud')
        self.declare_parameter('output_topic', '/usv/dynamic_obstacle_cloud_fresh')
        self.declare_parameter('map_topic', '/usv/dynamic_obstacle_map_fresh')
        self.declare_parameter('world_frame', 'map')
        self.declare_parameter('freshness_s', 0.5)
        self.declare_parameter('decay_s', 1.5)
        self.declare_parameter('map_resolution', 0.5)
        self.declare_parameter('min_obstacle_height', -0.10)
        self.declare_parameter('max_obstacle_height', 4.0)

        self._world_frame = str(self.get_parameter('world_frame').value)
        self._freshness_ns = max(1, int(round(
            float(self.get_parameter('freshness_s').value) * 1_000_000_000)))
        self._decay_s = max(0.1, float(self.get_parameter('decay_s').value))
        self._resolution = max(0.05, float(self.get_parameter('map_resolution').value))
        self._min_z = float(self.get_parameter('min_obstacle_height').value)
        self._max_z = float(self.get_parameter('max_obstacle_height').value)

        self.output = self.create_publisher(
            PointCloud2,
            str(self.get_parameter('output_topic').value),
            qos_profile_sensor_data)
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        self.map_output = self.create_publisher(
            OccupancyGrid,
            str(self.get_parameter('map_topic').value),
            map_qos)
        self.subscription = self.create_subscription(
            PointCloud2,
            str(self.get_parameter('input_topic').value),
            self.receive,
            qos_profile_sensor_data)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.high_water = 0
        self._cells: Dict[Cell, float] = {}
        self._last_bounds: Optional[Tuple[int, int, int, int]] = None
        self.create_timer(0.2, self._expire_tick)

    def _lookup_world_transform(self, source_frame: str, stamp_msg):
        scan_time = Time.from_msg(stamp_msg)
        try:
            return self._tf_buffer.lookup_transform(
                self._world_frame, source_frame, scan_time)
        except TransformException:
            tf = self._tf_buffer.lookup_transform(
                self._world_frame, source_frame, Time())
            tf_time = Time.from_msg(tf.header.stamp).nanoseconds
            if tf_time > 0:
                now_ns = self.get_clock().now().nanoseconds
                if not -100_000_000 <= now_ns - tf_time <= self._freshness_ns:
                    raise TransformException('latest TF is stale for forecast projection')
            return tf

    def _publish_map(self, stamp_msg, bounds: Tuple[int, int, int, int]):
        min_x, min_y, max_x, max_y = bounds
        width = max_x - min_x + 1
        height = max_y - min_y + 1
        if width <= 0 or height <= 0 or width * height > 4_000_000:
            return
        grid = np.full((height, width), -1, dtype=np.int8)
        for ix, iy in self._cells:
            if min_x <= ix <= max_x and min_y <= iy <= max_y:
                grid[iy - min_y, ix - min_x] = 100
        msg = OccupancyGrid()
        msg.header.frame_id = self._world_frame
        msg.header.stamp = msg.info.map_load_time = stamp_msg
        msg.info.resolution = self._resolution
        msg.info.width = width
        msg.info.height = height
        msg.info.origin.position.x = float(min_x) * self._resolution
        msg.info.origin.position.y = float(min_y) * self._resolution
        msg.info.origin.orientation.w = 1.0
        data = array('b')
        data.frombytes(grid.tobytes())
        msg.data = data
        self.map_output.publish(msg)

    def _active_bounds(self) -> Optional[Tuple[int, int, int, int]]:
        if not self._cells:
            return None
        xs = [c[0] for c in self._cells]
        ys = [c[1] for c in self._cells]
        return (min(xs) - 1, min(ys) - 1, max(xs) + 1, max(ys) + 1)

    @staticmethod
    def _union_bounds(
        a: Optional[Tuple[int, int, int, int]],
        b: Optional[Tuple[int, int, int, int]],
    ) -> Optional[Tuple[int, int, int, int]]:
        if a is None:
            return b
        if b is None:
            return a
        return (min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3]))

    def _prune_expired(self, now_mono: float) -> bool:
        expired = [cell for cell, deadline in self._cells.items() if deadline <= now_mono]
        for cell in expired:
            del self._cells[cell]
        return bool(expired)

    def _expire_tick(self):
        now_mono = time.monotonic()
        if not self._prune_expired(now_mono):
            return
        active = self._active_bounds()
        bounds = self._union_bounds(active, self._last_bounds)
        if bounds is not None:
            self._publish_map(self.get_clock().now().to_msg(), bounds)
        self._last_bounds = active

    def receive(self, msg: PointCloud2):
        t = msg.header.stamp
        if t.sec < 0 or not 0 <= t.nanosec < 1_000_000_000:
            return
        stamp = t.sec * 1_000_000_000 + t.nanosec
        now = self.get_clock().now().nanoseconds
        # Never rewrite timestamps or reset the high-water mark implicitly.
        # A backward /clock jump fails closed until the timeline catches up.
        if stamp <= self.high_water or not 0 <= now - stamp <= self._freshness_ns:
            return
        self.high_water = stamp
        self.output.publish(msg)

        now_mono = time.monotonic()
        changed = self._prune_expired(now_mono)
        try:
            x, y, z = _finite_xyz(msg)
            if x.size > 0:
                if msg.header.frame_id and msg.header.frame_id != self._world_frame:
                    tf = self._lookup_world_transform(msg.header.frame_id, msg.header.stamp)
                    x, y, z = _transform_xyz(x, y, z, tf)
                valid_z = (z >= self._min_z) & (z <= self._max_z)
                x = x[valid_z]
                y = y[valid_z]
                if x.size > 0:
                    ix = np.floor(x / self._resolution).astype(np.int64)
                    iy = np.floor(y / self._resolution).astype(np.int64)
                    deadline = now_mono + self._decay_s
                    for cell in zip(ix.tolist(), iy.tolist()):
                        self._cells[cell] = deadline
                    changed = True
        except (TransformException, Exception) as exc:
            self.get_logger().warn(
                f'cannot project dynamic forecast into {self._world_frame}: {exc}',
                throttle_duration_sec=3.0)
            return

        if not changed and not self._cells:
            return
        active = self._active_bounds()
        bounds = self._union_bounds(active, self._last_bounds)
        if bounds is not None:
            self._publish_map(msg.header.stamp, bounds)
        self._last_bounds = active


def main(args=None):
    rclpy.init(args=args)
    node = FreshForecast()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
