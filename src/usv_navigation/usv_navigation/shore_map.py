"""Register a fixed WGS84 exclusion chart in the same ENU frame as the mission."""

from array import array
import json
import math
import time

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .geodesy import lat_lon_to_utm
from .nav_utils import fresh, stamp_ns
from .shore_config import GLOBAL_FRAME, RESOLUTION, SHORE_TOPIC
from .shore_geometry import load_chart
from .shore_route import ShoreRoute


def planar_transform(transform):
    """Extract the UTM to map transform without dropping a non-planar tilt."""
    t, q = transform.translation, transform.rotation
    if (not all(math.isfinite(v) for v in (t.x, t.y, q.x, q.y, q.z, q.w))
            or abs(q.x) > 1e-7 or abs(q.y) > 1e-7 or abs(q.z*q.z + q.w*q.w - 1.) > 1e-6):
        raise ValueError('invalid or tilted UTM transform')
    return t.x, t.y, math.atan2(2. * q.w * q.z, q.w*q.w - q.z*q.z)


def grid_message(x, y, mask, stamp, frame_id=GLOBAL_FRAME, resolution=RESOLUTION):
    """Only mark prohibitions. Unsurveyed cells never declare water clear."""
    msg = OccupancyGrid()
    msg.header.frame_id = frame_id
    msg.header.stamp = msg.info.map_load_time = stamp
    msg.info.resolution = float(resolution)
    msg.info.height, msg.info.width = mask.shape
    msg.info.origin.orientation.w = 1.
    msg.info.origin.position.x, msg.info.origin.position.y = float(x), float(y)
    data = array('b')
    data.frombytes(np.where(mask, np.int8(100), np.int8(-1)).tobytes())
    msg.data = data
    return msg


def check_overlay(grid, x, y, mask, frame_id=GLOBAL_FRAME, resolution=RESOLUTION):
    """Confirm that the visible static cells survived the real costmap composition."""
    info = grid.info
    p, q = info.origin.position, info.origin.orientation
    res = float(resolution)
    if (grid.header.frame_id != frame_id or not math.isclose(info.resolution, res, rel_tol=0., abs_tol=1e-6)
            or not info.width or not info.height or len(grid.data) != info.width * info.height
            or not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w))
            or max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w) - 1.)) > 1e-6):
        raise ValueError('invalid global costmap geometry')
    # StaticLayer samples the mask at master cell centres. Clip the overlap
    # on both grids so cost does not grow with total chart area.
    ix = math.floor((p.x - x) / res + .5)
    iy = math.floor((p.y - y) / res + .5)
    left, right = max(0, -ix), min(info.width, mask.shape[1] - ix)
    bottom, top = max(0, -iy), min(info.height, mask.shape[0] - iy)
    if left >= right or bottom >= top:
        return
    required = mask[bottom+iy:top+iy, left+ix:right+ix]
    actual = np.frombuffer(grid.data, dtype=np.int8).reshape(info.height, info.width)
    if np.any((required != 0) & (actual[bottom:top, left:right] != 100)):
        raise ValueError('global costmap missing static exclusions')


class ShoreMap:
    """Own a session-fixed chart and gate planning on a verified global overlay."""

    def __init__(self, node, tf, path, timeout,
                 global_frame=GLOBAL_FRAME, resolution=RESOLUTION, gps_topic='/gps/fix'):
        self.node, self.tf, self.timeout = node, tf, timeout
        self.global_frame = str(global_frame)
        self.resolution = float(resolution)
        self.chart = load_chart(path)
        self.fix = self.route = self.transform = None
        self.grid_time = -math.inf
        self.grid_stamp_ns = 0
        self.grid_error = 'waiting for global costmap'
        self.fault = ''
        self.reason = 'waiting for GPS and UTM'
        self.occupied = 0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(OccupancyGrid, SHORE_TOPIC, qos)
        self.status = node.create_publisher(String, '/usv/shore_status', qos)
        node.create_subscription(NavSatFix, gps_topic, self.on_fix, qos_profile_sensor_data)
        node.create_timer(0.5, self.refresh)

    def on_fix(self, msg):
        self.fix = msg

    def on_costmap(self, grid):
        """Return true only for a new verified window in this chart session."""
        if self.route is None:
            return False
        # A transient-local sample from before chart publication, a replay,
        # or a queued old grid must never renew an authorization to plan.
        stamp = stamp_ns(grid)
        now = self.node.get_clock().now().nanoseconds
        if (stamp <= self.grid_stamp_ns or grid.header.stamp.nanosec >= 10**9
                or not fresh(grid, now, self.timeout)):
            return False
        self.grid_stamp_ns = stamp
        try:
            check_overlay(grid, self.x, self.y, self.mask,
                          frame_id=self.global_frame, resolution=self.resolution)
        except ValueError as exc:
            self.grid_error = str(exc)
            return False
        self.grid_time = time.monotonic() - max(0, now - stamp) * 1e-9
        self.grid_error = ''
        return True

    def _locate(self):
        fix = self.fix
        if (fix is None or fix.status.status < 0
                or not fresh(fix, self.node.get_clock().now().nanoseconds, 2.5)):
            raise ValueError('waiting for a current GPS fix')
        e, n, zone, northern = lat_lon_to_utm(fix.latitude, fix.longitude)
        if (zone, northern) != (self.chart.zone, self.chart.northern):
            raise ValueError('chart and boat in different UTM zones or hemispheres')
        transform = planar_transform(
            self.tf.lookup_transform(self.global_frame, 'utm', Time()).transform)
        if self.transform is not None:
            if not np.allclose(transform, self.transform, rtol=0., atol=1e-9):
                self.fault = 'UTM transform changed, restart navigation in the verified frame'
            return
        tx, ty, yaw = transform
        try:
            x, y, mask = self.chart.rasterize(tx, ty, yaw, self.resolution)
        except ValueError as exc:
            self.fault = str(exc)
            return
        bx = tx + math.cos(yaw)*e - math.sin(yaw)*n
        by = ty + math.sin(yaw)*e + math.cos(yaw)*n
        dx = max(x - bx, bx - (x + mask.shape[1]*self.resolution), 0.)
        dy = max(y - by, by - (y + mask.shape[0]*self.resolution), 0.)
        if math.hypot(dx, dy) > 5000.:
            self.fault = 'chart extent more than 5 km from boat'
            return
        self.occupied = int(np.count_nonzero(mask))
        if not self.occupied:
            self.fault = 'chart has no occupied cells'
            return
        self.x, self.y, self.mask = x, y, mask
        self.route = ShoreRoute(x, y, self.resolution, mask)
        self.transform = transform
        published = self.node.get_clock().now()
        self.grid_stamp_ns = published.nanoseconds
        self.publisher.publish(grid_message(
            x, y, mask, published.to_msg(),
            frame_id=self.global_frame, resolution=self.resolution))

    def refresh(self):
        if not self.fault:
            try:
                self._locate()
                subscribers = self.node.get_subscriptions_info_by_topic(SHORE_TOPIC)
                if not any(s.node_name == 'global_costmap' for s in subscribers):
                    raise ValueError('waiting for Nav2 global static layer')
                if self.node.count_publishers(SHORE_TOPIC) != 1:
                    raise ValueError('conflicting static map publishers')
                self.reason = ''
            except (TransformException, ValueError) as exc:
                self.reason = str(exc)
        reason = self.problem()
        report = {'state': 'READY' if not reason else 'ERROR' if self.fault else 'WAITING',
                  'reason': reason, 'features': self.chart.feature_count,
                  'occupied': self.occupied}
        self.status.publish(String(data=json.dumps(report)))

    def problem(self):
        if self.fault or self.reason or self.grid_error:
            return self.fault or self.reason or self.grid_error
        if self.route is None or time.monotonic() - self.grid_time > self.timeout:
            return 'waiting for a fresh global costmap with the static chart'
        return ''


class ShoreMapNode(Node):
    """Standalone node publishing /usv/shore_map and verifying global_costmap."""

    def __init__(self):
        super().__init__('shore_map_node')
        chart_path = str(self.declare_parameter('shore_map', '').value)
        if not chart_path:
            raise ValueError('shore_map parameter must be set to a WGS84 GeoJSON file')
        global_frame = str(self.declare_parameter('global_frame', GLOBAL_FRAME).value)
        resolution = float(self.declare_parameter('resolution', RESOLUTION).value)
        gps_topic = str(self.declare_parameter('gps_topic', '/gps/fix').value)
        costmap_topic = str(self.declare_parameter('costmap_topic', '/global_costmap/costmap').value)
        timeout = float(self.declare_parameter('costmap_timeout_s', 3.0).value)

        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._shore = ShoreMap(
            self, self._tf, chart_path, timeout,
            global_frame=global_frame, resolution=resolution, gps_topic=gps_topic)
        costmap_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, costmap_topic, self._shore.on_costmap, costmap_qos)
        self.get_logger().info(
            f'shore_map_node: {chart_path} -> {SHORE_TOPIC} '
            f'(frame={global_frame}, res={resolution:.2f} m)')


def main(args=None):
    rclpy.init(args=args)
    node = ShoreMapNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
