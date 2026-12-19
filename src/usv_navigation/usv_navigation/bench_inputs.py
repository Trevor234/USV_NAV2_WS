"""Synthetic GNSS, heading, FC state and target for an isolated bench run.

Position follows real Point-LIO odometry. It is not an independent GNSS
measurement and cannot validate localization accuracy. All generated inputs
use /bench topics; no MAVROS service or actuator interface is called.
"""

import json
import math
import time

from geographic_msgs.msg import GeoPath, GeoPoseStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64, String

from .geodesy import lat_lon_to_utm, quaternion_to_yaw, utm_to_lat_lon


class BenchInputs(Node):
    """Feed explicitly synthetic inputs only after fresh real LIO arrives."""

    def __init__(self, **kwargs):
        super().__init__('bench_inputs', **kwargs)
        if self.context.get_domain_id() == 0:
            self.destroy_node()
            raise RuntimeError('Bench inputs must run in a separate nonzero ROS domain')
        defaults = {
            'origin_latitude': 30.0,
            'origin_longitude': 123.0,
            'origin_altitude': 0.0,
            'goal_x': 3.0,
            'goal_y': 0.0,
            'goal_enabled': False,
            'source_timeout_s': 1.0,
            'odometry_source_label': 'real Point-LIO, not independent GNSS',
            'odometry_topic': '/aft_mapped_to_init',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self._east, self._north, self._zone, self._northern = lat_lon_to_utm(
            self.get_parameter('origin_latitude').value,
            self.get_parameter('origin_longitude').value)
        self._odom = None
        self._last_odom = 0.0
        self._route_key = None
        self._route = None
        self.fix_pub = self.create_publisher(NavSatFix, '/bench/gps/fix', 10)
        self.heading_pub = self.create_publisher(Float64, '/bench/gps/heading', 10)
        self.state_pub = self.create_publisher(State, '/bench/fcu_state', 10)
        self.status_pub = self.create_publisher(String, '/bench/input_status', 10)
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.route_pub = self.create_publisher(GeoPath, '/bench/target/geopath', latched)
        self.create_subscription(
            Odometry, self.get_parameter('odometry_topic').value, self._on_odom, 10)
        self.create_timer(0.2, self._tick)
        self.get_logger().warning(
            'BENCH ONLY: synthetic GNSS/heading and simulated armed GUIDED state. '
            'Control output must remain on /bench/control/rc_override.')

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if msg.header.frame_id != 'camera_init' or not all(map(math.isfinite, values)):
            return
        if abs(sum(v * v for v in (q.x, q.y, q.z, q.w)) - 1.0) > 0.01:
            return
        self._odom = msg
        self._last_odom = time.monotonic()

    def _make_fix(self, stamp):
        p = self._odom.pose.pose.position
        latitude, longitude = utm_to_lat_lon(
            self._east + p.x, self._north + p.y, self._zone, self._northern)
        msg = NavSatFix()
        msg.header.stamp = stamp
        msg.header.frame_id = 'gps_link'
        msg.status.status = NavSatStatus.STATUS_GBAS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude, msg.longitude = latitude, longitude
        msg.altitude = float(self.get_parameter('origin_altitude').value) + p.z
        msg.position_covariance = [0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0009]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return msg

    def _make_route(self, stamp):
        x = float(self.get_parameter('goal_x').value)
        y = float(self.get_parameter('goal_y').value)
        if not math.isfinite(x) or not math.isfinite(y) or math.hypot(x, y) > 40.0:
            return None
        key = (x, y)
        if key != self._route_key:
            latitude, longitude = utm_to_lat_lon(
                self._east + x, self._north + y, self._zone, self._northern)
            route = GeoPath()
            route.header.stamp = stamp
            route.header.frame_id = 'wgs84'
            point = GeoPoseStamped()
            point.header = route.header
            point.pose.position.latitude = latitude
            point.pose.position.longitude = longitude
            point.pose.position.altitude = float(
                self.get_parameter('origin_altitude').value)
            point.pose.orientation.w = 1.0
            route.poses = [point]
            self._route, self._route_key = route, key
        return self._route

    def _tick(self):
        fresh = (self._odom is not None and time.monotonic() - self._last_odom
                 <= float(self.get_parameter('source_timeout_s').value))
        enabled = bool(self.get_parameter('goal_enabled').value)
        self.status_pub.publish(String(data=json.dumps({
            'synthetic': True, 'source': self.get_parameter('odometry_source_label').value,
            'source_fresh': fresh, 'goal_enabled': enabled,
            'origin': [self.get_parameter('origin_latitude').value,
                       self.get_parameter('origin_longitude').value],
            'goal_camera_init': [self.get_parameter('goal_x').value,
                                 self.get_parameter('goal_y').value],
        })))
        if not fresh:
            return
        stamp = self.get_clock().now().to_msg()
        self.fix_pub.publish(self._make_fix(stamp))
        yaw = quaternion_to_yaw(self._odom.pose.pose.orientation)
        self.heading_pub.publish(Float64(data=yaw))
        state = State()
        state.header.stamp = stamp
        state.connected, state.armed, state.guided = True, True, True
        state.mode, state.system_status = 'GUIDED', 4
        self.state_pub.publish(state)
        if enabled:
            route = self._make_route(stamp)
            if route is not None:
                self.route_pub.publish(route)


def main(args=None):
    rclpy.init(args=args)
    node = BenchInputs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
