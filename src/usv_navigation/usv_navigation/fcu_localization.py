"""Expose separate full mapping and planar navigation poses from one FCU."""

import copy
import math

from geometry_msgs.msg import TransformStamped
from mavros_msgs.msg import GPSRAW, State
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from tf2_ros import TransformBroadcaster

from .heading_to_imu import _quaternion_from_rpy, _rpy_from_quaternion


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def fresh(msg, now_ns, limit_s):
    stamp = stamp_ns(msg)
    return stamp > 0 and -0.1 <= (now_ns - stamp) * 1e-9 <= limit_s


def unit_quaternion(q):
    return 0.99 <= q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w <= 1.01


def valid_attitude(msg):
    rate = msg.angular_velocity
    return (msg.header.frame_id == 'base_link' and unit_quaternion(msg.orientation)
            and msg.orientation_covariance[0] >= 0 and msg.angular_velocity_covariance[0] >= 0
            and all(math.isfinite(v) for v in (rate.x, rate.y, rate.z)))


def hull_rotation(q):
    """Actual deck axes in the level, bow-aligned base_link. Yaw belongs to odometry."""
    roll, pitch = _rpy_from_quaternion(q)
    return _quaternion_from_rpy(roll, pitch, 0.0)


def valid_fix(msg):
    return (msg.header.frame_id == 'base_link' and msg.status.status >= 0
            and math.isfinite(msg.altitude) and -90 <= msg.latitude <= 90
            and -180 <= msg.longitude <= 180
            and all(math.isfinite(v) for v in msg.position_covariance))


def planar_odometry(msg):
    """MAVROS already supplies ENU position, FLU twist and the bow attitude."""
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    v, w = msg.twist.twist.linear, msg.twist.twist.angular
    if (msg.header.frame_id != 'map' or msg.child_frame_id != 'base_link'
            or not unit_quaternion(q) or not all(math.isfinite(x) for x in (
                p.x, p.y, p.z, v.x, v.y, v.z, w.x, w.y, w.z,
                *msg.pose.covariance, *msg.twist.covariance))):
        return None
    # camera_init retains the existing planner API. Its origin and axes are
    # exactly the FCU map's. LIO now has a separate, disconnected lio_init.
    out = copy.deepcopy(msg)
    out.header.frame_id = 'camera_init'
    out.pose.pose.position.z = 0.0
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z)
    rotation = out.pose.pose.orientation
    rotation.x = rotation.y = 0.0
    rotation.z, rotation.w = math.sin(yaw/2), math.cos(yaw/2)
    out.twist.twist.linear.z = 0.0
    out.twist.twist.angular.x = out.twist.twist.angular.y = 0.0
    return out


class FcuLocalization(Node):
    """Keep FCU stamps intact. A stopped or invalid input cannot refresh odometry."""

    def __init__(self):
        super().__init__('fcu_localization')
        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 5)
        self.mapping_pub = self.create_publisher(Odometry, '/odometry/fcu_3d', 10)
        self.connected_until = self.mapping_stamp = 0
        self.fix_pub = self.create_publisher(NavSatFix, '/gps/fix', 5)
        self.last_odom = self.published_fix = 0
        self.imu = self.fix = None
        self.rtk_until = 0
        for kind, topic, callback in [
                (State, '/mavros/state', self.on_state),
                (GPSRAW, '/mavros/gpsstatus/gps1/raw', self.on_raw),
                (Imu, '/mavros/imu/data', self.on_imu),
                (NavSatFix, '/mavros/global_position/global', self.on_fix),
                (Odometry, '/mavros/local_position/odom', self.on_odom)]:
            self.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def on_state(self, msg):
        now = self.get_clock().now().nanoseconds
        self.connected_until = now + 3_000_000_000 if msg.connected else 0

    def on_raw(self, msg):
        # GPSRAW may carry GNSS time instead of boot time. Use receipt time
        # for the quality gate, like the supervisor. Never use its antenna
        # coordinates as a second boat-centre fix.
        good = msg.fix_type == 6 and 0 < msg.yaw <= 36000
        self.rtk_until = self.get_clock().now().nanoseconds + 2_500_000_000 if good else 0
        if not good:
            self.fix = None

    def on_imu(self, msg):
        if not valid_attitude(msg) or not fresh(msg, self.get_clock().now().nanoseconds, 0.5):
            self.imu = None
            return
        if self.imu is not None and stamp_ns(msg) <= stamp_ns(self.imu):
            return
        self.imu = msg
        # Keep the IMU timestamp. TF interpolates this tilt independently of the
        # slower camera_init -> base_link horizontal position and heading.
        tilt = TransformStamped(header=msg.header, child_frame_id='base_hull')
        tilt.transform.rotation = hull_rotation(msg.orientation)
        self.tf.sendTransform(tilt)

    def on_fix(self, msg):
        now = self.get_clock().now().nanoseconds
        if now >= self.rtk_until or not valid_fix(msg) or not fresh(msg, now, 2.5):
            self.fix = None
            return
        if stamp_ns(msg) > self.published_fix and (
                self.fix is None or stamp_ns(msg) > stamp_ns(self.fix)):
            self.fix = msg

    def on_odom(self, msg):
        now = self.get_clock().now().nanoseconds
        if self.imu is None or not fresh(self.imu, now, 0.5) or not fresh(msg, now, 0.5):
            return
        out = planar_odometry(msg)
        if out is None:
            self.get_logger().warning('Invalid FCU odometry, expected map -> base_link',
                                      throttle_duration_sec=3.0)
            return
        # MAVROS supplies the complete ENU pose. Preserve XYZ and orientation
        # for mapping, with no independent GPS correction or duplicate TF.
        if now < self.connected_until and stamp_ns(msg) > self.mapping_stamp:
            full = copy.deepcopy(msg)
            full.header.frame_id = 'camera_init'
            full.child_frame_id = 'mapping_hull'
            self.mapping_pub.publish(full)
            self.mapping_stamp = stamp_ns(msg)
        # Navigation retains its original RTK, heading and geodesy gates.
        if (now >= self.rtk_until or self.fix is None or not fresh(self.fix, now, 2.5)
                or stamp_ns(msg) <= self.last_odom):
            return
        self.last_odom = stamp_ns(msg)
        tf = TransformStamped(header=out.header, child_frame_id=out.child_frame_id)
        tf.transform.translation.x = out.pose.pose.position.x
        tf.transform.translation.y = out.pose.pose.position.y
        tf.transform.rotation = out.pose.pose.orientation
        self.tf.sendTransform(tf)
        self.odom_pub.publish(out)
        if stamp_ns(self.fix) > self.published_fix:
            self.fix_pub.publish(self.fix)
            self.published_fix = stamp_ns(self.fix)


def main(args=None):
    rclpy.init(args=args)
    node = FcuLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
