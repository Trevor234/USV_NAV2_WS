"""Send validated path updates to FollowPath and gate the checked body velocity."""

import copy
import math
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Empty
from tf2_ros import TransformBroadcaster

from .heading_to_imu import _quaternion_from_rpy, _rpy_from_quaternion
from .lio_tracking import TrackingHealth


def level_rotation(q):
    """Remove boat tilt after accounting for the real IMU mounting rotation."""
    roll, pitch = _rpy_from_quaternion(q)
    tilt = _quaternion_from_rpy(roll, pitch, 0.0)
    tilt.x, tilt.y, tilt.z = -tilt.x, -tilt.y, -tilt.z
    return tilt


class RollingMppi(Node):
    """One command gate between the collision monitor and the GUIDED bridge."""

    def __init__(self):
        super().__init__('rolling_mppi')
        self.tf = TransformBroadcaster(self)
        self.tracking = TrackingHealth()
        self.tracking_recovered_ns = 0
        self.client = ActionClient(self, FollowPath, '/usv/rolling/follow_path')
        self.output = self.create_publisher(TwistStamped, '/usv/rolling/velocity', 1)
        self.create_subscription(Imu, '/gps/heading_imu', self.imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/perception/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, '/point_lio/tracking_status',
                                 self.receive_tracking,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Path, '/path/reference', self.plan, 1)
        self.create_subscription(Empty, '/cancel_navigation', lambda _: self.stop(), 1)
        self.create_subscription(TwistStamped, '/usv/rolling/checked', self.velocity, 1)
        self.active_goal = None
        self.pending = False
        self.epoch = 0
        self.path_time = self.scan_time = self.last_command = 0.0
        self.last_mission = None
        self.speed_cap = 0.8
        if self.declare_parameter('json_missions', False).value:
            from usv_mission_adapter.msg import MissionStatus
            self.last_mission = 0.0
            self.create_subscription(MissionStatus, '/usv/mission/status', self.mission, 1)
        self.create_timer(0.05, self.check)

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def fresh(self, msg, timeout):
        stamp = msg.header.stamp
        age = (self.now_ns() - stamp.sec * 10**9 - stamp.nanosec) * 1e-9
        return -0.1 <= age <= timeout

    def imu(self, msg):
        q = msg.orientation
        if (msg.header.frame_id != 'base_link' or not self.fresh(msg, 0.5) or
                not 0.99 < q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1.01):
            return
        t = TransformStamped(header=msg.header, child_frame_id='base_stabilized')
        t.transform.rotation = level_rotation(q)
        self.tf.sendTransform(t)

    def scan(self, msg):
        if msg.header.frame_id == 'base_stabilized' and msg.ranges and self.fresh(msg, 0.6):
            self.scan_time = time.monotonic()

    def receive_tracking(self, msg):
        now = time.monotonic()
        was_blocked = bool(self.tracking.reason(now))
        stamp = self.now_ns()
        self.tracking.receive(msg, stamp, now)
        blocked = bool(self.tracking.reason(now))
        if was_blocked and not blocked:
            self.tracking_recovered_ns = stamp
        if self.path_time and (was_blocked or blocked):
            self.stop()

    def mission(self, msg):
        speed = msg.speed_limit_mps if msg.speed_limit_active else 0.8
        if msg.estop_active or not math.isfinite(speed) or speed <= 0.0:
            self.last_mission = 0.0
            self.stop()
            return
        self.last_mission = time.monotonic()
        self.speed_cap = min(speed, 0.6 if msg.nav_profile == 'cautious' else 0.8)

    def valid(self):
        now = time.monotonic()
        return (now - self.path_time <= 3.0 and now - self.scan_time <= 0.6
                and (self.last_mission is None or now - self.last_mission <= 2.0)
                and not self.tracking.reason(now))

    def plan(self, msg):
        stamp = msg.header.stamp
        if msg.poses and stamp.sec * 10**9 + stamp.nanosec <= self.tracking_recovered_ns:
            return
        if len(msg.poses) < 2 or msg.header.frame_id != 'camera_init' or not self.fresh(msg, 3.0):
            self.stop()
            return
        if self.pending:
            return
        self.path_time = time.monotonic()
        if not self.valid() or not self.client.server_is_ready():
            self.stop()
            return
        epoch = self.epoch
        self.pending = True
        goal = FollowPath.Goal(path=msg, controller_id='FollowPath',
                               goal_checker_id='general_goal_checker',
                               progress_checker_id='progress_checker')
        self.client.send_goal_async(goal).add_done_callback(lambda f: self.accepted(f, epoch))

    def accepted(self, future, epoch):
        self.pending = False
        handle = future.result()
        if epoch != self.epoch:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted or not self.valid():
            if handle.accepted:
                handle.cancel_goal_async()
            self.stop()
            return
        self.active_goal = handle
        handle.get_result_async().add_done_callback(lambda _: self.finished(handle))

    def finished(self, handle):
        if self.active_goal is handle:
            self.active_goal = None
            self.zero()

    def velocity(self, msg):
        u, r = msg.twist.linear.x, msg.twist.angular.z
        if (self.active_goal is None or not self.valid() or not self.fresh(msg, 0.35) or
                msg.header.frame_id != 'base_link' or not math.isfinite(u) or not math.isfinite(r)):
            self.zero()
            return
        out = copy.deepcopy(msg)
        out.twist.linear.x = max(0.0, min(u, self.speed_cap))
        out.twist.angular.z = max(-0.45, min(r, 0.45))
        self.last_command = time.monotonic()
        self.output.publish(out)

    def zero(self):
        out = TwistStamped()
        out.header.frame_id = 'base_link'
        out.header.stamp = self.get_clock().now().to_msg()
        self.output.publish(out)

    def stop(self):
        self.epoch += 1
        self.path_time = 0.0
        if self.active_goal is not None:
            self.active_goal.cancel_goal_async()
            self.active_goal = None
        self.zero()

    def check(self):
        if self.path_time and not self.valid():
            self.stop()
        elif self.active_goal is None or time.monotonic() - self.last_command > 0.3:
            self.zero()


def main(args=None):
    rclpy.init(args=args)
    node = RollingMppi()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
