"""Send validated path updates to FollowPath and gate the checked body velocity."""

import json
import math
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import Empty, String

from .nav_utils import stamp_ns, unit_quaternion, valid_attitude
from .lio_tracking import TrackingHealth


class RollingMppi(Node):
    """One command gate between the collision monitor and the GUIDED bridge."""

    def __init__(self):
        super().__init__('rolling_mppi')
        # Only LIO-based localization needs the map's tracking heartbeat. The
        # FCU supplies pose and attitude independently of the mapping process.
        require_lio = self.declare_parameter('require_lio_tracking', True).value
        self.global_frame = str(self.declare_parameter('global_frame', 'map').value)
        odom_topic = str(self.declare_parameter('odom_topic', '/odometry/filtered').value)
        self.tracking = TrackingHealth() if require_lio else None
        self.tracking_recovered_ns = 0
        self.client = ActionClient(self, FollowPath, '/usv/rolling/follow_path')
        self.output = self.create_publisher(TwistStamped, '/usv/rolling/velocity', 1)
        self.execution = self.create_publisher(
            String, '/usv/plan_execution',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.active_plan_ns = 0
        self.feedback_seen = False
        self.cloud_time = -math.inf
        self.create_subscription(PointCloud2, '/usv/raw_obstacle_cloud',
                                 self.cloud, qos_profile_sensor_data)
        self.create_subscription(Imu, '/mavros/imu/data', self.imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, odom_topic, self.odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/perception/scan', self.scan, qos_profile_sensor_data)
        if self.tracking is not None:
            self.create_subscription(
                DiagnosticArray, '/point_lio/tracking_status', self.receive_tracking,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Path, '/path/reference', self.plan, 5)
        self.create_subscription(Empty, '/cancel_navigation', lambda _: self.stop(), 1)
        self.create_subscription(TwistStamped, '/usv/rolling/checked', self.velocity, 1)
        self.active_goal = None
        self.unfinished_goals = {}
        self.pending = False
        self.queued_plan = None
        self.latest_plan_ns = 0
        self.resume_feedback_ns = 0
        self.epoch = 0
        self.path_time = self.last_command = 0.0
        self.scan_time = -math.inf
        self.odom_time = self.attitude_time = -math.inf
        self.last_mission = None
        self.mission_stamp_ns = 0
        self.mission_identity = None
        self.speed_cap = 0.8
        if self.declare_parameter('json_missions', False).value:
            from usv_mission_adapter.msg import MissionStatus
            self.last_mission = -math.inf
            self.create_subscription(MissionStatus, '/usv/mission/status', self.mission, 1)
        self.create_timer(0.05, self.check)

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def fresh(self, msg, timeout):
        stamp = msg.header.stamp
        age = (self.now_ns() - stamp.sec * 10**9 - stamp.nanosec) * 1e-9
        return -0.1 <= age <= timeout

    def sample_time(self, msg):
        """Compare deadlines on the steady clock, accounting for transport latency."""
        return time.monotonic() - max(0, self.now_ns() - stamp_ns(msg)) * 1e-9

    def imu(self, msg):
        if not valid_attitude(msg) or not self.fresh(msg, 0.5):
            self.attitude_time = -math.inf
            return
        self.attitude_time = self.sample_time(msg)

    def odometry(self, msg):
        frame = getattr(self, 'global_frame', 'map')
        if (msg.header.frame_id in (frame, 'odom') and msg.child_frame_id == 'base_link'
                and self.fresh(msg, 0.5)):
            self.odom_time = self.sample_time(msg)

    def scan(self, msg):
        if msg.header.frame_id == 'base_stabilized' and msg.ranges and self.fresh(msg, 0.6):
            self.scan_time = self.sample_time(msg)

    def cloud(self, msg):
        # A scan for the independent collision monitor does not establish that
        # the costmap input is current. Empty filtered clouds are valid.
        if msg.header.frame_id in ('base_stabilized', 'base_link') and self.fresh(msg, 0.6):
            self.cloud_time = self.sample_time(msg)

    def receive_tracking(self, msg):
        if self.tracking is None:
            return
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
        stamp = stamp_ns(msg)
        fresh = stamp > 0 and self.fresh(msg, 2.0)
        # Pause/cancel status can precede the planner's empty path on another topic.
        moving = msg.state in ('NAVIGATING', 'ORBITING', 'HOLD_RETURNING', 'RETURNING')
        if (not moving or msg.estop_active or not fresh
                or not math.isfinite(speed) or speed <= 0.0):
            self.mission_stamp_ns = max(self.mission_stamp_ns, stamp if fresh else self.now_ns())
            self.last_mission = -math.inf
            self.stop()
            return
        # A stop wins ties. Replayed heartbeats cannot resume motion or extend
        # the lifetime of a mission that has stopped reporting its status.
        if stamp <= self.mission_stamp_ns:
            return
        now = time.monotonic()
        identity = (msg.mission_id, msg.revision)
        if (identity != self.mission_identity or self.last_mission is None
                or now - self.last_mission > 2.0):
            if self.pending or self.unfinished_goals:
                self.stop()
            # Reject plans produced during a pause, even if they arrive only
            # after the resume signal. Ordinary heartbeats keep the path.
            self.latest_plan_ns = max(self.latest_plan_ns, stamp)
        self.mission_identity = identity
        self.mission_stamp_ns = stamp
        self.last_mission = now - max(0, self.now_ns() - stamp) * 1e-9
        self.speed_cap = min(speed, 0.6 if msg.nav_profile == 'cautious' else 0.8)

    def valid(self):
        now = time.monotonic()
        return (now - self.path_time <= 3.0 and now - self.scan_time <= 0.6
                and now - self.cloud_time <= 0.6
                and now - self.odom_time <= 0.5 and now - self.attitude_time <= 0.5
                and (self.last_mission is None or now - self.last_mission <= 2.0)
                and (self.tracking is None or not self.tracking.reason(now)))

    def plan(self, msg):
        stamp = stamp_ns(msg)
        if stamp <= 0 or msg.header.stamp.nanosec >= 10**9:
            self.stop()
            return
        if not msg.poses:
            # A planner clear and its replacement can both be waiting in DDS.
            # Order them by source time, with the clear winning a tie.
            if stamp < self.latest_plan_ns:
                return
            if stamp > self.now_ns() + 100_000_000:
                self.stop()
            else:
                self.stop(cancel_ns=stamp)
            return
        if stamp <= self.tracking_recovered_ns or stamp <= self.latest_plan_ns:
            return
        frame = getattr(self, 'global_frame', 'map')
        if (msg.header.frame_id != frame or not self.fresh(msg, 3.0)
                or not self.valid_poses(msg)):
            self.stop()
            return
        self.latest_plan_ns = stamp
        if self.pending:
            # Keep only the newest update. Never renew the active plan's lifetime
            # while the controller has yet to acknowledge a replacement.
            self.queued_plan = msg
            return
        self.submit(msg)

    @staticmethod
    def valid_poses(msg):
        """Check the controller boundary even for paths supplied outside the bridge."""
        if len(msg.poses) < 2:
            return False
        start = msg.poses[0].pose.position
        moved = False
        for pose in msg.poses:
            p = pose.pose.position
            if (pose.header.frame_id not in ('', msg.header.frame_id)
                    or not all(math.isfinite(v) for v in (p.x, p.y, p.z))
                    or not unit_quaternion(pose.pose.orientation)):
                return False
            moved |= math.hypot(p.x - start.x, p.y - start.y) >= 1e-6
        return moved

    def submit(self, msg):
        planned_at = self.sample_time(msg)
        if self.active_goal is None:
            self.path_time = planned_at
        if not self.valid() or not self.fresh(msg, 3.0) or not self.client.server_is_ready():
            self.stop()
            return
        epoch = self.epoch
        self.pending = True
        goal = FollowPath.Goal(path=msg, controller_id='FollowPath',
                               goal_checker_id='general_goal_checker',
                               progress_checker_id='progress_checker')
        try:
            future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
            future.add_done_callback(lambda f: self.accepted(f, epoch, planned_at, stamp_ns(msg)))
        except Exception as exc:
            self.stop()
            self.get_logger().error(f'FollowPath send failed: {exc}')

    def accepted(self, future, epoch, planned_at, plan_ns):
        try:
            handle = future.result()
        except Exception as exc:
            if epoch == self.epoch:
                self.stop()
                self.get_logger().error(f'FollowPath response failed: {exc}')
            return
        if epoch != self.epoch:
            if handle is not None and handle.accepted:
                self.cancel(handle)
            return
        self.pending = False
        if handle is None or not handle.accepted or not self.valid():
            self.stop()
            if handle is not None and handle.accepted:
                self.cancel(handle)
            return
        # Nav2 handles preemption. Keep outstanding handles so an explicit stop
        # also covers a replan accepted before the server switches paths.
        self.unfinished_goals[id(handle)] = handle
        self.active_goal = handle
        self.active_plan_ns = plan_ns
        self.feedback_seen = False
        self.report('ACCEPTED')
        self.path_time = planned_at
        try:
            handle.get_result_async().add_done_callback(lambda f: self.finished(f, handle))
        except Exception as exc:
            self.stop()
            self.get_logger().error(f'FollowPath result request failed: {exc}')
            return
        if self.queued_plan is not None:
            latest, self.queued_plan = self.queued_plan, None
            self.submit(latest)

    def finished(self, future, handle):
        try:
            result = future.result()
            if self.active_goal is handle:
                self.report('RESULT', status=result.status)
        except Exception as exc:
            if self.active_goal is handle:
                self.stop()
                self.get_logger().error(f'FollowPath result failed: {exc}')
        self.unfinished_goals.pop(id(handle), None)
        if self.active_goal is handle:
            self.active_goal = None
            self.zero()

    def report(self, state, **extra):
        """Correlate Nav2's response to the plan without assuming vessel motion."""
        self.execution.publish(String(data=json.dumps({
            'state': state, 'plan_stamp_ns': self.active_plan_ns,
            'stamp_ns': self.now_ns(), **extra})))

    def on_feedback(self, msg):
        # Nav2 can acknowledge a new goal while the old controller cycle is
        # still running. Only feedback for the current UUID confirms the switch.
        if self.active_goal is None or msg.goal_id != self.active_goal.goal_id:
            return
        if self.resume_feedback_ns is None:
            self.resume_feedback_ns = self.now_ns()
        if not self.feedback_seen:
            self.feedback_seen = True
            self.report('TRACKING')

    def velocity(self, msg):
        linear, angular = msg.twist.linear, msg.twist.angular
        # A delayed command may still be fresh after a cancel and a new goal.
        accepted_at = getattr(self.active_goal, 'stamp', None)
        if (self.active_goal is None or not self.valid() or not self.fresh(msg, 0.35) or
                (accepted_at is not None and (
                    self.resume_feedback_ns is None or stamp_ns(msg) <= self.resume_feedback_ns
                    or stamp_ns(msg) < accepted_at.sec * 10**9 + accepted_at.nanosec)) or
                msg.header.frame_id != 'base_link' or not all(math.isfinite(v) for v in (
                    linear.x, linear.y, linear.z, angular.x, angular.y, angular.z))):
            self.zero()
            return
        out = TwistStamped(header=msg.header)
        out.twist.linear.x = max(0.0, min(linear.x, self.speed_cap))
        out.twist.angular.z = max(-0.45, min(angular.z, 0.45))
        self.last_command = time.monotonic()
        self.output.publish(out)

    def zero(self):
        out = TwistStamped()
        out.header.frame_id = 'base_link'
        out.header.stamp = self.get_clock().now().to_msg()
        self.output.publish(out)

    def stop(self, *, cancel_ns=None):
        self.epoch += 1
        # Only a stamped planner clear supplies an event time. Explicit
        # cancels and safety faults revoke all plans already in flight.
        boundary = self.now_ns() if cancel_ns is None else cancel_ns
        self.latest_plan_ns = max(self.latest_plan_ns, boundary)
        if self.pending or self.unfinished_goals:
            # Gate the next activation, not every rolling update of the same mission.
            self.resume_feedback_ns = None
        self.pending = False
        self.queued_plan = None
        self.path_time = 0.0
        handles, self.unfinished_goals = self.unfinished_goals, {}
        self.active_goal = None
        self.zero()
        if handles:
            self.report('STOP_REQUESTED')
        for handle in handles.values():
            self.cancel(handle)

    def cancel(self, handle):
        try:
            handle.cancel_goal_async()
        except Exception as exc:
            self.get_logger().error(f'FollowPath cancel failed: {exc}')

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
