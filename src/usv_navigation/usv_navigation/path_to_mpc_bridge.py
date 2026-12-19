"""Forward validated Nav2 paths to MPPI or pair them with profiles for MPC.

Nav2 and MPC share /odometry/filtered in camera_init, so coordinates are
preserved. The controller's external-planner mode checks the frame and requires
one [v, kappa, r, t] quadruple per pose, with matching stamp_sec:/stamp_nanosec:
metadata. Profiles include signed reverse speeds, cusp stops and final braking.
Invalid, cancelled or expired plans clear both reference topics.
"""

import math
import time

from nav_msgs.msg import Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
import tf2_geometry_msgs  # noqa: F401  (registers the PoseStamped transform)

from .nav_utils import stamp_ns


def _yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _valid_cloud_layout(msg):
    """Allow clear water but never refresh the gate with a truncated XYZ cloud."""
    if not msg.width:
        return not msg.data
    if (not msg.height or msg.row_step < msg.width * msg.point_step or
            len(msg.data) != msg.height * msg.row_step):
        return False
    fields = {f.name: f for f in msg.fields}
    return all(axis in fields and fields[axis].datatype == PointField.FLOAT32 and
               fields[axis].count == 1 and fields[axis].offset + 4 <= msg.point_step
               for axis in 'xyz')


class PathToMpcBridge(Node):
    """Republish Nav2's plan as MPC's reference path, with a speed profile."""

    def __init__(self):
        super().__init__('path_to_mpc_bridge')

        self.declare_parameter('input_topic', '/plan')
        self.declare_parameter('output_topic', '/path/reference')
        self.declare_parameter('profile_topic', '/path/reference_profile')
        # Only used to sanity-check that the incoming path is in the frame both
        # MPC and the EKF work in.  A mismatch is almost always a
        # misconfiguration, and the failure it causes (the boat steering off
        # toward a coordinate that means something else) is silent otherwise.
        self.declare_parameter('expected_frame', 'map')
        self.declare_parameter('strict_frame_check', True)
        self.declare_parameter('publish_profile', True)
        self.declare_parameter('cruise_speed_mps', 1.0)
        self.declare_parameter('max_lateral_accel_mps2', 1.0)
        self.declare_parameter('max_accel_mps2', 0.5)
        self.declare_parameter('max_decel_mps2', 0.5)
        self.declare_parameter('min_speed_mps', 0.1)
        self.declare_parameter('end_speed_mps', 0.0)
        self.declare_parameter('plan_timeout_s', 3.0)

        self._expected_frame = str(
            self.get_parameter('expected_frame').value)
        self._strict_frame = bool(
            self.get_parameter('strict_frame_check').value)
        self._profile_enabled = bool(
            self.get_parameter('publish_profile').value)
        self._cruise = float(self.get_parameter('cruise_speed_mps').value)
        self._max_cruise = self._cruise
        self._mission_time = None
        if self.declare_parameter('json_missions', False).value:
            from usv_mission_adapter.msg import MissionStatus
            self._mission_time = 0.0
            self.create_subscription(MissionStatus, '/usv/mission/status',
                                     self._mission_status, 1)
        self._a_lat = max(1e-3, float(
            self.get_parameter('max_lateral_accel_mps2').value))
        self._a_acc = max(1e-3, float(
            self.get_parameter('max_accel_mps2').value))
        self._a_dec = max(1e-3, float(
            self.get_parameter('max_decel_mps2').value))
        self._v_min = max(0.0, float(
            self.get_parameter('min_speed_mps').value))
        self._v_end = max(0.0, float(self.get_parameter('end_speed_mps').value))
        self._plan_timeout = max(0.1, float(self.get_parameter('plan_timeout_s').value))

        # Keep a clear followed immediately by a replacement in publisher history.
        # The MPPI receiver also rejects stale and superseded timestamps.
        self._path_pub = self.create_publisher(
            Path, str(self.get_parameter('output_topic').value), 5)
        self._profile_pub = (
            self.create_publisher(
                Float64MultiArray,
                str(self.get_parameter('profile_topic').value), 1)
            if self._profile_enabled else None)

        self.create_subscription(
            Path, str(self.get_parameter('input_topic').value),
            self._on_path, 10)

        # Cached so a cleared plan (cancel) is forwarded as a clear.
        self._last_path: Path = None
        self._last_plan_time = 0.0
        self._cloud_time = None
        self._cloud_stamp_ns = 0
        self._plan_floor_ns = 0
        if self.declare_parameter('require_obstacle_cloud', False).value:
            self._cloud_time = -math.inf
            self.create_subscription(PointCloud2, '/usv/raw_obstacle_cloud',
                                     self._obstacles, qos_profile_sensor_data)
        self.create_timer(0.1, self._watchdog)

        self.get_logger().info(
            f'{self.get_parameter("input_topic").value} -> '
            f'{self.get_parameter("output_topic").value}'
            + (f' (+ {self.get_parameter("profile_topic").value})'
               if self._profile_enabled else ' (profile disabled)')
            + f', expected frame={self._expected_frame}')

    # -- helpers ---------------------------------------------------------
    @staticmethod
    def _arc_lengths(poses):
        """Cumulative arc length at each pose, starting at 0."""
        lengths = [0.0]
        for previous, current in zip(poses, poses[1:]):
            p, c = previous.pose.position, current.pose.position
            lengths.append(lengths[-1] + math.hypot(c.x - p.x, c.y - p.y))
        return lengths

    @staticmethod
    def _curvature(poses, arc):
        """Discrete curvature via the three-point circumcircle.

        Signed, using the standard cross-product form: positive means turning
        left (counter-clockwise) in the ENU-style frame Point-LIO and the EKF
        both use.  Endpoints copy their single neighbour so the array length
        matches the path exactly -- MPC requires M == len(path).
        """
        n = len(poses)
        if n < 3:
            return [0.0] * n
        kappa = [0.0] * n
        for i in range(1, n - 1):
            ax, ay = poses[i - 1].pose.position.x, poses[i - 1].pose.position.y
            bx, by = poses[i].pose.position.x, poses[i].pose.position.y
            cx, cy = poses[i + 1].pose.position.x, poses[i + 1].pose.position.y
            ab = math.hypot(bx - ax, by - ay)
            bc = math.hypot(cx - bx, cy - by)
            ca = math.hypot(ax - cx, ay - cy)
            area2 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
            denom = ab * bc * ca
            kappa[i] = (2.0 * area2 / denom) if denom > 1e-9 else 0.0
        kappa[0] = kappa[1]
        kappa[-1] = kappa[-2]
        return kappa

    def _speed_profile(self, arc, kappa, directions=None):
        """Curvature limit, then forward/backward acceleration passes.

        This is the standard arc-length TOPP approximation: cap the speed by
        lateral acceleration in corners, then clamp the profile by how fast the
        hull can actually accelerate into and brake out of them.  Skipping the
        backward pass is what makes a naive profile overshoot the final
        waypoint -- the boat simply cannot shed the speed in time.
        """
        n = len(arc)
        speeds = []
        for i in range(n):
            # v <= sqrt(a_lat / |kappa|); straight sections get the cruise cap.
            if abs(kappa[i]) > 1e-6:
                v_curve = math.sqrt(self._a_lat / abs(kappa[i]))
            else:
                v_curve = self._cruise
            speeds.append(min(self._cruise, v_curve))

        if directions is not None:
            # Reeds-Shepp paths can change gear. Stop at each cusp before
            # accelerating in the opposite direction.
            for i in range(1, n):
                if directions[i] != directions[i - 1]:
                    speeds[i] = 0.0

        # Forward pass: cannot speed up faster than a_acc allows.
        for i in range(1, n):
            ds = arc[i] - arc[i - 1]
            if ds > 1e-9:
                reachable = math.sqrt(
                    max(0.0, speeds[i - 1] ** 2 + 2.0 * self._a_acc * ds))
                speeds[i] = min(speeds[i], reachable)

        # Backward pass: must be able to brake to the required end speed.
        speeds[-1] = min(speeds[-1], self._v_end)
        for i in range(n - 2, -1, -1):
            ds = arc[i + 1] - arc[i]
            if ds > 1e-9:
                reachable = math.sqrt(
                    max(0.0, speeds[i + 1] ** 2 + 2.0 * self._a_dec * ds))
                speeds[i] = min(speeds[i], reachable)

        # A minimum speed must never override braking or cornering limits.
        return speeds

    @staticmethod
    def _profile_message(path: Path, arc, kappa, speeds):
        msg = Float64MultiArray()
        data = []
        elapsed = 0.0
        for i in range(len(arc)):
            if i > 0:
                ds = arc[i] - arc[i - 1]
                if ds > 1e-9:
                    # Trapezoidal integration over arc length: MPC only uses
                    # this for time-based resampling, so it needs to be
                    # monotonic and dimensionally sane rather than a full
                    # forward-backward TOPP solution.
                    v_mean = 0.5 * (abs(speeds[i]) + abs(speeds[i - 1]))
                    elapsed += ds / max(v_mean, 1e-3)
            v = speeds[i]
            # [v, kappa, r, t]; r = v * kappa is the yaw-rate feed-forward.
            data.extend([v, kappa[i], v * kappa[i], elapsed])
        msg.data = data
        msg.layout.dim = [
            MultiArrayDimension(
                label=f'stamp_sec:{path.header.stamp.sec}', size=0, stride=0),
            MultiArrayDimension(
                label=f'stamp_nanosec:{path.header.stamp.nanosec}',
                size=0, stride=0),
        ]
        return msg

    # -- callback --------------------------------------------------------
    def _clear(self, source_stamp=None):
        msg = Path()
        msg.header.frame_id = self._expected_frame
        msg.header.stamp = (self.get_clock().now().to_msg() if source_stamp is None
                            else source_stamp)
        self._last_path = msg
        self._path_pub.publish(msg)
        if self._profile_pub is not None:
            self._profile_pub.publish(Float64MultiArray())

    def _mission_status(self, msg):
        speed = msg.speed_limit_mps if msg.speed_limit_active else self._max_cruise
        if msg.estop_active or not math.isfinite(speed) or speed <= 0:
            self._mission_time = 0.0
            if self._last_path is not None and self._last_path.poses:
                self._clear()
            return
        self._mission_time = time.monotonic()
        self._cruise = min(self._max_cruise, speed,
                           0.6 if msg.nav_profile == 'cautious' else self._max_cruise)

    def _mission_stale(self):
        return self._mission_time is not None and time.monotonic() - self._mission_time > 2.0

    def _obstacles(self, msg):
        stamp = stamp_ns(msg)
        now_ns = self.get_clock().now().nanoseconds
        age = (now_ns - stamp) * 1e-9
        if (msg.header.frame_id not in ('base_stabilized', 'base_link')
                or stamp <= self._cloud_stamp_ns or
                msg.header.stamp.nanosec >= 10**9 or not -0.1 <= age <= 0.6 or
                not _valid_cloud_layout(msg)):
            return
        self._cloud_stamp_ns = stamp
        if self._cloud_stale():
            # A plan computed while perception was offline cannot resume motion.
            self._plan_floor_ns = max(self._plan_floor_ns, now_ns)
            if self._last_path is not None and self._last_path.poses:
                self._clear()
        self._cloud_time = time.monotonic() - max(0.0, age)

    def _cloud_stale(self):
        return self._cloud_time is not None and time.monotonic() - self._cloud_time > 0.6

    def _expired(self, planned_at):
        return (self._mission_stale() or self._cloud_stale() or
                time.monotonic() - planned_at > self._plan_timeout)

    def _watchdog(self):
        if (self._last_path is not None and self._last_path.poses and
                self._expired(self._last_plan_time)):
            self._clear()
            self.get_logger().error('Plan, mission or obstacle input expired, reference cleared')

    def _accept_live_stamp(self, msg):
        """Order plans and cancellations by source time and preserve their remaining lifetime."""
        now_ns = self.get_clock().now().nanoseconds
        stamp = stamp_ns(msg)
        age = (now_ns - stamp) * 1e-9
        if stamp <= 0 or msg.header.stamp.nanosec >= 10**9 or age < -0.1:
            # Stop even on an unstamped cancel. An implausible future stamp
            # must not lock out subsequent correctly stamped plans.
            self._plan_floor_ns = max(self._plan_floor_ns, now_ns)
            self._clear()
            return None
        # An empty path wins ties. A late clear older than an accepted
        # replacement must not stop it. Nor may a replay extend its deadline.
        if stamp < self._plan_floor_ns or (stamp == self._plan_floor_ns and msg.poses):
            self._watchdog()
            return None
        # Use the planner's event time even for a cancel. A replacement may
        # already have been computed by the time we process the empty path.
        self._plan_floor_ns = stamp
        if age > self._plan_timeout:
            self._clear()
            return None
        return time.monotonic() - max(0.0, age)

    def _on_path(self, msg: Path):
        planned_at = None
        if self._cloud_time is not None:
            planned_at = self._accept_live_stamp(msg)
            if planned_at is None:
                return
            if not msg.poses:
                # Preserve the planner's ordering on /path/reference too.
                self._clear(msg.header.stamp)
                return
        if not msg.poses or self._mission_stale() or self._cloud_stale():
            self._clear()
            return
        if msg.header.frame_id != self._expected_frame:
            text = (f'/plan is in frame "{msg.header.frame_id}" but the EKF and '
                    f'MPC both work in "{self._expected_frame}"')
            if self._strict_frame:
                # Publishing anyway would command the boat toward coordinates
                # that mean something else entirely.  Refuse, loudly.
                self.get_logger().error(
                    text + ' -- refusing to forward. Fix nav2_params_real.yaml '
                    '(global_frame) or the EKF frame.', throttle_duration_sec=5.0)
                self._clear()
                return
            self.get_logger().warn(text, throttle_duration_sec=5.0)

        if len(msg.poses) < 2:
            # A cleared plan is a real command (cancel/abort).  Forward it so
            # MPC's path_received_ goes false and it drops to STANDBY rather
            # than tracking a route that no longer exists.
            self._clear()
            return

        for pose in msg.poses:
            q, p = pose.pose.orientation, pose.pose.position
            if (not all(math.isfinite(v) for v in
                        (p.x, p.y, p.z, q.x, q.y, q.z, q.w)) or
                    q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w < 1e-12 or
                    (pose.header.frame_id and
                     pose.header.frame_id != msg.header.frame_id)):
                self._clear()
                self.get_logger().error('invalid reference pose; path cleared')
                return

        arc = self._arc_lengths(msg.poses)
        if arc[-1] < 1e-6:
            self._clear()
            return

        if planned_at is None:
            planned_at = time.monotonic()
        profile = None
        if self._profile_pub is not None:
            profile = self._build_profile(msg, arc)
        # Profile generation can outlive the remaining plan or cloud lifetime.
        # Check again before sending either half of the reference pair.
        if self._cloud_time is not None and self._expired(planned_at):
            self._clear()
            return
        self._last_path = msg
        self._last_plan_time = planned_at
        if profile is not None:
            self._profile_pub.publish(profile)
        self._path_pub.publish(msg)

    def _build_profile(self, msg, arc):
        kappa = self._curvature(msg.poses, arc)
        directions = []
        for previous, current in zip(msg.poses, msg.poses[1:]):
            yaw = _yaw_from_quaternion(previous.pose.orientation)
            dx = current.pose.position.x - previous.pose.position.x
            dy = current.pose.position.y - previous.pose.position.y
            dot = dx * math.cos(yaw) + dy * math.sin(yaw)
            directions.append(-1.0 if dot < -1e-6 else 1.0)
        directions.append(directions[-1])
        magnitudes = self._speed_profile(arc, kappa, directions)
        speeds = [v * direction for v, direction in zip(magnitudes, directions)]
        # Curvature is with respect to body-forward distance; reverse travel
        # changes its sign, so r = v*kappa still gives the physical yaw rate.
        kappa = [k * direction for k, direction in zip(kappa, directions)]
        self.get_logger().debug(
            f'profile for {len(msg.poses)} poses, {arc[-1]:.1f} m, '
            f'peak speed {max(speeds):.2f} m/s')
        return self._profile_message(msg, arc, kappa, speeds)


def main(args=None):
    rclpy.init(args=args)
    node = PathToMpcBridge()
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
