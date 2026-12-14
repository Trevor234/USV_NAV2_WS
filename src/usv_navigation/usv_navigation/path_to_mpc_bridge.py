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
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
import tf2_geometry_msgs  # noqa: F401  (registers the PoseStamped transform)


def _yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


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
        self.declare_parameter('expected_frame', 'camera_init')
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
        # NOTE: the boolean is deliberately stored as _profile_enabled.  An
        # earlier revision stored it as self._publish_profile, which shadowed
        # the _publish_profile() method and made the callback raise
        # "'bool' object is not callable" the moment a plan arrived.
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

        # RELIABLE + TRANSIENT_LOCAL semantics are not required by MPC (it uses
        # a plain depth-10 subscription), but keeping depth 1 avoids queueing
        # stale plans that MPC would then track for one cycle.
        self._path_pub = self.create_publisher(
            Path, str(self.get_parameter('output_topic').value), 1)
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

    def _publish_profile(self, path: Path, arc, kappa, speeds):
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
        self._profile_pub.publish(msg)

    # -- callback --------------------------------------------------------
    def _clear(self):
        msg = Path()
        msg.header.frame_id = self._expected_frame
        msg.header.stamp = self.get_clock().now().to_msg()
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

    def _watchdog(self):
        if (self._last_path is not None and self._last_path.poses and
                (self._mission_stale() or
                 time.monotonic() - self._last_plan_time > self._plan_timeout)):
            self._clear()
            self.get_logger().error('Nav2 plan timed out; reference cleared')

    def _on_path(self, msg: Path):
        if not msg.poses or self._mission_stale():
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

        self._last_path = msg
        self._last_plan_time = time.monotonic()

        if self._profile_pub is None:
            self._path_pub.publish(msg)
            return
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
        self._publish_profile(msg, arc, kappa, speeds)
        self._path_pub.publish(msg)
        self.get_logger().debug(
            f'forwarded {len(msg.poses)} poses, {arc[-1]:.1f} m, '
            f'peak speed {max(speeds):.2f} m/s')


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
