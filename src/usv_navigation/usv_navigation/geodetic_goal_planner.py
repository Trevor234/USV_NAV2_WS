#!/usr/bin/env python3
"""Keep a whole mission and plan its nearby prefix using Nav2.

``/mission/route`` is an ordered waypoint preview, not an obstacle-checked path.
Only the Nav2 result on ``/plan`` is eligible for execution. With a positive
planning horizon, distant goals stay in the mission while a temporary local
goal advances with the boat. Nav2 plans through the selected goals in order;
its action may internally concatenate per-leg planner results.
"""

import copy
import json
import math
import time
from typing import List

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, PoseStamped
from nav2_msgs.action import ComputePathThroughPoses
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import Buffer, TransformException, TransformListener

from .route_horizon import horizon_goals


_ERROR_NAMES = {
    ComputePathThroughPoses.Result.NONE: 'NONE',
    ComputePathThroughPoses.Result.UNKNOWN: 'UNKNOWN',
    ComputePathThroughPoses.Result.INVALID_PLANNER: 'INVALID_PLANNER',
    ComputePathThroughPoses.Result.TF_ERROR: 'TF_ERROR',
    ComputePathThroughPoses.Result.START_OUTSIDE_MAP: 'START_OUTSIDE_MAP',
    ComputePathThroughPoses.Result.GOAL_OUTSIDE_MAP: 'GOAL_OUTSIDE_MAP',
    ComputePathThroughPoses.Result.START_OCCUPIED: 'START_OCCUPIED',
    ComputePathThroughPoses.Result.GOAL_OCCUPIED: 'GOAL_OCCUPIED',
    ComputePathThroughPoses.Result.TIMEOUT: 'TIMEOUT',
    ComputePathThroughPoses.Result.NO_VALID_PATH: 'NO_VALID_PATH',
    ComputePathThroughPoses.Result.NO_VIAPOINTS_GIVEN: 'NO_VIAPOINTS_GIVEN',
}


def _path_length(path: Path) -> float:
    return sum(math.hypot(
        current.pose.position.x - previous.pose.position.x,
        current.pose.position.y - previous.pose.position.y)
        for previous, current in zip(path.poses, path.poses[1:]))


def _finite_pose(pose: PoseStamped) -> bool:
    values = (
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
        pose.pose.orientation.x, pose.pose.orientation.y,
        pose.pose.orientation.z, pose.pose.orientation.w)
    q = pose.pose.orientation
    return (bool(pose.header.frame_id) and all(math.isfinite(float(v)) for v in values)
            and q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w > 1e-12)


class GeodeticGoalPlanner(Node):
    """Maintain mission progress and publish obstacle-aware local paths."""

    def __init__(self):
        super().__init__('geodetic_goal_planner')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('goal_poses_topic', '/goal_poses')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('path_topic', '/plan')
        self.declare_parameter('cancel_topic', '/cancel_navigation')
        self.declare_parameter('status_topic', '/usv/goal_status')
        self.declare_parameter('action_name', '/compute_path_through_poses')
        self.declare_parameter('planner_id', 'GridBased')
        self.declare_parameter('server_timeout_s', 2.0)
        self.declare_parameter('retry_period_s', 1.0)
        self.declare_parameter('replan_period_s', 1.0)
        self.declare_parameter('max_retries', 0)
        self.declare_parameter('abort_on_planning_error', True)
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('odom_timeout_s', 1.0)
        self.declare_parameter('waypoint_tolerance_m', 1.0)
        self.declare_parameter('goal_tolerance_m', 0.5)
        self.declare_parameter('stopped_speed_mps', 0.2)
        self.declare_parameter('goal_yaw_tolerance_rad', 0.35)
        self.declare_parameter('require_execution_feedback', False)
        self.declare_parameter('execution_status_topic', '/mpc/status')
        self.declare_parameter('execution_timeout_s', 1.0)
        self.declare_parameter('goals_transient_local', False)
        self.declare_parameter('mission_route_topic', '/mission/route')
        self.declare_parameter('planning_horizon_m', 0.0)
        self.declare_parameter('costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('costmap_timeout_s', 3.0)
        self.declare_parameter('costmap_margin_m', 2.0)
        self.declare_parameter('require_lio_tracking', False)
        self.declare_parameter('lio_tracking_topic', '/point_lio/tracking_status')
        self.declare_parameter('lio_tracking_timeout_s', 1.0)
        from diagnostic_msgs.msg import DiagnosticArray
        from usv_navigation.lio_tracking import TrackingHealth
        self._require_lio_tracking = bool(self.get_parameter('require_lio_tracking').value)
        self._lio_tracking = TrackingHealth(float(
            self.get_parameter('lio_tracking_timeout_s').value))
        self._lio_waiting = False

        self._goal_topic = str(self.get_parameter('goal_topic').value)
        self._goal_poses_topic = str(self.get_parameter('goal_poses_topic').value)
        self._global_frame = str(self.get_parameter('global_frame').value)
        self._path_topic = str(self.get_parameter('path_topic').value)
        self._action_name = str(self.get_parameter('action_name').value)
        self._planner_id = str(self.get_parameter('planner_id').value)
        self._server_timeout = max(0.1, float(self.get_parameter('server_timeout_s').value))
        self._retry_period = max(0.1, float(self.get_parameter('retry_period_s').value))
        self._replan_period = max(0.1, float(self.get_parameter('replan_period_s').value))
        self._max_retries = max(0, int(self.get_parameter('max_retries').value))
        self._abort_on_error = bool(self.get_parameter('abort_on_planning_error').value)
        self._odom_timeout = float(self.get_parameter('odom_timeout_s').value)
        self._waypoint_tolerance = float(self.get_parameter('waypoint_tolerance_m').value)
        self._goal_tolerance = float(self.get_parameter('goal_tolerance_m').value)
        self._stopped_speed = float(self.get_parameter('stopped_speed_mps').value)
        self._yaw_tolerance = float(self.get_parameter('goal_yaw_tolerance_rad').value)
        self._require_execution = bool(self.get_parameter('require_execution_feedback').value)
        self._execution_timeout = float(self.get_parameter('execution_timeout_s').value)
        self._horizon = float(self.get_parameter('planning_horizon_m').value)
        self._costmap_timeout = float(self.get_parameter('costmap_timeout_s').value)
        self._costmap_margin = float(self.get_parameter('costmap_margin_m').value)
        if (not math.isfinite(self._horizon) or self._horizon < 0.0 or
                not math.isfinite(self._costmap_margin) or self._costmap_margin < 0.0 or
                not math.isfinite(self._costmap_timeout) or self._costmap_timeout <= 0.0):
            raise ValueError('invalid planning horizon / costmap bounds parameters')

        path_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                              reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        goal_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._path_pub = self.create_publisher(Path, self._path_topic, path_qos)
        self._mission_pub = self.create_publisher(Path, str(
            self.get_parameter('mission_route_topic').value), path_qos)
        self._status_pub = self.create_publisher(String, str(
            self.get_parameter('status_topic').value), path_qos)
        self._json = None
        self._cancelled_at_ns = 0
        source = self.declare_parameter('goal_source', 'combined').value
        inputs = []
        if self.declare_parameter('json_missions', False).value:
            from .mission_actions import MissionActions
            self._json = MissionActions(self)
            inputs.append('/usv/rolling actions')
        elif source not in ('rviz', 'mission', 'combined'):
            raise ValueError(f'invalid goal source {source}')
        if self._json is None and source in ('rviz', 'combined'):
            self.create_subscription(PoseStamped, self._goal_topic, self._on_goal, goal_qos)
            inputs.append(self._goal_topic)
        if self._json is None and source in ('mission', 'combined'):
            inputs.append(self._goal_poses_topic)
            self.create_subscription(PoseArray, self._goal_poses_topic,
                                     self._on_goal_poses, path_qos if bool(
                                         self.get_parameter('goals_transient_local').value)
                                     else goal_qos)
        self.create_subscription(Empty, str(self.get_parameter('cancel_topic').value),
                                 self._on_cancel, goal_qos)
        self.create_subscription(Odometry, str(self.get_parameter('odom_topic').value),
                                 self._on_odom, rclpy.qos.qos_profile_sensor_data)
        self.create_subscription(String, str(self.get_parameter('execution_status_topic').value),
                                 self._on_execution_status, goal_qos)
        self.create_subscription(OccupancyGrid, str(
            self.get_parameter('costmap_topic').value), self._on_costmap, path_qos)
        self._tf = Buffer()
        if self._require_lio_tracking:
            self.create_subscription(DiagnosticArray, str(
                self.get_parameter('lio_tracking_topic').value), self._on_lio_tracking, path_qos)
        self._listener = TransformListener(self._tf, self)
        self._shore = None
        chart_path = self.declare_parameter('shore_map', '').value
        if chart_path:
            from .shore_map import ShoreMap
            if self._horizon <= 0.:
                raise ValueError('shore_map requires rolling navigation')
            self._shore = ShoreMap(
                self, self._tf, chart_path, self._costmap_timeout,
                global_frame=self._global_frame)
        self._client = ActionClient(self, ComputePathThroughPoses, self._action_name)

        self._route: List[PoseStamped] = []
        self._route_frame = ''
        self._mission_start = None
        self._route_key = None
        self._route_id = None
        self._route_stamp_ns = 0
        self._finished_route_id = None
        self._completed_route_count = None
        self._next_waypoint = 0
        self._odom_pose = None
        self._odom_time = 0.0
        self._speed = 0.0
        self._odom_stale = False
        self._guided_bridge = self.get_parameter(
            'execution_status_topic').value == '/usv/fcu_bridge/status'
        self._execution_active = False
        self._execution_time = 0.0
        self._generation = 0
        self._busy = False
        self._goal_handle = None
        self._retry_at = 0.0
        self._attempts = 0
        self._action_sent_at = 0.0
        self._last_warn = 0.0
        self._status_sequence = 0
        self._plan_sequence = 0
        self._costmap = None
        self._costmap_time = 0.0
        self._map_wait_reason = None
        self._partial_plan = False
        self.create_timer(0.1, self._tick)
        self._publish_status(False, 'IDLE code=0')
        inputs = ', '.join(inputs)
        self.get_logger().info(f'{inputs} -> {self._action_name} -> {self._path_topic}')

    @staticmethod
    def _key(route: List[PoseStamped]):
        return tuple((pose.header.frame_id,) + tuple(round(float(v), 6) for v in (
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
            pose.pose.orientation.x, pose.pose.orientation.y,
            pose.pose.orientation.z, pose.pose.orientation.w))
            for pose in route)

    def _accept_route(self, route: List[PoseStamped], source: str):
        if not route or not all(_finite_pose(pose) and
                                pose.header.frame_id == route[0].header.frame_id
                                for pose in route):
            self.get_logger().error(f'rejected invalid {source} route')
            self._abort_route('invalid route')
            return
        key = self._key(route)
        stamp = route[0].header.stamp
        # A geodetic route can be waiting on a fix/TF during cancellation.
        # Its first conversion may complete only after the stop was issued.
        if (source == 'multi-goal' and
                0 < stamp.sec * 10**9 + stamp.nanosec <= self._cancelled_at_ns):
            return
        # Conversion preserves the source mission stamp across TF updates.
        # Reprojecting a mission must not reset its completed waypoint index.
        route_id = (source, stamp.sec, stamp.nanosec) if (
            stamp.sec or stamp.nanosec) else (source, key)
        # Resume after a corrected FC list, or after appending additional
        # points to a completed mission. Cancellation never leaves an index.
        resuming = (
            route_id == self._finished_route_id and
            self._completed_route_count is not None and
            len(route) > self._completed_route_count)
        if route_id == self._finished_route_id and not resuming:
            return
        if key == self._route_key and route_id == self._route_id and self._route:
            return
        same_mission = route_id == self._route_id and bool(self._route)
        self._generation += 1
        self._route = copy.deepcopy(route)
        self._route_frame = route[0].header.frame_id
        self._route_key = key
        self._route_id = route_id
        self._route_stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        self._odom_stale = False
        self._map_wait_reason = None
        if resuming:
            self._next_waypoint = self._completed_route_count
            self._finished_route_id = None
        elif not same_mission:
            self._next_waypoint = 0
            self._mission_start = None
        self._completed_route_count = None
        self._attempts = 0
        self._retry_at = 0.0
        self._cancel_active_goal()
        # Invalidate the previous execution reference immediately. The MAVROS
        # MPC launch disables mission upload, so this does not erase FC tasks.
        self._publish_empty_path()
        self._publish_mission()
        self._publish_status(False, f'QUEUED code=1; points={len(route)}; '
                             f'next_waypoint={self._next_waypoint}')
        self.get_logger().info(
            f'accepted {source} route with {len(route)} goal point(s)')

    def _on_goal(self, msg: PoseStamped):
        self._accept_route([msg], 'single-goal')

    def _on_goal_poses(self, msg: PoseArray):
        if not msg.poses:
            stamp = msg.header.stamp
            # A rejected FC edit is an empty list carrying the interrupted
            # mission's ID. Stop now, but keep the completed prefix in case
            # the same list is corrected. Never undo a prior cancellation.
            if self._route_id == ('multi-goal', stamp.sec, stamp.nanosec):
                if self._route:
                    self._abort_route('rejected mission update')
                    self._completed_route_count = self._next_waypoint
            else:
                self._abort_route('empty route')
            return
        route = []
        for pose in msg.poses:
            stamped = PoseStamped()
            stamped.header = copy.deepcopy(msg.header)
            stamped.pose = copy.deepcopy(pose)
            route.append(stamped)
        self._accept_route(route, 'multi-goal')

    def _on_cancel(self, _msg: Empty):
        self._cancelled_at_ns = self.get_clock().now().nanoseconds
        if self._json:
            self._json.finish(False)
        self._finished_route_id = self._route_id
        self._completed_route_count = None
        self._generation += 1
        self._route = []
        self._route_key = None
        self._attempts = 0
        self._retry_at = 0.0
        self._cancel_active_goal()
        self._publish_empty_path()
        self._publish_mission()
        self._publish_status(True, 'CANCELED code=5; route cleared')
        self.get_logger().warn('active goal/route cancelled and /plan cleared')

    def _abort_route(self, reason: str):
        if self._json:
            self._json.finish(False)
        self._finished_route_id = self._route_id
        self._completed_route_count = None
        self._generation += 1
        self._cancel_active_goal()
        self._route = []
        self._route_key = None
        self._attempts = 0
        self._retry_at = 0.0
        self._publish_empty_path()
        self._publish_mission()
        self._publish_status(False, f'ABORTED code=6; {reason}')
        self.get_logger().error(f'route aborted: {reason}')

    def _cancel_active_goal(self):
        handle = self._goal_handle
        self._goal_handle = None
        self._busy = False
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn(f'failed to cancel ComputePathThroughPoses: {exc}')

    def _publish_empty_path(self):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._route_frame
        self._path_pub.publish(msg)

    def _publish_mission(self):
        preview = Path()
        preview.header.stamp = self.get_clock().now().to_msg()
        preview.header.frame_id = self._route_frame
        if self._route:
            if (self._mission_start is None and self._odom_pose is not None and
                    time.monotonic() - self._odom_time <= self._odom_timeout):
                try:
                    self._mission_start = copy.deepcopy(self._pose_in_route_frame())
                except TransformException:
                    pass
            preview.poses = copy.deepcopy(self._route)
            if self._mission_start is not None:
                preview.poses.insert(0, copy.deepcopy(self._mission_start))
        self._mission_pub.publish(preview)

    def _on_costmap(self, msg: OccupancyGrid):
        if self._shore is not None and not self._shore.on_costmap(msg):
            return
        self._costmap = msg
        self._costmap_time = time.monotonic()

    def _pose_in_route_frame(self):
        pose = self._odom_pose
        if pose.header.frame_id == self._route[0].header.frame_id:
            return pose
        transform = self._tf.lookup_transform(
            self._route[0].header.frame_id, pose.header.frame_id,
            rclpy.time.Time.from_msg(pose.header.stamp))
        return do_transform_pose_stamped(pose, transform)

    def _local_goals(self):
        if self._horizon <= 0.0:
            return copy.deepcopy(self._route[self._next_waypoint:]), False
        if self._shore is not None:
            problem = self._shore.problem()
            if problem:
                raise ValueError(problem)
        grid = self._costmap
        if (grid is None or time.monotonic() - self._costmap_time > self._costmap_timeout or
                grid.header.frame_id != self._route[0].header.frame_id):
            raise ValueError('waiting for a fresh global costmap in the route frame')
        info = grid.info
        origin = info.origin
        if (info.width == 0 or info.height == 0 or info.resolution <= 0.0 or
                not all(math.isfinite(v) for v in (
                    info.resolution, origin.position.x, origin.position.y,
                    origin.orientation.x, origin.orientation.y,
                    origin.orientation.z, origin.orientation.w)) or
                abs(origin.orientation.x) > 1e-6 or abs(origin.orientation.y) > 1e-6 or
                abs(origin.orientation.z) > 1e-6 or
                abs(abs(origin.orientation.w) - 1.0) > 1e-6):
            raise ValueError('invalid or rotated global costmap geometry')
        pose = self._pose_in_route_frame()
        x = pose.pose.position.x - origin.position.x
        y = pose.pose.position.y - origin.position.y
        radius = min(self._horizon, min(
            x, y, info.width * info.resolution - x,
            info.height * info.resolution - y) - self._costmap_margin)
        if radius < max(1.0, self._waypoint_tolerance * 2.0):
            raise ValueError('boat is outside usable global costmap bounds')
        remaining = self._route[self._next_waypoint:]
        if self._shore is not None:
            return self._shore.route.goals(pose, remaining, radius)
        return horizon_goals(pose, remaining, radius)

    def _planning_failed(self, reason):
        if self._abort_on_error:
            self._abort_route(reason)
            return
        self._generation += 1
        self._cancel_active_goal()
        self._publish_empty_path()
        self._retry_at = time.monotonic() + self._retry_period
        self._publish_status(False, f'BLOCKED code=7; {reason}; mission retained')
        self._warn_throttled(reason)

    def _publish_status(self, accepted: bool, text: str):
        self._status_sequence += 1
        self._status_pub.publish(String(data=(
            f'{text}; accepted={int(accepted)}; '
            f'route_stamp_ns={self._route_stamp_ns}; plan_seq={self._plan_sequence}; '
            f'status_seq={self._status_sequence}')))

    def _warn_throttled(self, text: str):
        now = time.monotonic()
        if now - self._last_warn >= 5.0:
            self.get_logger().warn(text)
            self._last_warn = now

    def _on_odom(self, msg: Odometry):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        if (not msg.header.frame_id or
                not all(math.isfinite(x) for x in
                        (p.x, p.y, q.x, q.y, q.z, q.w, v.x, v.y)) or
                q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w < 1e-12):
            return
        pose = PoseStamped()
        pose.header = copy.deepcopy(msg.header)
        pose.pose = copy.deepcopy(msg.pose.pose)
        if self._json:
            self._json.odometry(msg)
        self._odom_pose = pose
        self._speed = math.hypot(v.x, v.y)
        self._odom_time = time.monotonic()
        if self._route and self._mission_start is None:
            self._publish_mission()

    def _on_execution_status(self, msg: String):
        try:
            data = json.loads(msg.data)
            self._execution_active = (data['state'] == 'ACTIVE' and
                                      (self._guided_bridge or data.get('success') is True) and
                                      not data.get('hold', False))
        except (ValueError, KeyError, TypeError):
            self._execution_active = False
        self._execution_time = time.monotonic()

    def _update_progress(self):
        if self._require_execution and not (
                self._execution_active and
                time.monotonic() - self._execution_time <= self._execution_timeout):
            return
        try:
            pose = self._pose_in_route_frame()
        except TransformException:
            return
        index = self._next_waypoint
        while index < len(self._route):
            target = self._route[index].pose
            distance = math.hypot(target.position.x - pose.pose.position.x,
                                  target.position.y - pose.pose.position.y)
            final = index == len(self._route) - 1
            if distance > (self._goal_tolerance if final else self._waypoint_tolerance):
                break
            if final:
                def yaw(q):
                    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                                      1 - 2 * (q.y * q.y + q.z * q.z))
                error = yaw(target.orientation) - yaw(pose.pose.orientation)
                if (self._speed > self._stopped_speed or
                        abs(math.atan2(math.sin(error), math.cos(error))) > self._yaw_tolerance):
                    break
            index += 1
        if index == self._next_waypoint:
            return
        self._next_waypoint = index
        self._generation += 1
        self._cancel_active_goal()
        self._retry_at = 0.0
        if index == len(self._route):
            self._finished_route_id = self._route_id
            if self._json:
                self._json.finish(True)
            self._completed_route_count = len(self._route)
            self._route = []
            self._publish_empty_path()
            self._publish_status(True, 'SUCCEEDED code=4; all waypoints reached and stopped')
        else:
            self._publish_status(True, f'PROGRESS code=2; reached={index}; '
                                 f'total={len(self._route)}')

    def _on_lio_tracking(self, msg):
        self._lio_tracking.receive(msg, self.get_clock().now().nanoseconds)
        self._check_lio_tracking()

    def _check_lio_tracking(self):
        if not self._require_lio_tracking:
            return False
        reason = self._lio_tracking.reason()
        if reason:
            if not self._lio_waiting:
                self._generation += 1
                self._cancel_active_goal()
                self._publish_empty_path()
            self._lio_waiting = True
            self._execution_active = False
            # Keep the latched idle/terminal status when there is no mission to resume.
            if self._route:
                self._publish_status(False, f'WAITING_LIO code=8; {reason}; mission retained')
            self._warn_throttled(reason)
            return True
        if self._lio_waiting:
            self._retry_at = 0.0
            self._lio_waiting = False
        return False

    def _odometry_ready(self):
        if (self._odom_pose is None or
                time.monotonic() - self._odom_time > self._odom_timeout):
            if not self._odom_stale:
                self._generation += 1
                self._cancel_active_goal()
                self._publish_empty_path()
                self._odom_stale = True
                self._publish_status(False, 'WAITING_ODOM code=9; mission retained')
            self._warn_throttled('waiting for fresh odometry; execution path cleared')
            return False
        self._odom_stale = False
        return True

    def _checked_local_goals(self):
        try:
            goals = self._local_goals()
        except (ValueError, TransformException) as exc:
            if self._map_wait_reason is None:
                self._generation += 1
                self._cancel_active_goal()
                self._publish_empty_path()
            if self._map_wait_reason != str(exc):
                self._map_wait_reason = str(exc)
                self._publish_status(False, f'WAITING_MAP code=10; {exc}; mission retained')
            self._warn_throttled(str(exc))
            return None
        self._map_wait_reason = None
        return goals

    def _tick(self):
        if self._check_lio_tracking() or not self._route or not self._odometry_ready():
            return
        # A waypoint inside a prohibited cell must not count as reached,
        # even if it happens to fall within the ordinary arrival tolerance.
        index = self._next_waypoint
        if self._shore is not None:
            goals = self._checked_local_goals()
            if goals is None:
                return
        self._update_progress()
        if not self._route:
            return
        if self._shore is None or index != self._next_waypoint:
            goals = self._checked_local_goals()
            if goals is None:
                return
        local_goals, partial = goals
        if time.monotonic() < self._retry_at:
            return
        if self._busy:
            # An in-flight action that never returns.  Honour the configured
            # timeout: abort (default) or just re-arm the retry timer.
            if time.monotonic() - self._action_sent_at <= self._server_timeout:
                return
            self.get_logger().warn(
                f'ComputePathThroughPoses result timeout after '
                f'{self._server_timeout:.1f}s')
            self._planning_failed(
                f'planner result timeout ({self._server_timeout:.1f}s)')
            return
        if self._max_retries > 0 and self._attempts >= self._max_retries:
            self._abort_route(f'planner retry limit reached ({self._max_retries})')
            return
        if not self._client.server_is_ready():
            # The server may be starting or may have disappeared mid-mission.
            # Keep the route for retry, but retire the last executable path now.
            self._publish_empty_path()
            self._publish_status(False, 'BLOCKED code=7; planner unavailable; mission retained')
            self._warn_throttled(f'waiting for Nav2 action server {self._action_name}')
            self._retry_at = time.monotonic() + self._retry_period
            return

        goal = ComputePathThroughPoses.Goal()
        goal.goals = local_goals
        self._partial_plan = partial
        goal.planner_id = self._planner_id
        goal.use_start = False
        self._generation += 1
        generation = self._generation
        self._busy = True
        self._attempts += 1
        self._action_sent_at = time.monotonic()
        try:
            future = self._client.send_goal_async(goal)
            future.add_done_callback(
                lambda result_future: self._on_goal_response(
                    result_future, generation))
        except Exception as exc:
            self._planning_failed(f'ComputePathThroughPoses send failed: {exc}')

    def _on_goal_response(self, future, generation: int):
        try:
            handle = future.result()
        except Exception as exc:
            if generation != self._generation:
                return
            self._planning_failed(f'ComputePathThroughPoses response failed: {exc}')
            return
        if generation != self._generation or not self._route:
            try:
                if handle.accepted:
                    handle.cancel_goal_async()
            except Exception:
                pass
            return
        if not handle.accepted:
            self._planning_failed('Nav2 rejected ComputePathThroughPoses request')
            return
        self._goal_handle = handle
        try:
            result_future = handle.get_result_async()
            result_future.add_done_callback(
                lambda result: self._on_result(result, generation, handle))
        except Exception as exc:
            self._planning_failed(f'cannot monitor planner result: {exc}')

    def _on_result(self, future, generation: int, handle):
        if self._check_lio_tracking():
            return
        try:
            wrapped = future.result()
        except Exception as exc:
            wrapped = None
            error = str(exc)
        else:
            error = ''
        if generation != self._generation or not self._route:
            # A superseded action's late result must not touch the current
            # _busy/_goal_handle state, or it would clear the newer route's
            # in-flight flag and make _tick send a duplicate action.
            return
        if self._goal_handle is handle:
            self._goal_handle = None
        self._busy = False
        if wrapped is None:
            self._planning_failed(f'planner result failed: {error}')
            return

        result = wrapped.result
        error_name = _ERROR_NAMES.get(
            result.error_code, f'UNRECOGNIZED_{result.error_code}')
        if (wrapped.status != GoalStatus.STATUS_SUCCEEDED or
                result.error_code != ComputePathThroughPoses.Result.NONE or
                not result.path.poses):
            self._planning_failed(
                f'planning failed points={len(self._route)} '
                f'status={wrapped.status} error={error_name} '
                f'message={result.error_msg!r}')
            return

        # The result callback can run after a deadline but before the next
        # watchdog tick. Never forward a stale success, even for that one tick.
        if (self._action_sent_at and
                time.monotonic() - self._action_sent_at > self._server_timeout):
            self._planning_failed(
                f'planner result timeout ({self._server_timeout:.1f}s)')
            return
        if not self._odometry_ready() or self._checked_local_goals() is None:
            return

        # Match the bridge's minimum planar arc length before counting a plan.
        length = _path_length(result.path)
        if len(result.path.poses) < 2 or not math.isfinite(length) or length < 1e-6:
            self._planning_failed(
                f'unusable Nav2 path points={len(result.path.poses)} length_m={length}')
            return

        if self._shore is not None:
            try:
                if (result.path.header.frame_id != self._global_frame
                        or any(p.header.frame_id not in ('', self._global_frame)
                               for p in result.path.poses)):
                    raise ValueError('wrong path frame for static exclusions')
                self._shore.route.validate_path(result.path)
            except ValueError as exc:
                self._planning_failed(f'static chart rejected path: {exc}')
                return
        self._path_pub.publish(result.path)
        self._plan_sequence += 1
        self._attempts = 0
        self._retry_at = time.monotonic() + self._replan_period
        end = result.path.poses[-1].pose.position
        stamp = result.path.header.stamp
        self._publish_status(True, f'PLANNED code=3; points={len(result.path.poses)}; '
                             f'local_horizon={int(self._partial_plan)}; '
                             f'next_waypoint={self._next_waypoint}; '
                             f'total={len(self._route)}; '
                             f'plan_stamp_ns={stamp.sec * 10**9 + stamp.nanosec}; '
                             f'length_m={length:.2f}; end_x={end.x:.2f}; end_y={end.y:.2f}')
        self.get_logger().info(
            f'published path-through route: {len(result.path.poses)} poses, '
            f'{length:.2f} m, {len(self._route)} goal point(s)')


def main(args=None):
    rclpy.init(args=args)
    node = GeodeticGoalPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._cancel_active_goal()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
