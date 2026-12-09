"""Read real sensor health without arming, mode changes or control messages."""

import math
import time

from usv_navigation.lio_tracking import TrackingHealth


class InputHealth:
    """Evaluate fresh real inputs independently of ROS transport."""

    def __init__(self):
        self.samples = {}
        self.first_cloud = None
        self.tracking = TrackingHealth()

    def update(self, key, value, now):
        self.samples[key] = (now, value)
        if key == 'cloud' and value and self.first_cloud is None:
            self.first_cloud = now

    def evaluate(self, now, initializing=True, warmup=20.0):
        checks = {}
        if self.tracking.reason(now):
            checks['lio_tracking'] = self.tracking.reason(now)
        limits = {'fcu': 3.0, 'rtk': 2.5, 'fix': 2.5, 'heading': 2.0,
                  'cloud': 1.5, 'imu': 1.0, 'lio': 1.5, 'odom': 1.0,
                  'gps_odom': 2.5, 'global_map': 3.5, 'local_map': 2.0}
        for key, age_limit in limits.items():
            stamp, value = self.samples.get(key, (-math.inf, None))
            if now - stamp > age_limit:
                checks[key] = 'missing/stale'
            elif not value:
                checks[key] = 'invalid'
        state = self.samples.get('fcu', (None, {}))[1] or {}
        if not state.get('connected'):
            checks['fcu'] = '飞控未连接'
        if initializing and state.get('armed'):
            checks['fcu_disarmed'] = '启动检查期间请保持飞控未解锁'
        gps = self.samples.get('rtk', (None, {}))[1] or {}
        if gps.get('fix_type') != 6:
            checks['rtk_fixed'] = f"等待 RTK 固定解，fix_type={gps.get('fix_type')}"
        if not 0 < gps.get('yaw', 0) <= 36000:
            checks['rtk_heading'] = 'GPS1 未提供有效双天线航向 GPS_RAW_INT.yaw'
        if self.first_cloud is None or now - self.first_cloud < warmup:
            checks['lio_warmup'] = f'等待雷达静止初始化 {warmup:g} 秒'
        return checks


class ReadinessProbe:
    """Own one ROS node; collect inputs and periodically check planner/TF."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from diagnostic_msgs.msg import DiagnosticArray
        from lifecycle_msgs.srv import GetState
        from mavros_msgs.msg import GPSRAW, State
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
        from std_msgs.msg import Empty, String
        from tf2_ros import Buffer, TransformListener

        self.rclpy = rclpy
        self.node = Node('real_boat_startup_check')
        self.health = InputHealth()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.cancel_pub = self.node.create_publisher(Empty, '/cancel_navigation', 10)
        self.empty_type = Empty
        self.subs = []
        self.mpc_seen = 0.0
        self.goal_seen = 0.0
        self.planner = 'unknown'
        self.planner_seen = 0.0
        self.client = self.node.create_client(GetState, '/planner_server/get_state')
        self.request_type = GetState.Request
        self.future = None
        self.requested_at = 0.0

        def store(key, convert):
            def receive(msg):
                self.health.update(key, convert(msg), time.monotonic())
            return receive

        def pose_valid(msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            return (msg.header.frame_id == 'camera_init' and
                    all(math.isfinite(v) for v in values) and
                    abs(sum(v * v for v in values[3:]) - 1.0) < 0.05)

        topics = [
            (State, '/mavros/state', store('fcu', lambda m: {
                'connected': m.connected, 'armed': m.armed, 'mode': m.mode})),
            (GPSRAW, '/mavros/gpsstatus/gps1/raw', store('rtk', lambda m: {
                'fix_type': int(m.fix_type), 'yaw': int(m.yaw),
                'satellites': int(m.satellites_visible)})),
            (NavSatFix, '/gps/fix', store('fix', lambda m: (
                m.status.status >= 0 and math.isfinite(m.altitude) and
                -90 <= m.latitude <= 90 and -180 <= m.longitude <= 180))),
            (Imu, '/gps/heading_local_imu', store('heading', lambda m: (
                m.orientation_covariance[0] >= 0 and
                all(math.isfinite(v) for v in (
                    m.orientation.x, m.orientation.y,
                    m.orientation.z, m.orientation.w))))),
            (PointCloud2, '/unilidar/cloud', store('cloud', lambda m: (
                m.width * m.height > 0 and bool(m.data)))),
            (Imu, '/unilidar/imu', store('imu', lambda m: (
                all(math.isfinite(v) for v in (
                    m.linear_acceleration.x, m.linear_acceleration.y,
                    m.linear_acceleration.z, m.angular_velocity.x,
                    m.angular_velocity.y, m.angular_velocity.z))))),
            (Odometry, '/aft_mapped_to_init', store('lio', pose_valid)),
            (Odometry, '/odometry/filtered', store('odom', pose_valid)),
            (Odometry, '/odometry/gps', store('gps_odom', lambda m: (
                m.header.frame_id == 'camera_init' and all(math.isfinite(v) for v in (
                    m.pose.pose.position.x, m.pose.pose.position.y,
                    m.pose.pose.position.z))))),
            (OccupancyGrid, '/global_costmap/costmap', store('global_map', lambda m: (
                m.info.width > 0 and bool(m.data)))),
            (OccupancyGrid, '/local_costmap/costmap', store('local_map', lambda m: (
                m.info.width > 0 and bool(m.data)))),
            (String, '/mpc/status', self._mpc_status),
            (PoseStamped, '/goal_pose', self._goal),
        ]
        for typ, topic, callback in topics:
            self.subs.append(self.node.create_subscription(
                typ, topic, callback, qos_profile_sensor_data))
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.subs.append(self.node.create_subscription(
            DiagnosticArray, '/point_lio/tracking_status',
            lambda msg: self.health.tracking.receive(
                msg, self.node.get_clock().now().nanoseconds),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))

    def _mpc_status(self, msg):
        import json
        try:
            status = json.loads(msg.data)
            if isinstance(status, dict) and 'state' in status:
                self.mpc_seen = time.monotonic()
        except (ValueError, TypeError):
            pass

    def _goal(self, _msg):
        self.goal_seen = time.monotonic()

    def spin(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.1)
        now = time.monotonic()
        if self.future is not None and self.future.done():
            result = self.future.result()
            if result is not None:
                self.planner = result.current_state.label
                self.planner_seen = now
            self.future = None
        if self.future is not None and now - self.requested_at > 3.0:
            self.future.cancel()
            self.future = None
        if (self.future is None and now - self.requested_at > 1.0 and
                self.client.service_is_ready()):
            self.future = self.client.call_async(self.request_type())
            self.requested_at = now

    def snapshot(self, initializing=True, require_mpc=False):
        from rclpy.time import Time
        now = time.monotonic()
        missing = self.health.evaluate(now, initializing=initializing)
        if self.planner != 'active' or now - self.planner_seen > 4.0:
            missing['planner'] = f'planner_server={self.planner}'
        for parent, child in [('camera_init', 'base_link'), ('utm', 'camera_init')]:
            if not self.buffer.can_transform(parent, child, Time()):
                missing[f'tf:{parent}'] = f'缺少 TF {parent} <- {child}'
        if require_mpc and now - self.mpc_seen > 2.0:
            missing['mpc'] = '未收到新鲜 MPC 状态'
        return {
            'ready': not missing, 'waiting_for': missing,
            'fcu': self.health.samples.get('fcu', (None, {}))[1],
            'rtk': self.health.samples.get('rtk', (None, {}))[1],
            'planner': self.planner,
            'lio_tracking': {'state': self.health.tracking.state,
                             'blocked_reason': self.health.tracking.reason(now)},
            'ages_s': {k: round(now - v[0], 2)
                       for k, v in self.health.samples.items()},
        }

    def cancel(self):
        for _ in range(3):
            self.cancel_pub.publish(self.empty_type())
            self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def close(self):
        self.node.destroy_node()
