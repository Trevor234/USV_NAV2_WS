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

    def __init__(self, controller='mppi', json_missions=False):
        from geometry_msgs.msg import PoseStamped
        from diagnostic_msgs.msg import DiagnosticArray
        from lifecycle_msgs.srv import GetState
        from mavros_msgs.msg import GPSRAW, State
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
        from std_msgs.msg import Empty, String
        from tf2_ros import Buffer, TransformListener

        self.node = Node('real_boat_startup_check')
        self.executor = SingleThreadedExecutor(context=self.node.context)
        self.executor.add_node(self.node)
        self.graph_checked = -math.inf
        self.graph_require_control = None
        self.graph_errors = {}
        self.health = InputHealth()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.cancel_pub = self.node.create_publisher(Empty, '/cancel_navigation', 10)
        self.empty_type = Empty
        self.subs = []
        self.controller = controller
        self.json_missions = json_missions
        self.control_seen = 0.0
        self.control_state = 'unknown'
        self.bridge_faults = []
        self.goal_seen = 0.0
        names = ['planner_server']
        if controller == 'mppi':
            names.extend(['controller_server', 'velocity_smoother', 'collision_monitor'])
        self.lifecycle = {name: ('unknown', 0.0) for name in names}
        self.clients = {name: self.node.create_client(GetState, f'/{name}/get_state')
                        for name in names}
        self.request_type = GetState.Request
        self.futures = {}
        self.requested_at = {name: 0.0 for name in names}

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
            (String, '/mpc/status' if controller == 'mpc' else '/usv/fcu_bridge/status',
             self._control_status),
            (PoseStamped, '/goal_pose', self._goal),
        ]
        if json_missions:
            from usv_mission_adapter.msg import MissionStatus
            from geographic_msgs.msg import GeoPointStamped
            topics.append((MissionStatus, '/usv/mission/status', store('mission', lambda m: True)))
            self.subs.append(self.node.create_subscription(
                GeoPointStamped, '/usv/rolling/origin', store('origin', lambda m: True),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        if controller == 'mppi':
            from sensor_msgs.msg import LaserScan
            topics.append((LaserScan, '/perception/scan', store('scan', lambda m: (
                m.header.frame_id == 'base_stabilized' and len(m.ranges) > 0))))
        for typ, topic, callback in topics:
            self.subs.append(self.node.create_subscription(
                typ, topic, callback, qos_profile_sensor_data))
        self.subs.append(self.node.create_subscription(
            DiagnosticArray, '/point_lio/tracking_status',
            lambda msg: self.health.tracking.receive(
                msg, self.node.get_clock().now().nanoseconds),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))

    def _control_status(self, msg):
        import json
        try:
            status = json.loads(msg.data)
            if isinstance(status, dict) and isinstance(status.get('state'), str):
                if self.controller == 'mppi':
                    reasons = status.get('reasons')
                    if not isinstance(reasons, list) or not all(isinstance(r, str) for r in reasons):
                        return
                    self.bridge_faults = [reason for reason in reasons
                                          if reason not in ('fcu_disarmed', 'fcu_mode_mismatch',
                                                            'mission_hold', 'low_battery')]
                    if status['state'] not in ('STANDBY', 'ACTIVE') and not self.bridge_faults:
                        self.bridge_faults = [status['state']]
                self.control_state = status['state']
                self.control_seen = time.monotonic()
        except (ValueError, TypeError):
            pass

    def _goal(self, _msg):
        self.goal_seen = time.monotonic()

    def spin(self):
        self.executor.spin_once(timeout_sec=0.1)
        now = time.monotonic()
        for name, client in self.clients.items():
            future = self.futures.get(name)
            elapsed = now - self.requested_at[name]
            if future is not None:
                if future.done():
                    result = future.result()
                    if result is not None:
                        self.lifecycle[name] = (result.current_state.label, now)
                    del self.futures[name]
                elif elapsed > 3.0:
                    future.cancel()
                    del self.futures[name]
            if name not in self.futures and elapsed > 1.0 and client.service_is_ready():
                self.futures[name] = client.call_async(self.request_type())
                self.requested_at[name] = now

    def snapshot(self, initializing=True, require_control=False):
        from rclpy.time import Time
        now = time.monotonic()
        missing = self.health.evaluate(now, initializing=initializing)
        for name, (state, seen) in self.lifecycle.items():
            if state != 'active' or now - seen > 4.0:
                missing[name] = f'{name}={state}' if now - seen <= 4.0 else f'{name} 状态超时'
        for parent, child in [('camera_init', 'base_link'), ('utm', 'camera_init')]:
            if not self.buffer.can_transform(parent, child, Time()):
                missing[f'tf:{parent}'] = f'缺少 TF {parent} <- {child}'
        if require_control and now - self.control_seen > 2.0:
            missing[self.controller] = f'未收到新鲜 {self.controller.upper()} 控制状态'
        if self.json_missions:
            if 'origin' not in self.health.samples:
                missing['origin'] = '尚未获得 JSON 任务原点'
            if now - self.health.samples.get('mission', (0,))[0] > 2.0:
                missing['mission'] = '未收到任务网关状态'
        if self.controller == 'mppi':
            if require_control and self.bridge_faults:
                missing['bridge'] = 'MPPI 飞控桥异常 ' + ', '.join(self.bridge_faults)
            seen, valid = self.health.samples.get('scan', (0, False))
            if not valid or now - seen > 0.6:
                missing['scan'] = '等待增稳雷达扫描 /perception/scan'
            if self.graph_require_control != require_control or now - self.graph_checked >= 0.5:
                self.graph_errors = self.mppi_connections(require_control)
                if not self.follow_path_connected():
                    self.graph_errors['follow_path'] = '等待 MPPI 的 FollowPath 动作连接'
                self.graph_checked = now
                self.graph_require_control = require_control
            missing.update(self.graph_errors)
        return {
            'ready': not missing, 'waiting_for': missing,
            'fcu': self.health.samples.get('fcu', (None, {}))[1],
            'rtk': self.health.samples.get('rtk', (None, {}))[1],
            'planner': self.lifecycle['planner_server'][0],
            'lifecycle': {key: value[0] for key, value in self.lifecycle.items()},
            'control_state': self.control_state,
            'lio_tracking': {'state': self.health.tracking.state,
                             'blocked_reason': self.health.tracking.reason(now)},
            'ages_s': {k: round(now - v[0], 2)
                       for k, v in self.health.samples.items()},
        }

    def follow_path_connected(self):
        from rclpy.action.graph import (
            get_action_client_names_and_types_by_node, get_action_server_names_and_types_by_node)
        from rclpy.node import NodeNameNonExistentError

        name = '/usv/rolling/follow_path'
        try:
            for lookup, node in [(get_action_client_names_and_types_by_node, 'rolling_mppi'),
                                 (get_action_server_names_and_types_by_node, 'controller_server')]:
                actions = dict(lookup(self.node, node, '/'))
                if 'nav2_msgs/action/FollowPath' not in actions.get(name, []):
                    return False
        except (NodeNameNonExistentError, RuntimeError):
            return False
        return True

    def mppi_connections(self, require_control):
        """Check actual consumers so RViz or a recorder cannot satisfy a missing link."""
        edges = [
            ('/plan', 'geodetic_goal_planner', 'path_to_mpc_bridge'),
            ('/path/reference', 'path_to_mpc_bridge', 'rolling_mppi'),
            ('/usv/rolling/nav', 'controller_server', 'velocity_smoother'),
            ('/usv/rolling/smoothed', 'velocity_smoother', 'collision_monitor'),
            ('/usv/rolling/checked', 'collision_monitor', 'rolling_mppi'),
        ]
        if require_control:
            edges.extend([('/usv/rolling/velocity', 'rolling_mppi', 'usv_fcu_bridge'),
                          ('/mavros/setpoint_velocity/cmd_vel', 'usv_fcu_bridge',
                           'setpoint_velocity')])
        missing = {}
        for topic, producer, consumer in edges:
            publishers = self.node.get_publishers_info_by_topic(topic)
            if len(publishers) != 1 or publishers[0].node_name != producer:
                missing[topic] = f'{topic} 需要由 {producer} 独占发布'
            elif not any(info.node_name == consumer for info in
                         self.node.get_subscriptions_info_by_topic(topic)):
                missing[topic] = f'{consumer} 未订阅 {topic}'
        if self.node.count_publishers('/mavros/rc/override'):
            missing['rc_override'] = '检测到另一个 RC 覆盖控制源'
        return missing

    def cancel(self):
        for _ in range(3):
            self.cancel_pub.publish(self.empty_type())
            self.executor.spin_once(timeout_sec=0.1)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
