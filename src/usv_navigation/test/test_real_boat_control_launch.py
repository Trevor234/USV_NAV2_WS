"""Verify the new control launch on an isolated domain without any FC link."""

import json
import os
import signal
import subprocess
import time

from geometry_msgs.msg import PoseStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from mavros_msgs.msg import OverrideRCIn, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import Float64MultiArray, MultiArrayDimension, String


def test_real_control_waits_for_manual_arming_with_valid_path(tmp_path):
    context = Context()
    rclpy.init(context=context, domain_id=205)
    node = Node('real_control_launch_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    statuses, overrides, requests = [], [], []
    node.create_subscription(String, '/mpc/status',
                             lambda m: statuses.append(json.loads(m.data)), 10)
    node.create_subscription(OverrideRCIn, '/mavros/rc/override', overrides.append, 10)

    def service(request, response):
        requests.append(request)
        return response

    node.create_service(CommandBool, '/mavros/cmd/arming', service)
    node.create_service(SetMode, '/mavros/set_mode', service)
    state_pub = node.create_publisher(State, '/mavros/state', 10)
    tracking_pub = node.create_publisher(DiagnosticArray, '/point_lio/tracking_status',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    odom_pub = node.create_publisher(Odometry, '/odometry/filtered', qos_profile_sensor_data)
    path_pub = node.create_publisher(NavPath, '/path/reference', 10)
    profile_pub = node.create_publisher(Float64MultiArray, '/path/reference_profile', 10)
    state = State(connected=True, armed=False, mode='HOLD')
    odom = Odometry()
    odom.header.frame_id = 'camera_init'
    odom.child_frame_id = 'base_link'
    odom.pose.pose.orientation.w = 1.
    path = NavPath()
    path.header.frame_id = 'camera_init'
    for index in range(11):
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = index * .5
        pose.pose.orientation.w = 1.
        path.poses.append(pose)
    profile = Float64MultiArray()
    for index in range(11):
        profile.data.extend([0. if index == 10 else 1., 0., 0., index * .5])
    profile.layout.dim = [MultiArrayDimension(), MultiArrayDimension()]
    params = AsyncParameterClient(node, '/mode_manager_node')
    future = None
    log_path = tmp_path / 'control_launch.log'
    with log_path.open('w') as stream:
        process = subprocess.Popen(
            ['ros2', 'launch', 'usv_navigation', 'real_boat_control.launch.py'],
            env=dict(os.environ, ROS_DOMAIN_ID='205',
                     ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),
            stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 15.
        disarmed_seen = None
        while time.monotonic() < deadline:
            assert process.poll() is None, log_path.read_text()[-4000:]
            state_pub.publish(state)
            tracking = DiagnosticArray()
            tracking.header.stamp = node.get_clock().now().to_msg()
            tracking.status = [DiagnosticStatus(name='point_lio/tracking', level=bytes([0]), values=[
                KeyValue(key='state', value='TRACKING'), KeyValue(key='pose_valid', value='true'),
                KeyValue(key='map_update_allowed', value='true')])]
            tracking_pub.publish(tracking)
            odom.header.stamp = node.get_clock().now().to_msg()
            odom_pub.publish(odom)
            path.header.stamp = odom.header.stamp
            profile.layout.dim[0].label = f'stamp_sec:{path.header.stamp.sec}'
            profile.layout.dim[1].label = f'stamp_nanosec:{path.header.stamp.nanosec}'
            path_pub.publish(path)
            profile_pub.publish(profile)
            executor.spin_once(timeout_sec=.05)
            if future is None and params.services_are_ready():
                future = params.get_parameters(['auto_arm', 'auto_mode_switch'])
            if any(s.get('standby_reason') == 'disarmed' for s in statuses):
                disarmed_seen = disarmed_seen or time.monotonic()
            if (disarmed_seen and time.monotonic() - disarmed_seen > 1.5 and
                    future is not None and future.done()):
                break
        assert disarmed_seen is not None, log_path.read_text()[-4000:]
        assert any(s['profile_synced'] and s['profile_sync_reason'] == 'stamp_match'
                   for s in statuses if s.get('standby_reason') == 'disarmed')
        assert future is not None and future.done() and future.result()
        assert all(not p.bool_value for p in future.result().values)
        assert requests == []
        assert all(s['state'] == 'STANDBY' for s in statuses)
        assert all(all(c in (0, 65535) for c in m.channels) for m in overrides)
        assert node.count_publishers('/mavros/state') == 1
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
