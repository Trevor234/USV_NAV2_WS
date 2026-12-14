"""Exercise both compiled MPC controllers without a flight controller."""

import json
import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from geometry_msgs.msg import PoseStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry, Path as NavPath
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import Float64, Float64MultiArray, MultiArrayDimension, String


@pytest.mark.parametrize('package,guarded', [
    ('usv_mpc_cpp', False), ('usv_mpc_kinematic_cpp', False), ('usv_mpc_cpp', True)])
def test_compiled_controller_rejects_mismatch_and_stale_reference(package, guarded, tmp_path):
    try:
        prefix = get_package_prefix(package)
    except PackageNotFoundError:
        pytest.skip('Build and source USV_MCP/usv_mpc_ws to test the controller')
    executable = Path(prefix) / 'lib' / package / 'mpc_node'
    assert executable.is_file(), 'Rebuild the copied MPC workspace before use'
    env = dict(os.environ, ROS_DOMAIN_ID='192', ROS_LOCALHOST_ONLY='1')
    libs = [str(Path.home() / 'acados/lib'),
            str(Path.home() / '.local/lib/python3.12/site-packages/casadi')]
    env['LD_LIBRARY_PATH'] = ':'.join(libs + [env.get('LD_LIBRARY_PATH', '')])
    args = [str(executable), '--ros-args',
            '-p', 'path_frame:=camera_init', '-p', 'strict_frame_check:=true',
            '-p', 'require_profile:=true', '-p', 'path_timeout_s:=0.8',
            '-p', 'require_fcu_state:=false', '-p', 'velocity_topic:=/test/velocity',
            '-p', 'output_mode:=vrx_thrust',
            '-p', 'vrx_left_thrust_topic:=/test/left_thrust',
            '-p', 'vrx_right_thrust_topic:=/test/right_thrust']
    if guarded:
        args += ['-p', 'require_lio_tracking:=true', '-p', 'lio_tracking_timeout_s:=0.5']
    context = Context()
    rclpy.init(context=context, domain_id=192)
    node = Node('mpc_contract_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    odom_pub = node.create_publisher(Odometry, '/mavros/local_position/odom',
                                     qos_profile_sensor_data)
    path_pub = node.create_publisher(NavPath, '/path/reference', 10)
    profile_pub = node.create_publisher(Float64MultiArray, '/path/reference_profile', 10)
    tracking_pub = node.create_publisher(DiagnosticArray, '/point_lio/tracking_status',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    statuses = []
    thrusts = []
    node.create_subscription(Float64, '/test/left_thrust',
                             lambda m: thrusts.append((time.monotonic(), m.data)), 10)
    node.create_subscription(Float64, '/test/right_thrust',
                             lambda m: thrusts.append((time.monotonic(), m.data)), 10)
    node.create_subscription(String, '/mpc/status',
                             lambda msg: statuses.append(json.loads(msg.data)), 10)
    odom = Odometry()
    odom.header.frame_id = 'camera_init'
    odom.child_frame_id = 'base_link'
    odom.pose.pose.orientation.w = 1.0
    path = NavPath()
    path.header.frame_id = 'camera_init'
    for i in range(11):
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = i * 0.5
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    profile = Float64MultiArray()
    for i in range(11):
        profile.data.extend([0.0 if i == 10 else 1.0, 0.0, 0.0, i * 0.5])

    def stamp_new_plan():
        stamp = node.get_clock().now().to_msg()
        path.header.stamp = stamp
        profile.layout.dim = [MultiArrayDimension(label=f'stamp_sec:{stamp.sec}'),
                              MultiArrayDimension(label=f'stamp_nanosec:{stamp.nanosec}')]

    log = (tmp_path / f'{package}.log').open('w+')
    process = subprocess.Popen(args, env=env, stdout=log, stderr=subprocess.STDOUT)

    def wait_for(predicate, send_path=None, send_profile=None, tracking_state='TRACKING'):
        statuses.clear()
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            assert process.poll() is None, (tmp_path / f'{package}.log').read_text()
            odom.header.stamp = node.get_clock().now().to_msg()
            odom_pub.publish(odom)
            if guarded and tracking_state is not None:
                msg = DiagnosticArray()
                msg.header.stamp = node.get_clock().now().to_msg()
                valid = tracking_state == 'TRACKING'
                msg.status = [DiagnosticStatus(name='point_lio/tracking', level=bytes([0 if valid else 1]),
                    values=[KeyValue(key='state', value=tracking_state),
                            KeyValue(key='pose_valid', value=str(valid).lower()),
                            KeyValue(key='map_update_allowed', value=str(valid).lower())])]
                tracking_pub.publish(msg)
            if send_path is not None:
                path_pub.publish(send_path)
            if send_profile is not None:
                profile_pub.publish(send_profile)
            executor.spin_once(timeout_sec=0.05)
            if any(predicate(s) for s in statuses):
                return
        pytest.fail(f'No expected MPC status; last statuses: {statuses[-3:]}')

    def standby(reason):
        return lambda s: s.get('standby_reason') == reason

    try:
        if guarded:
            wait_for(standby('lio_tracking_missing'), tracking_state=None)
        odom.header.frame_id = 'wrong_frame'
        wait_for(standby('no_odom'))
        odom.header.frame_id = 'camera_init'
        stamp_new_plan()
        path.header.frame_id = 'wrong_frame'
        wait_for(standby('no_path'), send_path=path)
        path.header.frame_id = 'camera_init'
        path.poses[0].pose.orientation.w = 0.0
        wait_for(standby('no_path'), send_path=path)
        path.poses[0].pose.orientation.w = 1.0
        wait_for(standby('profile_not_synced'), send_path=path)
        wait_for(lambda s: s['state'] == 'ACTIVE', send_path=path, send_profile=profile)
        profile.layout.dim[0].label = f'stamp_sec:{path.header.stamp.sec + 1}'
        wait_for(standby('profile_not_synced'), send_path=path, send_profile=profile)
        profile.layout.dim[0].label = f'stamp_sec:{path.header.stamp.sec}'
        wait_for(lambda s: s['state'] == 'ACTIVE', send_path=path, send_profile=profile)
        wait_for(standby('path_timeout'))
        wait_for(lambda s: s['state'] == 'ACTIVE', send_path=path, send_profile=profile)
        wait_for(standby('no_path'), send_path=NavPath())
        if guarded:
            # Odometry stays fresh throughout. Neither EKF nor repeated paths
            # may bypass the independent Point-LIO health requirement.
            wait_for(lambda s: s['state'] == 'ACTIVE', send_path=path, send_profile=profile)
            wait_for(standby('lio_tracking_DEGRADED'), path, profile, 'DEGRADED')
            blocked_since = time.monotonic()
            while time.monotonic() - blocked_since < 0.6:
                wait_for(standby('lio_tracking_DEGRADED'), path, profile, 'DEGRADED')
            assert thrusts and abs(thrusts[-1][1]) < 1e-12
            assert not any(abs(value) > 1e-12 for at, value in thrusts
                           if at > blocked_since + 0.2)
            wait_for(standby('no_path'))  # Recovery still needs a new reference.
            stamp_new_plan()
            wait_for(lambda s: s['state'] == 'ACTIVE', path, profile)
            wait_for(standby('lio_tracking_stale'), path, profile, None)
            wait_for(standby('no_path'))
            # Replaying the buffered path/profile after recovery must not restart motion.
            for _ in range(3):
                wait_for(standby('no_path'), path, profile)
                assert all(s['state'] != 'ACTIVE' for s in statuses)
            stamp_new_plan()
            wait_for(lambda s: s['state'] == 'ACTIVE', path, profile)
            wait_for(standby('lio_tracking_LOST_restart_required'), path, profile, 'LOST')
            wait_for(standby('lio_tracking_LOST_restart_required'), path, profile, 'TRACKING')
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        log.close()
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
