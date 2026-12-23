"""Exercise real mapping and C++ odom_tf_bridge_node with synthetic scans."""

import json
import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry, Path as RosPath
import numpy as np
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster

from usv_localization.rigid_body import quaternion_from_rpy, quaternion_multiply, rotation_matrix
from usv_navigation.nav_utils import stamp_ns


def quat(q):
    return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])


def header(frame, ns):
    return Header(frame_id=frame, stamp=rclpy.time.Time(nanoseconds=ns).to_msg())


def xyz(msg):
    return point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'])


def test_lio_fcu_switch_and_map_export(tmp_path):
    """Reject a bad local estimate, re-anchor after recovery, and pause on origin reset."""
    domain = 182
    mapper_prefix = Path(get_package_prefix('my_mapping_launcher'))
    mapper_binary = mapper_prefix / 'lib/my_mapping_launcher/boat_mapper'
    mapper_config = mapper_prefix / 'share/my_mapping_launcher/config/boat_mapper.yaml'
    bridge_binary = (
        Path(get_package_prefix('usv_localization'))
        / 'lib/usv_localization/odom_tf_bridge_node'
    )
    rclpy.init(args=[], domain_id=domain)
    node = rclpy.create_node('boat_mapper_integration_test')
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state_pub = node.create_publisher(State, '/mavros/state', 10)
    imu_pub = node.create_publisher(Imu, '/mavros/imu/data', 10)
    fcu_odom_pub = node.create_publisher(Odometry, '/mavros/local_position/odom', 10)
    fcu_gps_pub = node.create_publisher(NavSatFix, '/mavros/global_position/global', 10)
    raw = node.create_publisher(PointCloud2, '/lidar/points', 10)
    registered = node.create_publisher(PointCloud2, '/cloud_registered', 10)
    estimate = node.create_publisher(Odometry, '/aft_mapped_to_init', 10)
    guard = node.create_publisher(DiagnosticArray, '/point_lio/tracking_status', latched)
    save = node.create_client(Trigger, '/usv/mapping/save')
    clouds, poses, maps, paths, states, gated_gps, fcu_3d = [], [], [], [], [], [], []
    for topic, kind, items, qos in [
            ('cloud', PointCloud2, clouds, 10), ('pose', PoseStamped, poses, 10),
            ('map', PointCloud2, maps, latched), ('path', RosPath, paths, latched)]:
        node.create_subscription(kind, '/usv/mapping/' + topic, items.append, qos)
    node.create_subscription(String, '/usv/mapping/status',
                             lambda m: states.append(json.loads(m.data)), latched)
    node.create_subscription(NavSatFix, '/gps/fix', gated_gps.append, 10)
    node.create_subscription(Odometry, '/odometry/fcu_3d', fcu_3d.append, 10)
    static_tf = StaticTransformBroadcaster(node)
    mount_q = quaternion_from_rpy([0., 0., -np.pi / 4])
    mount_r = rotation_matrix(mount_q)
    lidar_offset = np.array([0., 0.1, -0.00667])
    imu_offset = lidar_offset - mount_r @ np.array([0.007698, 0.014655, -0.00667])
    mounts = [TransformStamped(header=Header(frame_id='base_link'), child_frame_id='base_hull')]
    mounts[0].transform.rotation.w = 1.0
    for child, offset in [('lidar_link', lidar_offset), ('lidar_imu_link', imu_offset)]:
        tf = TransformStamped(header=Header(frame_id='base_hull'), child_frame_id=child)
        tf.transform.rotation = quat(mount_q)
        t = tf.transform.translation
        t.x, t.y, t.z = offset
        mounts.append(tf)
    static_tf.sendTransform(mounts)
    fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate(('x', 'y', 'z', 'time'))]
    landmarks = np.array([[25.04, 2.14, 4.41], [18.54, -3.58, 6.31], [14.12, -9.21, 3.19]])
    start = np.array([11.2, -5.5, 3.3])
    msg_time = 0
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    bridge_log = (tmp_path / 'bridge.log').open('w')
    bridge_proc = subprocess.Popen(
        [str(bridge_binary), '--ros-args',
         '-p', 'publish_mapping_odom:=true',
         '-p', 'require_fcu_connected_for_mapping:=true',
         '-p', 'publish_imu_stabilized_tf:=true',
         '-p', 'publish_gated_gps_fix:=true'],
        env=env, stdout=bridge_log, stderr=subprocess.STDOUT)
    mapper_log = (tmp_path / 'mapper.log').open('w')
    proc = subprocess.Popen(
        [str(mapper_binary), '--ros-args', '--params-file', str(mapper_config),
         '-p', 'join_wait_s:=0.14', '-p', f'save_directory:={tmp_path}'],
        env=env, stdout=mapper_log, stderr=subprocess.STDOUT)

    def wait(condition, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            assert proc.poll() is None and bridge_proc.poll() is None
            rclpy.spin_once(node, timeout_sec=0.01)
        pytest.fail(
            f'status={states[-3:]} clouds={len(clouds)} fcu_3d={len(fcu_3d)} '
            f'mapper={(tmp_path / "mapper.log").read_text()[-1200:]} '
            f'bridge={(tmp_path / "bridge.log").read_text()[-600:]}')

    def spin_brief(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)

    def frame(index, quality, lio_origin=0., fcu_bias=0., connected=True, expect=True,
              end_only=False):
        nonlocal msg_time
        step_ns = 15625000 if end_only else 20000000
        interval = 330000000 if end_only else 80000000
        wait(lambda: node.get_clock().now().nanoseconds > msg_time + interval)
        state_pub.publish(State(connected=connected))
        spin_brief(0.03)
        end = node.get_clock().now().nanoseconds - 15000000
        msg_time = end
        goal = start + np.array([0.06*index, 0., 0.01*index])
        samples = []
        sent_fcu = 0
        fcu_before = len(fcu_3d)
        for i in range(3):
            ns = end - (2-i)*step_ns
            p = goal - np.array([0.02*(2-i), 0., 0.01*(2-i)])
            q = quaternion_from_rpy([0.06, -0.04, 0.25 + 0.05*i])
            r = rotation_matrix(q)
            samples.append([*(mount_r.T @ (r.T @ (landmarks[i]-p) - lidar_offset)),
                            i * step_ns * 1e-9])
            if i == 2 or (i == 0 and not end_only):
                imu_pub.publish(Imu(header=header('base_link', ns), orientation=quat(q)))
                odom = Odometry(header=header('map', ns), child_frame_id='base_link')
                v = odom.pose.pose.position
                v.x, v.y, v.z = p + [fcu_bias, 0., 0.]
                odom.pose.pose.orientation = quat(q)
                fcu_odom_pub.publish(odom)
                sent_fcu += 1
        # Publish raw global fix without RTK_FIXED; gated /gps/fix must stay locked.
        fcu_gps_pub.publish(NavSatFix(
            header=header('base_link', end),
            status=NavSatStatus(status=NavSatStatus.STATUS_FIX),
            latitude=31.2, longitude=121.5, altitude=5.0))
        if connected:
            wait(lambda: len(fcu_3d) >= fcu_before + sent_fcu, timeout=2.0)

        message = point_cloud2.create_cloud(
            header('lidar_link', end - 2*step_ns), fields, samples)
        previous = len(clouds)
        raw.publish(message)
        raw.publish(message)  # a transport duplicate must never add another frame
        if quality is not None:
            q_lio = quaternion_from_rpy([0., 0., -0.6])
            rotation = rotation_matrix(q_lio)
            shift = np.array([lio_origin, 12., -1.])
            local = Odometry(header=header('lio_init', end), child_frame_id='base_link_lio')
            v = local.pose.pose.position
            v.x, v.y, v.z = rotation @ (goal + r @ imu_offset) + shift
            local.pose.pose.orientation = quat(quaternion_multiply(
                q_lio, quaternion_multiply(q, mount_q)))
            valid = quality == 'TRACKING'
            values = {'state': quality, 'pose_valid': str(valid).lower(),
                      'map_update_allowed': str(valid).lower(),
                      'last_assessment_stamp': f'{end * 1e-9:.6f}'}
            health = DiagnosticStatus(
                name='point_lio/tracking', level=bytes([0 if valid else 1]),
                values=[KeyValue(key=k, value=v) for k, v in values.items()])
            guard.publish(DiagnosticArray(header=local.header, status=[health]))
            registered.publish(point_cloud2.create_cloud_xyz32(
                local.header, landmarks @ rotation.T + shift))
            estimate.publish(local)
        if not expect:
            return
        wait(lambda: len(clouds) > previous and len(poses) > previous)
        assert len(clouds) == len(poses) == previous + 1
        assert stamp_ns(clouds[-1]) == stamp_ns(poses[-1])
        assert abs(stamp_ns(poses[-1]) - end) <= 2
        msg_time = stamp_ns(poses[-1])
        assert clouds[-1].header.frame_id == poses[-1].header.frame_id == 'map'
        p = poses[-1].pose.position
        assert [p.x, p.y, p.z] == pytest.approx(goal, abs=2e-5)
        assert xyz(clouds[-1]) == pytest.approx(landmarks, abs=2e-5)

    try:
        publishers = (state_pub, imu_pub, fcu_odom_pub, fcu_gps_pub,
                      raw, registered, estimate, guard)
        wait(lambda: all(p.get_subscription_count() for p in publishers)
             and save.service_is_ready() and states, 8.)
        frame(0, 'TRACKING')
        wait(lambda: states and states[-1]['source'] == 'POINT_LIO')
        frame(1, 'TRACKING', fcu_bias=0.15)
        frame(2, 'DEGRADED', lio_origin=80.)
        wait(lambda: states[-1]['reason'] == 'lio_quality')
        assert states[-1]['source'] == 'FCU'
        frame(3, 'TRACKING', lio_origin=50.)
        wait(lambda: states[-1]['reason'] == 'lio_rejoining')
        frame(4, 'TRACKING', lio_origin=50.)
        frame(5, 'TRACKING', lio_origin=50.)
        wait(lambda: states[-1]['source'] == 'POINT_LIO')
        frame(6, 'TRACKING', lio_origin=150.)
        wait(lambda: states[-1]['reason'] == 'lio_fcu_disagreement')
        frame(7, None)
        wait(lambda: states[-1]['source'] == 'FCU' and states[-1]['stamp_ns'] == msg_time)
        # Map and path arrive on independent subscriptions. Wait for both headers
        # before checking the timestamp of the last pose in this snapshot.
        wait(lambda: maps and paths and stamp_ns(maps[-1]) == stamp_ns(paths[-1]) == msg_time)
        assert maps[-1].width == len(landmarks)
        assert stamp_ns(paths[-1].poses[-1]) == msg_time
        assert states[-1]['lio_scans'] == 3 and states[-1]['fcu_scans'] == 5
        assert not gated_gps  # No RTK_FIXED supplied; gated /gps/fix stays locked.
        result = save.call_async(Trigger.Request())
        wait(result.done)
        assert result.result().success
        pcd = Path(result.result().message)
        assert pcd.parent == tmp_path
        payload = pcd.read_bytes().split(b'DATA binary\n', 1)[1]
        saved = np.frombuffer(payload, dtype='<f4').reshape(-1, 3)
        assert len(saved) == len(landmarks)
        for target in landmarks:
            assert min(np.linalg.norm(saved - target, axis=1)) < 2e-5
        frame(8, 'LOST', connected=False, expect=False)
        wait(lambda: states[-1]['reason'] == 'no_synchronized_pose')
        assert len(clouds) == 8
        frame(9, 'DEGRADED')
        wait(lambda: states[-1]['source'] == 'FCU')
        frame(10, 'TRACKING', end_only=True, expect=False)
        wait(lambda: states[-1]['reason'] == 'no_synchronized_pose')
        assert len(clouds) == 9 and states[-1]['lio_scans'] == 3
        frame(11, 'LOST', fcu_bias=200., expect=False)
        wait(lambda: states[-1]['reason'] == 'fcu_pose_jump_restart_mapping')
        assert len(clouds) == 9
    finally:
        for child in (proc, bridge_proc):
            child.terminate()
        for child in (proc, bridge_proc):
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=5)
        mapper_log.close()
        bridge_log.close()
        node.destroy_node()
        rclpy.try_shutdown()
