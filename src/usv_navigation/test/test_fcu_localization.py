"""Replay FC telemetry over loopback. No serial devices or actuator nodes."""

import math
import os
import signal
import socket
import struct
import subprocess
import time
from types import SimpleNamespace

from mavros_msgs.msg import GPSRAW
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix

from usv_navigation.fcu_localization import (
    FcuLocalization, fresh, planar_odometry, stamp_ns, valid_attitude, valid_fix)
from usv_navigation.mavlink_rtk_bridge import _encode_v2_message
from usv_navigation.rolling_mppi import RollingMppi


def test_invalid_frames_and_stale_measurements_are_rejected():
    msg = Odometry(child_frame_id='base_link')
    msg.header.frame_id = 'map'
    msg.pose.pose.orientation.w = 0.0
    assert planar_odometry(msg) is None
    msg.pose.pose.orientation.w = 1.0
    msg.pose.pose.position.z = 15.
    msg.twist.twist.angular.z = -0.3
    out = planar_odometry(msg)
    assert out.header.frame_id == 'camera_init' and msg.header.frame_id == 'map'
    assert out.pose.pose.position.z == 0 and msg.pose.pose.position.z == 15
    assert out.twist.twist.angular.z == -0.3
    msg.header.frame_id = 'lio_init'
    assert planar_odometry(msg) is None
    msg.header.frame_id = 'map'
    msg.twist.twist.linear.x = math.nan
    assert planar_odometry(msg) is None
    assert not fresh(msg, 0, 0.5)
    msg.header.stamp.sec = 10
    assert not fresh(msg, 11_000_000_000, 0.5)
    assert not fresh(msg, 9_000_000_000, 0.5)
    imu = Imu()
    imu.header.frame_id = 'base_link'
    imu.orientation.w = 1.0
    assert valid_attitude(imu)
    imu.orientation_covariance[0] = -1.
    assert not valid_attitude(imu)
    fix = NavSatFix()
    fix.header.frame_id = 'gps_link'
    assert not valid_fix(fix)


def test_mppi_gate_expires_when_attitude_or_odometry_stops():
    now = time.monotonic()
    gate = SimpleNamespace(
        path_time=now, scan_time=now, cloud_time=now, last_mission=None,
        attitude_time=now, odom_time=now, tracking=SimpleNamespace(reason=lambda _: ''))
    assert RollingMppi.valid(gate)
    for field in ('odom_time', 'attitude_time', 'cloud_time', 'scan_time'):
        setattr(gate, field, now - 0.7)
        assert not RollingMppi.valid(gate)
        setattr(gate, field, now)


def test_mavros_loopback_to_navigation_and_loss_of_attitude(tmp_path):
    # MAVROS 2.16 uses the ATTITUDE cache for LOCAL_POSITION_NED orientation.
    # Confirm frame IDs, timing, NED -> ENU and body velocity on the actual binary.
    domain = 201
    rclpy.init(domain_id=domain)
    node = FcuLocalization()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        peer.bind(('127.0.0.1', 0))
        target = peer.getsockname()
    command = ['ros2', 'launch', 'usv_navigation', 'addon_mavros.launch.py',
               f'fcu_url:=udp://127.0.0.1:{target[1]}@127.0.0.1:{sock.getsockname()[1]}',
               'gcs_url:=udp://@127.0.0.1:9', 'use_mppi:=true']
    received = {}
    for kind, topic in [(Odometry, '/odometry/filtered'), (NavSatFix, '/gps/fix'),
                        (Imu, '/mavros/imu/data'), (Odometry, '/mavros/local_position/odom'),
                        (NavSatFix, '/mavros/global_position/global'),
                        (GPSRAW, '/mavros/gpsstatus/gps1/raw')]:
        node.create_subscription(kind, topic, lambda msg, t=topic: received.update({t: msg}),
                                 qos_profile_sensor_data)
    log_path = tmp_path / 'loopback.log'
    log = log_path.open('w')
    proc = subprocess.Popen(command, start_new_session=True, stdout=log, stderr=subprocess.STDOUT,
                            env=dict(os.environ, ROS_DOMAIN_ID=str(domain),
                                     ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'))
    seq = 0
    start = time.monotonic()

    def send(mid, crc, fmt, *values):
        nonlocal seq
        payload = struct.pack('<' + fmt, *values)
        sock.sendto(_encode_v2_message(seq, 1, 1, mid, payload, crc), target)
        seq += 1

    def replay(duration, attitude=True, quality=6, until_ready=False):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            assert proc.poll() is None, log_path.read_text()[-1800:]
            ms = 20000 + int((time.monotonic() - start) * 1000)
            send(0, 50, 'IBBBBB', 0, 11, 3, 1, 3, 3)
            send(24, 24, 'QiiiHHHHBBiIIIIH', ms*1000, 312000020, 1230000000,
                 10000, 80, 120, 40, 0, quality, 30, 10000, 20, 50, 40, 5000, 36000)
            if attitude:
                send(30, 39, 'Iffffff', ms, 0., 0., 0., 0., 0., 0.12)
            send(33, 104, 'IiiiihhhH', ms, 312000000, 1230000000, 10000, 0, 40, 0, 0, 0)
            send(32, 185, 'Iffffff', ms, 2., 8., -1., 0.4, 0., 0.)
            end = time.monotonic() + 0.05
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.01)
            if until_ready and '/odometry/filtered' in received and '/gps/fix' in received:
                break

    try:
        replay(16, until_ready=True)
        assert '/odometry/filtered' in received, (list(received), log_path.read_text()[-1800:])
        msg = received['/odometry/filtered']
        assert (msg.header.frame_id, msg.child_frame_id) == ('camera_init', 'base_link')
        assert received['/gps/fix'].latitude == pytest.approx(31.2, abs=1e-8)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        assert (p.x, p.y, p.z) == pytest.approx((8., 2., 0.))
        assert 2 * math.atan2(q.z, q.w) == pytest.approx(math.pi / 2)
        assert msg.twist.twist.linear.x == pytest.approx(0.4)
        assert msg.twist.twist.angular.z == pytest.approx(-0.12)
        replay(0.8, attitude=False)
        cutoff = node.last_odom
        replay(0.35, attitude=False)
        assert node.last_odom == cutoff < stamp_ns(received['/mavros/local_position/odom'])
        replay(0.45)
        assert node.last_odom > cutoff
        replay(0.3, quality=5)
        cutoff = node.last_odom
        replay(0.3, quality=5)
        assert node.last_odom == cutoff
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=5)
        log.close()
        sock.close()
        node.destroy_node()
        rclpy.shutdown()
