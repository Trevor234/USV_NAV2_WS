"""Unit tests for shared timestamp, attitude and GPS validation helpers."""

import math

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Header

from usv_navigation.heading_to_imu import _multiply, _quaternion_from_rpy
from usv_navigation.nav_utils import (
    fresh,
    hull_rotation,
    stamp_ns,
    unit_quaternion,
    valid_attitude,
    valid_fix,
)


def test_stamp_ns_and_freshness_window():
    msg = Imu(header=Header(stamp=Time(sec=10, nanosec=500_000_000)))
    assert stamp_ns(msg) == 10_500_000_000
    assert fresh(msg, 10_800_000_000, 0.5)
    assert fresh(msg, 10_450_000_000, 0.5)  # 50 ms clock skew allowed
    assert not fresh(msg, 11_100_000_000, 0.5)  # stale
    assert not fresh(msg, 10_200_000_000, 0.5)  # >0.1 s in the future
    assert not fresh(Imu(), 10_500_000_000, 0.5)  # zero stamp rejected


def test_unit_quaternion_and_attitude_validation():
    assert unit_quaternion(Quaternion(x=0.0, y=0.0, z=0.0, w=1.0))
    assert not unit_quaternion(Quaternion(x=0.0, y=0.0, z=0.0, w=0.0))
    assert not unit_quaternion(Quaternion(x=math.nan, y=0.0, z=0.0, w=1.0))

    imu = Imu(header=Header(frame_id='base_link'))
    imu.orientation.w = 1.0
    assert valid_attitude(imu)

    imu.header.frame_id = 'imu_link'
    assert valid_attitude(imu)

    imu.header.frame_id = 'lidar_link'
    assert not valid_attitude(imu)

    imu.header.frame_id = 'base_link'
    imu.orientation_covariance[0] = -1.0
    assert not valid_attitude(imu)

    imu.orientation_covariance[0] = 0.0
    imu.angular_velocity.z = float('inf')
    assert not valid_attitude(imu)


def test_hull_rotation_removes_yaw_only():
    q = _quaternion_from_rpy(0.16, -0.07, 1.25)
    level = _quaternion_from_rpy(0.0, 0.0, 1.25)
    deck = _multiply(level, hull_rotation(q))
    assert [deck.x, deck.y, deck.z, deck.w] == pytest.approx([q.x, q.y, q.z, q.w])


def test_valid_fix_accepts_boat_and_gnss_frames_and_rejects_corrupt_data():
    fix = NavSatFix(
        header=Header(frame_id='base_link'),
        status=NavSatStatus(status=NavSatStatus.STATUS_GBAS_FIX),
        latitude=31.2,
        longitude=121.5,
        altitude=5.0,
    )
    assert valid_fix(fix)

    fix.header.frame_id = 'gnss_link'
    assert valid_fix(fix)

    fix.header.frame_id = 'map'
    assert not valid_fix(fix)

    fix.header.frame_id = 'base_link'
    fix.status.status = NavSatStatus.STATUS_NO_FIX
    assert not valid_fix(fix)

    fix.status.status = NavSatStatus.STATUS_FIX
    fix.latitude = 95.0
    assert not valid_fix(fix)

    fix.latitude = 31.2
    fix.position_covariance[0] = math.nan
    assert not valid_fix(fix)
