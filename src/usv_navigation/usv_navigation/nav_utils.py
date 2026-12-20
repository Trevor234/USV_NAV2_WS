"""Shared timestamp, quaternion, attitude and GPS validation helpers."""

import math

from .heading_to_imu import _quaternion_from_rpy, _rpy_from_quaternion


def stamp_ns(msg) -> int:
    """Return a ROS message header timestamp in integer nanoseconds."""
    stamp = msg.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def fresh(msg, now_ns: int, limit_s: float) -> bool:
    """Check that a message carries a positive timestamp within [-0.1, limit_s] s."""
    stamp = stamp_ns(msg)
    return stamp > 0 and -0.1 <= (now_ns - stamp) * 1e-9 <= limit_s


def unit_quaternion(q) -> bool:
    """Check that a quaternion has near-unit norm and finite components."""
    values = (q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values):
        return False
    norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
    return 0.99 <= norm_sq <= 1.01


def valid_attitude(msg) -> bool:
    """Validate an FCU/IMU attitude sample in base_link or imu_link."""
    rate = msg.angular_velocity
    return (msg.header.frame_id in ('base_link', 'imu_link')
            and unit_quaternion(msg.orientation)
            and msg.orientation_covariance[0] >= 0
            and msg.angular_velocity_covariance[0] >= 0
            and all(math.isfinite(v) for v in (rate.x, rate.y, rate.z)))


def hull_rotation(q):
    """Roll/pitch rotation removing yaw from an attitude quaternion."""
    roll, pitch = _rpy_from_quaternion(q)
    return _quaternion_from_rpy(roll, pitch, 0.0)


def valid_fix(msg) -> bool:
    """Validate a NavSatFix sample with finite coordinates and covariance."""
    return (msg.header.frame_id in ('base_link', 'gnss_link', 'gps_link')
            and msg.status.status >= 0
            and math.isfinite(msg.altitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
            and all(math.isfinite(v) for v in msg.position_covariance))
