"""Rigid mounting conversions for IMU odometry and boat-centre motion."""

import math

import numpy as np


def quaternion_multiply(a, b):
    """Return the Hamilton product of x, y, z, w quaternions."""
    av, bv = np.asarray(a[:3]), np.asarray(b[:3])
    return np.r_[a[3] * bv + b[3] * av + np.cross(av, bv),
                 a[3] * b[3] - np.dot(av, bv)]


def quaternion_from_rpy(rpy):
    """Return the body-to-parent quaternion for roll, pitch and yaw in radians."""
    roll, pitch, yaw = np.asarray(rpy) / 2.0
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy,
                     cr * cp * cy + sr * sp * sy])


def rotation_matrix(q):
    """Return the rotation matrix of a nonzero x, y, z, w quaternion."""
    x, y, z, w = np.asarray(q) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def skew(vector):
    """Return the matrix that takes the cross product with vector."""
    x, y, z = vector
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def odometry_to_base(msg, imu_position, imu_rpy):
    """Convert an IMU pose and IMU-body twist to the boat base in place.

    Mount is T_base_imu. Input linear/angular velocity must already be in IMU
    axes. T_world_base = T_world_imu * inverse(T_base_imu). The origin shift
    also removes omega cross lever-arm velocity; rotation alone is insufficient.
    """
    pose, twist = msg.pose.pose, msg.twist.twist
    q = pose.orientation
    q_wi = np.array([q.x, q.y, q.z, q.w])
    q_wi /= np.linalg.norm(q_wi)
    q_bi = quaternion_from_rpy(imu_rpy)
    r_bi = rotation_matrix(q_bi)
    q_wb = quaternion_multiply(q_wi, q_bi * [-1., -1., -1., 1.])
    r_wb = rotation_matrix(q_wb)
    lever = np.asarray(imu_position, dtype=float)
    p = pose.position
    point = np.array([p.x, p.y, p.z]) - r_wb @ lever
    p.x, p.y, p.z = map(float, point)
    q.x, q.y, q.z, q.w = map(float, q_wb)

    omega = r_bi @ np.array([
        twist.angular.x, twist.angular.y, twist.angular.z])
    velocity = r_bi @ np.array([
        twist.linear.x, twist.linear.y, twist.linear.z]) - np.cross(omega, lever)
    twist.linear.x, twist.linear.y, twist.linear.z = map(float, velocity)
    twist.angular.x, twist.angular.y, twist.angular.z = map(float, omega)

    # Pose orientation errors are fixed-axis/world-frame errors. Moving the
    # reference point couples orientation uncertainty into position uncertainty.
    pose_jac = np.eye(6)
    pose_jac[:3, 3:] = skew(r_wb @ lever)
    pose_cov = np.asarray(msg.pose.covariance).reshape(6, 6)
    msg.pose.covariance = (pose_jac @ pose_cov @ pose_jac.T).ravel().tolist()
    twist_jac = np.zeros((6, 6))
    twist_jac[:3, :3] = r_bi
    twist_jac[:3, 3:] = skew(lever) @ r_bi
    twist_jac[3:, 3:] = r_bi
    twist_cov = np.asarray(msg.twist.covariance).reshape(6, 6)
    msg.twist.covariance = (twist_jac @ twist_cov @ twist_jac.T).ravel().tolist()
