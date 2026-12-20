"""Check the physical frame and covariance of Point-LIO velocity measurements."""

import copy
import math
from pathlib import Path
import sys

import numpy as np
from nav_msgs.msg import Odometry
import pytest
import rclpy

sys.path.insert(0, str(Path(__file__).parents[1]))

from usv_localization.covariance_injector import CovarianceInjector
from usv_localization.rigid_body import (
    quaternion_from_rpy, quaternion_multiply, rotation_matrix)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(copy.deepcopy(msg))


@pytest.fixture
def relay():
    rclpy.init(domain_id=195)
    node = CovarianceInjector()
    node.pub_odom = Publisher()
    node._world_velocity = True
    node._output_child = 'unilidar_imu'
    node.spawn_yaw = 0.0
    yield node
    node.destroy_node()
    rclpy.shutdown()


def sample():
    msg = Odometry()
    msg.header.frame_id = 'camera_init'
    msg.header.stamp.sec = 10
    msg.pose.pose.orientation.z = math.sin(math.pi / 4)
    msg.pose.pose.orientation.w = math.cos(math.pi / 4)
    msg.twist.twist.linear.y = 2.0
    return msg


def test_world_velocity_and_covariance_rotate_to_imu_body(relay):
    msg = sample()
    msg.twist.covariance[0] = 1.0
    msg.twist.covariance[7] = 4.0
    msg.twist.covariance[14] = 9.0
    relay.on_odom(msg)
    out = relay.pub_odom.messages[-1]
    assert out.child_frame_id == 'unilidar_imu'
    assert out.twist.twist.linear.x == pytest.approx(2.0)
    assert out.twist.twist.linear.y == pytest.approx(0.0, abs=1e-12)
    assert out.twist.covariance[0] == pytest.approx(4.0)
    assert out.twist.covariance[7] == pytest.approx(1.0)


def test_invalid_velocity_or_quaternion_never_reaches_filter(relay):
    msg = sample()
    msg.twist.twist.linear.x = float('nan')
    relay.on_odom(msg)
    msg = sample()
    msg.pose.pose.orientation.z = 0.0
    msg.pose.pose.orientation.w = 0.0
    relay.on_odom(msg)
    assert not relay.pub_odom.messages


def test_repeated_timestamp_is_dropped_without_double_rotating_velocity(relay):
    msg = sample()
    relay.on_odom(copy.deepcopy(msg))
    relay.on_odom(copy.deepcopy(msg))
    assert len(relay.pub_odom.messages) == 1


@pytest.mark.parametrize('body_rpy,velocity,omega', [
    ([0., 0., 0.], [1., 0., 0.], [0., 0., 0.]),
    ([0., 0., 1.2], [0., 0., 0.], [0., 0., 0.4]),
    ([0.15, -0.09, -0.7], [1.1, 0.2, -0.1], [0.1, -0.2, 0.3]),
])
def test_real_mount_recovers_boat_centre_pose_and_twist(
        relay, body_rpy, velocity, omega):
    # Generate IMU measurements from a known boat motion. In particular,
    # pure rotation of the boat must NOT become translation of its centre.
    q_bi = quaternion_from_rpy([0., 0., math.pi / 4])
    r_bi = rotation_matrix(q_bi)
    lever = np.array([0., -0.1, -0.00667]) - r_bi @ np.array(
        [0.007698, 0.014655, -0.00667])
    q_wb = quaternion_from_rpy(body_rpy)
    r_wb = rotation_matrix(q_wb)
    q_wi = quaternion_multiply(q_wb, q_bi)
    p_wb = np.array([12., -3., 0.])
    p_wi = p_wb + r_wb @ lever
    v_wi = r_wb @ (np.array(velocity) + np.cross(omega, lever))
    w_i = r_bi.T @ omega
    msg = sample()
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float, p_wi)
    q = msg.pose.pose.orientation
    q.x, q.y, q.z, q.w = map(float, q_wi)
    t = msg.twist.twist
    t.linear.x, t.linear.y, t.linear.z = map(float, v_wi)
    t.angular.x, t.angular.y, t.angular.z = map(float, w_i)
    relay._transform_to_base = True
    relay._output_child = 'base_link'
    relay._imu_position = lever
    relay._imu_rpy = [0., 0., math.pi / 4]
    relay.on_odom(msg)
    out = relay.pub_odom.messages[-1]
    assert out.header.frame_id == 'camera_init'
    assert out.child_frame_id == 'base_link'
    p, q, t = out.pose.pose.position, out.pose.pose.orientation, out.twist.twist
    assert [p.x, p.y, p.z] == pytest.approx(p_wb)
    assert [q.x, q.y, q.z, q.w] == pytest.approx(q_wb, abs=1e-12)
    assert [t.linear.x, t.linear.y, t.linear.z] == pytest.approx(velocity, abs=1e-12)
    assert [t.angular.x, t.angular.y, t.angular.z] == pytest.approx(omega, abs=1e-12)
    for covariance in (out.pose.covariance, out.twist.covariance):
        matrix = np.array(covariance).reshape(6, 6)
        assert np.allclose(matrix, matrix.T)
        assert np.linalg.eigvalsh(matrix).min() > 0
    # Off-centre mounting couples yaw-rate uncertainty into forward speed.
    assert out.twist.covariance[5] != 0.0
