#!/usr/bin/env python3
"""Feed Fossen MPPI thrust straight to Gazebo, gated by Nav2 velocity safety."""

import math

from geometry_msgs.msg import TwistStamped, Vector3Stamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


def stamp(msg):
    return rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds


def moving(msg):
    return abs(msg.twist.linear.x) > 1e-5 or abs(msg.twist.angular.z) > 1e-5


class SimMppiThrust(Node):
    def __init__(self):
        super().__init__('sim_mppi_thrust')
        self.forward = self.declare_parameter('T_max_forward', 25.0).value
        self.reverse = self.declare_parameter('T_max_reverse', 25.0).value
        self.nav = self.thrust = self.safe = self.smooth = None
        self.scale = 0.0
        self.left = self.create_publisher(Float64, '/usv/thrust/left', 1)
        self.right = self.create_publisher(Float64, '/usv/thrust/right', 1)
        self.create_subscription(Vector3Stamped, '/usv/mppi_thrust', self.on_thrust, 1)
        self.create_subscription(TwistStamped, '/cmd_vel_nav', self.on_nav, 1)
        self.create_subscription(TwistStamped, '/cmd_vel_smoothed', self.on_smooth, 5)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_safe, 5)
        self.create_timer(0.025, self.tick)

    def fresh(self, msg, now):
        return (msg is not None and msg.header.frame_id == 'base_link' and
                0 < stamp(msg) <= now and now - stamp(msg) <= 200_000_000)

    def on_nav(self, msg):
        self.nav = msg
        if not moving(msg):
            self.send(0.0, 0.0)

    def on_thrust(self, msg):
        self.thrust = msg

    def on_smooth(self, msg):
        self.smooth = msg
        self.update_scale()

    def on_safe(self, msg):
        self.safe = msg
        if not moving(msg):
            self.scale = 0.0
            self.send(0.0, 0.0)
        else:
            self.update_scale()

    def update_scale(self):
        if self.safe and self.smooth and stamp(self.safe) == stamp(self.smooth):
            before = math.hypot(self.smooth.twist.linear.x, self.smooth.twist.angular.z)
            after = math.hypot(self.safe.twist.linear.x, self.safe.twist.angular.z)
            self.scale = min(1.0, after / before) if before > 1e-5 else 0.0

    def send(self, left, right):
        self.left.publish(Float64(data=left))
        self.right.publish(Float64(data=right))

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if (all(self.fresh(msg, now) for msg in (self.nav, self.thrust, self.safe, self.smooth))
                and moving(self.nav) and moving(self.safe)
                and abs(stamp(self.thrust) - stamp(self.nav)) < 100_000_000):
            left, right = self.thrust.vector.x, self.thrust.vector.y
            if -self.reverse <= left <= self.forward and -self.reverse <= right <= self.forward:
                self.send(left * self.scale, right * self.scale)
                return
        self.send(0.0, 0.0)


def main():
    rclpy.init()
    node = SimMppiThrust()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
