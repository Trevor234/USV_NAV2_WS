"""Publish an explicitly synthetic stationary pose for a fixed LiDAR preview."""

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu


class FixedBenchPose(Node):
    """Hold the preview at its origin; never estimate or simulate boat motion."""

    def __init__(self, **kwargs):
        super().__init__('fixed_bench_pose', **kwargs)
        if self.context.get_domain_id() != 194:
            self.destroy_node()
            raise RuntimeError('Fixed pose preview requires isolated ROS_DOMAIN_ID=194')
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.source_pub = self.create_publisher(Odometry, '/bench/fixed_odometry', 10)
        self.imu_pub = self.create_publisher(Imu, '/bench/fixed_imu', 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().warning(
            'FIXED-ORIGIN PREVIEW: odometry/heading are synthetic; no physical '
            'localization or vehicle motion is represented. Keep the LiDAR fixed.')

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'camera_init'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.0
        for index in (0, 7, 14, 21, 28, 35):
            odom.pose.covariance[index] = 0.0001
            odom.twist.covariance[index] = 0.0001
        self.odom_pub.publish(odom)
        self.source_pub.publish(odom)
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'base_link'
        imu.orientation.w = 1.0
        imu.linear_acceleration.z = 9.81
        self.imu_pub.publish(imu)


def main(args=None):
    rclpy.init(args=args)
    node = FixedBenchPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
