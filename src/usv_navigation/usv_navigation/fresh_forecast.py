"""Forward only fresh, strictly increasing forecast timestamps to Nav2."""
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
import rclpy


class FreshForecast(Node):
    def __init__(self):
        super().__init__('fresh_forecast')
        self.output = self.create_publisher(PointCloud2,
            '/usv/dynamic_obstacle_cloud_fresh', qos_profile_sensor_data)
        self.subscription = self.create_subscription(PointCloud2,
            '/usv/dynamic_obstacle_cloud', self.receive, qos_profile_sensor_data)
        self.high_water = 0

    def receive(self, msg):
        t = msg.header.stamp
        if t.sec < 0 or not 0 <= t.nanosec < 1000000000:
            return
        stamp = t.sec * 1000000000 + t.nanosec
        now = self.get_clock().now().nanoseconds
        # Never rewrite timestamps or reset the high-water mark implicitly.
        # A backward /clock jump fails closed until the timeline catches up.
        if stamp <= self.high_water or not 0 <= now - stamp <= 500000000:
            return
        self.high_water = stamp
        self.output.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FreshForecast()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
