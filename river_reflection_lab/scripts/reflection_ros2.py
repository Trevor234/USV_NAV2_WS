#!/usr/bin/env python3
"""Standalone ROS 2 subscriber using sensor-data QoS."""
import argparse
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from river_reflection.core import analyze, draw_result, load_config


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(root / "config/default.yaml"))
    parser.add_argument("--topic", default=None)
    parser.add_argument("--save-first", default=None)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    cfg = load_config(args.config)
    ros = cfg.get("ros", {})
    topic = args.topic or ros.get("image_topic")
    if not topic:
        parser.error("Set --topic to your raw RGB sensor_msgs/Image topic")
    frequency = float(ros.get("process_hz", 2.0))
    if frequency <= 0:
        parser.error("process_hz must be positive")

    class ReflectionNode(Node):
        def __init__(self):
            super().__init__("river_reflection_candidates")
            self.bridge = CvBridge()
            self.last = float("-inf")
            self.last_error = float("-inf")
            self.saved = False
            self.debug = self.create_publisher(
                Image, ros.get("debug_image_topic", "/river_reflection/debug_image"), 1)
            self.statistics = self.create_publisher(
                String, ros.get("statistics_topic", "/river_reflection/statistics"), 1)
            self.subscription = self.create_subscription(
                Image, topic, self.callback, qos_profile_sensor_data)
            self.get_logger().info("Listening on {} at up to {:.2f} processing Hz".format(
                topic, frequency))

        def callback(self, message):
            now = time.monotonic()
            if now - self.last < 1.0 / frequency:
                return
            self.last = now
            try:
                image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
                if args.save_first and not self.saved:
                    import cv2
                    path = Path(args.save_first)
                    path.parent.mkdir(parents=True, exist_ok=True)
                    ok, encoded = cv2.imencode(".png", image)
                    if not ok:
                        raise RuntimeError("Could not encode first frame")
                    encoded.tofile(str(path))
                    self.saved = True
                    self.get_logger().info("Saved first RGB frame: {}".format(path))
                result = analyze(image, cfg["matching"])
                result["stats"].update({
                    "image_stamp_ns": (message.header.stamp.sec * 1000000000
                                       + message.header.stamp.nanosec),
                    "frame_id": message.header.frame_id, "input_topic": topic})
                output = self.bridge.cv2_to_imgmsg(draw_result(image, result), encoding="bgr8")
                output.header = message.header
                self.debug.publish(output)
                self.statistics.publish(String(data=json.dumps(result["stats"], allow_nan=False)))
            except Exception as exc:
                if now - self.last_error > 5.0:
                    self.get_logger().error("Reflection processing failed: {}".format(exc))
                    self.last_error = now

    rclpy.init(args=sys.argv)
    node = ReflectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
