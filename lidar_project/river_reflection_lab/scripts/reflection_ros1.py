#!/usr/bin/env python3
"""Standalone ROS 1 subscriber; source your existing ROS environment first."""
import argparse
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from river_reflection.core import analyze, draw_result, load_config


def main():
    import rospy
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(root / "config/default.yaml"))
    parser.add_argument("--topic", default=None)
    parser.add_argument("--save-first", default=None,
                        help="Save the first successfully decoded RGB frame as PNG")
    args = parser.parse_args(rospy.myargv()[1:])
    cfg = load_config(args.config)
    ros = cfg.get("ros", {})
    topic = args.topic or ros.get("image_topic")
    if not topic:
        parser.error("Set --topic to your raw RGB sensor_msgs/Image topic")
    frequency = float(ros.get("process_hz", 2.0))
    if frequency <= 0:
        parser.error("process_hz must be positive")
    rospy.init_node("river_reflection_candidates", anonymous=False)
    bridge = CvBridge()
    debug = rospy.Publisher(ros.get("debug_image_topic", "/river_reflection/debug_image"),
                            Image, queue_size=1)
    statistics = rospy.Publisher(ros.get("statistics_topic", "/river_reflection/statistics"),
                                 String, queue_size=1)
    last = [float("-inf")]
    saved = [False]

    def callback(message):
        now = time.monotonic()
        if now - last[0] < 1.0 / frequency:
            return
        last[0] = now
        try:
            image = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            if args.save_first and not saved[0]:
                import cv2
                path = Path(args.save_first)
                path.parent.mkdir(parents=True, exist_ok=True)
                ok, encoded = cv2.imencode(".png", image)
                if not ok:
                    raise RuntimeError("Could not encode first frame")
                encoded.tofile(str(path))
                saved[0] = True
                rospy.loginfo("Saved first RGB frame: %s", path)
            result = analyze(image, cfg["matching"])
            result["stats"].update({"image_stamp_ns": message.header.stamp.to_nsec(),
                                     "frame_id": message.header.frame_id,
                                     "input_topic": topic})
            output = bridge.cv2_to_imgmsg(draw_result(image, result), encoding="bgr8")
            output.header = message.header
            debug.publish(output)
            statistics.publish(String(data=json.dumps(result["stats"], allow_nan=False)))
        except Exception as exc:
            rospy.logerr_throttle(5.0, "Reflection processing failed: %s", exc)

    rospy.Subscriber(topic, Image, callback, queue_size=1, buff_size=16 * 1024 * 1024)
    rospy.loginfo("Listening on %s at up to %.2f processing Hz", topic, frequency)
    rospy.spin()


if __name__ == "__main__":
    main()
