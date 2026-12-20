#!/usr/bin/env python3
"""Read-only interpreter and ROS bridge checks."""
import importlib
import os
import sys


def main():
    print("Python:", sys.executable)
    print("Python version:", sys.version.split()[0])
    print("ROS_VERSION:", os.environ.get("ROS_VERSION", "not sourced"))
    print("ROS_DISTRO:", os.environ.get("ROS_DISTRO", "not sourced"))
    failed = False
    for name in ["numpy", "cv2", "yaml", "cv_bridge"]:
        try:
            module = importlib.import_module(name)
            print("OK", name, getattr(module, "__version__", ""))
            if name == "cv2" and not hasattr(module, "SIFT_create"):
                raise RuntimeError("SIFT_create is unavailable")
            if name == "cv_bridge":
                import numpy as np
                bridge = module.CvBridge()
                source = np.zeros((8, 8, 3), dtype=np.uint8)
                message = bridge.cv2_to_imgmsg(source, encoding="bgr8")
                restored = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
                if restored.shape != source.shape or restored.dtype != source.dtype:
                    raise RuntimeError("cv_bridge round-trip failed")
                print("OK cv_bridge image round-trip")
        except Exception as exc:
            failed = True
            print("FAIL", name, str(exc))
    version = os.environ.get("ROS_VERSION")
    ros_module = {"1": "rospy", "2": "rclpy"}.get(version)
    if ros_module:
        try:
            importlib.import_module(ros_module)
            print("OK", ros_module)
        except Exception as exc:
            failed = True
            print("FAIL", ros_module, str(exc))
    else:
        failed = True
        print("FAIL source the existing ROS environment before checking live nodes")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
