/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/

#include "unitree_lidar_ros2.h"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<UnitreeLidarSDKNode>(rclcpp::NodeOptions());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  // The vendor example requires runParse() >= 1500 Hz. A 1 ms ROS timer
  // capped it at 1000 Hz even before callback scheduling/publication costs.
  // The serial SDK already waits for incoming bytes: continuously drain it
  // and service ROS callbacks periodically, without an extra timer delay.
  auto next_spin = std::chrono::steady_clock::now();
  while (rclcpp::ok()) {
    node->read_and_publish();
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_spin && rclcpp::ok()) {
      executor.spin_some();
      next_spin = now + std::chrono::milliseconds(5);
    }
  }
  executor.remove_node(node);
  rclcpp::shutdown();
  return 0;
}

