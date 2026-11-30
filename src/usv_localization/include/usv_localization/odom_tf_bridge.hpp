#pragma once

#include <array>
#include <optional>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace usv_localization
{
struct OdomUpdate
{
  nav_msgs::msg::Odometry odometry;
  geometry_msgs::msg::TransformStamped base;
  geometry_msgs::msg::TransformStamped stabilized;
  std::array<double, 3> rpy;
};

// map_from_odom is a rigid transform. If provided, IMU data must already be
// expressed for base_link, with orientation referenced to an ENU world.
std::optional<OdomUpdate> convertOdometry(
  const nav_msgs::msg::Odometry & input, const geometry_msgs::msg::Transform & map_from_odom,
  const sensor_msgs::msg::Imu * imu = nullptr);

bool validImu(const sensor_msgs::msg::Imu & imu);
}  // namespace usv_localization
