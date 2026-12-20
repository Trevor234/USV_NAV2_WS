#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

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

// Compute base_link -> base_stabilized (roll/pitch removal preserving yaw)
// directly from an IMU sample at its own timestamp for high-rate tilt leveling.
std::optional<geometry_msgs::msg::TransformStamped> stabilizedTransformFromImu(
  const sensor_msgs::msg::Imu & imu);

// Build a full 3D FCU pose for mapping consumers (e.g. boat_mapper) without
// projecting Z or tilt to zero.
std::optional<nav_msgs::msg::Odometry> buildMappingOdometry(
  const nav_msgs::msg::Odometry & input, const std::string & frame_id = "map",
  const std::string & child_frame_id = "base_hull");

bool validImu(const sensor_msgs::msg::Imu & imu);
bool validFix(const sensor_msgs::msg::NavSatFix & fix);
bool rtkGateSatisfied(
  uint8_t fix_type, uint16_t yaw_cdeg, bool require_rtk_fixed, bool require_dual_antenna_yaw);
}  // namespace usv_localization
