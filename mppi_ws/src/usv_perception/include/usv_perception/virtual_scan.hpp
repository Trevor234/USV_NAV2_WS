#pragma once

#include "sensor_msgs/msg/laser_scan.hpp"
#include "usv_perception/water_cloud_filter_backend.hpp"

namespace usv_perception
{
void setVirtualScanGeometry(
  sensor_msgs::msg::LaserScan & scan, size_t bins, float min_range, float max_range);
sensor_msgs::msg::LaserScan makeVirtualScan(
  const std::vector<Point3> & points, size_t bins, float min_range, float max_range);
}  // namespace usv_perception
