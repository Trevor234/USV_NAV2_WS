#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"

namespace usv_perception
{
struct Point3
{
  float x;
  float y;
  float z;
};

struct WaterFilterConfig
{
  double min_range{0.3};
  double max_range{40.0};
  double hull_min_x{-0.70};
  double hull_max_x{0.90};
  double hull_min_y{-0.50};
  double hull_max_y{0.50};
  double z_min{0.15};
  double z_max{3.0};
  double voxel_size{0.20};
  size_t min_points_per_voxel{2};
};

class WaterCloudFilterBackend
{
public:
  virtual ~WaterCloudFilterBackend() = default;
  virtual const char * backend() const = 0;
  // Points and sensor origin are in base_stabilized. Preserve the input order
  // of all surviving points, including multiple returns within one voxel.
  virtual void filter(
    const std::vector<Point3> & points, Point3 sensor_origin, std::vector<Point3> & output) = 0;
  virtual void filterAndScan(
    const std::vector<Point3> & points, Point3 sensor_origin, std::vector<Point3> & output,
    sensor_msgs::msg::LaserScan & scan) = 0;
};

class CpuWaterCloudFilter final : public WaterCloudFilterBackend
{
public:
  explicit CpuWaterCloudFilter(WaterFilterConfig config, std::size_t bins = 720);

  const char * backend() const override {return "cpu";}
  void filter(
    const std::vector<Point3> & points, Point3 sensor_origin, std::vector<Point3> & output) override;
  void filterAndScan(
    const std::vector<Point3> & points, Point3 sensor_origin, std::vector<Point3> & output,
    sensor_msgs::msg::LaserScan & scan) override;

private:
  WaterFilterConfig config_;
  std::size_t bins_;
};

bool cudaWaterFilterAvailable();
void validateWaterFilterConfig(const WaterFilterConfig & config, std::size_t bins);
std::unique_ptr<WaterCloudFilterBackend> makeWaterCloudFilter(
  WaterFilterConfig config, const std::string & backend, std::size_t max_points,
  std::size_t bins);

}  // namespace usv_perception
