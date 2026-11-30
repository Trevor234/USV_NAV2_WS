#include "usv_perception/water_cloud_filter_backend.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>

#include "usv_perception/virtual_scan.hpp"
#include "usv_perception/water_filter_math.hpp"

namespace usv_perception
{
#ifdef USV_PERCEPTION_USE_CUDA
bool cudaWaterDevicePresent();
std::unique_ptr<WaterCloudFilterBackend> makeCudaWaterCloudFilter(
  WaterFilterConfig config, std::size_t max_points, std::size_t bins);
#endif

namespace
{
struct VoxelHash
{
  size_t operator()(Voxel key) const {return voxelHash(key);}
};

void fillVirtualScan(
  const std::vector<Point3> & points, std::size_t bins, float min_range, float max_range,
  sensor_msgs::msg::LaserScan & scan)
{
  setVirtualScanGeometry(scan, bins, min_range, max_range);
  scan.ranges.assign(bins, std::numeric_limits<float>::infinity());
  const auto step = scanStep(bins);
  for (const auto p : points) {
    const float distance = scanRange(p);
    if (!std::isfinite(distance) || distance < min_range || distance > max_range) {continue;}
    const auto index = scanIndex(p, bins, step);
    scan.ranges[index] = std::min(scan.ranges[index], distance);
  }
}
}  // namespace

void validateWaterFilterConfig(const WaterFilterConfig & c, std::size_t bins)
{
  const std::array<double, 9> values{c.min_range, c.max_range, c.hull_min_x, c.hull_max_x,
    c.hull_min_y, c.hull_max_y, c.z_min, c.z_max, c.voxel_size};
  if (!std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);}) ||
    c.min_range < 0.0 || c.min_range >= c.max_range || c.hull_min_x > c.hull_max_x ||
    c.hull_min_y > c.hull_max_y || c.z_min > c.z_max || c.voxel_size <= 0.0 ||
    c.max_range / c.voxel_size > 1e12 || c.min_points_per_voxel == 0 || bins < 2 || bins > 36000)
  {
    throw std::invalid_argument("Invalid water cloud filter configuration");
  }
}

CpuWaterCloudFilter::CpuWaterCloudFilter(WaterFilterConfig config, std::size_t bins)
: config_(config), bins_(bins)
{
  validateWaterFilterConfig(config, bins);
}

void CpuWaterCloudFilter::filter(
  const std::vector<Point3> & points, Point3 origin, std::vector<Point3> & output)
{
  output.clear();
  if (!finite(origin)) {return;}
  const auto & c = config_;
  const double x = std::fmod(origin.x, c.voxel_size);
  const double y = std::fmod(origin.y, c.voxel_size);
  const double z = std::fmod(origin.z, c.voxel_size);
  const auto key = [&](Point3 p) {return voxelKey(p, origin, x, y, z, c.voxel_size);};
  std::unordered_map<Voxel, size_t, VoxelHash> counts;
  output.reserve(points.size());
  for (const auto p : points) {
    if (!passes(p, origin, c)) {continue;}
    output.push_back(p);
    ++counts[key(p)];
  }
  output.erase(
    std::remove_if(output.begin(), output.end(), [&](Point3 p) {
      return counts.at(key(p)) < c.min_points_per_voxel;
    }), output.end());
}

void CpuWaterCloudFilter::filterAndScan(
  const std::vector<Point3> & points, Point3 origin, std::vector<Point3> & output,
  sensor_msgs::msg::LaserScan & scan)
{
  filter(points, origin, output);
  fillVirtualScan(output, bins_, config_.min_range, config_.max_range, scan);
}

void setVirtualScanGeometry(
  sensor_msgs::msg::LaserScan & scan, size_t bins, float min_range, float max_range)
{
  if (bins < 2) {throw std::invalid_argument("A virtual scan requires at least two bins");}
  const double step = scanStep(bins);
  scan.angle_min = -scan_pi;
  scan.angle_increment = step;
  scan.angle_max = -scan_pi + (bins - 1) * step;
  scan.range_min = min_range;
  scan.range_max = max_range;
}

sensor_msgs::msg::LaserScan makeVirtualScan(
  const std::vector<Point3> & points, size_t bins, float min_range, float max_range)
{
  sensor_msgs::msg::LaserScan scan;
  fillVirtualScan(points, bins, min_range, max_range, scan);
  return scan;
}

bool cudaWaterFilterAvailable()
{
#ifdef USV_PERCEPTION_USE_CUDA
  return cudaWaterDevicePresent();
#else
  return false;
#endif
}

std::unique_ptr<WaterCloudFilterBackend> makeWaterCloudFilter(
  WaterFilterConfig config, const std::string & backend, std::size_t max_points,
  std::size_t bins)
{
  if (backend != "cpu" && backend != "cuda" && backend != "auto") {
    throw std::invalid_argument("Unknown water filter backend: " + backend);
  }
  if (max_points == 0 || max_points > 4000000) {
    throw std::invalid_argument("Invalid water filter point capacity");
  }
#ifdef USV_PERCEPTION_USE_CUDA
  if (backend == "cuda" || (backend == "auto" && cudaWaterFilterAvailable())) {
    return makeCudaWaterCloudFilter(config, max_points, bins);
  }
#endif
  if (backend == "cuda") {throw std::runtime_error("CUDA water filter is unavailable");}
  return std::make_unique<CpuWaterCloudFilter>(config, bins);
}
}  // namespace usv_perception
