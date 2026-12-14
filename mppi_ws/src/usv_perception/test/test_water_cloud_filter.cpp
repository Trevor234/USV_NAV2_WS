#include <cmath>
#include <limits>
#include <random>

#include "gtest/gtest.h"
#include "tf2/LinearMath/Transform.hpp"
#include "usv_perception/virtual_scan.hpp"

using namespace usv_perception;

TEST(WaterCloudFilter, LevelWaterAndPreserveObstacleReturns)
{
  tf2::Quaternion tilt;
  tilt.setRPY(0.261799387799, -0.174532925199, 0.0);
  const tf2::Transform leveled_from_lidar(tilt, tf2::quatRotate(tilt, {0.15, 0.0, 0.45}));
  const auto lidar_from_leveled = leveled_from_lidar.inverse();
  std::vector<Point3> leveled;
  for (const auto p : {tf2::Vector3(4.04, 1.08, 0.0), tf2::Vector3(4.06, 1.08, 0.0),
      tf2::Vector3(0.61, 0.01, 0.3), tf2::Vector3(0.62, 0.02, 0.3),
      tf2::Vector3(2.01, -1.01, 0.3), tf2::Vector3(5.05, 2.05, 0.51),
      tf2::Vector3(5.08, 2.07, 0.55), tf2::Vector3(5.1, 2.09, 0.58)})
  {
    const auto measured = lidar_from_leveled * p;
    const auto restored = leveled_from_lidar * measured;
    leveled.push_back({static_cast<float>(restored.x()), static_cast<float>(restored.y()),
      static_cast<float>(restored.z())});
  }
  leveled.push_back({std::numeric_limits<float>::infinity(), 1.0f, 1.0f});
  CpuWaterCloudFilter filter(WaterFilterConfig{});
  std::vector<Point3> output;
  const auto sensor = leveled_from_lidar.getOrigin();
  filter.filter(leveled,
    {static_cast<float>(sensor.x()), static_cast<float>(sensor.y()),
      static_cast<float>(sensor.z())}, output);
  ASSERT_EQ(output.size(), 3u);
  EXPECT_FLOAT_EQ(output[0].x, 5.05f);
  EXPECT_FLOAT_EQ(output[1].x, 5.08f);
  EXPECT_FLOAT_EQ(output[2].x, 5.10f);
}

TEST(WaterCloudFilter, ScanUsesNearestReturnAndWrapsPi)
{
  const auto scan = makeVirtualScan(
    {{4, 0, 1}, {2, 0.006f, 1}, {0, 3, 1}, {-5, 0, 1}}, 360, 0.3f, 40.0f);
  EXPECT_NEAR(scan.ranges[180], std::hypot(2.0f, 0.006f), 1e-6);
  EXPECT_NEAR(scan.angle_min + 270 * scan.angle_increment, std::atan2(3.0, 0.0), 1e-6);
  EXPECT_FLOAT_EQ(scan.ranges[270], 3.0f);
  EXPECT_FLOAT_EQ(scan.ranges[0], 5.0f);
  EXPECT_TRUE(std::isinf(scan.ranges[179]));
}

TEST(WaterCloudFilter, CudaMatchesCpuPointsAndScan)
{
  if (!cudaWaterFilterAvailable()) {GTEST_SKIP() << "CUDA build/device unavailable";}
  constexpr std::size_t bins = 720, size = 100003;
  auto cpu = makeWaterCloudFilter({}, "cpu", size, bins);
  auto gpu = makeWaterCloudFilter({}, "cuda", size, bins);
  std::mt19937 random(91);
  std::uniform_real_distribution<float> xy(-42.0f, 42.0f), z(-0.6f, 3.4f);
  std::vector<Point3> points{
    {NAN, 0, 1}, {INFINITY, 2, 1}, {0.0f, 0, 0.2f}, {-41, 0, 1},
    {-3, 0.0f, 0.5f}, {-3, -0.0f, 0.5f}, {5.01f, 0, 1}, {5.04f, 0, 1},
    {3.02f, -0.0f, 0.5f}, {3.03f, 0.0f, 0.51f}};
  while (points.size() < size) {points.push_back({xy(random), xy(random), z(random)});}
  for (const auto origin : {Point3{0.35f, -0.07f, 0.46f}, Point3{0, 0, 0}, Point3{NAN, 0, 0}}) {
    std::vector<Point3> a, b;
    sensor_msgs::msg::LaserScan sa, sb;
    cpu->filterAndScan(points, origin, a, sa);
    gpu->filterAndScan(points, origin, b, sb);
    ASSERT_EQ(a.size(), b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
      EXPECT_FLOAT_EQ(a[i].x, b[i].x);
      EXPECT_FLOAT_EQ(a[i].y, b[i].y);
      EXPECT_FLOAT_EQ(a[i].z, b[i].z);
    }
    EXPECT_FLOAT_EQ(sa.angle_min, sb.angle_min);
    EXPECT_FLOAT_EQ(sa.angle_max, sb.angle_max);
    EXPECT_FLOAT_EQ(sa.angle_increment, sb.angle_increment);
    EXPECT_FLOAT_EQ(sa.range_min, sb.range_min);
    EXPECT_FLOAT_EQ(sa.range_max, sb.range_max);
    ASSERT_EQ(sb.ranges.size(), bins);
    for (std::size_t i = 0; i < bins; ++i) {
      if (std::isinf(sa.ranges[i])) {
        EXPECT_EQ(sa.ranges[i], sb.ranges[i]) << i;
      } else {
        EXPECT_NEAR(sa.ranges[i], sb.ranges[i], 9.99e-5) << i;
      }
    }
  }
  points.resize(77);
  std::vector<Point3> a, b;
  gpu->filter(points, {}, a);
  cpu->filter(points, {}, b);
  EXPECT_EQ(a.size(), b.size());
}
