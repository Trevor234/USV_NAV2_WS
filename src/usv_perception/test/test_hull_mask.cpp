#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "usv_perception/hull_mask.hpp"

namespace
{
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
using Point = std::array<float, 3>;
using usv_perception::HullMask;

const std::vector<double> zero{0, 0, 0};
const std::vector<double> hull{-0.25, 0.25, -0.25, 0.25, -0.25, 0.25};

Cloud makeCloud(const std::vector<Point> & points, std::uint32_t rows = 1)
{
  Cloud cloud;
  cloud.header.frame_id = "lidar_link";
  cloud.header.stamp.sec = 123;
  cloud.header.stamp.nanosec = 456789;
  cloud.width = points.size() / rows;
  cloud.height = rows;
  cloud.point_step = 24;
  cloud.row_step = cloud.width * cloud.point_step + (rows > 1 ? 8 : 0);
  for (const auto name : {"x", "y", "z", "intensity", "time", "ring"}) {
    Field field;
    field.name = name;
    field.offset = cloud.fields.size() * 4;
    field.datatype = field.name == "ring" ? Field::UINT16 : Field::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
  }
  cloud.data.resize(cloud.row_step * rows, 0xff);
  for (std::size_t i = 0; i < points.size(); ++i) {
    auto * record = cloud.data.data() + (i / cloud.width) * cloud.row_step +
      (i % cloud.width) * cloud.point_step;
    // Distinguish even the unused bytes at the end of each point.
    std::fill_n(record, cloud.point_step, static_cast<std::uint8_t>(i + 1));
    std::memcpy(record, points[i].data(), 3 * sizeof(float));
  }
  return cloud;
}

TEST(HullMask, PreservesNearbyAndOverheadReturnsAcrossPaddedRows)
{
  const HullMask mask(zero, zero, {
    -0.25, 0.25, -0.25, 0.25, -0.25, 0.25,
    0.6, 0.8, -0.2, -0.1, -0.1, 0.1});
  const Cloud input = makeCloud({
    {0.25f, 0, 0}, {0.251f, 0, 0}, {0.7f, -0.15f, 0},
    {0, 0, 2}, {0, -0.25f, 0.25f}, {3, 2, 1}}, 2);
  Cloud output;
  mask.filter(input, output);
  EXPECT_EQ(output.header, input.header);
  EXPECT_EQ(output.fields, input.fields);
  EXPECT_EQ(output.is_bigendian, input.is_bigendian);
  EXPECT_EQ(output.is_dense, input.is_dense);
  EXPECT_EQ(output.point_step, input.point_step);
  EXPECT_EQ(output.height, 1u);
  EXPECT_EQ(output.width, 3u);
  EXPECT_EQ(output.row_step, 3 * input.point_step);
  std::vector<std::uint8_t> expected;
  const auto offsets = {input.point_step, input.row_step, input.row_step + 2 * input.point_step};
  for (const auto offset : offsets) {
    const auto begin = input.data.begin() + offset;
    expected.insert(expected.end(), begin, begin + input.point_step);
  }
  EXPECT_EQ(output.data, expected);
}

TEST(HullMask, RotatesThenTranslatesOnlyForTheMaskDecision)
{
  constexpr double half_pi = 1.5707963267948966;
  // Roll then yaw maps (1, 2, 3) to (3, 1, 2), then the translation gives (4, 3, 5).
  const HullMask mask({1, 2, 3}, {half_pi, 0, half_pi}, {3.9, 4.1, 2.9, 3.1, 4.9, 5.1});
  const Cloud input = makeCloud({{1, 2, 3}, {4, 3, 5}});
  Cloud output;
  mask.filter(input, output);
  EXPECT_EQ(output.width, 1u);
  EXPECT_EQ(output.data, std::vector<std::uint8_t>(
      input.data.begin() + input.point_step, input.data.end()));
}

TEST(HullMask, ClearsOutputWhenNoValidReturnsRemain)
{
  const HullMask mask(zero, zero, hull);
  Cloud output = makeCloud({{1, 2, 3}});
  mask.filter(makeCloud({{0.1f, 0, 0}, {-0.25f, 0.25f, 0.25f}}), output);
  EXPECT_EQ(output.width, 0u);
  EXPECT_EQ(output.row_step, 0u);
  EXPECT_TRUE(output.data.empty());
  mask.filter(makeCloud({
    {0, 0, std::numeric_limits<float>::infinity()},
    {0, std::numeric_limits<float>::quiet_NaN(), 1}}), output);
  EXPECT_EQ(output.width, 0u);
  EXPECT_TRUE(output.data.empty());
}

TEST(HullMask, RejectsInvalidExtrinsicsAndBoxes)
{
  EXPECT_THROW(HullMask({0, 0}, zero, hull), std::invalid_argument);
  EXPECT_THROW(HullMask(zero, {0, 0}, hull), std::invalid_argument);
  EXPECT_THROW(HullMask(zero, zero, {}), std::invalid_argument);
  EXPECT_THROW(HullMask(zero, zero, {1, 2, 3}), std::invalid_argument);
  EXPECT_THROW(HullMask(zero, zero, {1, -1, 0, 1, 0, 1}), std::invalid_argument);
}

TEST(HullMask, RejectsMalformedClouds)
{
  const HullMask mask(zero, zero, hull);
  const Cloud valid = makeCloud({{1, 2, 3}});
  Cloud input = valid, output;
  input.fields[0].name = "missing_x";
  EXPECT_THROW(mask.filter(input, output), std::invalid_argument);
  input = valid;
  input.fields[1].datatype = Field::UINT32;
  EXPECT_THROW(mask.filter(input, output), std::invalid_argument);
  input = valid;
  input.fields[0].count = 2;
  EXPECT_THROW(mask.filter(input, output), std::invalid_argument);
  input = valid;
  input.fields[3].name = "x";
  EXPECT_THROW(mask.filter(input, output), std::invalid_argument);
  input = valid;
  input.fields[2].offset = input.point_step;
  EXPECT_THROW(mask.filter(input, output), std::invalid_argument);
  input = valid;
  input.fields[1].offset = input.fields[0].offset;
  EXPECT_THROW(mask.filter(input, output), std::invalid_argument);
  input = valid;
  input.data.pop_back();
  EXPECT_THROW(mask.filter(input, output), std::invalid_argument);
}
}  // namespace
