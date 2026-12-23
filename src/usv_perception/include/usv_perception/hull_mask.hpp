#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Transform.hpp"

namespace usv_perception
{
class HullMask
{
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Field = sensor_msgs::msg::PointField;
  using Offsets = std::array<size_t, 3>;

public:
  HullMask(
    const std::vector<double> & xyz, const std::vector<double> & rpy,
    const std::vector<double> & boxes)
  {
    const auto finite = [](double v) {return std::isfinite(v);};
    if (xyz.size() != 3 || rpy.size() != 3 ||
      !std::all_of(xyz.begin(), xyz.end(), finite) || !std::all_of(rpy.begin(), rpy.end(), finite))
    {
      throw std::invalid_argument("lidar_xyz and lidar_rpy each require three finite values");
    }
    if (boxes.empty() || boxes.size() % 6 || !std::all_of(boxes.begin(), boxes.end(), finite)) {
      throw std::invalid_argument("boxes requires one or more groups of six finite bounds");
    }
    for (size_t i = 0; i < boxes.size(); i += 6) {
      const Box box{boxes[i], boxes[i + 1], boxes[i + 2], boxes[i + 3], boxes[i + 4], boxes[i + 5]};
      if (box.xmin > box.xmax || box.ymin > box.ymax || box.zmin > box.zmax) {
        throw std::invalid_argument("Hull mask box minimum exceeds maximum");
      }
      boxes_.push_back(box);
    }
    tf2::Quaternion rotation;
    rotation.setRPY(rpy[0], rpy[1], rpy[2]);
    base_from_lidar_.setRotation(rotation);
    base_from_lidar_.setOrigin(tf2::Vector3(xyz[0], xyz[1], xyz[2]));
  }

  void filter(const Cloud & input, Cloud & output) const
  {
    if (&input == &output) {throw std::invalid_argument("Hull mask needs a separate output cloud");}
    const auto offsets = xyzOffsets(input);
    const uint16_t endian_test = 1;
    const bool host_big_endian = *reinterpret_cast<const uint8_t *>(&endian_test) == 0;
    const bool swapped = host_big_endian != input.is_bigendian;

    output.header = input.header;
    output.fields = input.fields;
    output.is_bigendian = input.is_bigendian;
    output.is_dense = input.is_dense;
    output.point_step = input.point_step;
    output.height = 1;
    output.width = 0;
    output.data.resize(static_cast<size_t>(input.width) * input.height * input.point_step);
    for (size_t row = 0; row < input.height && input.width; ++row) {
      const auto * point = input.data.data() + row * input.row_step;
      for (size_t col = 0; col < input.width; ++col, point += input.point_step) {
        const tf2::Vector3 xyz(
          readFloat(point + offsets[0], swapped), readFloat(point + offsets[1], swapped),
          readFloat(point + offsets[2], swapped));
        if (!std::isfinite(xyz.x()) || !std::isfinite(xyz.y()) || !std::isfinite(xyz.z()) ||
          masked(base_from_lidar_ * xyz))
        {
          continue;
        }
        // Only classify in base_link. Preserve the original LiDAR coordinates,
        // time, ring, vendor fields and padding used by downstream consumers.
        std::memcpy(output.data.data() + output.width * input.point_step, point, input.point_step);
        ++output.width;
      }
    }
    output.row_step = output.width * output.point_step;
    output.data.resize(output.row_step);
  }

private:
  struct Box
  {
    double xmin, xmax, ymin, ymax, zmin, zmax;
  };

  bool masked(const tf2::Vector3 & p) const
  {
    for (const auto & b : boxes_) {
      if (p.x() >= b.xmin && p.x() <= b.xmax && p.y() >= b.ymin && p.y() <= b.ymax &&
        p.z() >= b.zmin && p.z() <= b.zmax)
      {
        return true;
      }
    }
    return false;
  }

  static Offsets xyzOffsets(const Cloud & cloud)
  {
    const uint64_t packed_row = static_cast<uint64_t>(cloud.width) * cloud.point_step;
    if (!cloud.height || !cloud.point_step || packed_row > cloud.row_step ||
      static_cast<uint64_t>(cloud.row_step) * cloud.height != cloud.data.size() ||
      packed_row * cloud.height > std::numeric_limits<uint32_t>::max())
    {
      throw std::invalid_argument("Invalid PointCloud2 dimensions or data size");
    }
    constexpr std::array<const char *, 3> names{"x", "y", "z"};
    Offsets offsets{cloud.point_step, cloud.point_step, cloud.point_step};
    for (const auto & f : cloud.fields) {
      // PointField encodings INT8 through FLOAT64 (ROS 2 Jazzy).
      constexpr std::array<uint64_t, 9> sizes{0, 1, 1, 2, 2, 4, 4, 4, 8};
      if (!f.datatype || f.datatype >= sizes.size() || !f.count ||
        f.offset + sizes[f.datatype] * f.count > cloud.point_step)
      {
        throw std::invalid_argument("Invalid PointCloud2 field: " + f.name);
      }
      const auto it = std::find(names.begin(), names.end(), f.name);
      if (it == names.end()) {continue;}
      auto & offset = offsets[it - names.begin()];
      if (f.datatype != Field::FLOAT32 || f.count != 1 || offset != cloud.point_step) {
        throw std::invalid_argument("Expected unique scalar FLOAT32 field: " + f.name);
      }
      for (const auto other : offsets) {
        if (f.offset < other + sizeof(float) && other < f.offset + sizeof(float)) {
          throw std::invalid_argument("Overlapping PointCloud2 coordinates");
        }
      }
      offset = f.offset;
    }
    if (std::find(offsets.begin(), offsets.end(), cloud.point_step) != offsets.end()) {
      throw std::invalid_argument("Missing PointCloud2 XYZ field");
    }
    return offsets;
  }

  static float readFloat(const uint8_t * bytes, bool swapped)
  {
    float value;
    std::memcpy(&value, bytes, sizeof(value));
    if (swapped) {
      auto * data = reinterpret_cast<uint8_t *>(&value);
      std::reverse(data, data + sizeof(value));
    }
    return value;
  }

  tf2::Transform base_from_lidar_;
  std::vector<Box> boxes_;
};
}  // namespace usv_perception
