#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "usv_perception/water_cloud_filter_backend.hpp"

namespace usv_perception
{
namespace
{
using Cloud = sensor_msgs::msg::PointCloud2;

std::optional<std::array<size_t, 3>> xyzOffsets(const Cloud & cloud)
{
  using sensor_msgs::msg::PointField;
  std::array<size_t, 3> offsets{};
  constexpr std::array<const char *, 3> names{"x", "y", "z"};
  for (size_t i = 0; i < names.size(); ++i) {
    const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
        [&](const PointField & f) {return f.name == names[i];});
    if (field == cloud.fields.end() || field->datatype != PointField::FLOAT32 || field->count < 1 ||
      static_cast<uint64_t>(field->offset) + sizeof(float) > cloud.point_step)
    {
      return std::nullopt;
    }
    offsets[i] = field->offset;
  }
  if (static_cast<uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
    static_cast<uint64_t>(cloud.height) * cloud.row_step > cloud.data.size())
  {
    return std::nullopt;
  }
  return offsets;
}

float readFloat(const uint8_t * data, bool swapped)
{
  std::array<uint8_t, sizeof(float)> bytes{};
  std::memcpy(bytes.data(), data, bytes.size());
  if (swapped) {
    std::reverse(bytes.begin(), bytes.end());
  }
  float value;
  std::memcpy(&value, bytes.data(), bytes.size());
  return value;
}
}  // namespace

class WaterCloudFilterNode : public rclcpp::Node
{
public:
  WaterCloudFilterNode()
  : Node("water_cloud_filter_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    config_.min_range = declare_parameter("min_range", config_.min_range);
    config_.max_range = declare_parameter("max_range", config_.max_range);
    config_.hull_min_x = declare_parameter("hull_min_x", config_.hull_min_x);
    config_.hull_max_x = declare_parameter("hull_max_x", config_.hull_max_x);
    config_.hull_min_y = declare_parameter("hull_min_y", config_.hull_min_y);
    config_.hull_max_y = declare_parameter("hull_max_y", config_.hull_max_y);
    config_.z_min = declare_parameter("z_min", config_.z_min);
    config_.z_max = declare_parameter("z_max", config_.z_max);
    config_.voxel_size = declare_parameter("voxel_size", config_.voxel_size);
    const auto min_points = declare_parameter("min_points_per_voxel", 2);
    const auto bins = declare_parameter("scan_bins", 720);
    tf_tolerance_ = declare_parameter("tf_tolerance", 0.12);
    allow_latest_ = declare_parameter("allow_latest_tf", false);
    const auto topic = declare_parameter<std::string>("input_topic", "/lidar/points");
    if (bins < 2 || bins > 36000 || min_points <= 0 ||
      !std::isfinite(tf_tolerance_) || tf_tolerance_ < 0.0)
    {
      throw std::invalid_argument("Invalid scan, voxel count or TF parameters");
    }
    config_.min_points_per_voxel = min_points;
    bins_ = bins;
    const auto backend = declare_parameter<std::string>("backend", "auto");
    const auto max_points = declare_parameter("max_points", 131072);
    if (max_points <= 0) {
      throw std::invalid_argument("max_points must be positive");
    }
    backend_ = makeWaterCloudFilter(config_, backend, max_points, bins_);
    leveled_.reserve(max_points);
    obstacles_.reserve(max_points);
    scan_.ranges.resize(bins_);
    RCLCPP_INFO(get_logger(), "Using %s water cloud filter", backend_->backend());
    cloud_pub_ = create_publisher<Cloud>("/perception/obstacles_cloud", rclcpp::SensorDataQoS());
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      "/perception/scan", rclcpp::SensorDataQoS());
    cloud_sub_ = create_subscription<Cloud>(
      topic, rclcpp::SensorDataQoS().keep_last(2), [this](const Cloud & cloud) {process(cloud);});
  }

private:
  void process(const Cloud & cloud)
  {
    const auto offsets = xyzOffsets(cloud);
    if (!offsets || cloud.header.frame_id.empty() || cloud.header.stamp.sec < 0 ||
      cloud.header.stamp.nanosec >= 1000000000 ||
      (cloud.header.stamp.sec == 0 && cloud.header.stamp.nanosec == 0))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid input cloud metadata");
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    const rclcpp::Time stamp(cloud.header.stamp, get_clock()->get_clock_type());
    try {
      tf = tf_buffer_.lookupTransform(
        "base_stabilized", cloud.header.frame_id, stamp,
        rclcpp::Duration::from_seconds(tf_tolerance_));
    } catch (const tf2::TransformException & e) {
      if (!allow_latest_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what());
        return;
      }
      try {
        tf = tf_buffer_.lookupTransform("base_stabilized", cloud.header.frame_id, tf2::TimePointZero);
      } catch (const tf2::TransformException & fallback_error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", fallback_error.what());
        return;
      }
    }

    tf2::Transform transform;
    tf2::fromMsg(tf.transform, transform);
    const auto origin = transform.getOrigin();
    const uint16_t endian_test = 1;
    const bool host_big_endian = *reinterpret_cast<const uint8_t *>(&endian_test) == 0;
    const bool swapped = host_big_endian != cloud.is_bigendian;
    leveled_.clear();
    leveled_.reserve(static_cast<size_t>(cloud.width) * cloud.height);
    for (size_t row = 0; row < cloud.height; ++row) {
      for (size_t col = 0; col < cloud.width; ++col) {
        const auto * bytes = cloud.data.data() + row * cloud.row_step + col * cloud.point_step;
        const auto x = readFloat(bytes + (*offsets)[0], swapped);
        const auto y = readFloat(bytes + (*offsets)[1], swapped);
        const auto z = readFloat(bytes + (*offsets)[2], swapped);
        if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
          const auto p = transform * tf2::Vector3(x, y, z);
          leveled_.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()),
            static_cast<float>(p.z())});
        }
      }
    }

    try {
      backend_->filterAndScan(leveled_,
        {static_cast<float>(origin.x()), static_cast<float>(origin.y()),
          static_cast<float>(origin.z())}, obstacles_, scan_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what());
      return;
    }

    Cloud output;
    output.header = cloud.header;
    output.header.frame_id = "base_stabilized";
    output.height = 1;
    output.is_dense = true;
    output.is_bigendian = host_big_endian;
    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2Fields(
      3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(obstacles_.size());
    // An empty vector must not be passed to PointCloud2Iterator.
    if (!obstacles_.empty()) {
      sensor_msgs::PointCloud2Iterator<float> x(output, "x"), y(output, "y"), z(output, "z");
      for (const auto p : obstacles_) {
        *x = p.x;
        *y = p.y;
        *z = p.z;
        ++x;
        ++y;
        ++z;
      }
    }
    scan_.header = output.header;
    cloud_pub_->publish(output);
    scan_pub_->publish(scan_);
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  WaterFilterConfig config_;
  std::unique_ptr<WaterCloudFilterBackend> backend_;
  std::vector<Point3> leveled_;
  std::vector<Point3> obstacles_;
  sensor_msgs::msg::LaserScan scan_;
  size_t bins_{720};
  double tf_tolerance_{0.12};
  bool allow_latest_{false};
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
};
}  // namespace usv_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<usv_perception::WaterCloudFilterNode>());
  rclcpp::shutdown();
  return 0;
}
