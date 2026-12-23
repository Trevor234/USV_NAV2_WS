#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "usv_perception/guard_scan.hpp"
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
    if (field == cloud.fields.end() || field->datatype != PointField::FLOAT32 || field->count != 1 ||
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
    compensate_tilt_ = declare_parameter("pointwise_tilt_compensation", false);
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
    auto backend_config = config_;
    if (compensate_tilt_) {
      validateWaterFilterConfig(config_, bins_);
      // Mask the hull once in physical deck axes, before leveling. A second
      // rectangle in level axes would remove nearby obstacles when tilted.
      // No finite float coordinate can intersect this disabled interval.
      backend_config.hull_min_x = backend_config.hull_max_x = std::numeric_limits<double>::max();
    }
    backend_ = makeWaterCloudFilter(backend_config, backend, max_points, bins_);
    if (compensate_tilt_) {point_times_.reserve(max_points);}
    leveled_.reserve(max_points);
    obstacles_.reserve(max_points);
    scan_.ranges.resize(bins_);
    RCLCPP_INFO(get_logger(), "Using %s water cloud filter", backend_->backend());
    cloud_pub_ = create_publisher<Cloud>("/perception/obstacles_cloud", rclcpp::SensorDataQoS());
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      "/perception/scan", rclcpp::SensorDataQoS());
    const double memory_s = declare_parameter("guard_memory_s", 0.0);
    if (memory_s != 0.0) {
      guard_.emplace(bins_, memory_s);
      guard_scan_.ranges.reserve(bins_);
      guard_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
        "/perception/guard_scan", rclcpp::SensorDataQoS());
    }
    cloud_sub_ = create_subscription<Cloud>(
      topic, rclcpp::SensorDataQoS().keep_last(2), [this](const Cloud & cloud) {process(cloud);});
  }

private:
  void readPointTimes(
    const Cloud & cloud, const std::array<size_t, 3> & offsets, bool swapped)
  {
    point_times_.clear();
    using sensor_msgs::msg::PointField;
    const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
        [](const PointField & f) {return f.name == "time";});
    if (field == cloud.fields.end()) {return;}
    const size_t start = field->offset;
    const size_t end = start + sizeof(float);
    if (field->datatype != PointField::FLOAT32 || field->count != 1 || end > cloud.point_step ||
      std::any_of(field + 1, cloud.fields.end(), [](const auto & f) {return f.name == "time";}) ||
      std::any_of(offsets.begin(), offsets.end(),
        [start, end](size_t xyz) {return start < xyz + sizeof(float) && xyz < end;}))
    {
      throw std::runtime_error("Invalid L1 point time field");
    }
    for (size_t row = 0; row < cloud.height; ++row) {
      for (size_t col = 0; col < cloud.width; ++col) {
        const auto * bytes = cloud.data.data() + row * cloud.row_step + col * cloud.point_step;
        const auto dt = readFloat(bytes + field->offset, swapped);
        if (!std::isfinite(dt) || std::abs(dt) > 0.25) {
          throw std::runtime_error("Invalid L1 point time offset in seconds");
        }
        point_times_.push_back(dt);
      }
    }
  }

  tf2::Transform levelTransform(
    const std::string & source, const rclcpp::Time & stamp, double timeout) const
  {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_.lookupTransform(
        "base_stabilized", source, stamp, rclcpp::Duration::from_seconds(timeout));
    } catch (const tf2::TransformException &) {
      if (compensate_tilt_ || !allow_latest_) {throw;}
      tf = tf_buffer_.lookupTransform("base_stabilized", source, tf2::TimePointZero);
    }
    tf2::Transform transform;
    tf2::fromMsg(tf.transform, transform);
    return transform;
  }

  tf2::Vector3 levelCloud(
    const Cloud & cloud, const std::array<size_t, 3> & offsets, bool swapped)
  {
    const rclcpp::Time stamp(cloud.header.stamp, get_clock()->get_clock_type());
    if (compensate_tilt_ || guard_) {
      const double age = (now() - stamp).seconds();
      if (!cloud.width || !cloud.height || age < -0.1 || age > 0.5) {
        throw std::runtime_error("Empty scan or invalid acquisition timestamp");
      }
      if (compensate_tilt_) {readPointTimes(cloud, offsets, swapped);}
    }
    const bool timed = !point_times_.empty();
    double first = 0.0, last = 0.0;
    if (timed) {
      const auto bounds = std::minmax_element(point_times_.begin(), point_times_.end());
      first = std::min(0.0, static_cast<double>(*bounds.first));
      last = std::max(0.0, static_cast<double>(*bounds.second));
      if ((stamp + rclcpp::Duration::from_seconds(first)).nanoseconds() <= 0) {
        throw std::runtime_error("Invalid acquisition time for first point");
      }
    }

    // Only the deck tilt and static sensor mount enter this independent
    // collision channel. Wait once for the latest acquisition in the scan.
    const auto steps = static_cast<size_t>(std::ceil((last - first) / 0.005));
    const std::string & sensor = cloud.header.frame_id;
    const std::string source = timed ? "base_hull" : sensor;
    transforms_.resize(steps + 1);
    transforms_.back() = levelTransform(
      source, stamp + rclcpp::Duration::from_seconds(last), tf_tolerance_);
    if ((compensate_tilt_ || guard_) && (now() - stamp).seconds() > 0.5) {
      throw std::runtime_error("Scan expired while waiting for tilt");
    }
    for (size_t i = 0; i < steps; ++i) {
      const double dt = first + (last - first) * i / steps;
      transforms_[i] = levelTransform(source, stamp + rclcpp::Duration::from_seconds(dt), 0.0);
    }
    tf2::Transform mount = tf2::Transform::getIdentity();
    if (timed) {
      const auto tf = tf_buffer_.lookupTransform("base_hull", sensor, stamp);
      tf2::fromMsg(tf.transform, mount);
    }
    const auto reference = first == 0.0 ? transforms_.front() :
      levelTransform(source, stamp, 0.0);
    leveled_.clear();
    leveled_.reserve(static_cast<size_t>(cloud.width) * cloud.height);
    for (size_t row = 0; row < cloud.height; ++row) {
      for (size_t col = 0; col < cloud.width; ++col) {
        const auto * bytes = cloud.data.data() + row * cloud.row_step + col * cloud.point_step;
        const auto x = readFloat(bytes + offsets[0], swapped);
        const auto y = readFloat(bytes + offsets[1], swapped);
        const auto z = readFloat(bytes + offsets[2], swapped);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {continue;}
        const tf2::Vector3 raw(x, y, z);
        const auto point = timed ? mount * raw : raw;
        if (compensate_tilt_) {
          // Without a time field preserve the original single-TF mask.
          const auto mask = timed ? point : reference * point;
          if (mask.x() >= config_.hull_min_x && mask.x() <= config_.hull_max_x &&
            mask.y() >= config_.hull_min_y && mask.y() <= config_.hull_max_y)
          {
            continue;
          }
        }
        tf2::Vector3 p;
        if (steps == 0) {
          p = reference * point;
        } else {
          const auto dt = point_times_[row * cloud.width + col];
          const double s = (dt - first) * steps / (last - first);
          const auto index = std::min(static_cast<size_t>(s), steps - 1);
          p = (transforms_[index] * point).lerp(transforms_[index + 1] * point, s - index);
        }
        leveled_.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()),
          static_cast<float>(p.z())});
      }
    }
    return reference * mount.getOrigin();
  }

  std::optional<GuardScan::Pose> guardPose(const rclcpp::Time & stamp, double timeout)
  {
    try {
      const auto tf = tf_buffer_.lookupTransform(
        "odom", "base_stabilized", stamp, rclcpp::Duration::from_seconds(timeout));
      const auto & t = tf.transform.translation;
      const double yaw = tf2::getYaw(tf.transform.rotation);
      if (std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(yaw)) {
        return GuardScan::Pose{t.x, t.y, yaw};
      }
    } catch (const tf2::TransformException &) {
      // Keep the live collision channel available even without world odometry.
    }
    return std::nullopt;
  }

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

    const uint16_t endian_test = 1;
    const bool host_big_endian = *reinterpret_cast<const uint8_t *>(&endian_test) == 0;
    const bool swapped = host_big_endian != cloud.is_bigendian;
    tf2::Vector3 origin;
    try {
      origin = levelCloud(cloud, *offsets, swapped);
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what());
      return;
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
    const rclcpp::Time stamp(cloud.header.stamp, get_clock()->get_clock_type());
    if (guard_ && !guard_->accept(stamp.nanoseconds(), now().nanoseconds())) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring out-of-order L1 scan");
      return;
    }
    cloud_pub_->publish(output);
    scan_pub_->publish(scan_);
    if (guard_) {
      // Only a newly accepted scan may update the monitor's source watchdog.
      const auto pose = guardPose(stamp, std::min(0.03, tf_tolerance_));
      if (pose) {
        guard_->recoverPoses([this](int64_t ns) {
            return guardPose(rclcpp::Time(ns, get_clock()->get_clock_type()), 0.0);
          });
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "Guard scan: odom unavailable, holding last projection");
      }
      guard_->merge(scan_, pose, guard_scan_);
      guard_pub_->publish(guard_scan_);
    }
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  WaterFilterConfig config_;
  std::unique_ptr<WaterCloudFilterBackend> backend_;
  std::vector<Point3> leveled_;
  std::vector<Point3> obstacles_;
  sensor_msgs::msg::LaserScan scan_;
  std::optional<GuardScan> guard_;
  sensor_msgs::msg::LaserScan guard_scan_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr guard_pub_;
  size_t bins_{720};
  double tf_tolerance_{0.12};
  bool allow_latest_{false};
  bool compensate_tilt_{false};
  std::vector<float> point_times_;
  std::vector<tf2::Transform> transforms_;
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
