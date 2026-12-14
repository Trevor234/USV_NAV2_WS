#include "usv_perception/unitree_lidar_driver.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <thread>
#include <type_traits>

#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace usv_perception
{
namespace
{
using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;

bool waitWhileRunning(std::chrono::seconds duration)
{
  const auto deadline = SteadyClock::now() + duration;
  while (rclcpp::ok()) {
    const auto time = SteadyClock::now();
    if (time >= deadline) {
      return true;
    }
    std::this_thread::sleep_until(std::min(deadline, time + 10ms));
  }
  return false;
}
}  // namespace

class UnitreeLidarNode final : public rclcpp::Node
{
public:
  UnitreeLidarNode() : Node("unitree_lidar_node")
  {
    declareConfig();
    validateUnitreeDriverConfig(config_);

    const auto max_points = config_.cloud_scan_num * unitree_points_per_scan;
    cloud_msg_.data.reserve(max_points * unitree_cloud_point_step);
    packUnitreeCloud({}, config_.cloud_frame, builtin_interfaces::msg::Time{}, cloud_msg_);
    imu_msg_.header.frame_id = config_.imu_frame;

    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      config_.cloud_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    if (config_.publish_imu) {
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
        config_.imu_topic, rclcpp::QoS(rclcpp::KeepLast(200)).reliable());
    }
    status_pub_ = create_publisher<std_msgs::msg::String>(config_.status_topic, rclcpp::QoS(10));

    const bool serial = config_.transport == "serial";
    port_ = serial ? config_.port : config_.local_ip + ":" + std::to_string(config_.local_port);
    reader_ = makeUnitreeLidarReader();
    try {
      const int result = serial ? reader_->initialize(config_) : reader_->initializeUDP(config_);
      if (result != 0) {
        throw std::runtime_error("SDK initialization failed with code " + std::to_string(result));
      }
    } catch (const std::exception & e) {
      throw std::runtime_error(
              "Unitree L1 could not open " + config_.transport + " transport at " + port_ +
              " (" + e.what() + ")");
    }
  }

  void run()
  {
    if (!rclcpp::ok() || (config_.initialize_working_mode &&
      !initializeUnitreeWorkingMode(*reader_, waitWhileRunning)))
    {
      return;
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(get_node_base_interface());
    auto last_status = SteadyClock::now();
    auto next_spin = last_status;
    while (rclcpp::ok()) {
      const auto type = reader_->runParse();
      switch (type) {
        case unitree_lidar_sdk::POINTCLOUD:
          publishCloud();
          break;
        case unitree_lidar_sdk::IMU:
          if (imu_pub_) {
            publishImu();
          }
          break;
        default:
          break;
      }
      const auto time = SteadyClock::now();
      if (time >= next_spin) {
        executor.spin_some();
        next_spin = time + 5ms;
      }
      if (time - last_status >= 1s && rclcpp::ok()) {
        publishStatus(std::chrono::duration<double>(time - last_status).count());
        last_status = time;
      }
      // Idle polling stays well below the SDK's 667 us parser interval.
      if (type == unitree_lidar_sdk::NONE) {
        std::this_thread::sleep_for(200us);
      }
    }
    executor.remove_node(get_node_base_interface());
  }

private:
  void declareConfig()
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    const auto declare = [this, &descriptor](const char * name, auto & parameter) {
        const auto value = declare_parameter(name, parameter, descriptor);
        if constexpr (std::is_same_v<std::decay_t<decltype(parameter)>, int>) {
          if (value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max()) {
            throw std::invalid_argument(std::string(name) + " is outside the supported int range");
          }
        }
        parameter = value;
      };
    declare("transport", config_.transport);
    declare("port", config_.port);
    declare("baudrate", config_.baudrate);
    declare("lidar_ip", config_.lidar_ip);
    declare("lidar_port", config_.lidar_port);
    declare("local_ip", config_.local_ip);
    declare("local_port", config_.local_port);
    declare("initialize_working_mode", config_.initialize_working_mode);
    declare("cloud_scan_num", config_.cloud_scan_num);
    declare("rotate_yaw_bias", config_.rotate_yaw_bias);
    declare("range_scale", config_.range_scale);
    declare("range_bias", config_.range_bias);
    declare("range_min", config_.range_min);
    declare("range_max", config_.range_max);
    declare("cloud_frame", config_.cloud_frame);
    declare("cloud_topic", config_.cloud_topic);
    declare("publish_imu", config_.publish_imu);
    declare("imu_frame", config_.imu_frame);
    declare("imu_topic", config_.imu_topic);
    declare("stamp_source", config_.stamp_source);
    declare("max_stamp_skew_s", config_.max_stamp_skew_s);
    declare("status_topic", config_.status_topic);
  }

  void publishCloud()
  {
    const auto & cloud = reader_->getCloud();
    last_points_ = cloud.points.size();
    if (last_points_ > cloud_msg_.data.capacity() / unitree_cloud_point_step) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Unitree L1 cloud with %zu points exceeds the preallocated buffer", last_points_);
      return;
    }
    StampResolution resolution;
    const auto stamp = resolveUnitreeStamp(
      cloud.stamp, now(), config_.stamp_source, config_.max_stamp_skew_s, &resolution);
    packUnitreeCloud(cloud, config_.cloud_frame, stamp, cloud_msg_);
    cloud_pub_->publish(cloud_msg_);
    ++cloud_count_;
    recordStamp(resolution);
  }

  void publishImu()
  {
    const auto & imu = reader_->getIMU();
    StampResolution resolution;
    const auto stamp = resolveUnitreeStamp(
      imu.stamp, now(), config_.stamp_source, config_.max_stamp_skew_s, &resolution);
    if (packUnitreeImu(imu, config_.imu_frame, stamp, imu_msg_)) {
      imu_pub_->publish(imu_msg_);
      ++imu_count_;
      recordStamp(resolution);
    }
  }

  void recordStamp(const StampResolution & resolution)
  {
    last_stamp_skew_s_ = resolution.skew_s;
    stamp_fallback_count_ += resolution.used_fallback;
  }

  void publishStatus(double elapsed_s)
  {
    std_msgs::msg::String message;
    message.data = nlohmann::json{
      {"transport", config_.transport},
      {"port", port_},
      {"cloud_rate_hz", cloud_count_ / elapsed_s},
      {"imu_rate_hz", imu_count_ / elapsed_s},
      {"last_points", last_points_},
      {"dirty_percentage", reader_->getDirtyPercentage()},
      {"time_delay_us", reader_->getTimeDelay()},
      {"last_stamp_skew_s", last_stamp_skew_s_},
      {"stamp_fallback_count", stamp_fallback_count_},
      {"firmware_version", reader_->getVersionOfFirmware()},
      {"sdk_version", reader_->getVersionOfSDK()}
    }.dump();
    status_pub_->publish(message);
    cloud_count_ = 0;
    imu_count_ = 0;
  }

  UnitreeDriverConfig config_;
  std::string port_;
  std::unique_ptr<LidarReaderInterface> reader_;
  sensor_msgs::msg::PointCloud2 cloud_msg_;
  sensor_msgs::msg::Imu imu_msg_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::uint64_t cloud_count_{0};
  std::uint64_t imu_count_{0};
  std::uint64_t stamp_fallback_count_{0};
  std::size_t last_points_{0};
  double last_stamp_skew_s_{0.0};
};
}  // namespace usv_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    usv_perception::UnitreeLidarNode node;
    node.run();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("unitree_lidar_node"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
