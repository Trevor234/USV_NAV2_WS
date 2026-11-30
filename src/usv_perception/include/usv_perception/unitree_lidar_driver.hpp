#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "unitree_lidar_sdk.h"

namespace usv_perception
{
struct UnitreeDriverConfig
{
  std::string transport{"serial"};
  std::string port{"/dev/ttyUSB0"};
  int baudrate{2000000};
  std::string lidar_ip{"192.168.1.62"};
  int lidar_port{6101};
  std::string local_ip{"192.168.1.2"};
  int local_port{6201};
  bool initialize_working_mode{true};
  int cloud_scan_num{18};
  double rotate_yaw_bias{0.0};
  double range_scale{0.001};
  double range_bias{0.0};
  double range_min{0.0};
  double range_max{50.0};
  std::string cloud_frame{"lidar_link"};
  std::string cloud_topic{"/lidar/points"};
  bool publish_imu{true};
  std::string imu_frame{"lidar_imu_link"};
  std::string imu_topic{"/lidar/imu"};
  std::string stamp_source{"sdk"};
  double max_stamp_skew_s{1.0};
  std::string status_topic{"/usv/lidar_status"};
};

void validateUnitreeDriverConfig(const UnitreeDriverConfig & config);

struct StampResolution
{
  bool used_fallback{false};
  double skew_s{0.0};
};

builtin_interfaces::msg::Time resolveUnitreeStamp(
  double sdk_stamp_s, const builtin_interfaces::msg::Time & ros_now,
  const std::string & stamp_source, double max_skew_s, StampResolution * resolution = nullptr);

constexpr std::size_t unitree_points_per_scan =
  sizeof(unitree_lidar_sdk::ScanUnitree::points) / sizeof(unitree_lidar_sdk::PointUnitree);
constexpr std::uint32_t unitree_cloud_point_step = 24;

void packUnitreeCloud(
  const unitree_lidar_sdk::PointCloudUnitree & in, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::PointCloud2 & out);

bool packUnitreeImu(
  const unitree_lidar_sdk::IMUUnitree & in, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::Imu & out);

class LidarReaderInterface
{
public:
  virtual ~LidarReaderInterface() = default;
  virtual int initialize(const UnitreeDriverConfig & config) = 0;
  virtual int initializeUDP(const UnitreeDriverConfig & config) = 0;
  virtual bool closeUDP() = 0;
  virtual void setLidarWorkingMode(unitree_lidar_sdk::LidarWorkingMode mode) = 0;
  virtual unitree_lidar_sdk::MessageType runParse() = 0;
  virtual const unitree_lidar_sdk::PointCloudUnitree & getCloud() const = 0;
  virtual const unitree_lidar_sdk::IMUUnitree & getIMU() const = 0;
  virtual float getDirtyPercentage() const = 0;
  virtual std::uint32_t getTimeDelay() const = 0;
  virtual std::string getVersionOfFirmware() const = 0;
  virtual std::string getVersionOfSDK() const = 0;
};

std::unique_ptr<LidarReaderInterface> makeUnitreeLidarReader();

// The wait returns false if shutdown interrupts a transition.
bool initializeUnitreeWorkingMode(
  LidarReaderInterface & reader, const std::function<bool(std::chrono::seconds)> & wait);
}  // namespace usv_perception
