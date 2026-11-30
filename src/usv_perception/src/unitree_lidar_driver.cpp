#include "usv_perception/unitree_lidar_driver.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <limits>
#include <new>
#include <stdexcept>
#include <typeinfo>
#include <utility>

#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "sensor_msgs/msg/point_field.hpp"

namespace
{
// Scoped linker hooks for the bundled Linux SDK v1.0.16. Both archives leave
// transport pointers uninitialized until opening a transport, and discard
// UDP socket errors. Keep the vendor files and object layout intact.
thread_local bool * clear_factory_allocation = nullptr;
thread_local bool * serial_is_open = nullptr;
thread_local int * udp_socket = nullptr;

template<typename T>
class ScopedCapture
{
public:
  ScopedCapture(T * & target, T & value) : target_(target) {target_ = &value;}
  ~ScopedCapture() {target_ = nullptr;}

private:
  T * & target_;
};

// The factory returns the complete object address in both archives. The
// public base lacks a virtual destructor; use the exported concrete one.
extern "C" void destroyUnitreeLidarReader(void *) noexcept
  __asm__("_ZN17unitree_lidar_sdk21UnitreeLidarReaderImpD1Ev");

void deleteUnitreeReader(unitree_lidar_sdk::UnitreeLidarReader * reader) noexcept
{
  destroyUnitreeLidarReader(reader);
  ::operator delete(reader);
}

struct UdpHandlerVtable
{
  std::ptrdiff_t offset_to_top;
  const std::type_info * type;
  void (*destroy)(void *) noexcept;
  void (*destroy_and_delete)(void *) noexcept;
};

void destroyClosedUdpHandler(void *) noexcept {}

void deleteClosedUdpHandler(void * handler) noexcept
{
  ::operator delete(handler);
}
}  // namespace

// The two UDPHandler destructor entries in each SDK archive call one another.
// Supply the two-slot Itanium ABI table in place of the archive's weak table.
// UDPHandler owns only the socket, which is closed before reader destruction.
extern "C" const std::type_info unitree_udp_type __asm__("_ZTI10UDPHandler");
extern "C" const UdpHandlerVtable unitree_udp_vtable __asm__("_ZTV10UDPHandler") = {
  0, &unitree_udp_type, destroyClosedUdpHandler, deleteClosedUdpHandler
};

extern "C" void * __real__Znwm(std::size_t size);
extern "C" bool __real__ZNK6serial6Serial6isOpenEv(const void * serial);
extern "C" int __real_socket(int domain, int type, int protocol);

extern "C" void * __wrap__Znwm(std::size_t size)
{
  const bool clear = clear_factory_allocation && std::exchange(*clear_factory_allocation, false);
  auto * storage = __real__Znwm(size);
  if (clear) {
    std::memset(storage, 0, size);
  }
  return storage;
}

extern "C" bool __wrap__ZNK6serial6Serial6isOpenEv(const void * serial)
{
  const bool open = serial && __real__ZNK6serial6Serial6isOpenEv(serial);
  if (serial_is_open) {
    *serial_is_open = open;
  }
  return open;
}

extern "C" bool __wrap__ZN6serial6Serial12waitReadableEv(void *)
{
  // Both SDKs call Serial::available() before reading. Bypass the vendor's
  // blocking wait so idle serial input still lets the node service ROS.
  return true;
}

extern "C" int __wrap_socket(int domain, int type, int protocol)
{
  if (!udp_socket) {
    return __real_socket(domain, type, protocol);
  }
  // The SDK otherwise waits up to one second on idle UDP and skips close(0).
  auto fd = __real_socket(domain, type | SOCK_NONBLOCK | SOCK_CLOEXEC, protocol);
  if (fd == 0) {
    fd = ::fcntl(0, F_DUPFD_CLOEXEC, 3);
    ::close(0);
  }
  *udp_socket = fd;
  return fd;
}

namespace usv_perception
{
namespace
{
using unitree_lidar_sdk::UnitreeLidarReader;
constexpr auto max_uint16 = std::numeric_limits<std::uint16_t>::max();
constexpr std::int64_t ns_per_s = 1000000000;

bool fitsFloat(double value)
{
  return std::abs(value) <= std::numeric_limits<float>::max();
}

template<typename T>
void writeCloudField(std::uint8_t * bytes, T value)
{
  // Both Linux SDK targets (aarch64 and x86_64) are little endian.
  std::memcpy(bytes, &value, sizeof(value));
}

class UnitreeReader final : public LidarReaderInterface
{
public:
  UnitreeReader() : reader_(nullptr, deleteUnitreeReader)
  {
    bool first_allocation = true;
    const ScopedCapture capture(clear_factory_allocation, first_allocation);
    reader_.reset(unitree_lidar_sdk::createUnitreeLidarReader());
    if (!reader_) {
      throw std::runtime_error("Unitree L1 SDK failed to create the reader");
    }
  }

  ~UnitreeReader() override
  {
    closeUDP();
  }

  int initialize(const UnitreeDriverConfig & c) override
  {
    bool open = false;
    const ScopedCapture capture(serial_is_open, open);
    const int result = reader_->initialize(
      c.cloud_scan_num, c.port, c.baudrate, c.rotate_yaw_bias, c.range_scale, c.range_bias,
      c.range_max, c.range_min);
    return result == 0 && !open ? -1 : result;
  }

  int initializeUDP(const UnitreeDriverConfig & c) override
  {
    int fd = -1;
    int result;
    try {
      const ScopedCapture capture(udp_socket, fd);
      result = reader_->initializeUDP(
        c.cloud_scan_num, c.lidar_port, c.lidar_ip, c.local_port, c.local_ip, c.rotate_yaw_bias,
        c.range_scale, c.range_bias, c.range_max, c.range_min);
    } catch (...) {
      if (fd >= 0) {
        ::close(fd);
      }
      throw;
    }
    if (result != 0 || fd < 0) {
      if (fd >= 0) {
        ::close(fd);
      }
      return result != 0 ? result : -1;
    }
    udp_open_ = true;
    sockaddr_in address{};
    socklen_t size = sizeof(address);
    if (::getsockname(fd, reinterpret_cast<sockaddr *>(&address), &size) != 0 ||
      ntohs(address.sin_port) != c.local_port)
    {
      closeUDP();
      return -1;
    }
    return 0;
  }

  bool closeUDP() override
  {
    return std::exchange(udp_open_, false) && reader_->closeUDP();
  }

  void setLidarWorkingMode(unitree_lidar_sdk::LidarWorkingMode mode) override
  {
    reader_->setLidarWorkingMode(mode);
  }

  unitree_lidar_sdk::MessageType runParse() override {return reader_->runParse();}
  const unitree_lidar_sdk::PointCloudUnitree & getCloud() const override {return reader_->getCloud();}
  const unitree_lidar_sdk::IMUUnitree & getIMU() const override {return reader_->getIMU();}
  float getDirtyPercentage() const override {return reader_->getDirtyPercentage();}
  std::uint32_t getTimeDelay() const override {return reader_->getTimeDelay();}
  std::string getVersionOfFirmware() const override {return reader_->getVersionOfFirmware();}
  std::string getVersionOfSDK() const override {return reader_->getVersionOfSDK();}

private:
  std::unique_ptr<UnitreeLidarReader, decltype(&deleteUnitreeReader)> reader_;
  bool udp_open_{false};
};
}  // namespace

void validateUnitreeDriverConfig(const UnitreeDriverConfig & c)
{
  if (c.transport != "serial" && c.transport != "udp") {
    throw std::invalid_argument("transport must be serial or udp");
  }
  if (c.transport == "serial" && (c.port.empty() || c.baudrate <= 0)) {
    throw std::invalid_argument("serial requires a port and a positive baudrate");
  }
  if (c.transport == "udp" &&
    (c.lidar_ip.empty() || c.local_ip.empty() ||
    c.lidar_port < 1 || c.lidar_port > max_uint16 || c.local_port < 1 || c.local_port > max_uint16))
  {
    throw std::invalid_argument("udp requires both IP addresses and ports in [1, 65535]");
  }
  if (c.cloud_scan_num < 1 || c.cloud_scan_num > max_uint16) {
    throw std::invalid_argument("cloud_scan_num must be in [1, 65535]");
  }
  if (!fitsFloat(c.rotate_yaw_bias) || !fitsFloat(c.range_scale) || !fitsFloat(c.range_bias) ||
    !fitsFloat(c.range_min) || !fitsFloat(c.range_max) || c.range_scale <= 0.0 ||
    c.range_min < 0.0 || c.range_min >= c.range_max ||
    static_cast<float>(c.range_scale) <= 0.0f ||
    static_cast<float>(c.range_min) >= static_cast<float>(c.range_max))
  {
    throw std::invalid_argument("invalid yaw or range parameters for the Unitree SDK");
  }
  if (c.cloud_frame.empty() || c.cloud_topic.empty() || c.status_topic.empty() ||
    (c.publish_imu && (c.imu_frame.empty() || c.imu_topic.empty())))
  {
    throw std::invalid_argument("cloud, enabled IMU and status topics and frames must be nonempty");
  }
  if (c.stamp_source != "sdk" && c.stamp_source != "ros") {
    throw std::invalid_argument("stamp_source must be sdk or ros");
  }
  if (!std::isfinite(c.max_stamp_skew_s) || c.max_stamp_skew_s < 0.0) {
    throw std::invalid_argument("max_stamp_skew_s must be finite and nonnegative");
  }
}

builtin_interfaces::msg::Time resolveUnitreeStamp(
  double sdk_stamp_s, const builtin_interfaces::msg::Time & ros_now,
  const std::string & stamp_source, double max_skew_s, StampResolution * resolution)
{
  StampResolution result{};
  auto stamp = ros_now;
  constexpr auto sec_limit = std::int64_t{std::numeric_limits<std::int32_t>::max()} + 1;
  if (stamp_source != "ros") {
    if (!std::isfinite(sdk_stamp_s) || sdk_stamp_s <= 0.0 || sdk_stamp_s >= sec_limit) {
      result.used_fallback = true;
    } else {
      const auto ns = std::llround(sdk_stamp_s * ns_per_s);
      const auto sec = ns / ns_per_s;
      const auto nanosec = ns % ns_per_s;
      if (ns == 0 || sec >= sec_limit) {
        result.used_fallback = true;
      } else {
        result.skew_s = (sec - ros_now.sec) +
          (nanosec - static_cast<std::int64_t>(ros_now.nanosec)) * 1e-9;
        result.used_fallback = max_skew_s > 0.0 && std::abs(result.skew_s) > max_skew_s;
        if (!result.used_fallback) {
          stamp.sec = static_cast<std::int32_t>(sec);
          stamp.nanosec = static_cast<std::uint32_t>(nanosec);
        }
      }
    }
  }
  if (resolution) {
    *resolution = result;
  }
  return stamp;
}

void packUnitreeCloud(
  const unitree_lidar_sdk::PointCloudUnitree & in, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::PointCloud2 & out)
{
  using sensor_msgs::msg::PointField;
  if (in.points.size() > std::numeric_limits<std::uint32_t>::max() / unitree_cloud_point_step) {
    throw std::length_error("Unitree cloud row exceeds PointCloud2 limits");
  }
  if (out.fields.empty()) {
    constexpr const char * names[] = {"x", "y", "z", "intensity", "time", "ring"};
    out.fields.resize(std::size(names));
    for (std::size_t i = 0; i < out.fields.size(); ++i) {
      auto & field = out.fields[i];
      field.name = names[i];
      field.offset = static_cast<std::uint32_t>(4 * i);
      field.datatype = i == 5 ? PointField::UINT16 : PointField::FLOAT32;
      field.count = 1;
    }
  }
  out.header.stamp = stamp;
  out.header.frame_id = frame_id;
  out.height = 1;
  out.width = static_cast<std::uint32_t>(in.points.size());
  out.is_bigendian = false;
  out.is_dense = false;
  out.point_step = unitree_cloud_point_step;
  out.row_step = out.width * out.point_step;
  out.data.resize(out.row_step);
  auto * bytes = out.data.data();
  for (const auto & p : in.points) {
    writeCloudField(bytes, p.x);
    writeCloudField(bytes + 4, p.y);
    writeCloudField(bytes + 8, p.z);
    writeCloudField(bytes + 12, p.intensity);
    writeCloudField(bytes + 16, p.time);
    writeCloudField(bytes + 20, static_cast<std::uint16_t>(p.ring));
    writeCloudField(bytes + 22, std::uint16_t{0});
    bytes += out.point_step;
  }
}

bool packUnitreeImu(
  const unitree_lidar_sdk::IMUUnitree & in, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::Imu & out)
{
  const auto finite = [](float value) {return std::isfinite(value);};
  if (!std::all_of(std::begin(in.quaternion), std::end(in.quaternion), finite) ||
    !std::all_of(std::begin(in.angular_velocity), std::end(in.angular_velocity), finite) ||
    !std::all_of(std::begin(in.linear_acceleration), std::end(in.linear_acceleration), finite))
  {
    return false;
  }
  const auto & q = in.quaternion;
  const double xy = std::hypot(static_cast<double>(q[0]), q[1]);
  const double zw = std::hypot(static_cast<double>(q[2]), q[3]);
  const double norm = std::hypot(xy, zw);
  if (norm <= 1e-6) {
    return false;
  }
  out.header.frame_id = frame_id;
  out.header.stamp = stamp;
  out.orientation.x = q[0] / norm;
  out.orientation.y = q[1] / norm;
  out.orientation.z = q[2] / norm;
  out.orientation.w = q[3] / norm;
  out.angular_velocity.x = in.angular_velocity[0];
  out.angular_velocity.y = in.angular_velocity[1];
  out.angular_velocity.z = in.angular_velocity[2];
  out.linear_acceleration.x = in.linear_acceleration[0];
  out.linear_acceleration.y = in.linear_acceleration[1];
  out.linear_acceleration.z = in.linear_acceleration[2];
  return true;
}

std::unique_ptr<LidarReaderInterface> makeUnitreeLidarReader()
{
  return std::make_unique<UnitreeReader>();
}

bool initializeUnitreeWorkingMode(
  LidarReaderInterface & reader, const std::function<bool(std::chrono::seconds)> & wait)
{
  reader.setLidarWorkingMode(unitree_lidar_sdk::STANDBY);
  if (!wait(std::chrono::seconds{1})) {
    return false;
  }
  reader.setLidarWorkingMode(unitree_lidar_sdk::NORMAL);
  return wait(std::chrono::seconds{1});
}
}  // namespace usv_perception
