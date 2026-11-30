#include "usv_perception/unitree_lidar_driver.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "gtest/gtest.h"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "usv_perception/water_cloud_filter_backend.hpp"

namespace usv_perception
{
namespace
{
using namespace std::chrono_literals;
using unitree_lidar_sdk::IMUUnitree;
using unitree_lidar_sdk::LidarWorkingMode;
using unitree_lidar_sdk::MessageType;
using unitree_lidar_sdk::PointCloudUnitree;

constexpr auto nan = std::numeric_limits<double>::quiet_NaN();
constexpr auto inf = std::numeric_limits<double>::infinity();

builtin_interfaces::msg::Time makeStamp(std::int32_t sec, std::uint32_t nanosec)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = sec;
  stamp.nanosec = nanosec;
  return stamp;
}

template<typename T>
T readField(const std::uint8_t * bytes)
{
  T value;
  std::memcpy(&value, bytes, sizeof(value));
  return value;
}

class MockLidarReader final : public LidarReaderInterface
{
public:
  int initialize(const UnitreeDriverConfig &) override {return 0;}
  int initializeUDP(const UnitreeDriverConfig &) override {return 0;}
  bool closeUDP() override {return true;}
  void setLidarWorkingMode(LidarWorkingMode mode) override
  {
    events.push_back(mode == unitree_lidar_sdk::STANDBY ? "standby" : "normal");
    modes.push_back(mode);
  }
  MessageType runParse() override {return unitree_lidar_sdk::NONE;}
  const PointCloudUnitree & getCloud() const override {return cloud_;}
  const IMUUnitree & getIMU() const override {return imu_;}
  float getDirtyPercentage() const override {return 0.0f;}
  std::uint32_t getTimeDelay() const override {return 0;}
  std::string getVersionOfFirmware() const override {return {};}
  std::string getVersionOfSDK() const override {return {};}

  std::vector<std::string> events;
  std::vector<LidarWorkingMode> modes;

private:
  PointCloudUnitree cloud_{};
  IMUUnitree imu_{};
};

TEST(UnitreeConfig, AcceptsTransportAndStampOptions)
{
  UnitreeDriverConfig c;
  c.lidar_ip.clear();
  c.local_port = 0;
  EXPECT_NO_THROW(validateUnitreeDriverConfig(c));

  c = UnitreeDriverConfig{};
  c.transport = "udp";
  c.port.clear();
  c.baudrate = 0;
  c.lidar_port = 1;
  c.local_port = 65535;
  c.cloud_scan_num = 65535;
  c.stamp_source = "ros";
  c.max_stamp_skew_s = 0.0;
  c.publish_imu = false;
  c.imu_frame.clear();
  c.imu_topic.clear();
  EXPECT_NO_THROW(validateUnitreeDriverConfig(c));
}

TEST(UnitreeConfig, RejectsInvalidParameters)
{
  struct Case
  {
    const char * parameter;
    void (*edit)(UnitreeDriverConfig &);
  };
  const Case cases[] = {
    {"transport", [](auto & c) {c.transport = "tcp";}},
    {"port", [](auto & c) {c.port.clear();}},
    {"baudrate", [](auto & c) {c.baudrate = 0;}},
    {"cloud_scan_num zero", [](auto & c) {c.cloud_scan_num = 0;}},
    {"cloud_scan_num overflow", [](auto & c) {c.cloud_scan_num = 65536;}},
    {"rotate_yaw_bias NaN", [](auto & c) {c.rotate_yaw_bias = nan;}},
    {"range_scale infinity", [](auto & c) {c.range_scale = inf;}},
    {"range_scale zero", [](auto & c) {c.range_scale = 0;}},
    {"range_scale underflow", [](auto & c) {c.range_scale = 1e-100;}},
    {"range_bias overflow", [](auto & c) {c.range_bias = 1e100;}},
    {"range_min NaN", [](auto & c) {c.range_min = nan;}},
    {"range_min negative", [](auto & c) {c.range_min = -1;}},
    {"range_max infinity", [](auto & c) {c.range_max = inf;}},
    {"range_max equal to range_min", [](auto & c) {c.range_max = c.range_min;}},
    {"range bounds collapse in float", [](auto & c) {
        c.range_min = 1.0;
        c.range_max = std::nextafter(1.0, 2.0);
      }},
    {"cloud_frame", [](auto & c) {c.cloud_frame.clear();}},
    {"cloud_topic", [](auto & c) {c.cloud_topic.clear();}},
    {"status_topic", [](auto & c) {c.status_topic.clear();}},
    {"imu_frame", [](auto & c) {c.imu_frame.clear();}},
    {"imu_topic", [](auto & c) {c.imu_topic.clear();}},
    {"stamp_source", [](auto & c) {c.stamp_source = "system";}},
    {"max_stamp_skew_s infinity", [](auto & c) {c.max_stamp_skew_s = inf;}},
    {"max_stamp_skew_s negative", [](auto & c) {c.max_stamp_skew_s = -1;}},
  };
  for (const auto & test : cases) {
    SCOPED_TRACE(test.parameter);
    UnitreeDriverConfig config;
    test.edit(config);
    EXPECT_THROW(validateUnitreeDriverConfig(config), std::invalid_argument);
  }

  const Case udp_cases[] = {
    {"lidar_ip", [](auto & c) {c.lidar_ip.clear();}},
    {"local_ip", [](auto & c) {c.local_ip.clear();}},
    {"lidar_port zero", [](auto & c) {c.lidar_port = 0;}},
    {"lidar_port overflow", [](auto & c) {c.lidar_port = 65536;}},
    {"local_port zero", [](auto & c) {c.local_port = 0;}},
    {"local_port overflow", [](auto & c) {c.local_port = 65536;}},
  };
  for (const auto & test : udp_cases) {
    SCOPED_TRACE(test.parameter);
    UnitreeDriverConfig config;
    config.transport = "udp";
    test.edit(config);
    EXPECT_THROW(validateUnitreeDriverConfig(config), std::invalid_argument);
  }
}

TEST(UnitreeStamp, RoundsFractionalSecondsAndCarriesIntoNextSecond)
{
  const auto now = makeStamp(10, 900000000);
  StampResolution result;
  EXPECT_EQ(resolveUnitreeStamp(10.1234567894, now, "sdk", 1.0, &result),
    makeStamp(10, 123456789));
  EXPECT_FALSE(result.used_fallback);
  EXPECT_NEAR(result.skew_s, -0.776543211, 1e-12);
  EXPECT_EQ(resolveUnitreeStamp(10.9999999996, now, "sdk", 1.0, &result), makeStamp(11, 0));
  EXPECT_FALSE(result.used_fallback);
  EXPECT_NEAR(result.skew_s, 0.1, 1e-12);
  EXPECT_EQ(resolveUnitreeStamp(2147483647.5, now, "sdk", 0.0), makeStamp(2147483647, 500000000));
}

TEST(UnitreeStamp, RejectsInvalidAndUnrepresentableTimestamps)
{
  const auto now = makeStamp(100, 10);
  for (const double invalid : {nan, inf, -inf, -1.0, 0.0, 1e-20, 2147483648.0, 1e300}) {
    SCOPED_TRACE(invalid);
    StampResolution result{false, -12.0};
    EXPECT_EQ(resolveUnitreeStamp(invalid, now, "sdk", 0.0, &result), now);
    EXPECT_TRUE(result.used_fallback);
    EXPECT_DOUBLE_EQ(result.skew_s, 0.0);
  }
}

TEST(UnitreeStamp, EnforcesSkewInBothDirectionsAndSupportsRosClock)
{
  const auto now = makeStamp(100, 250000000);
  StampResolution result;
  EXPECT_EQ(resolveUnitreeStamp(102.0, now, "sdk", 1.0, &result), now);
  EXPECT_TRUE(result.used_fallback);
  EXPECT_DOUBLE_EQ(result.skew_s, 1.75);
  EXPECT_EQ(resolveUnitreeStamp(99.0, now, "sdk", 1.0, &result), now);
  EXPECT_TRUE(result.used_fallback);
  EXPECT_DOUBLE_EQ(result.skew_s, -1.25);
  EXPECT_EQ(resolveUnitreeStamp(99.25, now, "sdk", 1.0, &result), makeStamp(99, 250000000));
  EXPECT_FALSE(result.used_fallback);
  EXPECT_EQ(resolveUnitreeStamp(99.0, now, "sdk", 0.0, &result), makeStamp(99, 0));
  EXPECT_FALSE(result.used_fallback);
  EXPECT_DOUBLE_EQ(result.skew_s, -1.25);
  EXPECT_EQ(resolveUnitreeStamp(nan, now, "ros", 1.0, &result), now);
  EXPECT_FALSE(result.used_fallback);
  EXPECT_DOUBLE_EQ(result.skew_s, 0.0);
}

TEST(UnitreeCloud, PacksEmptyAndNonemptyCloudsWithReusableStorage)
{
  using sensor_msgs::msg::PointField;
  sensor_msgs::msg::PointCloud2 out;
  out.data.reserve(24 * 8);
  const auto capacity = out.data.capacity();
  const auto stamp = makeStamp(123, 456);
  const std::string frame = "unitree_lidar_cloud_frame";
  PointCloudUnitree in{};
  packUnitreeCloud(in, frame, stamp, out);
  EXPECT_EQ(out.header.frame_id, frame);
  EXPECT_EQ(out.header.stamp, stamp);
  EXPECT_EQ(out.height, 1u);
  EXPECT_EQ(out.width, 0u);
  EXPECT_EQ(out.row_step, 0u);
  EXPECT_EQ(out.point_step, 24u);
  EXPECT_TRUE(out.data.empty());
  EXPECT_FALSE(out.is_bigendian);
  EXPECT_FALSE(out.is_dense);
  ASSERT_EQ(out.fields.size(), 6u);
  constexpr const char * names[] = {"x", "y", "z", "intensity", "time", "ring"};
  for (std::size_t i = 0; i < out.fields.size(); ++i) {
    EXPECT_EQ(out.fields[i].name, names[i]);
    EXPECT_EQ(out.fields[i].offset, 4 * i);
    EXPECT_EQ(out.fields[i].count, 1u);
    EXPECT_EQ(out.fields[i].datatype, i == 5 ? PointField::UINT16 : PointField::FLOAT32);
  }
  const auto * fields = out.fields.data();
  const auto * frame_storage = out.header.frame_id.data();

  in.points = {{1.25f, -2.5f, 0.75f, 45.0f, 0.012f, 0xFEDC}, {-4, 8, 3, 0, -0.3f, 3}};
  packUnitreeCloud(in, frame, stamp, out);
  ASSERT_EQ(out.width, 2u);
  ASSERT_EQ(out.row_step, 48u);
  ASSERT_EQ(out.data.size(), out.row_step);
  const auto * data = out.data.data();
  for (std::size_t i = 0; i < in.points.size(); ++i) {
    const auto & point = in.points[i];
    const auto * bytes = data + i * out.point_step;
    EXPECT_FLOAT_EQ(readField<float>(bytes), point.x);
    EXPECT_FLOAT_EQ(readField<float>(bytes + 4), point.y);
    EXPECT_FLOAT_EQ(readField<float>(bytes + 8), point.z);
    EXPECT_FLOAT_EQ(readField<float>(bytes + 12), point.intensity);
    EXPECT_FLOAT_EQ(readField<float>(bytes + 16), point.time);
    EXPECT_EQ(readField<std::uint16_t>(bytes + 20), point.ring);
    EXPECT_EQ(readField<std::uint16_t>(bytes + 22), 0u);
  }
  EXPECT_EQ(data[20], 0xDC);
  EXPECT_EQ(data[21], 0xFE);

  for (const std::size_t count : {0, 1, 8, 2}) {
    in.points.resize(count);
    packUnitreeCloud(in, frame, stamp, out);
    EXPECT_EQ(out.data.size(), count * 24);
    EXPECT_EQ(out.data.capacity(), capacity);
    EXPECT_EQ(out.data.data(), data);
    EXPECT_EQ(out.fields.data(), fields);
    EXPECT_EQ(out.header.frame_id.data(), frame_storage);
  }
}

TEST(UnitreeImu, NormalizesQuaternionAndCopiesMotionAndHeader)
{
  const IMUUnitree in{0, 0, {1, 2, -2, 0}, {0.25f, -0.5f, 0.75f}, {1, 2, 9.5f}};
  const std::string frame = "unitree_lidar_imu_frame";
  const auto stamp = makeStamp(4, 500);
  sensor_msgs::msg::Imu out;
  out.header.frame_id = frame;
  const auto * frame_storage = out.header.frame_id.data();
  ASSERT_TRUE(packUnitreeImu(in, frame, stamp, out));
  EXPECT_EQ(out.header.frame_id, frame);
  EXPECT_EQ(out.header.frame_id.data(), frame_storage);
  EXPECT_EQ(out.header.stamp, stamp);
  EXPECT_DOUBLE_EQ(out.orientation.x, 1.0 / 3);
  EXPECT_DOUBLE_EQ(out.orientation.y, 2.0 / 3);
  EXPECT_DOUBLE_EQ(out.orientation.z, -2.0 / 3);
  EXPECT_DOUBLE_EQ(out.orientation.w, 0.0);
  EXPECT_DOUBLE_EQ(out.angular_velocity.x, 0.25);
  EXPECT_DOUBLE_EQ(out.angular_velocity.y, -0.5);
  EXPECT_DOUBLE_EQ(out.angular_velocity.z, 0.75);
  EXPECT_DOUBLE_EQ(out.linear_acceleration.x, 1.0);
  EXPECT_DOUBLE_EQ(out.linear_acceleration.y, 2.0);
  EXPECT_DOUBLE_EQ(out.linear_acceleration.z, 9.5);

  auto large_quaternion = in;
  for (auto & component : large_quaternion.quaternion) {
    component = std::numeric_limits<float>::max();
  }
  ASSERT_TRUE(packUnitreeImu(large_quaternion, frame, stamp, out));
  EXPECT_DOUBLE_EQ(out.orientation.x, 0.5);
  EXPECT_DOUBLE_EQ(out.orientation.y, 0.5);
  EXPECT_DOUBLE_EQ(out.orientation.z, 0.5);
  EXPECT_DOUBLE_EQ(out.orientation.w, 0.5);
}

TEST(UnitreeImu, RejectsDegenerateQuaternionAndNonfiniteMotion)
{
  IMUUnitree in{};
  sensor_msgs::msg::Imu out;
  out.header.frame_id = "previous";
  const auto previous = out;
  const auto stamp = makeStamp(1, 0);
  EXPECT_FALSE(packUnitreeImu(in, "imu", stamp, out));
  in.quaternion[3] = 1e-12f;
  EXPECT_FALSE(packUnitreeImu(in, "imu", stamp, out));
  in.quaternion[3] = 1.0f;
  for (auto * entry : {&in.quaternion[0], &in.angular_velocity[1], &in.linear_acceleration[2]}) {
    *entry = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(packUnitreeImu(in, "imu", stamp, out));
    *entry = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(packUnitreeImu(in, "imu", stamp, out));
    *entry = 0;
  }
  EXPECT_EQ(out, previous);
}

TEST(UnitreeReader, SendsWorkingModesInOrderAndWaitsAfterEach)
{
  MockLidarReader reader;
  EXPECT_TRUE(initializeUnitreeWorkingMode(reader, [&](std::chrono::seconds duration) {
      EXPECT_EQ(duration, 1s);
      reader.events.emplace_back("wait");
      return true;
    }));
  EXPECT_EQ(reader.events, (std::vector<std::string>{"standby", "wait", "normal", "wait"}));
  EXPECT_EQ(reader.modes,
    (std::vector<LidarWorkingMode>{unitree_lidar_sdk::STANDBY, unitree_lidar_sdk::NORMAL}));
}

TEST(UnitreeReader, StopsModeSequenceWhenWaitIsInterrupted)
{
  for (const int interrupt_on_wait : {1, 2}) {
    MockLidarReader reader;
    int waits = 0;
    EXPECT_FALSE(initializeUnitreeWorkingMode(reader, [&](std::chrono::seconds) {
        return ++waits < interrupt_on_wait;
      }));
    EXPECT_EQ(waits, interrupt_on_wait);
    ASSERT_EQ(reader.modes.size(), static_cast<std::size_t>(interrupt_on_wait));
    EXPECT_EQ(reader.modes.front(), unitree_lidar_sdk::STANDBY);
    if (interrupt_on_wait == 2) {
      EXPECT_EQ(reader.modes.back(), unitree_lidar_sdk::NORMAL);
    }
  }
}

TEST(UnitreeReader, DestroysUnopenedReaderAndReportsMissingSerialPort)
{
  EXPECT_NO_THROW(makeUnitreeLidarReader().reset());
  auto reader = makeUnitreeLidarReader();
  UnitreeDriverConfig c;
  c.port = "/dev/usv_unitree_lidar_test_missing";
  EXPECT_NE(reader->initialize(c), 0);
}

TEST(UnitreeReader, ChecksActualUdpBindAndReleasesSocketOnDestruction)
{
  sockaddr_in address{};
  address.sin_family = AF_INET;
  const auto occupy_port = [&address]() {
      const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
      if (fd >= 0 && ::bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0) {
        return fd;
      }
      if (fd >= 0) {
        ::close(fd);
      }
      return -1;
    };
  int occupied = occupy_port();
  ASSERT_GE(occupied, 0);
  socklen_t size = sizeof(address);
  const int name_result = ::getsockname(occupied, reinterpret_cast<sockaddr *>(&address), &size);
  if (name_result != 0) {
    ::close(occupied);
  }
  ASSERT_EQ(name_result, 0);

  UnitreeDriverConfig c;
  c.transport = "udp";
  c.lidar_ip = c.local_ip = "127.0.0.1";
  c.local_port = ntohs(address.sin_port);
  {
    auto reader = makeUnitreeLidarReader();
    EXPECT_NE(reader->initializeUDP(c), 0);
  }
  ASSERT_EQ(::close(occupied), 0);
  {
    auto reader = makeUnitreeLidarReader();
    ASSERT_EQ(reader->initializeUDP(c), 0);
    const auto start = std::chrono::steady_clock::now();
    EXPECT_EQ(reader->runParse(), unitree_lidar_sdk::NONE);
    EXPECT_LT(std::chrono::steady_clock::now() - start, 250ms);
  }
  occupied = occupy_port();
  ASSERT_GE(occupied, 0);
  EXPECT_EQ(::close(occupied), 0);
}

class UnitreeWaterFilter : public testing::TestWithParam<std::string> {};

TEST_P(UnitreeWaterFilter, PacksLevelsAndFiltersL1CloudIntoNearestObstacleScan)
{
  const auto & backend = GetParam();
  if (backend == "cuda" && !cudaWaterFilterAvailable()) {
    GTEST_SKIP() << "CUDA build/device unavailable";
  }
  constexpr double pi = 3.14159265358979323846;
  constexpr std::size_t bins = 360;
  tf2::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, pi / 4);
  const tf2::Transform base_stabilized_from_lidar(rotation, {0.0, -0.10, 0.76});
  const auto lidar_from_base_stabilized = base_stabilized_from_lidar.inverse();
  const std::vector<Point3> obstacles{
    {4.09f, 1.08f, 0.49f}, {4.03f, 1.06f, 0.45f},
    {-2.51f, 3.11f, 0.64f}, {-2.53f, 3.13f, 0.66f}};
  std::vector<Point3> base_points{
    {3.02f, -1.52f, 0.01f}, {3.04f, -1.50f, 0.02f},  // Water returns
    {0.42f, 0.11f, 0.53f}, {0.45f, 0.12f, 0.55f},    // Hull returns
    {1.07f, 2.09f, 0.62f}};                         // Isolated return
  base_points.insert(base_points.end(), obstacles.begin(), obstacles.end());

  PointCloudUnitree measured{};
  for (const auto & p : base_points) {
    const auto point = lidar_from_base_stabilized * tf2::Vector3(p.x, p.y, p.z);
    measured.points.push_back({static_cast<float>(point.x()), static_cast<float>(point.y()),
      static_cast<float>(point.z()), 42.0f, 0.012f, 7});
  }
  measured.points.push_back({std::numeric_limits<float>::quiet_NaN(), 1, 1, 42, 0.012f, 7});
  sensor_msgs::msg::PointCloud2 packed;
  packUnitreeCloud(measured, "lidar_link", makeStamp(5, 100), packed);

  // Match water_cloud_filter_node's field-offset and row/point stride reads.
  std::array<std::uint32_t, 3> offsets{};
  constexpr const char * xyz[] = {"x", "y", "z"};
  for (std::size_t i = 0; i < offsets.size(); ++i) {
    const auto field = std::find_if(packed.fields.begin(), packed.fields.end(),
        [&](const auto & f) {return f.name == xyz[i];});
    ASSERT_NE(field, packed.fields.end());
    ASSERT_EQ(field->datatype, sensor_msgs::msg::PointField::FLOAT32);
    offsets[i] = field->offset;
  }
  ASSERT_FALSE(packed.is_bigendian);
  std::vector<Point3> leveled;
  for (std::size_t row = 0; row < packed.height; ++row) {
    for (std::size_t col = 0; col < packed.width; ++col) {
      const auto * bytes = packed.data.data() + row * packed.row_step + col * packed.point_step;
      const auto x = readField<float>(bytes + offsets[0]);
      const auto y = readField<float>(bytes + offsets[1]);
      const auto z = readField<float>(bytes + offsets[2]);
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        const auto point = base_stabilized_from_lidar * tf2::Vector3(x, y, z);
        leveled.push_back({static_cast<float>(point.x()), static_cast<float>(point.y()),
          static_cast<float>(point.z())});
      }
    }
  }
  ASSERT_EQ(leveled.size(), base_points.size());
  auto filter = makeWaterCloudFilter({}, backend, packed.width, bins);
  EXPECT_EQ(filter->backend(), backend);
  std::vector<Point3> filtered;
  sensor_msgs::msg::LaserScan scan;
  const auto origin = base_stabilized_from_lidar.getOrigin();
  filter->filterAndScan(leveled,
    {static_cast<float>(origin.x()), static_cast<float>(origin.y()), static_cast<float>(origin.z())},
    filtered, scan);
  ASSERT_EQ(filtered.size(), obstacles.size());
  std::vector<float> expected_ranges(bins, std::numeric_limits<float>::infinity());
  constexpr double step = 2 * pi / bins;
  for (std::size_t i = 0; i < obstacles.size(); ++i) {
    const auto p = obstacles[i];
    EXPECT_NEAR(filtered[i].x, p.x, 1e-6);
    EXPECT_NEAR(filtered[i].y, p.y, 1e-6);
    EXPECT_NEAR(filtered[i].z, p.z, 1e-6);
    const auto bin = std::lround((std::atan2(p.y, p.x) + pi) / step) % bins;
    expected_ranges[bin] = std::min(expected_ranges[bin], std::hypot(p.x, p.y));
  }
  ASSERT_EQ(scan.ranges.size(), bins);
  EXPECT_NEAR(scan.angle_min, -pi, 1e-6);
  EXPECT_NEAR(scan.angle_increment, step, 1e-6);
  for (std::size_t i = 0; i < bins; ++i) {
    if (std::isinf(expected_ranges[i])) {
      EXPECT_EQ(scan.ranges[i], expected_ranges[i]) << "beam " << i;
    } else {
      EXPECT_NEAR(scan.ranges[i], expected_ranges[i], 1e-5) << "beam " << i;
    }
  }
}

INSTANTIATE_TEST_SUITE_P(Backends, UnitreeWaterFilter, testing::Values("cpu", "cuda"),
  [](const testing::TestParamInfo<std::string> & info) {return info.param;});
}  // namespace
}  // namespace usv_perception
