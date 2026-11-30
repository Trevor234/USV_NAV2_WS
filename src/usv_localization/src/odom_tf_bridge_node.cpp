#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "usv_localization/odom_tf_bridge.hpp"

namespace usv_localization
{
using namespace std::chrono_literals;

bool validStamp(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec >= 0 && stamp.nanosec < 1000000000 &&
         (stamp.sec != 0 || stamp.nanosec != 0);
}

class OdomTfBridgeNode : public rclcpp::Node
{
public:
  OdomTfBridgeNode()
  : Node("odom_tf_bridge_node"), static_tf_(*this), dynamic_tf_(*this)
  {
    const auto input = declare_parameter<std::string>("input_odom_topic", "/mavros/local_position/odom");
    const auto imu = declare_parameter<std::string>("imu_topic", "/mavros/imu/data");
    use_imu_ = declare_parameter("use_imu", false);
    imu_max_age_ = declare_parameter("imu_max_age", 0.10);
    const auto origin = declare_parameter("map_to_odom_xyz", std::vector<double>(3, 0.0));
    const auto yaw = declare_parameter("map_to_odom_yaw", 0.0);
    if (origin.size() != 3 || !std::isfinite(yaw) || !std::isfinite(imu_max_age_) ||
      imu_max_age_ <= 0.0 || !std::all_of(origin.begin(), origin.end(), [](double v) {
        return std::isfinite(v);
      }))
    {
      throw std::invalid_argument("Invalid map-to-odom transform or IMU age");
    }
    geometry_msgs::msg::TransformStamped map_to_odom;
    map_to_odom.header.frame_id = "map";
    map_to_odom.child_frame_id = "odom";
    map_to_odom.transform.translation.x = origin[0];
    map_to_odom.transform.translation.y = origin[1];
    map_to_odom.transform.translation.z = origin[2];
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    map_to_odom.transform.rotation = tf2::toMsg(q);
    map_from_odom_ = map_to_odom.transform;
    static_tf_.sendTransform(map_to_odom);

    output_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10).reliable());
    status_ = create_publisher<std_msgs::msg::String>("/usv/localization_status", 10);
    input_ = create_subscription<nav_msgs::msg::Odometry>(
      input, rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry & msg) {onOdom(msg);});
    if (!imu.empty()) {
      imu_input_ = create_subscription<sensor_msgs::msg::Imu>(
        imu, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Imu & msg) {
          if (!validStamp(msg.header.stamp) || !validImu(msg)) {
            ++dropped_count_;
            last_imu_.reset();
          } else if (msg.header.frame_id == "imu_link" || msg.header.frame_id == "base_link") {
            // Default URDF IMU extrinsics have zero rotation.
            last_imu_ = msg;
          }
        });
    }
    status_time_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(1s, [this]() {publishStatus();});
  }

private:
  void onOdom(const nav_msgs::msg::Odometry & msg)
  {
    ++received_;
    if (!validStamp(msg.header.stamp)) {
      ++dropped_count_;
      return;
    }
    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    const sensor_msgs::msg::Imu * imu = nullptr;
    if (use_imu_ && last_imu_) {
      const auto age = (stamp - rclcpp::Time(last_imu_->header.stamp, stamp.get_clock_type())).seconds();
      if (age >= 0.0 && age <= imu_max_age_) {
        imu = &*last_imu_;
      }
    }
    const auto result = convertOdometry(msg, map_from_odom_, imu);
    if (!result) {
      ++dropped_count_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Rejected invalid odometry");
      return;
    }
    dynamic_tf_.sendTransform({result->base, result->stabilized});
    output_->publish(result->odometry);
    rpy_ = result->rpy;
    latency_ = (now() - stamp).seconds();
  }

  void publishStatus()
  {
    const auto time = std::chrono::steady_clock::now();
    const std::chrono::duration<double> elapsed = time - status_time_;
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::setprecision(8) << "{\"input_rate_hz\":" << received_ / elapsed.count()
         << ",\"dropped_count\":" << dropped_count_ << ",\"last_latency_s\":";
    if (latency_) {
      json << *latency_ << ",\"rpy_rad\":[" << rpy_[0] << ',' << rpy_[1] << ',' << rpy_[2] << ']';
    } else {
      json << "null,\"rpy_rad\":null";
    }
    json << '}';
    std_msgs::msg::String msg;
    msg.data = json.str();
    status_->publish(msg);
    received_ = 0;
    status_time_ = time;
  }

  tf2_ros::StaticTransformBroadcaster static_tf_;
  tf2_ros::TransformBroadcaster dynamic_tf_;
  geometry_msgs::msg::Transform map_from_odom_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr input_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_input_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr output_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<sensor_msgs::msg::Imu> last_imu_;
  std::optional<double> latency_;
  std::array<double, 3> rpy_{};
  std::chrono::steady_clock::time_point status_time_;
  uint64_t received_{0};
  uint64_t dropped_count_{0};
  bool use_imu_{false};
  double imu_max_age_{0.1};
};
}  // namespace usv_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<usv_localization::OdomTfBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
