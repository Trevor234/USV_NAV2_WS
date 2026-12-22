#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "mavros_msgs/msg/gpsraw.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/message_interval.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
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

int64_t stampNs(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL +
         static_cast<int64_t>(stamp.nanosec);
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
    publish_imu_stabilized_tf_ = declare_parameter("publish_imu_stabilized_tf", true);
    imu_max_age_ = declare_parameter("imu_max_age", 0.10);

    publish_mapping_odom_ = declare_parameter("publish_mapping_odom", true);
    const auto mapping_topic = declare_parameter<std::string>("mapping_odom_topic", "/odometry/fcu_3d");
    mapping_odom_frame_ = declare_parameter<std::string>("mapping_odom_frame", "map");
    mapping_child_frame_ = declare_parameter<std::string>("mapping_child_frame", "base_hull");
    require_fcu_connected_for_mapping_ =
      declare_parameter("require_fcu_connected_for_mapping", false);
    fcu_state_timeout_s_ = declare_parameter("fcu_state_timeout_s", 3.0);
    request_local_position_rate_hz_ =
      declare_parameter("request_local_position_rate_hz", 0.0);
    const auto message_interval_service =
      declare_parameter<std::string>("message_interval_service", "/mavros/set_message_interval");
    local_position_message_id_ =
      declare_parameter<int64_t>("local_position_message_id", 32);
    request_ekf_status_rate_hz_ =
      declare_parameter("request_ekf_status_rate_hz", 0.0);
    ekf_status_message_id_ =
      declare_parameter<int64_t>("ekf_status_message_id", 193);

    bridge_ekf_status_report_ = declare_parameter("bridge_ekf_status_report", false);
    const auto mavlink_source_topic = declare_parameter<std::string>(
      "mavlink_source_topic", "/uas1/mavlink_source");
    const auto estimator_status_topic = declare_parameter<std::string>(
      "estimator_status_output_topic", "/mavros/estimator_status");

    enable_gnss_quality_warnings_ = declare_parameter("enable_gnss_quality_warnings", true);
    const int64_t warn_min_fix = declare_parameter<int64_t>("gnss_warn_min_fix_type", 6);
    const int64_t warn_min_sats = declare_parameter<int64_t>("gnss_warn_min_satellites", 12);
    gnss_warn_throttle_s_ = declare_parameter("gnss_warn_throttle_s", 5.0);
    gnss_startup_warn_throttle_s_ = declare_parameter("gnss_startup_warn_throttle_s", 15.0);

    publish_gated_gps_fix_ = declare_parameter("publish_gated_gps_fix", false);
    const auto gps_fix_in = declare_parameter<std::string>(
      "gps_fix_input_topic", "/mavros/global_position/global");
    const auto gps_fix_out = declare_parameter<std::string>("gps_fix_output_topic", "/gps/fix");
    const auto gps_raw_topic = declare_parameter<std::string>(
      "gps_raw_topic", "/mavros/gpsstatus/gps1/raw");
    require_rtk_fixed_ = declare_parameter("require_rtk_fixed", true);
    require_dual_antenna_yaw_ = declare_parameter("require_dual_antenna_yaw", true);
    rtk_timeout_s_ = declare_parameter("rtk_timeout_s", 2.5);

    const auto origin = declare_parameter("map_to_odom_xyz", std::vector<double>(3, 0.0));
    const auto yaw = declare_parameter("map_to_odom_yaw", 0.0);
    if (origin.size() != 3 || !std::isfinite(yaw) || !std::isfinite(imu_max_age_) ||
      imu_max_age_ <= 0.0 || !std::isfinite(fcu_state_timeout_s_) || fcu_state_timeout_s_ <= 0.0 ||
      !std::isfinite(rtk_timeout_s_) || rtk_timeout_s_ <= 0.0 ||
      !std::isfinite(request_local_position_rate_hz_) ||
      request_local_position_rate_hz_ < 0.0 || request_local_position_rate_hz_ > 200.0 ||
      local_position_message_id_ < 0 ||
      !std::isfinite(request_ekf_status_rate_hz_) ||
      request_ekf_status_rate_hz_ < 0.0 || request_ekf_status_rate_hz_ > 50.0 ||
      ekf_status_message_id_ < 0 ||
      warn_min_fix < 0 || warn_min_fix > 8 ||
      warn_min_sats < 0 || warn_min_sats > 100 ||
      !std::isfinite(gnss_warn_throttle_s_) || gnss_warn_throttle_s_ <= 0.0 ||
      !std::isfinite(gnss_startup_warn_throttle_s_) || gnss_startup_warn_throttle_s_ <= 0.0 ||
      !std::all_of(origin.begin(), origin.end(), [](double v) {return std::isfinite(v);}))
    {
      throw std::invalid_argument("Invalid map-to-odom transform, IMU age, or timeout parameter");
    }
    gnss_warn_config_.min_fix_type = static_cast<uint8_t>(warn_min_fix);
    gnss_warn_config_.min_satellites = static_cast<uint8_t>(warn_min_sats);
    local_position_req_ = {local_position_message_id_, request_local_position_rate_hz_};
    ekf_status_req_ = {ekf_status_message_id_, request_ekf_status_rate_hz_};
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
    if (publish_mapping_odom_ && !mapping_topic.empty()) {
      mapping_output_ = create_publisher<nav_msgs::msg::Odometry>(
        mapping_topic, rclcpp::QoS(10).reliable());
    }
    if ((request_local_position_rate_hz_ > 0.0 || request_ekf_status_rate_hz_ > 0.0) &&
      !message_interval_service.empty())
    {
      message_interval_client_ = create_client<mavros_msgs::srv::MessageInterval>(
        message_interval_service);
    }
    if (require_fcu_connected_for_mapping_ || message_interval_client_) {
      state_sub_ = create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", rclcpp::SensorDataQoS(),
        [this](const mavros_msgs::msg::State & msg) {
          if (msg.connected) {
            fcu_connected_until_ = std::chrono::steady_clock::now() +
              std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(fcu_state_timeout_s_));
            if (!fcu_connected_) {
              fcu_connected_ = true;
              local_position_req_.reset();
              ekf_status_req_.reset();
              maybeRequestMessageRates();
            }
          } else {
            fcu_connected_ = false;
            local_position_req_.reset();
            ekf_status_req_.reset();
            fcu_connected_until_.reset();
          }
        });
    }
    if (bridge_ekf_status_report_ && !mavlink_source_topic.empty() &&
      !estimator_status_topic.empty())
    {
      estimator_status_pub_ = create_publisher<mavros_msgs::msg::EstimatorStatus>(
        estimator_status_topic, rclcpp::QoS(10).reliable());
      mavlink_source_sub_ = create_subscription<mavros_msgs::msg::Mavlink>(
        mavlink_source_topic, rclcpp::SensorDataQoS(),
        [this](const mavros_msgs::msg::Mavlink & msg) {onMavlinkSource(msg);});
    }
    if ((publish_gated_gps_fix_ && !gps_fix_out.empty()) || enable_gnss_quality_warnings_) {
      if (!gps_raw_topic.empty()) {
        gps_raw_sub_ = create_subscription<mavros_msgs::msg::GPSRAW>(
          gps_raw_topic, rclcpp::SensorDataQoS(),
          [this](const mavros_msgs::msg::GPSRAW & msg) {onGpsRaw(msg);});
      }
    }
    if (publish_gated_gps_fix_ && !gps_fix_out.empty()) {
      gps_fix_output_ = create_publisher<sensor_msgs::msg::NavSatFix>(
        gps_fix_out, rclcpp::QoS(5).reliable());
      gps_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        gps_fix_in, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::NavSatFix & msg) {onGpsFix(msg);});
    }

    input_ = create_subscription<nav_msgs::msg::Odometry>(
      input, rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry & msg) {onOdom(msg);});
    if (!imu.empty()) {
      imu_input_ = create_subscription<sensor_msgs::msg::Imu>(
        imu, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Imu & msg) {onImu(msg);});
    }
    status_time_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(1s, [this]() {publishStatus();});
  }

private:
  struct StreamRateRequest
  {
    int64_t message_id{0};
    double rate_hz{0.0};
    bool applied{false};
    bool in_flight{false};
    int attempts{0};
    void reset()
    {
      applied = false;
      attempts = 0;
    }
  };

  static const char * fixTypeName(uint8_t fix_type)
  {
    switch (fix_type) {
      case 0: return "NO_GPS";
      case 1: return "NO_FIX";
      case 2: return "2D_FIX";
      case 3: return "3D_FIX";
      case 4: return "DGPS";
      case 5: return "RTK_FLOAT";
      case 6: return "RTK_FIXED";
      default: return "UNKNOWN";
    }
  }

  void onMavlinkSource(const mavros_msgs::msg::Mavlink & msg)
  {
    if (!estimator_status_pub_) {
      return;
    }
    auto decoded = decodeEkfStatusReport(msg);
    if (!decoded) {
      return;
    }
    if (!validStamp(decoded->header.stamp)) {
      decoded->header.stamp = now();
    }
    if (decoded->header.frame_id.empty()) {
      decoded->header.frame_id = "base_link";
    }
    estimator_status_pub_->publish(*decoded);
  }

  void onGpsRaw(const mavros_msgs::msg::GPSRAW & msg)
  {
    const auto now_steady = std::chrono::steady_clock::now();
    if (publish_gated_gps_fix_) {
      if (rtkGateSatisfied(
          msg.fix_type, msg.yaw, require_rtk_fixed_, require_dual_antenna_yaw_))
      {
        rtk_valid_until_ = now_steady +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(rtk_timeout_s_));
      } else {
        rtk_valid_until_.reset();
      }
    }
    if (!enable_gnss_quality_warnings_) {
      return;
    }

    const auto quality = evaluateGnssQuality(
      msg.fix_type, msg.satellites_visible, gnss_warn_config_);
    const double eph_m = (msg.eph != 65535U) ? (static_cast<double>(msg.eph) * 0.01) : -1.0;

    if (!quality.rtk_degraded) {
      if (last_rtk_degraded_ && ever_had_rtk_fixed_) {
        RCLCPP_INFO(
          get_logger(),
          "RTK recovered: fix_type=%u (%s), satellites=%u, eph=%.2f m",
          static_cast<unsigned>(msg.fix_type), fixTypeName(msg.fix_type),
          static_cast<unsigned>(msg.satellites_visible), eph_m);
      }
      ever_had_rtk_fixed_ = true;
      last_rtk_degraded_ = false;
    } else if (ever_had_rtk_fixed_) {
      const bool edge = !last_rtk_degraded_ || msg.fix_type != last_fix_type_;
      const double since_warn = last_rtk_warn_time_ ?
        std::chrono::duration<double>(now_steady - *last_rtk_warn_time_).count() :
        gnss_warn_throttle_s_ + 1.0;
      if (edge || since_warn >= gnss_warn_throttle_s_) {
        RCLCPP_WARN(
          get_logger(),
          "RTK positioning degraded: fix_type=%u (%s, expected>=%u), satellites=%u, eph=%.2f m",
          static_cast<unsigned>(msg.fix_type), fixTypeName(msg.fix_type),
          static_cast<unsigned>(gnss_warn_config_.min_fix_type),
          static_cast<unsigned>(msg.satellites_visible), eph_m);
        last_rtk_warn_time_ = now_steady;
      }
      last_rtk_degraded_ = true;
    } else {
      const double since_warn = last_rtk_warn_time_ ?
        std::chrono::duration<double>(now_steady - *last_rtk_warn_time_).count() :
        gnss_startup_warn_throttle_s_ + 1.0;
      if (since_warn >= gnss_startup_warn_throttle_s_) {
        RCLCPP_WARN(
          get_logger(),
          "RTK not yet fixed: fix_type=%u (%s, expected>=%u), satellites=%u, eph=%.2f m",
          static_cast<unsigned>(msg.fix_type), fixTypeName(msg.fix_type),
          static_cast<unsigned>(gnss_warn_config_.min_fix_type),
          static_cast<unsigned>(msg.satellites_visible), eph_m);
        last_rtk_warn_time_ = now_steady;
      }
      last_rtk_degraded_ = true;
    }

    if (quality.low_satellites) {
      const bool edge = !last_low_satellites_;
      const double since_warn = last_sat_warn_time_ ?
        std::chrono::duration<double>(now_steady - *last_sat_warn_time_).count() :
        gnss_warn_throttle_s_ + 1.0;
      if (edge || since_warn >= gnss_warn_throttle_s_) {
        RCLCPP_WARN(
          get_logger(),
          "Low GNSS satellite count: %u (< %u), fix_type=%u (%s), eph=%.2f m",
          static_cast<unsigned>(msg.satellites_visible),
          static_cast<unsigned>(gnss_warn_config_.min_satellites),
          static_cast<unsigned>(msg.fix_type), fixTypeName(msg.fix_type), eph_m);
        last_sat_warn_time_ = now_steady;
      }
      last_low_satellites_ = true;
    } else if (last_low_satellites_ && msg.satellites_visible != 255U) {
      RCLCPP_INFO(
        get_logger(),
        "GNSS satellite count recovered: %u (>= %u), fix_type=%u (%s)",
        static_cast<unsigned>(msg.satellites_visible),
        static_cast<unsigned>(gnss_warn_config_.min_satellites),
        static_cast<unsigned>(msg.fix_type), fixTypeName(msg.fix_type));
      last_low_satellites_ = false;
    }
    last_fix_type_ = msg.fix_type;
  }

  void onImu(const sensor_msgs::msg::Imu & msg)
  {
    if (!validStamp(msg.header.stamp) || !validImu(msg)) {
      ++dropped_count_;
      last_imu_.reset();
      return;
    }
    if (msg.header.frame_id != "imu_link" && msg.header.frame_id != "base_link") {
      return;
    }
    // Default URDF IMU extrinsics have zero rotation.
    last_imu_ = msg;
    if (publish_imu_stabilized_tf_) {
      const int64_t ns = stampNs(msg.header.stamp);
      if (ns > last_stabilized_stamp_ns_) {
        const auto stabilized = stabilizedTransformFromImu(msg);
        if (stabilized) {
          dynamic_tf_.sendTransform(*stabilized);
          last_stabilized_stamp_ns_ = ns;
        }
      }
    }
  }

  void onGpsFix(const sensor_msgs::msg::NavSatFix & msg)
  {
    if (!gps_fix_output_ || !validStamp(msg.header.stamp) || !validFix(msg)) {
      return;
    }
    const auto now_steady = std::chrono::steady_clock::now();
    if ((require_rtk_fixed_ || require_dual_antenna_yaw_) &&
      (!rtk_valid_until_ || now_steady >= *rtk_valid_until_))
    {
      return;
    }
    const int64_t ns = stampNs(msg.header.stamp);
    if (ns <= last_fix_stamp_ns_) {
      return;
    }
    last_fix_stamp_ns_ = ns;
    gps_fix_output_->publish(msg);
  }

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
    const int64_t ns = stampNs(msg.header.stamp);
    if (ns > last_stabilized_stamp_ns_) {
      dynamic_tf_.sendTransform({result->base, result->stabilized});
      last_stabilized_stamp_ns_ = ns;
    } else {
      dynamic_tf_.sendTransform(result->base);
    }
    output_->publish(result->odometry);

    if (mapping_output_ && ns > last_mapping_stamp_ns_) {
      const bool connected_ok = !require_fcu_connected_for_mapping_ ||
        (fcu_connected_until_ && std::chrono::steady_clock::now() < *fcu_connected_until_);
      if (connected_ok) {
        const auto mapping = buildMappingOdometry(
          msg, mapping_odom_frame_, mapping_child_frame_);
        if (mapping) {
          mapping_output_->publish(*mapping);
          last_mapping_stamp_ns_ = ns;
        }
      }
    }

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
    maybeRequestMessageRates();
  }

  void maybeRequestMessageRates()
  {
    maybeRequestRate(local_position_req_);
    maybeRequestRate(ekf_status_req_);
  }

  void maybeRequestRate(StreamRateRequest & target)
  {
    constexpr int kMaxAttempts = 10;
    if (!message_interval_client_ || !fcu_connected_ || target.rate_hz <= 0.0 ||
      target.applied || target.in_flight || target.attempts >= kMaxAttempts)
    {
      return;
    }
    if (!message_interval_client_->service_is_ready()) {
      return;
    }
    auto req = std::make_shared<mavros_msgs::srv::MessageInterval::Request>();
    req->message_id = static_cast<uint32_t>(target.message_id);
    req->message_rate = static_cast<float>(target.rate_hz);
    target.in_flight = true;
    ++target.attempts;
    message_interval_client_->async_send_request(
      req,
      [this, &target](rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedFuture future) {
        target.in_flight = false;
        const auto response = future.get();
        if (response && response->success) {
          target.applied = true;
          RCLCPP_INFO(
            get_logger(),
            "Locked MAVLink message %ld rate to %.1f Hz",
            static_cast<long>(target.message_id),
            target.rate_hz);
        } else {
          RCLCPP_WARN(
            get_logger(),
            "Failed to set MAVLink message %ld rate to %.1f Hz (attempt %d/%d)",
            static_cast<long>(target.message_id),
            target.rate_hz,
            target.attempts,
            kMaxAttempts);
        }
      });
  }

  tf2_ros::StaticTransformBroadcaster static_tf_;
  tf2_ros::TransformBroadcaster dynamic_tf_;
  geometry_msgs::msg::Transform map_from_odom_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr input_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_input_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<mavros_msgs::msg::GPSRAW>::SharedPtr gps_raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_sub_;
  rclcpp::Subscription<mavros_msgs::msg::Mavlink>::SharedPtr mavlink_source_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr output_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr mapping_output_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_output_;
  rclcpp::Publisher<mavros_msgs::msg::EstimatorStatus>::SharedPtr estimator_status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedPtr message_interval_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<sensor_msgs::msg::Imu> last_imu_;
  std::optional<double> latency_;
  std::optional<std::chrono::steady_clock::time_point> fcu_connected_until_;
  std::optional<std::chrono::steady_clock::time_point> rtk_valid_until_;
  std::array<double, 3> rpy_{};
  std::chrono::steady_clock::time_point status_time_;
  uint64_t received_{0};
  uint64_t dropped_count_{0};
  int64_t last_stabilized_stamp_ns_{0};
  int64_t last_mapping_stamp_ns_{0};
  int64_t last_fix_stamp_ns_{0};
  bool use_imu_{false};
  bool publish_imu_stabilized_tf_{true};
  bool publish_mapping_odom_{true};
  bool require_fcu_connected_for_mapping_{false};
  bool publish_gated_gps_fix_{false};
  bool require_rtk_fixed_{true};
  bool require_dual_antenna_yaw_{true};
  double imu_max_age_{0.1};
  double fcu_state_timeout_s_{3.0};
  double rtk_timeout_s_{2.5};
  double request_local_position_rate_hz_{0.0};
  int64_t local_position_message_id_{32};
  double request_ekf_status_rate_hz_{0.0};
  int64_t ekf_status_message_id_{193};
  bool bridge_ekf_status_report_{false};
  bool enable_gnss_quality_warnings_{true};
  GnssWarningConfig gnss_warn_config_{};
  double gnss_warn_throttle_s_{5.0};
  double gnss_startup_warn_throttle_s_{15.0};
  bool ever_had_rtk_fixed_{false};
  bool last_rtk_degraded_{false};
  bool last_low_satellites_{false};
  uint8_t last_fix_type_{0};
  std::optional<std::chrono::steady_clock::time_point> last_rtk_warn_time_;
  std::optional<std::chrono::steady_clock::time_point> last_sat_warn_time_;
  bool fcu_connected_{false};
  StreamRateRequest local_position_req_{};
  StreamRateRequest ekf_status_req_{};
  std::string mapping_odom_frame_{"map"};
  std::string mapping_child_frame_{"base_hull"};
};
}  // namespace usv_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<usv_localization::OdomTfBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
