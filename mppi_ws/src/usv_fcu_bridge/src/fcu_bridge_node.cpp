#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "mavros_msgs/msg/override_rc_in.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "usv_fcu_bridge/safety_monitor.hpp"

namespace
{
volatile std::sig_atomic_t stop_requested = 0;

void requestStop(int)
{
  stop_requested = 1;
}
}  // namespace

namespace usv_fcu_bridge
{
namespace
{
using Steady = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct SampleTime
{
  int64_t source_ns{};
  Steady::time_point received{};
};

int64_t stampNs(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
    return 0;
  }
  return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

double sampleAge(
  SampleTime sample, int64_t now_ns, Steady::time_point now_steady, bool use_sim_time)
{
  if (sample.source_ns == 0) {
    return missing;
  }
  const double source_age = static_cast<double>(now_ns - sample.source_ns) * 1e-9;
  if (source_age < 0.0 || use_sim_time) {
    return source_age;
  }
  const double receive_age = std::chrono::duration<double>(now_steady - sample.received).count();
  return std::max(source_age, receive_age);
}

template<typename Vector>
bool finite(const Vector & v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

constexpr std::pair<Reason, const char *> reason_names[] = {
  {StateMissing, "fcu_state_missing"}, {StateTimeout, "fcu_state_timeout"},
  {Disconnected, "fcu_disconnected"}, {Disarmed, "fcu_disarmed"},
  {ModeMismatch, "fcu_mode_mismatch"}, {OdomMissing, "odom_missing"},
  {OdomInvalid, "odom_invalid"}, {OdomTimeout, "odom_timeout"},
  {CommandMissing, "cmd_missing"}, {CommandInvalid, "cmd_invalid"}, {CommandTimeout, "cmd_timeout"},
  {Geofence, "geofence_breach"}, {Overspeed, "overspeed"}, {BatteryMissing, "battery_missing"},
  {BatteryTimeout, "battery_timeout"}, {LowBattery, "low_battery"},
  {CriticalBattery, "critical_battery"}, {MissionHold, "mission_hold"},
};

void jsonNumber(std::ostream & stream, const char * key, double value)
{
  stream << ",\"" << key << "\":";
  if (std::isfinite(value)) {
    stream << value;
  } else {
    stream << "null";
  }
}
}  // namespace

class FcuBridgeNode : public rclcpp::Node
{
public:
  FcuBridgeNode()
  : Node("usv_fcu_bridge"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    const auto mode = declare_parameter<std::string>("output_mode", "mavros_guided_vel");
    vrx_ = mode == "vrx_thrust";
    const auto modes = declare_parameter(
      "allowed_fcu_modes", mode == "mavros_guided_vel" ?
      std::vector<std::string>{"GUIDED"} : std::vector<std::string>{});
    const bool auto_arm = declare_parameter("auto_arm", false);
    const bool auto_switch = declare_parameter("auto_mode_switch", false);
    const auto failsafe = declare_parameter<std::string>("failsafe_mode", "report");
    if (auto_arm || auto_switch || failsafe != "report") {
      throw std::invalid_argument("FCU bridge requires report-only safety and operator arming/mode");
    }

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    fence_frame_ = declare_parameter<std::string>("fence_frame", "map");
    SafetyConfig config;
    const auto legacy_cmd_timeout = vrx_ ? declare_parameter("cmd_timeout", 0.3) : 0.5;
    const auto legacy_odom_timeout = vrx_ ? declare_parameter("odom_timeout", 1.0) : 1.0;
    config.state_timeout_s = declare_parameter("state_timeout_s", config.state_timeout_s);
    config.odom_timeout_s = declare_parameter("odom_timeout_s", legacy_odom_timeout);
    config.cmd_timeout_s = declare_parameter("cmd_timeout_s", legacy_cmd_timeout);
    config.geofence_center_x = declare_parameter("geofence_center_x", config.geofence_center_x);
    config.geofence_center_y = declare_parameter("geofence_center_y", config.geofence_center_y);
    config.geofence_radius = declare_parameter("geofence_radius", config.geofence_radius);
    config.max_speed_mps = declare_parameter("max_speed_mps", config.max_speed_mps);
    config.low_battery_v = declare_parameter("low_battery_v", config.low_battery_v);
    config.critical_battery_v = declare_parameter("critical_battery_v", config.critical_battery_v);
    config.battery_timeout_s = declare_parameter("battery_timeout_s", config.battery_timeout_s);
    config.hold_timeout_s = declare_parameter("hold_timeout_s", config.hold_timeout_s);
    config.require_battery = declare_parameter("require_battery", config.require_battery);
    monitor_ = std::make_unique<SafetyMonitor>(config, mode, modes);

    const double rate_hz = declare_parameter("control_rate_hz", vrx_ ? 50.0 : 20.0);
    if (!std::isfinite(rate_hz) || rate_hz < 1.0 || rate_hz > 1000.0) {
      throw std::invalid_argument("Invalid bridge control_rate_hz");
    }
    cycle_seconds_ = 1.0 / rate_hz;
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(cycle_seconds_));
    use_sim_time_ = get_parameter("use_sim_time").as_bool();
    const auto input_mode = declare_parameter<std::string>("thrust_input_mode", "inverse_dynamics");
    if (input_mode != "inverse_dynamics" && input_mode != "mppi_thrust") {
      throw std::invalid_argument("Invalid thrust_input_mode");
    }
    direct_thrust_ = mode == "mavros_rc_thrust" && input_mode == "mppi_thrust";
    if (!vrx_) {
      const auto min_u = declare_parameter("vx_min", 0.0);
      const auto max_u = declare_parameter("vx_max", 0.8);
      const auto max_r = declare_parameter("wz_max", 0.45);
      const auto max_override_u = declare_parameter("max_override_vx", 0.0);
      default_vx_max_ = max_u;
      max_override_vx_ = max_override_u > max_u ?
        std::min(max_override_u, config.max_speed_mps) : max_u;
      velocity_ = std::make_unique<GuidedVelocity>(min_u, max_u, max_r);
    }
    RcConfig rc_config;
    if (mode != "mavros_guided_vel") {
      rc_config.max_forward = declare_parameter("T_max_forward", rc_config.max_forward);
      rc_config.max_reverse = declare_parameter("T_max_reverse", rc_config.max_reverse);
      rc_config.max_rate = declare_parameter("dT_max", rc_config.max_rate);
    }
    if (vrx_ || (mode == "mavros_rc_thrust" && !direct_thrust_)) {
      const ThrustConfig inverse{
        declare_parameter("d_thruster", missing),
        declare_parameter("Xu", missing), declare_parameter("Xuu", missing),
        declare_parameter("Nr", missing), declare_parameter("Nrr", missing),
        rc_config.max_forward, rc_config.max_reverse, rc_config.max_rate,
        declare_parameter("kp_u", 12.0), declare_parameter("kp_r", 9.0),
        config.cmd_timeout_s, config.odom_timeout_s};
      inverse_ = std::make_unique<VrxThrust>(inverse);
      thrust_controller_ = std::make_unique<ThrustController>(*inverse_, inverse);
    }
    if (mode == "mavros_rc_thrust") {
      rc_config.steering_channel = declare_parameter("rc_steering_channel", 0);
      rc_config.throttle_channel = declare_parameter("rc_throttle_channel", 2);
      rc_config.min_pwm = declare_parameter("rc_pwm_min", kRcPwmMin);
      rc_config.center_pwm = declare_parameter("rc_pwm_center", kRcPwmCenter);
      rc_config.max_pwm = declare_parameter("rc_pwm_max", kRcPwmMax);
      rc_config.steering_sign = declare_parameter("steering_sign", -1.0);
      rc_config.throttle_sign = declare_parameter("throttle_sign", 1.0);
      rc_config.steering_gain = declare_parameter("steering_gain", 0.4);
      rc_config.throttle_gain = declare_parameter("throttle_gain", 0.75);
      rc_ = std::make_unique<RcThrust>(rc_config);
      rc_pub_ = create_publisher<mavros_msgs::msg::OverrideRCIn>("/mavros/rc/override", 1);
    } else if (vrx_) {
      left_ = create_publisher<std_msgs::msg::Float64>("/usv/thrust/left", 1);
      right_ = create_publisher<std_msgs::msg::Float64>("/usv/thrust/right", 1);
    } else {
      guided_.header.frame_id = "base_link";
      guided_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        "/mavros/setpoint_velocity/cmd_vel", 1);
    }

    if (direct_thrust_) {
      thrust_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
        "/usv/mppi_thrust", 1, [this](const geometry_msgs::msg::Vector3Stamped & msg) {
          cmd_time_ = {stampNs(msg.header.stamp), Steady::now()};
          inputs_.command_valid = msg.header.frame_id == "base_link" && cmd_time_.source_ns > 0 &&
            finite(msg.vector);
          thrust_demand_ = {msg.vector.x, msg.vector.y};
        });
    } else {
      cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/cmd_vel", 1, [this](const geometry_msgs::msg::TwistStamped & msg) {onCommand(msg);});
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS().keep_last(1),
      [this](const nav_msgs::msg::Odometry & msg) {onOdometry(msg);});
    if (!vrx_) {
      state_sub_ = create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", rclcpp::SensorDataQoS().keep_last(1),
        [this](const mavros_msgs::msg::State & msg) {
          state_time_ = {stampNs(msg.header.stamp), Steady::now()};
          inputs_.connected = msg.connected;
          inputs_.armed = msg.armed;
          fcu_mode_ = msg.mode;
        });
      battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
        "/mavros/battery", rclcpp::SensorDataQoS().keep_last(1),
        [this](const sensor_msgs::msg::BatteryState & msg) {
          const auto stamp = stampNs(msg.header.stamp);
          // MAVLink SYS_STATUS uses UINT16_MAX millivolts for unavailable voltage.
          if (stamp > 0 && std::isfinite(msg.voltage) && msg.voltage > 0.0F &&
            std::abs(msg.voltage - 65.535F) > 0.0001F)
          {
            battery_time_ = {stamp, Steady::now()};
            inputs_.battery_v = msg.voltage;
          }
        });
      hold_sub_ = create_subscription<std_msgs::msg::Header>(
        "/usv/mission/hold", 1,
        [this](const std_msgs::msg::Header & msg) {
          const auto stamp = stampNs(msg.stamp);
          if (stamp > 0) {
            hold_time_ = {stamp, Steady::now()};
          }
        });
      speed_override_sub_ = create_subscription<std_msgs::msg::Float64>(
        "/usv/mission/speed_limit_override", 10,
        [this](const std_msgs::msg::Float64 & msg) {
          if (!velocity_ || !std::isfinite(msg.data) || msg.data < 0.0) {
            return;
          }
          if (msg.data == 0.0) {
            velocity_->setMaxSpeed(default_vx_max_);
          } else {
            velocity_->setMaxSpeed(std::clamp(msg.data, 0.01, max_override_vx_));
          }
        });
    }

    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/usv/fcu_bridge/status", rclcpp::QoS(1).transient_local());
    if (use_sim_time_) {
      tick_ = rclcpp::create_timer(this, get_clock(), period, [this]() {onTick();});
    } else {
      tick_ = create_wall_timer(period, [this]() {onTick();});
    }
    status_tick_ = create_wall_timer(100ms, [this]() {publishStatus();});
  }

  void stop()
  {
    tick_->cancel();
    // Keep the publisher alive and allow DDS time to transmit before ROS shutdown.
    for (int i = 0; i < 3; ++i) {
      publishOutput({}, cycle_seconds_);
      std::this_thread::sleep_for(std::chrono::duration<double>(cycle_seconds_));
    }
  }

private:
  void onCommand(const geometry_msgs::msg::TwistStamped & msg)
  {
    cmd_time_ = {stampNs(msg.header.stamp), Steady::now()};
    inputs_.command_valid = msg.header.frame_id == "base_link" && cmd_time_.source_ns > 0 &&
      finite(msg.twist.linear) && finite(msg.twist.angular);
    velocity_demand_ = {msg.twist.linear.x, msg.twist.angular.z};
    if (thrust_controller_) {
      auto command = msg;
      if (!vrx_ && inputs_.command_valid) {
        velocity_demand_ = velocity_->output({SafetyState::Active}, velocity_demand_);
        command.twist.linear.x = velocity_demand_.u;
        command.twist.angular.z = velocity_demand_.r;
      }
      thrust_controller_->setCommand(command, now().nanoseconds());
    }
  }

  void onOdometry(const nav_msgs::msg::Odometry & msg)
  {
    odom_time_ = {stampNs(msg.header.stamp), Steady::now()};
    const auto & pose = msg.pose.pose;
    const auto & twist = msg.twist.twist;
    const auto finite_covariance = [](const auto & entries) {
        return std::all_of(entries.begin(), entries.end(), [](double v) {return std::isfinite(v);});
      };
    inputs_.odom_valid = msg.header.frame_id == odom_frame_ && msg.child_frame_id == "base_link" &&
      odom_time_.source_ns > 0 && finite(pose.position) && finite(pose.orientation) &&
      std::isfinite(pose.orientation.w) && finite(twist.linear) && finite(twist.angular) &&
      finite_covariance(msg.pose.covariance) && finite_covariance(msg.twist.covariance);
    if (!inputs_.odom_valid) {
      return;
    }
    geometry_msgs::msg::PointStamped point;
    point.header = msg.header;
    point.point = pose.position;
    try {
      const auto map_point = tf_buffer_.transform(point, fence_frame_);
      inputs_.x = map_point.point.x;
      inputs_.y = map_point.point.y;
    } catch (const tf2::TransformException &) {
      inputs_.odom_valid = false;
      return;
    }
    inputs_.u = twist.linear.x;
    inputs_.v = twist.linear.y;
    if (thrust_controller_) {
      thrust_controller_->setOdometry(
        twist.linear.x, twist.angular.z, odom_time_.source_ns, now().nanoseconds());
    }
  }

  void onTick()
  {
    const auto time = now().nanoseconds();
    const auto steady = Steady::now();
    inputs_.mode = fcu_mode_;
    inputs_.state_age_s = sampleAge(state_time_, time, steady, use_sim_time_);
    inputs_.odom_age_s = sampleAge(odom_time_, time, steady, use_sim_time_);
    inputs_.cmd_age_s = sampleAge(cmd_time_, time, steady, use_sim_time_);
    inputs_.battery_age_s = sampleAge(battery_time_, time, steady, use_sim_time_);
    inputs_.hold_age_s = sampleAge(hold_time_, time, steady, use_sim_time_);
    const double elapsed = previous_tick_ > 0 ?
      static_cast<double>(time - previous_tick_) * 1e-9 : cycle_seconds_;
    previous_tick_ = time;
    const auto next = monitor_->evaluate(inputs_);
    const bool changed = next.state != report_.state || next.reasons != report_.reasons;
    report_ = next;
    publishOutput(report_, vrx_ ? elapsed : std::min(elapsed, cycle_seconds_));
    if (changed) {
      publishStatus();
    }
  }

  void publishOutput(const SafetyReport & report, double dt)
  {
    if (guided_pub_) {
      const auto demand = velocity_->output(report, velocity_demand_);
      guided_.header.stamp = now();
      guided_.twist.linear.x = demand.u;
      guided_.twist.angular.z = demand.r;
      guided_pub_->publish(guided_);
      return;
    }

    Thrust thrust{};
    if (thrust_controller_) {
      if (report.active() && (vrx_ || velocity_demand_.u != 0.0 || velocity_demand_.r != 0.0)) {
        thrust = thrust_controller_->update(previous_tick_, dt);
      } else {
        inverse_->reset();
      }
    } else {
      thrust = thrust_demand_;
    }

    if (rc_pub_) {
      mavros_msgs::msg::OverrideRCIn message;
      message.channels = rc_->output(report, thrust, dt);
      rc_pub_->publish(message);
    } else {
      std_msgs::msg::Float64 message;
      message.data = thrust.left;
      left_->publish(message);
      message.data = thrust.right;
      right_->publish(message);
    }
  }

  void publishStatus()
  {
    const char * state = report_.active() ? "ACTIVE" :
      (report_.state == SafetyState::Failsafe ? "FAILSAFE" : "STANDBY");
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::setprecision(8) << "{\"state\":\"" << state << "\",\"reasons\":[";
    const char * separator = "";
    for (const auto & entry : reason_names) {
      if (report_.reasons & entry.first) {
        json << separator << std::quoted(entry.second);
        separator = ",";
      }
    }
    auto mode = fcu_mode_;
    mode.erase(std::remove_if(mode.begin(), mode.end(), [](unsigned char c) {return c < 32;}), mode.end());
    json << "],\"fcu_mode\":" << std::quoted(mode) << ",\"armed\":" << std::boolalpha << inputs_.armed;
    jsonNumber(json, "distance_from_home_m", report_.distance_from_home_m);
    jsonNumber(json, "battery_v", inputs_.battery_v);
    jsonNumber(json, "odom_age_s", inputs_.odom_age_s);
    jsonNumber(json, "cmd_age_s", inputs_.cmd_age_s);
    json << '}';
    std_msgs::msg::String message;
    message.data = json.str();
    status_pub_->publish(message);
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  bool vrx_{}, direct_thrust_{}, use_sim_time_{};
  double cycle_seconds_{};
  double default_vx_max_{0.8}, max_override_vx_{0.8};
  int64_t previous_tick_{};
  SafetyInputs inputs_;
  SafetyReport report_;
  SampleTime state_time_, odom_time_, cmd_time_, battery_time_, hold_time_;
  std::string fcu_mode_, odom_frame_, fence_frame_;
  Thrust thrust_demand_;
  Velocity velocity_demand_;
  geometry_msgs::msg::TwistStamped guided_;
  std::unique_ptr<SafetyMonitor> monitor_;
  std::unique_ptr<GuidedVelocity> velocity_;
  std::unique_ptr<RcThrust> rc_;
  std::unique_ptr<VrxThrust> inverse_;
  std::unique_ptr<ThrustController> thrust_controller_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_, right_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr guided_pub_;
  rclcpp::Publisher<mavros_msgs::msg::OverrideRCIn>::SharedPtr rc_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr thrust_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr hold_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_override_sub_;
  rclcpp::TimerBase::SharedPtr tick_, status_tick_;
};
}  // namespace usv_fcu_bridge

int main(int argc, char ** argv)
{
  std::signal(SIGINT, requestStop);
  std::signal(SIGTERM, requestStop);
  rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  int result = 0;
  try {
    const auto node = std::make_shared<usv_fcu_bridge::FcuBridgeNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !stop_requested) {
      executor.spin_once(std::chrono::milliseconds(20));
    }
    if (rclcpp::ok()) {
      node->stop();
    }
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("usv_fcu_bridge"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
