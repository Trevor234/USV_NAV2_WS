#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "mavros_msgs/msg/esc_telemetry.hpp"
#include "mavros_msgs/msg/override_rc_in.hpp"
#include "mavros_msgs/msg/rc_out.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "usv_fcu_bridge/direct_thrust_gate.hpp"
#include "usv_fcu_bridge/hold_reverse_guard.hpp"
#include "usv_fcu_bridge/propulsion_monitor.hpp"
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
  {PropulsionOverload, "propulsion_overload"}, {PropulsionAsymmetry, "propulsion_asymmetry"},
  {PropulsionFouled, "propulsion_fouled"}, {PropulsionStalled, "propulsion_stalled"},
  {ReverseNotPermitted, "reverse_not_permitted"}, {ReverseAttitudeLimit, "reverse_attitude_limit"},
  {ReverseRpmLimit, "reverse_rpm_limit"},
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
    cmd_timeout_s_ = config.cmd_timeout_s;
    config.geofence_center_x = declare_parameter("geofence_center_x", config.geofence_center_x);
    config.geofence_center_y = declare_parameter("geofence_center_y", config.geofence_center_y);
    config.geofence_radius = declare_parameter("geofence_radius", config.geofence_radius);
    config.max_speed_mps = declare_parameter("max_speed_mps", config.max_speed_mps);
    config.low_battery_v = declare_parameter("low_battery_v", config.low_battery_v);
    config.critical_battery_v = declare_parameter("critical_battery_v", config.critical_battery_v);
    config.battery_timeout_s = declare_parameter("battery_timeout_s", config.battery_timeout_s);
    config.hold_timeout_s = declare_parameter("hold_timeout_s", config.hold_timeout_s);
    config.require_battery = declare_parameter("require_battery", config.require_battery);
    config.propulsion_fault_triggers_failsafe = declare_parameter(
      "propulsion_fault_triggers_failsafe", config.propulsion_fault_triggers_failsafe);
    monitor_ = std::make_unique<SafetyMonitor>(config, mode, modes);

    direct_fallback_delay_s_ = declare_parameter("direct_fallback_delay_s", 0.25);
    if (!std::isfinite(direct_fallback_delay_s_) || direct_fallback_delay_s_ <= 0.0 ||
      direct_fallback_delay_s_ >= config.cmd_timeout_s)
    {
      throw std::invalid_argument("direct_fallback_delay_s must be in (0, cmd_timeout_s)");
    }
    hold_reverse_max_thrust_n_ = declare_parameter("hold_reverse_max_thrust_n", 6.0);
    if (!std::isfinite(hold_reverse_max_thrust_n_) || hold_reverse_max_thrust_n_ < 0.0) {
      throw std::invalid_argument("hold_reverse_max_thrust_n must be finite and nonnegative");
    }
    spin_max_thrust_n_ = declare_parameter("spin_max_thrust_n", 8.0);
    if (!std::isfinite(spin_max_thrust_n_) || spin_max_thrust_n_ < 0.0) {
      throw std::invalid_argument("spin_max_thrust_n must be finite and nonnegative");
    }
    direct_allow_unpermitted_reverse_ = declare_parameter(
      "direct_allow_unpermitted_reverse", false);

    PropulsionMonitorConfig pcfg;
    pcfg.enabled = declare_parameter("propulsion_monitor_enabled", !vrx_);
    pcfg.esc_left_index = declare_parameter("propulsion_esc_left_index", pcfg.esc_left_index);
    pcfg.esc_right_index = declare_parameter("propulsion_esc_right_index", pcfg.esc_right_index);
    pcfg.rc_out_left_channel = declare_parameter(
      "propulsion_rc_out_left_channel", pcfg.rc_out_left_channel);
    pcfg.rc_out_right_channel = declare_parameter(
      "propulsion_rc_out_right_channel", pcfg.rc_out_right_channel);
    pcfg.pwm_center = declare_parameter("propulsion_pwm_center", pcfg.pwm_center);
    pcfg.forward_pwm_deadband = declare_parameter(
      "propulsion_forward_pwm_deadband", pcfg.forward_pwm_deadband);
    pcfg.nominal_voltage_v = declare_parameter(
      "propulsion_nominal_voltage_v", pcfg.nominal_voltage_v);
    pcfg.window_s = declare_parameter("propulsion_window_s", pcfg.window_s);
    pcfg.persist_s = declare_parameter("propulsion_persist_s", pcfg.persist_s);
    pcfg.clear_s = declare_parameter("propulsion_clear_s", pcfg.clear_s);
    pcfg.esc_timeout_s = declare_parameter("propulsion_esc_timeout_s", pcfg.esc_timeout_s);
    pcfg.min_rpm_for_kq = declare_parameter("propulsion_min_rpm_for_kq", pcfg.min_rpm_for_kq);
    pcfg.min_pwm_delta_for_eta = declare_parameter(
      "propulsion_min_pwm_delta_for_eta", pcfg.min_pwm_delta_for_eta);
    pcfg.warn_min_current_a = declare_parameter(
      "propulsion_warn_min_current_a", pcfg.warn_min_current_a);
    pcfg.warn_kq_threshold = declare_parameter(
      "propulsion_warn_kq_threshold", pcfg.warn_kq_threshold);
    pcfg.warn_min_pwm_delta_for_eta = declare_parameter(
      "propulsion_warn_min_pwm_delta_for_eta", pcfg.warn_min_pwm_delta_for_eta);
    pcfg.warn_eta_v_threshold = declare_parameter(
      "propulsion_warn_eta_v_threshold", pcfg.warn_eta_v_threshold);
    pcfg.fault_min_current_a = declare_parameter(
      "propulsion_fault_min_current_a", pcfg.fault_min_current_a);
    pcfg.fault_kq_threshold = declare_parameter(
      "propulsion_fault_kq_threshold", pcfg.fault_kq_threshold);
    pcfg.fault_eta_v_threshold = declare_parameter(
      "propulsion_fault_eta_v_threshold", pcfg.fault_eta_v_threshold);
    pcfg.straight_max_yaw_rate_radps = declare_parameter(
      "propulsion_straight_max_yaw_rate_radps", pcfg.straight_max_yaw_rate_radps);
    pcfg.warn_asym_current_diff_a = declare_parameter(
      "propulsion_warn_asym_current_diff_a", pcfg.warn_asym_current_diff_a);
    pcfg.warn_asym_current_ratio = declare_parameter(
      "propulsion_warn_asym_current_ratio", pcfg.warn_asym_current_ratio);
    pcfg.fault_asym_current_diff_a = declare_parameter(
      "propulsion_fault_asym_current_diff_a", pcfg.fault_asym_current_diff_a);
    pcfg.fault_asym_current_ratio = declare_parameter(
      "propulsion_fault_asym_current_ratio", pcfg.fault_asym_current_ratio);
    pcfg.stall_min_pwm_delta = declare_parameter(
      "propulsion_stall_min_pwm_delta", pcfg.stall_min_pwm_delta);
    pcfg.stall_min_current_a = declare_parameter(
      "propulsion_stall_min_current_a", pcfg.stall_min_current_a);
    pcfg.stall_max_rpm = declare_parameter("propulsion_stall_max_rpm", pcfg.stall_max_rpm);
    propulsion_cfg_ = pcfg;
    propulsion_monitor_ = std::make_unique<PropulsionHealthMonitor>(pcfg);

    HoldReverseConfig hcfg;
    hcfg.enabled = declare_parameter("hold_reverse_enabled", false);
    hcfg.max_reverse_speed_mps = declare_parameter(
      "hold_reverse_max_reverse_speed_mps", hcfg.max_reverse_speed_mps);
    hcfg.min_reverse_speed_mps = declare_parameter(
      "hold_reverse_min_reverse_speed_mps", hcfg.min_reverse_speed_mps);
    hcfg.soft_derate_speed_mps = declare_parameter(
      "hold_reverse_soft_derate_speed_mps", hcfg.soft_derate_speed_mps);
    hcfg.max_reverse_rpm = declare_parameter("hold_reverse_max_reverse_rpm", hcfg.max_reverse_rpm);
    hcfg.min_reverse_pwm = declare_parameter("hold_reverse_min_reverse_pwm", hcfg.min_reverse_pwm);
    hcfg.reverse_pwm_threshold = declare_parameter(
      "hold_reverse_pwm_threshold", hcfg.reverse_pwm_threshold);
    hcfg.permit_timeout_s = declare_parameter(
      "hold_reverse_permit_timeout_s", hcfg.permit_timeout_s);
    hcfg.pitch_lead_s = declare_parameter("hold_reverse_pitch_lead_s", hcfg.pitch_lead_s);
    hcfg.soft_pitch_nose_up_delta_deg = declare_parameter(
      "hold_reverse_soft_pitch_nose_up_delta_deg", hcfg.soft_pitch_nose_up_delta_deg);
    hcfg.soft_pitch_nose_up_pred_deg = declare_parameter(
      "hold_reverse_soft_pitch_nose_up_pred_deg", hcfg.soft_pitch_nose_up_pred_deg);
    hcfg.max_pitch_nose_up_delta_deg = declare_parameter(
      "hold_reverse_max_pitch_nose_up_delta_deg", hcfg.max_pitch_nose_up_delta_deg);
    hcfg.max_pitch_nose_up_pred_deg = declare_parameter(
      "hold_reverse_max_pitch_nose_up_pred_deg", hcfg.max_pitch_nose_up_pred_deg);
    hcfg.max_pitch_nose_down_delta_deg = declare_parameter(
      "hold_reverse_max_pitch_nose_down_delta_deg", hcfg.max_pitch_nose_down_delta_deg);
    hcfg.max_abs_nose_up_pitch_deg = declare_parameter(
      "hold_reverse_max_abs_nose_up_pitch_deg", hcfg.max_abs_nose_up_pitch_deg);
    hcfg.max_abs_nose_down_pitch_deg = declare_parameter(
      "hold_reverse_max_abs_nose_down_pitch_deg", hcfg.max_abs_nose_down_pitch_deg);
    hcfg.max_abs_roll_deg = declare_parameter(
      "hold_reverse_max_abs_roll_deg", hcfg.max_abs_roll_deg);
    hcfg.baseline_min_pitch_deg = declare_parameter(
      "hold_reverse_baseline_min_pitch_deg", hcfg.baseline_min_pitch_deg);
    hcfg.baseline_max_pitch_deg = declare_parameter(
      "hold_reverse_baseline_max_pitch_deg", hcfg.baseline_max_pitch_deg);
    hcfg.attitude_trip_persist_s = declare_parameter(
      "hold_reverse_attitude_trip_persist_s", hcfg.attitude_trip_persist_s);
    hcfg.attitude_cooldown_s = declare_parameter(
      "hold_reverse_attitude_cooldown_s", hcfg.attitude_cooldown_s);
    hcfg.settle_pitch_delta_deg = declare_parameter(
      "hold_reverse_settle_pitch_delta_deg", hcfg.settle_pitch_delta_deg);
    hcfg.settle_pitch_rate_degps = declare_parameter(
      "hold_reverse_settle_pitch_rate_degps", hcfg.settle_pitch_rate_degps);
    hcfg.settle_duration_s = declare_parameter(
      "hold_reverse_settle_duration_s", hcfg.settle_duration_s);
    hold_reverse_permit_topic_ = declare_parameter<std::string>(
      "hold_reverse_permit_topic", "/usv/mission/hold_reverse_permit");
    hold_reverse_cfg_ = hcfg;
    hold_reverse_guard_ = std::make_unique<HoldReverseGuard>(hcfg);
    steady_start_ = Steady::now();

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
      default_vx_min_ = min_u;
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
    if (vrx_ || mode == "mavros_rc_thrust") {
      const double fallback_max_rev = direct_thrust_ ?
        std::min(
          rc_config.max_reverse,
          std::max({hold_reverse_max_thrust_n_, spin_max_thrust_n_, 1e-3})) :
        rc_config.max_reverse;
      const ThrustConfig inverse{
        declare_parameter("d_thruster", missing),
        declare_parameter("Xu", missing), declare_parameter("Xuu", missing),
        declare_parameter("Nr", missing), declare_parameter("Nrr", missing),
        rc_config.max_forward, fallback_max_rev, rc_config.max_rate,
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

    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 1, [this](const geometry_msgs::msg::TwistStamped & msg) {onCommand(msg);});
    if (direct_thrust_) {
      thrust_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
        "/usv/mppi_thrust", 1, [this](const geometry_msgs::msg::Vector3Stamped & msg) {
          direct_thrust_time_ = {stampNs(msg.header.stamp), Steady::now()};
          direct_thrust_valid_ = msg.header.frame_id == "base_link" &&
            direct_thrust_time_.source_ns > 0 && finite(msg.vector);
          thrust_demand_ = {msg.vector.x, msg.vector.y};
        });
      smooth_cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/cmd_vel_smoothed", 1, [this](const geometry_msgs::msg::TwistStamped & msg) {
          smooth_vel_gate_time_ = {stampNs(msg.header.stamp), Steady::now()};
          updateVelocityGate(
            smooth_vel_gate_, msg.header.frame_id == "base_link",
            smooth_vel_gate_time_.source_ns > 0,
            finite(msg.twist.linear) && finite(msg.twist.angular),
            msg.twist.linear.x, msg.twist.angular.z, smooth_vel_gate_time_.source_ns);
        });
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
      reverse_permit_sub_ = create_subscription<std_msgs::msg::Header>(
        hold_reverse_permit_topic_, 1,
        [this](const std_msgs::msg::Header & msg) {
          const auto stamp = stampNs(msg.stamp);
          if (stamp > 0) {
            reverse_permit_time_ = {stamp, Steady::now()};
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
      if (propulsion_cfg_.enabled || hold_reverse_cfg_.enabled) {
        esc_sub_ = create_subscription<mavros_msgs::msg::ESCTelemetry>(
          "/mavros/esc_telemetry/telemetry", rclcpp::SensorDataQoS().keep_last(1),
          [this](const mavros_msgs::msg::ESCTelemetry & msg) {
            const auto l_idx = static_cast<std::size_t>(propulsion_cfg_.esc_left_index);
            const auto r_idx = static_cast<std::size_t>(propulsion_cfg_.esc_right_index);
            if (msg.esc_telemetry.size() <= std::max(l_idx, r_idx)) {
              return;
            }
            const auto & left = msg.esc_telemetry[l_idx];
            const auto & right = msg.esc_telemetry[r_idx];
            if (left.count == 0U && right.count == 0U &&
              left.voltage <= 1.0F && right.voltage <= 1.0F &&
              left.rpm == 0 && right.rpm == 0)
            {
              return;
            }
            latest_esc_left_current_ = static_cast<double>(left.current);
            latest_esc_right_current_ = static_cast<double>(right.current);
            latest_esc_left_rpm_ = static_cast<double>(left.rpm);
            latest_esc_right_rpm_ = static_cast<double>(right.rpm);
            if (std::isfinite(left.voltage) && left.voltage > 1.0F &&
              std::isfinite(right.voltage) && right.voltage > 1.0F)
            {
              latest_esc_voltage_ = 0.5 * (static_cast<double>(left.voltage) +
                static_cast<double>(right.voltage));
            }
            esc_received_ = Steady::now();
            esc_stamp_ns_ = stampNs(msg.header.stamp) > 0 ? stampNs(msg.header.stamp) : now().nanoseconds();
            ++esc_sample_seq_;
            has_esc_sample_ = true;
          });
        rc_out_sub_ = create_subscription<mavros_msgs::msg::RCOut>(
          "/mavros/rc/out", rclcpp::SensorDataQoS().keep_last(1),
          [this](const mavros_msgs::msg::RCOut & msg) {
            const auto l_ch = static_cast<std::size_t>(propulsion_cfg_.rc_out_left_channel);
            const auto r_ch = static_cast<std::size_t>(propulsion_cfg_.rc_out_right_channel);
            if (msg.channels.size() <= std::max(l_ch, r_ch)) {
              return;
            }
            latest_rc_left_pwm_ = static_cast<int>(msg.channels[l_ch]);
            latest_rc_right_pwm_ = static_cast<int>(msg.channels[r_ch]);
            rc_out_received_ = Steady::now();
            rc_out_stamp_ns_ = stampNs(msg.header.stamp) > 0 ? stampNs(msg.header.stamp) : now().nanoseconds();
            has_rc_out_sample_ = true;
          });
      }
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
    if (direct_thrust_) {
      vel_gate_time_ = {stampNs(msg.header.stamp), Steady::now()};
      updateVelocityGate(
        vel_gate_, msg.header.frame_id == "base_link", vel_gate_time_.source_ns > 0,
        finite(msg.twist.linear) && finite(msg.twist.angular),
        msg.twist.linear.x, msg.twist.angular.z, vel_gate_time_.source_ns);
      velocity_demand_ = {msg.twist.linear.x, msg.twist.angular.z};
      if (thrust_controller_) {
        if (vel_gate_.valid) {
          auto command = msg;
          velocity_demand_ = velocity_->output({SafetyState::Active}, velocity_demand_);
          command.twist.linear.x = velocity_demand_.u;
          command.twist.angular.z = velocity_demand_.r;
          thrust_controller_->setCommand(command, now().nanoseconds());
        } else {
          thrust_controller_->setCommand(msg, now().nanoseconds());
        }
      }
      return;
    }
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
    const double q_norm = std::hypot(
      std::hypot(pose.orientation.x, pose.orientation.y),
      std::hypot(pose.orientation.z, pose.orientation.w));
    inputs_.odom_valid = msg.header.frame_id == odom_frame_ && msg.child_frame_id == "base_link" &&
      odom_time_.source_ns > 0 && finite(pose.position) && finite(pose.orientation) &&
      std::isfinite(pose.orientation.w) && std::isfinite(q_norm) && q_norm >= 1e-6 &&
      finite(twist.linear) && finite(twist.angular) &&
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
    const tf2::Quaternion q(
      pose.orientation.x / q_norm, pose.orientation.y / q_norm,
      pose.orientation.z / q_norm, pose.orientation.w / q_norm);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    latest_roll_rad_ = roll;
    latest_pitch_rad_ = pitch;
    latest_pitch_rate_radps_ = twist.angular.y;
    inputs_.u = twist.linear.x;
    inputs_.v = twist.linear.y;
    latest_yaw_rate_ = twist.angular.z;
    if (thrust_controller_) {
      thrust_controller_->setOdometry(
        twist.linear.x, twist.angular.z, odom_time_.source_ns, now().nanoseconds());
    }
  }

  void onTick()
  {
    const auto time = now().nanoseconds();
    const auto steady = Steady::now();
    double direct_age = missing;
    double vel_age = missing;
    bool source_changed = false;
    inputs_.mode = fcu_mode_;
    inputs_.state_age_s = sampleAge(state_time_, time, steady, use_sim_time_);
    inputs_.odom_age_s = sampleAge(odom_time_, time, steady, use_sim_time_);
    if (direct_thrust_) {
      direct_age = sampleAge(direct_thrust_time_, time, steady, use_sim_time_);
      vel_age = sampleAge(vel_gate_time_, time, steady, use_sim_time_);
      const auto previous_source = active_thrust_source_;
      active_thrust_source_ = selectDirectThrustSource(
        direct_thrust_valid_, direct_age, direct_fallback_delay_s_, vel_gate_, vel_age,
        cmd_timeout_s_);
      source_changed = active_thrust_source_ != previous_source;
      switch (active_thrust_source_) {
        case DirectThrustSource::DirectActive:
          inputs_.cmd_age_s = direct_age;
          inputs_.command_valid = direct_thrust_valid_;
          break;
        case DirectThrustSource::InverseFallback:
          inputs_.cmd_age_s = vel_age;
          inputs_.command_valid = vel_gate_.valid;
          break;
        case DirectThrustSource::Stopped:
          if (vel_gate_.valid && std::isfinite(vel_age) && vel_age >= 0.0 &&
            vel_age < cmd_timeout_s_)
          {
            inputs_.cmd_age_s = vel_age;
            inputs_.command_valid = true;
          } else if (!vel_gate_.valid && vel_gate_time_.source_ns > 0) {
            inputs_.cmd_age_s = vel_age;
            inputs_.command_valid = false;
          } else {
            const bool direct_age_finite = std::isfinite(direct_age);
            const bool vel_age_finite = std::isfinite(vel_age);
            if (direct_age_finite && vel_age_finite) {
              inputs_.cmd_age_s = std::min(direct_age, vel_age);
            } else if (direct_age_finite) {
              inputs_.cmd_age_s = direct_age;
            } else if (vel_age_finite) {
              inputs_.cmd_age_s = vel_age;
            } else {
              inputs_.cmd_age_s = missing;
            }
            inputs_.command_valid = true;
          }
          break;
      }
    } else {
      inputs_.cmd_age_s = sampleAge(cmd_time_, time, steady, use_sim_time_);
    }
    inputs_.battery_age_s = sampleAge(battery_time_, time, steady, use_sim_time_);
    inputs_.hold_age_s = sampleAge(hold_time_, time, steady, use_sim_time_);

    if (propulsion_monitor_ && propulsion_cfg_.enabled) {
      const double now_s = std::chrono::duration<double>(steady - steady_start_).count();
      PropulsionSample ps;
      const bool esc_fresh = has_esc_sample_ &&
        std::chrono::duration<double>(steady - esc_received_).count() <
        propulsion_cfg_.esc_timeout_s;
      const bool rc_fresh = has_rc_out_sample_ &&
        std::chrono::duration<double>(steady - rc_out_received_).count() <
        propulsion_cfg_.esc_timeout_s;
      if (esc_fresh) {
        ps.has_esc = true;
        ps.left_current_a = latest_esc_left_current_;
        ps.right_current_a = latest_esc_right_current_;
        ps.left_rpm = latest_esc_left_rpm_;
        ps.right_rpm = latest_esc_right_rpm_;
      }
      if (rc_fresh) {
        ps.has_rc_out = true;
        ps.left_pwm = latest_rc_left_pwm_;
        ps.right_pwm = latest_rc_right_pwm_;
      }
      ps.bus_voltage_v = std::isfinite(inputs_.battery_v) ? inputs_.battery_v : latest_esc_voltage_;
      ps.yaw_rate_radps = latest_yaw_rate_;
      const auto next_prop = propulsion_monitor_->update(ps, now_s);
      if (next_prop.state != propulsion_report_.state) {
        if (next_prop.state == PropulsionState::Fault) {
          RCLCPP_ERROR(
            get_logger(),
            "Propulsion FAULT detected (side=%s, fouled=%s, stalled=%s, "
            "I=[%.1f, %.1f]A, rpm=[%.0f, %.0f], kQ=[%.2f, %.2f], etaV=[%.1f, %.1f])",
            toString(next_prop.affected_side),
            next_prop.fouled ? "true" : "false",
            next_prop.stalled ? "true" : "false",
            next_prop.left_current_a, next_prop.right_current_a,
            next_prop.left_rpm, next_prop.right_rpm,
            next_prop.left_k_q, next_prop.right_k_q,
            next_prop.left_eta_v, next_prop.right_eta_v);
        } else if (next_prop.state == PropulsionState::Warning) {
          RCLCPP_WARN(
            get_logger(),
            "Propulsion WARNING detected (side=%s, overload=%s, asymmetry=%s, "
            "I=[%.1f, %.1f]A, rpm=[%.0f, %.0f], kQ=[%.2f, %.2f], etaV=[%.1f, %.1f])",
            toString(next_prop.affected_side),
            next_prop.overload ? "true" : "false",
            next_prop.asymmetry ? "true" : "false",
            next_prop.left_current_a, next_prop.right_current_a,
            next_prop.left_rpm, next_prop.right_rpm,
            next_prop.left_k_q, next_prop.right_k_q,
            next_prop.left_eta_v, next_prop.right_eta_v);
        } else {
          RCLCPP_INFO(get_logger(), "Propulsion health returned to normal");
        }
      }
      propulsion_report_ = next_prop;
      inputs_.propulsion_overload = propulsion_report_.overload;
      inputs_.propulsion_asymmetry = propulsion_report_.asymmetry;
      inputs_.propulsion_fouled = propulsion_report_.fouled;
      inputs_.propulsion_stalled = propulsion_report_.stalled;
    }

    bool reverse_status_changed = false;
    if (!vrx_ && hold_reverse_guard_ && velocity_) {
      const double guard_now_s = use_sim_time_ ?
        (static_cast<double>(time) * 1e-9) :
        std::chrono::duration<double>(steady - steady_start_).count();
      const double permit_age = sampleAge(reverse_permit_time_, time, steady, use_sim_time_);
      const bool permit_fresh = std::isfinite(permit_age) && permit_age >= 0.0 &&
        permit_age < hold_reverse_cfg_.permit_timeout_s;
      const bool esc_fresh = has_esc_sample_ && (use_sim_time_ ?
        (static_cast<double>(time - esc_stamp_ns_) * 1e-9 < propulsion_cfg_.esc_timeout_s) :
        (std::chrono::duration<double>(steady - esc_received_).count() <
        propulsion_cfg_.esc_timeout_s));
      const bool rc_fresh = has_rc_out_sample_ && (use_sim_time_ ?
        (static_cast<double>(time - rc_out_stamp_ns_) * 1e-9 < propulsion_cfg_.esc_timeout_s) :
        (std::chrono::duration<double>(steady - rc_out_received_).count() <
        propulsion_cfg_.esc_timeout_s));

      HoldReverseInput h_in;
      h_in.now_s = guard_now_s;
      h_in.connected = inputs_.connected;
      h_in.armed = inputs_.armed;
      h_in.odom_valid = inputs_.odom_valid && std::isfinite(inputs_.odom_age_s) &&
        inputs_.odom_age_s >= 0.0 && inputs_.odom_age_s < 1.0;
      h_in.u_mps = inputs_.u;
      h_in.r_radps = latest_yaw_rate_;
      h_in.roll_rad = latest_roll_rad_;
      h_in.pitch_rad = latest_pitch_rad_;
      h_in.pitch_rate_radps = latest_pitch_rate_radps_;
      if (direct_thrust_) {
        const bool vel_gate_valid_fresh = vel_gate_.valid && std::isfinite(vel_age) &&
          vel_age >= 0.0 && vel_age < cmd_timeout_s_;
        h_in.cmd_u_mps = vel_gate_valid_fresh ? vel_gate_.linear_x : 0.0;
        h_in.direct_reverse_thrust_active =
          (active_thrust_source_ == DirectThrustSource::DirectActive) &&
          direct_thrust_valid_ && std::isfinite(direct_age) && direct_age >= 0.0 &&
          direct_age < cmd_timeout_s_ &&
          (thrust_demand_.left < -1e-3 || thrust_demand_.right < -1e-3);
      } else {
        h_in.cmd_u_mps = (std::isfinite(inputs_.cmd_age_s) && inputs_.cmd_age_s >= 0.0 &&
          inputs_.cmd_age_s < 0.5) ? velocity_demand_.u : 0.0;
        h_in.direct_reverse_thrust_active = false;
      }
      h_in.permit_fresh = permit_fresh;
      h_in.has_rc_out = rc_fresh;
      h_in.left_pwm = latest_rc_left_pwm_;
      h_in.right_pwm = latest_rc_right_pwm_;
      h_in.has_esc = esc_fresh;
      h_in.esc_sample_seq = esc_sample_seq_;
      h_in.left_rpm = latest_esc_left_rpm_;
      h_in.right_rpm = latest_esc_right_rpm_;

      const auto next_rev = hold_reverse_guard_->update(h_in);
      if (hold_reverse_cfg_.enabled) {
        velocity_->setMinSpeed(next_rev.effective_min_u);
        if (velocity_demand_.u < velocity_->minSpeed()) {
          velocity_demand_.u = velocity_->minSpeed();
          if (thrust_controller_) {
            if (direct_thrust_) {
              if (vel_gate_.valid && vel_gate_time_.source_ns > 0) {
                geometry_msgs::msg::TwistStamped clamped;
                clamped.header.stamp = rclcpp::Time(
                  vel_gate_time_.source_ns, get_clock()->get_clock_type());
                clamped.header.frame_id = "base_link";
                clamped.twist.linear.x = velocity_demand_.u;
                clamped.twist.angular.z = velocity_demand_.r;
                thrust_controller_->setCommand(clamped, time);
              }
            } else if (cmd_time_.source_ns > 0) {
              geometry_msgs::msg::TwistStamped clamped;
              clamped.header.stamp = now();
              clamped.header.frame_id = "base_link";
              clamped.twist.linear.x = velocity_demand_.u;
              clamped.twist.angular.z = velocity_demand_.r;
              thrust_controller_->setCommand(clamped, time);
            }
          }
        }
      } else {
        velocity_->setMinSpeed(default_vx_min_);
      }

      if (next_rev.trip_seq != hold_reverse_report_.trip_seq) {
        RCLCPP_WARN(
          get_logger(),
          "Hold reverse TRIPPED (%s, seq=%llu): pitch=%.1f deg (base=%.1f, up=%.1f, pred=%.1f, "
          "q=%.1f deg/s), roll=%.1f deg, cooldown=%.1f s",
          toString(next_rev.blocked_reason),
          static_cast<unsigned long long>(next_rev.trip_seq),
          next_rev.pitch_deg, next_rev.pitch_baseline_deg,
          next_rev.pitch_up_delta_deg, next_rev.pitch_up_pred_deg,
          next_rev.pitch_rate_degps, next_rev.roll_deg, next_rev.cooldown_remaining_s);
      }
      reverse_status_changed =
        next_rev.blocked_reason != hold_reverse_report_.blocked_reason ||
        next_rev.trip_seq != hold_reverse_report_.trip_seq ||
        next_rev.permitted != hold_reverse_report_.permitted ||
        next_rev.attitude_settled != hold_reverse_report_.attitude_settled;
      hold_reverse_report_ = next_rev;
      inputs_.reverse_not_permitted = hold_reverse_report_.reverse_not_permitted;
      inputs_.reverse_attitude_limit = hold_reverse_report_.attitude_tripped;
      inputs_.reverse_rpm_limit = hold_reverse_report_.rpm_tripped;
    }

    const double elapsed = previous_tick_ > 0 ?
      static_cast<double>(time - previous_tick_) * 1e-9 : cycle_seconds_;
    previous_tick_ = time;
    const auto next = monitor_->evaluate(inputs_);
    const bool changed = next.state != report_.state || next.reasons != report_.reasons ||
      reverse_status_changed || source_changed;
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
    bool immediate_stop = false;
    if (direct_thrust_) {
      const auto now_ns = now().nanoseconds();
      const auto now_steady = Steady::now();
      const double vel_gate_age = sampleAge(
        vel_gate_time_, now_ns, now_steady, use_sim_time_);
      const bool vel_gate_fresh = velocityGateFresh(vel_gate_, vel_gate_age, cmd_timeout_s_);
      const double smooth_age = sampleAge(
        smooth_vel_gate_time_, now_ns, now_steady, use_sim_time_);
      switch (active_thrust_source_) {
        case DirectThrustSource::DirectActive: {
          inverse_->reset();
          const bool stamps_ok = stampsAligned(
            direct_thrust_time_.source_ns, vel_gate_time_.source_ns, 0.20);
          const bool direct_gate_ok = vel_gate_fresh && stamps_ok;
          const double slowdown_scale = computeSlowdownScale(
            vel_gate_, smooth_vel_gate_, smooth_age, cmd_timeout_s_);
          thrust = gateDirectThrust(
            thrust_demand_, report.active(), direct_gate_ok, hold_reverse_report_,
            inputs_.u, slowdown_scale, direct_allow_unpermitted_reverse_);
          immediate_stop = !direct_gate_ok || slowdown_scale <= 0.0;
          break;
        }
        case DirectThrustSource::InverseFallback:
          if (report.active() && vel_gate_fresh) {
            thrust = thrust_controller_->update(previous_tick_, dt);
            thrust = capFallbackThrust(
              thrust, velocity_demand_.u, velocity_demand_.r, hold_reverse_report_,
              hold_reverse_max_thrust_n_, spin_max_thrust_n_);
            if (hold_reverse_report_.attitude_tripped || hold_reverse_report_.rpm_tripped) {
              inverse_->reset();
            }
          } else {
            inverse_->reset();
            thrust = {};
            immediate_stop = true;
          }
          break;
        case DirectThrustSource::Stopped:
          inverse_->reset();
          thrust = {};
          immediate_stop = true;
          break;
      }
    } else {
      if (thrust_controller_) {
        if (report.active() && (vrx_ || velocity_demand_.u != 0.0 || velocity_demand_.r != 0.0)) {
          thrust = thrust_controller_->update(previous_tick_, dt);
        } else {
          inverse_->reset();
        }
      } else {
        thrust = thrust_demand_;
      }
    }

    if (rc_pub_) {
      if (direct_thrust_ &&
        (hold_reverse_report_.attitude_tripped || hold_reverse_report_.rpm_tripped))
      {
        rc_->clampNonNegative();
      }
      mavros_msgs::msg::OverrideRCIn message;
      message.channels = rc_->output(report, thrust, dt, immediate_stop);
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
    json << ",\"thrust_source\":" << std::quoted(
      direct_thrust_ ? toString(active_thrust_source_) :
      (guided_pub_ ? "guided_vel" : "inverse_dynamics"));
    jsonNumber(json, "distance_from_home_m", report_.distance_from_home_m);
    jsonNumber(json, "battery_v", inputs_.battery_v);
    jsonNumber(json, "odom_age_s", inputs_.odom_age_s);
    jsonNumber(json, "cmd_age_s", inputs_.cmd_age_s);
    json << ",\"propulsion\":{\"available\":" << std::boolalpha
         << propulsion_report_.telemetry_available
         << ",\"state\":\"" << toString(propulsion_report_.state) << "\""
         << ",\"affected_side\":\"" << toString(propulsion_report_.affected_side) << "\"";
    jsonNumber(json, "left_current_a", propulsion_report_.left_current_a);
    jsonNumber(json, "right_current_a", propulsion_report_.right_current_a);
    jsonNumber(json, "left_rpm", propulsion_report_.left_rpm);
    jsonNumber(json, "right_rpm", propulsion_report_.right_rpm);
    jsonNumber(json, "left_k_q", propulsion_report_.left_k_q);
    jsonNumber(json, "right_k_q", propulsion_report_.right_k_q);
    jsonNumber(json, "left_eta_v", propulsion_report_.left_eta_v);
    jsonNumber(json, "right_eta_v", propulsion_report_.right_eta_v);
    json << "},\"reverse_guard\":{\"enabled\":" << std::boolalpha << hold_reverse_report_.enabled
         << ",\"permitted\":" << hold_reverse_report_.permitted
         << ",\"soft_derated\":" << hold_reverse_report_.soft_derated
         << ",\"attitude_settled\":" << hold_reverse_report_.attitude_settled
         << ",\"blocked_reason\":\"" << toString(hold_reverse_report_.blocked_reason) << "\""
         << ",\"trip_seq\":" << hold_reverse_report_.trip_seq;
    jsonNumber(json, "effective_min_u", hold_reverse_report_.effective_min_u);
    jsonNumber(json, "cooldown_remaining_s", hold_reverse_report_.cooldown_remaining_s);
    jsonNumber(json, "pitch_deg", hold_reverse_report_.pitch_deg);
    jsonNumber(json, "pitch_baseline_deg", hold_reverse_report_.pitch_baseline_deg);
    jsonNumber(json, "pitch_delta_deg", hold_reverse_report_.pitch_delta_deg);
    jsonNumber(json, "pitch_up_delta_deg", hold_reverse_report_.pitch_up_delta_deg);
    jsonNumber(json, "pitch_up_pred_deg", hold_reverse_report_.pitch_up_pred_deg);
    jsonNumber(json, "pitch_rate_degps", hold_reverse_report_.pitch_rate_degps);
    jsonNumber(json, "roll_deg", hold_reverse_report_.roll_deg);
    json << "}}";
    std_msgs::msg::String message;
    message.data = json.str();
    status_pub_->publish(message);
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  bool vrx_{}, direct_thrust_{}, direct_allow_unpermitted_reverse_{}, use_sim_time_{};
  VelocityGateState vel_gate_;
  VelocityGateState smooth_vel_gate_;
  double cmd_timeout_s_{0.5};
  double direct_fallback_delay_s_{0.25};
  double hold_reverse_max_thrust_n_{6.0};
  double spin_max_thrust_n_{8.0};
  DirectThrustSource active_thrust_source_{DirectThrustSource::Stopped};
  bool direct_thrust_valid_{true};
  double cycle_seconds_{};
  double default_vx_min_{0.0}, default_vx_max_{0.8}, max_override_vx_{0.8};
  int64_t previous_tick_{};
  SafetyInputs inputs_;
  SafetyReport report_;
  PropulsionMonitorConfig propulsion_cfg_;
  PropulsionReport propulsion_report_;
  std::unique_ptr<PropulsionHealthMonitor> propulsion_monitor_;
  HoldReverseConfig hold_reverse_cfg_;
  HoldReverseReport hold_reverse_report_;
  std::unique_ptr<HoldReverseGuard> hold_reverse_guard_;
  std::string hold_reverse_permit_topic_{"/usv/mission/hold_reverse_permit"};
  Steady::time_point steady_start_{}, esc_received_{}, rc_out_received_{};
  int64_t esc_stamp_ns_{0}, rc_out_stamp_ns_{0};
  uint64_t esc_sample_seq_{0};
  bool has_esc_sample_{false}, has_rc_out_sample_{false};
  double latest_esc_left_current_{0.0}, latest_esc_right_current_{0.0};
  double latest_esc_left_rpm_{0.0}, latest_esc_right_rpm_{0.0};
  double latest_esc_voltage_{missing};
  int latest_rc_left_pwm_{1500}, latest_rc_right_pwm_{1500};
  double latest_roll_rad_{missing}, latest_pitch_rad_{missing}, latest_pitch_rate_radps_{0.0};
  double latest_yaw_rate_{0.0};
  SampleTime state_time_, odom_time_, cmd_time_, battery_time_, hold_time_, reverse_permit_time_;
  SampleTime direct_thrust_time_;
  SampleTime vel_gate_time_;
  SampleTime smooth_vel_gate_time_;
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
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr smooth_cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr thrust_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr hold_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr reverse_permit_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_override_sub_;
  rclcpp::Subscription<mavros_msgs::msg::ESCTelemetry>::SharedPtr esc_sub_;
  rclcpp::Subscription<mavros_msgs::msg::RCOut>::SharedPtr rc_out_sub_;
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
