#include "usv_fcu_bridge/safety_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace usv_fcu_bridge
{
namespace
{
bool positive(double value)//判断有限正数
{
  return std::isfinite(value) && value > 0.0;
}

uint32_t sampleReason(double age, bool valid, double limit, Reason absent, Reason bad, Reason late)
{
  if (std::isnan(age)) {
    return valid ? absent : bad;
  }
  if (!valid || age < 0.0) {
    return bad;
  }
  return age >= limit ? late : 0U;
}
}  // namespace

SafetyMonitor::SafetyMonitor(
  const SafetyConfig & config, std::string_view output_mode,
  const std::vector<std::string> & allowed_modes)
: config_(config), simulation_(output_mode == "vrx_thrust")
{
  if (!validateFcuModeContract(output_mode, allowed_modes)) {
    throw std::invalid_argument("Invalid output_mode / allowed_fcu_modes contract");
  }
  if (!allowed_modes.empty()) {
    allowed_mode_ = allowed_modes.front();
  }
  const auto & c = config_;
  if (!positive(c.state_timeout_s) || !positive(c.odom_timeout_s) ||
    !positive(c.cmd_timeout_s) || !positive(c.battery_timeout_s) ||
    !positive(c.hold_timeout_s) || !positive(c.geofence_radius) || !positive(c.max_speed_mps) ||
    !positive(c.critical_battery_v) || !positive(c.low_battery_v) ||
    c.critical_battery_v > c.low_battery_v || !std::isfinite(c.geofence_center_x) ||
    !std::isfinite(c.geofence_center_y))
  {
    throw std::invalid_argument("Invalid safety monitor configuration");
  }
}

SafetyReport SafetyMonitor::evaluate(const SafetyInputs & in)
{
  SafetyReport out;
  if (!simulation_) {
    if (std::isnan(in.state_age_s)) {
      out.reasons |= StateMissing;
    } else if (in.state_age_s < 0.0 || in.state_age_s >= config_.state_timeout_s) {
      out.reasons |= StateTimeout;
    }
    if (!in.connected) {out.reasons |= Disconnected;}
    if (!in.armed) {out.reasons |= Disarmed;}
    if (in.mode != allowed_mode_) {out.reasons |= ModeMismatch;}
  }
  const bool finite_odom = std::isfinite(in.x) && std::isfinite(in.y) &&
    std::isfinite(in.u) && std::isfinite(in.v);
  out.reasons |= sampleReason(
    in.odom_age_s, in.odom_valid && finite_odom, config_.odom_timeout_s,
    OdomMissing, OdomInvalid, OdomTimeout);
  const bool hold_active = std::isfinite(in.hold_age_s) &&
    in.hold_age_s >= 0.0 && in.hold_age_s < config_.hold_timeout_s;
  const uint32_t cmd_reason = sampleReason(
    in.cmd_age_s, in.command_valid, config_.cmd_timeout_s,
    CommandMissing, CommandInvalid, CommandTimeout);
  if (hold_active && (cmd_reason == CommandMissing || cmd_reason == CommandTimeout)) {
    out.reasons |= MissionHold;
  } else {
    out.reasons |= cmd_reason;
  }
  if (in.odom_valid && finite_odom && std::isfinite(in.odom_age_s)) {
    out.distance_from_home_m = std::hypot(
      in.x - config_.geofence_center_x, in.y - config_.geofence_center_y);
    if (out.distance_from_home_m > config_.geofence_radius) {out.reasons |= Geofence;}
    if (std::hypot(in.u, in.v) > config_.max_speed_mps) {out.reasons |= Overspeed;}
  }
  if (positive(in.battery_v)) {
    if (in.battery_v < config_.low_battery_v) {out.reasons |= LowBattery;}
    if (in.battery_v < config_.critical_battery_v) {out.reasons |= CriticalBattery;}
    if (in.battery_age_s < 0.0 || in.battery_age_s >= config_.battery_timeout_s) {
      out.reasons |= BatteryTimeout;
    }
  } else if (config_.require_battery) {
    out.reasons |= BatteryMissing;
  }

  if (in.propulsion_overload) {out.reasons |= PropulsionOverload;}
  if (in.propulsion_asymmetry) {out.reasons |= PropulsionAsymmetry;}
  if (in.propulsion_fouled) {out.reasons |= PropulsionFouled;}
  if (in.propulsion_stalled) {out.reasons |= PropulsionStalled;}
  if (in.reverse_not_permitted) {out.reasons |= ReverseNotPermitted;}
  if (in.reverse_attitude_limit) {out.reasons |= ReverseAttitudeLimit;}
  if (in.reverse_rpm_limit) {out.reasons |= ReverseRpmLimit;}

  const uint32_t propulsion_faults = config_.propulsion_fault_triggers_failsafe ?
    (PropulsionFouled | PropulsionStalled) : 0U;
  // Reverse guard reasons clamp negative velocity to zero without locking out Spin/Forward.
  const uint32_t non_blocking_warnings = LowBattery | PropulsionOverload | PropulsionAsymmetry |
    ReverseNotPermitted | ReverseAttitudeLimit | ReverseRpmLimit |
    (config_.propulsion_fault_triggers_failsafe ? 0U : (PropulsionFouled | PropulsionStalled));
  const uint32_t immediate_faults = Geofence | Overspeed | CriticalBattery |
    OdomInvalid | CommandInvalid | propulsion_faults;
  constexpr uint32_t watchdogs = StateTimeout | OdomTimeout | CommandTimeout | BatteryTimeout;
  if ((out.reasons & immediate_faults) || (was_active_ && (out.reasons & watchdogs))) {
    out.state = SafetyState::Failsafe;
  } else if ((out.reasons & ~non_blocking_warnings) == 0U) {
    out.state = SafetyState::Active;
    was_active_ = true;
  }
  return out;
}

GuidedVelocity::GuidedVelocity(double min_u, double max_u, double max_r)
: min_u_(min_u), max_u_(max_u), max_r_(max_r)
{
  if (!std::isfinite(min_u) || min_u > 0.0 || !positive(max_u) || !positive(max_r)) {
    throw std::invalid_argument("Invalid guided velocity limits");
  }
}

void GuidedVelocity::setMinSpeed(double min_u)
{
  if (std::isfinite(min_u) && min_u <= 0.0) {
    min_u_ = min_u;
  }
}

void GuidedVelocity::setMaxSpeed(double max_u)
{
  if (positive(max_u)) {
    max_u_ = max_u;
  }
}

Velocity GuidedVelocity::output(const SafetyReport & safety, Velocity demand) const
{
  if (!safety.active() || !std::isfinite(demand.u) || !std::isfinite(demand.r)) {
    return {};
  }
  return {std::clamp(demand.u, min_u_, max_u_), std::clamp(demand.r, -max_r_, max_r_)};
}

bool validateRcPwmContract(int min_pwm, int center_pwm, int max_pwm)
{
  return min_pwm == kRcPwmMin && center_pwm == kRcPwmCenter && max_pwm == kRcPwmMax;
}

RcThrust::RcThrust(RcConfig config)
: config_(config)
{
  const auto & c = config_;
  if (!validateRcPwmContract(c.min_pwm, c.center_pwm, c.max_pwm)) {
    throw std::invalid_argument("Invalid RC PWM contract: expected 1000/1500/2000 us");
  }
  // MAVLink uses zero as the release value only for channels 1 through 8.
  const auto releasable = [](int channel) {return channel >= 0 && channel < 8;};
  if (!releasable(c.steering_channel) || !releasable(c.throttle_channel) ||
    c.steering_channel == c.throttle_channel ||
    std::abs(c.steering_sign) != 1.0 ||
    std::abs(c.throttle_sign) != 1.0 || !positive(c.steering_gain) ||
    !positive(c.throttle_gain) || !positive(c.max_forward) || !positive(c.max_reverse) ||
    !positive(c.max_rate))
  {
    throw std::invalid_argument("Invalid RC thrust calibration");
  }
}

RcThrust::Channels RcThrust::output(
  const SafetyReport & safety, Thrust target, double dt, bool immediate_stop)
{
  Channels channels{};
  if (!safety.active() || !std::isfinite(target.left) || !std::isfinite(target.right) ||
    !positive(dt))
  {
    last_ = {};
    return channels;
  }
  if (immediate_stop) {
    last_ = {};
    channels.fill(std::numeric_limits<uint16_t>::max());
    channels[config_.steering_channel] = static_cast<uint16_t>(config_.center_pwm);
    channels[config_.throttle_channel] = static_cast<uint16_t>(config_.center_pwm);
    return channels;
  }
  const auto & c = config_;
  const double delta = c.max_rate * dt;
  const auto normalized = [&c, delta](double requested, double & last) {
      const double bounded = std::clamp(requested, -c.max_reverse, c.max_forward);
      last += std::clamp(bounded - last, -delta, delta);
      return last / (last < 0.0 ? c.max_reverse : c.max_forward);
    };
  const double left = normalized(target.left, last_.left);
  const double right = normalized(target.right, last_.right);
  const auto pwm = [&c](double value) {
      const double demand = std::clamp(value, -1.0, 1.0);
      const int span = demand < 0.0 ? c.center_pwm - c.min_pwm : c.max_pwm - c.center_pwm;
      return static_cast<uint16_t>(std::lround(c.center_pwm + demand * span));
    };
  channels.fill(std::numeric_limits<uint16_t>::max());
  channels[c.steering_channel] = pwm(c.steering_sign * c.steering_gain * (right - left) / 2.0);
  channels[c.throttle_channel] = pwm(c.throttle_sign * c.throttle_gain * (right + left) / 2.0);
  return channels;
}
}  // namespace usv_fcu_bridge
