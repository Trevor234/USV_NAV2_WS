#include "usv_fcu_bridge/hold_reverse_guard.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace usv_fcu_bridge
{
namespace
{
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

bool positiveFinite(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool nonNegativeFinite(double value)
{
  return std::isfinite(value) && value >= 0.0;
}
}  // namespace

const char * toString(ReverseBlockReason reason)
{
  switch (reason) {
    case ReverseBlockReason::None: return "none";
    case ReverseBlockReason::Disabled: return "disabled";
    case ReverseBlockReason::NoPermit: return "no_permit";
    case ReverseBlockReason::OdomInvalid: return "odom_invalid";
    case ReverseBlockReason::BaselineInvalid: return "baseline_invalid";
    case ReverseBlockReason::AttitudeLimit: return "reverse_attitude_limit";
    case ReverseBlockReason::RpmLimit: return "reverse_rpm_limit";
    case ReverseBlockReason::PwmLimit: return "reverse_pwm_limit";
  }
  return "disabled";
}

HoldReverseGuard::HoldReverseGuard(HoldReverseConfig config)
: config_(config)
{
  const auto & c = config_;
  if (!positiveFinite(c.max_reverse_speed_mps) || !nonNegativeFinite(c.min_reverse_speed_mps) ||
    !nonNegativeFinite(c.soft_derate_speed_mps) ||
    c.soft_derate_speed_mps > c.max_reverse_speed_mps ||
    c.min_reverse_speed_mps > c.max_reverse_speed_mps ||
    !positiveFinite(c.max_reverse_rpm) ||
    c.min_reverse_pwm < 1000 || c.min_reverse_pwm >= c.reverse_pwm_threshold ||
    c.reverse_pwm_threshold > 1500 ||
    !positiveFinite(c.permit_timeout_s) || !nonNegativeFinite(c.pitch_lead_s) ||
    !positiveFinite(c.soft_pitch_nose_up_delta_deg) ||
    !positiveFinite(c.soft_pitch_nose_up_pred_deg) ||
    !positiveFinite(c.max_pitch_nose_up_delta_deg) ||
    !positiveFinite(c.max_pitch_nose_up_pred_deg) ||
    c.soft_pitch_nose_up_delta_deg >= c.max_pitch_nose_up_delta_deg ||
    c.soft_pitch_nose_up_pred_deg >= c.max_pitch_nose_up_pred_deg ||
    !positiveFinite(c.max_pitch_nose_down_delta_deg) ||
    !std::isfinite(c.max_abs_nose_up_pitch_deg) || c.max_abs_nose_up_pitch_deg >= 0.0 ||
    !positiveFinite(c.max_abs_nose_down_pitch_deg) || !positiveFinite(c.max_abs_roll_deg) ||
    !std::isfinite(c.baseline_min_pitch_deg) || !std::isfinite(c.baseline_max_pitch_deg) ||
    c.baseline_min_pitch_deg >= c.baseline_max_pitch_deg ||
    !nonNegativeFinite(c.baseline_settle_s) || !positiveFinite(c.baseline_tau_s) ||
    !nonNegativeFinite(c.attitude_trip_persist_s) || !nonNegativeFinite(c.pwm_trip_persist_s) ||
    c.rpm_trip_consecutive_samples < 1 || !nonNegativeFinite(c.attitude_cooldown_s) ||
    !positiveFinite(c.settle_pitch_delta_deg) || !positiveFinite(c.settle_pitch_rate_degps) ||
    !nonNegativeFinite(c.settle_duration_s))
  {
    throw std::invalid_argument("Invalid hold reverse guard configuration");
  }
}

void HoldReverseGuard::reset()
{
  has_last_now_ = false;
  last_now_s_ = 0.0;
  has_prev_armed_ = false;
  prev_armed_ = false;
  has_baseline_ = false;
  pitch_baseline_deg_ = 0.0;
  calm_since_valid_ = false;
  calm_since_s_ = 0.0;
  settled_since_valid_ = false;
  settled_since_s_ = 0.0;
  att_over_valid_ = false;
  att_over_since_s_ = 0.0;
  pwm_over_valid_ = false;
  pwm_over_since_s_ = 0.0;
  last_esc_seq_ = 0;
  rpm_over_count_ = 0;
  in_cooldown_ = false;
  cooldown_until_s_ = 0.0;
  latched_trip_reason_ = ReverseBlockReason::None;
}

void HoldReverseGuard::triggerTrip(ReverseBlockReason reason, double now_s)
{
  ++trip_seq_;
  in_cooldown_ = true;
  cooldown_until_s_ = now_s + config_.attitude_cooldown_s;
  latched_trip_reason_ = reason;
  settled_since_valid_ = false;
  att_over_valid_ = false;
  pwm_over_valid_ = false;
  rpm_over_count_ = 0;
}

HoldReverseReport HoldReverseGuard::update(const HoldReverseInput & input)
{
  HoldReverseReport report;
  report.enabled = config_.enabled;
  report.trip_seq = trip_seq_;
  if (!config_.enabled || !std::isfinite(input.now_s)) {
    report.blocked_reason = ReverseBlockReason::Disabled;
    if (input.cmd_u_mps < -1e-4) {
      report.reverse_not_permitted = true;
    }
    return report;
  }

  if (has_last_now_ && input.now_s < last_now_s_) {
    reset();
  }
  const double dt = has_last_now_ ? std::clamp(input.now_s - last_now_s_, 0.0, 1.0) : 0.05;
  has_last_now_ = true;
  last_now_s_ = input.now_s;

  // Discard stale/shore baseline on disconnect or DISARMED -> ARMED transition.
  if (!input.connected) {
    has_baseline_ = false;
    calm_since_valid_ = false;
    settled_since_valid_ = false;
  } else if (has_prev_armed_ && !prev_armed_ && input.armed) {
    has_baseline_ = false;
    calm_since_valid_ = false;
    settled_since_valid_ = false;
  }
  has_prev_armed_ = true;
  prev_armed_ = input.armed;

  // Update cooldown state.
  if (in_cooldown_) {
    if (input.now_s >= cooldown_until_s_) {
      in_cooldown_ = false;
      latched_trip_reason_ = ReverseBlockReason::None;
      report.cooldown_remaining_s = 0.0;
    } else {
      report.cooldown_remaining_s = cooldown_until_s_ - input.now_s;
    }
  }

  const bool attitude_finite = input.odom_valid &&
    std::isfinite(input.roll_rad) && std::isfinite(input.pitch_rad) &&
    std::isfinite(input.pitch_rate_radps) &&
    std::isfinite(input.u_mps) && std::isfinite(input.r_radps);

  if (!attitude_finite) {
    calm_since_valid_ = false;
    settled_since_valid_ = false;
    att_over_valid_ = false;
    pwm_over_valid_ = false;
    rpm_over_count_ = 0;
    report.blocked_reason = in_cooldown_ ? latched_trip_reason_ : ReverseBlockReason::OdomInvalid;
    if (in_cooldown_) {
      report.attitude_tripped = latched_trip_reason_ == ReverseBlockReason::AttitudeLimit;
      report.rpm_tripped = latched_trip_reason_ == ReverseBlockReason::RpmLimit ||
        latched_trip_reason_ == ReverseBlockReason::PwmLimit;
    } else if (input.cmd_u_mps < -1e-4) {
      report.reverse_not_permitted = true;
    }
    return report;
  }

  const double roll_deg = input.roll_rad * kRadToDeg;
  const double pitch_deg = input.pitch_rad * kRadToDeg;
  const double q_degps = input.pitch_rate_radps * kRadToDeg;
  report.roll_deg = roll_deg;
  report.pitch_deg = pitch_deg;
  report.pitch_rate_degps = q_degps;

  const bool rc_reversing = input.has_rc_out &&
    (input.left_pwm < config_.reverse_pwm_threshold ||
    input.right_pwm < config_.reverse_pwm_threshold);
  const bool active_reverse_attempt = input.permit_fresh || input.cmd_u_mps < -1e-4 ||
    input.direct_reverse_thrust_active;

  // Update calm on-water pitch baseline only when armed, calm, and not reversing/cooling down.
  const bool calm_water = input.connected && input.armed && !active_reverse_attempt &&
    !rc_reversing && !in_cooldown_ &&
    std::abs(input.u_mps) < 0.08 && std::abs(input.r_radps) < 0.08 &&
    std::abs(q_degps) < 2.5 && std::abs(roll_deg) < 5.0;

  if (calm_water) {
    if (!calm_since_valid_) {
      calm_since_valid_ = true;
      calm_since_s_ = input.now_s;
    }
    if ((input.now_s - calm_since_s_) >= config_.baseline_settle_s - 1e-6) {
      if (!has_baseline_) {
        pitch_baseline_deg_ = pitch_deg;
        has_baseline_ = true;
        if (trip_seq_ == 0 && !settled_since_valid_) {
          settled_since_valid_ = true;
          settled_since_s_ = input.now_s - config_.settle_duration_s;
        }
      } else {
        const double alpha = std::clamp(dt / config_.baseline_tau_s, 0.0, 1.0);
        pitch_baseline_deg_ += alpha * (pitch_deg - pitch_baseline_deg_);
      }
    }
  } else {
    calm_since_valid_ = false;
  }

  const bool baseline_valid = has_baseline_ &&
    pitch_baseline_deg_ >= config_.baseline_min_pitch_deg &&
    pitch_baseline_deg_ <= config_.baseline_max_pitch_deg;

  double pitch_delta_deg = 0.0;
  double pitch_up_deg = 0.0;
  double pitch_up_pred_deg = 0.0;
  if (has_baseline_) {
    report.pitch_baseline_deg = pitch_baseline_deg_;
    pitch_delta_deg = pitch_deg - pitch_baseline_deg_;
    // FLU: pitch < 0 is bow up; q < 0 is pitching bow up.
    pitch_up_deg = -pitch_delta_deg;
    pitch_up_pred_deg = pitch_up_deg + config_.pitch_lead_s * std::max(0.0, -q_degps);
    report.pitch_delta_deg = pitch_delta_deg;
    report.pitch_up_delta_deg = pitch_up_deg;
    report.pitch_up_pred_deg = pitch_up_pred_deg;
  }

  // Evaluate attitude settled state (used by upstream to wait before Spin + Forward after a trip).
  if (baseline_valid) {
    const bool settled_now =
      pitch_up_deg < config_.settle_pitch_delta_deg &&
      pitch_delta_deg < 0.5 * config_.max_pitch_nose_down_delta_deg &&
      std::abs(q_degps) < config_.settle_pitch_rate_degps &&
      std::abs(roll_deg) < 0.7 * config_.max_abs_roll_deg;
    if (settled_now) {
      if (!settled_since_valid_) {
        settled_since_valid_ = true;
        settled_since_s_ = input.now_s;
      }
      report.attitude_settled =
        (input.now_s - settled_since_s_) >= config_.settle_duration_s - 1e-6;
    } else {
      settled_since_valid_ = false;
      report.attitude_settled = false;
    }
  } else {
    settled_since_valid_ = false;
    report.attitude_settled = false;
  }

  // If already in cooldown, latch root trip reason and deny reverse.
  if (in_cooldown_) {
    report.blocked_reason = latched_trip_reason_;
    report.attitude_tripped = latched_trip_reason_ == ReverseBlockReason::AttitudeLimit;
    report.rpm_tripped = latched_trip_reason_ == ReverseBlockReason::RpmLimit ||
      latched_trip_reason_ == ReverseBlockReason::PwmLimit;
    return report;
  }

  if (!baseline_valid && !input.direct_reverse_thrust_active) {
    att_over_valid_ = false;
    pwm_over_valid_ = false;
    rpm_over_count_ = 0;
    report.blocked_reason = ReverseBlockReason::BaselineInvalid;
    if (input.cmd_u_mps < -1e-4) {
      report.reverse_not_permitted = true;
    }
    return report;
  }

  if (baseline_valid && !input.permit_fresh && !input.direct_reverse_thrust_active) {
    att_over_valid_ = false;
    pwm_over_valid_ = false;
    rpm_over_count_ = 0;
    report.blocked_reason = ReverseBlockReason::NoPermit;
    if (input.cmd_u_mps < -1e-4) {
      report.reverse_not_permitted = true;
    }
    return report;
  }

  // Run dual-channel propulsion & two-stage attitude guards whenever reverse is
  // permitted or physically/directly attempted (including without baseline/permit).
  const bool rel_att_hard = baseline_valid && (
    pitch_up_deg > config_.max_pitch_nose_up_delta_deg ||
    pitch_up_pred_deg > config_.max_pitch_nose_up_pred_deg ||
    pitch_delta_deg > config_.max_pitch_nose_down_delta_deg);
  const bool att_hard_raw = rel_att_hard ||
    pitch_deg < config_.max_abs_nose_up_pitch_deg ||
    pitch_deg > config_.max_abs_nose_down_pitch_deg ||
    std::abs(roll_deg) > config_.max_abs_roll_deg;

  if (att_hard_raw) {
    if (!att_over_valid_) {
      att_over_valid_ = true;
      att_over_since_s_ = input.now_s;
    }
    if ((input.now_s - att_over_since_s_) >= config_.attitude_trip_persist_s - 1e-6) {
      triggerTrip(ReverseBlockReason::AttitudeLimit, input.now_s);
      report.trip_seq = trip_seq_;
      report.cooldown_remaining_s = config_.attitude_cooldown_s;
      report.blocked_reason = ReverseBlockReason::AttitudeLimit;
      report.attitude_tripped = true;
      report.attitude_settled = false;
      return report;
    }
  } else {
    att_over_valid_ = false;
  }

  // Fast 20 Hz RC PWM reverse floor guard (only when rc/out confirms reverse).
  const bool pwm_hard_raw = input.has_rc_out && rc_reversing &&
    ((input.left_pwm > 0 && input.left_pwm < config_.min_reverse_pwm) ||
    (input.right_pwm > 0 && input.right_pwm < config_.min_reverse_pwm));
  if (pwm_hard_raw) {
    if (!pwm_over_valid_) {
      pwm_over_valid_ = true;
      pwm_over_since_s_ = input.now_s;
    }
    if ((input.now_s - pwm_over_since_s_) >= config_.pwm_trip_persist_s - 1e-6) {
      triggerTrip(ReverseBlockReason::PwmLimit, input.now_s);
      report.trip_seq = trip_seq_;
      report.cooldown_remaining_s = config_.attitude_cooldown_s;
      report.blocked_reason = ReverseBlockReason::PwmLimit;
      report.rpm_tripped = true;
      report.attitude_settled = false;
      return report;
    }
  } else {
    pwm_over_valid_ = false;
  }

  // 4 Hz ESC RPM guard debounced strictly by consecutive NEW ESC samples while reversing.
  if (input.has_esc && input.esc_sample_seq != last_esc_seq_) {
    last_esc_seq_ = input.esc_sample_seq;
    const bool check_left = !input.has_rc_out || input.left_pwm < config_.reverse_pwm_threshold;
    const bool check_right = !input.has_rc_out || input.right_pwm < config_.reverse_pwm_threshold;
    const bool rpm_over =
      (check_left && std::isfinite(input.left_rpm) &&
      std::abs(input.left_rpm) > config_.max_reverse_rpm) ||
      (check_right && std::isfinite(input.right_rpm) &&
      std::abs(input.right_rpm) > config_.max_reverse_rpm);
    if (rpm_over) {
      ++rpm_over_count_;
      if (rpm_over_count_ >= config_.rpm_trip_consecutive_samples) {
        triggerTrip(ReverseBlockReason::RpmLimit, input.now_s);
        report.trip_seq = trip_seq_;
        report.cooldown_remaining_s = config_.attitude_cooldown_s;
        report.blocked_reason = ReverseBlockReason::RpmLimit;
        report.rpm_tripped = true;
        report.attitude_settled = false;
        return report;
      }
    } else {
      rpm_over_count_ = 0;
    }
  } else if (!input.has_esc) {
    rpm_over_count_ = 0;
  }

  if (!baseline_valid) {
    report.permitted = false;
    report.effective_min_u = 0.0;
    report.blocked_reason = ReverseBlockReason::BaselineInvalid;
    if (input.cmd_u_mps < -1e-4) {
      report.reverse_not_permitted = true;
    }
    return report;
  }

  if (!input.permit_fresh) {
    report.permitted = false;
    report.effective_min_u = 0.0;
    report.blocked_reason = ReverseBlockReason::NoPermit;
    if (input.cmd_u_mps < -1e-4) {
      report.reverse_not_permitted = true;
    }
    return report;
  }

  // Reverse is permitted: apply Stage-1 soft derate if bow-up begins developing.
  double derate_frac = 0.0;
  if (pitch_up_deg > config_.soft_pitch_nose_up_delta_deg) {
    const double span = config_.max_pitch_nose_up_delta_deg - config_.soft_pitch_nose_up_delta_deg;
    derate_frac = std::max(
      derate_frac, std::clamp((pitch_up_deg - config_.soft_pitch_nose_up_delta_deg) / span, 0.0, 1.0));
  }
  if (pitch_up_pred_deg > config_.soft_pitch_nose_up_pred_deg) {
    const double span = config_.max_pitch_nose_up_pred_deg - config_.soft_pitch_nose_up_pred_deg;
    derate_frac = std::max(
      derate_frac,
      std::clamp((pitch_up_pred_deg - config_.soft_pitch_nose_up_pred_deg) / span, 0.0, 1.0));
  }

  const double speed_limit = config_.max_reverse_speed_mps -
    derate_frac * (config_.max_reverse_speed_mps - config_.soft_derate_speed_mps);
  report.permitted = true;
  report.soft_derated = derate_frac > 0.0;
  report.effective_min_u = -std::max(0.0, speed_limit);
  report.blocked_reason = ReverseBlockReason::None;
  return report;
}
}  // namespace usv_fcu_bridge
