#include "usv_fcu_bridge/propulsion_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace usv_fcu_bridge
{
namespace
{
bool positiveFinite(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool nonNegativeFinite(double value)
{
  return std::isfinite(value) && value >= 0.0;
}
}  // namespace

const char * toString(PropulsionState state)
{
  switch (state) {
    case PropulsionState::Normal: return "normal";
    case PropulsionState::Warning: return "warning";
    case PropulsionState::Fault: return "fault";
  }
  return "normal";
}

const char * toString(PropulsionSide side)
{
  switch (side) {
    case PropulsionSide::None: return "none";
    case PropulsionSide::Left: return "left";
    case PropulsionSide::Right: return "right";
    case PropulsionSide::Both: return "both";
  }
  return "none";
}

bool PropulsionHealthMonitor::DebounceChannel::step(
  bool raw, double now_s, double persist_s, double clear_s)
{
  if (raw) {
    has_false_since = false;
    if (!has_true_since) {
      has_true_since = true;
      true_since_s = now_s;
    }
    if (!active && (now_s - true_since_s) >= persist_s) {
      active = true;
    }
  } else {
    has_true_since = false;
    if (active) {
      if (!has_false_since) {
        has_false_since = true;
        false_since_s = now_s;
      }
      if ((now_s - false_since_s) >= clear_s) {
        active = false;
        has_false_since = false;
      }
    }
  }
  return active;
}

void PropulsionHealthMonitor::DebounceChannel::reset()
{
  active = false;
  has_true_since = false;
  has_false_since = false;
  true_since_s = 0.0;
  false_since_s = 0.0;
}

PropulsionHealthMonitor::PropulsionHealthMonitor(PropulsionMonitorConfig config)
: config_(config)
{
  const auto & c = config_;
  if (c.esc_left_index < 0 || c.esc_right_index < 0 || c.esc_left_index == c.esc_right_index ||
    c.rc_out_left_channel < 0 || c.rc_out_right_channel < 0 ||
    c.rc_out_left_channel == c.rc_out_right_channel ||
    c.pwm_center < 1000 || c.pwm_center > 2000 || c.forward_pwm_deadband < 0 ||
    !positiveFinite(c.nominal_voltage_v) || !positiveFinite(c.window_s) ||
    !nonNegativeFinite(c.persist_s) || !nonNegativeFinite(c.clear_s) ||
    !positiveFinite(c.esc_timeout_s) || !positiveFinite(c.min_rpm_for_kq) ||
    !positiveFinite(c.min_pwm_delta_for_eta) || !nonNegativeFinite(c.warn_min_current_a) ||
    !positiveFinite(c.warn_kq_threshold) || !positiveFinite(c.warn_min_pwm_delta_for_eta) ||
    !positiveFinite(c.warn_eta_v_threshold) || !nonNegativeFinite(c.fault_min_current_a) ||
    !positiveFinite(c.fault_kq_threshold) || !positiveFinite(c.fault_eta_v_threshold) ||
    !positiveFinite(c.straight_max_yaw_rate_radps) ||
    !nonNegativeFinite(c.warn_asym_current_diff_a) || !positiveFinite(c.warn_asym_current_ratio) ||
    !nonNegativeFinite(c.fault_asym_current_diff_a) ||
    !positiveFinite(c.fault_asym_current_ratio) ||
    !positiveFinite(c.stall_min_pwm_delta) || !nonNegativeFinite(c.stall_min_current_a) ||
    !positiveFinite(c.stall_max_rpm))
  {
    throw std::invalid_argument("Invalid propulsion health monitor configuration");
  }
}

void PropulsionHealthMonitor::reset()
{
  head_ = 0;
  count_ = 0;
  has_last_esc_ = false;
  last_esc_s_ = 0.0;
  overload_db_.reset();
  asymmetry_db_.reset();
  fouled_db_.reset();
  stalled_db_.reset();
}

PropulsionReport PropulsionHealthMonitor::update(const PropulsionSample & sample, double now_s)
{
  PropulsionReport report;
  if (!config_.enabled || !std::isfinite(now_s)) {
    return report;
  }

  if (has_last_esc_ && (now_s < last_esc_s_ || (now_s - last_esc_s_) >= config_.esc_timeout_s)) {
    reset();
  }

  if (sample.has_esc &&
    std::isfinite(sample.left_current_a) && std::isfinite(sample.right_current_a) &&
    std::isfinite(sample.left_rpm) && std::isfinite(sample.right_rpm))
  {
    Entry e;
    e.t_s = now_s;
    e.i_l = std::max(0.0, sample.left_current_a);
    e.i_r = std::max(0.0, sample.right_current_a);
    e.rpm_l = std::abs(sample.left_rpm);
    e.rpm_r = std::abs(sample.right_rpm);
    if (sample.has_rc_out && sample.left_pwm > 0 && sample.right_pwm > 0) {
      e.has_pwm = true;
      e.dp_l = static_cast<double>(std::abs(sample.left_pwm - config_.pwm_center));
      e.dp_r = static_cast<double>(std::abs(sample.right_pwm - config_.pwm_center));
      e.fwd_l = sample.left_pwm > (config_.pwm_center + config_.forward_pwm_deadband);
      e.fwd_r = sample.right_pwm > (config_.pwm_center + config_.forward_pwm_deadband);
    }
    e.bus_v = (std::isfinite(sample.bus_voltage_v) && sample.bus_voltage_v > 1.0) ?
      sample.bus_voltage_v : config_.nominal_voltage_v;
    e.abs_wz = std::isfinite(sample.yaw_rate_radps) ? std::abs(sample.yaw_rate_radps) : 0.0;

    if (count_ == kCapacity) {
      head_ = (head_ + 1U) % kCapacity;
      --count_;
    }
    ring_[(head_ + count_) % kCapacity] = e;
    ++count_;
    has_last_esc_ = true;
    last_esc_s_ = now_s;
  }

  // Drop entries older than sliding window.
  while (count_ > 0U && (now_s - ring_[head_].t_s) > config_.window_s) {
    head_ = (head_ + 1U) % kCapacity;
    --count_;
  }

  if (!has_last_esc_ || count_ == 0U || (now_s - last_esc_s_) >= config_.esc_timeout_s) {
    return report;
  }

  report.telemetry_available = true;

  double sum_i_l = 0.0, sum_i_r = 0.0;
  double sum_rpm_l = 0.0, sum_rpm_r = 0.0;
  double sum_krpm_sq_l = 0.0, sum_krpm_sq_r = 0.0;
  double sum_dp_l = 0.0, sum_dp_r = 0.0;
  double sum_v = 0.0, sum_abs_wz = 0.0;
  std::size_t pwm_count = 0;
  std::size_t fwd_l_count = 0, fwd_r_count = 0;

  for (std::size_t idx = 0; idx < count_; ++idx) {
    const auto & e = ring_[(head_ + idx) % kCapacity];
    sum_i_l += e.i_l;
    sum_i_r += e.i_r;
    sum_rpm_l += e.rpm_l;
    sum_rpm_r += e.rpm_r;
    const double kl = e.rpm_l / 1000.0;
    const double kr = e.rpm_r / 1000.0;
    sum_krpm_sq_l += kl * kl;
    sum_krpm_sq_r += kr * kr;
    sum_v += e.bus_v;
    sum_abs_wz += e.abs_wz;
    if (e.has_pwm) {
      ++pwm_count;
      sum_dp_l += e.dp_l;
      sum_dp_r += e.dp_r;
      if (e.fwd_l) {++fwd_l_count;}
      if (e.fwd_r) {++fwd_r_count;}
    }
  }

  const double n = static_cast<double>(count_);
  const double i_l = sum_i_l / n;
  const double i_r = sum_i_r / n;
  const double rpm_l = sum_rpm_l / n;
  const double rpm_r = sum_rpm_r / n;
  const double mean_krpm_sq_l = sum_krpm_sq_l / n;
  const double mean_krpm_sq_r = sum_krpm_sq_r / n;
  const double bus_v = sum_v / n;
  const double abs_wz = sum_abs_wz / n;
  const bool has_pwm = pwm_count * 2U >= count_;
  const double dp_l = has_pwm ? (sum_dp_l / static_cast<double>(pwm_count)) : 0.0;
  const double dp_r = has_pwm ? (sum_dp_r / static_cast<double>(pwm_count)) : 0.0;

  report.left_current_a = i_l;
  report.right_current_a = i_r;
  report.left_rpm = rpm_l;
  report.right_rpm = rpm_r;

  // Use E[I] / E[(rpm/1000)^2] instead of E[I] / (E[rpm]/1000)^2 so rapid throttle
  // pulsing does not inflate k_Q via Jensen's inequality under quadratic I ~ k_Q * rpm^2.
  const bool valid_kq_l = rpm_l >= config_.min_rpm_for_kq && mean_krpm_sq_l > 1e-6;
  const bool valid_kq_r = rpm_r >= config_.min_rpm_for_kq && mean_krpm_sq_r > 1e-6;
  if (valid_kq_l) {
    report.left_k_q = i_l / mean_krpm_sq_l;
  }
  if (valid_kq_r) {
    report.right_k_q = i_r / mean_krpm_sq_r;
  }

  const double v_scale = std::max(0.5, bus_v / config_.nominal_voltage_v);
  const bool valid_eta_l = has_pwm && dp_l >= config_.min_pwm_delta_for_eta;
  const bool valid_eta_r = has_pwm && dp_r >= config_.min_pwm_delta_for_eta;
  if (valid_eta_l) {
    report.left_eta_v = rpm_l / (dp_l * v_scale);
  }
  if (valid_eta_r) {
    report.right_eta_v = rpm_r / (dp_r * v_scale);
  }

  const double oldest_t = ring_[head_].t_s;
  const double newest_t = ring_[(head_ + count_ - 1U) % kCapacity].t_s;
  const bool window_ready = count_ >= 2U && (newest_t - oldest_t) >= (0.5 * config_.window_s);

  bool raw_overload_l = false, raw_overload_r = false;
  bool raw_fouled_l = false, raw_fouled_r = false;
  bool raw_stall_l = false, raw_stall_r = false;
  bool raw_asym_warn = false, raw_asym_fault = false;

  if (window_ready) {
    const bool both_forward = !has_pwm ||
      (static_cast<double>(fwd_l_count) / static_cast<double>(pwm_count) >= 0.9 &&
      static_cast<double>(fwd_r_count) / static_cast<double>(pwm_count) >= 0.9);

    if (both_forward) {
      raw_overload_l =
        (valid_kq_l && i_l >= config_.warn_min_current_a &&
        report.left_k_q > config_.warn_kq_threshold) ||
        (has_pwm && dp_l >= config_.warn_min_pwm_delta_for_eta &&
        i_l >= config_.warn_min_current_a &&
        valid_eta_l && report.left_eta_v < config_.warn_eta_v_threshold);

      raw_overload_r =
        (valid_kq_r && i_r >= config_.warn_min_current_a &&
        report.right_k_q > config_.warn_kq_threshold) ||
        (has_pwm && dp_r >= config_.warn_min_pwm_delta_for_eta &&
        i_r >= config_.warn_min_current_a &&
        valid_eta_r && report.right_eta_v < config_.warn_eta_v_threshold);

      raw_fouled_l = valid_kq_l && i_l >= config_.fault_min_current_a &&
        report.left_k_q > config_.fault_kq_threshold &&
        (!has_pwm || (valid_eta_l && report.left_eta_v < config_.fault_eta_v_threshold));

      raw_fouled_r = valid_kq_r && i_r >= config_.fault_min_current_a &&
        report.right_k_q > config_.fault_kq_threshold &&
        (!has_pwm || (valid_eta_r && report.right_eta_v < config_.fault_eta_v_threshold));

      if (abs_wz < config_.straight_max_yaw_rate_radps) {
        const double idiff = std::abs(i_l - i_r);
        const double imax = std::max(i_l, i_r);
        const double imin = std::min(i_l, i_r);
        const double iratio = imax / std::max(imin, 0.5);
        raw_asym_warn = idiff >= config_.warn_asym_current_diff_a &&
          iratio >= config_.warn_asym_current_ratio;
        raw_asym_fault = idiff >= config_.fault_asym_current_diff_a &&
          iratio >= config_.fault_asym_current_ratio;
      }
    }

    if (has_pwm) {
      raw_stall_l = dp_l >= config_.stall_min_pwm_delta &&
        i_l >= config_.stall_min_current_a && rpm_l < config_.stall_max_rpm;
      raw_stall_r = dp_r >= config_.stall_min_pwm_delta &&
        i_r >= config_.stall_min_current_a && rpm_r < config_.stall_max_rpm;
    }
  }

  const bool raw_overload = raw_overload_l || raw_overload_r;
  const bool raw_fouled = raw_fouled_l || raw_fouled_r || raw_asym_fault;
  const bool raw_stall = raw_stall_l || raw_stall_r;

  report.overload = overload_db_.step(raw_overload, now_s, config_.persist_s, config_.clear_s);
  report.asymmetry = asymmetry_db_.step(raw_asym_warn, now_s, config_.persist_s, config_.clear_s);
  report.fouled = fouled_db_.step(raw_fouled, now_s, config_.persist_s, config_.clear_s);
  report.stalled = stalled_db_.step(raw_stall, now_s, config_.persist_s, config_.clear_s);

  if (report.fouled || report.stalled) {
    report.state = PropulsionState::Fault;
  } else if (report.overload || report.asymmetry) {
    report.state = PropulsionState::Warning;
  } else {
    report.state = PropulsionState::Normal;
  }

  if (report.state != PropulsionState::Normal) {
    const bool left_bad = raw_overload_l || raw_fouled_l || raw_stall_l ||
      ((raw_asym_warn || raw_asym_fault) && i_l > i_r);
    const bool right_bad = raw_overload_r || raw_fouled_r || raw_stall_r ||
      ((raw_asym_warn || raw_asym_fault) && i_r > i_l);
    if (left_bad && right_bad) {
      report.affected_side = PropulsionSide::Both;
    } else if (left_bad) {
      report.affected_side = PropulsionSide::Left;
    } else if (right_bad) {
      report.affected_side = PropulsionSide::Right;
    } else if (std::abs(i_l - i_r) > 0.5) {
      report.affected_side = (i_l > i_r) ? PropulsionSide::Left : PropulsionSide::Right;
    } else {
      report.affected_side = PropulsionSide::Both;
    }
  }

  return report;
}
}  // namespace usv_fcu_bridge
