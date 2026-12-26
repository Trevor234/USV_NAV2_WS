#pragma once

#include <cstdint>
#include <limits>

namespace usv_fcu_bridge
{
struct HoldReverseConfig
{
  bool enabled{false};
  double max_reverse_speed_mps{0.20};
  double min_reverse_speed_mps{0.15};
  double soft_derate_speed_mps{0.10};
  double max_reverse_rpm{1500.0};
  int min_reverse_pwm{1360};
  int reverse_pwm_threshold{1480};
  double permit_timeout_s{0.5};
  double pitch_lead_s{0.25};
  double soft_pitch_nose_up_delta_deg{2.0};
  double soft_pitch_nose_up_pred_deg{3.0};
  double max_pitch_nose_up_delta_deg{3.5};
  double max_pitch_nose_up_pred_deg{4.5};
  double max_pitch_nose_down_delta_deg{6.0};
  double max_abs_nose_up_pitch_deg{-15.0};
  double max_abs_nose_down_pitch_deg{12.0};
  double max_abs_roll_deg{10.0};
  double baseline_min_pitch_deg{-13.0};
  double baseline_max_pitch_deg{4.0};
  double baseline_settle_s{2.0};
  double baseline_tau_s{5.0};
  double attitude_trip_persist_s{0.10};
  double pwm_trip_persist_s{0.15};
  int rpm_trip_consecutive_samples{2};
  double attitude_cooldown_s{5.0};
  double settle_pitch_delta_deg{1.5};
  double settle_pitch_rate_degps{3.0};
  double settle_duration_s{1.0};
};

enum class ReverseBlockReason
{
  None,
  Disabled,
  NoPermit,
  OdomInvalid,
  BaselineInvalid,
  AttitudeLimit,
  RpmLimit,
  PwmLimit,
};

const char * toString(ReverseBlockReason reason);

struct HoldReverseInput
{
  double now_s{0.0};
  bool connected{false};
  bool armed{false};
  bool odom_valid{false};
  double u_mps{0.0};
  double r_radps{0.0};
  double roll_rad{std::numeric_limits<double>::quiet_NaN()};
  double pitch_rad{std::numeric_limits<double>::quiet_NaN()};
  double pitch_rate_radps{0.0};  // FLU angular.y: < 0 means pitching bow up
  double cmd_u_mps{0.0};
  bool permit_fresh{false};
  bool direct_reverse_thrust_active{false};
  bool has_rc_out{false};
  int left_pwm{1500};
  int right_pwm{1500};
  bool has_esc{false};
  uint64_t esc_sample_seq{0};
  double left_rpm{0.0};
  double right_rpm{0.0};
};

struct HoldReverseReport
{
  bool enabled{false};
  bool permitted{false};
  bool soft_derated{false};
  bool attitude_settled{false};
  bool reverse_not_permitted{false};
  bool attitude_tripped{false};
  bool rpm_tripped{false};
  double effective_min_u{0.0};  // Always <= 0.0
  double cooldown_remaining_s{0.0};
  uint64_t trip_seq{0};
  ReverseBlockReason blocked_reason{ReverseBlockReason::Disabled};
  double pitch_deg{std::numeric_limits<double>::quiet_NaN()};
  double pitch_baseline_deg{std::numeric_limits<double>::quiet_NaN()};
  double pitch_delta_deg{std::numeric_limits<double>::quiet_NaN()};
  double pitch_up_delta_deg{std::numeric_limits<double>::quiet_NaN()};
  double pitch_up_pred_deg{std::numeric_limits<double>::quiet_NaN()};
  double pitch_rate_degps{std::numeric_limits<double>::quiet_NaN()};
  double roll_deg{std::numeric_limits<double>::quiet_NaN()};
};

// Zero-allocation dual-key reverse guard tailored to rear-CG USV bow-up protection.
// FLU convention: pitch < 0 = bow up / stern squat; angular.y < 0 = pitching bow up.
class HoldReverseGuard
{
public:
  explicit HoldReverseGuard(HoldReverseConfig config = {});

  HoldReverseReport update(const HoldReverseInput & input);
  void reset();

private:
  void triggerTrip(ReverseBlockReason reason, double now_s);

  HoldReverseConfig config_;
  bool has_last_now_{false};
  double last_now_s_{0.0};
  bool has_prev_armed_{false};
  bool prev_armed_{false};

  bool has_baseline_{false};
  double pitch_baseline_deg_{0.0};
  bool calm_since_valid_{false};
  double calm_since_s_{0.0};

  bool settled_since_valid_{false};
  double settled_since_s_{0.0};

  bool att_over_valid_{false};
  double att_over_since_s_{0.0};
  bool pwm_over_valid_{false};
  double pwm_over_since_s_{0.0};
  uint64_t last_esc_seq_{0};
  int rpm_over_count_{0};

  bool in_cooldown_{false};
  double cooldown_until_s_{0.0};
  ReverseBlockReason latched_trip_reason_{ReverseBlockReason::None};
  uint64_t trip_seq_{0};
};
}  // namespace usv_fcu_bridge
