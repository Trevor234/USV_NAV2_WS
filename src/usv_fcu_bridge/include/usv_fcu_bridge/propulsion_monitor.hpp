#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace usv_fcu_bridge
{
struct PropulsionMonitorConfig
{
  bool enabled{true};
  int esc_left_index{0};         // SERVO1_FUNCTION=73 (ThrottleLeft)
  int esc_right_index{2};        // SERVO3_FUNCTION=74 (ThrottleRight)
  int rc_out_left_channel{0};    // RC1 zero-based index
  int rc_out_right_channel{2};   // RC3 zero-based index
  int pwm_center{1500};
  int forward_pwm_deadband{20};  // PWM > pwm_center + 20 us counts as forward thrust
  double nominal_voltage_v{28.0};
  double window_s{3.0};
  double persist_s{2.0};
  double clear_s{1.0};
  double esc_timeout_s{3.0};
  double min_rpm_for_kq{1800.0};
  double min_pwm_delta_for_eta{150.0};
  double warn_min_current_a{6.0};
  double warn_kq_threshold{1.35};
  double warn_min_pwm_delta_for_eta{200.0};
  double warn_eta_v_threshold{8.8};
  double fault_min_current_a{8.0};
  double fault_kq_threshold{1.40};
  double fault_eta_v_threshold{9.0};
  double straight_max_yaw_rate_radps{0.20};
  double warn_asym_current_diff_a{4.5};
  double warn_asym_current_ratio{3.0};
  double fault_asym_current_diff_a{10.0};
  double fault_asym_current_ratio{5.0};
  double stall_min_pwm_delta{150.0};
  double stall_min_current_a{4.0};
  double stall_max_rpm{800.0};
};

struct PropulsionSample
{
  bool has_esc{false};
  double left_current_a{0.0};
  double right_current_a{0.0};
  double left_rpm{0.0};
  double right_rpm{0.0};
  bool has_rc_out{false};
  int left_pwm{1500};
  int right_pwm{1500};
  double bus_voltage_v{std::numeric_limits<double>::quiet_NaN()};
  double yaw_rate_radps{0.0};
};

enum class PropulsionState {Normal, Warning, Fault};
enum class PropulsionSide {None, Left, Right, Both};

struct PropulsionReport
{
  bool telemetry_available{false};
  PropulsionState state{PropulsionState::Normal};
  PropulsionSide affected_side{PropulsionSide::None};
  bool overload{false};
  bool asymmetry{false};
  bool fouled{false};
  bool stalled{false};
  double left_current_a{std::numeric_limits<double>::quiet_NaN()};
  double right_current_a{std::numeric_limits<double>::quiet_NaN()};
  double left_rpm{std::numeric_limits<double>::quiet_NaN()};
  double right_rpm{std::numeric_limits<double>::quiet_NaN()};
  double left_k_q{std::numeric_limits<double>::quiet_NaN()};
  double right_k_q{std::numeric_limits<double>::quiet_NaN()};
  double left_eta_v{std::numeric_limits<double>::quiet_NaN()};
  double right_eta_v{std::numeric_limits<double>::quiet_NaN()};
};

const char * toString(PropulsionState state);
const char * toString(PropulsionSide side);

// Zero-allocation rolling-window detector for propeller entanglement (weeds/line)
// and shaft/shroud jamming calibrated on 2026-12-21 water-trial telemetry.
class PropulsionHealthMonitor
{
public:
  explicit PropulsionHealthMonitor(PropulsionMonitorConfig config = {});

  PropulsionReport update(const PropulsionSample & sample, double now_s);
  void reset();

private:
  struct Entry
  {
    double t_s{0.0};
    double i_l{0.0};
    double i_r{0.0};
    double rpm_l{0.0};
    double rpm_r{0.0};
    bool has_pwm{false};
    double dp_l{0.0};
    double dp_r{0.0};
    bool fwd_l{false};
    bool fwd_r{false};
    double bus_v{28.0};
    double abs_wz{0.0};
  };

  struct DebounceChannel
  {
    bool active{false};
    bool has_true_since{false};
    bool has_false_since{false};
    double true_since_s{0.0};
    double false_since_s{0.0};

    bool step(bool raw, double now_s, double persist_s, double clear_s);
    void reset();
  };

  static constexpr std::size_t kCapacity = 160U;  // >= 8 s at 20 Hz

  PropulsionMonitorConfig config_;
  std::array<Entry, kCapacity> ring_{};
  std::size_t head_{0};
  std::size_t count_{0};
  bool has_last_esc_{false};
  double last_esc_s_{0.0};
  DebounceChannel overload_db_;
  DebounceChannel asymmetry_db_;
  DebounceChannel fouled_db_;
  DebounceChannel stalled_db_;
};
}  // namespace usv_fcu_bridge
