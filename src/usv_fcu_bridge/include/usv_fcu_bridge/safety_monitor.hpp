#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <string_view>

#include "usv_fcu_bridge/thrust_controller.hpp"

namespace usv_fcu_bridge
{
struct SafetyConfig
{
  double state_timeout_s{3.0};
  double odom_timeout_s{1.0};
  double cmd_timeout_s{0.5};
  double geofence_center_x{0.0};
  double geofence_center_y{0.0};
  double geofence_radius{200.0};
  double max_speed_mps{3.0};
  double low_battery_v{25.2};
  double critical_battery_v{24.5};
  double battery_timeout_s{3.0};
  double hold_timeout_s{1.0};
  bool require_battery{false};
  bool propulsion_fault_triggers_failsafe{true};
};

inline constexpr double missing = std::numeric_limits<double>::quiet_NaN(); // 数据缺失/尚未收到

struct SafetyInputs
{
  double state_age_s{missing};
  bool connected{false};
  bool armed{false};
  std::string_view mode;
  double odom_age_s{missing};
  bool odom_valid{true};
  double x{}, y{}, u{}, v{};
  double cmd_age_s{missing};
  bool command_valid{true};
  double battery_age_s{missing};
  double battery_v{missing};
  double hold_age_s{missing};
  bool propulsion_overload{false};
  bool propulsion_asymmetry{false};
  bool propulsion_fouled{false};
  bool propulsion_stalled{false};
  bool reverse_not_permitted{false};
  bool reverse_attitude_limit{false};
  bool reverse_rpm_limit{false};
};

enum class SafetyState {Active, Standby, Failsafe};
enum Reason : uint32_t
{
  StateMissing = 1U << 0, StateTimeout = 1U << 1, Disconnected = 1U << 2,
  Disarmed = 1U << 3, ModeMismatch = 1U << 4, OdomMissing = 1U << 5,
  OdomInvalid = 1U << 6, OdomTimeout = 1U << 7, CommandMissing = 1U << 8,
  CommandInvalid = 1U << 9, CommandTimeout = 1U << 10, Geofence = 1U << 11,
  Overspeed = 1U << 12, BatteryMissing = 1U << 13, BatteryTimeout = 1U << 14,
  LowBattery = 1U << 15, CriticalBattery = 1U << 16,
  MissionHold = 1U << 17,
  PropulsionOverload = 1U << 18, PropulsionAsymmetry = 1U << 19,
  PropulsionFouled = 1U << 20, PropulsionStalled = 1U << 21,
  ReverseNotPermitted = 1U << 22, ReverseAttitudeLimit = 1U << 23,
  ReverseRpmLimit = 1U << 24,
};

struct SafetyReport
{
  SafetyState state{SafetyState::Standby};
  uint32_t reasons{};
  double distance_from_home_m{missing};//home的欧氏距离
  bool active() const {return state == SafetyState::Active;}//便捷判断active
};

class SafetyMonitor
{
public:
  SafetyMonitor(
    const SafetyConfig & config, std::string_view output_mode,
    const std::vector<std::string> & allowed_modes);
  SafetyReport evaluate(const SafetyInputs & inputs);

private:
  SafetyConfig config_;
  std::string allowed_mode_;
  bool simulation_;
  bool was_active_{false};
};

struct Velocity
{
  double u{};
  double r{};
};

class GuidedVelocity
{
public:
  GuidedVelocity(double min_u, double max_u, double max_r);
  void setMinSpeed(double min_u);
  void setMaxSpeed(double max_u);
  double minSpeed() const {return min_u_;}
  double maxSpeed() const {return max_u_;}
  Velocity output(const SafetyReport & safety, Velocity demand) const;

private:
  double min_u_, max_u_, max_r_;
};

inline constexpr int kRcPwmMin = 1000;
inline constexpr int kRcPwmCenter = 1500;
inline constexpr int kRcPwmMax = 2000;

bool validateRcPwmContract(int min_pwm, int center_pwm, int max_pwm);

struct RcConfig
{
  int steering_channel{0}, throttle_channel{2};
  int min_pwm{kRcPwmMin}, center_pwm{kRcPwmCenter}, max_pwm{kRcPwmMax};
  double steering_sign{-1.0}, throttle_sign{1.0};
  double steering_gain{0.4}, throttle_gain{0.75};
  double max_forward{25.0}, max_reverse{25.0}, max_rate{80.0};
};

class RcThrust
{
public:
  using Channels = std::array<uint16_t, 18>;
  explicit RcThrust(RcConfig config);
  Channels output(
    const SafetyReport & safety, Thrust target, double dt, bool immediate_stop = false);
  void reset() {last_ = {};}
  void clampNonNegative()
  {
    last_.left = std::max(0.0, last_.left);
    last_.right = std::max(0.0, last_.right);
  }

private:
  RcConfig config_;
  Thrust last_;
};
}  // namespace usv_fcu_bridge
