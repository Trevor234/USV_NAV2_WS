#pragma once

namespace usv_fcu_bridge
{
struct VelocitySmootherGateConfig
{
  double default_max_vx{0.8};
  double default_min_vx{0.0};
  double default_max_accel_vx{0.45};
  double default_max_decel_vx{-0.55};
  double max_override_vx{0.0};
  bool hold_reverse_enabled{false};
  double hold_reverse_min_vx{0.0};
  double hold_reverse_max_accel{0.15};
  double hold_reverse_max_decel{-0.25};
  double hold_reverse_permit_timeout_s{0.5};
};

struct HoldReverseLimits
{
  double min_vx{0.0};
  double max_accel_vx{0.0};
  double max_decel_vx{0.0};
  double clamped_last_cmd_vx{0.0};
  bool permit_fresh{false};
};

class VelocitySmootherGate
{
public:
  VelocitySmootherGate() = default;
  explicit VelocitySmootherGate(VelocitySmootherGateConfig config);

  void configure(VelocitySmootherGateConfig config);

  double computeSpeedLimitVx(
    double requested_limit, bool is_percentage, double current_max_vx) const;

  HoldReverseLimits evaluateHoldReverse(
    bool has_permit, double permit_age_s, bool reversing_motion, double last_cmd_vx) const;

private:
  VelocitySmootherGateConfig config_;
};
}  // namespace usv_fcu_bridge
