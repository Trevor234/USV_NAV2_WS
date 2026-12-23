#include "usv_fcu_bridge/velocity_smoother_gate.hpp"

#include <algorithm>
#include <cmath>

namespace usv_fcu_bridge
{
VelocitySmootherGate::VelocitySmootherGate(VelocitySmootherGateConfig config)
: config_(config)
{
}

void VelocitySmootherGate::configure(VelocitySmootherGateConfig config)
{
  config_ = config;
}

double VelocitySmootherGate::computeSpeedLimitVx(
  double requested_limit, bool is_percentage, double current_max_vx) const
{
  if (!std::isfinite(requested_limit) || requested_limit < 0.0) {
    return current_max_vx;
  }
  if (requested_limit == 0.0) {
    return config_.default_max_vx;
  }
  const double ceiling = std::max(config_.default_max_vx, config_.max_override_vx);
  const double requested = is_percentage ?
    (requested_limit * config_.default_max_vx / 100.0) : requested_limit;
  const double lower = std::max(0.0, config_.default_min_vx);
  return std::clamp(requested, lower, ceiling);
}

HoldReverseLimits VelocitySmootherGate::evaluateHoldReverse(
  bool has_permit, double permit_age_s, bool reversing_motion, double last_cmd_vx) const
{
  HoldReverseLimits limits;
  const bool permit_fresh =
    config_.hold_reverse_enabled &&
    has_permit &&
    config_.hold_reverse_min_vx < 0.0 &&
    std::isfinite(permit_age_s) &&
    permit_age_s >= 0.0 &&
    permit_age_s < config_.hold_reverse_permit_timeout_s;
  limits.permit_fresh = permit_fresh;
  if (permit_fresh) {
    limits.min_vx = std::min(config_.default_min_vx, config_.hold_reverse_min_vx);
    if (reversing_motion &&
      config_.hold_reverse_max_accel > 0.0 &&
      config_.hold_reverse_max_decel < 0.0)
    {
      limits.max_accel_vx = config_.hold_reverse_max_accel;
      limits.max_decel_vx = config_.hold_reverse_max_decel;
    } else {
      limits.max_accel_vx = config_.default_max_accel_vx;
      limits.max_decel_vx = config_.default_max_decel_vx;
    }
    limits.clamped_last_cmd_vx = last_cmd_vx;
    return limits;
  }

  limits.min_vx = config_.default_min_vx;
  limits.max_accel_vx = config_.default_max_accel_vx;
  limits.max_decel_vx = config_.default_max_decel_vx;
  limits.clamped_last_cmd_vx = last_cmd_vx < config_.default_min_vx ?
    config_.default_min_vx : last_cmd_vx;
  return limits;
}
}  // namespace usv_fcu_bridge
