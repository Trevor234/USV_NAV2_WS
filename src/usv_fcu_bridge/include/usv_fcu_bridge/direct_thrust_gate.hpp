#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "usv_fcu_bridge/hold_reverse_guard.hpp"
#include "usv_fcu_bridge/thrust_controller.hpp"

namespace usv_fcu_bridge
{
struct VelocityGateState
{
  bool valid{false};
  bool moving{false};
  double linear_x{0.0};
  double angular_z{0.0};
  int64_t stamp_ns{0};
};

inline void updateVelocityGate(
  VelocityGateState & state, bool frame_ok, bool stamp_ok, bool finite_twist,
  double linear_x, double angular_z, int64_t stamp_ns = 0)
{
  state.valid = frame_ok && stamp_ok && finite_twist;
  state.moving = std::abs(linear_x) > 1e-5 || std::abs(angular_z) > 1e-5;
  state.linear_x = linear_x;
  state.angular_z = angular_z;
  state.stamp_ns = stamp_ok ? stamp_ns : 0;
}

inline bool velocityGateFresh(
  const VelocityGateState & state, double age_s, double timeout_s)
{
  return state.valid && state.moving && std::isfinite(age_s) && age_s >= 0.0 &&
         age_s < timeout_s;
}

inline bool stampsAligned(int64_t a_ns, int64_t b_ns, double max_skew_s = 0.20)
{
  if (a_ns <= 0 || b_ns <= 0 || !std::isfinite(max_skew_s) || max_skew_s < 0.0) {
    return false;
  }
  return std::abs(static_cast<double>(a_ns - b_ns) * 1e-9) <= max_skew_s;
}

inline double computeSlowdownScale(
  const VelocityGateState & safe_vel,
  const VelocityGateState & smooth_vel,
  double smooth_age_s,
  double timeout_s,
  double max_stamp_skew_s = 0.20)
{
  // If /cmd_vel_smoothed is absent or stale (e.g. collision_monitor disabled),
  // pass through at 1.0.
  if (!smooth_vel.valid || !std::isfinite(smooth_age_s) || smooth_age_s < 0.0 ||
    smooth_age_s >= timeout_s)
  {
    return 1.0;
  }
  if (!safe_vel.valid) {
    return 0.0;
  }
  if (safe_vel.stamp_ns > 0 && smooth_vel.stamp_ns > 0 &&
    !stampsAligned(safe_vel.stamp_ns, smooth_vel.stamp_ns, max_stamp_skew_s))
  {
    return 0.0;
  }
  const double before = std::hypot(smooth_vel.linear_x, smooth_vel.angular_z);
  const double after = std::hypot(safe_vel.linear_x, safe_vel.angular_z);
  if (before <= 1e-5) {
    return 0.0;
  }
  return std::clamp(after / before, 0.0, 1.0);
}

inline Thrust gateDirectThrust(
  const Thrust & requested, bool report_active, bool vel_gate_fresh,
  const HoldReverseReport & reverse_report, double u_mps,
  double slowdown_scale = 1.0)
{
  if (!report_active || !vel_gate_fresh) {
    return {};
  }
  const double scale = std::isfinite(slowdown_scale) ?
    std::clamp(slowdown_scale, 0.0, 1.0) : 0.0;
  Thrust out = requested;
  out.left *= scale;
  out.right *= scale;
  if (reverse_report.attitude_tripped || reverse_report.rpm_tripped) {
    out.left = std::max(0.0, out.left);
    out.right = std::max(0.0, out.right);
    return out;
  }
  if (!reverse_report.permitted && (out.left + out.right) < 0.0 && u_mps <= 0.10) {
    if (out.left < 0.0 && out.right < 0.0) {
      out = {};
    } else if (out.left < 0.0) {
      out.left = -out.right;
    } else if (out.right < 0.0) {
      out.right = -out.left;
    }
  }
  return out;
}
}  // namespace usv_fcu_bridge
