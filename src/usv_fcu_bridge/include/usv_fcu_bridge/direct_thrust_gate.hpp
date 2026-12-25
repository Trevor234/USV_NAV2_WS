#pragma once

#include <algorithm>
#include <cmath>

#include "usv_fcu_bridge/hold_reverse_guard.hpp"
#include "usv_fcu_bridge/thrust_controller.hpp"

namespace usv_fcu_bridge
{
struct VelocityGateState
{
  bool valid{false};
  bool moving{false};
};

inline void updateVelocityGate(
  VelocityGateState & state, bool frame_ok, bool stamp_ok, bool finite_twist,
  double linear_x, double angular_z)
{
  state.valid = frame_ok && stamp_ok && finite_twist;
  state.moving = std::abs(linear_x) > 1e-5 || std::abs(angular_z) > 1e-5;
}

inline bool velocityGateFresh(
  const VelocityGateState & state, double age_s, double timeout_s)
{
  return state.valid && state.moving && std::isfinite(age_s) && age_s >= 0.0 &&
         age_s < timeout_s;
}

inline Thrust gateDirectThrust(
  const Thrust & requested, bool report_active, bool vel_gate_fresh,
  const HoldReverseReport & reverse_report, double u_mps)
{
  if (!report_active || !vel_gate_fresh) {
    return {};
  }
  Thrust out = requested;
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
