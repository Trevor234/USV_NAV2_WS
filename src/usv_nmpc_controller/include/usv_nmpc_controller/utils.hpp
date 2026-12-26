#pragma once

#include <cmath>

namespace usv_nmpc_controller
{

inline double normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline double wrap_to_pi(double angle)
{
  return normalize_angle(angle);
}

inline double quaternion_to_yaw(double qx, double qy, double qz, double qw)
{
  const double siny_cosp = 2.0 * (qw * qz + qx * qy);
  const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace usv_nmpc_controller
