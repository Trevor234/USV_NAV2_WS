#include "usv_nmpc_controller/usv_model_dynamic.hpp"
#include "usv_nmpc_controller/utils.hpp"

#include <algorithm>
#include <cmath>

namespace usv_nmpc_controller
{

USVDynamicModel::USVDynamicModel(
  double dt, int rk4_substeps,
  const HydroParams & p)
: dt_(dt), rk4_substeps_(rk4_substeps), params_(p)
{
  if (!(dt_ > 0.0) || !std::isfinite(dt_)) {
    throw std::invalid_argument("USVDynamicModel dt must be finite and positive");
  }
  if (rk4_substeps_ <= 0) {
    throw std::invalid_argument("USVDynamicModel rk4_substeps must be positive");
  }
}

Vector6d USVDynamicModel::continuous_ode(
  const Vector6d & state,
  const Eigen::Vector2d & control,
  const HydroParams & p)
{
  const double psi_s = state(2);
  const double u_s = state(3);
  const double v_s = state(4);
  const double r_s = state(5);
  const double TL = control(0);
  const double TR = control(1);

  const double m11 = p.mass - p.Xu_dot;
  const double m22 = p.mass - p.Yv_dot;
  const double m23 = p.mass * p.xg - p.Yr_dot;
  const double m32 = p.mass * p.xg - p.Nv_dot;
  const double m33 = p.Iz - p.Nr_dot;

  Eigen::Matrix3d M;
  M << m11, 0.0, 0.0,
    0.0, m22, m23,
    0.0, m32, m33;

  const double c13 = -m22 * v_s - m23 * r_s;
  const double c23 = m11 * u_s;
  Eigen::Matrix3d C;
  C.setZero();
  C(0, 2) = c13;
  C(1, 2) = c23;
  C(2, 0) = -c13;
  C(2, 1) = -c23;

  Eigen::Matrix3d D;
  D.setZero();
  D(0, 0) = -p.Xu - p.Xuu * std::fabs(u_s);
  D(1, 1) = -p.Yv - p.Yvv * std::fabs(v_s);
  D(1, 2) = -p.Yr - p.Yrr * std::fabs(r_s);
  D(2, 1) = -p.Nv - p.Nvv * std::fabs(v_s);
  D(2, 2) = -p.Nr - p.Nrr * std::fabs(r_s);

  const Eigen::Vector3d tau(TL + TR, 0.0, p.d_thruster * (TR - TL));
  const Eigen::Vector3d nu(u_s, v_s, r_s);

  const double cos_psi = std::cos(psi_s);
  const double sin_psi = std::sin(psi_s);
  Eigen::Matrix3d J;
  J << cos_psi, -sin_psi, 0.0,
    sin_psi, cos_psi, 0.0,
    0.0, 0.0, 1.0;
  const Eigen::Vector3d eta_dot = J * nu;
  const Eigen::Vector3d rhs_nu = M.inverse() * (tau - C * nu - D * nu);

  Vector6d rhs;
  rhs << eta_dot, rhs_nu;
  return rhs;
}

Vector6d USVDynamicModel::forward(
  const Vector6d & state,
  const Eigen::Vector2d & control) const
{
  Vector6d X = state;
  const double h = dt_ / static_cast<double>(rk4_substeps_);
  for (int i = 0; i < rk4_substeps_; ++i) {
    const Vector6d k1 = continuous_ode(X, control, params_);
    const Vector6d k2 = continuous_ode(X + 0.5 * h * k1, control, params_);
    const Vector6d k3 = continuous_ode(X + 0.5 * h * k2, control, params_);
    const Vector6d k4 = continuous_ode(X + h * k3, control, params_);
    X += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
  }
  X(2) = normalize_angle(X(2));
  return X;
}

Vector6d USVDynamicModel::forward_for_duration(
  const Vector6d & state,
  const Eigen::Vector2d & control,
  double duration_s) const
{
  if (!(duration_s > 0.0) || !std::isfinite(duration_s)) {
    throw std::invalid_argument("forward_for_duration needs a positive finite duration");
  }
  const double substep = dt_ / static_cast<double>(rk4_substeps_);
  Vector6d X = state;
  double remaining = duration_s;
  while (remaining > 1e-12) {
    const double step = std::min(substep, remaining);
    const Vector6d k1 = continuous_ode(X, control, params_);
    const Vector6d k2 = continuous_ode(X + 0.5 * step * k1, control, params_);
    const Vector6d k3 = continuous_ode(X + 0.5 * step * k2, control, params_);
    const Vector6d k4 = continuous_ode(X + step * k3, control, params_);
    X += (step / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    X(2) = normalize_angle(X(2));
    remaining -= step;
  }
  return X;
}

}  // namespace usv_nmpc_controller
