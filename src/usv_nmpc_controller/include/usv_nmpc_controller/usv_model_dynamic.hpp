#pragma once

#include <Eigen/Dense>

#include <stdexcept>

namespace usv_nmpc_controller
{

using Vector6d = Eigen::Matrix<double, 6, 1>;

/// 19-parameter Fossen hydrodynamics block (p_global[0..18]).
struct HydroParams
{
  double mass = 14.2;
  double Iz = 2.13;
  double xg = 0.12;
  double d_thruster = 0.25;
  double Xu_dot = -2.0;
  double Yv_dot = -8.0;
  double Yr_dot = 0.0;
  double Nv_dot = -0.363545;
  double Nr_dot = -3.41;
  double Xu = -2.272063;
  double Yv = -2.629019;
  double Yr = 0.0;
  double Nv = 0.0;
  double Nr = -3.105;
  double Xuu = -11.571784;
  double Yvv = -0.05;
  double Yrr = 0.0;
  double Nvv = 0.0;
  double Nrr = -0.71;
};

class USVDynamicModel
{
public:
  USVDynamicModel(
    double dt = 0.2, int rk4_substeps = 4,
    const HydroParams & p = HydroParams{});

  static Vector6d continuous_ode(
    const Vector6d & state,
    const Eigen::Vector2d & control,
    const HydroParams & p);

  Vector6d forward(
    const Vector6d & state,
    const Eigen::Vector2d & control) const;

  Vector6d forward_for_duration(
    const Vector6d & state,
    const Eigen::Vector2d & control,
    double duration_s) const;

  int n_states() const {return 6;}
  int n_controls() const {return 2;}
  double dt() const {return dt_;}
  const HydroParams & params() const {return params_;}

private:
  double dt_;
  int rk4_substeps_;
  HydroParams params_;
};

}  // namespace usv_nmpc_controller
