#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

#include "usv_nmpc_controller/nmpc_v10_constants.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{

struct WorldFrameDobConfig
{
  bool enabled = false;
  double pole_force = kEsoPoleForce;
  double pole_moment = kEsoPoleMoment;
  double max_force_n = kEsoMaxForceN;
  double max_moment_nm = kEsoMaxMomentNm;
  double max_innov_force_n = kEsoMaxInnovForceN;
  double max_innov_moment_nm = kEsoMaxInnovMomentNm;
  double min_dt_s = kEsoMinDtS;
  double max_dt_s = kEsoMaxDtS;
  bool compensate_delay_prediction = true;
  bool filter_velocity_for_mpc = true;
};

using WorldFrameDOBConfig = WorldFrameDobConfig;

class WorldFrameDob
{
public:
  explicit WorldFrameDob(
    const usv_mpc::HydroParams & hydro = {},
    const WorldFrameDobConfig & config = {})
  : hydro_(hydro), config_(config),
    m11_(hydro.mass - hydro.Xu_dot), m22_(hydro.mass - hydro.Yv_dot),
    m23_(hydro.mass * hydro.xg - hydro.Yr_dot),
    m32_(hydro.mass * hydro.xg - hydro.Nv_dot),
    m33_(hydro.Iz - hydro.Nr_dot), det2_(m22_ * m33_ - m23_ * m32_),
    l1_force_(1.0 - config.pole_force * config.pole_force),
    l2_force_((1.0 - config.pole_force) * (1.0 - config.pole_force)),
    l1_moment_(1.0 - config.pole_moment * config.pole_moment),
    l2_moment_((1.0 - config.pole_moment) * (1.0 - config.pole_moment))
  {
    if (enabled() &&
      (!(config_.pole_force > 0.0 && config_.pole_force < 1.0) ||
      !(config_.pole_moment > 0.0 && config_.pole_moment < 1.0) ||
      !nonnegative(config_.max_force_n) || !nonnegative(config_.max_moment_nm) ||
      !nonnegative(config_.max_innov_force_n) ||
      !nonnegative(config_.max_innov_moment_nm) ||
      !(config_.min_dt_s > 0.0 && config_.min_dt_s <= config_.max_dt_s &&
      std::isfinite(config_.max_dt_s)) ||
      !std::isfinite(m11_) || !std::isfinite(det2_) || m11_ == 0.0 || det2_ == 0.0))
    {
      throw std::invalid_argument("invalid world-frame ESO configuration or mass matrix");
    }
  }

  static WorldFrameDob from_wrench_estimate(
    const usv_mpc::HydroParams & hydro,
    const Eigen::Vector3d & wrench_world,
    const WorldFrameDobConfig & base_config = {},
    const std::optional<Eigen::Vector3d> & velocity = std::nullopt)
  {
    if (!wrench_world.allFinite() || (velocity && !velocity->allFinite())) {
      throw std::invalid_argument("invalid world-frame ESO snapshot");
    }
    auto config = base_config;
    config.enabled = true;
    WorldFrameDob dob(hydro, config);
    dob.fx_world_ = wrench_world[0];
    dob.fy_world_ = wrench_world[1];
    dob.moment_r_ = wrench_world[2];
    if (velocity) {
      dob.nu_hat_ = *velocity;
      dob.has_nu_hat_ = true;
    }
    return dob;
  }

  bool update(
    const usv_mpc::Vector6d & prev_state,
    const Eigen::Vector2d & prev_control,
    const usv_mpc::Vector6d & curr_state,
    const Eigen::Vector3d & gp_residual_prev,
    double dt_s,
    Eigen::Vector3d * out_innovation = nullptr)
  {
    if (!enabled() || !std::isfinite(dt_s) || dt_s < config_.min_dt_s ||
      dt_s > config_.max_dt_s || !prev_state.allFinite() ||
      !prev_control.allFinite() || !curr_state.allFinite() ||
      !gp_residual_prev.allFinite())
    {
      return false;
    }
    usv_mpc::Vector6d x_prev_hat = prev_state;
    if (has_nu_hat_) {
      x_prev_hat.tail<3>() = nu_hat_;
    }
    const auto nominal = usv_mpc::USVDynamicModel(dt_s, 4, hydro_).forward(
      x_prev_hat, prev_control);
    const Eigen::Vector3d nu_pred = nominal.tail<3>() + gp_residual_prev +
      stage_velocity_residual(prev_state(2), dt_s);
    const Eigen::Vector3d e = curr_state.tail<3>() - nu_pred;
    const Eigen::Vector3d nu_hat = nu_pred +
      Eigen::Vector3d(l1_force_ * e(0), l1_force_ * e(1), l1_moment_ * e(2));
    const double f_u = m11_ * e(0) / dt_s;
    const double f_v = (m22_ * e(1) + m23_ * e(2)) / dt_s;
    double moment = (m32_ * e(1) + m33_ * e(2)) / dt_s;
    const double c = std::cos(prev_state(2));
    const double s = std::sin(prev_state(2));
    double fx = c * f_u - s * f_v;
    double fy = s * f_u + c * f_v;
    if (!nu_hat.allFinite() || !std::isfinite(std::hypot(fx, fy)) ||
      !std::isfinite(moment))
    {
      return false;
    }

    clamp_force(fx, fy, config_.max_innov_force_n);
    moment = std::clamp(moment, -config_.max_innov_moment_nm,
      config_.max_innov_moment_nm);
    fx = fx_world_ + l2_force_ * fx;
    fy = fy_world_ + l2_force_ * fy;
    moment = std::clamp(moment_r_ + l2_moment_ * moment, -config_.max_moment_nm,
      config_.max_moment_nm);
    clamp_force(fx, fy, config_.max_force_n);
    if (!std::isfinite(fx) || !std::isfinite(fy)) {
      return false;
    }

    if (out_innovation != nullptr) {
      *out_innovation = e;
    }
    nu_hat_ = nu_hat;
    has_nu_hat_ = true;
    fx_world_ = fx;
    fy_world_ = fy;
    moment_r_ = moment;
    ++updates_;
    return true;
  }

  Eigen::Vector3d stage_velocity_residual(double psi_rad, double dt_s) const
  {
    if (!enabled() || !std::isfinite(psi_rad) || !std::isfinite(dt_s) || dt_s <= 0.0) {
      return Eigen::Vector3d::Zero();
    }
    const double c = std::cos(psi_rad);
    const double s = std::sin(psi_rad);
    const double f_u = c * fx_world_ + s * fy_world_;
    const double f_v = -s * fx_world_ + c * fy_world_;
    return {
      dt_s * f_u / m11_,
      dt_s * (m33_ * f_v - m23_ * moment_r_) / det2_,
      dt_s * (-m32_ * f_v + m22_ * moment_r_) / det2_
    };
  }

  void reset()
  {
    fx_world_ = fy_world_ = moment_r_ = 0.0;
    nu_hat_.setZero();
    has_nu_hat_ = false;
    updates_ = 0;
  }

  bool enabled() const {return config_.enabled;}
  Eigen::Vector2d force_world() const {return {fx_world_, fy_world_};}
  double moment_r() const {return moment_r_;}
  bool has_velocity_estimate() const {return has_nu_hat_;}
  Eigen::Vector3d filtered_velocity() const {return nu_hat_;}
  std::uint64_t updates() const {return updates_;}
  const WorldFrameDobConfig & config() const {return config_;}

private:
  static bool nonnegative(double value)
  {
    return std::isfinite(value) && value >= 0.0;
  }

  static void clamp_force(double & fx, double & fy, double limit)
  {
    const double norm = std::hypot(fx, fy);
    if (norm > limit) {
      const double scale = limit / norm;
      fx *= scale;
      fy *= scale;
    }
  }

  usv_mpc::HydroParams hydro_;
  WorldFrameDobConfig config_;
  double m11_;
  double m22_;
  double m23_;
  double m32_;
  double m33_;
  double det2_;
  double l1_force_;
  double l2_force_;
  double l1_moment_;
  double l2_moment_;
  double fx_world_ = 0.0;
  double fy_world_ = 0.0;
  double moment_r_ = 0.0;
  Eigen::Vector3d nu_hat_ = Eigen::Vector3d::Zero();
  bool has_nu_hat_ = false;
  std::uint64_t updates_ = 0;
};

}  // namespace usv_nmpc_controller
