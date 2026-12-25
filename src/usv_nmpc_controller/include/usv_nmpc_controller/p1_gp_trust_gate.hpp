#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

#include "usv_nmpc_controller/gp_mean_predictor.hpp"
#include "usv_nmpc_controller/nmpc_v10_constants.hpp"
#include "usv_nmpc_controller/p1_world_dob.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{

struct DualHypothesisTrustConfig
{
  bool enabled = false;
  double alpha_max = kGateAlphaMax;
  double d0 = kGateD0;
  double s_score = kGateSScore;
  double tau0 = kGateTau0;
  double alpha_beta = kGateAlphaBeta;
  double beta_min = kGateBetaMin;
  double beta_init = kGateBetaInit;
  double score_clip = kGateScoreClip;
  double sigma_u = kGateSigma[0];
  double sigma_v = kGateSigma[1];
  double sigma_r = kGateSigma[2];
  double gamma_d = kGateGammaD;
  double alpha_min_wrench = kGateAlphaMinWrench;
  double f_ref_n = kGateFRefN;
  double m_ref_nm = kGateMRefNm;
  double low_exc_d2_thresh = kGateLowExcD2Thresh;
  double low_exc_r_bad_thresh = kGateLowExcRBadThresh;
  double low_exc_decay_rate = kGateLowExcDecayRate;
  double low_exc_score_target = kGateLowExcScoreTarget;
};

using GpTrustGateConfig = DualHypothesisTrustConfig;

class DualHypothesisGpTrustGate
{
public:
  explicit DualHypothesisGpTrustGate(
    const usv_mpc::HydroParams & hydro = {},
    const WorldFrameDobConfig & dob_config = {},
    const DualHypothesisTrustConfig & config = {})
  : config_(config), hydro_(hydro),
    dob_no_gp_(hydro, dob_config), dob_with_gp_(hydro, dob_config)
  {
    if (!positive(config.low_exc_d2_thresh) ||
      !positive(config.low_exc_r_bad_thresh) ||
      !(config.low_exc_decay_rate >= 0.0 && config.low_exc_decay_rate <= 1.0) ||
      !(std::isfinite(config.low_exc_score_target) &&
      std::abs(config.low_exc_score_target) <= config.score_clip))
    {
      throw std::invalid_argument("invalid low-excitation GP trust gate configuration");
    }
    if (enabled()) {
      if (!dob_config.enabled) {
        throw std::invalid_argument("gp_trust_enabled requires dob_enabled");
      }
      if (!(config.alpha_max > 0.0 && config.alpha_max <= 1.0) ||
        !positive(config.d0) || !positive(config.s_score) ||
        !std::isfinite(config.tau0) ||
        !(config.alpha_beta > 0.0 && config.alpha_beta <= 1.0) ||
        !(config.beta_min >= 0.0 && config.beta_min <= config.beta_init &&
        config.beta_init <= 1.0) ||
        !positive(config.score_clip) || !positive(config.sigma_u) ||
        !positive(config.sigma_v) || !positive(config.sigma_r) ||
        !(std::isfinite(config.gamma_d) && config.gamma_d >= 0.0) ||
        !(config.alpha_min_wrench >= 0.0 &&
        config.alpha_min_wrench <= config.alpha_max) ||
        !positive(config.f_ref_n) || !positive(config.m_ref_nm))
      {
        throw std::invalid_argument("invalid GP trust gate configuration");
      }
    }
    reset();
  }

  void reset()
  {
    dob_no_gp_.reset();
    dob_with_gp_.reset();
    score_ = j0_ = j1_ = last_d2_ = last_delta_ = last_r0_ = last_r1_ = 0.0;
    last_eps0_.setZero();
    beta_gp_ = config_.beta_init;
    updates_ = 0;
  }

  bool update(
    const usv_mpc::Vector6d & prev_state,
    const Eigen::Vector2d & prev_control,
    const usv_mpc::Vector6d & curr_state,
    const Eigen::Vector3d & gp_residual_h1,
    double dt_s)
  {
    if (!enabled()) {
      return false;
    }

    auto no_gp = dob_no_gp_;
    auto with_gp = dob_with_gp_;
    Eigen::Vector3d e0;
    Eigen::Vector3d e1;
    const bool ok0 = no_gp.update(
      prev_state, prev_control, curr_state, Eigen::Vector3d::Zero(), dt_s, &e0);
    const bool ok1 = with_gp.update(
      prev_state, prev_control, curr_state, gp_residual_h1, dt_s, &e1);
    if (!ok0 || !ok1) {
      return false;
    }

    const Eigen::Vector3d sigma(config_.sigma_u, config_.sigma_v, config_.sigma_r);
    const Eigen::Vector3d w0 = e0.cwiseQuotient(sigma);
    const Eigen::Vector3d w1 = e1.cwiseQuotient(sigma);
    const double r0 = squared_norm(w0);
    const double r1 = squared_norm(w1);
    const double d2 = squared_norm(w0 - w1);
    const double cost_difference = config_.gamma_d > 0.0 ?
      wrench_cost(no_gp) - wrench_cost(with_gp) : 0.0;
    const double denominator = d2 + config_.d0;
    if (!std::isfinite(r0) || !std::isfinite(r1) ||
      !std::isfinite(denominator) || !std::isfinite(cost_difference))
    {
      return false;
    }

    const double lambda_t = config_.alpha_max * d2 / denominator;
    const double lambda_eff = config_.gamma_d > 0.0 ?
      std::max(lambda_t, config_.alpha_min_wrench) : lambda_t;
    const double delta = std::clamp(
      ((r0 - r1) + cost_difference) / denominator,
      -config_.score_clip, config_.score_clip);
    const double retain = 1.0 - lambda_eff;
    double score = retain * score_ + lambda_eff * delta;
    if (config_.low_exc_decay_rate > 0.0) {
      const double min_r = std::min(r0, r1);
      if (d2 < config_.low_exc_d2_thresh &&
        min_r > config_.low_exc_r_bad_thresh)
      {
        const double sep_fac = 1.0 - d2 / config_.low_exc_d2_thresh;
        const double err_fac = std::min(
          1.0, (min_r - config_.low_exc_r_bad_thresh) /
          config_.low_exc_r_bad_thresh);
        const double pull = config_.low_exc_decay_rate * sep_fac * err_fac;
        score = (1.0 - pull) * score + pull * config_.low_exc_score_target;
      }
    }
    const double j0 = retain * j0_ + lambda_eff * r0;
    const double j1 = retain * j1_ + lambda_eff * r1;
    if (!std::isfinite(score) || !std::isfinite(j0) || !std::isfinite(j1)) {
      return false;
    }

    const double z = (score - config_.tau0) / config_.s_score;
    const double exp_z = std::exp(-std::abs(z));
    const double beta_raw = (z >= 0.0 ? 1.0 : exp_z) / (1.0 + exp_z);

    dob_no_gp_ = no_gp;
    dob_with_gp_ = with_gp;
    score_ = score;
    j0_ = j0;
    j1_ = j1;
    last_d2_ = d2;
    last_delta_ = delta;
    last_r0_ = r0;
    last_r1_ = r1;
    last_eps0_ = e0;
    beta_gp_ = std::clamp(
      (1.0 - config_.alpha_beta) * beta_gp_ +
      config_.alpha_beta * beta_raw, config_.beta_min, 1.0);
    ++updates_;
    return true;
  }

  static GpMeanPrediction predict_gp_mean(
    const Eigen::Matrix<double, 5, 1> & z,
    bool symmetrize_z2 = true) noexcept
  {
    return GpMeanPredictor::predict_mean(z, symmetrize_z2);
  }

  bool enabled() const {return config_.enabled;}
  double beta_gp() const {return beta_gp_;}
  double score() const {return score_;}
  double j0() const {return j0_;}
  double j1() const {return j1_;}
  double last_d2() const {return last_d2_;}
  double last_delta() const {return last_delta_;}
  double last_r0() const {return last_r0_;}
  double last_r1() const {return last_r1_;}
  const Eigen::Vector3d & last_eps0() const {return last_eps0_;}
  std::uint64_t updates() const {return updates_;}
  const WorldFrameDob & dob_no_gp() const {return dob_no_gp_;}
  const WorldFrameDob & dob_with_gp() const {return dob_with_gp_;}

  bool has_velocity_estimate() const
  {
    return dob_no_gp_.has_velocity_estimate() &&
           dob_with_gp_.has_velocity_estimate();
  }

  Eigen::Vector3d filtered_velocity() const
  {
    return (1.0 - beta_gp_) * dob_no_gp_.filtered_velocity() +
           beta_gp_ * dob_with_gp_.filtered_velocity();
  }

  Eigen::Vector2d force_world() const
  {
    return (1.0 - beta_gp_) * dob_no_gp_.force_world() +
           beta_gp_ * dob_with_gp_.force_world();
  }

  double moment_r() const
  {
    return (1.0 - beta_gp_) * dob_no_gp_.moment_r() +
           beta_gp_ * dob_with_gp_.moment_r();
  }

  Eigen::Vector3d stage_velocity_residual(double psi_rad, double dt_s) const
  {
    return (1.0 - beta_gp_) * dob_no_gp_.stage_velocity_residual(psi_rad, dt_s) +
           beta_gp_ * dob_with_gp_.stage_velocity_residual(psi_rad, dt_s);
  }

  WorldFrameDob blended_dob() const
  {
    const auto force = force_world();
    std::optional<Eigen::Vector3d> velocity;
    if (has_velocity_estimate()) {
      velocity = filtered_velocity();
    }
    return WorldFrameDob::from_wrench_estimate(
      hydro_, {force[0], force[1], moment_r()}, dob_no_gp_.config(), velocity);
  }

  WorldFrameDob active_dob() const
  {
    return blended_dob();
  }

  Eigen::Vector3d h1_filtered_or_prev_velocity(
    const usv_mpc::Vector6d & prev_state) const
  {
    if (dob_with_gp_.has_velocity_estimate()) {
      return dob_with_gp_.filtered_velocity();
    }
    return prev_state.tail<3>();
  }

  Eigen::Vector3d obs_filtered_or_state(
    const usv_mpc::Vector6d & obs_state) const
  {
    if (has_velocity_estimate()) {
      return filtered_velocity();
    }
    return obs_state.tail<3>();
  }

private:
  static bool positive(double value)
  {
    return std::isfinite(value) && value > 0.0;
  }

  static double squared_norm(const Eigen::Vector3d & v)
  {
    return (v[0] * v[0] + v[1] * v[1]) + v[2] * v[2];
  }

  double wrench_cost(const WorldFrameDob & dob) const
  {
    const auto force = dob.force_world();
    const double f = std::hypot(force[0], force[1]) / config_.f_ref_n;
    const double m = dob.moment_r() / config_.m_ref_nm;
    return config_.gamma_d * (f * f + m * m);
  }

  DualHypothesisTrustConfig config_;
  usv_mpc::HydroParams hydro_;
  WorldFrameDob dob_no_gp_;
  WorldFrameDob dob_with_gp_;
  double score_;
  double beta_gp_;
  double j0_;
  double j1_;
  double last_d2_;
  double last_delta_;
  double last_r0_;
  double last_r1_;
  Eigen::Vector3d last_eps0_;
  std::uint64_t updates_;
};

}  // namespace usv_nmpc_controller
