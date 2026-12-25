#include "usv_nmpc_controller/nmpc_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>

#include "usv_nmpc_controller/gp_mean_predictor.hpp"
#include "usv_nmpc_controller/p1_world_dob.hpp"

namespace usv_nmpc_controller
{

namespace
{

constexpr double kPiValue = 3.14159265358979323846;

WorldFrameDobConfig make_dob_config(const NmpcConfig & cfg)
{
  WorldFrameDobConfig dob_cfg;
  dob_cfg.enabled = cfg.eso_enabled;
  return dob_cfg;
}

DualHypothesisTrustConfig make_trust_config(const NmpcConfig & cfg)
{
  DualHypothesisTrustConfig gate_cfg;
  gate_cfg.enabled = cfg.eso_enabled;
  return gate_cfg;
}

Eigen::Matrix<double, 5, 1> make_gp_input(
  const usv_mpc::Vector6d & state,
  const Eigen::Vector2d & thrust)
{
  Eigen::Matrix<double, 5, 1> z;
  z << state(3), state(4), state(5), thrust(0), thrust(1);
  return z;
}

int nearest_index(
  const usv_mpc::ReferenceCache & cache,
  const usv_mpc::Vector6d & state)
{
  int best_idx = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < cache.size(); ++i) {
    const double dx = state(0) - cache.xs[i];
    const double dy = state(1) - cache.ys[i];
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_idx = static_cast<int>(i);
    }
  }
  return best_idx;
}

}  // namespace

NmpcCore::NmpcCore(const NmpcConfig & cfg)
: cfg_(cfg),
  backend_(cfg_.hydro, cfg_.T_min, cfg_.T_max, cfg_.dT_max),
  trust_gate_(cfg_.hydro, make_dob_config(cfg_), make_trust_config(cfg_)),
  gp_hash_matched_(GpMeanPredictor::hydro_matches_gp_nominal(cfg_.hydro))
{
}

NmpcStepOutput NmpcCore::step(
  const usv_mpc::Vector6d & current_state,
  const usv_mpc::ReferenceInput & ref_input,
  const usv_mpc::ReferenceCache & ref_cache,
  double cruise_override)
{
  NmpcStepOutput out;
  out.gp_hash_matched = gp_hash_matched_;

  if (ref_input.path.empty() || ref_input.profile.empty() || ref_cache.empty()) {
    out.error = "empty reference input or cache";
    return out;
  }

  if (prog_idx_ < 0) {
    prog_idx_ = nearest_index(ref_cache, current_state);
  }
  prog_idx_ = usv_mpc::advance_progress(
    ref_cache, current_state(0), current_state(1), prog_idx_);
  const int last_index = static_cast<int>(ref_cache.size()) - 1;
  prog_idx_ = std::clamp(prog_idx_, 0, last_index);

  const double heading_error = usv_mpc::normalize_angle(
    current_state(2) - ref_cache.psis[static_cast<std::size_t>(prog_idx_)]);
  if (!std::isfinite(heading_error) || std::abs(heading_error) > 0.75 * kPiValue) {
    backend_.reset_warm_start();
    trust_gate_.reset();
    has_prev_state_ = false;
  }

  double beta_gp = cfg_.gp_enabled ? trust_gate_.beta_gp() : 0.0;
  WorldFrameDob active_dob;
  if (has_prev_state_ && cfg_.eso_enabled) {
    Eigen::Vector3d gp_prev = Eigen::Vector3d::Zero();
    if (cfg_.gp_enabled) {
      gp_prev = GpMeanPredictor::predict_mean(
        make_gp_input(prev_state_, prev_anchor_)).mean;
    }
    (void)trust_gate_.update(
      prev_state_, prev_anchor_, current_state, gp_prev, kNmpcDt);
    if (cfg_.gp_enabled) {
      beta_gp = trust_gate_.beta_gp();
      active_dob = trust_gate_.active_dob();
    } else {
      beta_gp = 0.0;
      active_dob = trust_gate_.dob_no_gp();
    }
  }

  Eigen::Vector3d gp_step_res = Eigen::Vector3d::Zero();
  if (cfg_.gp_enabled) {
    gp_step_res = GpMeanPredictor::predict_mean(
      make_gp_input(current_state, prev_anchor_)).mean;
  }

  const double cruise = cruise_override >= 0.0 ? cruise_override : cfg_.cruise_speed;
  const Eigen::Vector2d force_world = active_dob.force_world();
  const double moment_r = active_dob.moment_r();
  const double cos_psi = std::cos(current_state(2));
  const double sin_psi = std::sin(current_state(2));

  PolicyInput in;
  in.state6 = current_state;
  in.cache = &ref_cache;
  in.ref_cache = &ref_cache;
  in.reference_cache = &ref_cache;
  in.prog_idx = prog_idx_;
  in.prev_thrust = prev_anchor_;
  in.prev_anchor = prev_anchor_;
  in.force_world = force_world;
  in.moment_r = moment_r;
  in.dob_force_body = Eigen::Vector2d(
    cos_psi * force_world(0) + sin_psi * force_world(1),
    -sin_psi * force_world(0) + cos_psi * force_world(1));
  in.dob_moment_body = moment_r;
  in.beta_gp = beta_gp;
  in.score = trust_gate_.score();
  in.last_r0 = trust_gate_.last_r0();
  in.last_r1 = trust_gate_.last_r1();
  in.last_d2 = trust_gate_.last_d2();
  in.last_eps0 = trust_gate_.last_eps0();
  in.gp_step_res = gp_step_res;
  in.gp_resid_norm = gp_step_res.norm();
  in.prev_solve_ms = prev_solve_ms_;
  in.cruise_speed = cruise;

  const PolicyOutput pol = cfg_.ppo_enabled ?
    policy_.step_ppo(in) : policy_.step_analytic_prior(in);

  out.policy_ms = pol.policy_ms;
  out.beta_gp = beta_gp;
  out.q_ct = pol.q_ct;
  out.q_psi = pol.q_psi;
  out.rd = pol.rd;
  out.rho_eso = pol.rho_eso;

  if (!std::isfinite(pol.q_ct) || !std::isfinite(pol.q_psi) ||
    !std::isfinite(pol.rd) || !std::isfinite(pol.rho_eso) ||
    !std::isfinite(pol.lead_s) || !std::isfinite(pol.delta_psi_ref))
  {
    out.error = "non-finite policy output";
    return out;
  }

  backend_.update_cost_weights(pol.q_ct, pol.q_psi, pol.rd);

  usv_mpc::ReferenceOptions options;
  options.projection_mode = "polyline_time";
  options.lead_s = pol.lead_s;
  options.search_start_index = prog_idx_;
  const Eigen::MatrixXd ref_dynamic = usv_mpc::build_frozen_reference(
    current_state, ref_input, kNmpcN, kNmpcDt,
    kReferenceStartOffset, cruise, options, nullptr);
  if (ref_dynamic.rows() != 6 || ref_dynamic.cols() != kNmpcN + 1 ||
    !ref_dynamic.allFinite())
  {
    out.error = "invalid frozen reference";
    return out;
  }

  Eigen::Matrix<double, 6, 21> ref = ref_dynamic;
  Eigen::Matrix<double, 21, 1> chi_path = ref.row(2).transpose();
  PpoV103Policy::shape_and_unwrap_reference(
    ref, chi_path, current_state(2), pol.delta_psi_ref, kNmpcDt);
  if (!ref.allFinite() || !chi_path.allFinite()) {
    out.error = "non-finite shaped reference";
    return out;
  }

  Eigen::Matrix<double, 3, 21> stage_residuals =
    Eigen::Matrix<double, 3, 21>::Zero();
  const bool warm_start = backend_.has_warm_start();
  const auto & warm_x = backend_.get_warm_x();
  const auto & warm_u = backend_.get_warm_u();
  for (int k = 0; k < kNmpcN; ++k) {
    const usv_mpc::Vector6d x_k = warm_start ?
      usv_mpc::Vector6d(warm_x.col(k)) : current_state;
    const Eigen::Vector2d u_k = warm_start ?
      Eigen::Vector2d(warm_u.col(k)) : prev_anchor_;
    Eigen::Vector3d res = Eigen::Vector3d::Zero();
    if (cfg_.gp_enabled) {
      const Eigen::Matrix<double, 5, 1> z_k = make_gp_input(x_k, u_k);
      res += beta_gp * GpMeanPredictor::predict_mean(z_k).mean;
    }
    if (cfg_.eso_enabled) {
      res += std::pow(pol.rho_eso, static_cast<double>(k)) *
        active_dob.stage_velocity_residual(x_k(2), kNmpcDt);
    }
    stage_residuals.col(k) = res;
  }
  stage_residuals.col(kNmpcN).setZero();

  backend_.set_anchor(prev_anchor_);
  SolveResult solve_res;
  backend_.solve(current_state, ref, stage_residuals, chi_path, &solve_res);
  out.solve_ms = solve_res.solver_time_ms;
  if (!solve_res.ok || !solve_res.finite ||
    !solve_res.x.allFinite() || !solve_res.u.allFinite())
  {
    out.error = "backend solve failed";
    return out;
  }
  backend_.accept_candidate(solve_res);

  const double t_left = solve_res.u(0, 0);
  const double t_right = solve_res.u(1, 0);
  if (!std::isfinite(t_left) || !std::isfinite(t_right)) {
    out.error = "non-finite control output";
    return out;
  }

  policy_.record_tick(in);
  prev_state_ = current_state;
  prev_anchor_ = Eigen::Vector2d(t_left, t_right);
  has_prev_state_ = true;
  prev_solve_ms_ = solve_res.solver_time_ms;

  out.valid = true;
  out.T_left = t_left;
  out.T_right = t_right;
  out.X_pred = solve_res.x;
  out.next_state_02s = out.X_pred.col(1);
  out.solve_ms = solve_res.solver_time_ms;
  out.policy_ms = pol.policy_ms;
  out.beta_gp = beta_gp;
  out.gp_hash_matched = gp_hash_matched_;
  out.q_ct = pol.q_ct;
  out.q_psi = pol.q_psi;
  out.rd = pol.rd;
  out.rho_eso = pol.rho_eso;
  out.error.clear();
  return out;
}

void NmpcCore::reset()
{
  backend_.reset_warm_start();
  trust_gate_.reset();
  policy_.reset();
  prog_idx_ = -1;
  has_prev_state_ = false;
  prev_state_.setZero();
  prev_anchor_.setZero();
  prev_solve_ms_ = 0.0;
}

void NmpcCore::reset_path_progress()
{
  prog_idx_ = -1;
}

Eigen::Matrix<double, kPGSize, 1> NmpcCore::backend_p_global() const
{
  return backend_.current_p_global();
}

}  // namespace usv_nmpc_controller
