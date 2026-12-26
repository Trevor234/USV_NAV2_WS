#include "usv_nmpc_controller/nmpc_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>

#include "usv_nmpc_controller/gp_mean_predictor.hpp"
#include "usv_nmpc_controller/world_frame_eso.hpp"

namespace usv_nmpc_controller
{

namespace
{

WorldFrameEsoConfig make_eso_config(const NmpcConfig & cfg)
{
  WorldFrameEsoConfig eso_cfg;
  eso_cfg.enabled = cfg.eso_enabled;
  return eso_cfg;
}

DualHypothesisTrustConfig make_trust_config(const NmpcConfig & cfg)
{
  DualHypothesisTrustConfig gate_cfg;
  gate_cfg.enabled = cfg.eso_enabled;
  return gate_cfg;
}

Eigen::Matrix<double, 5, 1> make_gp_input(
  const Vector6d & state,
  const Eigen::Vector2d & thrust)
{
  Eigen::Matrix<double, 5, 1> z;
  z << state(3), state(4), state(5), thrust(0), thrust(1);
  return z;
}

}  // namespace

NmpcCore::NmpcCore(const NmpcConfig & cfg)
: cfg_(cfg),
  backend_(cfg_.hydro, cfg_.T_min, cfg_.T_max, cfg_.dT_max),
  trust_gate_(cfg_.hydro, make_eso_config(cfg_), make_trust_config(cfg_)),
  gp_hash_matched_(GpMeanPredictor::hydro_matches_gp_nominal(cfg_.hydro)),
  active_beta_gp_(
    cfg_.gp_enabled ? (cfg_.eso_enabled ? trust_gate_.beta_gp() : 1.0) : 0.0)
{
}

NmpcStepOutput NmpcCore::step(
  const Vector6d & current_state,
  const ReferenceCache & ref_cache,
  double cruise_override,
  double dt_ctrl,
  const CollisionCheckFn & collision_check,
  double dynamic_speed_scale)
{
  NmpcStepOutput out;
  out.gp_hash_matched = gp_hash_matched_;

  if (!current_state.allFinite()) {
    out.error = "non-finite current state";
    return out;
  }
  if (ref_cache.empty()) {
    out.error = "empty reference input or cache";
    return out;
  }
  if (!std::isfinite(dt_ctrl) || dt_ctrl <= 0.0) {
    out.error = "invalid control dt";
    return out;
  }
  if (!std::isfinite(dynamic_speed_scale) || dynamic_speed_scale <= 0.0 ||
    dynamic_speed_scale > 1.0)
  {
    out.error = "invalid dynamic_speed_scale";
    return out;
  }

  const double dt_step = std::clamp(dt_ctrl, 1e-3, kNmpcDt);
  const int last_index = static_cast<int>(ref_cache.size()) - 1;

  PathProjectionTracker tracker_cand = projection_tracker_;
  const auto point_fn = [&ref_cache](std::size_t i) -> ProjectionPoint {
      return {ref_cache.xs[i], ref_cache.ys[i]};
    };
  tracker_cand.syncPlan(ref_cache.size(), point_fn);
  const ProjectionResult proj = tracker_cand.project(
    ref_cache.size(), point_fn, current_state(0), current_state(1),
    current_state(2), projection_cfg_);
  int prog_cand = static_cast<int>(proj.segment_index) +
    ((proj.segment_fraction >= 0.5 &&
    static_cast<int>(proj.segment_index) < last_index) ? 1 : 0);
  prog_cand = std::clamp(prog_cand, 0, last_index);

  DualHypothesisGpTrustGate gate_cand = trust_gate_;
  bool win_active = window_active_;
  Vector6d win_start = window_start_state_;
  double win_elapsed = window_elapsed_s_;
  Eigen::Vector2d win_integral = window_thrust_integral_;
  bool has_pol = has_policy_output_;
  WorldFrameEso eso_cand = active_eso_;
  double beta_gp_cand = active_beta_gp_;

  const double heading_error = normalize_angle(
    current_state(2) - ref_cache.psis[static_cast<std::size_t>(prog_cand)]);
  const bool heading_jump = !std::isfinite(heading_error) ||
    std::abs(heading_error) > 0.75 * kPi;
  if (heading_jump) {
    gate_cand.reset();
    win_active = false;
    win_elapsed = 0.0;
    win_integral.setZero();
    has_pol = false;
    beta_gp_cand = cfg_.gp_enabled ?
      (cfg_.eso_enabled ? gate_cand.beta_gp() : 1.0) : 0.0;
    eso_cand = WorldFrameEso{};
  }

  if (win_active) {
    win_elapsed += dt_step;
    win_integral += prev_anchor_ * dt_step;
  }
  const bool window_ready =
    win_active && (win_elapsed >= kEstimatorUpdateDt - 0.5 * kNmpcCtrlDt);
  const bool run_window_update = !has_pol || window_ready;
  Eigen::Vector2d policy_prev_thrust = prev_anchor_;
  if (window_ready) {
    const Eigen::Vector2d u_avg_02s = win_integral / win_elapsed;
    policy_prev_thrust = u_avg_02s;
    if (cfg_.eso_enabled) {
      Eigen::Vector3d gp_prev = Eigen::Vector3d::Zero();
      if (cfg_.gp_enabled) {
        Vector6d h1_prev = win_start;
        h1_prev.tail<3>() = gate_cand.h1_filtered_or_prev_velocity(win_start);
        gp_prev = GpMeanPredictor::predict_mean(
          make_gp_input(h1_prev, u_avg_02s)).mean * (win_elapsed / kNmpcDt);
      }
      (void)gate_cand.update(
        win_start, u_avg_02s, current_state, gp_prev, win_elapsed);
      if (cfg_.gp_enabled) {
        beta_gp_cand = gate_cand.beta_gp();
        eso_cand = gate_cand.active_eso();
      } else {
        beta_gp_cand = 0.0;
        eso_cand = gate_cand.eso_no_gp();
      }
    } else {
      beta_gp_cand = cfg_.gp_enabled ? 1.0 : 0.0;
      eso_cand = WorldFrameEso{};
    }
    win_start = current_state;
    win_elapsed = 0.0;
    win_integral.setZero();
  } else if (!win_active) {
    beta_gp_cand = cfg_.gp_enabled ?
      (cfg_.eso_enabled ? gate_cand.beta_gp() : 1.0) : 0.0;
    eso_cand = WorldFrameEso{};
    win_start = current_state;
    win_elapsed = 0.0;
    win_integral.setZero();
    win_active = true;
  }

  Eigen::Vector3d gp_step_res = Eigen::Vector3d::Zero();
  if (cfg_.gp_enabled && run_window_update) {
    Vector6d h1_curr = current_state;
    h1_curr.tail<3>() = gate_cand.h1_filtered_or_prev_velocity(current_state);
    gp_step_res = GpMeanPredictor::predict_mean(
      make_gp_input(h1_curr, policy_prev_thrust)).mean;
  }

  const double cruise = cruise_override >= 0.0 ?
    cruise_override : cfg_.cruise_speed;
  PolicyInput in;
  in.state6 = current_state;
  in.cache = &ref_cache;
  in.prog_idx = prog_cand;
  in.prev_thrust = policy_prev_thrust;
  in.force_world = eso_cand.force_world();
  in.moment_r = eso_cand.moment_r();
  in.beta_gp = beta_gp_cand;
  in.score = gate_cand.score();
  in.last_r0 = gate_cand.last_r0();
  in.last_r1 = gate_cand.last_r1();
  in.last_d2 = gate_cand.last_d2();
  in.last_eps0 = gate_cand.last_eps0();
  in.gp_step_res = gp_step_res;

  PpoWeightPolicy::PolicyCandidate policy_cand;
  PolicyOutput pol;
  if (run_window_update) {
    if (cfg_.ppo_enabled) {
      if (heading_jump) {
        PpoWeightPolicy fresh_policy;
        pol = fresh_policy.evaluate_ppo_candidate(in, policy_cand);
      } else {
        pol = policy_.evaluate_ppo_candidate(in, policy_cand);
      }
    } else {
      pol = policy_.step_analytic_prior(in);
    }
  } else {
    pol = active_policy_out_;
    pol.policy_ms = 0.0;
    pol.delta_psi_ref = PpoWeightPolicy::compute_heading_prior_delta(in);
  }

  if (!std::isfinite(pol.q_ct) || !std::isfinite(pol.q_psi) ||
    !std::isfinite(pol.rd) || !std::isfinite(pol.rho_eso) ||
    !std::isfinite(pol.lead_s) || !std::isfinite(pol.delta_psi_ref))
  {
    out.error = "non-finite policy output";
    return out;
  }

  out.policy_ms = pol.policy_ms;
  out.beta_gp = beta_gp_cand;
  out.q_ct = pol.q_ct;
  out.q_psi = pol.q_psi;
  out.rd = pol.rd;
  out.rho_eso = pol.rho_eso;

  const auto restore_backend_weights = [this]() {
      if (has_policy_output_) {
        backend_.update_cost_weights(
          active_policy_out_.q_ct, active_policy_out_.q_psi, active_policy_out_.rd);
      }
    };

  backend_.update_cost_weights(pol.q_ct, pol.q_psi, pol.rd);

  ReferenceOptions options;
  options.projection_mode = "polyline_time";
  options.lead_s = pol.lead_s;
  options.search_start_index = prog_cand;
  options.use_exact_projection = true;
  options.projected_index = static_cast<int>(proj.segment_index);
  options.projected_fraction = proj.segment_fraction;
  options.speed_scale = dynamic_speed_scale;
  Eigen::Matrix<double, 6, kNmpcN + 1> ref = build_frozen_reference_cached(
    current_state, ref_cache, kNmpcDt, kReferenceStartOffset,
    cruise, options, nullptr);
  if (!ref.allFinite()) {
    restore_backend_weights();
    out.error = "invalid frozen reference";
    return out;
  }

  Eigen::Matrix<double, 21, 1> chi_path = ref.row(2).transpose();
  PpoWeightPolicy::shape_and_unwrap_reference(
    ref, chi_path, current_state(2), pol.delta_psi_ref, kNmpcDt);
  if (!ref.allFinite() || !chi_path.allFinite()) {
    restore_backend_weights();
    out.error = "non-finite shaped reference";
    return out;
  }

  Eigen::Matrix<double, 3, 21> stage_residuals =
    Eigen::Matrix<double, 3, 21>::Zero();
  const bool warm_start = backend_.has_warm_start() && !heading_jump;
  if (warm_start) {
    const auto & warm_x = backend_.get_warm_x();
    const auto & warm_u = backend_.get_warm_u();
    for (int k = 0; k < kNmpcN; ++k) {
      const Vector6d x_k = Vector6d(warm_x.col(k));
      const Eigen::Vector2d u_k = Eigen::Vector2d(warm_u.col(k));
      Eigen::Vector3d res = Eigen::Vector3d::Zero();
      if (cfg_.gp_enabled) {
        res += beta_gp_cand * GpMeanPredictor::predict_mean(
          make_gp_input(x_k, u_k)).mean;
      }
      if (cfg_.eso_enabled) {
        res += std::pow(pol.rho_eso, static_cast<double>(k)) *
          eso_cand.stage_velocity_residual(x_k(2), kNmpcDt);
      }
      stage_residuals.col(k) = res;
    }
  } else {
    USVDynamicModel rollout_model(kNmpcDt, 4, cfg_.hydro);
    Vector6d x_roll = current_state;
    for (int k = 0; k < kNmpcN; ++k) {
      Eigen::Vector3d res = Eigen::Vector3d::Zero();
      if (cfg_.gp_enabled) {
        res += beta_gp_cand * GpMeanPredictor::predict_mean(
          make_gp_input(x_roll, prev_anchor_)).mean;
      }
      if (cfg_.eso_enabled) {
        res += std::pow(pol.rho_eso, static_cast<double>(k)) *
          eso_cand.stage_velocity_residual(x_roll(2), kNmpcDt);
      }
      stage_residuals.col(k) = res;
      x_roll = rollout_model.forward(x_roll, prev_anchor_);
    }
  }
  stage_residuals.col(kNmpcN).setZero();

  backend_.set_anchor(prev_anchor_);
  SolveResult solve_res;
  backend_.solve(
    current_state, ref, stage_residuals, chi_path, &solve_res, dt_step,
    heading_jump);
  out.solve_ms = solve_res.solver_time_ms;
  if (!solve_res.ok || !solve_res.finite ||
    !solve_res.x.allFinite() || !solve_res.u.allFinite())
  {
    restore_backend_weights();
    out.error = "backend solve failed";
    return out;
  }
  if (collision_check && collision_check(solve_res.x)) {
    restore_backend_weights();
    out.collision_blocked = true;
    out.valid = false;
    out.X_pred = solve_res.x;
    out.error = "NMPC predicted trajectory collides with obstacle";
    return out;
  }

  double t_left = solve_res.u(0, 0);
  double t_right = solve_res.u(1, 0);
  if (!std::isfinite(t_left) || !std::isfinite(t_right)) {
    restore_backend_weights();
    out.error = "non-finite control output";
    return out;
  }
  const auto clamp_thrust = [this](double value) {
      double clamped = std::clamp(value, cfg_.T_min, cfg_.T_max);
      if ((std::abs(clamped) < 1e-12 && cfg_.T_min == 0.0) ||
        clamped == 0.0)
      {
        clamped = 0.0;
      }
      return clamped;
    };
  t_left = clamp_thrust(t_left);
  t_right = clamp_thrust(t_right);

  backend_.accept_candidate(solve_res, dt_step);
  if (policy_cand.valid) {
    policy_.commit_candidate(policy_cand);
  } else if (heading_jump) {
    policy_.reset();
  }
  prog_idx_ = prog_cand;
  projection_tracker_ = tracker_cand;
  trust_gate_ = gate_cand;
  window_active_ = win_active;
  window_start_state_ = win_start;
  window_elapsed_s_ = win_elapsed;
  window_thrust_integral_ = win_integral;
  active_eso_ = eso_cand;
  active_beta_gp_ = beta_gp_cand;
  active_policy_out_ = pol;
  has_policy_output_ = true;
  prev_anchor_ = Eigen::Vector2d(t_left, t_right);

  out.valid = true;
  out.T_left = t_left;
  out.T_right = t_right;
  out.X_pred = solve_res.x;
  out.next_state_02s = out.X_pred.col(1);
  out.solve_ms = solve_res.solver_time_ms;
  out.policy_ms = pol.policy_ms;
  out.beta_gp = beta_gp_cand;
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
  projection_tracker_.reset();
  window_active_ = false;
  window_start_state_.setZero();
  window_elapsed_s_ = 0.0;
  window_thrust_integral_.setZero();
  has_policy_output_ = false;
  active_policy_out_ = PolicyOutput{};
  active_eso_ = WorldFrameEso{};
  active_beta_gp_ = cfg_.gp_enabled ?
    (cfg_.eso_enabled ? trust_gate_.beta_gp() : 1.0) : 0.0;
  prev_anchor_.setZero();
}

void NmpcCore::reset_path_progress()
{
  prog_idx_ = -1;
  projection_tracker_.reset();
}

void NmpcCore::notify_zero_thrust_applied()
{
  backend_.reset_warm_start();
  prev_anchor_.setZero();
  window_active_ = false;
  window_start_state_.setZero();
  window_elapsed_s_ = 0.0;
  window_thrust_integral_.setZero();
}

Eigen::Matrix<double, kPGSize, 1> NmpcCore::backend_p_global() const
{
  return backend_.current_p_global();
}

}  // namespace usv_nmpc_controller
