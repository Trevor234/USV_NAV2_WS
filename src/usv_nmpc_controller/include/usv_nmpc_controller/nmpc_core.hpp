#pragma once

#include <Eigen/Dense>

#include <functional>
#include <string>

#include "usv_nmpc_controller/acados_dynamic_backend.hpp"
#include "usv_nmpc_controller/gp_trust_gate.hpp"
#include "usv_nmpc_controller/nmpc_constants.hpp"
#include "usv_nmpc_controller/path_projection.hpp"
#include "usv_nmpc_controller/ppo_weight_policy.hpp"
#include "usv_nmpc_controller/reference_trajectory.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{

struct NmpcConfig
{
  HydroParams hydro{};
  double T_min = -25.0;
  double T_max = 25.0;
  double dT_max = 80.0;
  double cruise_speed = 0.8;
  bool eso_enabled = true;
  bool gp_enabled = true;
  bool ppo_enabled = true;
};

struct NmpcStepOutput
{
  bool valid = false;
  double T_left = 0.0;
  double T_right = 0.0;
  Vector6d next_state_02s = Vector6d::Zero();
  Eigen::Matrix<double, 6, 21> X_pred = Eigen::Matrix<double, 6, 21>::Zero();
  double solve_ms = 0.0;
  double policy_ms = 0.0;
  double beta_gp = 0.0;
  bool gp_hash_matched = true;
  double q_ct = 0.0;
  double q_psi = 0.0;
  double rd = 0.0;
  double rho_eso = 1.0;
  bool collision_blocked = false;
  std::string error;
};

class NmpcCore
{
public:
  using CollisionCheckFn =
    std::function<bool(const Eigen::Matrix<double, 6, kNmpcN + 1> &)>;

  explicit NmpcCore(const NmpcConfig & cfg);

  NmpcStepOutput step(
    const Vector6d & current_state,
    const ReferenceCache & ref_cache,
    double cruise_override = -1.0,
    double dt_ctrl = kNmpcCtrlDt,
    const CollisionCheckFn & collision_check = {},
    double dynamic_speed_scale = 1.0);

  void reset();
  void reset_path_progress();
  void notify_zero_thrust_applied();

  const NmpcConfig & config() const noexcept {return cfg_;}
  int progress_index() const noexcept {return prog_idx_;}
  bool gp_hash_matched() const noexcept {return gp_hash_matched_;}
  Eigen::Matrix<double, kPGSize, 1> backend_p_global() const;

private:
  NmpcConfig cfg_;
  AcadosDynamicBackend backend_;
  DualHypothesisGpTrustGate trust_gate_;
  PpoWeightPolicy policy_;
  bool gp_hash_matched_ = true;
  int prog_idx_ = -1;
  ProjectionConfig projection_cfg_{};
  PathProjectionTracker projection_tracker_{};
  bool window_active_ = false;
  Vector6d window_start_state_ = Vector6d::Zero();
  double window_elapsed_s_ = 0.0;
  Eigen::Vector2d window_thrust_integral_ = Eigen::Vector2d::Zero();
  bool has_policy_output_ = false;
  PolicyOutput active_policy_out_{};
  WorldFrameEso active_eso_{};
  double active_beta_gp_ = 0.0;
  Eigen::Vector2d prev_anchor_ = Eigen::Vector2d::Zero();
};

}  // namespace usv_nmpc_controller
