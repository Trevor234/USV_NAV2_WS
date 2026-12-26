#pragma once

#include <Eigen/Dense>

#include <string>

#include "usv_nmpc_controller/acados_dynamic_backend.hpp"
#include "usv_nmpc_controller/gp_trust_gate.hpp"
#include "usv_nmpc_controller/nmpc_constants.hpp"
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
  std::string error;
};

class NmpcCore
{
public:
  explicit NmpcCore(const NmpcConfig & cfg);

  NmpcStepOutput step(
    const Vector6d & current_state,
    const ReferenceInput & ref_input,
    const ReferenceCache & ref_cache,
    double cruise_override = -1.0);

  void reset();
  void reset_path_progress();

  const NmpcConfig & config() const noexcept {return cfg_;}
  bool gp_hash_matched() const noexcept {return gp_hash_matched_;}
  Eigen::Matrix<double, kPGSize, 1> backend_p_global() const;

private:
  NmpcConfig cfg_;
  AcadosDynamicBackend backend_;
  DualHypothesisGpTrustGate trust_gate_;
  PpoWeightPolicy policy_;
  bool gp_hash_matched_ = true;
  int prog_idx_ = -1;
  bool has_prev_state_ = false;
  Vector6d prev_state_ = Vector6d::Zero();
  Eigen::Vector2d prev_anchor_ = Eigen::Vector2d::Zero();
};

}  // namespace usv_nmpc_controller
