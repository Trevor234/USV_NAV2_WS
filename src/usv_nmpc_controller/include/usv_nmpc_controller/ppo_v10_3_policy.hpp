#pragma once

#include <array>

#include <Eigen/Dense>

#include "usv_nmpc_controller/nmpc_v10_constants.hpp"
#include "usv_nmpc_controller/p1_input_core.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{

using ObsV5 = Eigen::Matrix<double, kPpoObsV5Dim, 1>;

struct WeightModulationState
{
  double q_ct = kBoxInitQct;
  double q_psi = kBoxInitQpsi;
  double rd = kBoxInitRd;
  double rho_eso = kBoxInitRhoEso;
  double prev_action[4] = {0.0, 0.0, 0.0, 0.0};
  bool initialized = false;
};

struct PolicyInput
{
  usv_mpc::Vector6d state6 = usv_mpc::Vector6d::Zero();
  const usv_mpc::ReferenceCache * cache = nullptr;
  const usv_mpc::ReferenceCache * ref_cache = nullptr;
  const usv_mpc::ReferenceCache * reference_cache = nullptr;
  int prog_idx = 0;
  Eigen::Vector2d prev_thrust = Eigen::Vector2d::Zero();
  Eigen::Vector2d prev_anchor = Eigen::Vector2d::Zero();

  Eigen::Vector2d force_world = Eigen::Vector2d::Zero();
  double moment_r = 0.0;
  Eigen::Vector2d dob_force_body = Eigen::Vector2d::Zero();
  double dob_moment_body = 0.0;
  double beta_gp = 0.5;
  double score = 0.0;
  double last_r0 = 0.0;
  double last_r1 = 0.0;
  double last_d2 = 0.0;
  Eigen::Vector3d last_eps0 = Eigen::Vector3d::Zero();
  Eigen::Vector3d gp_step_res = Eigen::Vector3d::Zero();
  double gp_resid_norm = 0.0;
  double prev_solve_ms = 0.0;
  double cruise_speed = 0.0;
  std::array<double, kPpoLookaheadDim> lookahead = kPpoDefaultLookaheadM;
};

struct PolicyOutput
{
  double q_ct = kPriorQct;
  double q_psi = kPriorQpsi;
  double rd = kPriorRd;
  double rho_eso = kPriorRhoEso;
  double lead_s = kFrozenLeadS;
  double delta_psi_ref = 0.0;
  Eigen::Vector4d raw_action = Eigen::Vector4d::Zero();
  Eigen::Vector4d clipped_action = Eigen::Vector4d::Zero();
  double policy_ms = 0.0;
};

class PpoV103Policy
{
public:
  PpoV103Policy() noexcept;

  static ObsV5 reflect_obs_v5(const ObsV5 & obs) noexcept;
  static Eigen::Vector4d infer_raw_action(const ObsV5 & obs) noexcept;
  static void shape_and_unwrap_reference(
      Eigen::Matrix<double, 6, 21> & ref,
      const Eigen::Matrix<double, 21, 1> & chi_path,
      double current_psi,
      double delta_psi_ref,
      double dt);

  ObsV5 build_obs_v5(const PolicyInput & in) noexcept;
  PolicyOutput step_ppo(const PolicyInput & in) noexcept;
  PolicyOutput step_analytic_prior(const PolicyInput & in) const noexcept;

  void record_tick(const PolicyInput & in) noexcept;
  void record_tick(
      const Eigen::Vector2d & u_applied,
      double v_meas,
      double r_meas,
      double e_ct,
      double w_bu,
      double w_bv,
      const Eigen::Vector3d & eps0,
      double w_br) noexcept;
  void reset() noexcept;

  const WeightModulationState & weight_state() const noexcept {return weight_state_;}

private:
  struct HistorySlot
  {
    Eigen::Vector2d u_applied = Eigen::Vector2d::Zero();
    Eigen::Vector2d vr = Eigen::Vector2d::Zero();
    Eigen::Vector3d eps0 = Eigen::Vector3d::Zero();
    Eigen::Vector2d du = Eigen::Vector2d::Zero();
    double e_ct = 0.0;
    double w_bu = 0.0;
    double w_bv = 0.0;
    double w_br = 0.0;
    double df0 = 0.0;
    double dt0 = 0.0;
    double dt1 = 0.0;
    double f_cm = 0.0;
    bool du_valid = false;
    bool lag_valid = false;
  };

  static constexpr int kHistoryCapacity = kPpoHistoryWindowV5Ticks;

  const HistorySlot & slot_from_back(int back) const noexcept;
  Eigen::Matrix<double, 16, 1> compute_extra16(
      double e_ct,
      double e_lag,
      const Eigen::Vector4d & eff_weight_action,
      double kappa_now,
      double kappa_ahead) const noexcept;
  Eigen::Matrix<double, 8, 1> compute_v5_delay_8() const noexcept;

  WeightModulationState weight_state_{};
  std::array<HistorySlot, kHistoryCapacity> history_{};
  int next_ = 0;
  int size_ = 0;
};

using PpoPolicy = PpoV103Policy;

}  // namespace usv_nmpc_controller

