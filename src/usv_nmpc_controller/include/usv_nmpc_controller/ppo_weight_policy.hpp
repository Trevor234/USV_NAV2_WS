#pragma once

#include <array>

#include <Eigen/Dense>

#include "usv_nmpc_controller/nmpc_constants.hpp"
#include "usv_nmpc_controller/reference_trajectory.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{

using PolicyObservation = Eigen::Matrix<double, kPpoObsDim, 1>;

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
  Vector6d state6 = Vector6d::Zero();
  const ReferenceCache * cache = nullptr;
  int prog_idx = 0;
  Eigen::Vector2d prev_thrust = Eigen::Vector2d::Zero();
  Eigen::Vector2d force_world = Eigen::Vector2d::Zero();
  double moment_r = 0.0;
  double beta_gp = 0.5;
  double score = 0.0;
  double last_r0 = 0.0;
  double last_r1 = 0.0;
  double last_d2 = 0.0;
  Eigen::Vector3d last_eps0 = Eigen::Vector3d::Zero();
  Eigen::Vector3d gp_step_res = Eigen::Vector3d::Zero();
  std::array<double, kPpoLookaheadDim> lookahead = kPpoDefaultLookaheadM;
};

struct PolicyOutput
{
  double q_ct = kPriorQct;
  double q_psi = kPriorQpsi;
  double rd = kPriorRd;
  double rho_eso = kPriorRhoEso;
  double lead_s = kReferenceLeadS;
  double delta_psi_ref = 0.0;
  Eigen::Vector4d raw_action = Eigen::Vector4d::Zero();
  Eigen::Vector4d clipped_action = Eigen::Vector4d::Zero();
  double policy_ms = 0.0;
};

class PpoWeightPolicy
{
public:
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

  static constexpr int kHistoryCapacity = kPpoDelayWindowTicks + 3;

  struct PolicyCandidate
  {
    std::array<HistorySlot, kHistoryCapacity> history{};
    int next = 0;
    int size = 0;
    WeightModulationState weight_state{};
    bool valid = false;
  };

  PpoWeightPolicy() noexcept;

  static PolicyObservation reflect_observation(const PolicyObservation & obs) noexcept;
  static Eigen::Vector4d infer_raw_action(const PolicyObservation & obs) noexcept;
  static double compute_heading_prior_delta(const PolicyInput & in) noexcept;
  static void shape_and_unwrap_reference(
      Eigen::Matrix<double, 6, 21> & ref,
      const Eigen::Matrix<double, 21, 1> & chi_path,
      double current_psi,
      double delta_psi_ref,
      double dt);

  PolicyObservation build_observation(const PolicyInput & in) noexcept;
  PolicyOutput evaluate_ppo_candidate(
      const PolicyInput & in, PolicyCandidate & cand) const noexcept;
  void commit_candidate(const PolicyCandidate & cand) noexcept;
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
  using HistoryBuffer = std::array<HistorySlot, kHistoryCapacity>;

  static const HistorySlot & slot_from_back(
      const HistoryBuffer & history, int next, int back) noexcept;
  static void push_slot(
      HistoryBuffer & history,
      int & next,
      int & size,
      const Eigen::Vector2d & u_applied,
      double v_meas,
      double r_meas,
      double e_ct,
      double w_bu,
      double w_bv,
      const Eigen::Vector3d & eps0,
      double w_br) noexcept;
  static void push_tick_from_input(
      const PolicyInput & in,
      HistoryBuffer & history,
      int & next,
      int & size) noexcept;
  static Eigen::Matrix<double, 16, 1> compute_extra16(
      const HistoryBuffer & history,
      int next,
      int size,
      double e_ct,
      double e_lag,
      const Eigen::Vector4d & eff_weight_action,
      double kappa_now,
      double kappa_ahead) noexcept;
  static Eigen::Matrix<double, 8, 1> compute_delay_features(
      const HistoryBuffer & history, int next, int size) noexcept;
  static PolicyObservation build_observation_from_history(
      const PolicyInput & in,
      const HistoryBuffer & history,
      int next,
      int size,
      const WeightModulationState & weight_state) noexcept;

  WeightModulationState weight_state_{};
  std::array<HistorySlot, kHistoryCapacity> history_{};
  int next_ = 0;
  int size_ = 0;
};

}  // namespace usv_nmpc_controller

