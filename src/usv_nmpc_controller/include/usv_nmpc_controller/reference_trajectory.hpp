#pragma once

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "usv_nmpc_controller/nmpc_constants.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"
#include "usv_nmpc_controller/utils.hpp"

namespace usv_nmpc_controller
{

inline constexpr int kReplayHorizonWindowBack = 5;
inline constexpr int kReplayHorizonWindowAhead = 60;

struct ReferenceMetadata
{
  std::uint32_t horizon_steps = 0;
  double prediction_dt = 0.0;
  std::uint64_t path_received_sequence = 0;
  std::uint64_t profile_received_sequence = 0;
  std::int64_t path_stamp_ns = -1;
  std::int64_t profile_stamp_ns = -1;
  bool profile_stamp_known = false;
  bool profile_synced = false;
  bool profile_t0_known = false;
  std::size_t path_size = 0;
  std::size_t profile_size = 0;
  int nearest_index = -1;
  int start_index = -1;
  int configured_start_offset = 2;
  int effective_start_offset = 2;
  std::string reference_mode;
  std::string profile_sync_reason;
  double profile_t0 = 0.0;
  std::string projection_mode = "discrete_offset";
  double lead_s = -1.0;
};

struct ReferenceOptions
{
  std::string projection_mode = "discrete_offset";
  double lead_s = -1.0;
  int search_start_index = -1;
  int search_window_back = kReplayHorizonWindowBack;
  int search_window_ahead = kReplayHorizonWindowAhead;
  bool use_exact_projection = false;
  int projected_index = 0;
  double projected_fraction = 0.0;
  double speed_scale = 1.0;
};

struct ReferenceInput
{
  std::vector<std::array<double, 3>> path;      // [x, y, psi]
  std::vector<std::array<double, 4>> profile;   // [v, ?, r, time]
  std::pair<int, int> path_stamp{-1, -1};
  std::pair<int, int> profile_stamp{-1, -1};
  std::uint64_t path_sequence = 0;
  std::uint64_t profile_sequence = 0;
};

Eigen::MatrixXd build_frozen_reference(
  const Vector6d & current_state, const ReferenceInput & input,
  int N, double dt, int offset, double cruise,
  ReferenceMetadata * evidence = nullptr);

Eigen::MatrixXd build_frozen_reference(
  const Vector6d & current_state, const ReferenceInput & input,
  int N, double dt, int offset, double cruise,
  const ReferenceOptions & options,
  ReferenceMetadata * evidence = nullptr);

struct ReferenceCache
{
  std::vector<double> xs;
  std::vector<double> ys;
  std::vector<double> psis;
  std::vector<double> vs;
  std::vector<double> rs;
  std::vector<double> arcs;
  std::vector<double> times;
  bool has_synced_profile = false;
  std::vector<double> kappas;
  std::vector<double> kappa_ahead;

  bool empty() const noexcept {return xs.empty();}
  std::size_t size() const noexcept {return xs.size();}

  static ReferenceCache build(
    const ReferenceInput & ref,
    double cruise_fallback = 0.6,
    double curvature_lookahead_m = 0.6);
};

Eigen::Matrix<double, 6, kNmpcN + 1> build_frozen_reference_cached(
  const Vector6d & current_state,
  const ReferenceCache & cache,
  double dt,
  int offset,
  double cruise,
  const ReferenceOptions & options,
  ReferenceMetadata * evidence = nullptr);

int advance_progress(
  const ReferenceCache & cache,
  double x,
  double y,
  int prev_idx,
  int window = 8,
  double gate_m = 1.0);

std::pair<double, double> compute_path_geometry_errors(
  const Vector6d & state6,
  const ReferenceCache & cache,
  int prog_idx) noexcept;

}  // namespace usv_nmpc_controller
