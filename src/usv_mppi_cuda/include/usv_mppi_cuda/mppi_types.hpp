#pragma once

#include <cstddef>
#include <cstdint>

namespace usv_mppi_cuda
{
constexpr int max_path_points = 128;
constexpr int max_time_steps = 256;
constexpr int reduction_lanes = 128;
constexpr float pi = 3.14159265358979323846f;

enum class MotionModel {lag_diffdrive, fossen_3dof};

struct State
{
  float x{}, y{}, psi{}, u{}, v{}, r{};
};

struct Control
{
  float a{}, b{};  // Surge/yaw setpoints or port/starboard force.
};

struct LagParameters
{
  float vx_min{0.0f}, vx_max{0.8f}, wz_max{0.5f};
  float max_override_speed{0.0f};
  float ax_min{-1.3f}, ax_max{1.3f}, az_max{1.25f};
  float ax_min_cmd{-0.65f}, ax_max_cmd{0.6f}, az_max_cmd{0.7f};
  float tau_u{0.8f}, tau_r{0.40f};
};

struct FossenParameters
{
  float mass{14.2f}, Iz{2.13f}, xg{0.12f}, d_thruster{0.25f};
  float Xu_dot{-2.0f}, Yv_dot{-8.0f}, Yr_dot{0.0f}, Nv_dot{-0.363545f}, Nr_dot{-3.41f};
  float Xu{-2.272063f}, Yv{-2.629019f}, Yr{0.0f}, Nv{0.0f}, Nr{-3.105f};
  float Xuu{-11.571784f}, Yvv{-0.05f}, Yrr{0.0f}, Nvv{0.0f}, Nrr{-0.71f};
  float T_max_forward{25.0f}, T_max_reverse{25.0f}, dT_max{80.0f};
};

struct Settings
{
  MotionModel model{MotionModel::lag_diffdrive};
  LagParameters lag;
  FossenParameters fossen;
  int batch_size{};  // Zero selects the backend default.
  int time_steps{40}, iteration_count{1}, fossen_substeps{4};
  std::uint64_t seed{42};
  float model_dt{0.1f}, control_dt{0.05f}, temperature{0.3f}, noise_corr_rho{0.6f};
  Control noise_std{0.25f, 0.28f};
  float cruise_speed{0.6f}, lookahead{1.6f}, approach_distance{2.5f};
  float lookahead_time{1.8f}, min_lookahead{1.6f}, max_lookahead{4.0f};
  float min_approach_speed{0.25f}, approach_stop_distance{0.5f};
  float path_align_huber_delta{1.0f};
  float sideslip_coeff{0.35f};
  bool curvature_speed_limit_enabled{true};
  float lat_accel_max{0.38f}, curvature_wz_margin{0.80f}, min_curvature_speed{0.50f};
  float curvature_decel_mps2{0.30f}, curvature_react_time_s{0.75f};
  float half_length{0.60f}, half_beam{0.30f};
  float costmap_weight{2.5f}, path_align_weight{8.0f}, path_follow_weight{5.0f};
  float path_angle_weight{2.5f}, goal_weight{4.0f}, goal_angle_weight{2.0f};
  float forward_weight{2.0f}, rate_weight{0.15f}, effort_weight{0.08f};
  double collision_cost{1e6};
};

struct ReferencePoint
{
  float x{}, y{}, s{};
  float dx{}, dy{}, inverse_length_sq{}, heading{}, kappa{};
};

struct ReferencePath
{
  ReferencePoint points[max_path_points]{};
  int size{};
  float total_remaining_s{};
  State goal;
};

struct CostmapView
{
  const unsigned char * cells{};
  int width{}, height{};
  float origin_x{}, origin_y{}, inverse_resolution{};
};

struct Problem
{
  State state;
  ReferencePath path;
  CostmapView map;
  float speed_limit{1.e6f};
  bool speed_limit_override{false};
  bool ignore_goal_angle{false};
  float curvature_speed_cap{1.e6f};
};

struct SampleScore
{
  double cost{};
  int collisions{};
};

struct Solution
{
  Control command;
  State next;
  double min_cost{};
  double collision_ratio{};
  double ess{};
  float curvature_speed_cap{1.e6f};
  bool valid{};
};

}  // namespace usv_mppi_cuda
