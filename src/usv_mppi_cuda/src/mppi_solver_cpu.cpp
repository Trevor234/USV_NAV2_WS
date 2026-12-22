#include "usv_mppi_cuda/mppi_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "usv_mppi_cuda/mppi_math.hpp"

namespace usv_mppi_cuda
{
#ifdef USV_MPPI_USE_CUDA
bool cudaDevicePresent();
std::unique_ptr<MppiSolver> makeCudaSolver(Settings settings, std::size_t max_map_cells);
#endif

namespace
{
void validate(const Settings & c)
{
  const auto & l = c.lag;
  const auto & f = c.fossen;
  const float my = f.mass - f.Yv_dot, mr = f.Iz - f.Nr_dot;
  const float coupling = f.mass * f.xg - 0.5f * (f.Yr_dot + f.Nv_dot);
  const float values[] = {
    c.model_dt, c.control_dt, c.temperature, c.noise_corr_rho, c.noise_std.a, c.noise_std.b,
    c.cruise_speed, c.lookahead, c.approach_distance, c.lookahead_time, c.min_lookahead,
    c.max_lookahead, c.min_approach_speed, c.approach_stop_distance, c.path_align_huber_delta,
    c.sideslip_coeff, c.lat_accel_max, c.curvature_wz_margin, c.min_curvature_speed,
    c.curvature_decel_mps2, c.curvature_react_time_s, c.half_length, c.half_beam,
    c.costmap_weight, c.path_align_weight, c.path_follow_weight, c.path_angle_weight,
    c.goal_weight, c.goal_angle_weight, c.forward_weight, c.rate_weight, c.effort_weight,
    l.vx_min, l.vx_max, l.max_override_speed, l.wz_max, l.ax_min, l.ax_max, l.az_max, l.ax_min_cmd,
    l.ax_max_cmd, l.az_max_cmd, l.tau_u, l.tau_r, f.mass, f.Iz, f.xg, f.d_thruster,
    f.Xu_dot, f.Yv_dot, f.Yr_dot, f.Nv_dot, f.Nr_dot, f.Xu, f.Xuu, f.Yv, f.Yr,
    f.Yvv, f.Yrr, f.Nv, f.Nr, f.Nvv, f.Nrr, f.T_max_forward, f.T_max_reverse, f.dT_max};
  if (!std::all_of(std::begin(values), std::end(values), [](float v) {return std::isfinite(v);}) ||
    c.batch_size < 3 || c.batch_size > 65536 || c.time_steps < 2 || c.time_steps > max_time_steps ||
    c.iteration_count < 1 || c.iteration_count > 16 || c.fossen_substeps < 1 ||
    c.fossen_substeps > 32 || c.control_dt <= 0 || c.model_dt < c.control_dt ||
    c.temperature <= 0 || std::abs(c.noise_corr_rho) >= 1 || c.noise_std.a < 0 ||
    c.noise_std.b < 0 || c.cruise_speed <= 0 || c.lookahead <= 0 || c.approach_distance <= 0 ||
    c.lookahead_time < 0 || c.min_lookahead <= 0 || c.max_lookahead < c.min_lookahead ||
    c.min_approach_speed < 0 || c.approach_stop_distance < 0 || c.path_align_huber_delta < 0 ||
    c.sideslip_coeff < 0 || c.lat_accel_max <= 0 || c.curvature_wz_margin <= 0 ||
    c.curvature_wz_margin > 1.0f || c.min_curvature_speed < 0 ||
    c.curvature_decel_mps2 <= 0 || c.curvature_react_time_s < 0 ||
    c.half_length <= 0 || c.half_beam <= 0 || !std::isfinite(c.collision_cost) ||
    c.collision_cost <= 0 || l.vx_min > 0 || l.vx_max <= 0 || l.max_override_speed < 0 ||
    l.wz_max <= 0 ||
    l.ax_min >= 0 || l.ax_min_cmd >= 0 || l.ax_max <= 0 || l.ax_max_cmd <= 0 ||
    l.az_max <= 0 || l.az_max_cmd <= 0 || l.tau_u <= 0 || l.tau_r <= 0 ||
    f.d_thruster <= 0 || f.T_max_forward <= 0 || f.T_max_reverse <= 0 || f.dT_max <= 0 ||
    f.mass <= 0 || f.Iz <= 0 || f.mass - f.Xu_dot <= 0 || my <= 0 || my * mr <= coupling * coupling)
  {
    throw std::invalid_argument("Invalid USV MPPI solver configuration");
  }
}

float computeCurvatureSpeedCap(const Settings & c, const Problem & p, float ref_speed)
{
  const float ceiling = effectiveSpeedCeiling(c, p.speed_limit, p.speed_limit_override);
  if (!c.curvature_speed_limit_enabled || c.model != MotionModel::lag_diffdrive ||
    p.path.size < 7 || p.path.points[p.path.size - 1].s < 2.0f)
  {
    return ceiling;
  }
  const float u_ref = std::max(0.0f, ref_speed);
  const float react_dist = c.curvature_react_time_s * u_ref;
  float cap = ceiling;
  for (int i = 0; i < p.path.size; ++i) {
    const float kappa = p.path.points[i].kappa;
    if (kappa <= 1.e-4f) {continue;}
    const float u_lat = std::sqrt(c.lat_accel_max / kappa);
    const float u_wz = (c.curvature_wz_margin * c.lag.wz_max) / kappa;
    const float u_pt = std::max(c.min_curvature_speed, std::min(u_lat, u_wz));
    const float brake_s = std::max(0.0f, p.path.points[i].s - react_dist);
    const float u_env = std::sqrt(u_pt * u_pt + 2.0f * c.curvature_decel_mps2 * brake_s);
    cap = std::min(cap, u_env);
  }
  // Outer min guarantees curvature limiting never raises an external lower speed limit.
  return std::min(ceiling, cap);
}

std::array<std::uint32_t, 4> philox(
  std::uint64_t counter, std::uint32_t sample, std::uint64_t seed)
{
  // Philox4x32-10 (Salmon et al., SC11). Match cuRAND's mapping of a sample
  // to a subsequence and its four interleaved draws per counter block.
  std::array<std::uint32_t, 4> words{
    static_cast<std::uint32_t>(counter), static_cast<std::uint32_t>(counter >> 32), sample, 0};
  auto low_key = static_cast<std::uint32_t>(seed);
  auto high_key = static_cast<std::uint32_t>(seed >> 32);
  for (int round = 0; round < 10; ++round) {
    const std::uint64_t a = 0xd2511f53ULL * words[0];
    const std::uint64_t b = 0xcd9e8d57ULL * words[2];
    words = {static_cast<std::uint32_t>(b >> 32) ^ words[1] ^ low_key,
      static_cast<std::uint32_t>(b), static_cast<std::uint32_t>(a >> 32) ^ words[3] ^ high_key,
      static_cast<std::uint32_t>(a)};
    low_key += 0x9e3779b9U;
    high_key += 0xbb67ae85U;
  }
  return words;
}

class CpuSolver final : public MppiSolver
{
public:
  CpuSolver(Settings settings, std::size_t max_map_cells)
  : MppiSolver(settings, 1024, max_map_cells),
    noise_(static_cast<std::size_t>(settings_.batch_size) * settings_.time_steps),
    partial_(static_cast<std::size_t>(settings_.time_steps) * reduction_lanes) {}

  const char * backend() const override {return "cpu";}

private:
  void iterate(const Problem & p, const Control * noise) override
  {
    const auto & c = settings_;
    if (!noise) {
      const float rho = c.noise_corr_rho;
      const float innovation = std::sqrt(1.0f - rho * rho);
      for (int k = 0; k < c.batch_size; ++k) {
        Control last{};
        auto words = philox(draw_offset_ / 2, k, c.seed);
        for (int t = 0; t < c.time_steps; ++t) {
          const auto pair = draw_offset_ + t;
          const int word = (pair % 2) * 2;
          if (t && word == 0) {words = philox(pair / 2, k, c.seed);}
          last = correlatedNoise(c, last, normalPair(words[word], words[word + 1]),
            t ? innovation : 1.0f);
          noise_[static_cast<std::size_t>(t) * c.batch_size + k] = last;
        }
      }
      draw_offset_ += c.time_steps;
      noise = noise_.data();
    }

    Reduction lanes[reduction_lanes];
    for (int i = 0; i < reduction_lanes; ++i) {
      Reduction result{std::numeric_limits<double>::infinity(), c.batch_size, 0};
      for (int k = i; k < c.batch_size; k += reduction_lanes) {
        const auto score = rollout(c, p, previous_, k, nominal_.data(), guide_.data(), noise);
        scores_[k] = score;
        result = merge(result, {score.cost, k, score.collisions > 0});
      }
      lanes[i] = result;
    }
    // Match CUDA's two-stage shuffle order (within warps, then across warps).
    for (int step = 16; step; step /= 2) {
      for (int i = 0; i < reduction_lanes; ++i) {
        if (i % 32 < step) {lanes[i] = merge(lanes[i], lanes[i + step]);}
      }
    }
    for (int step = reduction_lanes / 64; step; step /= 2) {
      for (int i = 0; i < step; ++i) {
        lanes[i * 32] = merge(lanes[i * 32], lanes[(i + step) * 32]);
      }
    }
    const auto best = lanes[0];

    std::fill(partial_.begin(), partial_.end(), WeightedControl{});
    for (int k = 0; k < c.batch_size; ++k) {
      const auto w = weight(scores_[k].cost, best.cost, c.temperature);
      if (w == 0) {continue;}
      auto * row = partial_.data() + (k % reduction_lanes) * c.time_steps;
      Control last = previous_;
      for (int t = 0; t < c.time_steps; ++t) {
        last = project(c, candidate(k, t, nominal_.data(), guide_.data(), noise, c.batch_size),
          last, t ? c.model_dt : c.control_dt, p.speed_limit, p.speed_limit_override);
        row[t] = sum(row[t], {w * last.a, w * last.b, w});
      }
    }
    for (int t = 0; t < c.time_steps; ++t) {
      WeightedControl values[reduction_lanes];
      for (int i = 0; i < reduction_lanes; ++i) {
        values[i] = partial_[i * c.time_steps + t];
      }
      for (int step = 16; step; step /= 2) {
        for (int i = 0; i < reduction_lanes; ++i) {
          if (i % 32 < step) {values[i] = sum(values[i], values[i + step]);}
        }
      }
      for (int step = reduction_lanes / 64; step; step /= 2) {
        for (int i = 0; i < step; ++i) {
          values[i * 32] = sum(values[i * 32], values[(i + step) * 32]);
        }
      }
      weighted_[t] = normalized(values[0]);
    }
    finalizeSequence(c, p, previous_, best.best, nominal_.data(), guide_.data(), noise,
      weighted_.data(), selected_.data());
    shiftControlSequence(c, selected_.data(), next_nominal_.data());
  }

  std::vector<Control> noise_;
  std::vector<WeightedControl> partial_;
  std::array<Control, max_time_steps> weighted_{};
  std::uint64_t draw_offset_{};
};
}  // namespace

void preparePath(ReferencePath & path)
{
  if (path.size < 1 || path.size > max_path_points) {
    throw std::invalid_argument("Invalid reference path length");
  }
  path.points[0].s = 0.0f;
  float previous_heading = path.goal.psi;
  for (int i = 0; i + 1 < path.size; ++i) {
    auto & a = path.points[i];
    auto & b = path.points[i + 1];
    a.dx = b.x - a.x;
    a.dy = b.y - a.y;
    const float length_sq = square(a.dx) + square(a.dy);
    a.inverse_length_sq = length_sq > 0 ? 1.0f / length_sq : 0.0f;
    const float heading = length_sq > 0 ? std::atan2(a.dy, a.dx) : previous_heading;
    a.heading = i == 0 ? heading : angle(previous_heading + 0.5f * angle(heading - previous_heading));
    previous_heading = heading;
    b.s = a.s + std::sqrt(length_sq);
  }
  path.points[path.size - 1].heading = previous_heading;
  const float local_end = path.points[path.size - 1].s;
  if (!std::isfinite(path.total_remaining_s) || path.total_remaining_s < local_end) {
    path.total_remaining_s = local_end;
  }
  for (int i = 0; i < path.size; ++i) {
    path.points[i].kappa = 0.0f;
  }
  // Use a +/-3-point (~1.5 m) chord-span central difference so 5 deg HybridAStar
  // heading discretization does not produce spurious curvature spikes.
  if (path.size >= 7 && local_end >= 2.0f) {
    constexpr int kSpan = 3;
    for (int i = kSpan; i + kSpan < path.size; ++i) {
      const float ds = path.points[i + kSpan].s - path.points[i - kSpan].s;
      if (ds > 1.e-3f) {
        const float dtheta = std::abs(
          angle(path.points[i + kSpan].heading - path.points[i - kSpan].heading));
        path.points[i].kappa = dtheta / ds;
      }
    }
    for (int i = 0; i < kSpan; ++i) {
      path.points[i].kappa = path.points[kSpan].kappa;
    }
    for (int i = path.size - kSpan; i < path.size; ++i) {
      path.points[i].kappa = path.points[path.size - 1 - kSpan].kappa;
    }
  }
}

MotionModel parseMotionModel(const std::string & value)
{
  if (value == "lag_diffdrive") {return MotionModel::lag_diffdrive;}
  if (value == "fossen_3dof") {return MotionModel::fossen_3dof;}
  throw std::invalid_argument("Unknown USV MPPI motion model: " + value);
}

const char * motionModelName(MotionModel model)
{
  return model == MotionModel::lag_diffdrive ? "lag_diffdrive" : "fossen_3dof";
}

bool cudaAvailable()
{
#ifdef USV_MPPI_USE_CUDA
  return cudaDevicePresent();
#else
  return false;
#endif
}

std::unique_ptr<MppiSolver> makeSolver(
  Settings settings, const std::string & backend, std::size_t max_map_cells)
{
  if (backend != "auto" && backend != "cpu" && backend != "cuda") {
    throw std::invalid_argument("Unknown USV MPPI backend: " + backend);
  }
#ifdef USV_MPPI_USE_CUDA
  if (backend == "cuda" || (backend == "auto" && cudaAvailable())) {
    return makeCudaSolver(settings, max_map_cells);
  }
#endif
  if (backend == "cuda") {
    throw std::runtime_error("USV MPPI CUDA backend is unavailable");
  }
  return std::make_unique<CpuSolver>(settings, max_map_cells);
}

MppiSolver::MppiSolver(Settings settings, int default_batch, std::size_t max_map_cells)
: settings_(settings), max_map_cells_(max_map_cells)
{
  if (settings_.batch_size == 0) {settings_.batch_size = default_batch;}
  validate(settings_);
  scores_.resize(settings_.batch_size);
}

void MppiSolver::reset()
{
  previous_ = {};
  nominal_.fill({});
}

void MppiSolver::makeGuide(const Problem & p)
{
  const auto & c = settings_;
  State s = p.state;
  Control prior = previous_;
  int cursor = 0;
  for (int t = 0; t < c.time_steps; ++t) {
    const auto projection = matchPath(p.path, s, cursor, t == 0);
    const float distance = std::hypot(s.x - p.path.goal.x, s.y - p.path.goal.y);
    const float rem_s = std::max(0.0f, p.path.total_remaining_s - projection.progress);
    const float d_eff = std::max(distance, rem_s);
    const float target_v = approachSpeed(c, p, d_eff);
    const float l_eff = (c.lookahead_time > 0.0f) ?
      clamp(c.lookahead_time * std::max(s.u, target_v), c.min_lookahead, c.max_lookahead) :
      c.lookahead;
    const auto target = projection.progress + l_eff;
    int end = cursor + 1;
    while (end < p.path.size - 1 && p.path.points[end].s < target) {++end;}
    const auto & b = p.path.points[end < p.path.size ? end : 0];
    float x = b.x, y = b.y;
    if (p.path.size > 1) {
      const auto & a = p.path.points[end - 1];
      const float span = b.s - a.s;
      const float fraction = span > 0 ? clamp((target - a.s) / span, 0.0f, 1.0f) : 0.0f;
      x = a.x + fraction * a.dx;
      y = a.y + fraction * a.dy;
    }
    const float heading = std::atan2(y - s.y, x - s.x);
    const float near = 1.0f - clamp(d_eff / c.approach_distance, 0.0f, 1.0f);
    const float angle_blend = p.ignore_goal_angle ? 0.0f : square(near);
    const float error = angle(heading + angle_blend * angle(p.path.goal.psi - heading) - s.psi);
    const float u = target_v * clamp(1.0f - 0.5f * std::abs(error), 0.25f, 1.0f);
    const float r = clamp(0.8f * error - 0.5f * s.r, -c.lag.wz_max, c.lag.wz_max);
    Control cmd{u, r};
    if (c.model == MotionModel::fossen_3dof) {
      const auto & f = c.fossen;
      const float surge = -(f.Xu + f.Xuu * std::abs(u)) * u + 12.0f * (u - s.u);
      const float yaw = (-(f.Nr + f.Nrr * std::abs(r)) * r + 6.0f * (r - s.r)) / f.d_thruster;
      cmd = {0.5f * (surge - yaw), 0.5f * (surge + yaw)};
    }
    prior = project(
      c, cmd, prior, t ? c.model_dt : c.control_dt, p.speed_limit, p.speed_limit_override);
    guide_[t] = prior;
    s = advance(c, s, prior, c.model_dt);
  }
}

Solution MppiSolver::solve(const Problem & p, const Control * noise, std::size_t size)
{
  const auto & c = settings_;
  if (p.path.size < 1 || p.path.size > max_path_points ||
    (p.map.cells && (p.map.width <= 0 || p.map.height <= 0 || p.map.inverse_resolution <= 0 ||
    static_cast<std::size_t>(p.map.width) * p.map.height > max_map_cells_)) ||
    (noise && size != static_cast<std::size_t>(c.batch_size) * c.time_steps))
  {
    throw std::invalid_argument("Invalid USV MPPI solve inputs");
  }
  Problem solved = p;
  const float ref_speed = (previous_.a > 1.e-3f) ? previous_.a : std::max(0.0f, solved.state.u);
  solved.curvature_speed_cap = std::min(
    solved.curvature_speed_cap, computeCurvatureSpeedCap(c, solved, ref_speed));
  makeGuide(solved);
  for (int i = 0; i < c.iteration_count; ++i) {
    iterate(solved, noise);
    if (i + 1 < c.iteration_count) {
      std::copy_n(selected_.begin(), c.time_steps, nominal_.begin());
    }
  }
  const auto final = rollout(
    c, solved, previous_, 0, nullptr, nullptr, nullptr, selected_.data(), trajectory_.data());
  Reduction best{std::numeric_limits<double>::infinity(), c.batch_size, 0};
  for (int k = 0; k < c.batch_size; ++k) {
    const auto & score = scores_[k];
    best = merge(best, {score.cost, k, score.collisions > 0});
  }
  double sum_w = 0.0, sum_w2 = 0.0;
  for (int k = 0; k < c.batch_size; ++k) {
    const double w = weight(scores_[k].cost, best.cost, c.temperature);
    sum_w += w;
    sum_w2 += w * w;
  }
  const double ess = sum_w2 > 0.0 ? (sum_w * sum_w / sum_w2) : 0.0;
  const bool valid = final.collisions == 0 && std::isfinite(final.cost);
  const auto command = selected_[0];
  if (valid) {
    previous_ = command;
    std::copy_n(next_nominal_.begin(), c.time_steps, nominal_.begin());
  }
  return {command, advance(c, solved.state, command, c.control_dt), best.cost,
    static_cast<double>(best.collided) / c.batch_size, ess, solved.curvature_speed_cap, valid};
}

}  // namespace usv_mppi_cuda
