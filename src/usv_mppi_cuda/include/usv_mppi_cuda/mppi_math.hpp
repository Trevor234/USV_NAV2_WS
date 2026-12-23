#pragma once

#include <cmath>

#include "usv_mppi_cuda/mppi_types.hpp"

#ifdef __CUDACC__
#define USV_MPPI_HD __host__ __device__
#else
#define USV_MPPI_HD
#endif

namespace usv_mppi_cuda
{
USV_MPPI_HD inline float minValue(float a, float b) {return a < b ? a : b;}
USV_MPPI_HD inline float maxValue(float a, float b) {return a > b ? a : b;}
USV_MPPI_HD inline float clamp(float value, float low, float high)
{
  return minValue(maxValue(value, low), high);
}

USV_MPPI_HD inline float square(float value) {return value * value;}
USV_MPPI_HD inline float angle(float value)
{
  if (value > pi || value < -pi) {
    return remainderf(value, 2.0f * pi);
  }
  return value;
}

USV_MPPI_HD inline float effectiveSpeedCeiling(const Settings & c, float speed_limit, bool override_enabled)
{
  const auto & l = c.lag;
  const float ceiling = (override_enabled && l.max_override_speed > l.vx_max) ?
    l.max_override_speed : l.vx_max;
  return maxValue(l.vx_min, minValue(ceiling, speed_limit));
}

USV_MPPI_HD inline Control project(
  const Settings & c, Control requested, Control previous, float dt, float speed_limit,
  bool speed_limit_override = false)
{
  if (c.model == MotionModel::fossen_3dof) {
    const auto & f = c.fossen;
    const float step = f.dT_max * dt;
    return {
      clamp(clamp(requested.a, previous.a - step, previous.a + step),
        -f.T_max_reverse, f.T_max_forward),
      clamp(clamp(requested.b, previous.b - step, previous.b + step),
        -f.T_max_reverse, f.T_max_forward)};
  }
  const auto & l = c.lag;
  const float ceiling = (speed_limit_override && l.max_override_speed > l.vx_max) ?
    l.max_override_speed : l.vx_max;
  const float upper = maxValue(l.vx_min, minValue(ceiling, speed_limit));
  // When a new external limit arrives below the current command, decelerate
  // at the configured rate until the new limit is reachable.
  const float rate_low = maxValue(l.vx_min, previous.a + l.ax_min_cmd * dt);
  const float rate_high = maxValue(rate_low, minValue(maxValue(ceiling, previous.a), previous.a + l.ax_max_cmd * dt));
  return {
    clamp(clamp(requested.a, l.vx_min, upper), rate_low, rate_high),
    clamp(requested.b, maxValue(-l.wz_max, previous.b - l.az_max_cmd * dt),
      minValue(l.wz_max, previous.b + l.az_max_cmd * dt))};
}

struct Acceleration
{
  float u, v, r;
};

USV_MPPI_HD inline Acceleration fossenAcceleration(
  const FossenParameters & f, const State & s, Control thrust)
{
  const float mx = f.mass - f.Xu_dot;
  const float my = f.mass - f.Yv_dot;
  const float myr = f.mass * f.xg - f.Yr_dot;
  const float mry = f.mass * f.xg - f.Nv_dot;
  const float mr = f.Iz - f.Nr_dot;
  const float px = mx * s.u;
  const float py = my * s.v + myr * s.r;
  // -C(nu)nu for combined rigid-body and added-mass momentum.
  const float x = thrust.a + thrust.b + py * s.r +
    (f.Xu + f.Xuu * fabsf(s.u)) * s.u;
  const float y = -px * s.r + (f.Yv + f.Yvv * fabsf(s.v)) * s.v +
    (f.Yr + f.Yrr * fabsf(s.r)) * s.r;
  const float n = f.d_thruster * (thrust.b - thrust.a) + px * s.v - py * s.u +
    (f.Nv + f.Nvv * fabsf(s.v)) * s.v + (f.Nr + f.Nrr * fabsf(s.r)) * s.r;
  const float det = my * mr - myr * mry;
  return {x / mx, (mr * y - myr * n) / det, (my * n - mry * y) / det};
}

USV_MPPI_HD inline void integratePose(
  State & s, float dt, float u, float v, float r)
{
  const float heading = s.psi + 0.5f * dt * r;
  const float c = cosf(heading), sn = sinf(heading);
  s.x += dt * (c * u - sn * v);
  s.y += dt * (sn * u + c * v);
  s.psi = angle(s.psi + dt * r);
}

USV_MPPI_HD inline Acceleration lagAcceleration(
  const LagParameters & l, float u, float r, Control cmd)
{
  return {clamp((cmd.a - u) / l.tau_u, l.ax_min, l.ax_max), 0.0f,
    clamp((cmd.b - r) / l.tau_r, -l.az_max, l.az_max)};
}

USV_MPPI_HD inline State advance(const Settings & c, State s, Control cmd, float dt)
{
  if (c.model == MotionModel::lag_diffdrive) {
    const auto start = lagAcceleration(c.lag, s.u, s.r, cmd);
    const float u = s.u + 0.5f * dt * start.u, r = s.r + 0.5f * dt * start.r;
    const auto mid = lagAcceleration(c.lag, u, r, cmd);
    const float v_mid = -c.sideslip_coeff * maxValue(0.0f, u) * r;
    integratePose(s, dt, u, v_mid, r);
    s.u += dt * mid.u;
    s.r += dt * mid.r;
    s.v = -c.sideslip_coeff * maxValue(0.0f, s.u) * s.r;
    return s;
  }
  const float h = dt / c.fossen_substeps;
  for (int i = 0; i < c.fossen_substeps; ++i) {
    const auto start = fossenAcceleration(c.fossen, s, cmd);
    State mid = s;
    mid.u += 0.5f * h * start.u;
    mid.v += 0.5f * h * start.v;
    mid.r += 0.5f * h * start.r;
    const auto a = fossenAcceleration(c.fossen, mid, cmd);
    integratePose(s, h, mid.u, mid.v, mid.r);
    s.u += h * a.u;
    s.v += h * a.v;
    s.r += h * a.r;
  }
  return s;
}

USV_MPPI_HD inline int mapCost(const CostmapView & map, float x, float y)
{
  if (!map.cells) {
    return 0;
  }
  const float col = (x - map.origin_x) * map.inverse_resolution;
  const float row = (y - map.origin_y) * map.inverse_resolution;
  if (!(col >= 0.0f && col < map.width && row >= 0.0f && row < map.height)) {
    return 255;
  }
  return map.cells[static_cast<std::size_t>(static_cast<int>(row)) * map.width +
    static_cast<int>(col)];
}

USV_MPPI_HD inline int footprintCost(
  const Settings & c, const CostmapView & map, const State & s, float pad = 0.0f)
{
  if (!map.cells) {
    return 0;
  }
  const float cs = cosf(s.psi), sn = sinf(s.psi);
  const float ac = fabsf(cs), as = fabsf(sn);
  const float inv = map.inverse_resolution;
  const float l = c.half_length + pad, w = c.half_beam + pad;
  const float cx = (s.x - map.origin_x) * inv, cy = (s.y - map.origin_y) * inv;
  const float ex = (l * ac + w * as) * inv, ey = (l * as + w * ac) * inv;
  if (!(cx - ex > 0.0f && cy - ey > 0.0f &&
        cx + ex < map.width && cy + ey < map.height)) {
    return 255;
  }
  const int x0 = static_cast<int>(ceilf(cx - ex)) - 1;
  const int y0 = static_cast<int>(ceilf(cy - ey)) - 1;
  const int x1 = static_cast<int>(floorf(cx + ex));
  const int y1 = static_cast<int>(floorf(cy + ey));
  const float cell_projection = 0.5f * (ac + as);
  int highest = 0;
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const float dx = x + 0.5f - cx, dy = y + 0.5f - cy;
      if (fabsf(cs * dx + sn * dy) > l * inv + cell_projection ||
          fabsf(-sn * dx + cs * dy) > w * inv + cell_projection) {
        continue;
      }
      const int cell = map.cells[static_cast<std::size_t>(y) * map.width + x];
      highest = cell > highest ? cell : highest;
      if (highest >= 253) {
        return highest;
      }
    }
  }
  return highest;
}

USV_MPPI_HD inline int sweptFootprintCost(
  const Settings & c, const CostmapView & map, const State & a, const State & b)
{
  // Conservative enclosure for linear position and shortest-angle yaw
  // interpolation between model states, not a measured physical sweep.
  const float dpsi = angle(b.psi - a.psi);
  State midpoint = a;
  midpoint.x += 0.5f * (b.x - a.x);
  midpoint.y += 0.5f * (b.y - a.y);
  midpoint.psi += 0.5f * dpsi;
  const float radius = hypotf(c.half_length, c.half_beam);
  const float pad = 0.5f * (hypotf(b.x - a.x, b.y - a.y) + radius * fabsf(dpsi));
  return footprintCost(c, map, midpoint, pad);
}

struct PathMatch
{
  float distance_sq, progress, heading;
};

USV_MPPI_HD inline PathMatch matchPath(
  const ReferencePath & path, const State & s, int & cursor, bool initial = false)
{
  if (path.size == 1) {
    const auto & p = path.points[0];
    return {square(s.x - p.x) + square(s.y - p.y), p.s, path.goal.psi};
  }
  PathMatch best{1.e30f, 0.0f, 0.0f};
  const int last = path.size - 2;
  const int begin = initial ? 0 : (cursor > 2 ? cursor - 2 : 0);
  const int end = initial || cursor + 5 > last ? last : cursor + 5;
  for (int i = begin; i <= end; ++i) {
    const auto & p = path.points[i];
    const float x = s.x - p.x, y = s.y - p.y;
    const float t = clamp((x * p.dx + y * p.dy) * p.inverse_length_sq, 0.0f, 1.0f);
    const auto & next = path.points[i + 1];
    const float d = t == 1.0f ? square(s.x - next.x) + square(s.y - next.y) :
      square(x - t * p.dx) + square(y - t * p.dy);
    if (d < best.distance_sq) {
      const float heading = t == 1.0f ? next.heading :
        angle(p.heading + t * angle(next.heading - p.heading));
      best = {d, p.s + t * (next.s - p.s), heading};
      cursor = i;
    }
  }
  return best;
}

USV_MPPI_HD inline float approachSpeed(const Settings & c, const Problem & p, float distance)
{
  const float base_cruise = p.speed_limit_override ?
    effectiveSpeedCeiling(c, p.speed_limit, true) : minValue(p.speed_limit, c.cruise_speed);
  const float target_cruise = minValue(base_cruise, p.curvature_speed_cap);
  const float linear_target = target_cruise * clamp(distance / c.approach_distance, 0.0f, 1.0f);
  const float min_target = minValue(target_cruise, c.min_approach_speed);
  if (c.approach_stop_distance > 1.e-4f && distance < c.approach_stop_distance) {
    const float taper = clamp(distance / c.approach_stop_distance, 0.0f, 1.0f);
    return minValue(target_cruise, maxValue(linear_target, min_target * taper));
  }
  return minValue(target_cruise, maxValue(min_target, linear_target));
}

USV_MPPI_HD inline float criticCost(
  const Settings & c, const Problem & p, const State & s, Control command,
  Control prior, PathMatch match, float desired_progress, int cell)
{
  const float d = sqrtf(square(s.x - p.path.goal.x) + square(s.y - p.path.goal.y));
  const float rem_s = maxValue(0.0f, p.path.total_remaining_s - match.progress);
  const float d_eff = maxValue(d, rem_s);
  const float target = approachSpeed(c, p, d_eff);
  const float near = 1.0f - clamp(d_eff / c.approach_distance, 0.0f, 1.0f);
  const float angle_blend = p.ignore_goal_angle ? 0.0f : square(near);
  const float control_scale = c.model == MotionModel::fossen_3dof ? 0.04f : 1.0f;
  const float inflation = minValue(static_cast<float>(cell), 252.0f) / 252.0f;
  float align_loss = match.distance_sq;
  if (c.path_align_huber_delta > 0.0f) {
    const float delta_sq = square(c.path_align_huber_delta);
    align_loss = 2.0f * delta_sq * (sqrtf(1.0f + match.distance_sq / delta_sq) - 1.0f);
  }
  float track_heading = s.psi;
  if (s.u > 0.3f && fabsf(s.v) > 1.e-5f) {
    const float cog_blend = clamp((s.u - 0.3f) / 0.3f, 0.0f, 1.0f);
    track_heading = angle(s.psi + cog_blend * atan2f(s.v, s.u));
  }
  // If the boat has overshot the end of the path while still outside the stop core,
  // align path_angle toward the goal bearing rather than locking onto a stale backward tangent.
  const float ref_heading = (rem_s <= 0.05f && d > maxValue(c.approach_stop_distance, 0.5f)) ?
    atan2f(p.path.goal.y - s.y, p.path.goal.x - s.x) : match.heading;
  return c.costmap_weight * inflation +
         c.path_align_weight * align_loss +
         c.path_follow_weight * maxValue(0.0f, desired_progress - match.progress) +
         c.path_angle_weight * (1.0f - angle_blend) * square(angle(track_heading - ref_heading)) +
         c.goal_weight * near * (0.25f * square(d) + square(s.u - target)) +
         c.goal_angle_weight * angle_blend * square(angle(s.psi - p.path.goal.psi)) +
         c.forward_weight * square(maxValue(0.0f, 0.8f * target - s.u)) +
         4.0f * c.forward_weight * square(maxValue(0.0f, s.u - target)) +
         c.rate_weight * (square((command.a - prior.a) * control_scale) +
         square((command.b - prior.b) * control_scale)) +
         c.effort_weight * (square(command.a * control_scale) + square(command.b * control_scale));
}

USV_MPPI_HD inline Control normalPair(std::uint32_t radius_bits, std::uint32_t angle_bits)
{
  constexpr float unit = 0x1p-32f;
  const float radius = sqrtf(-2.0f * logf((static_cast<float>(radius_bits) + 0.5f) * unit));
  const float theta = (static_cast<float>(angle_bits) + 0.5f) * (2.0f * pi * unit);
  return {radius * sinf(theta), radius * cosf(theta)};
}

USV_MPPI_HD inline Control correlatedNoise(
  const Settings & c, Control last, Control draw, float gain)
{
  return {c.noise_corr_rho * last.a + gain * c.noise_std.a * draw.a,
    c.noise_corr_rho * last.b + gain * c.noise_std.b * draw.b};
}

USV_MPPI_HD inline Control candidate(
  int k, int t, const Control * nominal, const Control * guide, const Control * noise, int batch)
{
  if (k == 0) {return nominal[t];}
  if (k == 1) {return guide[t];}
  if (k == 2) {return {};}
  const Control z = noise[static_cast<std::size_t>(t) * batch + k];
  const Control center = k % 2 ? nominal[t] : guide[t];
  return {center.a + z.a, center.b + z.b};
}

USV_MPPI_HD inline SampleScore rollout(
  const Settings & c, const Problem & p, Control previous, int sample,
  const Control * nominal, const Control * guide, const Control * noise,
  const Control * fixed = nullptr, State * trace = nullptr)
{
  State s = p.state;
  int cursor = 0;
  const float initial_progress = matchPath(p.path, s, cursor, true).progress;
  const float initial_distance =
    sqrtf(square(s.x - p.path.goal.x) + square(s.y - p.path.goal.y));
  const float initial_d_eff = maxValue(
    initial_distance, maxValue(0.0f, p.path.total_remaining_s - initial_progress));
  const float progress_step = c.model_dt * approachSpeed(c, p, initial_d_eff);
  const float path_end = p.path.points[p.path.size - 1].s;
  if (trace) {trace[0] = s;}
  float running_cost = 0.0f;
  int collisions = 0;
  for (int t = 0; t < c.time_steps; ++t) {
    const auto desired = fixed ? fixed[t] : candidate(sample, t, nominal, guide, noise, c.batch_size);
    const auto control = project(
      c, desired, previous, t ? c.model_dt : c.control_dt, p.speed_limit, p.speed_limit_override);
    const State prior = s;
    s = advance(c, s, control, c.model_dt);
    const int cell = sweptFootprintCost(c, p.map, prior, s);
    collisions += cell >= 253;
    const auto match = matchPath(p.path, s, cursor);
    const float desired_progress = minValue(path_end, initial_progress + (t + 1) * progress_step);
    running_cost += criticCost(c, p, s, control, previous, match, desired_progress, cell);
    previous = control;
    if (trace) {trace[t + 1] = s;}
  }
  return {static_cast<double>(running_cost / c.time_steps) + c.collision_cost * collisions,
    collisions};
}

}  // namespace usv_mppi_cuda

namespace usv_mppi_cuda
{
struct Reduction
{
  double cost;
  int best, collided;
};

USV_MPPI_HD inline Reduction merge(Reduction a, Reduction b)
{
  const bool take_b = b.cost < a.cost || (b.cost == a.cost && b.best < a.best);
  return {take_b ? b.cost : a.cost, take_b ? b.best : a.best, a.collided + b.collided};
}

USV_MPPI_HD inline double weight(double cost, double minimum, float temperature)
{
  return exp((minimum - cost) / static_cast<double>(temperature));
}

struct WeightedControl
{
  double a{}, b{}, weight{};
};

USV_MPPI_HD inline WeightedControl sum(WeightedControl a, WeightedControl b)
{
  return {a.a + b.a, a.b + b.b, a.weight + b.weight};
}

USV_MPPI_HD inline Control normalized(WeightedControl value)
{
  return {static_cast<float>(value.a / value.weight), static_cast<float>(value.b / value.weight)};
}

USV_MPPI_HD inline void finalizeSequence(
  const Settings & c, const Problem & p, Control previous, int best,
  const Control * nominal, const Control * guide, const Control * noise,
  const Control * weighted, Control * selected)
{
  Control last = previous;
  for (int t = 0; t < c.time_steps; ++t) {
    const Control before = weighted[t > 0 ? t - 1 : t];
    const Control after = weighted[t + 1 < c.time_steps ? t + 1 : t];
    const Control smooth{0.15f * (before.a + after.a) + 0.70f * weighted[t].a,
      0.15f * (before.b + after.b) + 0.70f * weighted[t].b};
    last = project(
      c, smooth, last, t ? c.model_dt : c.control_dt, p.speed_limit, p.speed_limit_override);
    selected[t] = last;
  }
  if (rollout(c, p, previous, 0, nullptr, nullptr, nullptr, selected).collisions == 0) {
    return;
  }
  // A weighted mean can cut the corner between two safe sampled routes.
  last = previous;
  for (int t = 0; t < c.time_steps; ++t) {
    last = project(c, candidate(best, t, nominal, guide, noise, c.batch_size), last,
      t ? c.model_dt : c.control_dt, p.speed_limit, p.speed_limit_override);
    selected[t] = last;
  }
}

USV_MPPI_HD inline void shiftControlSequence(
  const Settings & c, const Control * selected, Control * nominal)
{
  const float fraction = c.control_dt / c.model_dt;
  for (int t = 0; t < c.time_steps; ++t) {
    const Control from = selected[t];
    const Control to = selected[t + 1 < c.time_steps ? t + 1 : t];
    nominal[t] = {from.a + fraction * (to.a - from.a), from.b + fraction * (to.b - from.b)};
  }
}
}  // namespace usv_mppi_cuda
