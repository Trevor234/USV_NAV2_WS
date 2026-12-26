#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "usv_nmpc_controller/nmpc_core.hpp"
#include "usv_nmpc_controller/reference_trajectory.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace
{

struct Stats
{
  double mean = 0.0;
  double p50 = 0.0;
  double p95 = 0.0;
  double p99 = 0.0;
  double max = 0.0;
};

struct RunResult
{
  bool ok = true;
  Stats solve_ms;
  Stats policy_ms;
  double final_cross_track_error_m = 0.0;
  std::string error;
};

double percentile(const std::vector<double> & sorted, double p)
{
  if (sorted.empty()) {
    return 0.0;
  }
  const double pos = p * static_cast<double>(sorted.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
  const std::size_t hi = std::min(lo + 1, sorted.size() - 1);
  const double frac = pos - static_cast<double>(lo);
  return sorted[lo] + (sorted[hi] - sorted[lo]) * frac;
}

Stats summarize(std::vector<double> values)
{
  Stats stats;
  if (values.empty()) {
    return stats;
  }
  std::sort(values.begin(), values.end());
  double sum = 0.0;
  for (double value : values) {
    sum += value;
  }
  stats.mean = sum / static_cast<double>(values.size());
  stats.p50 = percentile(values, 0.50);
  stats.p95 = percentile(values, 0.95);
  stats.p99 = percentile(values, 0.99);
  stats.max = values.back();
  return stats;
}

void print_stats(const char * name, const Stats & stats)
{
  std::cout << "  " << name
            << ": mean=" << stats.mean
            << " p50=" << stats.p50
            << " p95=" << stats.p95
            << " p99=" << stats.p99
            << " max=" << stats.max << '\n';
}

usv_nmpc_controller::ReferenceInput make_reference(double cruise)
{
  const int count = 200;
  const double spacing = 0.25;
  const double radius = 10.0;
  usv_nmpc_controller::ReferenceInput ref;
  ref.path.reserve(static_cast<std::size_t>(count));
  ref.profile.reserve(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    const double s = static_cast<double>(i) * spacing;
    const double theta = s / radius;
    const double x = radius * std::sin(theta);
    const double y = radius * (1.0 - std::cos(theta));
    ref.path.push_back({x, y, theta});
    const double t = s / cruise;
    ref.profile.push_back({cruise, cruise, cruise / radius, t});
  }
  ref.path_stamp = {0, 0};
  ref.profile_stamp = {0, 0};
  ref.path_sequence = 1;
  ref.profile_sequence = 1;
  return ref;
}

double cross_track_error(
  const usv_nmpc_controller::Vector6d & state,
  const usv_nmpc_controller::ReferenceInput & ref)
{
  if (ref.path.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  const double px = state(0);
  const double py = state(1);
  if (ref.path.size() == 1) {
    return std::hypot(px - ref.path[0][0], py - ref.path[0][1]);
  }

  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1 < ref.path.size(); ++i) {
    const double ax = ref.path[i][0];
    const double ay = ref.path[i][1];
    const double bx = ref.path[i + 1][0];
    const double by = ref.path[i + 1][1];
    const double vx = bx - ax;
    const double vy = by - ay;
    const double len2 = vx * vx + vy * vy;
    double t = 0.0;
    if (len2 > 0.0) {
      t = std::clamp(((px - ax) * vx + (py - ay) * vy) / len2, 0.0, 1.0);
    }
    const double dx = px - (ax + t * vx);
    const double dy = py - (ay + t * vy);
    best = std::min(best, std::hypot(dx, dy));
  }
  return best;
}

RunResult run_case(bool ppo_enabled, int iters)
{
  RunResult result;
  usv_nmpc_controller::NmpcConfig cfg;
  cfg.ppo_enabled = ppo_enabled;
  usv_nmpc_controller::NmpcCore core(cfg);

  const usv_nmpc_controller::ReferenceInput ref = make_reference(cfg.cruise_speed);
  const usv_nmpc_controller::ReferenceCache cache =
    usv_nmpc_controller::ReferenceCache::build(ref);
  usv_nmpc_controller::USVDynamicModel model(
    usv_nmpc_controller::kNmpcCtrlDt, 2, cfg.hydro);
  usv_nmpc_controller::Vector6d state = usv_nmpc_controller::Vector6d::Zero();

  std::vector<double> solve_times;
  std::vector<double> policy_times;
  solve_times.reserve(static_cast<std::size_t>(iters));
  policy_times.reserve(static_cast<std::size_t>(iters));

  for (int i = 0; i < iters; ++i) {
    const usv_nmpc_controller::NmpcStepOutput out = core.step(
      state, ref, cache, -1.0, usv_nmpc_controller::kNmpcCtrlDt);
    if (!out.valid) {
      result.ok = false;
      result.error = out.error;
      break;
    }
    solve_times.push_back(out.solve_ms);
    policy_times.push_back(out.policy_ms);
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
  }

  result.solve_ms = summarize(std::move(solve_times));
  result.policy_ms = summarize(std::move(policy_times));
  result.final_cross_track_error_m = cross_track_error(state, ref);
  return result;
}

int parse_iters(int argc, char ** argv)
{
  int iters = 200;
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--iters") {
      if (i + 1 >= argc) {
        throw std::invalid_argument("missing value for --iters");
      }
      iters = std::stoi(argv[++i]);
    } else if (arg.rfind("--iters=", 0) == 0) {
      iters = std::stoi(arg.substr(8));
    } else {
      throw std::invalid_argument("unknown argument: " + arg);
    }
  }
  if (iters <= 0) {
    throw std::invalid_argument("--iters must be > 0");
  }
  return iters;
}

}  // namespace

int main(int argc, char ** argv)
{
  int iters = 200;
  try {
    iters = parse_iters(argc, argv);
  } catch (const std::exception & ex) {
    std::cerr << ex.what() << '\n';
    return 2;
  }

  std::cout << std::fixed << std::setprecision(4);

  const RunResult prior = run_case(false, iters);
  std::cout << "P (ppo_enabled=false):\n";
  print_stats("solve_ms", prior.solve_ms);
  print_stats("policy_ms", prior.policy_ms);
  std::cout << "  final_cross_track_error_m="
            << prior.final_cross_track_error_m << '\n';
  if (!prior.ok) {
    std::cout << "  error=" << prior.error << '\n';
  }

  const RunResult learned = run_case(true, iters);
  std::cout << "L (ppo_enabled=true):\n";
  print_stats("solve_ms", learned.solve_ms);
  print_stats("policy_ms", learned.policy_ms);
  std::cout << "  final_cross_track_error_m="
            << learned.final_cross_track_error_m << '\n';
  if (!learned.ok) {
    std::cout << "  error=" << learned.error << '\n';
  }

  return prior.ok && learned.ok ? 0 : 1;
}
