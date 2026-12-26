#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace usv_nmpc_controller
{
struct ProjectionPoint
{
  double x{0.0};
  double y{0.0};
};

struct ProjectionConfig
{
  double window_back_m{2.5};
  double window_ahead_m{18.0};
  double heading_weight_m{1.0};
  double min_heading_cos{-0.2};
  double relocalize_dist_m{8.0};
};

struct ProjectionResult
{
  std::size_t segment_index{0};
  double segment_fraction{0.0};
  double cross_track_sq{0.0};
  bool relocalized{false};
};

class PathProjectionTracker
{
public:
  void reset()
  {
    plan_fingerprint_ = 0;
    plan_size_ = 0;
    cursor_index_ = 0;
    initialized_ = false;
  }

  std::size_t cursorIndex() const {return cursor_index_;}
  bool initialized() const {return initialized_;}

  template <typename PointFn>
  static std::uint64_t computeFingerprint(std::size_t size, const PointFn & point_fn)
  {
    constexpr std::uint64_t offset_basis = 14695981039346656037ULL;
    constexpr std::uint64_t prime = 1099511628211ULL;
    std::uint64_t hash = offset_basis;
    const auto feed = [&hash](std::uint64_t value) {
        for (int byte = 0; byte < 8; ++byte) {
          hash ^= (value >> (8 * byte)) & 0xFFULL;
          hash *= prime;
        }
      };
    feed(static_cast<std::uint64_t>(size));
    const std::size_t samples = std::min<std::size_t>(9, size);
    for (std::size_t k = 0; k < samples; ++k) {
      const std::size_t index =
        k * (size - 1) / std::max<std::size_t>(1, samples - 1);
      const auto & p = point_fn(index);
      const std::int64_t qx = static_cast<std::int64_t>(std::llround(p.x * 1000.0));
      const std::int64_t qy = static_cast<std::int64_t>(std::llround(p.y * 1000.0));
      feed(static_cast<std::uint64_t>(qx));
      feed(static_cast<std::uint64_t>(qy));
    }
    return hash;
  }

  template <typename PointFn>
  void syncPlan(std::size_t size, const PointFn & point_fn)
  {
    const std::uint64_t fingerprint = computeFingerprint(size, point_fn);
    if (size == plan_size_ && fingerprint == plan_fingerprint_ && size > 0) {
      return;
    }
    plan_size_ = size;
    plan_fingerprint_ = fingerprint;
    cursor_index_ = 0;
    initialized_ = false;
  }

  template <typename PointFn>
  ProjectionResult project(
    std::size_t size, const PointFn & point_fn,
    double robot_x, double robot_y, double robot_yaw,
    const ProjectionConfig & cfg)
  {
    if (size <= 1) {
      cursor_index_ = 0;
      initialized_ = (size == 1);
      return {0, 0.0, 0.0, false};
    }

    const auto searchRange = [&](std::size_t begin, std::size_t end) {
        ProjectionResult heading_best{};
        ProjectionResult fallback_best{};
        double heading_score = std::numeric_limits<double>::infinity();
        double fallback_d2 = std::numeric_limits<double>::infinity();
        bool has_heading = false;
        bool has_fallback = false;
        for (std::size_t i = begin;; ++i) {
          const auto & a = point_fn(i);
          const auto & b = point_fn(i + 1);
          const double dx = b.x - a.x;
          const double dy = b.y - a.y;
          const double len_sq = dx * dx + dy * dy;
          const double t = (len_sq > 1e-12) ?
            std::clamp(((robot_x - a.x) * dx + (robot_y - a.y) * dy) / len_sq,
              0.0, 1.0) : 0.0;
          const double ex = (robot_x - a.x) - t * dx;
          const double ey = (robot_y - a.y) - t * dy;
          const double d2 = ex * ex + ey * ey;
          const double cos_diff = (len_sq > 1e-12) ?
            std::cos(robot_yaw - std::atan2(dy, dx)) : 1.0;
          const double score =
            std::sqrt(d2) + cfg.heading_weight_m * (1.0 - cos_diff);
          if (!has_fallback || d2 < fallback_d2) {
            has_fallback = true;
            fallback_d2 = d2;
            fallback_best = {i, t, d2, false};
          }
          if (cos_diff >= cfg.min_heading_cos &&
            (!has_heading || score < heading_score))
          {
            has_heading = true;
            heading_score = score;
            heading_best = {i, t, d2, false};
          }
          if (i == end) {break;}
        }
        return has_heading ? heading_best : fallback_best;
      };

    if (initialized_ && cursor_index_ < size - 1) {
      std::size_t win_begin = cursor_index_;
      double back = 0.0;
      while (win_begin > 0 && back < cfg.window_back_m) {
        --win_begin;
        const auto & a = point_fn(win_begin);
        const auto & b = point_fn(win_begin + 1);
        back += std::hypot(b.x - a.x, b.y - a.y);
      }
      std::size_t win_end = cursor_index_;
      double ahead = 0.0;
      while (win_end < size - 2 && ahead < cfg.window_ahead_m) {
        const auto & a = point_fn(win_end);
        const auto & b = point_fn(win_end + 1);
        ahead += std::hypot(b.x - a.x, b.y - a.y);
        ++win_end;
      }
      auto local = searchRange(win_begin, win_end);
      if (local.cross_track_sq <= cfg.relocalize_dist_m * cfg.relocalize_dist_m) {
        cursor_index_ = local.segment_index;
        local.relocalized = false;
        return local;
      }
    }

    auto global = searchRange(0, size - 2);
    cursor_index_ = global.segment_index;
    initialized_ = true;
    global.relocalized = true;
    return global;
  }

private:
  std::uint64_t plan_fingerprint_{0};
  std::size_t plan_size_{0};
  std::size_t cursor_index_{0};
  bool initialized_{false};
};
}  // namespace usv_nmpc_controller
