#include "usv_nmpc_controller/reference_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace usv_nmpc_controller
{
namespace
{

struct RefSample
{
  double x;
  double y;
  double psi;
  double v;
  double r;
  int j;
};

std::pair<bool, std::string> profile_sync_state(
  int path_len, int profile_len,
  const std::pair<int, int> * path_stamp,
  const std::pair<int, int> * profile_stamp)
{
  if (profile_len < 0) {return {false, "no_profile"};}
  if (path_len < 2) {return {false, "path_too_short"};}
  if (profile_len != path_len) {return {false, "length_mismatch"};}
  if (profile_stamp == nullptr) {return {true, "legacy_no_profile_stamp"};}
  if (path_stamp == nullptr) {return {false, "missing_path_stamp"};}
  if (*profile_stamp != *path_stamp) {return {false, "stamp_mismatch"};}
  return {true, "stamp_match"};
}

RefSample sample_path_profile_at_time(
  const std::vector<std::array<double, 3>> & path,
  const std::vector<double> & times,
  const std::vector<double> & vs,
  const std::vector<double> & rs,
  double tk, int j_hint)
{
  const int last = static_cast<int>(path.size()) - 1;
  int j = j_hint;
  while (j < last && times[static_cast<std::size_t>(j + 1)] < tk) {
    ++j;
  }
  if (j >= last) {
    const auto & p = path[static_cast<std::size_t>(last)];
    return {p[0], p[1], p[2], vs[static_cast<std::size_t>(last)],
      rs[static_cast<std::size_t>(last)], last};
  }
  const double t_seg = times[static_cast<std::size_t>(j + 1)] - times[static_cast<std::size_t>(j)];
  const double a = (t_seg > 1e-9) ?
    std::max(0.0, std::min(1.0,
        (tk - times[static_cast<std::size_t>(j)]) / t_seg)) : 0.0;
  const auto & pa = path[static_cast<std::size_t>(j)];
  const auto & pb = path[static_cast<std::size_t>(j + 1)];
  const double x = pa[0] + a * (pb[0] - pa[0]);
  const double y = pa[1] + a * (pb[1] - pa[1]);
  const double dpsi = normalize_angle(pb[2] - pa[2]);
  const double psi = normalize_angle(pa[2] + a * dpsi);
  const double v = vs[static_cast<std::size_t>(j)] +
    a * (vs[static_cast<std::size_t>(j + 1)] - vs[static_cast<std::size_t>(j)]);
  const double r = rs[static_cast<std::size_t>(j)] +
    a * (rs[static_cast<std::size_t>(j + 1)] - rs[static_cast<std::size_t>(j)]);
  return {x, y, psi, v, r, j};
}

RefSample sample_cached_at_time(
  const ReferenceCache & cache,
  double tk, int j_hint)
{
  const int last = static_cast<int>(cache.size()) - 1;
  int j = j_hint;
  while (j < last && cache.times[static_cast<std::size_t>(j + 1)] < tk) {
    ++j;
  }
  if (j >= last) {
    const std::size_t ul = static_cast<std::size_t>(last);
    return {cache.xs[ul], cache.ys[ul], cache.psis[ul], cache.vs[ul],
      cache.rs[ul], last};
  }
  const std::size_t uj = static_cast<std::size_t>(j);
  const std::size_t uj1 = uj + 1;
  const double t_seg = cache.times[uj1] - cache.times[uj];
  const double a = (t_seg > 1e-9) ?
    std::max(0.0, std::min(1.0, (tk - cache.times[uj]) / t_seg)) : 0.0;
  const double x = cache.xs[uj] + a * (cache.xs[uj1] - cache.xs[uj]);
  const double y = cache.ys[uj] + a * (cache.ys[uj1] - cache.ys[uj]);
  const double dpsi = normalize_angle(cache.psis[uj1] - cache.psis[uj]);
  const double psi = normalize_angle(cache.psis[uj] + a * dpsi);
  const double v = cache.vs[uj] + a * (cache.vs[uj1] - cache.vs[uj]);
  const double r = cache.rs[uj] + a * (cache.rs[uj1] - cache.rs[uj]);
  return {x, y, psi, v, r, j};
}

}  // namespace

Eigen::MatrixXd build_frozen_reference(
  const Vector6d & current_state, const ReferenceInput & input,
  int N, double dt, int offset, double cruise,
  ReferenceMetadata * evidence)
{
  return build_frozen_reference(
    current_state, input, N, dt, offset, cruise,
    ReferenceOptions{}, evidence);
}

Eigen::MatrixXd build_frozen_reference(
  const Vector6d & current_state, const ReferenceInput & input,
  int N, double dt, int offset, double cruise,
  const ReferenceOptions & options,
  ReferenceMetadata * evidence)
{
  const bool request_projection = options.projection_mode == "polyline_time";
  if (!request_projection && options.projection_mode != "discrete_offset") {
    throw std::invalid_argument("unknown reference projection mode");
  }
  if (!std::isfinite(options.lead_s) || (options.lead_s < 0.0 && options.lead_s != -1.0)) {
    throw std::invalid_argument("reference lead must be nonnegative or -1");
  }
  if (options.search_window_back < 0 || options.search_window_ahead < 1) {
    throw std::invalid_argument("reference window requires back >= 0 and ahead >= 1");
  }
  if (!std::isfinite(options.speed_scale) || options.speed_scale <= 0.0 ||
    options.speed_scale > 1.0)
  {
    throw std::invalid_argument("reference speed_scale must be in (0, 1]");
  }

  Eigen::MatrixXd ref = Eigen::MatrixXd::Zero(6, N + 1);
  const auto & path = input.path;
  if (evidence != nullptr) {
    evidence->horizon_steps = static_cast<std::uint32_t>(N);
    evidence->prediction_dt = dt;
    evidence->path_received_sequence = input.path_sequence;
    evidence->profile_received_sequence = input.profile_sequence;
    evidence->path_stamp_ns = input.path_stamp.first < 0 ? -1 :
      static_cast<std::int64_t>(input.path_stamp.first) * 1000000000LL +
      input.path_stamp.second;
    evidence->profile_stamp_known = input.profile_stamp.first >= 0;
    evidence->profile_stamp_ns = !evidence->profile_stamp_known ? -1 :
      static_cast<std::int64_t>(input.profile_stamp.first) * 1000000000LL +
      input.profile_stamp.second;
    evidence->path_size = path.size();
    evidence->profile_size = input.profile.size();
    evidence->nearest_index = -1;
    evidence->start_index = -1;
    evidence->configured_start_offset = offset;
    evidence->effective_start_offset = std::max(1, offset);
    evidence->reference_mode = "empty_path";
    evidence->profile_sync_reason = "empty_path";
    evidence->projection_mode = "discrete_offset";
    evidence->lead_s = -1.0;
  }

  if (path.empty()) {return ref;}

  const int profile_len = input.profile.empty() ? -1 : static_cast<int>(input.profile.size());
  const std::pair<int, int> * p_stamp =
    (input.profile_stamp.first >= 0) ? &input.profile_stamp : nullptr;
  const std::pair<int, int> * path_stamp =
    (input.path_stamp.first >= 0) ? &input.path_stamp : nullptr;
  const auto sync = profile_sync_state(
    static_cast<int>(path.size()), profile_len, path_stamp, p_stamp);
  const bool synced = sync.first;
  const std::string & sync_reason = sync.second;

  const bool project = request_projection && synced;
  const int last = static_cast<int>(path.size()) - 1;
  int first_allowed = 0;
  int last_allowed = last;
  const int start = options.search_start_index;
  if (start >= 0) {
    first_allowed = std::clamp(start - options.search_window_back, 0, last);
    last_allowed = start + std::min(options.search_window_ahead, last - start);
  }
  const double px = current_state(0);
  const double py = current_state(1);
  double best_d = project ? std::numeric_limits<double>::infinity() : 1e18;
  int nearest = first_allowed;
  for (int i = first_allowed; i <= last_allowed; ++i) {
    const double dx = path[static_cast<std::size_t>(i)][0] - px;
    const double dy = path[static_cast<std::size_t>(i)][1] - py;
    const double d = project ? dx * dx + dy * dy : std::hypot(dx, dy);
    if (d < best_d) {best_d = d; nearest = i;}
  }
  int idx = std::min(nearest + std::max(1, offset), last);
  double alpha = 0.0;
  double lead = -1.0;
  if (project) {
    idx = nearest;
    const int first_segment = std::max(first_allowed, nearest - 1);
    double best_segment_d2 = std::numeric_limits<double>::infinity();
    for (int i = first_segment; i <= std::min(nearest, last_allowed - 1); ++i) {
      const auto & a = path[static_cast<std::size_t>(i)];
      const auto & b = path[static_cast<std::size_t>(i + 1)];
      const double dx = b[0] - a[0];
      const double dy = b[1] - a[1];
      const double length2 = dx * dx + dy * dy;
      const double fraction = length2 <= 1e-12 ? 0.0 :
        std::clamp(((px - a[0]) * dx + (py - a[1]) * dy) / length2, 0.0, 1.0);
      const double ex = length2 <= 1e-12 ? px - a[0] : px - (a[0] + fraction * dx);
      const double ey = length2 <= 1e-12 ? py - a[1] : py - (a[1] + fraction * dy);
      const double d2 = ex * ex + ey * ey;
      if (i == first_segment || d2 < best_segment_d2) {
        best_segment_d2 = d2;
        idx = i;
        alpha = fraction;
      }
    }
    lead = options.lead_s >= 0.0 ? options.lead_s : static_cast<double>(std::max(1, offset)) * dt;
  }

  if (evidence != nullptr) {
    evidence->nearest_index = nearest;
    evidence->start_index = idx;
    if (project) {
      evidence->projection_mode = "polyline_time";
      evidence->lead_s = lead;
    }
    evidence->profile_synced = synced;
    evidence->profile_sync_reason = sync_reason;
    evidence->reference_mode = synced ? "profile_time" : "cruise_arc_fallback";
  }
  if (synced) {
    std::vector<double> times(input.profile.size());
    std::vector<double> vs(input.profile.size());
    std::vector<double> rs(input.profile.size());
    for (std::size_t i = 0; i < input.profile.size(); ++i) {
      times[i] = input.profile[i][3];
      vs[i] = input.profile[i][0];
      rs[i] = input.profile[i][2];
    }
    double t0 = times[static_cast<std::size_t>(idx)];
    if (project && idx < last_allowed) {
      t0 += alpha * (times[static_cast<std::size_t>(idx + 1)] - t0);
    }
    if (project) {t0 += lead;}
    if (evidence != nullptr) {
      evidence->profile_t0_known = true;
      evidence->profile_t0 = t0;
    }
    int j = idx;
    for (int k = 0; k <= N; ++k) {
      const double tk = t0 + k * dt;
      const RefSample s = sample_path_profile_at_time(path, times, vs, rs, tk, j);
      ref(0, k) = s.x;
      ref(1, k) = s.y;
      ref(2, k) = s.psi;
      ref(3, k) = s.v;
      ref(4, k) = 0.0;
      ref(5, k) = s.r;
      j = s.j;
    }
  } else {
    std::vector<double> arc;
    arc.push_back(0.0);
    for (int i = idx; i < static_cast<int>(path.size()) - 1; ++i) {
      arc.push_back(arc.back() + std::hypot(
          path[static_cast<std::size_t>(i + 1)][0] - path[static_cast<std::size_t>(i)][0],
          path[static_cast<std::size_t>(i + 1)][1] - path[static_cast<std::size_t>(i)][1]));
    }
    for (int k = 0; k <= N; ++k) {
      const double s_des = cruise * dt * k;
      int j = 0;
      while (j < static_cast<int>(arc.size()) - 1 && arc[static_cast<std::size_t>(j + 1)] < s_des) {
        ++j;
      }
      const int ii = std::min(idx + j, static_cast<int>(path.size()) - 1);
      if (ii < static_cast<int>(path.size()) - 1 &&
        j < static_cast<int>(arc.size()) - 1)
      {
        const double seg_len = arc[static_cast<std::size_t>(j + 1)] - arc[static_cast<std::size_t>(j)];
        if (seg_len > 1e-6) {
          const double t = std::clamp((s_des - arc[static_cast<std::size_t>(j)]) / seg_len, 0.0, 1.0);
          const auto & pa = path[static_cast<std::size_t>(ii)];
          const auto & pb = path[static_cast<std::size_t>(ii + 1)];
          ref(0, k) = pa[0] + t * (pb[0] - pa[0]);
          ref(1, k) = pa[1] + t * (pb[1] - pa[1]);
          ref(2, k) = normalize_angle(pa[2] + t * normalize_angle(pb[2] - pa[2]));
        } else {
          ref(0, k) = path[static_cast<std::size_t>(ii)][0];
          ref(1, k) = path[static_cast<std::size_t>(ii)][1];
          ref(2, k) = path[static_cast<std::size_t>(ii)][2];
        }
      } else {
        ref(0, k) = path[static_cast<std::size_t>(ii)][0];
        ref(1, k) = path[static_cast<std::size_t>(ii)][1];
        ref(2, k) = path[static_cast<std::size_t>(ii)][2];
      }
      ref(3, k) = cruise;
      ref(4, k) = 0.0;
      ref(5, k) = 0.0;
    }
  }

  ref(2, 0) = current_state(2) + normalize_angle(ref(2, 0) - current_state(2));
  for (int k = 1; k <= N; ++k) {
    ref(2, k) = ref(2, k - 1) + normalize_angle(ref(2, k) - ref(2, k - 1));
  }
  return ref;
}

Eigen::Matrix<double, 6, kNmpcN + 1> build_frozen_reference_cached(
  const Vector6d & current_state,
  const ReferenceCache & cache,
  double dt,
  int offset,
  double cruise,
  const ReferenceOptions & options,
  ReferenceMetadata * evidence)
{
  const bool request_projection = options.projection_mode == "polyline_time";
  if (!request_projection && options.projection_mode != "discrete_offset") {
    throw std::invalid_argument("unknown reference projection mode");
  }
  if (!std::isfinite(options.lead_s) || (options.lead_s < 0.0 && options.lead_s != -1.0)) {
    throw std::invalid_argument("reference lead must be nonnegative or -1");
  }
  if (options.search_window_back < 0 || options.search_window_ahead < 1) {
    throw std::invalid_argument("reference window requires back >= 0 and ahead >= 1");
  }
  if (!std::isfinite(options.speed_scale) || options.speed_scale <= 0.0 ||
    options.speed_scale > 1.0)
  {
    throw std::invalid_argument("reference speed_scale must be in (0, 1]");
  }

  constexpr int N = kNmpcN;
  Eigen::Matrix<double, 6, N + 1> ref = Eigen::Matrix<double, 6, N + 1>::Zero();
  const std::size_t n = cache.size();
  const bool synced = cache.has_synced_profile && cache.times.size() == n;
  if (evidence != nullptr) {
    evidence->horizon_steps = static_cast<std::uint32_t>(N);
    evidence->prediction_dt = dt;
    evidence->path_size = n;
    evidence->profile_size = synced ? n : 0;
    evidence->nearest_index = -1;
    evidence->start_index = -1;
    evidence->configured_start_offset = offset;
    evidence->effective_start_offset = std::max(1, offset);
    evidence->reference_mode = "empty_path";
    evidence->profile_sync_reason = "empty_path";
    evidence->projection_mode = "discrete_offset";
    evidence->lead_s = -1.0;
    evidence->profile_synced = false;
    evidence->profile_t0_known = false;
    evidence->profile_t0 = 0.0;
  }
  if (n == 0) {return ref;}

  const bool project = request_projection && synced;
  const int last = static_cast<int>(n) - 1;
  int first_allowed = 0;
  int last_allowed = last;
  const int start = options.search_start_index;
  if (start >= 0) {
    first_allowed = std::clamp(start - options.search_window_back, 0, last);
    last_allowed = start + std::min(options.search_window_ahead, last - start);
  }
  int nearest = first_allowed;
  int idx = 0;
  double alpha = 0.0;
  double lead = -1.0;
  if (options.use_exact_projection && project) {
    idx = (last > 0) ? std::clamp(options.projected_index, 0, last - 1) : 0;
    alpha = (idx < last) ? std::clamp(options.projected_fraction, 0.0, 1.0) : 0.0;
    nearest = idx;
    lead = options.lead_s >= 0.0 ? options.lead_s :
      static_cast<double>(std::max(1, offset)) * dt;
  } else if (options.use_exact_projection && !project) {
    nearest = std::clamp(options.projected_index, 0, last);
    idx = nearest;
  } else {
    const double px = current_state(0);
    const double py = current_state(1);
    double best_d = project ? std::numeric_limits<double>::infinity() : 1e18;
    for (int i = first_allowed; i <= last_allowed; ++i) {
      const std::size_t ui = static_cast<std::size_t>(i);
      const double dx = cache.xs[ui] - px;
      const double dy = cache.ys[ui] - py;
      const double d = project ? dx * dx + dy * dy : std::hypot(dx, dy);
      if (d < best_d) {best_d = d; nearest = i;}
    }
    idx = std::min(nearest + std::max(1, offset), last);
    if (project) {
      idx = nearest;
      const int first_segment = std::max(first_allowed, nearest - 1);
      double best_segment_d2 = std::numeric_limits<double>::infinity();
      for (int i = first_segment; i <= std::min(nearest, last_allowed - 1); ++i) {
        const std::size_t ui = static_cast<std::size_t>(i);
        const std::size_t ui1 = ui + 1;
        const double dx = cache.xs[ui1] - cache.xs[ui];
        const double dy = cache.ys[ui1] - cache.ys[ui];
        const double length2 = dx * dx + dy * dy;
        const double fraction = length2 <= 1e-12 ? 0.0 :
          std::clamp(((px - cache.xs[ui]) * dx + (py - cache.ys[ui]) * dy) / length2,
            0.0, 1.0);
        const double ex = length2 <= 1e-12 ? px - cache.xs[ui] :
          px - (cache.xs[ui] + fraction * dx);
        const double ey = length2 <= 1e-12 ? py - cache.ys[ui] :
          py - (cache.ys[ui] + fraction * dy);
        const double d2 = ex * ex + ey * ey;
        if (i == first_segment || d2 < best_segment_d2) {
          best_segment_d2 = d2;
          idx = i;
          alpha = fraction;
        }
      }
      lead = options.lead_s >= 0.0 ? options.lead_s :
        static_cast<double>(std::max(1, offset)) * dt;
    }
  }

  if (evidence != nullptr) {
    evidence->nearest_index = nearest;
    evidence->start_index = idx;
    if (project) {
      evidence->projection_mode = "polyline_time";
      evidence->lead_s = lead;
    }
    evidence->profile_synced = synced;
    evidence->profile_sync_reason = synced ?
      "synced_profile_cached" : "unsynced_profile_fallback";
    evidence->reference_mode = synced ? "profile_time" : "cruise_arc_fallback";
  }

  if (synced) {
    const double speed_scale = options.speed_scale;
    const int interp_last = options.use_exact_projection ? last : last_allowed;
    double t0 = cache.times[static_cast<std::size_t>(idx)];
    if (project && idx < interp_last) {
      t0 += alpha * (cache.times[static_cast<std::size_t>(idx + 1)] - t0);
    }
    if (project) {t0 += lead * speed_scale;}
    if (evidence != nullptr) {
      evidence->profile_t0_known = true;
      evidence->profile_t0 = t0;
    }
    int j = idx;
    for (int k = 0; k <= N; ++k) {
      const double tk = t0 + static_cast<double>(k) * (dt * speed_scale);
      const RefSample s = sample_cached_at_time(cache, tk, j);
      ref(0, k) = s.x;
      ref(1, k) = s.y;
      ref(2, k) = s.psi;
      ref(3, k) = s.v * speed_scale;
      ref(4, k) = 0.0;
      ref(5, k) = s.r * speed_scale;
      j = s.j;
    }
  } else {
    const double effective_cruise = cruise * options.speed_scale;
    const double arc_base = cache.arcs[static_cast<std::size_t>(idx)];
    const int arc_last = last - idx;
    for (int k = 0; k <= N; ++k) {
      const double s_des = effective_cruise * dt * k;
      int j = 0;
      while (j < arc_last &&
        (cache.arcs[static_cast<std::size_t>(idx + j + 1)] - arc_base) < s_des)
      {
        ++j;
      }
      const int ii = std::min(idx + j, last);
      if (ii < last && j < arc_last) {
        const std::size_t uj = static_cast<std::size_t>(idx + j);
        const double seg_len = cache.arcs[uj + 1] - cache.arcs[uj];
        if (seg_len > 1e-6) {
          const double t = std::clamp(
            (s_des - (cache.arcs[uj] - arc_base)) / seg_len, 0.0, 1.0);
          const std::size_t ui = static_cast<std::size_t>(ii);
          const std::size_t ui1 = ui + 1;
          ref(0, k) = cache.xs[ui] + t * (cache.xs[ui1] - cache.xs[ui]);
          ref(1, k) = cache.ys[ui] + t * (cache.ys[ui1] - cache.ys[ui]);
          ref(2, k) = normalize_angle(
            cache.psis[ui] + t * normalize_angle(cache.psis[ui1] - cache.psis[ui]));
        } else {
          const std::size_t ui = static_cast<std::size_t>(ii);
          ref(0, k) = cache.xs[ui];
          ref(1, k) = cache.ys[ui];
          ref(2, k) = cache.psis[ui];
        }
      } else {
        const std::size_t ui = static_cast<std::size_t>(ii);
        ref(0, k) = cache.xs[ui];
        ref(1, k) = cache.ys[ui];
        ref(2, k) = cache.psis[ui];
      }
      ref(3, k) = effective_cruise;
      ref(4, k) = 0.0;
      ref(5, k) = 0.0;
    }
  }

  ref(2, 0) = current_state(2) + normalize_angle(ref(2, 0) - current_state(2));
  for (int k = 1; k <= N; ++k) {
    ref(2, k) = ref(2, k - 1) + normalize_angle(ref(2, k) - ref(2, k - 1));
  }
  return ref;
}

ReferenceCache ReferenceCache::build(
  const ReferenceInput & ref,
  double cruise_fallback,
  double curvature_lookahead_m)
{
  ReferenceCache cache;
  const std::size_t n = ref.path.size();
  if (n == 0) {return cache;}

  cache.xs.resize(n);
  cache.ys.resize(n);
  cache.psis.resize(n);
  cache.vs.resize(n);
  cache.rs.resize(n);
  cache.arcs.resize(n, 0.0);
  cache.kappas.resize(n, 0.0);
  cache.kappa_ahead.resize(n, 0.0);
  cache.times.resize(n, 0.0);
  const std::pair<int, int> * profile_stamp =
    ref.profile_stamp.first >= 0 ? &ref.profile_stamp : nullptr;
  const std::pair<int, int> * path_stamp =
    ref.path_stamp.first >= 0 ? &ref.path_stamp : nullptr;
  cache.has_synced_profile = profile_sync_state(
    static_cast<int>(n),
    ref.profile.empty() ? -1 : static_cast<int>(ref.profile.size()),
    path_stamp, profile_stamp).first;

  const bool has_profile = (ref.profile.size() == n);
  for (std::size_t i = 0; i < n; ++i) {
    cache.xs[i] = ref.path[i][0];
    cache.ys[i] = ref.path[i][1];
    cache.psis[i] = ref.path[i][2];
    cache.vs[i] = has_profile ? ref.profile[i][0] : cruise_fallback;
    cache.rs[i] = has_profile ? ref.profile[i][2] : 0.0;
    cache.kappas[i] = cache.rs[i] / std::max(std::abs(cache.vs[i]), 0.1);
    if (has_profile) {
      cache.times[i] = ref.profile[i][3];
    }
  }

  std::vector<double> seg_curv(n, 0.0);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double dx = cache.xs[i + 1] - cache.xs[i];
    const double dy = cache.ys[i + 1] - cache.ys[i];
    const double seg_len = std::hypot(dx, dy);
    cache.arcs[i + 1] = cache.arcs[i] + seg_len;
    if (seg_len > 1e-9) {
      const double dh = normalize_angle(cache.psis[i + 1] - cache.psis[i]);
      seg_curv[i] = dh / seg_len;
    }
  }

  for (std::size_t i = 0; i < n; ++i) {
    const double query = cache.arcs[i] + curvature_lookahead_m;
    const auto it = std::upper_bound(cache.arcs.begin() + 1, cache.arcs.end(), query);
    const std::size_t seg = static_cast<std::size_t>(it - (cache.arcs.begin() + 1));
    cache.kappa_ahead[i] = seg_curv[std::min(seg, n - 1)];
  }
  return cache;
}

int advance_progress(
  const ReferenceCache & cache,
  double x,
  double y,
  int prev_idx,
  int window,
  double gate_m)
{
  const int n = static_cast<int>(cache.size());
  if (n == 0) {return 0;}
  const int clamped_prev = std::clamp(prev_idx, 0, n - 1);
  const int hi = std::min(clamped_prev + std::max(0, window), n - 1);
  int best_i = clamped_prev;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (int i = clamped_prev; i <= hi; ++i) {
    const std::size_t idx = static_cast<std::size_t>(i);
    const double dx = cache.xs[idx] - x;
    const double dy = cache.ys[idx] - y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_i = i;
    }
  }
  if (gate_m > 0.0 && best_d2 > gate_m * gate_m) {return clamped_prev;}
  return best_i;
}

std::pair<double, double> compute_path_geometry_errors(
  const Vector6d & state6,
  const ReferenceCache & cache,
  int prog_idx) noexcept
{
  if (cache.empty()) {return {0.0, 0.0};}
  const int n = static_cast<int>(cache.size());
  const std::size_t idx = static_cast<std::size_t>(std::clamp(prog_idx, 0, n - 1));
  const double dx = state6[0] - cache.xs[idx];
  const double dy = state6[1] - cache.ys[idx];
  const double c_p = std::cos(cache.psis[idx]);
  const double s_p = std::sin(cache.psis[idx]);
  const double e_lag = c_p * dx + s_p * dy;
  const double e_ct = -s_p * dx + c_p * dy;
  return {e_ct, e_lag};
}

}  // namespace usv_nmpc_controller
