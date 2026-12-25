#include "usv_nmpc_controller/ppo_v10_3_policy.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>

#include "usv_nmpc_controller/generated/ppo_v10_3_weights.hpp"
#include "usv_nmpc_controller/utils.hpp"

namespace usv_nmpc_controller
{
namespace
{

inline constexpr std::array<int, 30> kZ2NegatedObsIndices = {
  1, 2, 5, 8, 10, 11, 14, 15, 18, 19,
  22, 23, 26, 27, 30, 31, 34, 35, 38, 39,
  49, 50, 52, 53, 54, 55, 56, 67, 70, 75
};

inline double f32_round(double value) noexcept
{
  return static_cast<double>(static_cast<float>(value));
}

inline double f32_clip20(double value) noexcept
{
  const float fv = static_cast<float>(value);
  return static_cast<double>(std::max(-20.0f, std::min(20.0f, fv)));
}

inline double f32_clip10(double value) noexcept
{
  const float fv = static_cast<float>(value);
  return static_cast<double>(std::max(-10.0f, std::min(10.0f, fv)));
}

inline double log_encode(double val, double lo, double hi) noexcept
{
  const double mid = 0.5 * (std::log(lo) + std::log(hi));
  const double half = 0.5 * (std::log(hi) - std::log(lo));
  return std::clamp((std::log(val) - mid) / half, -1.0, 1.0);
}

inline double log_decode(double a, double lo, double hi) noexcept
{
  const double ac = std::clamp(a, -1.0, 1.0);
  const double mid = 0.5 * (std::log(lo) + std::log(hi));
  const double half = 0.5 * (std::log(hi) - std::log(lo));
  return std::exp(mid + ac * half);
}

inline double lin_encode(double val, double lo, double hi) noexcept
{
  const double mid = 0.5 * (lo + hi);
  const double half = 0.5 * (hi - lo);
  return std::clamp((val - mid) / half, -1.0, 1.0);
}

inline double lin_decode(double a, double lo, double hi) noexcept
{
  const double ac = std::clamp(a, -1.0, 1.0);
  const double mid = 0.5 * (lo + hi);
  const double half = 0.5 * (hi - lo);
  return mid + ac * half;
}

inline const usv_mpc::ReferenceCache * resolved_cache(const PolicyInput & in) noexcept
{
  if (in.reference_cache != nullptr) return in.reference_cache;
  if (in.ref_cache != nullptr) return in.ref_cache;
  return in.cache;
}

inline Eigen::Vector2d resolved_prev_control(const PolicyInput & in) noexcept
{
  if (in.prev_thrust[0] != 0.0 || in.prev_thrust[1] != 0.0) return in.prev_thrust;
  if (in.prev_anchor[0] != 0.0 || in.prev_anchor[1] != 0.0) return in.prev_anchor;
  return in.prev_thrust;
}

inline Eigen::Vector2d resolved_force_world(const PolicyInput & in) noexcept
{
  if (in.force_world[0] != 0.0 || in.force_world[1] != 0.0) return in.force_world;
  if (in.dob_force_body[0] != 0.0 || in.dob_force_body[1] != 0.0)
  {
    const double psi = in.state6[2];
    const double c = std::cos(psi);
    const double s = std::sin(psi);
    return Eigen::Vector2d(
        c * in.dob_force_body[0] - s * in.dob_force_body[1],
        s * in.dob_force_body[0] + c * in.dob_force_body[1]);
  }
  return in.force_world;
}

inline double resolved_moment_r(const PolicyInput & in) noexcept
{
  if (in.moment_r != 0.0 || in.dob_moment_body == 0.0) return in.moment_r;
  return in.dob_moment_body;
}

struct ReferenceSample
{
  bool valid = false;
  int ip = 0;
  double psi_ref = 0.0;
  double v_ref = 0.0;
  double r_ref = 0.0;
  double s0 = 0.0;
  double kappa_now = 0.0;
  double kappa_ahead = 0.0;
  double e_ct = 0.0;
  double e_lag = 0.0;
};

inline ReferenceSample sample_reference(
    const PolicyInput & in, double x, double y) noexcept
{
  ReferenceSample out;
  const usv_mpc::ReferenceCache * cache = resolved_cache(in);
  if (cache == nullptr || cache->empty()) return out;

  const int n = static_cast<int>(cache->size());
  const int idx = std::clamp(in.prog_idx, 0, n - 1);
  const std::size_t si = static_cast<std::size_t>(idx);
  out.valid = true;
  out.ip = idx;
  out.psi_ref = cache->psis[si];
  out.v_ref = cache->vs[si];
  out.r_ref = cache->rs[si];
  out.s0 = cache->arcs[si];
  out.kappa_now = cache->kappas[si];
  out.kappa_ahead = cache->kappa_ahead[si];

  const double dx = x - cache->xs[si];
  const double dy = y - cache->ys[si];
  const double c = std::cos(out.psi_ref);
  const double s = std::sin(out.psi_ref);
  out.e_lag = c * dx + s * dy;
  out.e_ct = -s * dx + c * dy;
  return out;
}

inline double analytic_delta_psi(
    const PolicyInput & in, double kappa_ahead) noexcept
{
  const Eigen::Vector2d fw = resolved_force_world(in);
  const double psi = in.state6[2];
  const double w_bv = -std::sin(psi) * fw[0] + std::cos(psi) * fw[1];
  const double raw = kBoxD12KCrab * w_bv + kBoxD12KKappa * kappa_ahead;
  return std::clamp(raw, -kBoxD12PsiMaxRad, kBoxD12PsiMaxRad);
}

inline void decode_route_b_weights(
    const double action[4],
    double & q_ct,
    double & q_psi,
    double & rd,
    double & rho_eso) noexcept
{
  q_ct = log_decode(action[0], kBoxQctMin, kBoxQctMax);
  q_psi = log_decode(action[1], kBoxQpsiMin, kBoxQpsiMax);
  if (kBoxMaxQctToQpsiRatio > 0.0)
  {
    const double min_q_psi = q_ct / kBoxMaxQctToQpsiRatio;
    if (q_psi < min_q_psi)
    {
      q_psi = std::min(kBoxQpsiMax, min_q_psi);
    }
  }
  rd = log_decode(action[2], kBoxRdMin, kBoxRdMax);
  rho_eso = lin_decode(action[3], kBoxRhoEsoMin, kBoxRhoEsoMax);
}

}  // namespace

PpoV103Policy::PpoV103Policy() noexcept
{
  reset();
}

void PpoV103Policy::reset() noexcept
{
  for (auto & slot : history_)
  {
    slot = HistorySlot{};
  }
  next_ = 0;
  size_ = 0;
  weight_state_ = WeightModulationState{};
  weight_state_.prev_action[0] = log_encode(kBoxInitQct, kBoxQctMin, kBoxQctMax);
  weight_state_.prev_action[1] = log_encode(kBoxInitQpsi, kBoxQpsiMin, kBoxQpsiMax);
  weight_state_.prev_action[2] = log_encode(kBoxInitRd, kBoxRdMin, kBoxRdMax);
  weight_state_.prev_action[3] = lin_encode(kBoxInitRhoEso, kBoxRhoEsoMin, kBoxRhoEsoMax);
  weight_state_.initialized = false;
}

ObsV5 PpoV103Policy::reflect_obs_v5(const ObsV5 & obs) noexcept
{
  ObsV5 out = obs;
  out[41] = obs[42];
  out[42] = obs[41];
  for (const int idx : kZ2NegatedObsIndices)
  {
    out[idx] = -obs[idx];
  }
  return out;
}

Eigen::Vector4d PpoV103Policy::infer_raw_action(const ObsV5 & obs) noexcept
{
  ObsV5 normalized;
  for (int i = 0; i < kPpoObsV5Dim; ++i)
  {
    const double var = generated::kPpoObsVar[i] + generated::kPpoEpsilon;
    double v = (obs[i] - generated::kPpoObsMean[i]) / std::sqrt(var);
    v = std::clamp(v, -generated::kPpoClipObs, generated::kPpoClipObs);
    normalized[i] = v;
  }
  normalized[3] = 0.0;
  normalized[4] = 0.0;

  const ObsV5 mirrored = reflect_obs_v5(normalized);
  Eigen::Matrix<double, 64, 1> h1_c;
  Eigen::Matrix<double, 64, 1> h2_c;
  Eigen::Matrix<double, 64, 1> h1_m;
  Eigen::Matrix<double, 64, 1> h2_m;
  Eigen::Vector4d mean_c;
  Eigen::Vector4d mean_m;

  for (int o = 0; o < 64; ++o)
  {
    double sum = generated::kPpoB0[o];
    for (int i = 0; i < kPpoObsV5Dim; ++i)
    {
      sum += generated::kPpoW0[o][i] * normalized[i];
    }
    h1_c[o] = std::tanh(sum);
  }
  for (int o = 0; o < 64; ++o)
  {
    double sum = generated::kPpoB1[o];
    for (int j = 0; j < 64; ++j)
    {
      sum += generated::kPpoW1[o][j] * h1_c[j];
    }
    h2_c[o] = std::tanh(sum);
  }
  for (int o = 0; o < 4; ++o)
  {
    double sum = generated::kPpoB2[o];
    for (int j = 0; j < 64; ++j)
    {
      sum += generated::kPpoW2[o][j] * h2_c[j];
    }
    mean_c[o] = sum;
  }

  for (int o = 0; o < 64; ++o)
  {
    double sum = generated::kPpoB0[o];
    for (int i = 0; i < kPpoObsV5Dim; ++i)
    {
      sum += generated::kPpoW0[o][i] * mirrored[i];
    }
    h1_m[o] = std::tanh(sum);
  }
  for (int o = 0; o < 64; ++o)
  {
    double sum = generated::kPpoB1[o];
    for (int j = 0; j < 64; ++j)
    {
      sum += generated::kPpoW1[o][j] * h1_m[j];
    }
    h2_m[o] = std::tanh(sum);
  }
  for (int o = 0; o < 4; ++o)
  {
    double sum = generated::kPpoB2[o];
    for (int j = 0; j < 64; ++j)
    {
      sum += generated::kPpoW2[o][j] * h2_m[j];
    }
    mean_m[o] = sum;
  }

  Eigen::Vector4d out;
  for (int o = 0; o < 4; ++o)
  {
    const double mean = 0.5 * (mean_c[o] + mean_m[o]);
    out[o] = std::tanh(mean);
  }
  return out;
}

const PpoV103Policy::HistorySlot & PpoV103Policy::slot_from_back(int back) const noexcept
{
  int idx = next_ - 1 - back;
  idx %= kHistoryCapacity;
  if (idx < 0) idx += kHistoryCapacity;
  return history_[static_cast<std::size_t>(idx)];
}

void PpoV103Policy::record_tick(
    const Eigen::Vector2d & u_applied,
    double v_meas,
    double r_meas,
    double e_ct,
    double w_bu,
    double w_bv,
    const Eigen::Vector3d & eps0,
    double w_br) noexcept
{
  HistorySlot slot;
  slot.u_applied = u_applied;
  slot.vr = Eigen::Vector2d(v_meas, r_meas);
  slot.eps0 = eps0;
  slot.e_ct = e_ct;
  slot.w_bu = w_bu;
  slot.w_bv = w_bv;
  slot.w_br = w_br;

  if (size_ >= 1)
  {
    const HistorySlot & prev1 = slot_from_back(0);
    slot.du = u_applied - prev1.u_applied;
    slot.du_valid = true;
  }
  if (size_ >= 3)
  {
    const Eigen::Vector2d & u1 = slot_from_back(0).u_applied;
    const Eigen::Vector2d & u2 = slot_from_back(1).u_applied;
    const Eigen::Vector2d & u3 = slot_from_back(2).u_applied;
    slot.df0 = ((u1[0] + u1[1]) - (u2[0] + u2[1])) / 10.0;
    slot.dt0 = ((u1[1] - u1[0]) - (u2[1] - u2[0])) / 10.0;
    slot.dt1 = ((u2[1] - u2[0]) - (u3[1] - u3[0])) / 10.0;
    slot.f_cm = (u1[0] + u1[1]) / 20.0;
    slot.lag_valid = true;
  }

  history_[static_cast<std::size_t>(next_)] = slot;
  next_ = (next_ + 1) % kHistoryCapacity;
  if (size_ < kHistoryCapacity) ++size_;
}

void PpoV103Policy::record_tick(const PolicyInput & in) noexcept
{
  const ReferenceSample sample = sample_reference(in, in.state6[0], in.state6[1]);
  const Eigen::Vector2d fw = resolved_force_world(in);
  const double psi = in.state6[2];
  const double c = std::cos(psi);
  const double s = std::sin(psi);
  const double w_bu = c * fw[0] + s * fw[1];
  const double w_bv = -s * fw[0] + c * fw[1];
  record_tick(
      resolved_prev_control(in), in.state6[4], in.state6[5], sample.e_ct,
      w_bu, w_bv, in.last_eps0, resolved_moment_r(in));
}

Eigen::Matrix<double, 16, 1> PpoV103Policy::compute_extra16(
    double e_ct,
    double e_lag,
    const Eigen::Vector4d & eff_weight_action,
    double kappa_now,
    double kappa_ahead) const noexcept
{
  Eigen::Matrix<double, 16, 1> extra = Eigen::Matrix<double, 16, 1>::Zero();
  const int n5 = std::min(size_, 5);

  std::array<Eigen::Vector2d, 5> u_pts;
  std::array<Eigen::Vector2d, 5> vr_pts;
  for (int i = 0; i < n5; ++i)
  {
    const HistorySlot & slot = slot_from_back(n5 - 1 - i);
    u_pts[static_cast<std::size_t>(i)] = slot.u_applied;
    vr_pts[static_cast<std::size_t>(i)] = slot.vr;
  }

  std::array<Eigen::Vector2d, 4> du;
  int du_len = 0;
  double tv_rms = 0.0;
  double jerk_rms = 0.0;
  double flip_rate = 0.0;
  if (n5 >= 2)
  {
    double sq_sum = 0.0;
    for (int i = 0; i < n5 - 1; ++i)
    {
      const Eigen::Vector2d d =
          u_pts[static_cast<std::size_t>(i + 1)] - u_pts[static_cast<std::size_t>(i)];
      du[static_cast<std::size_t>(du_len++)] = d;
      sq_sum += d[0] * d[0] + d[1] * d[1];
    }
    tv_rms = std::sqrt(sq_sum / static_cast<double>(2 * du_len));
  }
  if (du_len >= 2)
  {
    const int m = du_len - 1;
    double j_sq = 0.0;
    int flips = 0;
    for (int i = 0; i < m; ++i)
    {
      const Eigen::Vector2d d0 = du[static_cast<std::size_t>(i)];
      const Eigen::Vector2d d1 = du[static_cast<std::size_t>(i + 1)];
      const Eigen::Vector2d dd = d1 - d0;
      j_sq += dd[0] * dd[0] + dd[1] * dd[1];
      if (d0[0] * d1[0] < -1e-4) ++flips;
      if (d0[1] * d1[1] < -1e-4) ++flips;
    }
    jerk_rms = std::sqrt(j_sq / static_cast<double>(2 * m));
    flip_rate = static_cast<double>(flips) / static_cast<double>(2 * m);
  }

  double vr_jitter = 0.0;
  if (n5 >= 2)
  {
    double sq_sum = 0.0;
    int cnt = 0;
    for (int i = 0; i < n5 - 1; ++i)
    {
      const Eigen::Vector2d d =
          vr_pts[static_cast<std::size_t>(i + 1)] - vr_pts[static_cast<std::size_t>(i)];
      const double dr_scaled = 2.0 * d[1];
      sq_sum += d[0] * d[0] + dr_scaled * dr_scaled;
      ++cnt;
    }
    vr_jitter = std::sqrt(sq_sum / static_cast<double>(2 * cnt));
  }

  const int n_ect = std::min(size_, 4);
  double ect_abs_mean = std::abs(e_ct);
  if (n_ect > 0)
  {
    double sum = 0.0;
    for (int i = 0; i < n_ect; ++i)
    {
      sum += std::abs(slot_from_back(i).e_ct);
    }
    ect_abs_mean = sum / static_cast<double>(n_ect);
  }
  const double delta_ect = (size_ >= 2)
      ? (slot_from_back(0).e_ct - slot_from_back(1).e_ct) : 0.0;

  const int n_wb = std::min(size_, 4);
  double wb_mag = 0.0;
  if (n_wb > 0)
  {
    double sum = 0.0;
    for (int i = 0; i < n_wb; ++i)
    {
      const HistorySlot & slot = slot_from_back(i);
      sum += Eigen::Vector2d(slot.w_bu, slot.w_bv).norm();
    }
    wb_mag = sum / static_cast<double>(n_wb);
  }
  double delta_w_bu = 0.0;
  double delta_w_bv = 0.0;
  if (size_ >= 2)
  {
    const HistorySlot & newest = slot_from_back(0);
    const HistorySlot & prev = slot_from_back(1);
    delta_w_bu = newest.w_bu - prev.w_bu;
    delta_w_bv = newest.w_bv - prev.w_bv;
  }

  extra[0] = f32_clip20(e_ct / 0.25);
  extra[1] = f32_clip20(e_lag / 0.50);
  extra[2] = f32_clip20(eff_weight_action[0]);
  extra[3] = f32_clip20(eff_weight_action[1]);
  extra[4] = f32_clip20(eff_weight_action[2]);
  extra[5] = f32_clip20(eff_weight_action[3]);
  extra[6] = f32_clip20(tv_rms / 5.0);
  extra[7] = f32_clip20(jerk_rms / 5.0);
  extra[8] = f32_clip20(flip_rate);
  extra[9] = f32_clip20(vr_jitter / 0.25);
  extra[10] = f32_clip20(ect_abs_mean / 0.25);
  extra[11] = f32_clip20(delta_ect / 0.10);
  extra[12] = f32_clip20(wb_mag / 10.0);
  extra[13] = f32_clip20(delta_w_bu / 5.0);
  extra[14] = f32_clip20(delta_w_bv / 5.0);
  extra[15] = f32_clip20(std::abs(kappa_ahead - kappa_now) / 0.25);
  return extra;
}

Eigen::Matrix<double, 8, 1> PpoV103Policy::compute_v5_delay_8() const noexcept
{
  Eigen::Matrix<double, 8, 1> vals = Eigen::Matrix<double, 8, 1>::Zero();

  std::array<const HistorySlot *, kHistoryCapacity> selected;
  int n_j = 0;
  for (int i = size_ - 1; i >= 0; --i)
  {
    const HistorySlot & slot = slot_from_back(i);
    if (slot.lag_valid && n_j < kHistoryCapacity)
    {
      selected[static_cast<std::size_t>(n_j++)] = &slot;
    }
  }

  if (n_j > 0)
  {
    double num_u0 = 0.0;
    double den_u0 = 0.0;
    double num_r0 = 0.0;
    double den_r0 = 0.0;
    double num_r1 = 0.0;
    double den_r1 = 0.0;
    double num_asym = 0.0;
    double den_asym = 0.0;
    double e_sq_sum = 0.0;

    for (int j = 0; j < n_j; ++j)
    {
      const HistorySlot & slot = *selected[static_cast<std::size_t>(j)];
      const double e_u = slot.eps0[0] / 0.05;
      const double e_v = slot.eps0[1] / 0.05;
      const double e_r = slot.eps0[2] / 0.05;
      e_sq_sum += e_u * e_u + e_v * e_v + e_r * e_r;

      num_u0 += e_u * slot.df0;
      den_u0 += slot.df0 * slot.df0;
      num_r0 += e_r * slot.dt0;
      den_r0 += slot.dt0 * slot.dt0;
      num_r1 += e_r * slot.dt1;
      den_r1 += slot.dt1 * slot.dt1;
      num_asym += (slot.w_br / 2.0) * slot.f_cm;
      den_asym += slot.f_cm * slot.f_cm;
    }

    vals[0] = num_u0 / (den_u0 + 0.25);
    vals[1] = num_r0 / (den_r0 + 0.25);
    vals[2] = num_r1 / (den_r1 + 0.25);
    vals[3] = num_asym / (den_asym + 0.25);
    vals[4] = std::sqrt(e_sq_sum / static_cast<double>(3 * n_j));

    if (n_j >= 2)
    {
      int flips = 0;
      double ac_num = 0.0;
      double ac_den = 0.0;
      for (int i = 0; i + 1 < n_j; ++i)
      {
        const HistorySlot & s0 = *selected[static_cast<std::size_t>(i)];
        const HistorySlot & s1 = *selected[static_cast<std::size_t>(i + 1)];
        for (int c = 0; c < 3; ++c)
        {
          if (s0.eps0[c] * s1.eps0[c] < -1e-6) ++flips;
        }
        const Eigen::Vector3d es0 = s0.eps0 / 0.05;
        const Eigen::Vector3d es1 = s1.eps0 / 0.05;
        ac_num += es0.dot(es1);
        ac_den += es0.squaredNorm();
      }
      vals[5] = static_cast<double>(flips) / static_cast<double>(3 * (n_j - 1));
      vals[6] = ac_num / (ac_den + 0.25);

      std::array<Eigen::Vector2d, kHistoryCapacity> du_w;
      int ndu = 0;
      for (int i = size_ - 1; i >= 0; --i)
      {
        const HistorySlot & slot = slot_from_back(i);
        if (slot.du_valid && ndu < kHistoryCapacity)
        {
          du_w[static_cast<std::size_t>(ndu++)] = slot.du;
        }
      }
      if (ndu >= 2)
      {
        double du_num = 0.0;
        double du_den = 0.0;
        for (int i = 0; i + 1 < ndu; ++i)
        {
          const Eigen::Vector2d & a = du_w[static_cast<std::size_t>(i)];
          const Eigen::Vector2d & b = du_w[static_cast<std::size_t>(i + 1)];
          du_num += a.dot(b);
          du_den += a.squaredNorm();
        }
        vals[7] = du_num / (du_den + 1.0);
      }
    }
  }

  for (int i = 0; i < 8; ++i)
  {
    vals[i] = f32_clip10(vals[i]);
  }
  return vals;
}

ObsV5 PpoV103Policy::build_obs_v5(const PolicyInput & in) noexcept
{
  const usv_mpc::Vector6d & s = in.state6;
  const double xs = s[0];
  const double ys = s[1];
  const double psi = s[2];
  const double u = s[3];
  const double v = s[4];
  const double r = s[5];
  const double c_p = std::cos(psi);
  const double s_p = std::sin(psi);

  const ReferenceSample sample = sample_reference(in, xs, ys);
  const double e_psi = usv_mpc::normalize_angle(psi - sample.psi_ref);
  const Eigen::Vector2d fw = resolved_force_world(in);
  const double m_r = resolved_moment_r(in);
  const double w_bu = c_p * fw[0] + s_p * fw[1];
  const double w_bv = -s_p * fw[0] + c_p * fw[1];
  const Eigen::Vector2d prev_u = resolved_prev_control(in);

  record_tick(prev_u, v, r, sample.e_ct, w_bu, w_bv, in.last_eps0, m_r);

  Eigen::Vector4d eff_weight_action;
  for (int i = 0; i < 4; ++i)
  {
    eff_weight_action[i] = weight_state_.prev_action[i];
  }
  const Eigen::Matrix<double, 16, 1> extra16 = compute_extra16(
      sample.e_ct, sample.e_lag, eff_weight_action, sample.kappa_now, sample.kappa_ahead);
  const Eigen::Matrix<double, 8, 1> delay8 = compute_v5_delay_8();

  ObsV5 obs;
  int idx = 0;
  auto push = [&](double value) noexcept {
    obs[idx++] = f32_round(value);
  };

  push(u);
  push(v);
  push(r);
  push(s_p);
  push(c_p);
  push(std::sin(e_psi));
  push(std::cos(e_psi));
  push(sample.v_ref);
  push(sample.r_ref);

  const usv_mpc::ReferenceCache * cache = resolved_cache(in);
  if (sample.valid && cache != nullptr)
  {
    const int n = static_cast<int>(cache->size());
    for (int k = 0; k < kPpoLookaheadDim; ++k)
    {
      const double arc = sample.s0 + in.lookahead[static_cast<std::size_t>(k)];
      const auto it = std::upper_bound(cache->arcs.begin(), cache->arcs.end(), arc);
      const int raw_ik = static_cast<int>(it - cache->arcs.begin()) - 1;
      const int ik = std::clamp(raw_ik, 0, n - 1);
      const std::size_t ski = static_cast<std::size_t>(ik);
      const double dx_w = cache->xs[ski] - xs;
      const double dy_w = cache->ys[ski] - ys;
      push(c_p * dx_w + s_p * dy_w);
      push(-s_p * dx_w + c_p * dy_w);
      push(cache->kappas[ski]);
      push(cache->vs[ski]);
    }
  }
  else
  {
    for (int k = 0; k < kPpoLookaheadDim; ++k)
    {
      push(0.0);
      push(0.0);
      push(0.0);
      push(0.0);
    }
  }

  push(prev_u[0]);
  push(prev_u[1]);
  push(std::log1p(std::max(0.0, in.last_r0)));
  push(std::log1p(std::max(0.0, in.last_r1)));
  push(std::log1p(std::max(0.0, in.last_d2)));
  push(in.score);
  push(in.beta_gp);
  push(w_bu / 10.0);
  push(w_bv / 10.0);
  push(m_r / 2.0);
  push(in.gp_step_res[0] / 0.1);
  push(in.gp_step_res[1] / 0.1);
  push(in.gp_step_res[2] / 0.1);
  push(in.last_eps0[1] / 0.1);
  push(in.last_eps0[2] / 0.1);

  for (int i = 0; i < 16; ++i)
  {
    obs[56 + i] = extra16[i];
  }
  for (int i = 0; i < 8; ++i)
  {
    obs[72 + i] = delay8[i];
  }
  return obs;
}

PolicyOutput PpoV103Policy::step_ppo(const PolicyInput & in) noexcept
{
  const auto t0 = std::chrono::steady_clock::now();
  const ObsV5 obs = build_obs_v5(in);
  const Eigen::Vector4d raw = infer_raw_action(obs);

  Eigen::Vector4d clipped;
  for (int i = 0; i < 4; ++i)
  {
    const double target = std::clamp(raw[i], -1.0, 1.0);
    const double delta = std::clamp(
        target - weight_state_.prev_action[i],
        -kBoxMaxDeltaAction, kBoxMaxDeltaAction);
    weight_state_.prev_action[i] = std::clamp(
        weight_state_.prev_action[i] + delta, -1.0, 1.0);
    clipped[i] = weight_state_.prev_action[i];
  }
  weight_state_.initialized = true;

  double q_ct = kBoxInitQct;
  double q_psi = kBoxInitQpsi;
  double rd = kBoxInitRd;
  double rho_eso = kBoxInitRhoEso;
  decode_route_b_weights(weight_state_.prev_action, q_ct, q_psi, rd, rho_eso);
  weight_state_.q_ct = q_ct;
  weight_state_.q_psi = q_psi;
  weight_state_.rd = rd;
  weight_state_.rho_eso = rho_eso;

  const ReferenceSample sample = sample_reference(in, in.state6[0], in.state6[1]);
  const double delta_psi = analytic_delta_psi(in, sample.valid ? sample.kappa_ahead : 0.0);

  PolicyOutput out;
  out.q_ct = q_ct;
  out.q_psi = q_psi;
  out.rd = rd;
  out.rho_eso = rho_eso;
  out.lead_s = kBoxD12LeadS;
  out.delta_psi_ref = delta_psi;
  out.raw_action = raw;
  out.clipped_action = clipped;
  const auto t1 = std::chrono::steady_clock::now();
  out.policy_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  return out;
}

PolicyOutput PpoV103Policy::step_analytic_prior(const PolicyInput & in) const noexcept
{
  const ReferenceSample sample = sample_reference(in, in.state6[0], in.state6[1]);
  PolicyOutput out;
  out.q_ct = kPriorQct;
  out.q_psi = kPriorQpsi;
  out.rd = kPriorRd;
  out.rho_eso = kPriorRhoEso;
  out.lead_s = kFrozenLeadS;
  out.delta_psi_ref = analytic_delta_psi(in, sample.valid ? sample.kappa_ahead : 0.0);
  return out;
}

void PpoV103Policy::shape_and_unwrap_reference(
    Eigen::Matrix<double, 6, 21> & ref,
    const Eigen::Matrix<double, 21, 1> & chi_path,
    double current_psi,
    double delta_psi_ref,
    double dt)
{
  const double delta_psi = (delta_psi_ref != 0.0)
      ? std::clamp(delta_psi_ref, -kBoxD12PsiMaxRad, kBoxD12PsiMaxRad) : 0.0;
  for (int k = 0; k < 21; ++k)
  {
    ref(2, k) = chi_path[static_cast<Eigen::Index>(k)] + delta_psi;
  }

  double r_kin = 0.0;
  for (int k = 0; k < 21; ++k)
  {
    if (k + 1 < 21)
    {
      r_kin = usv_mpc::normalize_angle(ref(2, k + 1) - ref(2, k)) / dt;
    }
    ref(5, k) = r_kin;
  }

  double heading = current_psi;
  for (int k = 0; k < 21; ++k)
  {
    heading += usv_mpc::normalize_angle(ref(2, k) - heading);
    ref(2, k) = heading;
  }
}

}  // namespace usv_nmpc_controller

