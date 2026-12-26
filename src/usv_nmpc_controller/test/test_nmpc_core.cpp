#include <gtest/gtest.h>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "usv_nmpc_controller/acados_dynamic_backend.hpp"
#include "usv_nmpc_controller/gp_mean_predictor.hpp"
#include "usv_nmpc_controller/nmpc_core.hpp"
#include "usv_nmpc_controller/nmpc_constants.hpp"
#include "usv_nmpc_controller/ppo_weight_policy.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{
namespace
{

constexpr double kTol = 1e-12;

constexpr std::array<std::array<double, 5>, 5> kGpInputs = {{
  {0.8, 0.1, 0.05, 6.0, 4.0},
  {0.4, -0.25, 0.2, 10.0, 2.0},
  {1.1, 0.3, -0.15, 12.0, 9.0},
  {0.2, -0.4, -0.3, 2.0, 8.0},
  {0.6, 0.0, 0.0, 7.0, -1.0}
}};

constexpr std::array<std::array<double, 3>, 5> kGpRawRefs = {{
  {-0.005954930576301615, 0.0027734280930360455, -0.018823135195248142},
  {-0.0028694351336665375, 0.004430120854379993, -0.04043036667655997},
  {0.0004191846039138872, 0.0038069152133886064, -0.021956432628769562},
  {-0.0007342595317553548, -0.005726378541140775, 0.05506017242669259},
  {-0.002390604313909691, 0.0036119628686037686, -0.028278306481553273}
}};

constexpr std::array<std::array<double, 3>, 5> kGpMeanSymRefs = {{
  {-0.00614724550023504, 0.002771240872824876, -0.018879209870050317},
  {-0.0028791214080807516, 0.004457230761389042, -0.04023434441090501},
  {0.0005839188302576639, 0.00382568385467863, -0.022169976719510487},
  {-0.0013528696289948306, -0.005707896547832547, 0.05564472148952859},
  {-0.0024580041459928165, 0.003597466269013694, -0.02815645274095857}
}};

constexpr std::array<std::array<double, 4>, 5> kPpoRefActions = {{
  {0.5612140367247938, -0.5704086220106527, -0.011516142464252525, 0.10323119777086408},
  {0.2687435569057759, -0.7129027337391759, 0.1462562739299451, -0.16870770885048594},
  {0.3041032171088384, -0.7680510124471078, 0.04358210330019125, 0.05095531083308384},
  {0.5609135240691104, -0.7869031729298138, 0.3556129842583608, 0.4201670001225867},
  {0.5694832514923667, -0.7427935214159207, 0.3962648161299932, 0.503218271156024}
}};

constexpr std::array<std::array<double, kPpoObsDim>, 5> make_ppo_obs_refs() noexcept
{
  std::array<std::array<double, kPpoObsDim>, 5> out{};
  for (int k = 0; k < 5; ++k) {
    for (int i = 0; i < kPpoObsDim; ++i) {
      const int raw = (i * 37 + k * 53) % 401 - 200;
      out[static_cast<std::size_t>(k)][static_cast<std::size_t>(i)] =
        static_cast<double>(raw) / 20.0;
    }
  }
  return out;
}

constexpr auto kPpoObsRefs = make_ppo_obs_refs();

template<int N>
void expect_vector_near(
  const Eigen::Matrix<double, N, 1> & actual,
  const Eigen::Matrix<double, N, 1> & expected,
  double tol,
  const std::string & label)
{
  for (int i = 0; i < N; ++i) {
    EXPECT_NEAR(actual(i), expected(i), tol) << label << "[" << i << "]";
  }
}

template<int N>
void expect_vector_near_array(
  const Eigen::Matrix<double, N, 1> & actual,
  const std::array<double, N> & expected,
  double tol,
  const std::string & label)
{
  for (int i = 0; i < N; ++i) {
    EXPECT_NEAR(actual(i), expected[static_cast<std::size_t>(i)], tol)
      << label << "[" << i << "]";
  }
}

void expect_outputs_near(
  const NmpcStepOutput & actual,
  const NmpcStepOutput & expected,
  const std::string & label)
{
  EXPECT_EQ(actual.valid, expected.valid) << label;
  EXPECT_NEAR(actual.T_left, expected.T_left, kTol) << label;
  EXPECT_NEAR(actual.T_right, expected.T_right, kTol) << label;
  EXPECT_NEAR(actual.beta_gp, expected.beta_gp, kTol) << label;
  EXPECT_EQ(actual.gp_hash_matched, expected.gp_hash_matched) << label;
  EXPECT_NEAR(actual.q_ct, expected.q_ct, kTol) << label;
  EXPECT_NEAR(actual.q_psi, expected.q_psi, kTol) << label;
  EXPECT_NEAR(actual.rd, expected.rd, kTol) << label;
  EXPECT_NEAR(actual.rho_eso, expected.rho_eso, kTol) << label;
  expect_vector_near<6>(actual.next_state_02s, expected.next_state_02s, kTol,
                        label + ".next_state_02s");
  for (int row = 0; row < 6; ++row) {
    for (int col = 0; col < kNmpcN + 1; ++col) {
      EXPECT_NEAR(actual.X_pred(row, col), expected.X_pred(row, col), kTol)
        << label << ".X_pred(" << row << ", " << col << ")";
    }
  }
}

ReferenceInput make_curved_reference(
  double speed,
  std::size_t count = 200,
  double spacing = 0.25,
  double radius = 15.0)
{
  ReferenceInput ref;
  ref.path.reserve(count);
  ref.profile.reserve(count);
  const double dtheta = spacing / radius;
  for (std::size_t i = 0; i < count; ++i) {
    const double theta = static_cast<double>(i) * dtheta;
    const double x = radius * std::sin(theta);
    const double y = radius * (1.0 - std::cos(theta));
    ref.path.push_back({x, y, theta});
    const double t = static_cast<double>(i) * spacing / speed;
    ref.profile.push_back({speed, 0.0, speed / radius, t});
  }
  ref.path_stamp = {0, 0};
  ref.profile_stamp = {0, 0};
  ref.path_sequence = 1;
  ref.profile_sequence = 1;
  return ref;
}

ReferenceInput make_straight_reference(
  double speed,
  std::size_t count = 200,
  double spacing = 0.25)
{
  ReferenceInput ref;
  ref.path.reserve(count);
  ref.profile.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const double x = static_cast<double>(i) * spacing;
    ref.path.push_back({x, 0.0, 0.0});
    const double t = static_cast<double>(i) * spacing / speed;
    ref.profile.push_back({speed, 0.0, 0.0, t});
  }
  ref.path_stamp = {0, 0};
  ref.profile_stamp = {0, 0};
  ref.path_sequence = 1;
  ref.profile_sequence = 1;
  return ref;
}

HydroParams make_modified_hydro()
{
  HydroParams hydro{};
  hydro.mass = 17.5;
  hydro.Iz = 2.6;
  hydro.Xu = -1.8;
  hydro.Xuu = -10.0;
  return hydro;
}

PolicyObservation to_observation(
  const std::array<double, kPpoObsDim> & values) noexcept
{
  PolicyObservation obs;
  for (int i = 0; i < kPpoObsDim; ++i) {
    obs(i) = values[static_cast<std::size_t>(i)];
  }
  return obs;
}

inline double ref_f32_round(double value) noexcept
{
  return static_cast<double>(static_cast<float>(value));
}

inline double ref_f32_clip20(double value) noexcept
{
  const float fv = static_cast<float>(value);
  return static_cast<double>(std::max(-20.0f, std::min(20.0f, fv)));
}

inline double ref_f32_clip10(double value) noexcept
{
  const float fv = static_cast<float>(value);
  return static_cast<double>(std::max(-10.0f, std::min(10.0f, fv)));
}

inline double ref_log_encode(double val, double lo, double hi) noexcept
{
  const double mid = 0.5 * (std::log(lo) + std::log(hi));
  const double half = 0.5 * (std::log(hi) - std::log(lo));
  return std::clamp((std::log(val) - mid) / half, -1.0, 1.0);
}

inline double ref_lin_encode(double val, double lo, double hi) noexcept
{
  const double mid = 0.5 * (lo + hi);
  const double half = 0.5 * (hi - lo);
  return std::clamp((val - mid) / half, -1.0, 1.0);
}

struct RefObsSample
{
  bool valid = false;
  double psi_ref = 0.0;
  double v_ref = 0.0;
  double r_ref = 0.0;
  double s0 = 0.0;
  double kappa_now = 0.0;
  double kappa_ahead = 0.0;
  double e_ct = 0.0;
  double e_lag = 0.0;
};

RefObsSample ref_obs_sample(const PolicyInput & in) noexcept
{
  RefObsSample out;
  const ReferenceCache * cache = in.cache;
  if (cache == nullptr || cache->empty()) {
    return out;
  }
  const int n = static_cast<int>(cache->size());
  const int idx = std::clamp(in.prog_idx, 0, n - 1);
  const std::size_t si = static_cast<std::size_t>(idx);
  out.valid = true;
  out.psi_ref = cache->psis[si];
  out.v_ref = cache->vs[si];
  out.r_ref = cache->rs[si];
  out.s0 = cache->arcs[si];
  out.kappa_now = cache->kappas[si];
  out.kappa_ahead = cache->kappa_ahead[si];
  const double dx = in.state6(0) - cache->xs[si];
  const double dy = in.state6(1) - cache->ys[si];
  const double c = std::cos(out.psi_ref);
  const double s = std::sin(out.psi_ref);
  out.e_lag = c * dx + s * dy;
  out.e_ct = -s * dx + c * dy;
  return out;
}

// Independent inline port of the Python ObsV4HistoryBuffer reference
// (window=4, window_v5=8, maxlen=11).
struct RefObsSlot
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

struct RefObsV4HistoryBuffer
{
  static constexpr int kWindow = 4;
  static constexpr int kWindowV5 = 8;
  static constexpr int kMaxLen = kWindowV5 + 3;

  std::deque<RefObsSlot> slots;
  Eigen::Vector4d prev_action = Eigen::Vector4d::Zero();

  RefObsV4HistoryBuffer()
  {
    prev_action[0] = ref_log_encode(kBoxInitQct, kBoxQctMin, kBoxQctMax);
    prev_action[1] = ref_log_encode(kBoxInitQpsi, kBoxQpsiMin, kBoxQpsiMax);
    prev_action[2] = ref_log_encode(kBoxInitRd, kBoxRdMin, kBoxRdMax);
    prev_action[3] = ref_lin_encode(kBoxInitRhoEso, kBoxRhoEsoMin, kBoxRhoEsoMax);
  }

  const RefObsSlot & from_back(int back) const
  {
    return slots[slots.size() - 1 - static_cast<std::size_t>(back)];
  }

  void push(const PolicyInput & in)
  {
    const RefObsSample sample = ref_obs_sample(in);
    const double psi = in.state6(2);
    const double c = std::cos(psi);
    const double s = std::sin(psi);

    RefObsSlot slot;
    slot.u_applied = in.prev_thrust;
    slot.vr = Eigen::Vector2d(in.state6(4), in.state6(5));
    slot.eps0 = in.last_eps0;
    slot.e_ct = sample.e_ct;
    slot.w_bu = c * in.force_world[0] + s * in.force_world[1];
    slot.w_bv = -s * in.force_world[0] + c * in.force_world[1];
    slot.w_br = in.moment_r;

    const int size = static_cast<int>(slots.size());
    if (size >= 1) {
      slot.du = slot.u_applied - from_back(0).u_applied;
      slot.du_valid = true;
    }
    if (size >= 3) {
      const Eigen::Vector2d u1 = from_back(0).u_applied;
      const Eigen::Vector2d u2 = from_back(1).u_applied;
      const Eigen::Vector2d u3 = from_back(2).u_applied;
      slot.df0 = ((u1[0] + u1[1]) - (u2[0] + u2[1])) / 10.0;
      slot.dt0 = ((u1[1] - u1[0]) - (u2[1] - u2[0])) / 10.0;
      slot.dt1 = ((u2[1] - u2[0]) - (u3[1] - u3[0])) / 10.0;
      slot.f_cm = (u1[0] + u1[1]) / 20.0;
      slot.lag_valid = true;
    }

    slots.push_back(slot);
    while (static_cast<int>(slots.size()) > kMaxLen) {
      slots.pop_front();
    }
  }

  Eigen::Matrix<double, 16, 1> compute_extra16(
    const RefObsSample & sample,
    const Eigen::Vector4d & eff_weight_action) const
  {
    Eigen::Matrix<double, 16, 1> extra = Eigen::Matrix<double, 16, 1>::Zero();
    const int size = static_cast<int>(slots.size());
    const int n5 = std::min(size, 5);

    std::array<Eigen::Vector2d, 5> u_pts{};
    std::array<Eigen::Vector2d, 5> vr_pts{};
    for (int i = 0; i < n5; ++i) {
      const RefObsSlot & slot = from_back(n5 - 1 - i);
      u_pts[static_cast<std::size_t>(i)] = slot.u_applied;
      vr_pts[static_cast<std::size_t>(i)] = slot.vr;
    }

    std::array<Eigen::Vector2d, 4> du{};
    int du_len = 0;
    double tv_rms = 0.0;
    double jerk_rms = 0.0;
    double flip_rate = 0.0;
    if (n5 >= 2) {
      double sq_sum = 0.0;
      for (int i = 0; i < n5 - 1; ++i) {
        const Eigen::Vector2d d =
          u_pts[static_cast<std::size_t>(i + 1)] - u_pts[static_cast<std::size_t>(i)];
        du[static_cast<std::size_t>(du_len++)] = d;
        sq_sum += d[0] * d[0] + d[1] * d[1];
      }
      tv_rms = std::sqrt(sq_sum / static_cast<double>(2 * du_len));
    }
    if (du_len >= 2) {
      const int m = du_len - 1;
      double j_sq = 0.0;
      int flips = 0;
      for (int i = 0; i < m; ++i) {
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
    if (n5 >= 2) {
      double sq_sum = 0.0;
      int cnt = 0;
      for (int i = 0; i < n5 - 1; ++i) {
        const Eigen::Vector2d d =
          vr_pts[static_cast<std::size_t>(i + 1)] - vr_pts[static_cast<std::size_t>(i)];
        const double dr_scaled = 2.0 * d[1];
        sq_sum += d[0] * d[0] + dr_scaled * dr_scaled;
        ++cnt;
      }
      vr_jitter = std::sqrt(sq_sum / static_cast<double>(2 * cnt));
    }

    const int n_ect = std::min(size, 4);
    double ect_abs_mean = std::abs(sample.e_ct);
    if (n_ect > 0) {
      double sum = 0.0;
      for (int i = 0; i < n_ect; ++i) {
        sum += std::abs(from_back(i).e_ct);
      }
      ect_abs_mean = sum / static_cast<double>(n_ect);
    }
    const double delta_ect = (size >= 2) ?
      (from_back(0).e_ct - from_back(1).e_ct) : 0.0;

    const int n_wb = std::min(size, 4);
    double wb_mag = 0.0;
    if (n_wb > 0) {
      double sum = 0.0;
      for (int i = 0; i < n_wb; ++i) {
        const RefObsSlot & slot = from_back(i);
        sum += Eigen::Vector2d(slot.w_bu, slot.w_bv).norm();
      }
      wb_mag = sum / static_cast<double>(n_wb);
    }
    double delta_w_bu = 0.0;
    double delta_w_bv = 0.0;
    if (size >= 2) {
      delta_w_bu = from_back(0).w_bu - from_back(1).w_bu;
      delta_w_bv = from_back(0).w_bv - from_back(1).w_bv;
    }

    extra[0] = ref_f32_clip20(sample.e_ct / 0.25);
    extra[1] = ref_f32_clip20(sample.e_lag / 0.50);
    extra[2] = ref_f32_clip20(eff_weight_action[0]);
    extra[3] = ref_f32_clip20(eff_weight_action[1]);
    extra[4] = ref_f32_clip20(eff_weight_action[2]);
    extra[5] = ref_f32_clip20(eff_weight_action[3]);
    extra[6] = ref_f32_clip20(tv_rms / 5.0);
    extra[7] = ref_f32_clip20(jerk_rms / 5.0);
    extra[8] = ref_f32_clip20(flip_rate);
    extra[9] = ref_f32_clip20(vr_jitter / 0.25);
    extra[10] = ref_f32_clip20(ect_abs_mean / 0.25);
    extra[11] = ref_f32_clip20(delta_ect / 0.10);
    extra[12] = ref_f32_clip20(wb_mag / 10.0);
    extra[13] = ref_f32_clip20(delta_w_bu / 5.0);
    extra[14] = ref_f32_clip20(delta_w_bv / 5.0);
    extra[15] = ref_f32_clip20(
      std::abs(sample.kappa_ahead - sample.kappa_now) / 0.25);
    return extra;
  }

  Eigen::Matrix<double, 8, 1> compute_delay8() const
  {
    Eigen::Matrix<double, 8, 1> vals = Eigen::Matrix<double, 8, 1>::Zero();
    const int size = static_cast<int>(slots.size());

    std::array<const RefObsSlot *, kWindowV5> selected{};
    int n_j = 0;
    for (int back = 0; back < size && n_j < kWindowV5; ++back) {
      const RefObsSlot & slot = from_back(back);
      if (slot.lag_valid) {
        selected[static_cast<std::size_t>(n_j++)] = &slot;
      }
    }
    std::reverse(selected.begin(), selected.begin() + n_j);

    if (n_j > 0) {
      double num_u0 = 0.0;
      double den_u0 = 0.0;
      double num_r0 = 0.0;
      double den_r0 = 0.0;
      double num_r1 = 0.0;
      double den_r1 = 0.0;
      double num_asym = 0.0;
      double den_asym = 0.0;
      double e_sq_sum = 0.0;
      for (int j = 0; j < n_j; ++j) {
        const RefObsSlot & slot = *selected[static_cast<std::size_t>(j)];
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

      if (n_j >= 2) {
        int flips = 0;
        double ac_num = 0.0;
        double ac_den = 0.0;
        for (int i = 0; i + 1 < n_j; ++i) {
          const RefObsSlot & s0 = *selected[static_cast<std::size_t>(i)];
          const RefObsSlot & s1 = *selected[static_cast<std::size_t>(i + 1)];
          for (int c = 0; c < 3; ++c) {
            if (s0.eps0[c] * s1.eps0[c] < -1e-6) ++flips;
          }
          const Eigen::Vector3d es0 = s0.eps0 / 0.05;
          const Eigen::Vector3d es1 = s1.eps0 / 0.05;
          ac_num += es0.dot(es1);
          ac_den += es0.squaredNorm();
        }
        vals[5] = static_cast<double>(flips) / static_cast<double>(3 * (n_j - 1));
        vals[6] = ac_num / (ac_den + 0.25);

        std::array<Eigen::Vector2d, kWindowV5> du_w{};
        int ndu = 0;
        for (int back = 0; back < size && ndu < kWindowV5; ++back) {
          const RefObsSlot & slot = from_back(back);
          if (slot.du_valid) {
            du_w[static_cast<std::size_t>(ndu++)] = slot.du;
          }
        }
        std::reverse(du_w.begin(), du_w.begin() + ndu);
        if (ndu >= 2) {
          double du_num = 0.0;
          double du_den = 0.0;
          for (int i = 0; i + 1 < ndu; ++i) {
            const Eigen::Vector2d & a = du_w[static_cast<std::size_t>(i)];
            const Eigen::Vector2d & b = du_w[static_cast<std::size_t>(i + 1)];
            du_num += a.dot(b);
            du_den += a.squaredNorm();
          }
          vals[7] = du_num / (du_den + 1.0);
        }
      }
    }
    for (int i = 0; i < 8; ++i) {
      vals[i] = ref_f32_clip10(vals[i]);
    }
    return vals;
  }

  PolicyObservation build(const PolicyInput & in)
  {
    push(in);
    const RefObsSample sample = ref_obs_sample(in);
    const Vector6d & s = in.state6;
    const double xs = s[0];
    const double ys = s[1];
    const double psi = s[2];
    const double u = s[3];
    const double v = s[4];
    const double r = s[5];
    const double c_p = std::cos(psi);
    const double s_p = std::sin(psi);
    const double e_psi = normalize_angle(psi - sample.psi_ref);
    const double w_bu = c_p * in.force_world[0] + s_p * in.force_world[1];
    const double w_bv = -s_p * in.force_world[0] + c_p * in.force_world[1];
    const Eigen::Vector2d prev_u = in.prev_thrust;

    const Eigen::Matrix<double, 16, 1> extra16 = compute_extra16(sample, prev_action);
    const Eigen::Matrix<double, 8, 1> delay8 = compute_delay8();

    PolicyObservation obs;
    int idx = 0;
    auto push_value = [&](double value) noexcept {
        obs[idx++] = ref_f32_round(value);
      };
    push_value(u);
    push_value(v);
    push_value(r);
    push_value(s_p);
    push_value(c_p);
    push_value(std::sin(e_psi));
    push_value(std::cos(e_psi));
    push_value(sample.v_ref);
    push_value(sample.r_ref);

    const ReferenceCache * cache = in.cache;
    if (sample.valid && cache != nullptr) {
      const int n = static_cast<int>(cache->size());
      for (int k = 0; k < kPpoLookaheadDim; ++k) {
        const double arc = sample.s0 + in.lookahead[static_cast<std::size_t>(k)];
        const auto it = std::upper_bound(cache->arcs.begin(), cache->arcs.end(), arc);
        const int raw_ik = static_cast<int>(it - cache->arcs.begin()) - 1;
        const int ik = std::clamp(raw_ik, 0, n - 1);
        const std::size_t ski = static_cast<std::size_t>(ik);
        const double dx_w = cache->xs[ski] - xs;
        const double dy_w = cache->ys[ski] - ys;
        push_value(c_p * dx_w + s_p * dy_w);
        push_value(-s_p * dx_w + c_p * dy_w);
        push_value(cache->kappas[ski]);
        push_value(cache->vs[ski]);
      }
    } else {
      for (int k = 0; k < kPpoLookaheadDim; ++k) {
        push_value(0.0);
        push_value(0.0);
        push_value(0.0);
        push_value(0.0);
      }
    }

    push_value(prev_u[0]);
    push_value(prev_u[1]);
    push_value(std::log1p(std::max(0.0, in.last_r0)));
    push_value(std::log1p(std::max(0.0, in.last_r1)));
    push_value(std::log1p(std::max(0.0, in.last_d2)));
    push_value(in.score);
    push_value(in.beta_gp);
    push_value(w_bu / 10.0);
    push_value(w_bv / 10.0);
    push_value(in.moment_r / 2.0);
    push_value(in.gp_step_res[0] / 0.1);
    push_value(in.gp_step_res[1] / 0.1);
    push_value(in.gp_step_res[2] / 0.1);
    push_value(in.last_eps0[1] / 0.1);
    push_value(in.last_eps0[2] / 0.1);

    for (int i = 0; i < 16; ++i) {
      obs[56 + i] = extra16[i];
    }
    for (int i = 0; i < 8; ++i) {
      obs[72 + i] = delay8[i];
    }
    return obs;
  }

  Eigen::Vector4d update_action(const Eigen::Vector4d & raw)
  {
    Eigen::Vector4d clipped;
    for (int i = 0; i < 4; ++i) {
      const double target = std::clamp(raw[i], -1.0, 1.0);
      const double delta = std::clamp(
        target - prev_action[i], -kBoxMaxDeltaAction, kBoxMaxDeltaAction);
      prev_action[i] = std::clamp(prev_action[i] + delta, -1.0, 1.0);
      clipped[i] = prev_action[i];
    }
    return clipped;
  }
};

PolicyInput make_varied_policy_input(
  const ReferenceCache & cache, int tick)
{
  const double t = static_cast<double>(tick);
  PolicyInput in;
  in.state6 <<
    0.3 * t,
    0.05 * std::sin(0.4 * t),
    0.1 * std::cos(0.3 * t),
    0.9 + 0.1 * std::sin(0.7 * t),
    0.05 * std::cos(0.5 * t),
    0.08 * std::sin(0.6 * t);
  in.cache = &cache;
  in.prog_idx = tick % static_cast<int>(cache.size());
  in.prev_thrust <<
    1.5 + 0.8 * std::sin(0.45 * t),
    -1.2 + 0.7 * std::cos(0.35 * t);
  in.force_world << 0.4 * std::sin(0.2 * t), 0.3 * std::cos(0.25 * t);
  in.moment_r = 0.2 * std::sin(0.35 * t);
  in.beta_gp = 0.2 + 0.05 * t;
  in.score = 0.1 * std::cos(0.3 * t);
  in.last_r0 = 0.5 + 0.1 * t;
  in.last_r1 = 0.3 + 0.05 * std::sin(t);
  in.last_d2 = 0.2 + 0.04 * t;
  in.last_eps0 <<
    0.05 * std::sin(0.5 * t),
    0.03 * std::cos(0.4 * t),
    0.02 * std::sin(0.6 * t);
  in.gp_step_res <<
    0.04 * std::sin(0.3 * t),
    0.03 * std::cos(0.2 * t),
    0.02 * std::sin(0.4 * t);
  return in;
}

}  // namespace

TEST(NmpcCoreTest, AcadosMultiInstanceIsolation)
{
  const auto ref = make_curved_reference(1.0);
  const auto cache = ReferenceCache::build(ref, 1.0, 0.6);

  NmpcConfig cfg_a;
  cfg_a.hydro = HydroParams{};
  cfg_a.T_min = -25.0;
  cfg_a.T_max = 25.0;

  NmpcConfig cfg_b;
  cfg_b.hydro = make_modified_hydro();
  cfg_b.T_min = -18.0;
  cfg_b.T_max = 22.0;

  std::array<NmpcStepOutput, 5> iso_a{};
  std::array<NmpcStepOutput, 5> iso_b{};

  auto run_isolated = [&](const NmpcConfig & cfg, std::array<NmpcStepOutput, 5> & outputs) {
    NmpcCore core(cfg);
    USVDynamicModel model(kNmpcDt, 4, cfg.hydro);
    Vector6d state;
    state << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;
    for (int step = 0; step < 5; ++step) {
      const auto idx = static_cast<std::size_t>(step);
      outputs[idx] = core.step(state, cache, 1.0, kNmpcDt);
      ASSERT_TRUE(outputs[idx].valid)
        << "isolated step " << step << " failed: " << outputs[idx].error;
      state = model.forward(
        state, Eigen::Vector2d(outputs[idx].T_left, outputs[idx].T_right));
      ASSERT_TRUE(state.allFinite());
    }
  };

  run_isolated(cfg_a, iso_a);
  run_isolated(cfg_b, iso_b);

  NmpcCore core_a(cfg_a);
  NmpcCore core_b(cfg_b);
  USVDynamicModel model_a(kNmpcDt, 4, cfg_a.hydro);
  USVDynamicModel model_b(kNmpcDt, 4, cfg_b.hydro);
  Vector6d state_a;
  Vector6d state_b;
  state_a << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;
  state_b << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;

  for (int step = 0; step < 5; ++step) {
    const auto idx = static_cast<std::size_t>(step);
    const auto out_a = core_a.step(state_a, cache, 1.0, kNmpcDt);
    const auto out_b = core_b.step(state_b, cache, 1.0, kNmpcDt);
    ASSERT_TRUE(out_a.valid) << "A interleaved step " << step << ": " << out_a.error;
    ASSERT_TRUE(out_b.valid) << "B interleaved step " << step << ": " << out_b.error;
    expect_outputs_near(out_a, iso_a[idx], "A[" + std::to_string(step) + "]");
    expect_outputs_near(out_b, iso_b[idx], "B[" + std::to_string(step) + "]");

    state_a = model_a.forward(
      state_a, Eigen::Vector2d(out_a.T_left, out_a.T_right));
    state_b = model_b.forward(
      state_b, Eigen::Vector2d(out_b.T_left, out_b.T_right));
    ASSERT_TRUE(state_a.allFinite());
    ASSERT_TRUE(state_b.allFinite());
  }
}

TEST(NmpcCoreTest, PpoWeightPolicyExactParityAndZ2Symmetry)
{
  for (int k = 0; k < 5; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    const PolicyObservation obs = to_observation(kPpoObsRefs[idx]);
    const Eigen::Vector4d action = PpoWeightPolicy::infer_raw_action(obs);
    expect_vector_near_array<4>(
      action, kPpoRefActions[idx], kTol, "ppo_ref[" + std::to_string(k) + "]");

    const PolicyObservation reflected = PpoWeightPolicy::reflect_observation(obs);
    const Eigen::Vector4d reflected_action = PpoWeightPolicy::infer_raw_action(reflected);
    expect_vector_near<4>(
      reflected_action, action, kTol,
      "ppo_reflection[" + std::to_string(k) + "]");
  }

  const auto ref = make_curved_reference(1.0);
  const auto cache = ReferenceCache::build(ref, 1.0, 0.6);
  PolicyInput input;
  input.state6 << 0.8, 0.2, 0.1, 1.0, 0.05, 0.02;
  input.cache = &cache;
  input.prog_idx = 4;
  input.prev_thrust << 4.0, 4.0;
  input.beta_gp = 0.5;
  input.score = 0.2;

  PpoWeightPolicy policy;
  policy.reset();
  const auto first_out = policy.step_ppo(input);
  EXPECT_TRUE(first_out.raw_action.allFinite());
  EXPECT_TRUE(first_out.clipped_action.allFinite());
  for (int i = 0; i < 4; ++i) {
    EXPECT_LE(std::abs(first_out.clipped_action(i)), 1.0 + kTol);
  }
  EXPECT_LE(first_out.q_ct / first_out.q_psi, kBoxMaxQctToQpsiRatio + kTol);

  const std::array<double, 4> forced_prev = {1.0, -1.0, 1.0, -1.0};
  auto & weight_state = const_cast<WeightModulationState &>(policy.weight_state());
  for (int i = 0; i < 4; ++i) {
    weight_state.prev_action[i] = forced_prev[static_cast<std::size_t>(i)];
  }
  weight_state.initialized = true;
  const auto slew_out = policy.step_ppo(input);
  for (int i = 0; i < 4; ++i) {
    EXPECT_LE(
      std::abs(slew_out.clipped_action(i) - forced_prev[static_cast<std::size_t>(i)]),
      kBoxMaxDeltaAction + kTol)
      << "slew component " << i;
  }
  EXPECT_LE(slew_out.q_ct / slew_out.q_psi, kBoxMaxQctToQpsiRatio + kTol);

  PolicyInput extreme = input;
  extreme.state6 << 0.0, 0.0, 0.0, 5.0, 2.0, 2.0;
  extreme.prev_thrust << 100.0, -100.0;
  extreme.force_world << 500.0, -500.0;
  extreme.moment_r = 500.0;
  extreme.beta_gp = 1.0;
  extreme.score = 10.0;
  extreme.last_r0 = 100.0;
  extreme.last_r1 = 100.0;
  extreme.last_d2 = 100.0;
  extreme.last_eps0 << 100.0, -100.0, 100.0;
  extreme.gp_step_res << 100.0, -100.0, 100.0;

  policy.reset();
  const auto extreme_out = policy.step_ppo(extreme);
  EXPECT_TRUE(extreme_out.raw_action.allFinite());
  EXPECT_TRUE(extreme_out.clipped_action.allFinite());
  EXPECT_GE(extreme_out.q_ct, kBoxQctMin - kTol);
  EXPECT_LE(extreme_out.q_ct, kBoxQctMax + kTol);
  EXPECT_GE(extreme_out.q_psi, kBoxQpsiMin - kTol);
  EXPECT_LE(extreme_out.q_psi, kBoxQpsiMax + kTol);
  EXPECT_GE(extreme_out.rd, kBoxRdMin - kTol);
  EXPECT_LE(extreme_out.rd, kBoxRdMax + kTol);
  EXPECT_GE(extreme_out.rho_eso, kBoxRhoEsoMin - kTol);
  EXPECT_LE(extreme_out.rho_eso, kBoxRhoEsoMax + kTol);
  EXPECT_LE(extreme_out.q_ct / extreme_out.q_psi, kBoxMaxQctToQpsiRatio + kTol);
}

TEST(NmpcCoreTest, GpMeanExactParityAndZ2Symmetry)
{
  for (int k = 0; k < 5; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    Eigen::Matrix<double, 5, 1> z;
    for (int d = 0; d < 5; ++d) {
      z(d) = kGpInputs[idx][static_cast<std::size_t>(d)];
    }

    const Eigen::Vector3d raw = GpMeanPredictor::predict_raw(z);
    expect_vector_near_array<3>(
      raw, kGpRawRefs[idx], kTol, "gp_raw[" + std::to_string(k) + "]");

    const auto pred = GpMeanPredictor::predict_mean(z, true);
    EXPECT_FALSE(pred.ood) << "gp[" << k << "] unexpectedly OOD";
    expect_vector_near_array<3>(
      pred.mean, kGpMeanSymRefs[idx], kTol,
      "gp_mean[" + std::to_string(k) + "]");

    Eigen::Matrix<double, 5, 1> mirror;
    mirror << z(0), -z(1), -z(2), z(4), z(3);
    const auto mirrored = GpMeanPredictor::predict_mean(mirror, true);
    EXPECT_EQ(mirrored.ood, pred.ood) << "mirror_ood[" << k << "]";
    const Eigen::Vector3d expected_mirror(pred.mean(0), -pred.mean(1), -pred.mean(2));
    expect_vector_near<3>(
      mirrored.mean, expected_mirror, kTol,
      "gp_mirror[" + std::to_string(k) + "]");
  }

  Eigen::Matrix<double, 5, 1> extreme;
  extreme << 50.0, 50.0, 50.0, 500.0, 500.0;
  const auto ood = GpMeanPredictor::predict_mean(extreme, true);
  EXPECT_TRUE(ood.ood);
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(ood.mean(i), 0.0);
  }

  EXPECT_TRUE(GpMeanPredictor::hydro_matches_gp_nominal(HydroParams{}));
}

TEST(NmpcCoreTest, Mc1HydroPriorityAndHashMismatch)
{
  NmpcConfig cfg;
  cfg.hydro.Xu *= 1.25;
  const double modified_xu = cfg.hydro.Xu;

  NmpcCore core(cfg);
  EXPECT_FALSE(core.gp_hash_matched());
  const auto p_global = core.backend_p_global();
  EXPECT_NEAR(p_global(9), modified_xu, kTol);

  const auto ref = make_curved_reference(0.9);
  const auto cache = ReferenceCache::build(ref, 0.9, 0.6);
  USVDynamicModel model(kNmpcDt, 4, cfg.hydro);
  Vector6d state;
  state << 0.0, 0.0, 0.0, 0.8, 0.0, 0.0;

  for (int step = 0; step < 5; ++step) {
    const auto out = core.step(state, cache, 0.9, kNmpcDt);
    EXPECT_TRUE(out.valid) << "step " << step << ": " << out.error;
    EXPECT_TRUE(std::isfinite(out.T_left)) << "step " << step;
    EXPECT_TRUE(std::isfinite(out.T_right)) << "step " << step;
    EXPECT_GE(out.beta_gp, 0.0) << "step " << step;
    EXPECT_LE(out.beta_gp, 1.0) << "step " << step;
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
    EXPECT_TRUE(state.allFinite()) << "step " << step;
  }
}

TEST(NmpcCoreTest, ClosedLoopSmokePAndL)
{
  const auto ref = make_curved_reference(1.2);
  const auto cache = ReferenceCache::build(ref, 1.2, 0.6);

  for (const bool ppo_enabled : {false, true}) {
    SCOPED_TRACE(ppo_enabled ? "ppo_enabled=true (L)" : "ppo_enabled=false (P)");
    NmpcConfig cfg;
    cfg.ppo_enabled = ppo_enabled;
    cfg.cruise_speed = 1.2;
    NmpcCore core(cfg);
    USVDynamicModel model(kNmpcDt, 4, cfg.hydro);

    Vector6d state;
    state << 0.0, 0.0, 0.0, 1.2, 0.0, 0.0;
    double prev_t_left = 0.0;
    double prev_t_right = 0.0;
    double prev_x = state(0);
    double prev_y = state(1);
    double distance = 0.0;

    for (int tick = 0; tick < 25; ++tick) {
      const auto out = core.step(state, cache, 1.2, kNmpcDt);
      ASSERT_TRUE(out.valid) << "tick " << tick << ": " << out.error;
      ASSERT_TRUE(std::isfinite(out.T_left)) << "tick " << tick;
      ASSERT_TRUE(std::isfinite(out.T_right)) << "tick " << tick;
      EXPECT_GE(out.T_left, cfg.T_min - 1e-9) << "tick " << tick;
      EXPECT_LE(out.T_left, cfg.T_max + 1e-9) << "tick " << tick;
      EXPECT_GE(out.T_right, cfg.T_min - 1e-9) << "tick " << tick;
      EXPECT_LE(out.T_right, cfg.T_max + 1e-9) << "tick " << tick;
      EXPECT_LE(
        std::abs(out.T_left - prev_t_left), cfg.dT_max * 0.2 + 1e-2)
        << "tick " << tick << " left slew";
      EXPECT_LE(
        std::abs(out.T_right - prev_t_right), cfg.dT_max * 0.2 + 1e-2)
        << "tick " << tick << " right slew";
      EXPECT_GE(out.beta_gp, 0.0) << "tick " << tick;
      EXPECT_LE(out.beta_gp, 1.0) << "tick " << tick;
      EXPECT_TRUE(out.gp_hash_matched) << "tick " << tick;
      EXPECT_TRUE(core.gp_hash_matched()) << "tick " << tick;

      state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
      ASSERT_TRUE(state.allFinite()) << "tick " << tick;
      distance += std::hypot(state(0) - prev_x, state(1) - prev_y);
      prev_x = state(0);
      prev_y = state(1);
      prev_t_left = out.T_left;
      prev_t_right = out.T_right;
    }

    EXPECT_GT(distance, 5.0);
  }
}

TEST(NmpcCoreTest, HeadingJumpResetGuard)
{
  const auto ref = make_straight_reference(1.0);
  const auto cache = ReferenceCache::build(ref, 1.0, 0.6);
  NmpcConfig cfg;
  cfg.cruise_speed = 1.0;
  NmpcCore core(cfg);
  USVDynamicModel model(kNmpcDt, 4, cfg.hydro);

  Vector6d state;
  state << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;

  for (int tick = 0; tick < 3; ++tick) {
    const auto out = core.step(state, cache, 1.0, kNmpcDt);
    ASSERT_TRUE(out.valid) << "pre-jump tick " << tick << ": " << out.error;
    ASSERT_TRUE(std::isfinite(out.T_left));
    ASSERT_TRUE(std::isfinite(out.T_right));
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
    ASSERT_TRUE(state.allFinite());
  }

  state(2) += kPi;
  const auto jump_out = core.step(state, cache, 1.0, kNmpcDt);
  EXPECT_TRUE(jump_out.valid) << "jump step: " << jump_out.error;
  EXPECT_TRUE(std::isfinite(jump_out.T_left));
  EXPECT_TRUE(std::isfinite(jump_out.T_right));
  EXPECT_TRUE(jump_out.next_state_02s.allFinite());
  EXPECT_TRUE(jump_out.X_pred.allFinite());

  state = model.forward(
    state, Eigen::Vector2d(jump_out.T_left, jump_out.T_right));
  ASSERT_TRUE(state.allFinite());

  core.reset();
  core.reset_path_progress();
  for (int tick = 0; tick < 5; ++tick) {
    const auto out = core.step(state, cache, 1.0, kNmpcDt);
    EXPECT_TRUE(out.valid) << "post-reset tick " << tick << ": " << out.error;
    EXPECT_TRUE(std::isfinite(out.T_left));
    EXPECT_TRUE(std::isfinite(out.T_right));
    EXPECT_TRUE(out.next_state_02s.allFinite());
    EXPECT_TRUE(out.X_pred.allFinite());
    EXPECT_GE(out.T_left, cfg.T_min - 1e-9);
    EXPECT_LE(out.T_left, cfg.T_max + 1e-9);
    EXPECT_GE(out.T_right, cfg.T_min - 1e-9);
    EXPECT_LE(out.T_right, cfg.T_max + 1e-9);
    state = model.forward(
      state, Eigen::Vector2d(out.T_left, out.T_right));
    ASSERT_TRUE(state.allFinite());
  }
}

TEST(NmpcCoreTest, PpoHistoryMultiStepNoDoublePushAnd11SlotDelay)
{
  const auto ref = make_curved_reference(1.0);
  const auto cache = ReferenceCache::build(ref, 1.0, 0.6);

  PpoWeightPolicy policy;
  policy.reset();
  RefObsV4HistoryBuffer reference;
  std::vector<Eigen::Vector2d> expected_u;
  expected_u.reserve(15);

  for (int tick = 1; tick <= 15; ++tick) {
    const PolicyInput in = make_varied_policy_input(cache, tick);
    expected_u.push_back(in.prev_thrust);
    const bool probe_tick =
      (tick == 4 || tick == 8 || tick == 11 || tick == 15);

    PolicyObservation probe_obs = PolicyObservation::Zero();
    if (probe_tick) {
      // build_observation() pushes exactly one tick onto a copy of the
      // committed history and uses the committed weight state, matching the
      // observation that step_ppo(in) computes before updating the weights.
      PpoWeightPolicy probe = policy;
      probe_obs = probe.build_observation(in);
    }

    const PolicyOutput out = policy.step_ppo(in);
    const PolicyObservation ref_obs = reference.build(in);
    const Eigen::Vector4d ref_raw =
      PpoWeightPolicy::infer_raw_action(ref_obs);
    const Eigen::Vector4d ref_clipped = reference.update_action(ref_raw);

    if (probe_tick) {
      const std::string label = "tick " + std::to_string(tick);
      for (int i = 0; i < kPpoObsDim; ++i) {
        EXPECT_NEAR(probe_obs(i), ref_obs(i), kTol)
          << label << " obs[" << i << "]";
      }
      // step_ppo() must push exactly once (not twice): a double push would
      // grow the history twice as fast and change raw_action at these ticks.
      expect_vector_near<4>(
        out.raw_action, ref_raw, kTol, label + ".raw_action");
      expect_vector_near<4>(
        out.clipped_action, ref_clipped, kTol, label + ".clipped_action");
    }
  }

  ASSERT_EQ(static_cast<int>(reference.slots.size()),
            RefObsV4HistoryBuffer::kMaxLen);
  EXPECT_NEAR(reference.slots.front().u_applied[0], expected_u[4][0], kTol);
  EXPECT_NEAR(reference.slots.front().u_applied[1], expected_u[4][1], kTol);
  EXPECT_NEAR(reference.slots.back().u_applied[0], expected_u[14][0], kTol);
  EXPECT_NEAR(reference.slots.back().u_applied[1], expected_u[14][1], kTol);

  const PolicyInput in16 = make_varied_policy_input(cache, 16);
  const PolicyObservation policy_obs16 = policy.build_observation(in16);
  const PolicyObservation ref_obs16 = reference.build(in16);
  for (int i = 0; i < kPpoObsDim; ++i) {
    EXPECT_NEAR(policy_obs16(i), ref_obs16(i), kTol)
      << "tick 16 obs[" << i << "]";
  }
}

TEST(NmpcCoreTest, CandidateRollbackOnCollisionPreservesPolicyAndWarmStart)
{
  const auto ref = make_curved_reference(1.0);
  const auto cache = ReferenceCache::build(ref, 1.0, 0.6);
  NmpcConfig cfg;
  cfg.cruise_speed = 1.0;
  cfg.ppo_enabled = true;

  NmpcCore core(cfg);
  NmpcCore shadow(cfg);
  USVDynamicModel model(kNmpcCtrlDt, 2, cfg.hydro);

  Vector6d state;
  state << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;
  for (int step = 0; step < 5; ++step) {
    const auto out = core.step(state, cache, 1.0, kNmpcCtrlDt);
    const auto shadow_out = shadow.step(state, cache, 1.0, kNmpcCtrlDt);
    ASSERT_TRUE(out.valid) << "warmup " << step << ": " << out.error;
    ASSERT_TRUE(shadow_out.valid)
      << "shadow warmup " << step << ": " << shadow_out.error;
    expect_outputs_near(out, shadow_out, "warmup[" + std::to_string(step) + "]");
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
    ASSERT_TRUE(state.allFinite());
  }

  const auto collided = core.step(
    state, cache, 1.0, kNmpcCtrlDt,
    [](const Eigen::Matrix<double, 6, kNmpcN + 1> &) {return true;});
  EXPECT_FALSE(collided.valid);
  EXPECT_TRUE(collided.collision_blocked);
  EXPECT_FALSE(collided.error.empty());
  EXPECT_GT(collided.q_ct, 0.0);
  EXPECT_GT(collided.q_psi, 0.0);
  EXPECT_GT(collided.rd, 0.0);
  EXPECT_GT(collided.rho_eso, 0.0);
  EXPECT_GE(collided.beta_gp, 0.0);
  EXPECT_LE(collided.beta_gp, 1.0);

  const auto next_core = core.step(state, cache, 1.0, kNmpcCtrlDt);
  const auto next_shadow = shadow.step(state, cache, 1.0, kNmpcCtrlDt);
  ASSERT_TRUE(next_core.valid) << "post-rollback: " << next_core.error;
  ASSERT_TRUE(next_shadow.valid)
    << "shadow post-rollback: " << next_shadow.error;
  expect_outputs_near(next_core, next_shadow, "post_rollback");
}

TEST(NmpcCoreTest, Stage0RateConstraint20HzEnforcesDtCtrl)
{
  const auto ref = make_curved_reference(1.2, 200, 0.25, 4.0);
  const auto cache = ReferenceCache::build(ref, 1.2, 0.6);
  NmpcConfig cfg;
  cfg.cruise_speed = 1.2;
  cfg.dT_max = 80.0;
  NmpcCore core(cfg);
  USVDynamicModel model(kNmpcCtrlDt, 2, cfg.hydro);

  Vector6d state;
  state << 0.0, 0.0, 0.5, 1.2, 0.2, 0.6;
  double prev_t_left = 0.0;
  double prev_t_right = 0.0;
  double max_delta = 0.0;
  for (int tick = 0; tick < 20; ++tick) {
    const auto out = core.step(state, cache, 1.2, kNmpcCtrlDt);
    ASSERT_TRUE(out.valid) << "tick " << tick << ": " << out.error;
    ASSERT_TRUE(std::isfinite(out.T_left)) << "tick " << tick;
    ASSERT_TRUE(std::isfinite(out.T_right)) << "tick " << tick;
    const double delta_left = std::abs(out.T_left - prev_t_left);
    const double delta_right = std::abs(out.T_right - prev_t_right);
    EXPECT_LE(delta_left, cfg.dT_max * kNmpcCtrlDt + 1e-3)
      << "tick " << tick << " left slew";
    EXPECT_LE(delta_right, cfg.dT_max * kNmpcCtrlDt + 1e-3)
      << "tick " << tick << " right slew";
    max_delta = std::max(max_delta, std::max(delta_left, delta_right));
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
    ASSERT_TRUE(state.allFinite()) << "tick " << tick;
    prev_t_left = out.T_left;
    prev_t_right = out.T_right;
  }
  EXPECT_GT(max_delta, 1.0);
}

TEST(NmpcCoreTest, EsoDisabledGpEnabledUsesFullBetaGpOne)
{
  const auto ref = make_straight_reference(1.0);
  const auto cache = ReferenceCache::build(ref, 1.0, 0.6);
  NmpcConfig cfg;
  cfg.cruise_speed = 1.0;
  cfg.eso_enabled = false;
  cfg.gp_enabled = true;
  cfg.ppo_enabled = true;
  NmpcCore core(cfg);
  USVDynamicModel model(kNmpcCtrlDt, 2, cfg.hydro);

  Vector6d state;
  state << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;
  for (int tick = 0; tick < 24; ++tick) {
    const auto out = core.step(state, cache, 1.0, kNmpcCtrlDt);
    ASSERT_TRUE(out.valid) << "tick " << tick << ": " << out.error;
    EXPECT_DOUBLE_EQ(out.beta_gp, 1.0) << "tick " << tick;
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
    ASSERT_TRUE(state.allFinite()) << "tick " << tick;
  }
}

TEST(NmpcCoreTest, ClosedLoop20HzSmokePAndL)
{
  const auto ref = make_curved_reference(1.2);
  const auto cache = ReferenceCache::build(ref, 1.2, 0.6);

  for (const bool ppo_enabled : {false, true}) {
    SCOPED_TRACE(ppo_enabled ? "ppo_enabled=true (L)" : "ppo_enabled=false (P)");
    NmpcConfig cfg;
    cfg.ppo_enabled = ppo_enabled;
    cfg.cruise_speed = 1.2;
    NmpcCore core(cfg);
    USVDynamicModel model(kNmpcCtrlDt, 2, cfg.hydro);

    Vector6d state;
    state << 0.0, 0.0, 0.0, 1.2, 0.0, 0.0;
    double prev_t_left = 0.0;
    double prev_t_right = 0.0;
    double prev_x = state(0);
    double prev_y = state(1);
    double distance = 0.0;
    double max_cte = 0.0;

    for (int tick = 0; tick < 100; ++tick) {
      const auto out = core.step(state, cache, 1.2, kNmpcCtrlDt);
      ASSERT_TRUE(out.valid) << "tick " << tick << ": " << out.error;
      ASSERT_TRUE(std::isfinite(out.T_left)) << "tick " << tick;
      ASSERT_TRUE(std::isfinite(out.T_right)) << "tick " << tick;
      EXPECT_GE(out.T_left, cfg.T_min - 1e-9) << "tick " << tick;
      EXPECT_LE(out.T_left, cfg.T_max + 1e-9) << "tick " << tick;
      EXPECT_GE(out.T_right, cfg.T_min - 1e-9) << "tick " << tick;
      EXPECT_LE(out.T_right, cfg.T_max + 1e-9) << "tick " << tick;
      EXPECT_LE(
        std::abs(out.T_left - prev_t_left), cfg.dT_max * kNmpcCtrlDt + 1e-2)
        << "tick " << tick << " left slew";
      EXPECT_LE(
        std::abs(out.T_right - prev_t_right), cfg.dT_max * kNmpcCtrlDt + 1e-2)
        << "tick " << tick << " right slew";
      EXPECT_GE(out.beta_gp, 0.0) << "tick " << tick;
      EXPECT_LE(out.beta_gp, 1.0) << "tick " << tick;
      EXPECT_TRUE(out.gp_hash_matched) << "tick " << tick;
      EXPECT_TRUE(core.gp_hash_matched()) << "tick " << tick;

      state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
      ASSERT_TRUE(state.allFinite()) << "tick " << tick;
      distance += std::hypot(state(0) - prev_x, state(1) - prev_y);
      prev_x = state(0);
      prev_y = state(1);
      prev_t_left = out.T_left;
      prev_t_right = out.T_right;
      const double cte = std::abs(
        std::hypot(state(0), state(1) - 15.0) - 15.0);
      max_cte = std::max(max_cte, cte);
    }

    EXPECT_GT(distance, 5.0);
    EXPECT_LT(max_cte, 1.5);
    const double final_cte = std::abs(
      std::hypot(state(0), state(1) - 15.0) - 15.0);
    EXPECT_LT(final_cte, 0.5);
  }
}

TEST(NmpcCoreTest, NoReverseCruiseZeroTMinTracksCurvedPath)
{
  const HydroParams hydro{};
  EXPECT_THROW(
    (void)AcadosDynamicBackend(hydro, 1.0, 25.0, 80.0),
    std::invalid_argument);
  EXPECT_NO_THROW(
    (void)AcadosDynamicBackend(hydro, 0.0, 25.0, 80.0));

  constexpr double kRadius = 8.0;
  constexpr double kSpeed = 0.8;
  const auto ref = make_curved_reference(kSpeed, 200, 0.25, kRadius);
  const auto cache = ReferenceCache::build(ref, kSpeed, 0.6);

  for (const bool ppo_enabled : {false, true}) {
    SCOPED_TRACE(ppo_enabled ? "ppo_enabled=true (L)" : "ppo_enabled=false (P)");
    NmpcConfig cfg;
    cfg.T_min = 0.0;
    cfg.T_max = 25.0;
    cfg.dT_max = 80.0;
    cfg.cruise_speed = kSpeed;
    cfg.ppo_enabled = ppo_enabled;
    NmpcCore core(cfg);
    USVDynamicModel model(kNmpcCtrlDt, 4, cfg.hydro);

    Vector6d state;
    state << 0.0, 0.0, 0.0, kSpeed, 0.0, 0.0;
    double prev_t_left = 0.0;
    double prev_t_right = 0.0;
    double prev_arc = 0.0;

    for (int step = 0; step < 100; ++step) {
      const auto out = core.step(state, cache, cfg.cruise_speed, kNmpcCtrlDt);
      ASSERT_TRUE(out.valid) << "step " << step << ": " << out.error;
      ASSERT_TRUE(std::isfinite(out.T_left)) << "step " << step;
      ASSERT_TRUE(std::isfinite(out.T_right)) << "step " << step;
      EXPECT_GE(out.T_left, 0.0) << "step " << step;
      EXPECT_GE(out.T_right, 0.0) << "step " << step;
      EXPECT_LE(out.T_left, cfg.T_max) << "step " << step;
      EXPECT_LE(out.T_right, cfg.T_max) << "step " << step;
      EXPECT_LE(
        std::abs(out.T_left - prev_t_left), cfg.dT_max * kNmpcCtrlDt + 1e-2)
        << "step " << step << " left slew";
      EXPECT_LE(
        std::abs(out.T_right - prev_t_right), cfg.dT_max * kNmpcCtrlDt + 1e-2)
        << "step " << step << " right slew";

      state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
      ASSERT_TRUE(state.allFinite()) << "step " << step;
      const double arc = kRadius * std::atan2(state(0), kRadius - state(1));
      EXPECT_GT(arc, prev_arc) << "step " << step << " arc progress";
      prev_arc = arc;
      prev_t_left = out.T_left;
      prev_t_right = out.T_right;
    }

    const double final_cte =
      std::abs(std::hypot(state(0), state(1) - kRadius) - kRadius);
    EXPECT_LT(final_cte, 0.6);
  }
}

TEST(NmpcCoreTest, NotifyZeroThrustResetsAnchorAndWindowPreservingEso)
{
  const auto ref = make_curved_reference(1.2);
  const auto cache = ReferenceCache::build(ref, 1.2, 0.6);
  NmpcConfig cfg;
  cfg.cruise_speed = 1.2;
  cfg.ppo_enabled = true;
  NmpcCore core(cfg);
  USVDynamicModel model(kNmpcCtrlDt, 2, cfg.hydro);

  Vector6d state;
  state << 0.0, 0.0, 0.0, 1.2, 0.0, 0.0;
  NmpcStepOutput last_out;
  for (int tick = 0; tick < 12; ++tick) {
    last_out = core.step(state, cache, 1.2, kNmpcCtrlDt);
    ASSERT_TRUE(last_out.valid) << "tick " << tick << ": " << last_out.error;
    state = model.forward(
      state, Eigen::Vector2d(last_out.T_left, last_out.T_right));
    ASSERT_TRUE(state.allFinite()) << "tick " << tick;
  }
  EXPECT_GT(
    std::max(std::abs(last_out.T_left), std::abs(last_out.T_right)), 5.0)
    << "pre-notify anchor should be substantially non-zero";

  core.notify_zero_thrust_applied();
  const auto resumed = core.step(state, cache, 1.2, kNmpcCtrlDt);
  ASSERT_TRUE(resumed.valid) << "post-notify: " << resumed.error;
  EXPECT_LE(std::abs(resumed.T_left), cfg.dT_max * kNmpcCtrlDt + 1e-3);
  EXPECT_LE(std::abs(resumed.T_right), cfg.dT_max * kNmpcCtrlDt + 1e-3);
  EXPECT_DOUBLE_EQ(resumed.beta_gp, last_out.beta_gp);
}

TEST(NmpcCoreTest, WindowJitterTriggersOn4thTickAndScalesGp)
{
  const auto ref = make_curved_reference(1.2);
  const auto cache = ReferenceCache::build(ref, 1.2, 0.6);
  NmpcConfig cfg;
  cfg.cruise_speed = 1.2;
  cfg.ppo_enabled = true;
  NmpcCore core(cfg);
  constexpr double kJitterDt = 0.048;
  USVDynamicModel model(kJitterDt, 2, cfg.hydro);

  Vector6d state;
  state << 0.0, 0.0, 0.0, 1.2, 0.0, 0.0;
  const auto tick0 = core.step(state, cache, 1.2, kJitterDt);
  ASSERT_TRUE(tick0.valid) << "tick 0: " << tick0.error;
  state = model.forward(state, Eigen::Vector2d(tick0.T_left, tick0.T_right));
  ASSERT_TRUE(state.allFinite()) << "tick 0";

  for (int tick = 1; tick <= 3; ++tick) {
    const auto out = core.step(state, cache, 1.2, kJitterDt);
    ASSERT_TRUE(out.valid) << "tick " << tick << ": " << out.error;
    EXPECT_DOUBLE_EQ(out.policy_ms, 0.0) << "tick " << tick;
    EXPECT_DOUBLE_EQ(out.q_ct, tick0.q_ct) << "tick " << tick;
    EXPECT_DOUBLE_EQ(out.q_psi, tick0.q_psi) << "tick " << tick;
    EXPECT_DOUBLE_EQ(out.rd, tick0.rd) << "tick " << tick;
    EXPECT_DOUBLE_EQ(out.rho_eso, tick0.rho_eso) << "tick " << tick;
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
    ASSERT_TRUE(state.allFinite()) << "tick " << tick;
  }

  const auto tick4 = core.step(state, cache, 1.2, kJitterDt);
  ASSERT_TRUE(tick4.valid) << "tick 4: " << tick4.error;
  EXPECT_GT(tick4.policy_ms, 0.0);
  EXPECT_TRUE(std::isfinite(tick4.T_left));
  EXPECT_TRUE(std::isfinite(tick4.T_right));
  EXPECT_TRUE(std::isfinite(tick4.beta_gp));
  EXPECT_TRUE(std::isfinite(tick4.q_ct));
  EXPECT_TRUE(std::isfinite(tick4.q_psi));
  EXPECT_TRUE(std::isfinite(tick4.rd));
  EXPECT_TRUE(std::isfinite(tick4.rho_eso));
  EXPECT_TRUE(tick4.next_state_02s.allFinite());
  EXPECT_TRUE(tick4.X_pred.allFinite());
}

TEST(NmpcCoreTest, HeadingJumpCollisionRollbackIsSideEffectFreeAndCommitResetsPolicy)
{
  const auto ref = make_curved_reference(1.0);
  const auto cache = ReferenceCache::build(ref, 1.0, 0.6);
  NmpcConfig cfg;
  cfg.cruise_speed = 1.0;
  cfg.ppo_enabled = true;

  NmpcCore core(cfg);
  NmpcCore shadow(cfg);
  USVDynamicModel model(kNmpcCtrlDt, 2, cfg.hydro);

  Vector6d state;
  state << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;
  for (int step = 0; step < 6; ++step) {
    const auto out = core.step(state, cache, 1.0, kNmpcCtrlDt);
    const auto shadow_out = shadow.step(state, cache, 1.0, kNmpcCtrlDt);
    ASSERT_TRUE(out.valid) << "warmup " << step << ": " << out.error;
    ASSERT_TRUE(shadow_out.valid)
      << "shadow warmup " << step << ": " << shadow_out.error;
    expect_outputs_near(out, shadow_out, "warmup[" + std::to_string(step) + "]");
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
    ASSERT_TRUE(state.allFinite());
  }

  Vector6d jumped_state = state;
  jumped_state(2) += kPi;
  const auto collided = core.step(
    jumped_state, cache, 1.0, kNmpcCtrlDt,
    [](const Eigen::Matrix<double, 6, kNmpcN + 1> &) {return true;});
  EXPECT_FALSE(collided.valid);
  EXPECT_TRUE(collided.collision_blocked);
  EXPECT_FALSE(collided.error.empty());

  const auto next_core = core.step(state, cache, 1.0, kNmpcCtrlDt);
  const auto next_shadow = shadow.step(state, cache, 1.0, kNmpcCtrlDt);
  ASSERT_TRUE(next_core.valid)
    << "post_heading_jump_rollback: " << next_core.error;
  ASSERT_TRUE(next_shadow.valid)
    << "shadow post_heading_jump_rollback: " << next_shadow.error;
  expect_outputs_near(
    next_core, next_shadow, "post_heading_jump_rollback");

  const auto committed = core.step(jumped_state, cache, 1.0, kNmpcCtrlDt);
  ASSERT_TRUE(committed.valid) << "heading_jump commit: " << committed.error;
  EXPECT_TRUE(std::isfinite(committed.T_left));
  EXPECT_TRUE(std::isfinite(committed.T_right));
  EXPECT_TRUE(committed.next_state_02s.allFinite());
  EXPECT_TRUE(committed.X_pred.allFinite());

  EXPECT_GE(committed.q_ct, kBoxQctMin - kTol);
  EXPECT_LE(committed.q_ct, kBoxQctMax + kTol);
  EXPECT_GE(committed.q_psi, kBoxQpsiMin - kTol);
  EXPECT_LE(committed.q_psi, kBoxQpsiMax + kTol);
  EXPECT_GE(committed.rd, kBoxRdMin - kTol);
  EXPECT_LE(committed.rd, kBoxRdMax + kTol);
  EXPECT_GE(committed.rho_eso, kBoxRhoEsoMin - kTol);
  EXPECT_LE(committed.rho_eso, kBoxRhoEsoMax + kTol);

  const auto log_encode = [](double val, double lo, double hi) {
      const double mid = 0.5 * (std::log(lo) + std::log(hi));
      const double half = 0.5 * (std::log(hi) - std::log(lo));
      return std::clamp((std::log(val) - mid) / half, -1.0, 1.0);
    };
  const auto log_decode = [](double action, double lo, double hi) {
      const double a = std::clamp(action, -1.0, 1.0);
      const double mid = 0.5 * (std::log(lo) + std::log(hi));
      const double half = 0.5 * (std::log(hi) - std::log(lo));
      return std::exp(mid + a * half);
    };
  const auto lin_encode = [](double val, double lo, double hi) {
      const double mid = 0.5 * (lo + hi);
      const double half = 0.5 * (hi - lo);
      return std::clamp((val - mid) / half, -1.0, 1.0);
    };
  const auto lin_decode = [](double action, double lo, double hi) {
      const double a = std::clamp(action, -1.0, 1.0);
      const double mid = 0.5 * (lo + hi);
      const double half = 0.5 * (hi - lo);
      return mid + a * half;
    };

  const double init_a_qct = log_encode(kBoxInitQct, kBoxQctMin, kBoxQctMax);
  const double init_a_qpsi = log_encode(kBoxInitQpsi, kBoxQpsiMin, kBoxQpsiMax);
  const double init_a_rd = log_encode(kBoxInitRd, kBoxRdMin, kBoxRdMax);
  const double init_a_rho = lin_encode(kBoxInitRhoEso, kBoxRhoEsoMin, kBoxRhoEsoMax);
  EXPECT_GE(
    committed.q_ct,
    log_decode(init_a_qct - kBoxMaxDeltaAction, kBoxQctMin, kBoxQctMax) - kTol);
  EXPECT_LE(
    committed.q_ct,
    log_decode(init_a_qct + kBoxMaxDeltaAction, kBoxQctMin, kBoxQctMax) + kTol);
  EXPECT_GE(
    committed.q_psi,
    log_decode(init_a_qpsi - kBoxMaxDeltaAction, kBoxQpsiMin, kBoxQpsiMax) - kTol);
  EXPECT_LE(
    committed.q_psi,
    log_decode(init_a_qpsi + kBoxMaxDeltaAction, kBoxQpsiMin, kBoxQpsiMax) + kTol);
  EXPECT_GE(
    committed.rd,
    log_decode(init_a_rd - kBoxMaxDeltaAction, kBoxRdMin, kBoxRdMax) - kTol);
  EXPECT_LE(
    committed.rd,
    log_decode(init_a_rd + kBoxMaxDeltaAction, kBoxRdMin, kBoxRdMax) + kTol);
  EXPECT_GE(
    committed.rho_eso,
    lin_decode(init_a_rho - kBoxMaxDeltaAction, kBoxRhoEsoMin, kBoxRhoEsoMax) - kTol);
  EXPECT_LE(
    committed.rho_eso,
    lin_decode(init_a_rho + kBoxMaxDeltaAction, kBoxRhoEsoMin, kBoxRhoEsoMax) + kTol);
}

TEST(NmpcCoreTest, PathProjectionPreservesBranchOnCrossingPath)
{
  constexpr double kSpeed = 0.8;
  ReferenceInput ref;
  ref.path_stamp = {0, 0};
  ref.profile_stamp = {0, 0};
  ref.path_sequence = 1;
  ref.profile_sequence = 1;
  double cumulative_arc = 0.0;
  double previous_x = 0.0;
  double previous_y = 0.0;
  bool has_previous = false;
  const auto add_point = [&](double x, double y, double psi) {
      if (has_previous) {
        cumulative_arc += std::hypot(x - previous_x, y - previous_y);
      }
      ref.path.push_back({x, y, psi});
      ref.profile.push_back(
        {kSpeed, 0.0, 0.0, cumulative_arc / kSpeed});
      previous_x = x;
      previous_y = y;
      has_previous = true;
    };

  for (int i = 0; i <= 40; ++i) {
    add_point(static_cast<double>(i) * 0.25, 0.0, 0.0);
  }
  add_point(10.05, 0.01, 0.5 * kPi);
  add_point(10.05, 0.04, kPi);
  add_point(10.0, 0.05, kPi);
  for (int i = 39; i >= 0; --i) {
    add_point(static_cast<double>(i) * 0.25, 0.05, kPi);
  }

  const auto cache = ReferenceCache::build(ref, kSpeed, 0.6);
  ASSERT_GE(cache.size(), 80u);
  NmpcConfig cfg;
  cfg.cruise_speed = kSpeed;
  cfg.T_min = 0.0;
  cfg.eso_enabled = false;
  cfg.gp_enabled = false;
  cfg.ppo_enabled = false;
  NmpcCore core(cfg);

  Vector6d state;
  state << 5.0, 0.0, 0.0, kSpeed, 0.0, 0.0;
  const auto out = core.step(state, cache, kSpeed, kNmpcCtrlDt);
  ASSERT_TRUE(out.valid) << out.error;
  const int outgoing_progress = core.progress_index();
  EXPECT_GE(outgoing_progress, 0);
  EXPECT_LT(outgoing_progress, static_cast<int>(cache.size() / 2));

  const auto blocked = core.step(
    state, cache, kSpeed, kNmpcCtrlDt,
    [](const Eigen::Matrix<double, 6, kNmpcN + 1> &) {return true;});
  EXPECT_FALSE(blocked.valid);
  EXPECT_TRUE(blocked.collision_blocked);
  EXPECT_EQ(core.progress_index(), outgoing_progress);
}

TEST(NmpcCoreTest, DynamicSpeedScaleScalesPositionAndVelocityConsistently)
{
  constexpr double kSpeed = 0.8;
  const auto ref = make_straight_reference(kSpeed);
  const auto cache = ReferenceCache::build(ref, kSpeed, 0.6);
  Vector6d state;
  state << 0.0, 0.0, 0.0, kSpeed, 0.0, 0.0;

  ReferenceOptions full_options;
  full_options.projection_mode = "polyline_time";
  full_options.search_start_index = 0;
  full_options.use_exact_projection = true;
  full_options.projected_index = 0;
  full_options.projected_fraction = 0.0;
  full_options.lead_s = 0.0;
  full_options.speed_scale = 1.0;
  ReferenceOptions half_options = full_options;
  half_options.speed_scale = 0.5;

  const auto full_ref = build_frozen_reference_cached(
    state, cache, kNmpcDt, kReferenceStartOffset, kSpeed, full_options);
  const auto half_ref = build_frozen_reference_cached(
    state, cache, kNmpcDt, kReferenceStartOffset, kSpeed, half_options);
  EXPECT_GT(full_ref(3, kNmpcN), 0.0);
  for (int k = 0; k <= kNmpcN; ++k) {
    EXPECT_NEAR(half_ref(3, k), 0.5 * full_ref(3, k), kTol);
  }
  const double full_span = full_ref(0, kNmpcN) - full_ref(0, 0);
  const double half_span = half_ref(0, kNmpcN) - half_ref(0, 0);
  EXPECT_GT(full_span, 0.5);
  EXPECT_NEAR(half_span, 0.5 * full_span, 1e-9);

  NmpcConfig cfg;
  cfg.cruise_speed = kSpeed;
  cfg.T_min = 0.0;
  const std::array<double, 3> invalid_scales = {
    0.0, 1.5, std::numeric_limits<double>::quiet_NaN()};
  for (double scale : invalid_scales) {
    NmpcCore invalid_core(cfg);
    const auto out = invalid_core.step(
      state, cache, kSpeed, kNmpcCtrlDt, {}, scale);
    EXPECT_FALSE(out.valid);
    EXPECT_EQ(out.error, "invalid dynamic_speed_scale");
  }

  NmpcCore full_core(cfg);
  NmpcCore half_core(cfg);
  const auto full_out = full_core.step(
    state, cache, kSpeed, kNmpcCtrlDt, {}, 1.0);
  const auto half_out = half_core.step(
    state, cache, kSpeed, kNmpcCtrlDt, {}, 0.5);
  ASSERT_TRUE(full_out.valid) << full_out.error;
  ASSERT_TRUE(half_out.valid) << half_out.error;
  EXPECT_LT(half_out.X_pred(3, 1), full_out.X_pred(3, 1));
}

}  // namespace usv_nmpc_controller
