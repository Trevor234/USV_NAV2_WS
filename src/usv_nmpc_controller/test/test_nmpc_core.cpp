#include <gtest/gtest.h>

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <cstddef>
#include <string>

#include "usv_nmpc_controller/gp_mean_predictor.hpp"
#include "usv_nmpc_controller/nmpc_core.hpp"
#include "usv_nmpc_controller/nmpc_v10_constants.hpp"
#include "usv_nmpc_controller/ppo_v10_3_policy.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{
namespace
{

constexpr double kTol = 1e-12;
constexpr double kPi = 3.141592653589793238462643383279502884;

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

constexpr std::array<std::array<double, kPpoObsV5Dim>, 5> make_ppo_obs_refs() noexcept
{
  std::array<std::array<double, kPpoObsV5Dim>, 5> out{};
  for (int k = 0; k < 5; ++k) {
    for (int i = 0; i < kPpoObsV5Dim; ++i) {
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

usv_mpc::ReferenceInput make_curved_reference(
  double speed,
  std::size_t count = 200,
  double spacing = 0.25,
  double radius = 15.0)
{
  usv_mpc::ReferenceInput ref;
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

usv_mpc::ReferenceInput make_straight_reference(
  double speed,
  std::size_t count = 200,
  double spacing = 0.25)
{
  usv_mpc::ReferenceInput ref;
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

usv_mpc::HydroParams make_modified_hydro()
{
  usv_mpc::HydroParams hydro{};
  hydro.mass = 17.5;
  hydro.Iz = 2.6;
  hydro.Xu = -1.8;
  hydro.Xuu = -10.0;
  return hydro;
}

ObsV5 to_obs_v5(const std::array<double, kPpoObsV5Dim> & values) noexcept
{
  ObsV5 obs;
  for (int i = 0; i < kPpoObsV5Dim; ++i) {
    obs(i) = values[static_cast<std::size_t>(i)];
  }
  return obs;
}

}  // namespace

TEST(NmpcCoreTest, AcadosMultiInstanceIsolation)
{
  const auto ref = make_curved_reference(1.0);
  const auto cache = usv_mpc::ReferenceCache::build(ref, 1.0, 0.6);

  NmpcConfig cfg_a;
  cfg_a.hydro = usv_mpc::HydroParams{};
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
    usv_mpc::USVDynamicModel model(kNmpcDt, 4, cfg.hydro);
    usv_mpc::Vector6d state;
    state << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;
    for (int step = 0; step < 5; ++step) {
      const auto idx = static_cast<std::size_t>(step);
      outputs[idx] = core.step(state, ref, cache, 1.0);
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
  usv_mpc::USVDynamicModel model_a(kNmpcDt, 4, cfg_a.hydro);
  usv_mpc::USVDynamicModel model_b(kNmpcDt, 4, cfg_b.hydro);
  usv_mpc::Vector6d state_a;
  usv_mpc::Vector6d state_b;
  state_a << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;
  state_b << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;

  for (int step = 0; step < 5; ++step) {
    const auto idx = static_cast<std::size_t>(step);
    const auto out_a = core_a.step(state_a, ref, cache, 1.0);
    const auto out_b = core_b.step(state_b, ref, cache, 1.0);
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

TEST(NmpcCoreTest, PpoV103ExactParityAndZ2Symmetry)
{
  for (int k = 0; k < 5; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    const ObsV5 obs = to_obs_v5(kPpoObsRefs[idx]);
    const Eigen::Vector4d action = PpoV103Policy::infer_raw_action(obs);
    expect_vector_near_array<4>(
      action, kPpoRefActions[idx], kTol, "ppo_ref[" + std::to_string(k) + "]");

    const ObsV5 reflected = PpoV103Policy::reflect_obs_v5(obs);
    const Eigen::Vector4d reflected_action = PpoV103Policy::infer_raw_action(reflected);
    expect_vector_near<4>(
      reflected_action, action, kTol,
      "ppo_reflection[" + std::to_string(k) + "]");
  }

  const auto ref = make_curved_reference(1.0);
  const auto cache = usv_mpc::ReferenceCache::build(ref, 1.0, 0.6);
  PolicyInput input;
  input.state6 << 0.8, 0.2, 0.1, 1.0, 0.05, 0.02;
  input.cache = &cache;
  input.ref_cache = &cache;
  input.reference_cache = &cache;
  input.prog_idx = 4;
  input.prev_thrust << 4.0, 4.0;
  input.prev_anchor << 0.8, 0.2;
  input.beta_gp = 0.5;
  input.score = 0.2;
  input.cruise_speed = 1.0;

  PpoV103Policy policy;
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
  extreme.dob_force_body << 100.0, -100.0;
  extreme.dob_moment_body = 100.0;
  extreme.beta_gp = 1.0;
  extreme.score = 10.0;
  extreme.last_r0 = 100.0;
  extreme.last_r1 = 100.0;
  extreme.last_d2 = 100.0;
  extreme.last_eps0 << 100.0, -100.0, 100.0;
  extreme.gp_step_res << 100.0, -100.0, 100.0;
  extreme.gp_resid_norm = 100.0;
  extreme.cruise_speed = 5.0;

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

  EXPECT_TRUE(GpMeanPredictor::hydro_matches_gp_nominal(usv_mpc::HydroParams{}));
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
  const auto cache = usv_mpc::ReferenceCache::build(ref, 0.9, 0.6);
  usv_mpc::USVDynamicModel model(kNmpcDt, 4, cfg.hydro);
  usv_mpc::Vector6d state;
  state << 0.0, 0.0, 0.0, 0.8, 0.0, 0.0;

  for (int step = 0; step < 5; ++step) {
    const auto out = core.step(state, ref, cache, 0.9);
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
  const auto cache = usv_mpc::ReferenceCache::build(ref, 1.2, 0.6);

  for (const bool ppo_enabled : {false, true}) {
    SCOPED_TRACE(ppo_enabled ? "ppo_enabled=true (L)" : "ppo_enabled=false (P)");
    NmpcConfig cfg;
    cfg.ppo_enabled = ppo_enabled;
    cfg.cruise_speed = 1.2;
    NmpcCore core(cfg);
    usv_mpc::USVDynamicModel model(kNmpcDt, 4, cfg.hydro);

    usv_mpc::Vector6d state;
    state << 0.0, 0.0, 0.0, 1.2, 0.0, 0.0;
    double prev_t_left = 0.0;
    double prev_t_right = 0.0;
    double prev_x = state(0);
    double prev_y = state(1);
    double distance = 0.0;

    for (int tick = 0; tick < 25; ++tick) {
      const auto out = core.step(state, ref, cache, 1.2);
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
  const auto cache = usv_mpc::ReferenceCache::build(ref, 1.0, 0.6);
  NmpcConfig cfg;
  cfg.cruise_speed = 1.0;
  NmpcCore core(cfg);
  usv_mpc::USVDynamicModel model(kNmpcDt, 4, cfg.hydro);

  usv_mpc::Vector6d state;
  state << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0;

  for (int tick = 0; tick < 3; ++tick) {
    const auto out = core.step(state, ref, cache, 1.0);
    ASSERT_TRUE(out.valid) << "pre-jump tick " << tick << ": " << out.error;
    ASSERT_TRUE(std::isfinite(out.T_left));
    ASSERT_TRUE(std::isfinite(out.T_right));
    state = model.forward(state, Eigen::Vector2d(out.T_left, out.T_right));
    ASSERT_TRUE(state.allFinite());
  }

  state(2) += kPi;
  const auto jump_out = core.step(state, ref, cache, 1.0);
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
    const auto out = core.step(state, ref, cache, 1.0);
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

}  // namespace usv_nmpc_controller
