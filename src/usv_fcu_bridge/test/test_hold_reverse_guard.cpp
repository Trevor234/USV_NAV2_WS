#include <cmath>
#include <gtest/gtest.h>

#include "usv_fcu_bridge/direct_thrust_gate.hpp"
#include "usv_fcu_bridge/hold_reverse_guard.hpp"

namespace usv_fcu_bridge
{
namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

HoldReverseConfig makeEnabledConfig()
{
  HoldReverseConfig c;
  c.enabled = true;
  return c;
}

HoldReverseInput makeCalmWater(double now_s, double pitch_deg = -8.9, double roll_deg = 0.0)
{
  HoldReverseInput in;
  in.now_s = now_s;
  in.connected = true;
  in.armed = true;
  in.odom_valid = true;
  in.u_mps = 0.01;
  in.r_radps = 0.01;
  in.roll_rad = roll_deg * kDegToRad;
  in.pitch_rad = pitch_deg * kDegToRad;
  in.pitch_rate_radps = 0.0;
  in.has_rc_out = true;
  in.left_pwm = 1500;
  in.right_pwm = 1500;
  return in;
}

HoldReverseReport seedBaseline(HoldReverseGuard & guard, double start_s = 0.0, double pitch_deg = -8.9)
{
  HoldReverseReport rep;
  for (int i = 0; i <= 50; ++i) {
    rep = guard.update(makeCalmWater(start_s + 0.05 * i, pitch_deg));
  }
  return rep;
}

TEST(HoldReverseGuard, RejectsWithoutPermitOrValidWaterBaselineAndResetsOnArm)
{
  HoldReverseGuard guard(makeEnabledConfig());

  // Shore carry (+6.75 deg) exceeds baseline_max_pitch_deg (+4.0 deg) -> reverse denied.
  auto rep = seedBaseline(guard, 0.0, 6.75);
  auto req = makeCalmWater(3.0, 6.75);
  req.permit_fresh = true;
  req.cmd_u_mps = -0.18;
  rep = guard.update(req);
  EXPECT_FALSE(rep.permitted);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::BaselineInvalid);
  EXPECT_DOUBLE_EQ(rep.effective_min_u, 0.0);
  EXPECT_TRUE(rep.reverse_not_permitted);

  // Disarm -> re-arm on water (-8.9 deg) discards old shore baseline and locks clean baseline.
  auto disarmed = makeCalmWater(3.1, 6.75);
  disarmed.armed = false;
  guard.update(disarmed);
  rep = seedBaseline(guard, 3.2, -8.9);
  EXPECT_NEAR(rep.pitch_baseline_deg, -8.9, 0.1);
  EXPECT_TRUE(rep.attitude_settled);

  // Without permit, negative command is clamped to 0 and flagged.
  auto no_permit = makeCalmWater(6.0, -8.9);
  no_permit.permit_fresh = false;
  no_permit.cmd_u_mps = -0.15;
  rep = guard.update(no_permit);
  EXPECT_FALSE(rep.permitted);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::NoPermit);
  EXPECT_DOUBLE_EQ(rep.effective_min_u, 0.0);
  EXPECT_TRUE(rep.reverse_not_permitted);

  // With fresh permit on calm water -> full -0.20 m/s permitted.
  no_permit.permit_fresh = true;
  rep = guard.update(no_permit);
  EXPECT_TRUE(rep.permitted);
  EXPECT_FALSE(rep.soft_derated);
  EXPECT_DOUBLE_EQ(rep.effective_min_u, -0.20);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::None);
}

TEST(HoldReverseGuard, TwoStageBowUpProtectionWithGyroLeadAndSettleWait)
{
  HoldReverseGuard guard(makeEnabledConfig());
  ASSERT_NEAR(seedBaseline(guard, 0.0, -8.9).pitch_baseline_deg, -8.9, 0.1);

  // Stage 1: bow-up delta = 2.75 deg (pitch = -11.65 deg) -> linear soft derate to -0.15 m/s.
  auto in = makeCalmWater(3.0, -11.65);
  in.permit_fresh = true;
  in.cmd_u_mps = -0.18;
  auto rep = guard.update(in);
  EXPECT_TRUE(rep.permitted);
  EXPECT_TRUE(rep.soft_derated);
  EXPECT_NEAR(rep.effective_min_u, -0.15, 0.01);

  // Stage 2 via gyro lead: static bow-up only 2.8 deg (-11.7 deg), but fast pitch-up q = -10 deg/s
  // -> pred = 2.8 + 0.25*10 = 5.3 deg > 4.5 deg -> hard trip after 0.10 s (2 frames @ 20 Hz).
  for (int i = 0; i < 3; ++i) {
    auto fast_up = makeCalmWater(3.05 + 0.05 * i, -11.7);
    fast_up.pitch_rate_radps = -10.0 * kDegToRad;
    fast_up.permit_fresh = true;
    fast_up.cmd_u_mps = -0.18;
    rep = guard.update(fast_up);
  }
  EXPECT_FALSE(rep.permitted);
  EXPECT_TRUE(rep.attitude_tripped);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::AttitudeLimit);
  EXPECT_DOUBLE_EQ(rep.effective_min_u, 0.0);
  EXPECT_EQ(rep.trip_seq, 1U);
  EXPECT_GT(rep.cooldown_remaining_s, 4.5);
  EXPECT_FALSE(rep.attitude_settled);

  // Even if pitch immediately returns to -9.0 deg, attitude_settled stays false for < 1.0 s.
  for (int i = 1; i <= 15; ++i) {
    rep = guard.update(makeCalmWater(3.15 + 0.05 * i, -9.0));
  }
  EXPECT_FALSE(rep.attitude_settled);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::AttitudeLimit);  // Latched during cooldown!

  // After >= 1.0 s calm, attitude_settled becomes true while cooldown still protects reverse.
  for (int i = 16; i <= 25; ++i) {
    rep = guard.update(makeCalmWater(3.15 + 0.05 * i, -9.0));
  }
  EXPECT_TRUE(rep.attitude_settled);
  EXPECT_GT(rep.cooldown_remaining_s, 3.0);

  // After 5.0 s cooldown expires, reverse can be permitted again.
  auto after_cd = makeCalmWater(8.30, -8.9);
  after_cd.permit_fresh = true;
  rep = guard.update(after_cd);
  EXPECT_TRUE(rep.permitted);
  EXPECT_DOUBLE_EQ(rep.cooldown_remaining_s, 0.0);
}

TEST(HoldReverseGuard, Debounces4HzEscRpmByNewSamplesAndGuardsFastRcPwm)
{
  HoldReverseGuard guard(makeEnabledConfig());
  ASSERT_NEAR(seedBaseline(guard, 0.0, -8.9).pitch_baseline_deg, -8.9, 0.1);

  // Single 4 Hz ESC glitch sample (seq=1 repeated across 5 ticks = 250 ms) MUST NOT trip.
  HoldReverseReport rep;
  for (int i = 0; i < 5; ++i) {
    auto in = makeCalmWater(3.0 + 0.05 * i, -8.9);
    in.permit_fresh = true;
    in.left_pwm = 1420;
    in.right_pwm = 1420;
    in.has_esc = true;
    in.esc_sample_seq = 1;
    in.left_rpm = 1650.0;
    in.right_rpm = 1400.0;
    rep = guard.update(in);
    EXPECT_TRUE(rep.permitted);
  }

  // Second consecutive NEW ESC sample (seq=2) above 1500 rpm -> immediate RpmLimit trip!
  auto over2 = makeCalmWater(3.30, -8.9);
  over2.permit_fresh = true;
  over2.left_pwm = 1420;
  over2.right_pwm = 1420;
  over2.has_esc = true;
  over2.esc_sample_seq = 2;
  over2.left_rpm = 1620.0;
  over2.right_rpm = 1400.0;
  rep = guard.update(over2);
  EXPECT_FALSE(rep.permitted);
  EXPECT_TRUE(rep.rpm_tripped);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::RpmLimit);
  EXPECT_EQ(rep.trip_seq, 1U);

  // After cooldown, 20 Hz RC PWM < 1360 us persisting 0.15 s triggers PwmLimit even without ESC.
  for (int i = 0; i < 4; ++i) {
    auto low_pwm = makeCalmWater(8.50 + 0.05 * i, -8.9);
    low_pwm.permit_fresh = true;
    low_pwm.left_pwm = 1330;
    low_pwm.right_pwm = 1330;
    low_pwm.has_esc = false;
    rep = guard.update(low_pwm);
  }
  EXPECT_FALSE(rep.permitted);
  EXPECT_TRUE(rep.rpm_tripped);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::PwmLimit);
  EXPECT_EQ(rep.trip_seq, 2U);
}

TEST(HoldReverseGuard, DirectReverseBrakingWithoutPermitTripsAttitudeAndRpmGuards)
{
  auto brakingInput = [](double now_s, double pitch_deg) {
      auto in = makeCalmWater(now_s, pitch_deg);
      in.u_mps = 0.6;
      in.cmd_u_mps = 0.2;
      in.permit_fresh = false;
      in.direct_reverse_thrust_active = true;
      return in;
    };

  {
    HoldReverseGuard guard(makeEnabledConfig());
    ASSERT_NEAR(seedBaseline(guard, 0.0, -8.9).pitch_baseline_deg, -8.9, 0.1);

    // Normal pitch while braking without a permit: denied, but no false warning.
    auto rep = guard.update(brakingInput(3.0, -8.9));
    EXPECT_FALSE(rep.permitted);
    EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::NoPermit);
    EXPECT_FALSE(rep.reverse_not_permitted);
    EXPECT_FALSE(rep.attitude_tripped);
    EXPECT_EQ(rep.trip_seq, 0U);

    // Excess bow-up pitch persisting >= 0.10 s trips AttitudeLimit and starts cooldown.
    rep = guard.update(brakingInput(3.05, -13.5));
    EXPECT_FALSE(rep.attitude_tripped);
    rep = guard.update(brakingInput(3.15, -13.5));
    EXPECT_FALSE(rep.permitted);
    EXPECT_TRUE(rep.attitude_tripped);
    EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::AttitudeLimit);
    EXPECT_EQ(rep.trip_seq, 1U);
    EXPECT_GT(rep.cooldown_remaining_s, 4.9);
    EXPECT_LE(rep.cooldown_remaining_s, 5.0);

    // With that trip report, negative thrust is clamped to nonnegative.
    const auto clamped = gateDirectThrust({-10.0, -8.0}, true, true, rep, 0.6);
    EXPECT_DOUBLE_EQ(clamped.left, 0.0);
    EXPECT_DOUBLE_EQ(clamped.right, 0.0);
    const auto mixed = gateDirectThrust({-10.0, 5.0}, true, true, rep, 0.6);
    EXPECT_DOUBLE_EQ(mixed.left, 0.0);
    EXPECT_DOUBLE_EQ(mixed.right, 5.0);
  }

  {
    HoldReverseGuard guard(makeEnabledConfig());
    ASSERT_NEAR(seedBaseline(guard, 0.0, -8.9).pitch_baseline_deg, -8.9, 0.1);

    // Two consecutive new ESC samples above 1500 rpm trip RpmLimit without a permit.
    auto first = brakingInput(3.0, -8.9);
    first.left_pwm = 1420;
    first.right_pwm = 1420;
    first.has_esc = true;
    first.esc_sample_seq = 1;
    first.left_rpm = 1620.0;
    first.right_rpm = 1400.0;
    auto rep = guard.update(first);
    EXPECT_FALSE(rep.rpm_tripped);

    auto second = brakingInput(3.25, -8.9);
    second.left_pwm = 1420;
    second.right_pwm = 1420;
    second.has_esc = true;
    second.esc_sample_seq = 2;
    second.left_rpm = 1620.0;
    second.right_rpm = 1400.0;
    rep = guard.update(second);
    EXPECT_FALSE(rep.permitted);
    EXPECT_TRUE(rep.rpm_tripped);
    EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::RpmLimit);
    EXPECT_EQ(rep.trip_seq, 1U);
    EXPECT_GT(rep.cooldown_remaining_s, 4.9);
    const auto clamped = gateDirectThrust({-10.0, -8.0}, true, true, rep, 0.6);
    EXPECT_DOUBLE_EQ(clamped.left, 0.0);
    EXPECT_DOUBLE_EQ(clamped.right, 0.0);
  }

  {
    // Without direct_reverse_thrust_active and permit_fresh, rc_reversing alone
    // must not enter the attitude/RPM/PWM guards (mavros_guided_vel unchanged).
    HoldReverseGuard guard(makeEnabledConfig());
    ASSERT_NEAR(seedBaseline(guard, 0.0, -8.9).pitch_baseline_deg, -8.9, 0.1);

    HoldReverseReport rep;
    for (int i = 0; i < 4; ++i) {
      auto in = makeCalmWater(3.0 + 0.05 * i, -13.5);
      in.u_mps = 0.6;
      in.cmd_u_mps = 0.2;
      in.permit_fresh = false;
      in.direct_reverse_thrust_active = false;
      in.left_pwm = 1400;
      in.right_pwm = 1400;
      rep = guard.update(in);
    }
    EXPECT_FALSE(rep.permitted);
    EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::NoPermit);
    EXPECT_FALSE(rep.attitude_tripped);
    EXPECT_FALSE(rep.rpm_tripped);
    EXPECT_EQ(rep.trip_seq, 0U);
  }
}

TEST(HoldReverseGuard, DirectReverseBrakingWithoutBaselineTripsAbsAttitudePwmAndRpm)
{
  auto directBraking = [](double now_s, double pitch_deg) {
      auto in = makeCalmWater(now_s, pitch_deg);
      in.u_mps = 0.5;
      in.cmd_u_mps = 0.5;
      in.permit_fresh = false;
      in.direct_reverse_thrust_active = true;
      return in;
    };

  HoldReverseGuard guard(makeEnabledConfig());

  // Fresh guard with no calm-water baseline: normal pitch is still denied as
  // BaselineInvalid without false reverse or attitude warnings.
  auto rep = guard.update(directBraking(0.0, -8.9));
  EXPECT_FALSE(rep.permitted);
  EXPECT_DOUBLE_EQ(rep.effective_min_u, 0.0);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::BaselineInvalid);
  EXPECT_FALSE(rep.reverse_not_permitted);
  EXPECT_FALSE(rep.attitude_tripped);
  EXPECT_EQ(rep.trip_seq, 0U);

  // Absolute bow-up pitch below -15 deg persisting >= 0.10 s trips AttitudeLimit
  // even without a baseline.
  rep = guard.update(directBraking(0.05, -16.0));
  EXPECT_FALSE(rep.attitude_tripped);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::BaselineInvalid);
  rep = guard.update(directBraking(0.15, -16.0));
  EXPECT_FALSE(rep.permitted);
  EXPECT_TRUE(rep.attitude_tripped);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::AttitudeLimit);
  EXPECT_EQ(rep.trip_seq, 1U);
  EXPECT_GT(rep.cooldown_remaining_s, 4.9);
  EXPECT_LE(rep.cooldown_remaining_s, 5.0);

  // After cooldown, two consecutive NEW ESC samples above 1500 rpm trip RpmLimit.
  auto esc = directBraking(5.20, -8.9);
  esc.left_pwm = 1420;
  esc.right_pwm = 1420;
  esc.has_esc = true;
  esc.esc_sample_seq = 1;
  esc.left_rpm = 1620.0;
  esc.right_rpm = 1400.0;
  rep = guard.update(esc);
  EXPECT_FALSE(rep.permitted);
  EXPECT_FALSE(rep.rpm_tripped);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::BaselineInvalid);
  EXPECT_EQ(rep.trip_seq, 1U);

  esc.now_s = 5.45;
  esc.esc_sample_seq = 2;
  rep = guard.update(esc);
  EXPECT_FALSE(rep.permitted);
  EXPECT_FALSE(rep.attitude_tripped);
  EXPECT_TRUE(rep.rpm_tripped);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::RpmLimit);
  EXPECT_EQ(rep.trip_seq, 2U);

  // After cooldown, RC PWM below 1360 us persisting >= 0.15 s trips PwmLimit.
  for (int i = 0; i < 4; ++i) {
    auto low_pwm = directBraking(10.50 + 0.05 * i, -8.9);
    low_pwm.left_pwm = 1330;
    low_pwm.right_pwm = 1330;
    low_pwm.has_esc = false;
    rep = guard.update(low_pwm);
  }
  EXPECT_FALSE(rep.permitted);
  EXPECT_FALSE(rep.attitude_tripped);
  EXPECT_TRUE(rep.rpm_tripped);
  EXPECT_EQ(rep.blocked_reason, ReverseBlockReason::PwmLimit);
  EXPECT_EQ(rep.trip_seq, 3U);

  // Without direct_reverse_thrust_active and without baseline, extreme pitch must
  // keep the legacy BaselineInvalid early return and never trip (guided mode).
  HoldReverseGuard guided_guard(makeEnabledConfig());
  for (int i = 0; i < 6; ++i) {
    auto guided = makeCalmWater(0.05 * i, -16.0);
    guided.u_mps = 0.5;
    guided.cmd_u_mps = 0.5;
    guided.permit_fresh = false;
    guided.direct_reverse_thrust_active = false;
    const auto guided_rep = guided_guard.update(guided);
    EXPECT_FALSE(guided_rep.permitted);
    EXPECT_EQ(guided_rep.blocked_reason, ReverseBlockReason::BaselineInvalid);
    EXPECT_FALSE(guided_rep.attitude_tripped);
    EXPECT_FALSE(guided_rep.rpm_tripped);
    EXPECT_EQ(guided_rep.trip_seq, 0U);
  }
}
}  // namespace
}  // namespace usv_fcu_bridge
