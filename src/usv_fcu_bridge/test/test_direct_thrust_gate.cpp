#include <cmath>
#include <gtest/gtest.h>
#include <limits>

#include "usv_fcu_bridge/direct_thrust_gate.hpp"
#include "usv_fcu_bridge/hold_reverse_guard.hpp"
#include "usv_fcu_bridge/safety_monitor.hpp"

namespace usv_fcu_bridge
{
namespace
{
constexpr double kCmdTimeout = 0.5;

VelocityGateState makeFreshGate(double linear_x = 0.4, double angular_z = 0.1)
{
  VelocityGateState gate;
  updateVelocityGate(gate, true, true, true, linear_x, angular_z);
  return gate;
}

HoldReverseReport makeRevReport(bool permitted, bool attitude_trip = false, bool rpm_trip = false)
{
  HoldReverseReport report;
  report.enabled = true;
  report.permitted = permitted;
  report.attitude_tripped = attitude_trip;
  report.rpm_tripped = rpm_trip;
  return report;
}

TEST(DirectThrustGate, VelocityGateValidityAndFreshness)
{
  VelocityGateState gate;
  updateVelocityGate(gate, true, true, true, 0.4, 0.0);
  EXPECT_TRUE(gate.valid);
  EXPECT_TRUE(gate.moving);
  EXPECT_TRUE(velocityGateFresh(gate, 0.0, kCmdTimeout));
  EXPECT_TRUE(velocityGateFresh(gate, 0.49, kCmdTimeout));
  EXPECT_FALSE(velocityGateFresh(gate, kCmdTimeout, kCmdTimeout));
  EXPECT_FALSE(velocityGateFresh(gate, 0.6, kCmdTimeout));
  EXPECT_FALSE(velocityGateFresh(gate, -0.01, kCmdTimeout));
  EXPECT_FALSE(velocityGateFresh(gate, std::numeric_limits<double>::quiet_NaN(), kCmdTimeout));

  // Invalid frame / timestamp / non-finite twist.
  updateVelocityGate(gate, false, true, true, 0.4, 0.0);
  EXPECT_FALSE(gate.valid);
  EXPECT_TRUE(gate.moving);
  EXPECT_FALSE(velocityGateFresh(gate, 0.0, kCmdTimeout));

  updateVelocityGate(gate, true, false, true, 0.4, 0.0);
  EXPECT_FALSE(gate.valid);
  EXPECT_FALSE(velocityGateFresh(gate, 0.0, kCmdTimeout));

  updateVelocityGate(gate, true, true, false, 0.4, 0.0);
  EXPECT_FALSE(gate.valid);
  EXPECT_FALSE(velocityGateFresh(gate, 0.0, kCmdTimeout));

  // Zero / tiny commands are not moving.
  updateVelocityGate(gate, true, true, true, 1e-6, -1e-6);
  EXPECT_TRUE(gate.valid);
  EXPECT_FALSE(gate.moving);
  EXPECT_FALSE(velocityGateFresh(gate, 0.0, kCmdTimeout));

  // Angular-only spin counts as moving.
  updateVelocityGate(gate, true, true, true, 0.0, 0.2);
  EXPECT_TRUE(gate.valid);
  EXPECT_TRUE(gate.moving);
  EXPECT_TRUE(velocityGateFresh(gate, 0.0, kCmdTimeout));
}

TEST(DirectThrustGate, FreshActiveCommandPassesThroughIncludingForwardDifferential)
{
  const auto gate = makeFreshGate();
  ASSERT_TRUE(velocityGateFresh(gate, 0.05, kCmdTimeout));
  const auto report = makeRevReport(false);
  const Thrust requested{12.0, -6.0};
  const auto out = gateDirectThrust(requested, true, true, report, 0.0, 1.0, true);
  EXPECT_DOUBLE_EQ(out.left, 12.0);
  EXPECT_DOUBLE_EQ(out.right, -6.0);
}

TEST(DirectThrustGate, InactiveReportForcesZero)
{
  const auto report = makeRevReport(true);
  const auto out = gateDirectThrust({12.0, 8.0}, false, true, report, 0.0);
  EXPECT_DOUBLE_EQ(out.left, 0.0);
  EXPECT_DOUBLE_EQ(out.right, 0.0);
}

TEST(DirectThrustGate, StaleOrInvalidOrZeroVelocityGateForcesZero)
{
  const auto report = makeRevReport(true);
  const Thrust requested{12.0, 8.0};
  const auto stale = gateDirectThrust(requested, true, false, report, 0.0);
  EXPECT_DOUBLE_EQ(stale.left, 0.0);
  EXPECT_DOUBLE_EQ(stale.right, 0.0);

  // Stale gate.
  auto gate = makeFreshGate();
  EXPECT_FALSE(velocityGateFresh(gate, kCmdTimeout + 0.01, kCmdTimeout));

  // Stopped gate (collision_monitor STOP on /cmd_vel).
  VelocityGateState stopped;
  updateVelocityGate(stopped, true, true, true, 0.0, 0.0);
  EXPECT_FALSE(velocityGateFresh(stopped, 0.0, kCmdTimeout));

  // Invalid frame.
  VelocityGateState bad_frame;
  updateVelocityGate(bad_frame, false, true, true, 0.5, 0.0);
  EXPECT_FALSE(velocityGateFresh(bad_frame, 0.0, kCmdTimeout));
}

TEST(DirectThrustGate, AttitudeOrRpmTripClampsBothThrustersNonnegative)
{
  const auto att_trip = makeRevReport(true, true, false);
  const auto out_att = gateDirectThrust({12.0, -8.0}, true, true, att_trip, 0.0);
  EXPECT_DOUBLE_EQ(out_att.left, 12.0);
  EXPECT_DOUBLE_EQ(out_att.right, 0.0);

  const auto rpm_trip = makeRevReport(true, false, true);
  const auto out_rpm = gateDirectThrust({-5.0, -4.0}, true, true, rpm_trip, 0.2);
  EXPECT_DOUBLE_EQ(out_rpm.left, 0.0);
  EXPECT_DOUBLE_EQ(out_rpm.right, 0.0);
}

TEST(DirectThrustGate, UnpermittedNetAsternClampedWhileTurningPreserved)
{
  const auto no_permit = makeRevReport(false);

  // Both astern -> zero both.
  const auto both = gateDirectThrust({-10.0, -8.0}, true, true, no_permit, 0.10, 1.0, true);
  EXPECT_DOUBLE_EQ(both.left, 0.0);
  EXPECT_DOUBLE_EQ(both.right, 0.0);

  // Forward differential with net astern -> clamp negative side to -positive side.
  const auto mixed = gateDirectThrust({4.0, -10.0}, true, true, no_permit, 0.0, 1.0, true);
  EXPECT_DOUBLE_EQ(mixed.left, 4.0);
  EXPECT_DOUBLE_EQ(mixed.right, -4.0);
  EXPECT_DOUBLE_EQ(mixed.left + mixed.right, 0.0);

  // Mirror case.
  const auto mirrored = gateDirectThrust({-10.0, 4.0}, true, true, no_permit, 0.0, 1.0, true);
  EXPECT_DOUBLE_EQ(mirrored.left, -4.0);
  EXPECT_DOUBLE_EQ(mirrored.right, 4.0);

  // Net forward (even with one negative) passes through unchanged.
  const auto net_forward = gateDirectThrust(
    {12.0, -6.0}, true, true, no_permit, 0.0, 1.0, true);
  EXPECT_DOUBLE_EQ(net_forward.left, 12.0);
  EXPECT_DOUBLE_EQ(net_forward.right, -6.0);
}

TEST(DirectThrustGate, PermittedReverseAndHighSpeedBrakingPassThrough)
{
  const auto permitted = makeRevReport(true);
  const auto rev = gateDirectThrust({-10.0, -8.0}, true, true, permitted, 0.0);
  EXPECT_DOUBLE_EQ(rev.left, -10.0);
  EXPECT_DOUBLE_EQ(rev.right, -8.0);

  // Unpermitted but above the u <= 0.10 m/s threshold: braking allowed.
  const auto no_permit = makeRevReport(false);
  const auto brake = gateDirectThrust({-10.0, -8.0}, true, true, no_permit, 0.11, 1.0, true);
  EXPECT_DOUBLE_EQ(brake.left, -10.0);
  EXPECT_DOUBLE_EQ(brake.right, -8.0);
}

TEST(DirectThrustGate, StrictNoReverseDefaultClampsNegativeDirectThrust)
{
  const auto no_permit = makeRevReport(false);
  const auto both = gateDirectThrust({-10.0, -8.0}, true, true, no_permit, 0.0);
  EXPECT_DOUBLE_EQ(both.left, 0.0);
  EXPECT_DOUBLE_EQ(both.right, 0.0);

  const auto mixed = gateDirectThrust({12.0, -6.0}, true, true, no_permit, 0.0);
  EXPECT_DOUBLE_EQ(mixed.left, 12.0);
  EXPECT_DOUBLE_EQ(mixed.right, 0.0);

  const auto mirrored = gateDirectThrust({-6.0, 12.0}, true, true, no_permit, 0.0);
  EXPECT_DOUBLE_EQ(mirrored.left, 0.0);
  EXPECT_DOUBLE_EQ(mirrored.right, 12.0);

  // High-speed braking is also clamped unless legacy behavior is explicitly enabled.
  const auto high_speed = gateDirectThrust(
    {-10.0, -8.0}, true, true, no_permit, 0.6, 1.0, false);
  EXPECT_DOUBLE_EQ(high_speed.left, 0.0);
  EXPECT_DOUBLE_EQ(high_speed.right, 0.0);

  const auto permitted = makeRevReport(true);
  const auto rev = gateDirectThrust({-10.0, -8.0}, true, true, permitted, 0.0);
  EXPECT_DOUBLE_EQ(rev.left, -10.0);
  EXPECT_DOUBLE_EQ(rev.right, -8.0);
}

TEST(DirectThrustGate, SelectDirectThrustSourceTransitionsAndRejectsCorruptedDirectPacket)
{
  constexpr double kFallbackDelay = 0.25;
  const auto moving_gate = makeFreshGate(0.4, 0.0);
  const auto zero_gate = makeFreshGate(0.0, 0.0);
  VelocityGateState invalid_gate;
  updateVelocityGate(invalid_gate, false, true, true, 0.4, 0.0);

  EXPECT_EQ(
    selectDirectThrustSource(true, 0.05, kFallbackDelay, moving_gate, 0.05, kCmdTimeout),
    DirectThrustSource::DirectActive);
  EXPECT_STREQ(toString(DirectThrustSource::DirectActive), "direct_active");
  EXPECT_STREQ(toString(DirectThrustSource::InverseFallback), "inverse_fallback");
  EXPECT_STREQ(toString(DirectThrustSource::Stopped), "stopped");

  // Corrupted direct packets must stay DirectActive even when age is missing or stale,
  // so SafetyMonitor observes CommandInvalid instead of silently falling back.
  EXPECT_EQ(
    selectDirectThrustSource(false, missing, kFallbackDelay, moving_gate, 0.05, kCmdTimeout),
    DirectThrustSource::DirectActive);
  EXPECT_EQ(
    selectDirectThrustSource(false, 0.01, kFallbackDelay, moving_gate, 0.05, kCmdTimeout),
    DirectThrustSource::DirectActive);
  EXPECT_EQ(
    selectDirectThrustSource(false, 10.0, kFallbackDelay, moving_gate, 0.05, kCmdTimeout),
    DirectThrustSource::DirectActive);

  // Silent direct thrust (>= fallback delay) with fresh moving velocity -> fallback.
  EXPECT_EQ(
    selectDirectThrustSource(true, 0.24, kFallbackDelay, moving_gate, 0.05, kCmdTimeout),
    DirectThrustSource::DirectActive);
  EXPECT_EQ(
    selectDirectThrustSource(true, 0.25, kFallbackDelay, moving_gate, 0.05, kCmdTimeout),
    DirectThrustSource::InverseFallback);
  EXPECT_EQ(
    selectDirectThrustSource(true, missing, kFallbackDelay, moving_gate, 0.05, kCmdTimeout),
    DirectThrustSource::InverseFallback);

  // Silent direct thrust + zero, stale, or invalid velocity gate -> Stopped.
  EXPECT_EQ(
    selectDirectThrustSource(true, 0.30, kFallbackDelay, zero_gate, 0.05, kCmdTimeout),
    DirectThrustSource::Stopped);
  EXPECT_EQ(
    selectDirectThrustSource(true, 0.30, kFallbackDelay, moving_gate, kCmdTimeout, kCmdTimeout),
    DirectThrustSource::Stopped);
  EXPECT_EQ(
    selectDirectThrustSource(true, 0.30, kFallbackDelay, invalid_gate, 0.05, kCmdTimeout),
    DirectThrustSource::Stopped);
}

TEST(DirectThrustGate, CapFallbackThrustEnforcesHoldReverseSpinForwardAndTripLimits)
{
  constexpr double kHoldReverseCap = 6.0;
  constexpr double kSpinCap = 8.0;
  const auto permitted = makeRevReport(true);
  const auto unpermitted = makeRevReport(false);

  // Permitted hold-reverse is bounded below by -6 N per thruster.
  const auto hold_rev = capFallbackThrust(
    {-10.0, -4.0}, -0.2, 0.0, permitted, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(hold_rev.left, -6.0);
  EXPECT_DOUBLE_EQ(hold_rev.right, -4.0);
  const auto hold_rev_mixed = capFallbackThrust(
    {2.0, -10.0}, -0.2, 0.0, permitted, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(hold_rev_mixed.left, 2.0);
  EXPECT_DOUBLE_EQ(hold_rev_mixed.right, -6.0);

  // Unpermitted hold-reverse is clamped to nonnegative thrust.
  const auto unpermitted_rev = capFallbackThrust(
    {-10.0, -4.0}, -0.2, 0.0, unpermitted, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(unpermitted_rev.left, 0.0);
  EXPECT_DOUBLE_EQ(unpermitted_rev.right, 0.0);

  // In-place spin is bounded to [-8, 8] N per thruster.
  const auto spin = capFallbackThrust(
    {-20.0, 12.0}, 0.0, 0.3, unpermitted, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(spin.left, -8.0);
  EXPECT_DOUBLE_EQ(spin.right, 8.0);
  const auto spin_forward = capFallbackThrust(
    {20.0, -20.0}, 0.0, -0.3, permitted, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(spin_forward.left, 8.0);
  EXPECT_DOUBLE_EQ(spin_forward.right, -8.0);

  // Forward / zero commands never command negative thrust.
  const auto forward = capFallbackThrust(
    {-3.0, 10.0}, 0.4, 0.0, permitted, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(forward.left, 0.0);
  EXPECT_DOUBLE_EQ(forward.right, 10.0);
  const auto zero = capFallbackThrust(
    {-3.0, 10.0}, 0.0, 0.0, permitted, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(zero.left, 0.0);
  EXPECT_DOUBLE_EQ(zero.right, 10.0);

  // Attitude / RPM trips force nonnegative thrust even when reverse is permitted.
  const auto attitude_trip = makeRevReport(true, true, false);
  const auto attitude_out = capFallbackThrust(
    {-6.0, 4.0}, -0.2, 0.0, attitude_trip, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(attitude_out.left, 0.0);
  EXPECT_DOUBLE_EQ(attitude_out.right, 4.0);
  const auto rpm_trip = makeRevReport(true, false, true);
  const auto rpm_out = capFallbackThrust(
    {-6.0, 4.0}, -0.2, 0.0, rpm_trip, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(rpm_out.left, 0.0);
  EXPECT_DOUBLE_EQ(rpm_out.right, 4.0);

  // Non-finite raw thrust fails closed.
  const auto nonfinite = capFallbackThrust(
    {std::numeric_limits<double>::quiet_NaN(), 4.0}, 0.4, 0.0,
    permitted, kHoldReverseCap, kSpinCap);
  EXPECT_DOUBLE_EQ(nonfinite.left, 0.0);
  EXPECT_DOUBLE_EQ(nonfinite.right, 0.0);
}

TEST(DirectThrustGate, GatedZeroThrustMapsToNeutralPwmWhenReportActive)
{
  const auto zero = gateDirectThrust({12.0, 8.0}, true, false, makeRevReport(true), 0.0);
  EXPECT_DOUBLE_EQ(zero.left, 0.0);
  EXPECT_DOUBLE_EQ(zero.right, 0.0);

  RcConfig cfg;
  RcThrust rc(cfg);
  SafetyReport active;
  active.state = SafetyState::Active;
  const auto channels = rc.output(active, zero, 0.05);
  EXPECT_EQ(channels[static_cast<std::size_t>(cfg.steering_channel)], 1500U);
  EXPECT_EQ(channels[static_cast<std::size_t>(cfg.throttle_channel)], 1500U);
}

TEST(DirectThrustGate, RcThrustImmediateStopBypassesSlewRateFromFullThrust)
{
  RcConfig cfg;
  RcThrust rc(cfg);
  SafetyReport active;
  active.state = SafetyState::Active;

  const auto steering_idx = static_cast<std::size_t>(cfg.steering_channel);
  const auto throttle_idx = static_cast<std::size_t>(cfg.throttle_channel);
  const RcThrust::Channels release{};

  // Ramp high forward thrust (25 N left, 9 N right) over several ticks so both
  // throttle and steering move well away from the 1500 us center.
  RcThrust::Channels channels{};
  for (int i = 0; i < 7; ++i) {
    channels = rc.output(active, {25.0, 9.0}, 0.05);
  }
  EXPECT_GT(channels[throttle_idx], 1700U);
  EXPECT_GT(channels[steering_idx], 1500U);

  // Immediate stop must snap to neutral on that single tick (no 0.31 s ramp-down).
  channels = rc.output(active, {0.0, 0.0}, 0.05, true);
  EXPECT_EQ(channels[throttle_idx], 1500U);
  EXPECT_EQ(channels[steering_idx], 1500U);

  // Following zero command stays neutral, confirming last_ was zeroed.
  channels = rc.output(active, {0.0, 0.0}, 0.05);
  EXPECT_EQ(channels[throttle_idx], 1500U);
  EXPECT_EQ(channels[steering_idx], 1500U);

  // Inactive safety state still releases all channels to zero.
  EXPECT_EQ(rc.output(SafetyReport{}, {25.0, 9.0}, 0.05), release);
  EXPECT_EQ(rc.output(SafetyReport{}, {0.0, 0.0}, 0.05, true), release);
}

TEST(DirectThrustGate, RcThrustClampNonNegativeCutsReverseImmediatelyOnTrip)
{
  RcConfig cfg;
  const auto steering_idx = static_cast<std::size_t>(cfg.steering_channel);
  const auto throttle_idx = static_cast<std::size_t>(cfg.throttle_channel);
  SafetyReport active;
  active.state = SafetyState::Active;

  // Ramp full reverse braking (-25, -25): throttle is well below center.
  RcThrust rc(cfg);
  RcThrust::Channels channels{};
  for (int i = 0; i < 8; ++i) {
    channels = rc.output(active, {-25.0, -25.0}, 0.05);
  }
  EXPECT_LT(channels[throttle_idx], 1500U);

  // On trip, clampNonNegative() must cut negative last_ first so the very next
  // output snaps to neutral instead of ramping back over ~0.31 s.
  rc.clampNonNegative();
  channels = rc.output(active, {0.0, 0.0}, 0.05);
  EXPECT_EQ(channels[steering_idx], 1500U);
  EXPECT_EQ(channels[throttle_idx], 1500U);

  // Forward differential (+10, -25): reverse component is cut immediately while
  // forward thrust on the other thruster is preserved without reverse lag.
  RcThrust rc_mixed(cfg);
  for (int i = 0; i < 8; ++i) {
    channels = rc_mixed.output(active, {10.0, -25.0}, 0.05);
  }
  EXPECT_LT(channels[throttle_idx], 1500U);
  rc_mixed.clampNonNegative();
  channels = rc_mixed.output(active, {10.0, 0.0}, 0.05);
  EXPECT_GT(channels[throttle_idx], 1500U);
  EXPECT_GT(channels[steering_idx], 1500U);
}

TEST(DirectThrustGate, SlowdownFailSafeZeroTriggersImmediateStop)
{
  constexpr int64_t kMs = 1000000;
  constexpr int64_t t = 1000 * kMs;

  RcConfig cfg;
  RcThrust rc(cfg);
  SafetyReport active;
  active.state = SafetyState::Active;
  const auto steering_idx = static_cast<std::size_t>(cfg.steering_channel);
  const auto throttle_idx = static_cast<std::size_t>(cfg.throttle_channel);

  // Ramp high forward thrust so a slew-limited stop would take ~0.31 s.
  RcThrust::Channels channels{};
  for (int i = 0; i < 8; ++i) {
    channels = rc.output(active, {25.0, 25.0}, 0.05);
  }
  EXPECT_GT(channels[throttle_idx], 1800U);

  // Fresh /cmd_vel_smoothed skewed > 200 ms from /cmd_vel -> fail-safe scale 0.0.
  VelocityGateState safe;
  updateVelocityGate(safe, true, true, true, 0.4, 0.0, t);
  VelocityGateState smooth_skewed;
  updateVelocityGate(smooth_skewed, true, true, true, 0.4, 0.0, t + 250 * kMs);
  const double scale = computeSlowdownScale(safe, smooth_skewed, 0.05, kCmdTimeout);
  ASSERT_DOUBLE_EQ(scale, 0.0);

  const bool immediate_stop = scale <= 0.0;
  ASSERT_TRUE(immediate_stop);
  const auto gated = gateDirectThrust(
    {25.0, 25.0}, true, true, makeRevReport(true), 0.0, scale);
  EXPECT_DOUBLE_EQ(gated.left, 0.0);
  EXPECT_DOUBLE_EQ(gated.right, 0.0);

  channels = rc.output(active, gated, 0.05, immediate_stop);
  EXPECT_EQ(channels[steering_idx], 1500U);
  EXPECT_EQ(channels[throttle_idx], 1500U);
}

TEST(DirectThrustGate, StampsAlignedChecksSkewBound)
{
  constexpr int64_t kMs = 1000000;
  constexpr int64_t t = 1000 * kMs;

  EXPECT_TRUE(stampsAligned(t, t + 100 * kMs, 0.20));
  EXPECT_TRUE(stampsAligned(t, t + 200 * kMs, 0.20));
  EXPECT_FALSE(stampsAligned(t, t + 250 * kMs, 0.20));
  EXPECT_FALSE(stampsAligned(0, t, 0.20));
  EXPECT_FALSE(stampsAligned(t, 0, 0.20));
  EXPECT_FALSE(stampsAligned(-kMs, t, 0.20));
  EXPECT_FALSE(stampsAligned(t, -kMs, 0.20));
}

TEST(DirectThrustGate, SlowdownScaleMatchesCollisionMonitorRatioAndFailSafe)
{
  constexpr int64_t kMs = 1000000;
  constexpr int64_t t = 1000 * kMs;

  VelocityGateState safe;
  updateVelocityGate(safe, true, true, true, 0.4, 0.0, t);

  // Absent or stale /cmd_vel_smoothed -> pass through at 1.0.
  VelocityGateState smooth_absent;
  VelocityGateState smooth_stale;
  updateVelocityGate(smooth_stale, true, true, true, 0.8, 0.0, t);
  EXPECT_DOUBLE_EQ(computeSlowdownScale(safe, smooth_absent, 0.0, kCmdTimeout), 1.0);
  EXPECT_DOUBLE_EQ(computeSlowdownScale(safe, smooth_stale, kCmdTimeout, kCmdTimeout), 1.0);

  // Aligned timestamps -> scale matches collision_monitor output speed ratio.
  VelocityGateState smooth_aligned;
  updateVelocityGate(smooth_aligned, true, true, true, 0.8, 0.0, t);
  const double scale = computeSlowdownScale(safe, smooth_aligned, 0.05, kCmdTimeout);
  EXPECT_DOUBLE_EQ(scale, 0.5);
  const auto scaled = gateDirectThrust(
    {12.0, 8.0}, true, true, makeRevReport(true), 0.0, scale);
  EXPECT_DOUBLE_EQ(scaled.left, 6.0);
  EXPECT_DOUBLE_EQ(scaled.right, 4.0);

  // Equal speeds -> scale 1.0.
  VelocityGateState safe_same;
  updateVelocityGate(safe_same, true, true, true, 0.8, 0.0, t);
  EXPECT_DOUBLE_EQ(
    computeSlowdownScale(safe_same, smooth_aligned, 0.05, kCmdTimeout), 1.0);

  // 150 ms skew is within the 0.20 s default bound -> ratio still applied.
  VelocityGateState safe_skew_150;
  updateVelocityGate(safe_skew_150, true, true, true, 0.4, 0.0, t + 150 * kMs);
  EXPECT_DOUBLE_EQ(
    computeSlowdownScale(safe_skew_150, smooth_aligned, 0.05, kCmdTimeout), 0.5);

  // Fresh but skewed beyond 200 ms -> fail-safe 0.0, never un-scale past collision_monitor.
  VelocityGateState safe_skew_250;
  updateVelocityGate(safe_skew_250, true, true, true, 0.4, 0.0, t + 250 * kMs);
  EXPECT_DOUBLE_EQ(
    computeSlowdownScale(safe_skew_250, smooth_aligned, 0.05, kCmdTimeout), 0.0);
}
}  // namespace
}  // namespace usv_fcu_bridge
