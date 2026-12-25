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
  const auto out = gateDirectThrust(requested, true, true, report, 0.0);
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
  const auto both = gateDirectThrust({-10.0, -8.0}, true, true, no_permit, 0.10);
  EXPECT_DOUBLE_EQ(both.left, 0.0);
  EXPECT_DOUBLE_EQ(both.right, 0.0);

  // Forward differential with net astern -> clamp negative side to -positive side.
  const auto mixed = gateDirectThrust({4.0, -10.0}, true, true, no_permit, 0.0);
  EXPECT_DOUBLE_EQ(mixed.left, 4.0);
  EXPECT_DOUBLE_EQ(mixed.right, -4.0);
  EXPECT_DOUBLE_EQ(mixed.left + mixed.right, 0.0);

  // Mirror case.
  const auto mirrored = gateDirectThrust({-10.0, 4.0}, true, true, no_permit, 0.0);
  EXPECT_DOUBLE_EQ(mirrored.left, -4.0);
  EXPECT_DOUBLE_EQ(mirrored.right, 4.0);

  // Net forward (even with one negative) passes through unchanged.
  const auto net_forward = gateDirectThrust({12.0, -6.0}, true, true, no_permit, 0.0);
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
  const auto brake = gateDirectThrust({-10.0, -8.0}, true, true, no_permit, 0.11);
  EXPECT_DOUBLE_EQ(brake.left, -10.0);
  EXPECT_DOUBLE_EQ(brake.right, -8.0);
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
}  // namespace
}  // namespace usv_fcu_bridge
