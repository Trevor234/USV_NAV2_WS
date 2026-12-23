#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "usv_fcu_bridge/velocity_smoother_gate.hpp"

namespace usv_fcu_bridge
{
namespace
{
VelocitySmootherGateConfig makeConfig()
{
  VelocitySmootherGateConfig config;
  config.default_max_vx = 0.8;
  config.default_min_vx = 0.0;
  config.default_max_accel_vx = 0.45;
  config.default_max_decel_vx = -0.55;
  config.max_override_vx = 1.2;
  config.hold_reverse_enabled = true;
  config.hold_reverse_min_vx = -0.20;
  config.hold_reverse_max_accel = 0.15;
  config.hold_reverse_max_decel = -0.25;
  config.hold_reverse_permit_timeout_s = 0.5;
  return config;
}
}  // namespace

TEST(SpeedLimit, AppliesAbsoluteLimitAndOverride)
{
  VelocitySmootherGate gate(makeConfig());

  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(0.45, false, 0.8), 0.45);
  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(1.05, false, 0.45), 1.05);
  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(1.2, false, 0.45), 1.2);
  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(1.8, false, 0.45), 1.2);
}

TEST(SpeedLimit, AppliesPercentageLimitAndOverride)
{
  VelocitySmootherGate gate(makeConfig());

  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(50.0, true, 0.8), 0.4);
  EXPECT_NEAR(gate.computeSpeedLimitVx(125.0, true, 0.4), 1.0, 1e-12);
  EXPECT_NEAR(gate.computeSpeedLimitVx(150.0, true, 0.4), 1.2, 1e-12);
  EXPECT_NEAR(gate.computeSpeedLimitVx(200.0, true, 0.4), 1.2, 1e-12);
}

TEST(SpeedLimit, ZeroRestoresDefaultAndInvalidValuesAreIgnored)
{
  VelocitySmootherGate gate(makeConfig());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(0.0, false, 0.35), 0.8);
  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(0.0, true, 1.1), 0.8);
  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(-0.1, false, 0.65), 0.65);
  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(nan, false, 0.65), 0.65);
  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(inf, false, 0.65), 0.65);
  EXPECT_DOUBLE_EQ(gate.computeSpeedLimitVx(-inf, false, 0.65), 0.65);
}

TEST(SpeedLimit, ClampsToNonNegativeLowerBound)
{
  VelocitySmootherGateConfig positive_floor = makeConfig();
  positive_floor.default_min_vx = 0.25;
  VelocitySmootherGate positive_floor_gate(positive_floor);
  EXPECT_DOUBLE_EQ(positive_floor_gate.computeSpeedLimitVx(0.10, false, 0.8), 0.25);

  VelocitySmootherGateConfig negative_floor = makeConfig();
  negative_floor.default_min_vx = -0.20;
  VelocitySmootherGate negative_floor_gate(negative_floor);
  EXPECT_DOUBLE_EQ(negative_floor_gate.computeSpeedLimitVx(0.05, false, 0.8), 0.05);
}

TEST(HoldReverseGate, DisabledAlwaysUsesNonNegativeLimitAndClampsNegativeCommand)
{
  VelocitySmootherGateConfig config = makeConfig();
  config.hold_reverse_enabled = false;
  VelocitySmootherGate gate(config);

  auto limits = gate.evaluateHoldReverse(true, 0.1, false, 0.30);
  EXPECT_FALSE(limits.permit_fresh);
  EXPECT_DOUBLE_EQ(limits.min_vx, 0.0);
  EXPECT_DOUBLE_EQ(limits.max_accel_vx, 0.45);
  EXPECT_DOUBLE_EQ(limits.max_decel_vx, -0.55);
  EXPECT_DOUBLE_EQ(limits.clamped_last_cmd_vx, 0.30);

  limits = gate.evaluateHoldReverse(true, 0.1, true, -0.18);
  EXPECT_FALSE(limits.permit_fresh);
  EXPECT_DOUBLE_EQ(limits.min_vx, 0.0);
  EXPECT_DOUBLE_EQ(limits.max_accel_vx, 0.45);
  EXPECT_DOUBLE_EQ(limits.max_decel_vx, -0.55);
  EXPECT_DOUBLE_EQ(limits.clamped_last_cmd_vx, 0.0);
}

TEST(HoldReverseGate, EnabledWithoutPermitLocksNonNegativeLimit)
{
  VelocitySmootherGate gate(makeConfig());

  const auto limits = gate.evaluateHoldReverse(false, 0.1, true, -0.18);
  EXPECT_FALSE(limits.permit_fresh);
  EXPECT_DOUBLE_EQ(limits.min_vx, 0.0);
  EXPECT_DOUBLE_EQ(limits.max_accel_vx, 0.45);
  EXPECT_DOUBLE_EQ(limits.max_decel_vx, -0.55);
  EXPECT_DOUBLE_EQ(limits.clamped_last_cmd_vx, 0.0);
}

TEST(HoldReverseGate, FreshPermitUsesDefaultProfileWhenNotReversing)
{
  VelocitySmootherGate gate(makeConfig());

  const auto limits = gate.evaluateHoldReverse(true, 0.0, false, 0.12);
  EXPECT_TRUE(limits.permit_fresh);
  EXPECT_DOUBLE_EQ(limits.min_vx, -0.20);
  EXPECT_DOUBLE_EQ(limits.max_accel_vx, 0.45);
  EXPECT_DOUBLE_EQ(limits.max_decel_vx, -0.55);
  EXPECT_DOUBLE_EQ(limits.clamped_last_cmd_vx, 0.12);
}

TEST(HoldReverseGate, FreshPermitUsesReverseProfileWhenReversing)
{
  VelocitySmootherGate gate(makeConfig());

  auto limits = gate.evaluateHoldReverse(true, 0.499, true, -0.18);
  EXPECT_TRUE(limits.permit_fresh);
  EXPECT_DOUBLE_EQ(limits.min_vx, -0.20);
  EXPECT_DOUBLE_EQ(limits.max_accel_vx, 0.15);
  EXPECT_DOUBLE_EQ(limits.max_decel_vx, -0.25);
  EXPECT_DOUBLE_EQ(limits.clamped_last_cmd_vx, -0.18);

  VelocitySmootherGateConfig invalid_reverse_profile = makeConfig();
  invalid_reverse_profile.hold_reverse_max_accel = 0.0;
  VelocitySmootherGate fallback_gate(invalid_reverse_profile);
  limits = fallback_gate.evaluateHoldReverse(true, 0.1, true, -0.18);
  EXPECT_TRUE(limits.permit_fresh);
  EXPECT_DOUBLE_EQ(limits.min_vx, -0.20);
  EXPECT_DOUBLE_EQ(limits.max_accel_vx, 0.45);
  EXPECT_DOUBLE_EQ(limits.max_decel_vx, -0.55);
  EXPECT_DOUBLE_EQ(limits.clamped_last_cmd_vx, -0.18);
}

TEST(HoldReverseGate, ExpiredNegativeOrInvalidAgeRevokesPermitAndClampsTrailingSpeed)
{
  VelocitySmootherGate gate(makeConfig());
  const auto expect_revoked = [&gate](double age_s) {
      const auto limits = gate.evaluateHoldReverse(true, age_s, true, -0.18);
      EXPECT_FALSE(limits.permit_fresh);
      EXPECT_DOUBLE_EQ(limits.min_vx, 0.0);
      EXPECT_DOUBLE_EQ(limits.max_accel_vx, 0.45);
      EXPECT_DOUBLE_EQ(limits.max_decel_vx, -0.55);
      EXPECT_DOUBLE_EQ(limits.clamped_last_cmd_vx, 0.0);
    };

  expect_revoked(0.5);
  expect_revoked(-0.01);
  expect_revoked(std::numeric_limits<double>::quiet_NaN());
}
}  // namespace usv_fcu_bridge
