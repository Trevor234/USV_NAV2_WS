#include <gtest/gtest.h>

#include "usv_fcu_bridge/propulsion_monitor.hpp"

namespace usv_fcu_bridge
{
namespace
{
PropulsionSample makeSample(
  double i_l, double i_r, double rpm_l, double rpm_r,
  int pwm_l, int pwm_r, double bus_v = 26.2, double wz = 0.02)
{
  PropulsionSample s;
  s.has_esc = true;
  s.left_current_a = i_l;
  s.right_current_a = i_r;
  s.left_rpm = rpm_l;
  s.right_rpm = rpm_r;
  s.has_rc_out = true;
  s.left_pwm = pwm_l;
  s.right_pwm = pwm_r;
  s.bus_voltage_v = bus_v;
  s.yaw_rate_radps = wz;
  return s;
}

PropulsionReport runConstant(
  PropulsionHealthMonitor & mon, const PropulsionSample & s,
  double t_start, double duration_s, double dt = 0.1)
{
  PropulsionReport out;
  for (double t = t_start; t <= t_start + duration_s + 1e-6; t += dt) {
    out = mon.update(s, t);
  }
  return out;
}

TEST(PropulsionMonitor, HealthyCruiseSprintAndTurnsDoNotFalseTrigger)
{
  PropulsionHealthMonitor mon;
  // Normal 1.4 m/s cruise: I~4 A, RPM~2650, PWM~1725 -> kQ~0.57, etaV~12.6
  auto rep = runConstant(mon, makeSample(4.5, 4.0, 2680, 2620, 1730, 1720, 26.3, 0.02), 0.0, 6.0);
  EXPECT_TRUE(rep.telemetry_available);
  EXPECT_EQ(rep.state, PropulsionState::Normal);
  EXPECT_EQ(rep.affected_side, PropulsionSide::None);

  // Full-throttle healthy sprint with voltage sag (133641 13:59 baseline):
  // I~20 A, RPM~4150, PWM~1995, V~24.7 -> kQ~1.16, etaV~9.51
  rep = runConstant(mon, makeSample(21.0, 18.0, 4150, 4180, 1994, 1994, 24.7, 0.05), 6.1, 6.0);
  EXPECT_EQ(rep.state, PropulsionState::Normal);

  // Sharp differential turn (high wz=0.55 rad/s): high current asymmetry is expected!
  rep = runConstant(mon, makeSample(16.0, 2.0, 3900, 2200, 1950, 1680, 25.8, 0.55), 12.2, 6.0);
  EXPECT_EQ(rep.state, PropulsionState::Normal);
}

TEST(PropulsionMonitor, DetectsSingleSideSevereEntanglementAndRecovers)
{
  PropulsionHealthMonitor mon;
  // Seed healthy baseline first
  auto rep = runConstant(mon, makeSample(4.5, 3.5, 2650, 2550, 1730, 1715, 26.4, 0.02), 0.0, 4.0);
  EXPECT_EQ(rep.state, PropulsionState::Normal);

  // Reproduce 2026-12-21 15:33:10 severe ESC0 fouling:
  // ch1=2000, ch3=1640, I0=22 A, I2=1 A, rpm0=3550, rpm2=1850, V=25.0 -> kQ0=1.75, etaV0=7.95
  rep = runConstant(mon, makeSample(22.0, 1.0, 3550, 1850, 2000, 1640, 25.0, 0.01), 4.1, 5.5);
  EXPECT_EQ(rep.state, PropulsionState::Fault);
  EXPECT_TRUE(rep.fouled);
  EXPECT_TRUE(rep.overload);
  EXPECT_TRUE(rep.asymmetry);
  EXPECT_FALSE(rep.stalled);
  EXPECT_EQ(rep.affected_side, PropulsionSide::Left);

  // Return to healthy cruise -> clears after window + clear_s
  rep = runConstant(mon, makeSample(4.0, 4.0, 2650, 2650, 1725, 1725, 26.4, 0.01), 9.7, 6.0);
  EXPECT_EQ(rep.state, PropulsionState::Normal);
  EXPECT_FALSE(rep.fouled);
}

TEST(PropulsionMonitor, DetectsBilateralSymmetricFoulingViaTorqueAndEfficiency)
{
  PropulsionHealthMonitor mon;
  // Both propellers equally wrapped in weeds -> zero asymmetry, but kQ=1.67 and etaV=7.9
  auto rep = runConstant(mon, makeSample(20.5, 20.5, 3500, 3500, 2000, 2000, 25.0, 0.01), 0.0, 6.0);
  EXPECT_EQ(rep.state, PropulsionState::Fault);
  EXPECT_TRUE(rep.fouled);
  EXPECT_FALSE(rep.asymmetry);
  EXPECT_EQ(rep.affected_side, PropulsionSide::Both);
}

TEST(PropulsionMonitor, DetectsResidualPartialAsymmetryAsWarning)
{
  PropulsionHealthMonitor mon;
  // Reproduce 2026-12-21 15:37:30 B7 residual fouling:
  // Straight cruise (wz=0.05), I0=8 A, I2=1.5 A -> dI=6.5 A, ratio=5.33, kQ0=1.01
  auto rep = runConstant(mon, makeSample(8.0, 1.5, 2810, 2100, 1785, 1665, 25.6, 0.05), 0.0, 6.0);
  EXPECT_EQ(rep.state, PropulsionState::Warning);
  EXPECT_TRUE(rep.asymmetry);
  EXPECT_FALSE(rep.fouled);
  EXPECT_EQ(rep.affected_side, PropulsionSide::Left);
}

TEST(PropulsionMonitor, DetectsStalledShaftOrShroudJam)
{
  PropulsionHealthMonitor mon;
  // Right prop jammed: PWM=1750 (dp=250), I=10 A, RPM=250 (< 800)
  auto rep = runConstant(mon, makeSample(3.0, 10.0, 2200, 250, 1700, 1750, 26.5, 0.15), 0.0, 6.0);
  EXPECT_EQ(rep.state, PropulsionState::Fault);
  EXPECT_TRUE(rep.stalled);
  EXPECT_EQ(rep.affected_side, PropulsionSide::Right);
}

TEST(PropulsionMonitor, SafeNoOpWhenEscTelemetryAbsent)
{
  PropulsionHealthMonitor mon;
  PropulsionSample empty;
  empty.has_esc = false;
  auto rep = runConstant(mon, empty, 0.0, 5.0);
  EXPECT_FALSE(rep.telemetry_available);
  EXPECT_EQ(rep.state, PropulsionState::Normal);
  EXPECT_FALSE(rep.fouled);
  EXPECT_FALSE(rep.stalled);
}

TEST(PropulsionMonitor, RapidThrottlePulsingDoesNotInflateTorqueIndex)
{
  PropulsionHealthMonitor mon;
  PropulsionReport rep;
  // Alternate healthy low/high throttle pulses (exact k_Q = 1.0 at every instant):
  // 1500 rpm -> 2.25 A, 3500 rpm -> 12.25 A. Using mean(rpm)^2 would yield k_Q=1.16,
  // and even larger swings would falsely cross warn_kq_threshold.
  for (int i = 0; i < 60; ++i) {
    const double t = static_cast<double>(i) * 0.1;
    const bool high = (i % 6) < 2;
    const double rpm = high ? 3500.0 : 1400.0;
    const double curr = 1.0 * (rpm / 1000.0) * (rpm / 1000.0);
    const int pwm = high ? 1860 : 1620;
    rep = mon.update(makeSample(curr, curr, rpm, rpm, pwm, pwm, 26.2, 0.02), t);
  }
  EXPECT_EQ(rep.state, PropulsionState::Normal);
  EXPECT_NEAR(rep.left_k_q, 1.0, 1e-3);
  EXPECT_NEAR(rep.right_k_q, 1.0, 1e-3);
}
}  // namespace
}  // namespace usv_fcu_bridge
