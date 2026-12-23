#include <algorithm>
#include <stdexcept>

#include "gtest/gtest.h"
#include "usv_fcu_bridge/safety_monitor.hpp"

using namespace usv_fcu_bridge;

namespace
{
SafetyInputs ready()
{
  SafetyInputs in;
  in.state_age_s = in.odom_age_s = in.cmd_age_s = 0.1;
  in.connected = in.armed = true;
  in.mode = "GUIDED";
  return in;
}
}  // namespace

TEST(SafetyMonitor, RejectsInvalidContractsAtConstruction)
{
  EXPECT_THROW(SafetyMonitor({}, "mavros_guided_vel", {}), std::invalid_argument);
  EXPECT_THROW(SafetyMonitor({}, "mavros_rc_thrust", {"GUIDED"}), std::invalid_argument);
  EXPECT_THROW(SafetyMonitor({}, "vrx_thrust", {"MANUAL"}), std::invalid_argument);
  EXPECT_THROW(SafetyMonitor({}, "invalid", {}), std::invalid_argument);
  EXPECT_NO_THROW(SafetyMonitor({}, "mavros_guided_vel", {"GUIDED"}));
  EXPECT_NO_THROW(SafetyMonitor({}, "mavros_rc_thrust", {"MANUAL"}));
  EXPECT_NO_THROW(SafetyMonitor({}, "vrx_thrust", {"SIM"}));
  EXPECT_NO_THROW(SafetyMonitor({}, "vrx_thrust", {}));
}

TEST(SafetyMonitor, ReportsAllWatchdogsAndInvalidSamples)
{
  SafetyMonitor monitor({}, "mavros_guided_vel", {"GUIDED"});
  EXPECT_EQ(monitor.evaluate({}).state, SafetyState::Standby);
  auto in = ready();
  EXPECT_TRUE(monitor.evaluate(in).active());
  in.state_age_s = 3.0;
  in.odom_age_s = 1.0;
  in.cmd_age_s = 0.5;
  const auto report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_EQ(report.reasons, StateTimeout | OdomTimeout | CommandTimeout);
  in = ready();
  in.u = std::numeric_limits<double>::infinity();
  in.cmd_age_s = -0.01;
  EXPECT_EQ(monitor.evaluate(in).reasons, OdomInvalid | CommandInvalid);
}

TEST(SafetyMonitor, GatesDisconnectedDisarmedAndWrongMode)
{
  SafetyMonitor monitor({}, "mavros_guided_vel", {"GUIDED"});
  auto in = ready();
  in.connected = in.armed = false;
  in.mode = "HOLD";
  auto report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Standby);
  EXPECT_EQ(report.reasons, Disconnected | Disarmed | ModeMismatch);
  EXPECT_TRUE(monitor.evaluate(ready()).active());
  in = ready();
  in.mode = "HOLD";
  EXPECT_EQ(monitor.evaluate(in).state, SafetyState::Standby);
}

TEST(SafetyMonitor, UsesMapPositionAndPlanarSpeed)
{
  SafetyConfig config;
  config.geofence_center_x = 10.0;
  SafetyMonitor monitor(config, "mavros_guided_vel", {"GUIDED"});
  auto in = ready();
  in.x = 210.0;
  in.u = 3.0;
  EXPECT_TRUE(monitor.evaluate(in).active());
  in.x = 211.0;
  in.u = 2.5;
  in.v = 2.0;
  const auto report = monitor.evaluate(in);
  EXPECT_DOUBLE_EQ(report.distance_from_home_m, 201.0);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_EQ(report.reasons, Geofence | Overspeed);
}

TEST(SafetyMonitor, WarnsAtLowBatteryAndStopsAtCriticalBattery)
{
  SafetyConfig config;
  config.require_battery = true;
  SafetyMonitor monitor(config, "mavros_guided_vel", {"GUIDED"});
  auto in = ready();
  EXPECT_EQ(monitor.evaluate(in).reasons, BatteryMissing);
  in.battery_age_s = 0.0;
  in.battery_v = 25.0;
  EXPECT_TRUE(monitor.evaluate(in).active());
  EXPECT_EQ(monitor.evaluate(in).reasons, LowBattery);
  in.battery_v = 24.4;
  EXPECT_EQ(monitor.evaluate(in).state, SafetyState::Failsafe);
  EXPECT_EQ(monitor.evaluate(in).reasons, CriticalBattery | LowBattery);
  in.battery_v = 26.8;
  in.battery_age_s = 3.0;
  EXPECT_EQ(monitor.evaluate(in).reasons, BatteryTimeout);
}

TEST(GuidedVelocity, LimitsActiveDemandAndRepeatedlyOutputsZero)
{
  const GuidedVelocity guided(0.0, 0.8, 0.45);
  const auto active = guided.output({SafetyState::Active}, {3.0, -2.0});
  EXPECT_DOUBLE_EQ(active.u, 0.8);
  EXPECT_DOUBLE_EQ(active.r, -0.45);
  for (const auto state : {SafetyState::Standby, SafetyState::Failsafe}) {
    for (int i = 0; i < 30; ++i) {
      const auto stop = guided.output({state}, {3.0, -2.0});
      EXPECT_DOUBLE_EQ(stop.u, 0.0);
      EXPECT_DOUBLE_EQ(stop.r, 0.0);
    }
  }
}

TEST(RcThrust, EnforcesPwmContract)
{
  EXPECT_TRUE(validateRcPwmContract(1000, 1500, 2000));
  EXPECT_FALSE(validateRcPwmContract(1100, 1500, 1900));
  EXPECT_FALSE(validateRcPwmContract(1000, 1520, 2000));
  EXPECT_FALSE(validateRcPwmContract(900, 1500, 2000));
  EXPECT_FALSE(validateRcPwmContract(1000, 1500, 2100));

  RcConfig bad_min;
  bad_min.min_pwm = 1100;
  EXPECT_THROW((void)RcThrust{bad_min}, std::invalid_argument);
  RcConfig bad_center;
  bad_center.center_pwm = 1520;
  EXPECT_THROW((void)RcThrust{bad_center}, std::invalid_argument);
  RcConfig bad_max;
  bad_max.max_pwm = 1900;
  EXPECT_THROW((void)RcThrust{bad_max}, std::invalid_argument);
}

TEST(RcThrust, MixesSignsQuantizesAndReleasesAllChannels)
{
  RcThrust rc({});
  const SafetyReport active{SafetyState::Active};
  const auto straight = rc.output(active, {25.0, 25.0}, 1.0);
  EXPECT_EQ(straight[0], 1500);
  EXPECT_EQ(straight[2], 1875);
  EXPECT_EQ(straight[1], 65535);
  const auto left = rc.output(active, {-25.0, 25.0}, 1.0);
  EXPECT_EQ(left[0], 1300);
  EXPECT_EQ(left[2], 1500);
  const auto right = rc.output(active, {25.0, -25.0}, 1.0);
  EXPECT_EQ(right[0], 1700);
  const auto reverse = rc.output(active, {-25.0, -25.0}, 1.0);
  EXPECT_EQ(reverse[2], 1125);
  EXPECT_EQ(rc.output({SafetyState::Standby}, {25.0, 25.0}, 1.0), RcThrust::Channels{});
  EXPECT_EQ(rc.output(active, {25.0, 25.0}, 0.05)[2], 1560);
  EXPECT_EQ(rc.output({SafetyState::Failsafe}, {25.0, 25.0}, 1.0), RcThrust::Channels{});

  RcConfig calibration;
  calibration.steering_gain = calibration.throttle_gain = 2.0;
  RcThrust saturated(calibration);
  EXPECT_EQ(saturated.output(active, {-100.0, 100.0}, 1.0)[0], 1000);
  EXPECT_EQ(saturated.output(active, {100.0, -100.0}, 1.0)[0], 2000);
  EXPECT_EQ(saturated.output(active, {100.0, 100.0}, 1.0)[2], 2000);
  EXPECT_EQ(saturated.output(active, {-100.0, -100.0}, 1.0)[2], 1000);
}

TEST(SafetyMonitor, HoldHeartbeatPreventsFalseCmdTimeoutWithoutMaskingFaults)
{
  SafetyConfig config;
  config.hold_timeout_s = 1.0;
  SafetyMonitor monitor(config, "mavros_guided_vel", {"GUIDED"});

  // Enter ACTIVE first so watchdogs are armed.
  auto in = ready();
  ASSERT_TRUE(monitor.evaluate(in).active());

  // Command stops while fresh mission hold heartbeat is active -> STANDBY + MissionHold (zero output).
  in.cmd_age_s = 2.0;
  in.hold_age_s = 0.2;
  auto report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Standby);
  EXPECT_EQ(report.reasons, MissionHold);

  // Hold heartbeat expires without command -> FAILSAFE + CommandTimeout.
  in.hold_age_s = 1.1;
  report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_EQ(report.reasons, CommandTimeout);

  // Fresh hold heartbeat MUST NEVER mask immediate faults (geofence, overspeed, critical battery, invalid cmd).
  in.hold_age_s = 0.1;
  in.x = 205.0;
  report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_TRUE((report.reasons & Geofence) != 0U);

  in = ready();
  in.cmd_age_s = 2.0;
  in.hold_age_s = 0.1;
  in.u = 3.5;
  report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_TRUE((report.reasons & Overspeed) != 0U);

  in = ready();
  in.cmd_age_s = 2.0;
  in.hold_age_s = 0.1;
  in.odom_age_s = 1.5;
  report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_TRUE((report.reasons & OdomTimeout) != 0U);

  // Resuming fresh cmd_vel returns immediately to ACTIVE even if hold heartbeat hasn't expired yet.
  in = ready();
  in.hold_age_s = 0.1;
  report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Active);
  EXPECT_EQ(report.reasons, 0U);
}

TEST(GuidedVelocity, SupportsDynamicSpeedLimitOverrideAndRestore)
{
  GuidedVelocity guided(0.0, 0.8, 0.45);
  EXPECT_DOUBLE_EQ(guided.output({SafetyState::Active}, {2.0, 0.0}).u, 0.8);
  guided.setMaxSpeed(1.8);
  EXPECT_DOUBLE_EQ(guided.output({SafetyState::Active}, {2.0, 0.0}).u, 1.8);
  guided.setMaxSpeed(0.8);
  EXPECT_DOUBLE_EQ(guided.output({SafetyState::Active}, {2.0, 0.0}).u, 0.8);
}

TEST(SafetyMonitor, ReportsPropulsionWarningsWithoutBlockingAndFailsafesOnFault)
{
  SafetyConfig config;
  EXPECT_TRUE(config.propulsion_fault_triggers_failsafe);
  SafetyMonitor monitor(config, "mavros_guided_vel", {"GUIDED"});

  auto in = ready();
  in.propulsion_overload = true;
  in.propulsion_asymmetry = true;
  auto report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Active);
  EXPECT_EQ(report.reasons, PropulsionOverload | PropulsionAsymmetry);

  in = ready();
  in.propulsion_fouled = true;
  report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_EQ(report.reasons, PropulsionFouled);

  in = ready();
  in.propulsion_stalled = true;
  report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_EQ(report.reasons, PropulsionStalled);

  // Even while in mission hold, propulsion fault must not be masked into Standby.
  in = ready();
  in.cmd_age_s = 2.0;
  in.hold_age_s = 0.1;
  in.propulsion_fouled = true;
  report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Failsafe);
  EXPECT_TRUE((report.reasons & PropulsionFouled) != 0U);
}

TEST(SafetyMonitor, AllowsDisablingPropulsionFaultFailsafeTrigger)
{
  SafetyConfig config;
  config.propulsion_fault_triggers_failsafe = false;
  SafetyMonitor monitor(config, "mavros_guided_vel", {"GUIDED"});

  auto in = ready();
  in.propulsion_fouled = true;
  in.propulsion_stalled = true;
  const auto report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Active);
  EXPECT_EQ(report.reasons, PropulsionFouled | PropulsionStalled);
}

TEST(SafetyMonitor, ReverseGuardReasonsDoNotBlockActiveAndGuidedSupportsMinSpeed)
{
  SafetyMonitor monitor({}, "mavros_guided_vel", {"GUIDED"});
  auto in = ready();
  in.reverse_not_permitted = true;
  in.reverse_attitude_limit = true;
  in.reverse_rpm_limit = true;
  const auto report = monitor.evaluate(in);
  EXPECT_EQ(report.state, SafetyState::Active);
  EXPECT_EQ(report.reasons, ReverseNotPermitted | ReverseAttitudeLimit | ReverseRpmLimit);

  GuidedVelocity guided(0.0, 0.8, 0.45);
  EXPECT_DOUBLE_EQ(guided.output({SafetyState::Active}, {-0.20, 0.10}).u, 0.0);
  guided.setMinSpeed(-0.20);
  EXPECT_DOUBLE_EQ(guided.output({SafetyState::Active}, {-0.25, 0.10}).u, -0.20);
  guided.setMinSpeed(0.0);
  EXPECT_DOUBLE_EQ(guided.output({SafetyState::Active}, {-0.20, 0.10}).u, 0.0);
}
