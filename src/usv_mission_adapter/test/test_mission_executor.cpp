#include <cmath>
#include <string>

#include "gtest/gtest.h"
#include "usv_mission_adapter/mission_executor.hpp"

using namespace usv_mission_adapter;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr GeoPoint kOrigin{30.88985, 121.89280};

MissionPlan parseOk(const std::string & json_str, const ValidationConfig & cfg = ValidationConfig{})
{
  const auto res = parseMissionJson(json_str, cfg, kOrigin);
  EXPECT_TRUE(res.ok) << (res.errors.empty() ? "" : res.errors.front().reason);
  return *res.plan;
}

void dispatchAndAccept(MissionExecutor & ex, NavActionKind expected)
{
  const auto d = ex.nextDirective();
  ASSERT_EQ(d.kind, expected);
  ex.onActionSent();
  ex.onActionAccepted();
}
}  // namespace

TEST(MissionExecutor, MultiLegSpeedSwitchHoldAndStationKeep2p5m)
{
  MissionExecutor ex;
  ex.setOrigin(kOrigin);
  ex.onOdometry({0.0, 0.0, 0.0}, 0.0);

  const auto plan = parseOk(R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-legs",
    "seq": 1,
    "waypoints": [
      {"id": 1, "lat": 30.88995, "lon": 121.89280, "mode": "normal"},
      {"id": 2, "lat": 30.89005, "lon": 121.89280, "speed_mps": 1.5, "mode": "normal"},
      {"id": 3, "lat": 30.89015, "lon": 121.89280, "speed_mps": 0.5, "mode": "hold", "hold_s": 10.0, "hold_type": "station_keep", "hold_radius_m": 2.5},
      {"id": 4, "lat": 30.89025, "lon": 121.89280, "mode": "normal", "nav_profile": "cautious"}
    ]
  })");

  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);

  // Leg 1 has 3 poses (wp 0, 1, 2)
  auto d = ex.nextDirective();
  ASSERT_EQ(d.kind, NavActionKind::SendThroughPoses);
  ASSERT_EQ(d.poses.size(), 3U);
  EXPECT_FALSE(d.use_hold_goal_checker);

  // Before feedback: wp 0 -> default speed (nullopt), standard profile, no hold heartbeat
  auto st = ex.status(1.0);
  EXPECT_EQ(st.state, ExecutorState::Navigating);
  EXPECT_EQ(st.current_index, 0);
  EXPECT_FALSE(st.speed_limit_mps.has_value());
  EXPECT_EQ(st.nav_profile, NavProfile::Standard);
  EXPECT_FALSE(st.hold_heartbeat);

  ex.onActionSent();
  ex.onActionAccepted();

  // Feedback: 2 poses remaining => now heading to wp 1 (speed 1.5 m/s)
  ex.onNavFeedback(2);
  st = ex.status(2.0);
  EXPECT_EQ(st.current_index, 1);
  ASSERT_TRUE(st.speed_limit_mps.has_value());
  EXPECT_DOUBLE_EQ(*st.speed_limit_mps, 1.5);

  // Feedback: 1 pose remaining => heading to wp 2 (speed 0.5 m/s)
  ex.onNavFeedback(1);
  st = ex.status(3.0);
  EXPECT_EQ(st.current_index, 2);
  ASSERT_TRUE(st.speed_limit_mps.has_value());
  EXPECT_DOUBLE_EQ(*st.speed_limit_mps, 0.5);

  // Leg 1 finishes -> enter Holding at wp 2
  const Pose wp2_pose = d.poses[2];
  ex.onOdometry(wp2_pose, 10.0);
  ex.onActionFinished(ActionResult::Succeeded, 10.0);

  st = ex.status(12.0);
  EXPECT_EQ(st.state, ExecutorState::Holding);
  EXPECT_EQ(st.current_index, 2);
  EXPECT_TRUE(st.hold_heartbeat);
  EXPECT_NEAR(st.hold_remaining_s, 8.0, 1e-6);
  EXPECT_FALSE(st.speed_limit_mps.has_value());

  // Drift 2.0 m (< 2.5 m) => stays Holding
  ex.onOdometry({wp2_pose.east + 2.0, wp2_pose.north, 0.0}, 13.0);
  ex.tick(13.0);
  EXPECT_EQ(ex.status(13.0).state, ExecutorState::Holding);
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::None);

  // Drift 2.7 m (> 2.5 m) => triggers Plan 2A HoldReturning with hold_goal_checker
  ex.onOdometry({wp2_pose.east + 2.7, wp2_pose.north, 0.0}, 14.0);
  ex.tick(14.0);
  EXPECT_EQ(ex.status(14.0).state, ExecutorState::HoldReturning);
  EXPECT_FALSE(ex.status(14.0).hold_heartbeat);
  d = ex.nextDirective();
  ASSERT_EQ(d.kind, NavActionKind::SendToPose);
  EXPECT_TRUE(d.use_hold_goal_checker);
  ex.onActionSent();
  ex.onActionAccepted();

  // Back within 0.5 m and succeeded => returns to Holding
  ex.onOdometry({wp2_pose.east + 0.5, wp2_pose.north, 0.0}, 16.0);
  ex.onActionFinished(ActionResult::Succeeded, 16.0);
  EXPECT_EQ(ex.status(16.0).state, ExecutorState::Holding);
  EXPECT_TRUE(ex.status(16.0).hold_heartbeat);

  // At t=20.0s hold completes => Leg 2 (wp 3, cautious profile) starts
  ex.tick(20.1);
  st = ex.status(20.1);
  EXPECT_EQ(st.state, ExecutorState::Navigating);
  EXPECT_EQ(st.current_index, 3);
  EXPECT_EQ(st.nav_profile, NavProfile::Cautious);
  dispatchAndAccept(ex, NavActionKind::SendThroughPoses);
  ex.onActionFinished(ActionResult::Succeeded, 30.0);
  EXPECT_EQ(ex.status(30.0).state, ExecutorState::Succeeded);
}

TEST(MissionExecutor, HeadingHoldSpinsAndRealignsAfterDrift)
{
  MissionExecutor ex;
  ex.setOrigin(kOrigin);
  // Boat pointing East (yaw = 0)
  ex.onOdometry({0.0, 0.0, 0.0}, 0.0);

  // heading_deg = 0 (True North => ENU yaw = +pi/2)
  const auto plan = parseOk(R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-heading",
    "seq": 1,
    "waypoints": [
      {"id": 1, "lat": 30.88995, "lon": 121.89280, "mode": "heading_hold", "heading_deg": 0.0, "hold_s": 10.0}
    ]
  })");
  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);
  const auto leg = ex.nextDirective();
  ASSERT_EQ(leg.kind, NavActionKind::SendThroughPoses);
  ex.onActionSent();
  ex.onActionAccepted();

  // Arrive pointing East (yaw = 0) -> must Spin +pi/2
  const Pose wp0 = leg.poses[0];
  ex.onOdometry({wp0.east, wp0.north, 0.0}, 5.0);
  ex.onActionFinished(ActionResult::Succeeded, 5.0);

  EXPECT_EQ(ex.status(5.0).state, ExecutorState::Spinning);
  const auto spin = ex.nextDirective();
  ASSERT_EQ(spin.kind, NavActionKind::SendSpin);
  EXPECT_NEAR(spin.spin_delta_rad, kPi / 2.0, 1e-6);
  ex.onActionSent();
  ex.onActionAccepted();

  // Spin completes -> enters Holding at t=8.0
  ex.onOdometry({wp0.east, wp0.north, kPi / 2.0}, 8.0);
  ex.onActionFinished(ActionResult::Succeeded, 8.0);
  EXPECT_EQ(ex.status(8.0).state, ExecutorState::Holding);
  EXPECT_NEAR(ex.status(10.0).hold_remaining_s, 8.0, 1e-6);

  // Drift out and return pointing South (-pi/2) -> must re-spin without resetting timer
  ex.onOdometry({wp0.east + 3.0, wp0.north, -kPi / 2.0}, 11.0);
  ex.tick(11.0);
  dispatchAndAccept(ex, NavActionKind::SendToPose);
  ex.onOdometry({wp0.east, wp0.north, 0.0}, 13.0);
  ex.onActionFinished(ActionResult::Succeeded, 13.0);
  EXPECT_EQ(ex.status(13.0).state, ExecutorState::Spinning);
  dispatchAndAccept(ex, NavActionKind::SendSpin);
  ex.onOdometry({wp0.east, wp0.north, kPi / 2.0}, 15.0);
  ex.onActionFinished(ActionResult::Succeeded, 15.0);
  EXPECT_EQ(ex.status(15.0).state, ExecutorState::Holding);
  // Hold started at 8.0 -> at 15.0 remaining should be 3.0, NOT reset to 10.0!
  EXPECT_NEAR(ex.status(15.0).hold_remaining_s, 3.0, 1e-6);
}

TEST(MissionExecutor, OrbitCompletesByLapsAndByDuration)
{
  MissionExecutor ex;
  ex.setOrigin(kOrigin);
  ex.onOdometry({0.0, 0.0, 0.0}, 0.0);

  const auto plan = parseOk(R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-orbit",
    "seq": 1,
    "waypoints": [
      {"id": 1, "lat": 30.88995, "lon": 121.89280, "mode": "orbit", "orbit_radius_m": 6.0, "orbit_dir": "cw", "orbit_laps": 2}
    ]
  })");
  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);
  dispatchAndAccept(ex, NavActionKind::SendThroughPoses);
  ex.onActionFinished(ActionResult::Succeeded, 10.0);

  // Now Orbiting lap 1
  EXPECT_EQ(ex.status(10.0).state, ExecutorState::Orbiting);
  auto lap1 = ex.nextDirective();
  ASSERT_EQ(lap1.kind, NavActionKind::SendThroughPoses);
  EXPECT_EQ(lap1.poses.size(), 12U);
  ex.onActionSent();
  ex.onActionAccepted();
  ex.onActionFinished(ActionResult::Succeeded, 30.0);

  // Lap 2
  EXPECT_EQ(ex.status(30.0).state, ExecutorState::Orbiting);
  EXPECT_EQ(ex.status(30.0).orbit_lap, 1);
  dispatchAndAccept(ex, NavActionKind::SendThroughPoses);
  ex.onActionFinished(ActionResult::Succeeded, 50.0);

  // Done after 2 laps
  EXPECT_EQ(ex.status(50.0).state, ExecutorState::Succeeded);
}

TEST(MissionExecutor, RtlHomeRequiresHomeAndRtlPointNavigatesToTarget)
{
  MissionExecutor ex;
  ex.setOrigin(kOrigin);

  const auto home_plan = parseOk(R"({
    "type":"mission","version":1,"mission_id":"m-rtl-home","seq":1,
    "waypoints":[{"lat":30.88995,"lon":121.89280,"mode":"rtl_home"}]
  })");
  // Rejected before FCU reports home_position
  EXPECT_FALSE(ex.submitPlan(home_plan, 1.0).ok);

  // Set home and submit again
  EXPECT_TRUE(ex.setHomePosition(kOrigin));
  ASSERT_TRUE(ex.submitPlan(home_plan, 2.0).ok);
  dispatchAndAccept(ex, NavActionKind::SendThroughPoses);
  ex.onActionFinished(ActionResult::Succeeded, 10.0);

  EXPECT_EQ(ex.status(10.0).state, ExecutorState::Returning);
  const auto rtl = ex.nextDirective();
  ASSERT_EQ(rtl.kind, NavActionKind::SendToPose);
  EXPECT_NEAR(rtl.target_pose.east, 0.0, 1e-4);
  EXPECT_NEAR(rtl.target_pose.north, 0.0, 1e-4);
  ex.onActionSent();
  ex.onActionAccepted();
  ex.onActionFinished(ActionResult::Succeeded, 25.0);
  EXPECT_EQ(ex.status(25.0).state, ExecutorState::Succeeded);
}

TEST(MissionExecutor, BacktrackRtlReversesRecordedBreadcrumbs)
{
  MissionExecutor ex;
  ex.setOrigin(kOrigin);
  ex.setHomePosition(kOrigin);
  ex.onOdometry({0.0, 0.0, 0.0}, 0.0);

  const auto plan = parseOk(R"({
    "type":"mission","version":1,"mission_id":"m-bt","seq":1,
    "waypoints":[
      {"lat":30.89015,"lon":121.89280,"mode":"backtrack_rtl"}
    ]
  })");
  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);
  dispatchAndAccept(ex, NavActionKind::SendThroughPoses);

  // Move north in 6 m increments to record breadcrumbs
  ex.onOdometry({0.0, 6.0, kPi / 2.0}, 3.0);
  ex.onOdometry({0.0, 12.0, kPi / 2.0}, 6.0);
  ex.onOdometry({0.0, 18.0, kPi / 2.0}, 9.0);
  ex.onOdometry({0.0, 24.0, kPi / 2.0}, 12.0);
  ex.onActionFinished(ActionResult::Succeeded, 12.0);

  EXPECT_EQ(ex.status(12.0).state, ExecutorState::Returning);
  const auto d = ex.nextDirective();
  ASSERT_EQ(d.kind, NavActionKind::SendThroughPoses);
  ASSERT_GE(d.poses.size(), 3U);
  // Must step southward back toward origin (decreasing north)
  EXPECT_GT(d.poses.front().north, d.poses.back().north);
  EXPECT_NEAR(d.poses.back().north, 0.0, 1e-3);
}

TEST(MissionExecutor, PingPongPatrolAndPauseResumeAndEstop)
{
  MissionExecutor ex;
  ex.setOrigin(kOrigin);

  const auto plan = parseOk(R"({
    "type":"mission","version":1,"mission_id":"m-patrol","seq":1,
    "auto_start":false,
    "repeat_count":2,
    "loop_mode":"ping_pong",
    "waypoints":[
      {"id":1,"lat":30.88995,"lon":121.89280,"mode":"normal"},
      {"id":2,"lat":30.89005,"lon":121.89280,"mode":"normal"},
      {"id":3,"lat":30.89015,"lon":121.89280,"mode":"normal"}
    ]
  })");
  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);
  EXPECT_EQ(ex.status(1.0).state, ExecutorState::Ready);

  // Start via command
  MissionCommand start_cmd{"m-patrol", 2, CommandType::Start, std::nullopt, std::nullopt};
  ASSERT_TRUE(ex.handleCommand(start_cmd, 2.0).ok);
  auto leg1 = ex.nextDirective();
  ASSERT_EQ(leg1.kind, NavActionKind::SendThroughPoses);
  ASSERT_EQ(leg1.poses.size(), 3U);
  ex.onActionSent();
  ex.onActionAccepted();

  // Pass wp0 -> remaining=2 => subindex=1 (wp1). Pause now!
  ex.onNavFeedback(2);
  MissionCommand pause_cmd{"m-patrol", 3, CommandType::Pause, std::nullopt, std::nullopt};
  ASSERT_TRUE(ex.handleCommand(pause_cmd, 5.0).ok);
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::CancelActive);
  ex.onCancelRequested();
  ex.onActionFinished(ActionResult::Canceled, 6.0);
  EXPECT_EQ(ex.status(6.0).state, ExecutorState::Paused);
  EXPECT_TRUE(ex.status(6.0).hold_heartbeat);

  // Resume should start from wp1 (2 remaining poses: wp1, wp2)
  MissionCommand resume_cmd{"m-patrol", 4, CommandType::Resume, std::nullopt, std::nullopt};
  ASSERT_TRUE(ex.handleCommand(resume_cmd, 7.0).ok);
  auto resumed = ex.nextDirective();
  ASSERT_EQ(resumed.kind, NavActionKind::SendThroughPoses);
  ASSERT_EQ(resumed.poses.size(), 2U);
  ex.onActionSent();
  ex.onActionAccepted();
  ex.onActionFinished(ActionResult::Succeeded, 15.0);

  // Ping-pong iteration 2: reversed without re-visiting wp2 => [wp1, wp0]
  EXPECT_EQ(ex.status(15.0).loop_iteration, 2);
  auto leg2 = ex.nextDirective();
  ASSERT_EQ(leg2.kind, NavActionKind::SendThroughPoses);
  ASSERT_EQ(leg2.poses.size(), 2U);
  EXPECT_GT(leg2.poses[0].north, leg2.poses[1].north);
  ex.onActionSent();
  ex.onActionAccepted();

  // Estop cancels and locks out new missions until clear_estop
  MissionCommand estop_cmd{"", 5, CommandType::Estop, std::nullopt, std::nullopt};
  ASSERT_TRUE(ex.handleCommand(estop_cmd, 20.0).ok);
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::ClearAll);
  ex.onClearSent();
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::CancelActive);
  ex.onCancelRequested();
  ex.onActionFinished(ActionResult::Canceled, 21.0);
  EXPECT_EQ(ex.status(21.0).state, ExecutorState::Estop);

  // Rejected while estop active
  MissionPlan p2 = plan;
  p2.seq = 99;
  EXPECT_FALSE(ex.submitPlan(p2, 22.0).ok);

  MissionCommand clear_cmd{"", 6, CommandType::ClearEstop, std::nullopt, std::nullopt};
  ASSERT_TRUE(ex.handleCommand(clear_cmd, 23.0).ok);
  EXPECT_EQ(ex.status(23.0).state, ExecutorState::WaitingMission);
}

TEST(MissionExecutor, LegacyMavrosWaypointsCompatible)
{
  MissionExecutor ex;
  ex.setOrigin({30.0, 121.0});
  const std::vector<Waypoint> wps{{{30.0, 121.0}, 16}, {{30.001, 121.0}, 16}};
  EXPECT_TRUE(ex.setMavrosWaypoints(wps, 1.0));
  EXPECT_FALSE(ex.setMavrosWaypoints(wps, 2.0));  // deduplicated
  dispatchAndAccept(ex, NavActionKind::SendThroughPoses);

  // Clear via empty waypoints
  EXPECT_TRUE(ex.setMavrosWaypoints({}, 3.0));
  EXPECT_EQ(ex.status(3.0).state, ExecutorState::Cleared);
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::ClearAll);
  ex.onClearSent();
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::CancelActive);
  ex.onCancelRequested();
  ex.onActionFinished(ActionResult::Canceled, 4.0);
  EXPECT_EQ(ex.status(4.0).state, ExecutorState::Cleared);
}

TEST(MissionExecutor, StartupEmptyMavrosDoesNotCancelSubsequentMission)
{
  MissionExecutor ex;
  ex.setOrigin({30.0, 121.0});
  // Startup FCU has only home waypoint (filtered empty with skip_home=true)
  EXPECT_TRUE(ex.setMavrosWaypoints({{{30.0, 121.0}, 16}}, 0.5));
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::ClearAll);
  ex.onClearSent();
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::None);

  // Now upload real mission -> must NOT cancel upon acceptance!
  EXPECT_TRUE(ex.setMavrosWaypoints({{{30.0, 121.0}, 16}, {{30.001, 121.0}, 16}}, 1.0));
  dispatchAndAccept(ex, NavActionKind::SendThroughPoses);
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::None);
  EXPECT_EQ(ex.status(1.5).state, ExecutorState::Navigating);
}

TEST(MissionExecutor, CostmapBoundsChunksLongLegAndContinues)
{
  ExecutorConfig cfg;
  cfg.global_costmap_half_width_m = 60.0;
  cfg.global_costmap_half_height_m = 60.0;
  cfg.costmap_bounds_margin_m = 2.0;  // effective +/-58 m around boat
  MissionExecutor ex(cfg);
  ex.setOrigin(kOrigin);
  ex.onOdometry({0.0, 0.0, 0.0}, 0.0);

  // 3 waypoints heading north: ~33 m, ~55 m (inside), ~89 m (outside from y=0, inside from y=55)
  const auto plan = parseOk(R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-chunk",
    "seq": 1,
    "waypoints": [
      {"id": 1, "lat": 30.89015, "lon": 121.89280, "mode": "normal"},
      {"id": 2, "lat": 30.89035, "lon": 121.89280, "mode": "normal"},
      {"id": 3, "lat": 30.89065, "lon": 121.89280, "mode": "normal"}
    ]
  })");

  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);

  // Chunk 1 should only contain the first 2 waypoints within +/-58 m.
  auto d1 = ex.nextDirective();
  ASSERT_EQ(d1.kind, NavActionKind::SendThroughPoses);
  ASSERT_EQ(d1.poses.size(), 2U);
  ex.onActionSent();
  ex.onActionAccepted();

  // Boat reaches WP2 (~55.6 m north), chunk 1 completes -> chunk 2 dispatches WP3.
  ex.onOdometry({0.0, 55.6, kPi / 2.0}, 20.0);
  ex.onActionFinished(ActionResult::Succeeded, 20.0);
  auto d2 = ex.nextDirective();
  ASSERT_EQ(d2.kind, NavActionKind::SendThroughPoses);
  ASSERT_EQ(d2.poses.size(), 1U);
  ex.onActionSent();
  ex.onActionAccepted();
  ex.onActionFinished(ActionResult::Succeeded, 35.0);
  EXPECT_EQ(ex.status(35.0).state, ExecutorState::Succeeded);
}

TEST(MissionExecutor, CostmapBoundsFailsFastWhenFirstGoalOutsideWindow)
{
  ExecutorConfig cfg;
  cfg.global_costmap_half_width_m = 60.0;
  cfg.global_costmap_half_height_m = 60.0;
  cfg.costmap_bounds_margin_m = 2.0;
  MissionExecutor ex(cfg);
  ex.setOrigin(kOrigin);
  ex.onOdometry({0.0, 0.0, 0.0}, 0.0);

  // WP1 is ~89 m north (> 58 m limit, but inside 250 m geofence).
  const auto plan = parseOk(R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-oob",
    "seq": 1,
    "waypoints": [
      {"id": 1, "lat": 30.89065, "lon": 121.89280, "mode": "normal"}
    ]
  })");

  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);
  const auto st = ex.status(1.0);
  EXPECT_EQ(st.state, ExecutorState::Failed);
  EXPECT_NE(st.error.find("goal_outside_costmap"), std::string::npos);
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::None);
}

TEST(MissionExecutor, DirectHoldReproduces140842WithReverseWithoutTeardropLoop)
{
  ExecutorConfig cfg;
  cfg.enable_direct_hold_control = true;
  cfg.hold_reverse_enabled = true;
  MissionExecutor ex(cfg);
  ex.setOrigin(kOrigin);
  ex.onOdometry({0.0, 0.0, kPi / 2.0}, 0.0);

  // Hold at wp0 with hold_radius_m = 1.0 m and 30 s duration (reproduces 14:08:42).
  const auto plan = parseOk(R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-140842",
    "seq": 1,
    "waypoints": [
      {"id": 1, "lat": 30.88995, "lon": 121.89280, "mode": "heading_hold", "heading_deg": 0.0, "hold_s": 30.0, "hold_type": "station_keep", "hold_radius_m": 1.0},
      {"id": 2, "lat": 30.89015, "lon": 121.89280, "mode": "normal"}
    ]
  })");
  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);
  const auto leg = ex.nextDirective();
  ASSERT_EQ(leg.kind, NavActionKind::SendThroughPoses);
  const Pose anchor = leg.poses[0];
  ex.onActionSent();
  ex.onActionAccepted();

  // Arrive facing North (yaw = +pi/2), enter Holding at t = 10.0.
  ex.onOdometry({anchor.east, anchor.north, kPi / 2.0}, 10.0);
  ex.onActionFinished(ActionResult::Succeeded, 10.0);
  ASSERT_EQ(ex.status(10.0).state, ExecutorState::Holding);

  // Drift 1.1 m North so anchor is directly astern (bearing = -pi/2, alpha_rev = 0).
  ex.onOdometry({anchor.east, anchor.north + 1.1, kPi / 2.0}, 15.0);
  ex.tick(15.0);
  ASSERT_EQ(ex.status(15.0).state, ExecutorState::HoldReturning);
  EXPECT_EQ(ex.status(15.0).hold_sub_mode, HoldSubMode::ReverseApproach);
  // Must NOT send NavigateToPose teardrop loop!
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::None);

  // Direct hold outputs gentle negative linear_x and issues reverse permit.
  auto cmd = ex.computeDirectHoldCommand(15.05);
  EXPECT_TRUE(cmd.active);
  EXPECT_TRUE(cmd.publish_reverse_permit);
  EXPECT_LT(cmd.linear_x_mps, 0.0);
  EXPECT_GE(cmd.linear_x_mps, -0.20);

  // Back inside stop_r = min(0.70, 0.55 * 1.0) = 0.55 m -> returns smoothly to Holding.
  ex.onOdometry({anchor.east, anchor.north + 0.50, kPi / 2.0}, 18.0);
  cmd = ex.computeDirectHoldCommand(18.05);
  EXPECT_FALSE(cmd.active);
  EXPECT_FALSE(cmd.publish_reverse_permit);
  EXPECT_EQ(ex.status(18.05).state, ExecutorState::Holding);
}

TEST(MissionExecutor, DirectHoldDegradesOnAttitudeTripStallOdomLossAndHoldExpiry)
{
  ExecutorConfig cfg;
  cfg.enable_direct_hold_control = true;
  cfg.hold_reverse_enabled = true;
  MissionExecutor ex(cfg);
  ex.setOrigin(kOrigin);
  ex.onOdometry({0.0, 0.0, kPi / 2.0}, 0.0);

  const auto plan = parseOk(R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-hold-guard",
    "seq": 1,
    "waypoints": [
      {"id": 1, "lat": 30.88995, "lon": 121.89280, "mode": "hold", "hold_s": 25.0, "hold_type": "station_keep", "hold_radius_m": 1.0},
      {"id": 2, "lat": 30.89015, "lon": 121.89280, "mode": "normal"}
    ]
  })");
  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);
  const Pose anchor = ex.nextDirective().poses[0];
  ex.onActionSent();
  ex.onActionAccepted();
  ex.onOdometry({anchor.east, anchor.north, kPi / 2.0}, 10.0);
  ex.onActionFinished(ActionResult::Succeeded, 10.0);

  // Drift 1.8 m North -> enters ReverseApproach.
  ex.onOdometry({anchor.east, anchor.north + 1.8, kPi / 2.0}, 12.0);
  ex.tick(12.0);
  ASSERT_EQ(ex.status(12.0).hold_sub_mode, HoldSubMode::ReverseApproach);

  // Stale /odom (> 0.4 s) zeroes output and revokes permit.
  auto stale_cmd = ex.computeDirectHoldCommand(12.6);
  EXPECT_TRUE(stale_cmd.active);
  EXPECT_FALSE(stale_cmd.publish_reverse_permit);
  EXPECT_DOUBLE_EQ(stale_cmd.linear_x_mps, 0.0);

  // Refresh odom, then fcu_bridge reports bow-up trip -> enters Settling and waits for attitude_settled.
  ex.onOdometry({anchor.east, anchor.north + 1.8, kPi / 2.0}, 12.7);
  ReverseGuardFeedback trip_fb;
  trip_fb.received = true;
  trip_fb.enabled = true;
  trip_fb.permitted = false;
  trip_fb.attitude_settled = false;
  trip_fb.cooldown_remaining_s = 5.0;
  trip_fb.trip_seq = 1;
  trip_fb.blocked_reason = "reverse_attitude_limit";
  ex.onReverseGuardFeedback(trip_fb);

  auto cmd = ex.computeDirectHoldCommand(12.75);
  EXPECT_TRUE(cmd.active);
  EXPECT_FALSE(cmd.publish_reverse_permit);
  EXPECT_DOUBLE_EQ(cmd.linear_x_mps, 0.0);
  EXPECT_EQ(ex.status(12.75).hold_sub_mode, HoldSubMode::Settling);

  // After 1.3 s min settle AND attitude_settled=true -> switches to SpinToAlign(bow).
  trip_fb.attitude_settled = true;
  ex.onReverseGuardFeedback(trip_fb);
  ex.onOdometry({anchor.east, anchor.north + 1.8, kPi / 2.0}, 14.1);
  cmd = ex.computeDirectHoldCommand(14.15);
  EXPECT_EQ(ex.status(14.15).hold_sub_mode, HoldSubMode::SpinToAlign);
  EXPECT_DOUBLE_EQ(cmd.linear_x_mps, 0.0);

  // Spin aligns bow South (-pi/2) -> transitions to ForwardApproach.
  ex.onOdometry({anchor.east, anchor.north + 1.8, -kPi / 2.0}, 16.0);
  ex.computeDirectHoldCommand(16.05);
  EXPECT_EQ(ex.status(16.05).hold_sub_mode, HoldSubMode::ForwardApproach);
  cmd = ex.computeDirectHoldCommand(16.10);
  EXPECT_GT(cmd.linear_x_mps, 0.15);
  EXPECT_FALSE(cmd.publish_reverse_permit);

  // Collision STOP persisting >= 1.5 s during ForwardApproach escalates to Nav2Fallback.
  ex.onCollisionMonitorState(true, 16.2);
  ex.onOdometry({anchor.east, anchor.north + 1.8, -kPi / 2.0}, 17.8);
  cmd = ex.computeDirectHoldCommand(17.8);
  EXPECT_FALSE(cmd.active);
  EXPECT_EQ(ex.status(17.8).hold_sub_mode, HoldSubMode::Nav2Fallback);
  EXPECT_EQ(ex.nextDirective().kind, NavActionKind::SendToPose);

  // Hold countdown expires at t = 35.1 (started at 10.0 + 25.0) -> advances immediately to WP2!
  ex.tick(35.1);
  EXPECT_EQ(ex.status(35.1).state, ExecutorState::Navigating);
  EXPECT_EQ(ex.status(35.1).current_index, 1);
}

TEST(MissionExecutor, DirectHoldReverseAbortsOnHeadwindStall)
{
  ExecutorConfig cfg;
  cfg.enable_direct_hold_control = true;
  cfg.hold_reverse_enabled = true;
  MissionExecutor ex(cfg);
  ex.setOrigin(kOrigin);
  ex.onOdometry({0.0, 0.0, kPi / 2.0}, 0.0);

  const auto plan = parseOk(R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-stall",
    "seq": 1,
    "waypoints": [
      {"id": 1, "lat": 30.88995, "lon": 121.89280, "mode": "hold", "hold_s": 60.0, "hold_type": "station_keep", "hold_radius_m": 1.0}
    ]
  })");
  ASSERT_TRUE(ex.submitPlan(plan, 1.0).ok);
  const Pose anchor = ex.nextDirective().poses[0];
  ex.onActionSent();
  ex.onActionAccepted();
  ex.onOdometry({anchor.east, anchor.north, kPi / 2.0}, 10.0);
  ex.onActionFinished(ActionResult::Succeeded, 10.0);

  ex.onOdometry({anchor.east, anchor.north + 2.0, kPi / 2.0}, 12.0);
  ex.tick(12.0);
  ASSERT_EQ(ex.status(12.0).hold_sub_mode, HoldSubMode::ReverseApproach);

  // Current holds boat stationary at 1.95 m for 4.2 s -> stall watchdog aborts reverse into Settling.
  for (int i = 1; i <= 22; ++i) {
    const double t = 12.0 + 0.2 * i;
    ex.onOdometry({anchor.east, anchor.north + 1.95, kPi / 2.0}, t);
    ex.computeDirectHoldCommand(t);
  }
  EXPECT_NE(ex.status(16.4).hold_sub_mode, HoldSubMode::ReverseApproach);
}
