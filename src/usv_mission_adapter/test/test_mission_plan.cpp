#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "gtest/gtest.h"
#include "usv_mission_adapter/mission_executor.hpp"
#include "usv_mission_adapter/mission_plan.hpp"

using namespace usv_mission_adapter;

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

TEST(MissionPlan, CompassDegToEnuYawConversion)
{
  EXPECT_NEAR(compassDegToEnuYawRad(0.0), kPi / 2.0, 1e-12);
  EXPECT_NEAR(compassDegToEnuYawRad(90.0), 0.0, 1e-12);
  EXPECT_NEAR(compassDegToEnuYawRad(180.0), -kPi / 2.0, 1e-12);
  EXPECT_NEAR(std::abs(compassDegToEnuYawRad(270.0)), kPi, 1e-12);
  EXPECT_NEAR(compassDegToEnuYawRad(450.0), 0.0, 1e-12);
}

TEST(MissionPlan, ParsesAllModesAndSpeedOverrideAboveDefault)
{
  ValidationConfig cfg;
  GeoPoint origin{30.88985, 121.89280};
  const std::string raw = R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-full-01",
    "seq": 7,
    "auto_start": false,
    "default_speed_mps": null,
    "default_hold_type": "station_keep",
    "default_hold_radius_m": 2.5,
    "default_nav_profile": "standard",
    "repeat_count": 2,
    "loop_mode": "ping_pong",
    "on_complete": "rtl_point",
    "rtl_target": {"lat": 30.88990, "lon": 121.89285},
    "waypoints": [
      {"id": 10, "lat": 30.89000, "lon": 121.89290, "mode": "normal"},
      {"id": 11, "lat": 30.89010, "lon": 121.89300, "speed_mps": 1.6, "mode": "normal", "nav_profile": "standard"},
      {"id": 12, "lat": 30.89020, "lon": 121.89310, "speed_mps": 0.5, "mode": "hold", "hold_s": 20.0, "hold_type": "drift", "nav_profile": "cautious"},
      {"id": 13, "lat": 30.89025, "lon": 121.89315, "mode": "heading_hold", "heading_deg": 180.0, "hold_s": 10.0},
      {"id": 14, "lat": 30.89030, "lon": 121.89320, "mode": "orbit", "orbit_radius_m": 6.0, "orbit_dir": "ccw", "orbit_laps": 3},
      {"id": 15, "lat": 30.89035, "lon": 121.89325, "mode": "rtl_home"},
      {"id": 16, "lat": 30.89040, "lon": 121.89330, "mode": "rtl_point"},
      {"id": 17, "lat": 30.89045, "lon": 121.89335, "mode": "backtrack_rtl"}
    ]
  })";

  const auto res = parseMissionJson(raw, cfg, origin);
  ASSERT_TRUE(res.ok);
  EXPECT_TRUE(res.warnings.empty());
  EXPECT_TRUE(res.errors.empty());
  ASSERT_TRUE(res.plan.has_value());

  const auto & p = *res.plan;
  EXPECT_EQ(p.mission_id, "m-full-01");
  EXPECT_EQ(p.seq, 7U);
  EXPECT_FALSE(p.auto_start);
  EXPECT_FALSE(p.default_speed_mps.has_value());
  EXPECT_EQ(p.repeat_count, 2);
  EXPECT_EQ(p.loop_mode, LoopMode::PingPong);
  EXPECT_EQ(p.on_complete, OnCompleteAction::RtlPoint);
  ASSERT_EQ(p.waypoints.size(), 8U);

  // Waypoint 0: omitted speed_mps => nullopt (use system default)
  EXPECT_FALSE(p.waypoints[0].speed_mps.has_value());
  EXPECT_EQ(p.waypoints[0].mode, WaypointMode::Normal);

  // Waypoint 1: explicit 1.6 m/s > 0.8 m/s allowed without clamping warning
  ASSERT_TRUE(p.waypoints[1].speed_mps.has_value());
  EXPECT_DOUBLE_EQ(*p.waypoints[1].speed_mps, 1.6);

  // Waypoint 2: hold + cautious + drift
  EXPECT_EQ(p.waypoints[2].mode, WaypointMode::Hold);
  EXPECT_EQ(p.waypoints[2].hold_type, HoldType::Drift);
  EXPECT_EQ(p.waypoints[2].nav_profile, NavProfile::Cautious);
  EXPECT_DOUBLE_EQ(p.waypoints[2].hold_s, 20.0);

  // Waypoint 3: heading_hold
  EXPECT_EQ(p.waypoints[3].mode, WaypointMode::HeadingHold);
  ASSERT_TRUE(p.waypoints[3].heading_deg.has_value());
  EXPECT_DOUBLE_EQ(*p.waypoints[3].heading_deg, 180.0);

  // Waypoint 4: orbit
  EXPECT_EQ(p.waypoints[4].mode, WaypointMode::Orbit);
  EXPECT_DOUBLE_EQ(p.waypoints[4].orbit_radius_m, 6.0);
  EXPECT_EQ(p.waypoints[4].orbit_dir, OrbitDirection::Ccw);
  EXPECT_EQ(p.waypoints[4].orbit_laps, 3);

  // Waypoint 5..7: RTL variants; wp 6 inherits top-level rtl_target
  EXPECT_EQ(p.waypoints[5].mode, WaypointMode::RtlHome);
  EXPECT_EQ(p.waypoints[6].mode, WaypointMode::RtlPoint);
  ASSERT_TRUE(p.waypoints[6].rtl_target.has_value());
  EXPECT_DOUBLE_EQ(p.waypoints[6].rtl_target->lat, 30.88990);
  EXPECT_EQ(p.waypoints[7].mode, WaypointMode::BacktrackRtl);

  const auto ack = nlohmann::json::parse(buildAckJson(res));
  EXPECT_EQ(ack["result"], "accepted");
  EXPECT_EQ(ack["seq"], 7);
}

TEST(MissionPlan, ClampsSpeedAboveHardCeilingAndBelowMinWithWarnings)
{
  ValidationConfig cfg;
  cfg.min_speed_mps = 0.20;
  cfg.max_override_speed_mps = 2.80;
  GeoPoint origin{30.88985, 121.89280};

  const std::string raw = R"({
    "type": "mission",
    "version": 1,
    "mission_id": "m-clamp",
    "seq": 2,
    "waypoints": [
      {"lat": 30.89000, "lon": 121.89290, "speed_mps": 4.5},
      {"lat": 30.89010, "lon": 121.89300, "speed_mps": 0.05, "hold_s": 5.0}
    ]
  })";

  const auto res = parseMissionJson(raw, cfg, origin);
  ASSERT_TRUE(res.ok);
  ASSERT_EQ(res.warnings.size(), 2U);
  EXPECT_EQ(res.warnings[0].reason, "clamped_to_max");
  EXPECT_DOUBLE_EQ(res.warnings[0].applied, 2.80);
  EXPECT_EQ(res.warnings[1].reason, "clamped_to_min");
  EXPECT_DOUBLE_EQ(res.warnings[1].applied, 0.20);
  // Omitted mode with hold_s > 0 promotes to Hold
  EXPECT_EQ(res.plan->waypoints[1].mode, WaypointMode::Hold);

  const auto ack = nlohmann::json::parse(buildAckJson(res));
  EXPECT_EQ(ack["result"], "accepted_with_warnings");
  ASSERT_EQ(ack["warnings"].size(), 2U);
}

TEST(MissionPlan, RejectsInvalidSpeedModesAndGeofenceViolations)
{
  ValidationConfig cfg;
  cfg.geofence_radius = 50.0;
  GeoPoint origin{30.88985, 121.89280};

  // Negative speed
  auto res = parseMissionJson(R"({
    "type":"mission","version":1,"mission_id":"bad1","seq":1,
    "waypoints":[{"lat":30.8900,"lon":121.8929,"speed_mps":-0.5}]
  })", cfg, origin);
  EXPECT_FALSE(res.ok);

  // Missing heading_deg in heading_hold
  res = parseMissionJson(R"({
    "type":"mission","version":1,"mission_id":"bad2","seq":2,
    "waypoints":[{"lat":30.8900,"lon":121.8929,"mode":"heading_hold"}]
  })", cfg, origin);
  EXPECT_FALSE(res.ok);

  // Missing rtl_target in rtl_point
  res = parseMissionJson(R"({
    "type":"mission","version":1,"mission_id":"bad3","seq":3,
    "waypoints":[{"lat":30.8900,"lon":121.8929,"mode":"rtl_point"}]
  })", cfg, origin);
  EXPECT_FALSE(res.ok);

  // Orbit radius below min_orbit_radius_m
  res = parseMissionJson(R"({
    "type":"mission","version":1,"mission_id":"bad4","seq":4,
    "waypoints":[{"lat":30.8900,"lon":121.8929,"mode":"orbit","orbit_radius_m":2.0}]
  })", cfg, origin);
  EXPECT_FALSE(res.ok);

  // Point outside 50 m geofence (~111 m North)
  res = parseMissionJson(R"({
    "type":"mission","version":1,"mission_id":"bad5","seq":5,
    "waypoints":[{"lat":30.89085,"lon":121.89280}]
  })", cfg, origin);
  EXPECT_FALSE(res.ok);

  // Orbit center inside 50 m (45 m North) but +10 m radius exceeds 50 m geofence
  res = parseMissionJson(R"({
    "type":"mission","version":1,"mission_id":"bad6","seq":6,
    "waypoints":[{"lat":30.89025,"lon":121.89280,"mode":"orbit","orbit_radius_m":10.0}]
  })", cfg, origin);
  EXPECT_FALSE(res.ok);

  // Explicit hold_s > 0 with mode=normal
  res = parseMissionJson(R"({
    "type":"mission","version":1,"mission_id":"bad7","seq":7,
    "waypoints":[{"lat":30.8900,"lon":121.8929,"mode":"normal","hold_s":5}]
  })", cfg, origin);
  EXPECT_FALSE(res.ok);

  // Wrong version
  res = parseMissionJson(R"({"type":"mission","version":2,"mission_id":"x","seq":1,"waypoints":[]})", cfg);
  EXPECT_FALSE(res.ok);

  // Empty waypoints
  res = parseMissionJson(R"({"type":"mission","version":1,"mission_id":"x","seq":1,"waypoints":[]})", cfg);
  EXPECT_FALSE(res.ok);
}

TEST(MissionPlan, ParsesCommandsAndPing)
{
  ValidationConfig cfg;
  GeoPoint origin{30.88985, 121.89280};

  auto ping = parseMissionJson(R"({"type":"ping","version":1,"seq":42})", cfg);
  ASSERT_TRUE(ping.ok);
  EXPECT_EQ(ping.type, EnvelopeType::Ping);
  const auto pong = nlohmann::json::parse(buildPongJson(ping.seq));
  EXPECT_EQ(pong["type"], "pong");
  EXPECT_EQ(pong["seq"], 42);

  auto cmd = parseMissionJson(R"({
    "type":"command","version":1,"seq":43,"mission_id":"m1",
    "command":"rtl_point","rtl_target":{"lat":30.8899,"lon":121.89285},"speed_mps":1.4
  })", cfg, origin);
  ASSERT_TRUE(cmd.ok);
  EXPECT_EQ(cmd.type, EnvelopeType::Command);
  ASSERT_TRUE(cmd.command.has_value());
  EXPECT_EQ(cmd.command->command, CommandType::RtlPoint);
  ASSERT_TRUE(cmd.command->speed_mps.has_value());
  EXPECT_DOUBLE_EQ(*cmd.command->speed_mps, 1.4);

  auto bad_rtl = parseMissionJson(R"({
    "type":"command","version":1,"seq":44,"command":"rtl_point"
  })", cfg, origin);
  EXPECT_FALSE(bad_rtl.ok);
}

TEST(MissionPlan, LakeTrialMissionsParseValidateAndOrient)
{
  const std::filesystem::path dir{LAKE_MISSIONS_DIR};
  const std::vector<std::string> files = {
    "B1_fwd.json", "B1_rev.json", "B2_fwd.json", "B2_rev.json",
    "B3_fwd.json", "B3_rev.json", "B4.json", "B5.json", "B6.json",
    "B7.json", "B8.json", "S1.json", "S2.json", "S3.json", "S4.json",
  };
  const std::vector<GeoPoint> homes = {
    {30.88765170565003, 121.89441797878798},
    {30.888118829597772, 121.89523446596007},
  };

  ValidationConfig cfg;
  cfg.geofence_radius = 250.0;

  for (const auto & name : files) {
    const auto path = dir / name;
    ASSERT_TRUE(std::filesystem::exists(path)) << path;
    std::ifstream stream(path, std::ios::binary);
    ASSERT_TRUE(stream.is_open()) << path;
    const std::string raw(
      (std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());

    const auto res = parseMissionJson(raw, cfg);
    ASSERT_TRUE(res.ok) << name;
    EXPECT_TRUE(res.errors.empty()) << name;
    EXPECT_TRUE(res.warnings.empty()) << name;
    ASSERT_TRUE(res.plan.has_value()) << name;
    const auto & plan = *res.plan;

    for (const auto & home : homes) {
      const auto errs = validatePlanGeofence(plan, home, cfg);
      EXPECT_TRUE(errs.empty()) << name;
    }

    MissionExecutor executor;
    executor.setOrigin(homes[0], 0.0);
    const auto submitted = executor.submitPlan(plan, 0.0);
    ASSERT_TRUE(submitted.ok) << name;
    EXPECT_TRUE(submitted.errors.empty()) << name;

    MissionCommand start;
    start.command = CommandType::Start;
    const auto started = executor.handleCommand(start, 0.0);
    ASSERT_TRUE(started.ok) << name;

    const auto directive = executor.nextDirective();
    ASSERT_EQ(directive.poses.size(), plan.waypoints.size()) << name;
    EXPECT_EQ(executor.publishedPath().size(), plan.waypoints.size()) << name;
    for (size_t i = 0; i < plan.waypoints.size(); ++i) {
      ASSERT_TRUE(plan.waypoints[i].heading_deg.has_value()) << name << " wp " << i;
      EXPECT_NEAR(
        directive.poses[i].yaw,
        compassDegToEnuYawRad(*plan.waypoints[i].heading_deg),
        1e-6) << name << " wp " << i;
      EXPECT_NEAR(
        executor.publishedPath()[i].yaw,
        compassDegToEnuYawRad(*plan.waypoints[i].heading_deg),
        1e-6) << name << " wp " << i;
    }
  }
}
