#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "usv_mission_adapter/mission.hpp"

namespace usv_mission_adapter
{
enum class EnvelopeType {Mission, Command, Ping};

enum class WaypointMode
{
  Normal,
  Hold,
  RtlHome,
  RtlPoint,
  HeadingHold,
  Orbit,
  BacktrackRtl,
};

enum class HoldType {StationKeep, Drift};
enum class NavProfile {Standard, Cautious};
enum class LoopMode {None, Cycle, PingPong};
enum class OnCompleteAction {Idle, Hold, RtlHome, RtlPoint, BacktrackRtl};
enum class OrbitDirection {Cw, Ccw};

enum class CommandType
{
  Start,
  Pause,
  Resume,
  Skip,
  RtlHome,
  RtlPoint,
  BacktrackRtl,
  Abort,
  Estop,
  ClearEstop,
};

const char * toString(WaypointMode mode);
const char * toString(HoldType type);
const char * toString(NavProfile profile);
const char * toString(LoopMode mode);
const char * toString(OnCompleteAction action);
const char * toString(OrbitDirection dir);
const char * toString(CommandType cmd);

double compassDegToEnuYawRad(double heading_deg);

struct ValidationConfig
{
  size_t max_payload_bytes{65536};
  size_t max_waypoints{200};
  double min_speed_mps{0.20};
  double max_override_speed_mps{2.80};
  double default_hold_radius_m{2.5};
  double min_hold_radius_m{0.5};
  double max_hold_radius_m{50.0};
  double max_hold_s{3600.0};
  double min_orbit_radius_m{4.0};
  double max_orbit_radius_m{100.0};
  double geofence_center_x{0.0};
  double geofence_center_y{0.0};
  double geofence_radius{250.0};
  int max_repeat_count{1000};
};

struct ValidationWarning
{
  int index{-1};
  std::string field;
  double requested{};
  double applied{};
  std::string reason;
};

struct ValidationError
{
  int index{-1};
  std::string field;
  std::string reason;
};

struct MissionWaypoint
{
  int64_t id{};
  GeoPoint point;
  std::optional<double> speed_mps;
  WaypointMode mode{WaypointMode::Normal};
  NavProfile nav_profile{NavProfile::Standard};
  double hold_s{0.0};
  HoldType hold_type{HoldType::StationKeep};
  double hold_radius_m{2.5};
  std::optional<double> heading_deg;
  double orbit_radius_m{0.0};
  OrbitDirection orbit_dir{OrbitDirection::Cw};
  int orbit_laps{0};
  double orbit_s{0.0};
  std::optional<GeoPoint> rtl_target;
  std::optional<double> rtl_speed_mps;
};

struct MissionPlan
{
  std::string mission_id;
  uint64_t seq{0};
  std::string source{"json"};
  bool auto_start{true};
  std::optional<double> default_speed_mps;
  HoldType default_hold_type{HoldType::StationKeep};
  double default_hold_radius_m{2.5};
  NavProfile default_nav_profile{NavProfile::Standard};
  int repeat_count{1};
  LoopMode loop_mode{LoopMode::None};
  OnCompleteAction on_complete{OnCompleteAction::Idle};
  std::optional<GeoPoint> rtl_target;
  std::vector<MissionWaypoint> waypoints;
};

struct MissionCommand
{
  std::string mission_id;
  uint64_t seq{0};
  CommandType command{CommandType::Abort};
  std::optional<GeoPoint> rtl_target;
  std::optional<double> speed_mps;
};

struct ParseResult
{
  bool ok{false};
  EnvelopeType type{EnvelopeType::Mission};
  uint64_t seq{0};
  std::string mission_id;
  std::optional<MissionPlan> plan;
  std::optional<MissionCommand> command;
  std::vector<ValidationWarning> warnings;
  std::vector<ValidationError> errors;
};

std::vector<ValidationError> validatePointGeofence(
  GeoPoint point, GeoPoint origin, const ValidationConfig & config,
  int index, const std::string & field, double extra_radius_m = 0.0);

std::vector<ValidationError> validatePlanGeofence(
  const MissionPlan & plan, GeoPoint origin, const ValidationConfig & config);

ParseResult parseMissionJson(
  const std::string & raw_json,
  const ValidationConfig & config,
  const std::optional<GeoPoint> & origin = std::nullopt);

std::string buildAckJson(
  uint64_t seq,
  const std::string & mission_id,
  bool ok,
  const std::vector<ValidationWarning> & warnings,
  const std::vector<ValidationError> & errors);

std::string buildAckJson(const ParseResult & result);
std::string buildPongJson(uint64_t seq);

MissionPlan fromMavrosWaypoints(
  const std::vector<Waypoint> & waypoints,
  bool skip_home,
  const ValidationConfig & config,
  uint64_t seq);

}  // namespace usv_mission_adapter
