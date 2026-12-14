#include "usv_mission_adapter/mission_plan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include <nlohmann/json.hpp>

namespace usv_mission_adapter
{
namespace
{
using Json = nlohmann::json;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr uint16_t kNavWaypoint = 16;
constexpr uint16_t kNavSplineWaypoint = 82;

bool isGlobalFrame(uint8_t frame)
{
  return frame == 0 || frame == 3 || frame == 5 || frame == 6 || frame == 10 || frame == 11;
}

bool readFiniteDouble(const Json & value, double & out)
{
  if (!value.is_number()) {
    return false;
  }
  out = value.get<double>();
  return std::isfinite(out);
}

bool readNonNegativeUint64(const Json & value, uint64_t & out)
{
  if (value.is_number_unsigned()) {
    out = value.get<uint64_t>();
    return true;
  }
  if (value.is_number_integer()) {
    const int64_t v = value.get<int64_t>();
    if (v >= 0) {
      out = static_cast<uint64_t>(v);
      return true;
    }
  }
  return false;
}

bool readInt(const Json & value, int & out)
{
  if (!value.is_number_integer()) {
    return false;
  }
  const int64_t v = value.get<int64_t>();
  if (v < std::numeric_limits<int>::min() || v > std::numeric_limits<int>::max()) {
    return false;
  }
  out = static_cast<int>(v);
  return true;
}

bool parseHoldType(const std::string & s, HoldType & out)
{
  if (s == "station_keep") {out = HoldType::StationKeep; return true;}
  if (s == "drift") {out = HoldType::Drift; return true;}
  return false;
}

bool parseNavProfile(const std::string & s, NavProfile & out)
{
  if (s == "standard") {out = NavProfile::Standard; return true;}
  if (s == "cautious") {out = NavProfile::Cautious; return true;}
  return false;
}

bool parseLoopMode(const std::string & s, LoopMode & out)
{
  if (s == "none") {out = LoopMode::None; return true;}
  if (s == "cycle") {out = LoopMode::Cycle; return true;}
  if (s == "ping_pong") {out = LoopMode::PingPong; return true;}
  return false;
}

bool parseOnComplete(const std::string & s, OnCompleteAction & out)
{
  if (s == "idle") {out = OnCompleteAction::Idle; return true;}
  if (s == "hold") {out = OnCompleteAction::Hold; return true;}
  if (s == "rtl_home") {out = OnCompleteAction::RtlHome; return true;}
  if (s == "rtl_point") {out = OnCompleteAction::RtlPoint; return true;}
  if (s == "backtrack_rtl") {out = OnCompleteAction::BacktrackRtl; return true;}
  return false;
}

bool parseOrbitDir(const std::string & s, OrbitDirection & out)
{
  if (s == "cw") {out = OrbitDirection::Cw; return true;}
  if (s == "ccw") {out = OrbitDirection::Ccw; return true;}
  return false;
}

bool parseWaypointMode(const std::string & s, WaypointMode & out)
{
  if (s == "normal") {out = WaypointMode::Normal; return true;}
  if (s == "hold") {out = WaypointMode::Hold; return true;}
  if (s == "rtl_home") {out = WaypointMode::RtlHome; return true;}
  if (s == "rtl_point") {out = WaypointMode::RtlPoint; return true;}
  if (s == "heading_hold") {out = WaypointMode::HeadingHold; return true;}
  if (s == "orbit") {out = WaypointMode::Orbit; return true;}
  if (s == "backtrack_rtl") {out = WaypointMode::BacktrackRtl; return true;}
  return false;
}

bool parseCommandType(const std::string & s, CommandType & out)
{
  if (s == "start") {out = CommandType::Start; return true;}
  if (s == "pause") {out = CommandType::Pause; return true;}
  if (s == "resume") {out = CommandType::Resume; return true;}
  if (s == "skip") {out = CommandType::Skip; return true;}
  if (s == "rtl_home") {out = CommandType::RtlHome; return true;}
  if (s == "rtl_point") {out = CommandType::RtlPoint; return true;}
  if (s == "backtrack_rtl") {out = CommandType::BacktrackRtl; return true;}
  if (s == "abort") {out = CommandType::Abort; return true;}
  if (s == "estop") {out = CommandType::Estop; return true;}
  if (s == "clear_estop") {out = CommandType::ClearEstop; return true;}
  return false;
}

bool parseGeoObject(
  const Json & obj,
  int index,
  const std::string & field,
  GeoPoint & out,
  std::vector<ValidationError> & errors)
{
  if (!obj.is_object()) {
    errors.push_back({index, field, "must be an object with lat and lon"});
    return false;
  }
  double lat{}, lon{};
  if (!obj.contains("lat") || !readFiniteDouble(obj.at("lat"), lat)) {
    errors.push_back({index, field + ".lat", "must be a finite number"});
    return false;
  }
  if (!obj.contains("lon") || !readFiniteDouble(obj.at("lon"), lon)) {
    errors.push_back({index, field + ".lon", "must be a finite number"});
    return false;
  }
  GeoPoint p{lat, lon};
  if (!validCoordinates(p) || (p.lat == 0.0 && p.lon == 0.0)) {
    errors.push_back({index, field, "coordinates out of WGS84 range or (0, 0)"});
    return false;
  }
  out = p;
  return true;
}

bool parseOptionalSpeed(
  const Json & parent,
  const std::string & key,
  int index,
  const ValidationConfig & config,
  std::optional<double> & out,
  std::vector<ValidationWarning> & warnings,
  std::vector<ValidationError> & errors)
{
  if (!parent.contains(key) || parent.at(key).is_null()) {
    return true;
  }
  double v{};
  if (!readFiniteDouble(parent.at(key), v) || v <= 0.0) {
    errors.push_back({index, key, "must be a positive finite number or null"});
    return false;
  }
  if (v > config.max_override_speed_mps) {
    warnings.push_back({
      index, key, v, config.max_override_speed_mps, "clamped_to_max"});
    out = config.max_override_speed_mps;
  } else if (v < config.min_speed_mps) {
    warnings.push_back({
      index, key, v, config.min_speed_mps, "clamped_to_min"});
    out = config.min_speed_mps;
  } else {
    out = v;
  }
  return true;
}

bool parseOptionalHoldRadius(
  const Json & parent,
  const std::string & key,
  int index,
  const ValidationConfig & config,
  double & out,
  std::vector<ValidationError> & errors)
{
  if (!parent.contains(key) || parent.at(key).is_null()) {
    return true;
  }
  double r{};
  if (!readFiniteDouble(parent.at(key), r) ||
    r < config.min_hold_radius_m || r > config.max_hold_radius_m)
  {
    errors.push_back({index, key, "hold radius out of allowed range"});
    return false;
  }
  out = r;
  return true;
}

}  // namespace

const char * toString(WaypointMode mode)
{
  switch (mode) {
    case WaypointMode::Normal: return "normal";
    case WaypointMode::Hold: return "hold";
    case WaypointMode::RtlHome: return "rtl_home";
    case WaypointMode::RtlPoint: return "rtl_point";
    case WaypointMode::HeadingHold: return "heading_hold";
    case WaypointMode::Orbit: return "orbit";
    case WaypointMode::BacktrackRtl: return "backtrack_rtl";
  }
  return "normal";
}

const char * toString(HoldType type)
{
  switch (type) {
    case HoldType::StationKeep: return "station_keep";
    case HoldType::Drift: return "drift";
  }
  return "station_keep";
}

const char * toString(NavProfile profile)
{
  switch (profile) {
    case NavProfile::Standard: return "standard";
    case NavProfile::Cautious: return "cautious";
  }
  return "standard";
}

const char * toString(LoopMode mode)
{
  switch (mode) {
    case LoopMode::None: return "none";
    case LoopMode::Cycle: return "cycle";
    case LoopMode::PingPong: return "ping_pong";
  }
  return "none";
}

const char * toString(OnCompleteAction action)
{
  switch (action) {
    case OnCompleteAction::Idle: return "idle";
    case OnCompleteAction::Hold: return "hold";
    case OnCompleteAction::RtlHome: return "rtl_home";
    case OnCompleteAction::RtlPoint: return "rtl_point";
    case OnCompleteAction::BacktrackRtl: return "backtrack_rtl";
  }
  return "idle";
}

const char * toString(OrbitDirection dir)
{
  switch (dir) {
    case OrbitDirection::Cw: return "cw";
    case OrbitDirection::Ccw: return "ccw";
  }
  return "cw";
}

const char * toString(CommandType cmd)
{
  switch (cmd) {
    case CommandType::Start: return "start";
    case CommandType::Pause: return "pause";
    case CommandType::Resume: return "resume";
    case CommandType::Skip: return "skip";
    case CommandType::RtlHome: return "rtl_home";
    case CommandType::RtlPoint: return "rtl_point";
    case CommandType::BacktrackRtl: return "backtrack_rtl";
    case CommandType::Abort: return "abort";
    case CommandType::Estop: return "estop";
    case CommandType::ClearEstop: return "clear_estop";
  }
  return "abort";
}

double compassDegToEnuYawRad(double heading_deg)
{
  return std::remainder((90.0 - heading_deg) * kDegToRad, 2.0 * kPi);
}

std::vector<ValidationError> validatePointGeofence(
  GeoPoint point, GeoPoint origin, const ValidationConfig & config,
  int index, const std::string & field, double extra_radius_m)
{
  std::vector<ValidationError> errors;
  if (!std::isfinite(config.geofence_radius) || config.geofence_radius <= 0.0) {
    return errors;
  }
  const Pose local = project(origin, point);
  const double distance = std::hypot(
    local.east - config.geofence_center_x,
    local.north - config.geofence_center_y) + std::max(0.0, extra_radius_m);
  if (distance > config.geofence_radius) {
    std::ostringstream oss;
    oss << "exceeds geofence radius (" << distance << " m > " << config.geofence_radius << " m)";
    errors.push_back({index, field, oss.str()});
  }
  return errors;
}

std::vector<ValidationError> validatePlanGeofence(
  const MissionPlan & plan, GeoPoint origin, const ValidationConfig & config)
{
  std::vector<ValidationError> errors;
  if (plan.rtl_target) {
    auto rtl_errs = validatePointGeofence(*plan.rtl_target, origin, config, -1, "rtl_target");
    errors.insert(errors.end(), rtl_errs.begin(), rtl_errs.end());
  }
  for (size_t i = 0; i < plan.waypoints.size(); ++i) {
    const auto & wp = plan.waypoints[i];
    const double extra = wp.mode == WaypointMode::Orbit ? wp.orbit_radius_m : 0.0;
    auto wp_errs = validatePointGeofence(
      wp.point, origin, config, static_cast<int>(i),
      wp.mode == WaypointMode::Orbit ? "orbit_radius_m" : "point", extra);
    errors.insert(errors.end(), wp_errs.begin(), wp_errs.end());
    if (wp.rtl_target) {
      auto rt_errs = validatePointGeofence(
        *wp.rtl_target, origin, config, static_cast<int>(i), "rtl_target");
      errors.insert(errors.end(), rt_errs.begin(), rt_errs.end());
    }
  }
  return errors;
}

ParseResult parseMissionJson(
  const std::string & raw_json,
  const ValidationConfig & config,
  const std::optional<GeoPoint> & origin)
{
  ParseResult result;
  if (raw_json.size() > config.max_payload_bytes) {
    result.errors.push_back({-1, "payload", "exceeds max_payload_bytes"});
    return result;
  }

  Json root = Json::parse(raw_json, nullptr, false);
  if (root.is_discarded() || !root.is_object()) {
    result.errors.push_back({-1, "payload", "invalid JSON object"});
    return result;
  }

  if (root.contains("seq")) {
    uint64_t seq{};
    if (!readNonNegativeUint64(root.at("seq"), seq)) {
      result.errors.push_back({-1, "seq", "must be a non-negative integer"});
    } else {
      result.seq = seq;
    }
  }
  if (root.contains("mission_id") && root.at("mission_id").is_string()) {
    result.mission_id = root.at("mission_id").get<std::string>();
  }

  int version{};
  if (!root.contains("version") || !readInt(root.at("version"), version) || version != 1) {
    result.errors.push_back({-1, "version", "must be integer 1"});
    return result;
  }

  if (!root.contains("type") || !root.at("type").is_string()) {
    result.errors.push_back({-1, "type", "must be mission, command, or ping"});
    return result;
  }
  const std::string type_str = root.at("type").get<std::string>();

  if (type_str == "ping") {
    result.type = EnvelopeType::Ping;
    result.ok = result.errors.empty();
    return result;
  }

  if (!root.contains("seq")) {
    result.errors.push_back({-1, "seq", "is required"});
  }

  if (type_str == "command") {
    result.type = EnvelopeType::Command;
    MissionCommand cmd;
    cmd.seq = result.seq;
    cmd.mission_id = result.mission_id;

    if (!root.contains("command") || !root.at("command").is_string() ||
      !parseCommandType(root.at("command").get<std::string>(), cmd.command))
    {
      result.errors.push_back({-1, "command", "unknown or missing command"});
      return result;
    }

    parseOptionalSpeed(
      root, "speed_mps", -1, config, cmd.speed_mps, result.warnings, result.errors);

    if (root.contains("rtl_target") && !root.at("rtl_target").is_null()) {
      GeoPoint target;
      if (parseGeoObject(root.at("rtl_target"), -1, "rtl_target", target, result.errors)) {
        cmd.rtl_target = target;
      }
    }
    if (cmd.command == CommandType::RtlPoint && !cmd.rtl_target) {
      result.errors.push_back({-1, "rtl_target", "required for rtl_point command"});
    }
    if (origin && cmd.rtl_target) {
      auto geo_errs = validatePointGeofence(
        *cmd.rtl_target, *origin, config, -1, "rtl_target");
      result.errors.insert(result.errors.end(), geo_errs.begin(), geo_errs.end());
    }

    if (result.errors.empty()) {
      result.command = cmd;
      result.ok = true;
    }
    return result;
  }

  if (type_str != "mission") {
    result.errors.push_back({-1, "type", "unsupported message type"});
    return result;
  }

  result.type = EnvelopeType::Mission;
  MissionPlan plan;
  plan.seq = result.seq;
  plan.source = "json";
  plan.default_hold_radius_m = config.default_hold_radius_m;

  if (!root.contains("mission_id") || !root.at("mission_id").is_string() ||
    result.mission_id.empty() || result.mission_id.size() > 64)
  {
    result.errors.push_back({-1, "mission_id", "must be a non-empty string (<= 64 chars)"});
  } else {
    plan.mission_id = result.mission_id;
  }

  if (root.contains("auto_start")) {
    if (!root.at("auto_start").is_boolean()) {
      result.errors.push_back({-1, "auto_start", "must be boolean"});
    } else {
      plan.auto_start = root.at("auto_start").get<bool>();
    }
  }

  parseOptionalSpeed(
    root, "default_speed_mps", -1, config, plan.default_speed_mps,
    result.warnings, result.errors);

  if (root.contains("default_hold_type") && !root.at("default_hold_type").is_null()) {
    if (!root.at("default_hold_type").is_string() ||
      !parseHoldType(root.at("default_hold_type").get<std::string>(), plan.default_hold_type))
    {
      result.errors.push_back({-1, "default_hold_type", "must be station_keep or drift"});
    }
  }

  parseOptionalHoldRadius(
    root, "default_hold_radius_m", -1, config, plan.default_hold_radius_m, result.errors);

  if (root.contains("default_nav_profile") && !root.at("default_nav_profile").is_null()) {
    if (!root.at("default_nav_profile").is_string() ||
      !parseNavProfile(root.at("default_nav_profile").get<std::string>(), plan.default_nav_profile))
    {
      result.errors.push_back({-1, "default_nav_profile", "must be standard or cautious"});
    }
  }

  if (root.contains("repeat_count") && !root.at("repeat_count").is_null()) {
    int repeat{};
    if (!readInt(root.at("repeat_count"), repeat) || repeat < 0 || repeat > config.max_repeat_count) {
      result.errors.push_back({-1, "repeat_count", "must be integer in [0, max_repeat_count]"});
    } else {
      plan.repeat_count = repeat;
    }
  }

  bool loop_mode_explicit = false;
  if (root.contains("loop_mode") && !root.at("loop_mode").is_null()) {
    loop_mode_explicit = true;
    if (!root.at("loop_mode").is_string() ||
      !parseLoopMode(root.at("loop_mode").get<std::string>(), plan.loop_mode))
    {
      result.errors.push_back({-1, "loop_mode", "must be none, cycle, or ping_pong"});
    }
  }
  if (plan.repeat_count != 1) {
    if (!loop_mode_explicit) {
      plan.loop_mode = LoopMode::Cycle;
    } else if (plan.loop_mode == LoopMode::None) {
      result.errors.push_back({-1, "loop_mode", "cannot be none when repeat_count != 1"});
    }
  }

  if (root.contains("on_complete") && !root.at("on_complete").is_null()) {
    if (!root.at("on_complete").is_string() ||
      !parseOnComplete(root.at("on_complete").get<std::string>(), plan.on_complete))
    {
      result.errors.push_back({
        -1, "on_complete", "must be idle, hold, rtl_home, rtl_point, or backtrack_rtl"});
    }
  }

  if (root.contains("rtl_target") && !root.at("rtl_target").is_null()) {
    GeoPoint target;
    if (parseGeoObject(root.at("rtl_target"), -1, "rtl_target", target, result.errors)) {
      plan.rtl_target = target;
    }
  }
  if (plan.on_complete == OnCompleteAction::RtlPoint && !plan.rtl_target) {
    result.errors.push_back({-1, "rtl_target", "required when on_complete is rtl_point"});
  }

  if (!root.contains("waypoints") || !root.at("waypoints").is_array()) {
    result.errors.push_back({-1, "waypoints", "must be a non-empty array"});
    return result;
  }
  const auto & wps = root.at("waypoints");
  if (wps.empty()) {
    result.errors.push_back({-1, "waypoints", "must not be empty; use abort command to clear"});
    return result;
  }
  if (wps.size() > config.max_waypoints) {
    result.errors.push_back({-1, "waypoints", "exceeds max_waypoints"});
    return result;
  }

  plan.waypoints.reserve(wps.size());
  for (size_t i = 0; i < wps.size(); ++i) {
    const int idx = static_cast<int>(i);
    const auto & item = wps[i];
    if (!item.is_object()) {
      result.errors.push_back({idx, "waypoint", "must be an object"});
      continue;
    }

    MissionWaypoint wp;
    wp.id = static_cast<int64_t>(i + 1);
    wp.speed_mps = plan.default_speed_mps;
    wp.nav_profile = plan.default_nav_profile;
    wp.hold_type = plan.default_hold_type;
    wp.hold_radius_m = plan.default_hold_radius_m;

    if (item.contains("id") && !item.at("id").is_null()) {
      if (!item.at("id").is_number_integer()) {
        result.errors.push_back({idx, "id", "must be integer"});
      } else {
        wp.id = item.at("id").get<int64_t>();
      }
    }

    double lat{}, lon{};
    bool coords_ok = true;
    if (!item.contains("lat") || !readFiniteDouble(item.at("lat"), lat)) {
      result.errors.push_back({idx, "lat", "must be a finite number"});
      coords_ok = false;
    }
    if (!item.contains("lon") || !readFiniteDouble(item.at("lon"), lon)) {
      result.errors.push_back({idx, "lon", "must be a finite number"});
      coords_ok = false;
    }
    if (coords_ok) {
      wp.point = {lat, lon};
      if (!validCoordinates(wp.point) || (wp.point.lat == 0.0 && wp.point.lon == 0.0)) {
        result.errors.push_back({idx, "point", "coordinates out of WGS84 range or (0, 0)"});
      }
    }

    parseOptionalSpeed(
      item, "speed_mps", idx, config, wp.speed_mps, result.warnings, result.errors);

    if (item.contains("nav_profile") && !item.at("nav_profile").is_null()) {
      if (!item.at("nav_profile").is_string() ||
        !parseNavProfile(item.at("nav_profile").get<std::string>(), wp.nav_profile))
      {
        result.errors.push_back({idx, "nav_profile", "must be standard or cautious"});
      }
    }

    bool mode_explicit = false;
    if (item.contains("mode") && !item.at("mode").is_null()) {
      mode_explicit = true;
      if (!item.at("mode").is_string() ||
        !parseWaypointMode(item.at("mode").get<std::string>(), wp.mode))
      {
        result.errors.push_back({idx, "mode", "unsupported waypoint mode"});
      }
    }

    if (item.contains("hold_s") && !item.at("hold_s").is_null()) {
      double hold_s{};
      if (!readFiniteDouble(item.at("hold_s"), hold_s) || hold_s < 0.0 || hold_s > config.max_hold_s) {
        result.errors.push_back({idx, "hold_s", "must be in [0, max_hold_s]"});
      } else {
        wp.hold_s = hold_s;
      }
    }

    if (!mode_explicit && wp.hold_s > 0.0) {
      wp.mode = WaypointMode::Hold;
    } else if (wp.mode == WaypointMode::Normal && wp.hold_s > 0.0) {
      result.errors.push_back({idx, "hold_s", "must be 0 in normal mode"});
    }

    if (item.contains("hold_type") && !item.at("hold_type").is_null()) {
      if (!item.at("hold_type").is_string() ||
        !parseHoldType(item.at("hold_type").get<std::string>(), wp.hold_type))
      {
        result.errors.push_back({idx, "hold_type", "must be station_keep or drift"});
      }
    }

    parseOptionalHoldRadius(item, "hold_radius_m", idx, config, wp.hold_radius_m, result.errors);

    if (item.contains("heading_deg") && !item.at("heading_deg").is_null()) {
      double heading{};
      if (!readFiniteDouble(item.at("heading_deg"), heading)) {
        result.errors.push_back({idx, "heading_deg", "must be a finite number"});
      } else {
        double norm = std::fmod(heading, 360.0);
        if (norm < 0.0) {norm += 360.0;}
        wp.heading_deg = norm;
      }
    }
    if (wp.mode == WaypointMode::HeadingHold && !wp.heading_deg) {
      result.errors.push_back({idx, "heading_deg", "required for heading_hold mode"});
    }

    if (item.contains("orbit_radius_m") && !item.at("orbit_radius_m").is_null()) {
      double radius{};
      if (!readFiniteDouble(item.at("orbit_radius_m"), radius) ||
        radius < config.min_orbit_radius_m || radius > config.max_orbit_radius_m)
      {
        result.errors.push_back({idx, "orbit_radius_m", "out of allowed orbit radius range"});
      } else {
        wp.orbit_radius_m = radius;
      }
    }
    if (wp.mode == WaypointMode::Orbit && wp.orbit_radius_m <= 0.0) {
      result.errors.push_back({idx, "orbit_radius_m", "required for orbit mode"});
    }
    if (item.contains("orbit_dir") && !item.at("orbit_dir").is_null()) {
      if (!item.at("orbit_dir").is_string() ||
        !parseOrbitDir(item.at("orbit_dir").get<std::string>(), wp.orbit_dir))
      {
        result.errors.push_back({idx, "orbit_dir", "must be cw or ccw"});
      }
    }
    if (item.contains("orbit_laps") && !item.at("orbit_laps").is_null()) {
      int laps{};
      if (!readInt(item.at("orbit_laps"), laps) || laps < 0 || laps > config.max_repeat_count) {
        result.errors.push_back({idx, "orbit_laps", "must be integer in [0, max_repeat_count]"});
      } else {
        wp.orbit_laps = laps;
      }
    }
    if (item.contains("orbit_s") && !item.at("orbit_s").is_null()) {
      double orbit_s{};
      if (!readFiniteDouble(item.at("orbit_s"), orbit_s) ||
        orbit_s < 0.0 || orbit_s > config.max_hold_s)
      {
        result.errors.push_back({idx, "orbit_s", "must be in [0, max_hold_s]"});
      } else {
        wp.orbit_s = orbit_s;
      }
    }

    if (item.contains("rtl_target") && !item.at("rtl_target").is_null()) {
      GeoPoint target;
      if (parseGeoObject(item.at("rtl_target"), idx, "rtl_target", target, result.errors)) {
        wp.rtl_target = target;
      }
    }
    if (wp.mode == WaypointMode::RtlPoint) {
      if (!wp.rtl_target) {
        wp.rtl_target = plan.rtl_target;
      }
      if (!wp.rtl_target) {
        result.errors.push_back({idx, "rtl_target", "required for rtl_point mode"});
      }
    }

    wp.rtl_speed_mps = wp.speed_mps;
    parseOptionalSpeed(
      item, "rtl_speed_mps", idx, config, wp.rtl_speed_mps, result.warnings, result.errors);

    plan.waypoints.push_back(wp);
  }

  if (result.errors.empty() && origin) {
    auto geo_errs = validatePlanGeofence(plan, *origin, config);
    result.errors.insert(result.errors.end(), geo_errs.begin(), geo_errs.end());
  }

  if (result.errors.empty()) {
    result.plan = std::move(plan);
    result.ok = true;
  }
  return result;
}

std::string buildAckJson(
  uint64_t seq,
  const std::string & mission_id,
  bool ok,
  const std::vector<ValidationWarning> & warnings,
  const std::vector<ValidationError> & errors)
{
  Json doc;
  doc["type"] = "ack";
  doc["version"] = 1;
  doc["seq"] = seq;
  doc["mission_id"] = mission_id;
  if (!ok) {
    doc["result"] = "rejected";
  } else if (!warnings.empty()) {
    doc["result"] = "accepted_with_warnings";
  } else {
    doc["result"] = "accepted";
  }

  Json warn_arr = Json::array();
  for (const auto & w : warnings) {
    warn_arr.push_back({
      {"index", w.index},
      {"field", w.field},
      {"requested", w.requested},
      {"applied", w.applied},
      {"reason", w.reason},
    });
  }
  doc["warnings"] = std::move(warn_arr);

  Json err_arr = Json::array();
  for (const auto & e : errors) {
    err_arr.push_back({
      {"index", e.index},
      {"field", e.field},
      {"reason", e.reason},
    });
  }
  doc["errors"] = std::move(err_arr);
  return doc.dump();
}

std::string buildAckJson(const ParseResult & result)
{
  return buildAckJson(
    result.seq, result.mission_id, result.ok, result.warnings, result.errors);
}

std::string buildPongJson(uint64_t seq)
{
  Json doc;
  doc["type"] = "pong";
  doc["version"] = 1;
  doc["seq"] = seq;
  return doc.dump();
}

MissionPlan fromMavrosWaypoints(
  const std::vector<Waypoint> & waypoints,
  bool skip_home,
  const ValidationConfig & config,
  uint64_t seq)
{
  MissionPlan plan;
  plan.mission_id = "mavros-" + std::to_string(seq);
  plan.seq = seq;
  plan.source = "mavros";
  plan.auto_start = true;
  plan.default_hold_radius_m = config.default_hold_radius_m;

  int64_t id = 1;
  for (size_t i = skip_home ? 1 : 0; i < waypoints.size(); ++i) {
    const auto & wp = waypoints[i];
    if ((wp.command == kNavWaypoint || wp.command == kNavSplineWaypoint) &&
      isGlobalFrame(wp.frame) && validCoordinates(wp.point) &&
      (wp.point.lat != 0.0 || wp.point.lon != 0.0))
    {
      MissionWaypoint mwp;
      mwp.id = id++;
      mwp.point = wp.point;
      mwp.mode = WaypointMode::Normal;
      mwp.hold_radius_m = config.default_hold_radius_m;
      plan.waypoints.push_back(mwp);
    }
  }
  return plan;
}

}  // namespace usv_mission_adapter
