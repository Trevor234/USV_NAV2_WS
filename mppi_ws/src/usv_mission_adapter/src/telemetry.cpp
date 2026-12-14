#include "usv_mission_adapter/telemetry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <nlohmann/json.hpp>

namespace usv_mission_adapter
{
namespace
{
using Json = nlohmann::json;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kMinCourseSpeedMps = 0.05;
constexpr double kInvalidBatteryPlaceholderV = 65.535;
constexpr uint16_t kUint16Max = 65535U;

Json jsonOrNull(double value)
{
  if (std::isfinite(value)) {
    return Json(value);
  }
  return Json(nullptr);
}

Json jsonOrNull(const std::optional<double> & value)
{
  if (value && std::isfinite(*value)) {
    return Json(*value);
  }
  return Json(nullptr);
}

std::string sanitizeControlChars(std::string text)
{
  text.erase(
    std::remove_if(text.begin(), text.end(), [](unsigned char c) {return c < 32U;}),
    text.end());
  return text;
}

double nonNegativeAge(double now_s, double sample_time_s)
{
  const double age = now_s - sample_time_s;
  return std::isfinite(age) ? std::max(0.0, age) : 0.0;
}

}  // namespace

double enuYawRadToCompassDeg(double yaw_rad)
{
  if (!std::isfinite(yaw_rad)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double deg = std::fmod(90.0 - yaw_rad * kRadToDeg, 360.0);
  if (deg < 0.0) {
    deg += 360.0;
  }
  if (deg >= 360.0) {
    deg = 0.0;
  }
  return deg;
}

std::optional<GeoPoint> unproject(GeoPoint origin, double east_m, double north_m)
{
  if (!validCoordinates(origin) || !std::isfinite(east_m) || !std::isfinite(north_m)) {
    return std::nullopt;
  }
  const double lat = origin.lat + (north_m / earth_radius_m) * kRadToDeg;
  const double cos_lat = std::cos(origin.lat * kDegToRad);
  if (!std::isfinite(lat) || std::abs(lat) > 90.0 || std::abs(cos_lat) < 1e-6) {
    return std::nullopt;
  }
  double lon = origin.lon + (east_m / (earth_radius_m * cos_lat)) * kRadToDeg;
  lon = std::remainder(lon, 360.0);
  if (lon == -180.0) {
    lon = 180.0;
  }
  const GeoPoint out{lat, lon};
  if (!validCoordinates(out)) {
    return std::nullopt;
  }
  return out;
}

TelemetryAggregator::TelemetryAggregator(TelemetryConfig config)
: config_(config)
{
}

void TelemetryAggregator::updateFcuState(const FcuStateSample & sample, double now_s)
{
  if (!std::isfinite(now_s)) {
    return;
  }
  FcuStateSample cleaned = sample;
  cleaned.mode = sanitizeControlChars(std::move(cleaned.mode));
  fcu_ = std::move(cleaned);
  fcu_time_s_ = now_s;
}

void TelemetryAggregator::updateGlobalPosition(const GlobalPositionSample & sample, double now_s)
{
  if (!std::isfinite(now_s)) {
    return;
  }
  const GeoPoint pt{sample.lat, sample.lon};
  if (!validCoordinates(pt) || (pt.lat == 0.0 && pt.lon == 0.0)) {
    return;
  }
  global_pos_ = sample;
  global_pos_time_s_ = now_s;
}

void TelemetryAggregator::updateGnssRaw(const GnssRawSample & sample, double now_s)
{
  if (!std::isfinite(now_s)) {
    return;
  }
  gnss_raw_ = sample;
  gnss_raw_time_s_ = now_s;
}

void TelemetryAggregator::updateOdometry(const OdometrySample & sample, double now_s)
{
  if (!std::isfinite(now_s) ||
    !std::isfinite(sample.east_m) || !std::isfinite(sample.north_m) || !std::isfinite(sample.z_m) ||
    !std::isfinite(sample.roll_rad) || !std::isfinite(sample.pitch_rad) ||
    !std::isfinite(sample.yaw_rad) || !std::isfinite(sample.surge_mps) ||
    !std::isfinite(sample.sway_mps) || !std::isfinite(sample.yaw_rate_radps))
  {
    return;
  }
  odom_ = sample;
  odom_time_s_ = now_s;
}

void TelemetryAggregator::updateBattery(const BatterySample & sample, double now_s)
{
  if (!std::isfinite(now_s)) {
    return;
  }
  // MAVLink SYS_STATUS uses UINT16_MAX millivolts (65.535 V) for unavailable voltage.
  if (!std::isfinite(sample.voltage_v) || sample.voltage_v <= 0.0 ||
    std::abs(sample.voltage_v - kInvalidBatteryPlaceholderV) <= 1e-4)
  {
    return;
  }
  StoredBattery stored;
  stored.voltage_v = sample.voltage_v;
  if (std::isfinite(sample.current_a)) {
    stored.current_a = sample.current_a;
  }
  if (std::isfinite(sample.percentage) && sample.percentage >= 0.0 && sample.percentage <= 1.0) {
    stored.remaining_pct = sample.percentage * 100.0;
  } else if (std::isfinite(config_.battery_full_v) &&
    std::isfinite(config_.battery_critical_v) &&
    config_.battery_full_v > config_.battery_critical_v)
  {
    const double ratio = (sample.voltage_v - config_.battery_critical_v) /
      (config_.battery_full_v - config_.battery_critical_v);
    stored.remaining_pct = std::clamp(ratio, 0.0, 1.0) * 100.0;
  }
  battery_ = stored;
  battery_time_s_ = now_s;
}

void TelemetryAggregator::updateOrigin(GeoPoint origin)
{
  if (validCoordinates(origin) && !(origin.lat == 0.0 && origin.lon == 0.0)) {
    origin_ = origin;
  }
}

void TelemetryAggregator::updateHome(GeoPoint home)
{
  if (validCoordinates(home) && !(home.lat == 0.0 && home.lon == 0.0)) {
    home_ = home;
  }
}

void TelemetryAggregator::updateSafety(const SafetySample & sample)
{
  safety_.bridge_state = sanitizeControlChars(sample.bridge_state);
  safety_.reasons.clear();
  safety_.reasons.reserve(sample.reasons.size());
  for (const auto & reason : sample.reasons) {
    safety_.reasons.push_back(sanitizeControlChars(reason));
  }
  if (sample.distance_from_home_m && std::isfinite(*sample.distance_from_home_m)) {
    safety_.distance_from_home_m = *sample.distance_from_home_m;
  } else {
    safety_.distance_from_home_m.reset();
  }
}

void TelemetryAggregator::setEstopActive(bool estop_active)
{
  safety_.estop_active = estop_active;
}

std::string TelemetryAggregator::buildTelemetryJson(double now_s, int64_t stamp_ms)
{
  ++seq_;

  Json doc = Json::object();
  doc["type"] = "telemetry";
  doc["version"] = 1;
  doc["seq"] = seq_;
  doc["stamp_ms"] = stamp_ms;

  // 1. FCU state
  Json fcu = Json::object();
  if (fcu_) {
    fcu["connected"] = fcu_->connected;
    fcu["armed"] = fcu_->armed;
    fcu["mode"] = fcu_->mode;
    fcu["guided"] = fcu_->guided;
    fcu["manual_input"] = fcu_->manual_input;
    fcu["system_status"] = fcu_->system_status;
    fcu["age_s"] = jsonOrNull(nonNegativeAge(now_s, fcu_time_s_));
  } else {
    fcu["connected"] = false;
    fcu["armed"] = false;
    fcu["mode"] = "";
    fcu["guided"] = false;
    fcu["manual_input"] = false;
    fcu["system_status"] = 0;
    fcu["age_s"] = nullptr;
  }
  doc["fcu"] = std::move(fcu);

  // 2. Position (prefer fresh native GNSS; fallback to unprojected local ENU)
  Json pos = Json::object();
  const bool has_gnss = global_pos_.has_value();
  const double gnss_age = has_gnss ? nonNegativeAge(now_s, global_pos_time_s_) : 0.0;
  const bool has_odom = odom_.has_value();
  const double odom_age = has_odom ? nonNegativeAge(now_s, odom_time_s_) : 0.0;
  const bool gnss_fresh = has_gnss && gnss_age <= config_.stale_timeout_s;
  const bool odom_fresh = has_odom && odom_age <= config_.stale_timeout_s;

  std::optional<GeoPoint> fallback_geo;
  if (has_odom && origin_) {
    fallback_geo = unproject(*origin_, odom_->east_m, odom_->north_m);
  }

  if (gnss_fresh || (has_gnss && !fallback_geo) || (has_gnss && !odom_fresh)) {
    pos["lat"] = jsonOrNull(global_pos_->lat);
    pos["lon"] = jsonOrNull(global_pos_->lon);
    pos["alt_m"] = jsonOrNull(global_pos_->alt_m);
    pos["source"] = "gnss";
    pos["age_s"] = jsonOrNull(gnss_age);
  } else if (fallback_geo) {
    pos["lat"] = jsonOrNull(fallback_geo->lat);
    pos["lon"] = jsonOrNull(fallback_geo->lon);
    pos["alt_m"] = jsonOrNull(odom_->z_m);
    pos["source"] = "local_projected";
    pos["age_s"] = jsonOrNull(odom_age);
  } else {
    pos["lat"] = nullptr;
    pos["lon"] = nullptr;
    pos["alt_m"] = nullptr;
    pos["source"] = "none";
    pos["age_s"] = nullptr;
  }

  if (has_odom) {
    pos["east_m"] = jsonOrNull(odom_->east_m);
    pos["north_m"] = jsonOrNull(odom_->north_m);
  } else {
    pos["east_m"] = nullptr;
    pos["north_m"] = nullptr;
  }
  doc["position"] = std::move(pos);

  // 3. GNSS quality
  Json gnss = Json::object();
  if (gnss_raw_) {
    gnss["fix_type"] = gnss_raw_->fix_type;
    if (gnss_raw_->satellites != 255U) {
      gnss["satellites"] = gnss_raw_->satellites;
    } else {
      gnss["satellites"] = nullptr;
    }
    if (gnss_raw_->eph_raw != kUint16Max) {
      gnss["hdop"] = jsonOrNull(static_cast<double>(gnss_raw_->eph_raw) * 0.01);
    } else {
      gnss["hdop"] = nullptr;
    }
    gnss["age_s"] = jsonOrNull(nonNegativeAge(now_s, gnss_raw_time_s_));
  } else {
    gnss["fix_type"] = nullptr;
    gnss["satellites"] = nullptr;
    gnss["hdop"] = nullptr;
    gnss["age_s"] = nullptr;
  }
  doc["gnss"] = std::move(gnss);

  // 4. Attitude & 5. Velocity
  Json attitude = Json::object();
  Json velocity = Json::object();
  if (has_odom) {
    attitude["heading_deg"] = jsonOrNull(enuYawRadToCompassDeg(odom_->yaw_rad));
    attitude["yaw_rad"] = jsonOrNull(odom_->yaw_rad);
    attitude["roll_deg"] = jsonOrNull(odom_->roll_rad * kRadToDeg);
    attitude["pitch_deg"] = jsonOrNull(odom_->pitch_rad * kRadToDeg);
    attitude["age_s"] = jsonOrNull(odom_age);

    const double ground_speed = std::hypot(odom_->surge_mps, odom_->sway_mps);
    velocity["ground_speed_mps"] = jsonOrNull(ground_speed);
    velocity["surge_mps"] = jsonOrNull(odom_->surge_mps);
    velocity["sway_mps"] = jsonOrNull(odom_->sway_mps);
    velocity["yaw_rate_radps"] = jsonOrNull(odom_->yaw_rate_radps);
    if (ground_speed > kMinCourseSpeedMps) {
      const double course_yaw_rad = odom_->yaw_rad + std::atan2(odom_->sway_mps, odom_->surge_mps);
      velocity["course_deg"] = jsonOrNull(enuYawRadToCompassDeg(course_yaw_rad));
    } else {
      velocity["course_deg"] = nullptr;
    }
    velocity["age_s"] = jsonOrNull(odom_age);
  } else {
    attitude["heading_deg"] = nullptr;
    attitude["yaw_rad"] = nullptr;
    attitude["roll_deg"] = nullptr;
    attitude["pitch_deg"] = nullptr;
    attitude["age_s"] = nullptr;

    velocity["ground_speed_mps"] = nullptr;
    velocity["surge_mps"] = nullptr;
    velocity["sway_mps"] = nullptr;
    velocity["yaw_rate_radps"] = nullptr;
    velocity["course_deg"] = nullptr;
    velocity["age_s"] = nullptr;
  }
  doc["attitude"] = std::move(attitude);
  doc["velocity"] = std::move(velocity);

  // 6. Battery (7S LiPo via FCU power module: voltage + whole-vessel current)
  Json battery = Json::object();
  if (battery_) {
    battery["voltage_v"] = jsonOrNull(battery_->voltage_v);
    battery["current_a"] = jsonOrNull(battery_->current_a);
    battery["remaining_pct"] = jsonOrNull(battery_->remaining_pct);
    battery["age_s"] = jsonOrNull(nonNegativeAge(now_s, battery_time_s_));
  } else {
    battery["voltage_v"] = nullptr;
    battery["current_a"] = nullptr;
    battery["remaining_pct"] = nullptr;
    battery["age_s"] = nullptr;
  }
  battery["cells"] = config_.battery_cells;
  battery["low_v"] = jsonOrNull(config_.battery_low_v);
  battery["critical_v"] = jsonOrNull(config_.battery_critical_v);
  doc["battery"] = std::move(battery);

  // 7. Home
  Json home = Json::object();
  home["available"] = home_.has_value();
  if (home_) {
    home["lat"] = jsonOrNull(home_->lat);
    home["lon"] = jsonOrNull(home_->lon);
  } else {
    home["lat"] = nullptr;
    home["lon"] = nullptr;
  }
  std::optional<double> dist_m = safety_.distance_from_home_m;
  if (!dist_m && has_odom && origin_ && home_) {
    const Pose home_local = project(*origin_, *home_);
    dist_m = std::hypot(odom_->east_m - home_local.east, odom_->north_m - home_local.north);
  }
  home["distance_m"] = jsonOrNull(dist_m);
  doc["home"] = std::move(home);

  // 8. Safety summary
  Json safety = Json::object();
  safety["bridge_state"] = safety_.bridge_state;
  safety["reasons"] = safety_.reasons;
  safety["estop_active"] = safety_.estop_active;
  safety["geofence_radius_m"] = jsonOrNull(config_.geofence_radius_m);
  doc["safety"] = std::move(safety);

  return doc.dump();
}

}  // namespace usv_mission_adapter
