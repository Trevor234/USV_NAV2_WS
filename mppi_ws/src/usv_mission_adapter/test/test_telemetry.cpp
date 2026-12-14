#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "gtest/gtest.h"
#include "usv_mission_adapter/mission.hpp"
#include "usv_mission_adapter/mission_plan.hpp"
#include "usv_mission_adapter/telemetry.hpp"

using namespace usv_mission_adapter;
using Json = nlohmann::json;

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

TEST(Telemetry, CompassHeadingInverseWithEnuYaw)
{
  EXPECT_NEAR(enuYawRadToCompassDeg(kPi / 2.0), 0.0, 1e-6);
  EXPECT_NEAR(enuYawRadToCompassDeg(0.0), 90.0, 1e-6);
  EXPECT_NEAR(enuYawRadToCompassDeg(-kPi / 2.0), 180.0, 1e-6);
  EXPECT_NEAR(enuYawRadToCompassDeg(kPi), 270.0, 1e-6);
  EXPECT_NEAR(enuYawRadToCompassDeg(-kPi), 270.0, 1e-6);

  for (double heading : {0.0, 35.5, 90.0, 135.0, 180.0, 225.25, 270.0, 359.5}) {
    const double yaw = compassDegToEnuYawRad(heading);
    EXPECT_NEAR(enuYawRadToCompassDeg(yaw), heading, 1e-6);
  }
  EXPECT_TRUE(std::isnan(enuYawRadToCompassDeg(std::numeric_limits<double>::quiet_NaN())));
}

TEST(Telemetry, UnprojectRoundTripMatchesProject)
{
  const GeoPoint origin{30.88985, 121.89280};
  const GeoPoint target{30.89045, 121.89355};
  const Pose enu = project(origin, target);
  const auto recovered = unproject(origin, enu.east, enu.north);
  ASSERT_TRUE(recovered.has_value());
  EXPECT_NEAR(recovered->lat, target.lat, 1e-9);
  EXPECT_NEAR(recovered->lon, target.lon, 1e-9);

  EXPECT_FALSE(unproject({95.0, 0.0}, 1.0, 2.0).has_value());
  EXPECT_FALSE(unproject(origin, std::numeric_limits<double>::quiet_NaN(), 0.0).has_value());
}

TEST(Telemetry, EmptyAggregatorProducesValidNullFilledJson)
{
  TelemetryAggregator agg(TelemetryConfig{200.0, 3.0});
  const auto doc = Json::parse(agg.buildTelemetryJson(10.0, 1765248601250));

  EXPECT_EQ(doc["type"], "telemetry");
  EXPECT_EQ(doc["version"], 1);
  EXPECT_EQ(doc["seq"], 1U);
  EXPECT_EQ(doc["stamp_ms"], 1765248601250LL);

  EXPECT_EQ(doc["fcu"]["connected"], false);
  EXPECT_EQ(doc["fcu"]["armed"], false);
  EXPECT_EQ(doc["fcu"]["mode"], "");
  EXPECT_TRUE(doc["fcu"]["age_s"].is_null());

  EXPECT_EQ(doc["position"]["source"], "none");
  EXPECT_TRUE(doc["position"]["lat"].is_null());
  EXPECT_TRUE(doc["position"]["east_m"].is_null());
  EXPECT_TRUE(doc["gnss"]["fix_type"].is_null());
  EXPECT_TRUE(doc["attitude"]["heading_deg"].is_null());
  EXPECT_TRUE(doc["velocity"]["surge_mps"].is_null());
  EXPECT_TRUE(doc["battery"]["voltage_v"].is_null());
  EXPECT_EQ(doc["battery"]["cells"], 7);
  EXPECT_DOUBLE_EQ(doc["battery"]["low_v"].get<double>(), 25.2);
  EXPECT_DOUBLE_EQ(doc["battery"]["critical_v"].get<double>(), 24.5);
  EXPECT_EQ(doc["home"]["available"], false);
  EXPECT_TRUE(doc["home"]["distance_m"].is_null());
  EXPECT_EQ(doc["safety"]["bridge_state"], "STANDBY");
  EXPECT_EQ(doc["safety"]["estop_active"], false);
  EXPECT_DOUBLE_EQ(doc["safety"]["geofence_radius_m"].get<double>(), 200.0);
}

TEST(Telemetry, FullSampleBodyVelocityNotDoubleRotatedAndBatteryFiltered)
{
  TelemetryAggregator agg(TelemetryConfig{200.0, 3.0});
  const GeoPoint origin{30.88985, 121.89280};
  agg.updateOrigin(origin);
  agg.updateHome(origin);

  FcuStateSample fcu;
  fcu.connected = true;
  fcu.armed = true;
  fcu.guided = true;
  fcu.manual_input = false;
  fcu.system_status = 4;
  fcu.mode = "GUIDED\n\r";
  agg.updateFcuState(fcu, 10.0);

  GlobalPositionSample gpos{30.89000, 121.89300, 2.5};
  agg.updateGlobalPosition(gpos, 10.2);

  GnssRawSample gnss{6, 18, 65};
  agg.updateGnssRaw(gnss, 10.1);

  // Heading north (ENU yaw = pi/2), body surge = 1.2 m/s, zero sway -> surge must remain 1.2 m/s
  OdometrySample odom;
  odom.east_m = 19.1;
  odom.north_m = 16.7;
  odom.z_m = 0.0;
  odom.roll_rad = 0.02;
  odom.pitch_rad = -0.01;
  odom.yaw_rad = kPi / 2.0;
  odom.surge_mps = 1.2;
  odom.sway_mps = 0.0;
  odom.yaw_rate_radps = 0.05;
  agg.updateOdometry(odom, 10.3);

  // Valid 7S battery first, then invalid UINT16_MAX placeholder (65.535 V) must be ignored
  agg.updateBattery({26.85, -12.4, 0.75}, 10.2);
  agg.updateBattery({65.535, 0.0, -1.0}, 10.4);

  SafetySample safety;
  safety.bridge_state = "ACTIVE";
  safety.reasons = {};
  safety.distance_from_home_m = 25.37;
  agg.updateSafety(safety);
  agg.setEstopActive(false);

  const auto doc = Json::parse(agg.buildTelemetryJson(10.5, 1765248601500));
  EXPECT_EQ(doc["fcu"]["mode"], "GUIDED");
  EXPECT_EQ(doc["fcu"]["connected"], true);
  EXPECT_EQ(doc["fcu"]["armed"], true);
  EXPECT_NEAR(doc["fcu"]["age_s"].get<double>(), 0.5, 1e-6);

  EXPECT_EQ(doc["position"]["source"], "gnss");
  EXPECT_NEAR(doc["position"]["lat"].get<double>(), 30.89000, 1e-9);
  EXPECT_NEAR(doc["position"]["lon"].get<double>(), 121.89300, 1e-9);
  EXPECT_NEAR(doc["position"]["east_m"].get<double>(), 19.1, 1e-6);
  EXPECT_NEAR(doc["position"]["north_m"].get<double>(), 16.7, 1e-6);

  EXPECT_EQ(doc["gnss"]["fix_type"], 6);
  EXPECT_EQ(doc["gnss"]["satellites"], 18);
  EXPECT_NEAR(doc["gnss"]["hdop"].get<double>(), 0.65, 1e-6);

  EXPECT_NEAR(doc["attitude"]["heading_deg"].get<double>(), 0.0, 1e-6);
  EXPECT_NEAR(doc["velocity"]["surge_mps"].get<double>(), 1.2, 1e-6);
  EXPECT_NEAR(doc["velocity"]["sway_mps"].get<double>(), 0.0, 1e-6);
  EXPECT_NEAR(doc["velocity"]["ground_speed_mps"].get<double>(), 1.2, 1e-6);
  EXPECT_NEAR(doc["velocity"]["course_deg"].get<double>(), 0.0, 1e-6);

  EXPECT_NEAR(doc["battery"]["voltage_v"].get<double>(), 26.85, 1e-6);
  EXPECT_NEAR(doc["battery"]["current_a"].get<double>(), -12.4, 1e-6);
  EXPECT_NEAR(doc["battery"]["remaining_pct"].get<double>(), 75.0, 1e-6);
  EXPECT_EQ(doc["battery"]["cells"], 7);
  EXPECT_NEAR(doc["battery"]["low_v"].get<double>(), 25.2, 1e-6);
  EXPECT_NEAR(doc["battery"]["critical_v"].get<double>(), 24.5, 1e-6);

  // When FCU does not report percentage (-1), fallback estimates from 7S voltage range (24.5..29.0 V)
  agg.updateBattery({26.75, -8.0, -1.0}, 10.6);
  const auto doc_est = Json::parse(agg.buildTelemetryJson(10.7, 1765248601700));
  EXPECT_NEAR(doc_est["battery"]["voltage_v"].get<double>(), 26.75, 1e-6);
  EXPECT_NEAR(doc_est["battery"]["current_a"].get<double>(), -8.0, 1e-6);
  EXPECT_NEAR(doc_est["battery"]["remaining_pct"].get<double>(), 50.0, 1e-6);

  EXPECT_EQ(doc["home"]["available"], true);
  EXPECT_NEAR(doc["home"]["distance_m"].get<double>(), 25.37, 1e-6);
  EXPECT_EQ(doc["safety"]["bridge_state"], "ACTIVE");
}

TEST(Telemetry, FallsBackToLocalProjectedPositionWhenGnssMissingOrStale)
{
  TelemetryAggregator agg(TelemetryConfig{200.0, 2.0});
  const GeoPoint origin{30.88985, 121.89280};
  agg.updateOrigin(origin);

  OdometrySample odom;
  odom.east_m = 20.0;
  odom.north_m = 10.0;
  odom.yaw_rad = 0.0;  // East -> heading 90 deg
  odom.surge_mps = 0.01;  // Below course threshold
  odom.sway_mps = 0.0;
  agg.updateOdometry(odom, 5.0);

  const auto doc1 = Json::parse(agg.buildTelemetryJson(5.1, 1000));
  EXPECT_EQ(doc1["position"]["source"], "local_projected");
  const auto expected = unproject(origin, 20.0, 10.0);
  ASSERT_TRUE(expected.has_value());
  EXPECT_NEAR(doc1["position"]["lat"].get<double>(), expected->lat, 1e-9);
  EXPECT_NEAR(doc1["position"]["lon"].get<double>(), expected->lon, 1e-9);
  EXPECT_TRUE(doc1["velocity"]["course_deg"].is_null());

  // Native GNSS overrides while fresh, then stale GNSS falls back to fresh odom projection
  agg.updateGlobalPosition({30.89100, 121.89400, 1.0}, 5.2);
  const auto doc2 = Json::parse(agg.buildTelemetryJson(5.5, 1500));
  EXPECT_EQ(doc2["position"]["source"], "gnss");
  EXPECT_NEAR(doc2["position"]["lat"].get<double>(), 30.89100, 1e-9);

  agg.updateOdometry(odom, 8.0);
  const auto doc3 = Json::parse(agg.buildTelemetryJson(8.1, 4100));
  EXPECT_EQ(doc3["position"]["source"], "local_projected");

  // Unknown GNSS raw sentinels (255 satellites, UINT16_MAX eph) map to null
  agg.updateGnssRaw({1, 255, 65535}, 8.0);
  const auto doc4 = Json::parse(agg.buildTelemetryJson(8.1, 4200));
  EXPECT_EQ(doc4["gnss"]["fix_type"], 1);
  EXPECT_TRUE(doc4["gnss"]["satellites"].is_null());
  EXPECT_TRUE(doc4["gnss"]["hdop"].is_null());
}
