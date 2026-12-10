#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "usv_mission_adapter/mission.hpp"

namespace usv_mission_adapter
{

double enuYawRadToCompassDeg(double yaw_rad);
std::optional<GeoPoint> unproject(GeoPoint origin, double east_m, double north_m);

struct TelemetryConfig
{
  double geofence_radius_m{200.0};
  double stale_timeout_s{3.0};
  int battery_cells{7};
  double battery_full_v{29.0};
  double battery_low_v{25.2};
  double battery_critical_v{24.5};
};

struct FcuStateSample
{
  bool connected{false};
  bool armed{false};
  bool guided{false};
  bool manual_input{false};
  uint8_t system_status{0};
  std::string mode;
};

struct GlobalPositionSample
{
  double lat{};
  double lon{};
  double alt_m{};
};

struct GnssRawSample
{
  uint8_t fix_type{0};
  uint8_t satellites{0};
  uint16_t eph_raw{65535};
};

struct OdometrySample
{
  double east_m{};
  double north_m{};
  double z_m{};
  double roll_rad{};
  double pitch_rad{};
  double yaw_rad{};
  // Body-frame velocities in base_link (FLU): must NOT be rotated by yaw.
  double surge_mps{};
  double sway_mps{};
  double yaw_rate_radps{};
};

struct BatterySample
{
  double voltage_v{};
  double current_a{};
  double percentage{};
};

struct SafetySample
{
  std::string bridge_state{"STANDBY"};
  std::vector<std::string> reasons;
  bool estop_active{false};
  std::optional<double> distance_from_home_m;
};

class TelemetryAggregator
{
public:
  explicit TelemetryAggregator(TelemetryConfig config = {});

  void updateFcuState(const FcuStateSample & sample, double now_s);
  void updateGlobalPosition(const GlobalPositionSample & sample, double now_s);
  void updateGnssRaw(const GnssRawSample & sample, double now_s);
  void updateOdometry(const OdometrySample & sample, double now_s);
  void updateBattery(const BatterySample & sample, double now_s);
  void updateOrigin(GeoPoint origin);
  void updateHome(GeoPoint home);
  void updateSafety(const SafetySample & sample);
  void setEstopActive(bool estop_active);

  std::string buildTelemetryJson(double now_s, int64_t stamp_ms);
  uint64_t sequence() const {return seq_;}

private:
  TelemetryConfig config_;
  uint64_t seq_{0};

  std::optional<FcuStateSample> fcu_;
  double fcu_time_s_{0.0};

  std::optional<GlobalPositionSample> global_pos_;
  double global_pos_time_s_{0.0};

  std::optional<GnssRawSample> gnss_raw_;
  double gnss_raw_time_s_{0.0};

  std::optional<OdometrySample> odom_;
  double odom_time_s_{0.0};

  struct StoredBattery
  {
    double voltage_v{};
    std::optional<double> current_a;
    std::optional<double> remaining_pct;
  };
  std::optional<StoredBattery> battery_;
  double battery_time_s_{0.0};

  std::optional<GeoPoint> origin_;
  std::optional<GeoPoint> home_;
  SafetySample safety_;
};

}  // namespace usv_mission_adapter
