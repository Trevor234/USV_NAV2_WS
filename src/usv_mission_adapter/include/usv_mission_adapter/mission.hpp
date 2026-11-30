#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace usv_mission_adapter
{
inline constexpr double earth_radius_m = 6378137.0;

struct GeoPoint
{
  double lat{}, lon{};
};

struct Waypoint
{
  GeoPoint point;
  uint16_t command{};
  uint8_t frame{3};
};

struct Pose
{
  double east{}, north{}, yaw{};
};

bool validCoordinates(GeoPoint point);
Pose project(GeoPoint origin, GeoPoint point);

enum class PlanState {WaitingMission, WaitingOrigin, Ready, Empty};
enum class Action {None, Send, Cancel, Clear};

class Mission
{
public:
  explicit Mission(bool skip_home) : skip_home_(skip_home) {}
  bool setOrigin(GeoPoint origin);
  bool setWaypoints(const std::vector<Waypoint> & waypoints);

  PlanState state() const;
  const std::vector<Pose> & poses() const {return poses_;}
  uint64_t revision() const {return revision_;}
  Action nextAction() const;
  void sent();
  void accepted();
  void cancelRequested() {cancel_requested_ = true;}
  void cancelFailed() {cancel_requested_ = false;}
  void finished();
  void cleared() {clear_pending_ = false;}

private:
  bool reproject();

  bool skip_home_;
  std::optional<GeoPoint> origin_;
  std::optional<std::vector<Waypoint>> waypoints_;
  std::vector<Pose> poses_;
  uint64_t fingerprint_{};
  uint64_t revision_{};
  uint64_t last_accepted_{};
  std::optional<uint64_t> active_revision_;
  bool accepted_{false};
  bool cancel_requested_{false};
  bool clear_pending_{false};
};
}  // namespace usv_mission_adapter
