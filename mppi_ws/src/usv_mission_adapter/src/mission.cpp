#include "usv_mission_adapter/mission.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace usv_mission_adapter
{
namespace
{
constexpr double degrees_to_radians = 0.01745329251994329577;
constexpr uint16_t nav_waypoint = 16;
constexpr uint16_t nav_spline_waypoint = 82;

bool globalFrame(uint8_t frame)
{
  // MAV_FRAME_GLOBAL, GLOBAL_RELATIVE_ALT, GLOBAL_INT, GLOBAL_RELATIVE_ALT_INT,
  // GLOBAL_TERRAIN_ALT, GLOBAL_TERRAIN_ALT_INT.
  return frame == 0 || frame == 3 || frame == 5 || frame == 6 || frame == 10 || frame == 11;
}

int64_t coordinateKey(double degrees)
{
  // MAVLink MISSION_ITEM_INT uses 1e-7 degrees.
  return std::llround(degrees * 1e7);
}

bool samePoint(GeoPoint a, GeoPoint b)
{
  return coordinateKey(a.lat) == coordinateKey(b.lat) &&
         coordinateKey(a.lon) == coordinateKey(b.lon);
}

uint64_t fingerprint(const std::vector<Waypoint> & waypoints)
{
  uint64_t hash = 14695981039346656037ULL;
  for (const auto & waypoint : waypoints) {
    for (uint64_t word : {
        static_cast<uint64_t>(waypoint.command),
        static_cast<uint64_t>(coordinateKey(waypoint.point.lat)),
        static_cast<uint64_t>(coordinateKey(waypoint.point.lon))})
    {
      for (int i = 0; i < 8; ++i, word >>= 8) {
        hash = (hash ^ (word & 0xff)) * 1099511628211ULL;
      }
    }
  }
  return hash;
}

bool distinct(const Pose & a, const Pose & b)
{
  return std::hypot(a.east - b.east, a.north - b.north) > 1e-6;
}

void orient(std::vector<Pose> & poses)
{
  size_t first = 0;
  while (first < poses.size()) {
    size_t next = first + 1;
    while (next < poses.size() && !distinct(poses[first], poses[next])) {
      ++next;
    }
    const Pose & from = next < poses.size() || first == 0 ? poses[first] : poses[first - 1];
    const Pose & to = next < poses.size() ? poses[next] : poses[first];
    const double yaw = first == 0 && next == poses.size() ?
      std::atan2(to.north, to.east) : std::atan2(to.north - from.north, to.east - from.east);
    for (size_t i = first; i < next; ++i) {
      poses[i].yaw = yaw;
    }
    first = next;
  }
}
}  // namespace

bool validCoordinates(GeoPoint point)
{
  return std::isfinite(point.lat) && std::isfinite(point.lon) &&
         std::abs(point.lat) <= 90.0 && std::abs(point.lon) <= 180.0;
}

Pose project(GeoPoint origin, GeoPoint point)
{
  return {
    std::remainder(point.lon - origin.lon, 360.0) * degrees_to_radians * earth_radius_m *
    std::cos(origin.lat * degrees_to_radians),
    (point.lat - origin.lat) * degrees_to_radians * earth_radius_m,
    0.0,
  };
}

bool Mission::setOrigin(GeoPoint origin)
{
  if (!validCoordinates(origin) || (origin_ && samePoint(*origin_, origin))) {
    return false;
  }
  origin_ = origin;
  if (waypoints_ && !waypoints_->empty()) {
    return reproject();
  }
  return false;
}

bool Mission::setWaypoints(const std::vector<Waypoint> & waypoints)
{
  std::vector<Waypoint> filtered;
  for (size_t i = skip_home_ ? 1 : 0; i < waypoints.size(); ++i) {
    const auto & waypoint = waypoints[i];
    if ((waypoint.command == nav_waypoint || waypoint.command == nav_spline_waypoint) &&
      globalFrame(waypoint.frame) && validCoordinates(waypoint.point) &&
      (waypoint.point.lat != 0.0 || waypoint.point.lon != 0.0))
    {
      filtered.push_back(waypoint);
    }
  }
  const auto hash = fingerprint(filtered);
  if (waypoints_ && hash == fingerprint_ && filtered.size() == waypoints_->size() &&
    std::equal(filtered.begin(), filtered.end(), waypoints_->begin(),
      [](const Waypoint & a, const Waypoint & b) {
        return a.command == b.command && samePoint(a.point, b.point);
      }))
  {
    return false;
  }
  fingerprint_ = hash;
  waypoints_ = std::move(filtered);
  return reproject();
}

bool Mission::reproject()
{
  ++revision_;
  poses_.clear();
  clear_pending_ = waypoints_->empty();
  if (origin_) {
    poses_.reserve(waypoints_->size());
    for (const auto & waypoint : *waypoints_) {
      poses_.push_back(project(*origin_, waypoint.point));
    }
    orient(poses_);
  }
  return true;
}

PlanState Mission::state() const
{
  if (!waypoints_) {return PlanState::WaitingMission;}
  if (waypoints_->empty()) {return PlanState::Empty;}
  return origin_ ? PlanState::Ready : PlanState::WaitingOrigin;
}

Action Mission::nextAction() const
{
  if (clear_pending_) {return Action::Clear;}
  if (active_revision_) {
    return *active_revision_ != revision_ && accepted_ && !cancel_requested_ ?
      Action::Cancel : Action::None;
  }
  return state() == PlanState::Ready && last_accepted_ != revision_ ? Action::Send : Action::None;
}

void Mission::sent()
{
  active_revision_ = revision_;
}

void Mission::accepted()
{
  last_accepted_ = *active_revision_;
  accepted_ = true;
}

void Mission::finished()
{
  active_revision_.reset();
  accepted_ = cancel_requested_ = false;
}
}  // namespace usv_mission_adapter
