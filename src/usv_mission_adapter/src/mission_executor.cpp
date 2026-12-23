#include "usv_mission_adapter/mission_executor.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

namespace usv_mission_adapter
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr uint16_t kNavWaypoint = 16;
constexpr uint16_t kNavSplineWaypoint = 82;

bool isGlobalFrame(uint8_t frame)
{
  return frame == 0 || frame == 3 || frame == 5 || frame == 6 || frame == 10 || frame == 11;
}

int64_t coordinateKey(double degrees)
{
  return std::llround(degrees * 1e7);
}

bool sameGeoPoint(GeoPoint a, GeoPoint b)
{
  return coordinateKey(a.lat) == coordinateKey(b.lat) &&
         coordinateKey(a.lon) == coordinateKey(b.lon);
}

uint64_t mavrosFingerprint(const std::vector<Waypoint> & waypoints)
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

bool distinctPoses(const Pose & a, const Pose & b)
{
  return std::hypot(a.east - b.east, a.north - b.north) > 1e-6;
}

void orientPoses(std::vector<Pose> & poses)
{
  size_t first = 0;
  while (first < poses.size()) {
    size_t next = first + 1;
    while (next < poses.size() && !distinctPoses(poses[first], poses[next])) {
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

double wrapAngle(double rad)
{
  return std::remainder(rad, 2.0 * kPi);
}

bool isActiveNavigationState(ExecutorState s)
{
  return s == ExecutorState::Navigating ||
         s == ExecutorState::Spinning ||
         s == ExecutorState::HoldReturning ||
         s == ExecutorState::Orbiting ||
         s == ExecutorState::Returning;
}

}  // namespace

const char * toString(ExecutorState state)
{
  switch (state) {
    case ExecutorState::WaitingMission: return "WAITING_MISSION";
    case ExecutorState::WaitingOrigin: return "WAITING_ORIGIN";
    case ExecutorState::Ready: return "READY";
    case ExecutorState::Cleared: return "CLEARED";
    case ExecutorState::Navigating: return "NAVIGATING";
    case ExecutorState::Spinning: return "SPINNING";
    case ExecutorState::Holding: return "HOLDING";
    case ExecutorState::HoldReturning: return "HOLD_RETURNING";
    case ExecutorState::Orbiting: return "ORBITING";
    case ExecutorState::Returning: return "RETURNING";
    case ExecutorState::Paused: return "PAUSED";
    case ExecutorState::Succeeded: return "SUCCEEDED";
    case ExecutorState::Failed: return "FAILED";
    case ExecutorState::Estop: return "ESTOP";
  }
  return "WAITING_MISSION";
}

const char * toString(HoldSubMode mode)
{
  switch (mode) {
    case HoldSubMode::None: return "none";
    case HoldSubMode::SpinToAlign: return "spin_to_align";
    case HoldSubMode::Settling: return "settling";
    case HoldSubMode::ReverseApproach: return "reverse_approach";
    case HoldSubMode::ForwardApproach: return "forward_approach";
    case HoldSubMode::Nav2Fallback: return "nav2_fallback";
  }
  return "none";
}

MissionExecutor::MissionExecutor(const ExecutorConfig & config)
: config_(config) {}

bool MissionExecutor::setOrigin(GeoPoint origin, double now_s)
{
  if (!validCoordinates(origin) || (origin_ && sameGeoPoint(*origin_, origin))) {
    return false;
  }
  origin_ = origin;
  if (!plan_ || plan_->waypoints.empty()) {
    return false;
  }
  ++revision_;
  if (!projectAndValidatePlan()) {
    state_ = ExecutorState::Failed;
    need_send_ = false;
    published_path_.clear();
    return true;
  }
  updatePublishedPathForPlan();
  if (state_ == ExecutorState::WaitingOrigin) {
    startMissionOrReady(now_s);
  } else if (actionInFlight()) {
    requestStopAndTransition(PendingTransition::StartPlan, now_s);
  }
  return true;
}

bool MissionExecutor::setHomePosition(GeoPoint home)
{
  if (!validCoordinates(home) || (home.lat == 0.0 && home.lon == 0.0)) {
    return false;
  }
  if (home_ && sameGeoPoint(*home_, home)) {
    return false;
  }
  home_ = home;
  return true;
}

void MissionExecutor::onOdometry(Pose pose, double now_s)
{
  if (!std::isfinite(pose.east) || !std::isfinite(pose.north) || !std::isfinite(pose.yaw)) {
    return;
  }
  boat_pose_ = pose;
  if (std::isfinite(now_s)) {
    last_odom_s_ = now_s;
    has_last_odom_s_ = true;
  }
  if (state_ == ExecutorState::Navigating || state_ == ExecutorState::Orbiting) {
    recordBreadcrumb(pose);
  }
}

void MissionExecutor::onReverseGuardFeedback(const ReverseGuardFeedback & feedback)
{
  reverse_guard_ = feedback;
  reverse_guard_.received = true;
}

void MissionExecutor::onCollisionMonitorState(bool stop_active, double now_s)
{
  if (stop_active) {
    if (!collision_stop_active_) {
      collision_stop_active_ = true;
      collision_stop_since_s_ = now_s;
    }
  } else {
    collision_stop_active_ = false;
  }
}

bool MissionExecutor::isDirectHoldActive() const
{
  return state_ == ExecutorState::HoldReturning &&
         hold_sub_mode_ != HoldSubMode::None &&
         hold_sub_mode_ != HoldSubMode::Nav2Fallback;
}

void MissionExecutor::onFcuBridgeState(const std::string & bridge_state, bool pause_trigger)
{
  fcu_bridge_state_ = bridge_state;
  const bool active = bridge_state == "ACTIVE";
  if (active) {
    bridge_was_active_ = true;
    return;
  }
  if (config_.pause_on_bridge_inactive && bridge_was_active_ && pause_trigger &&
    isActiveNavigationState(state_) && pending_transition_ == PendingTransition::None)
  {
    // Operator switched mode / disarmed or safety bridge entered a hard fault.
    // Pause the mission safely without commanding FCU mode changes.
    if (state_ == ExecutorState::Navigating && !active_leg_indices_.empty()) {
      order_cursor_ += active_leg_subindex_;
      active_leg_indices_.clear();
      active_leg_poses_.clear();
      active_leg_subindex_ = 0;
    }
    clearDirectHoldState();
    resume_state_ = (state_ == ExecutorState::HoldReturning) ? ExecutorState::Holding : state_;
    if (actionInFlight()) {
      requestStopAndTransition(PendingTransition::Pause, 0.0);
    } else {
      state_ = ExecutorState::Paused;
      need_send_ = false;
    }
  }
}

void MissionExecutor::recordBreadcrumb(Pose pose)
{
  if (breadcrumbs_.empty()) {
    breadcrumbs_.push_back(pose);
    return;
  }
  const auto & last = breadcrumbs_.back();
  if (std::hypot(pose.east - last.east, pose.north - last.north) >=
    config_.backtrack_sample_spacing_m)
  {
    if (breadcrumbs_.size() >= config_.max_breadcrumbs) {
      // Keep origin breadcrumb and thin oldest points.
      breadcrumbs_.erase(breadcrumbs_.begin() + 1);
    }
    breadcrumbs_.push_back(pose);
  }
}

void MissionExecutor::resetMissionRuntime()
{
  projected_waypoints_.clear();
  traversal_order_.clear();
  order_cursor_ = 0;
  ping_pong_reversed_ = false;
  loop_iteration_ = 1;
  active_leg_indices_.clear();
  active_leg_poses_.clear();
  active_leg_subindex_ = 0;
  hold_elapsed_before_pause_s_ = 0.0;
  hold_started_s_ = 0.0;
  hold_timer_started_ = false;
  hold_return_retries_ = 0;
  hold_grace_until_s_ = -1e9;
  clearDirectHoldState();
  hold_is_terminal_ = false;
  hold_target_yaw_rad_.reset();
  orbit_laps_completed_ = 0;
  orbit_lap_poses_.clear();
  rtl_poses_.clear();
  rtl_speed_mps_.reset();
  breadcrumbs_.clear();
  if (boat_pose_) {
    breadcrumbs_.push_back(*boat_pose_);
  }
  error_message_.clear();
  need_send_ = false;
  desired_send_kind_ = NavActionKind::None;
  desired_hold_goal_checker_ = false;
  if (!actionInFlight()) {
    pending_transition_ = PendingTransition::None;
  }
}

bool MissionExecutor::projectAndValidatePlan()
{
  if (!origin_ || !plan_) {
    return false;
  }
  const auto errs = validatePlanGeofence(*plan_, *origin_, config_.validation);
  if (!errs.empty()) {
    error_message_ = errs.front().field + ": " + errs.front().reason;
    return false;
  }
  projected_waypoints_.clear();
  projected_waypoints_.reserve(plan_->waypoints.size());
  for (const auto & wp : plan_->waypoints) {
    projected_waypoints_.push_back(project(*origin_, wp.point));
  }
  orientPoses(projected_waypoints_);
  for (size_t i = 0; i < plan_->waypoints.size(); ++i) {
    if (plan_->waypoints[i].heading_deg) {
      projected_waypoints_[i].yaw = compassDegToEnuYawRad(*plan_->waypoints[i].heading_deg);
    }
  }
  return true;
}

void MissionExecutor::updatePublishedPathForPlan()
{
  published_path_ = projected_waypoints_;
}

CommandOutcome MissionExecutor::submitPlan(const MissionPlan & plan, double now_s)
{
  CommandOutcome outcome;
  if (state_ == ExecutorState::Estop) {
    outcome.errors.push_back({-1, "estop", "estop_active; send clear_estop first"});
    return outcome;
  }
  if (plan.waypoints.empty()) {
    outcome.errors.push_back({-1, "waypoints", "must not be empty"});
    return outcome;
  }
  // Idempotent duplicate JSON upload: accept without disrupting running mission.
  if (plan_ && plan_->source == "json" && plan.source == "json" &&
    plan_->mission_id == plan.mission_id && plan_->seq == plan.seq)
  {
    outcome.ok = true;
    return outcome;
  }

  // Validate geofence now if origin is available, before modifying running state.
  if (origin_) {
    auto geo_errs = validatePlanGeofence(plan, *origin_, config_.validation);
    if (!geo_errs.empty()) {
      outcome.errors = std::move(geo_errs);
      return outcome;
    }
  }

  // Validate home availability early if plan explicitly requests rtl_home.
  bool needs_home = plan.on_complete == OnCompleteAction::RtlHome;
  for (const auto & wp : plan.waypoints) {
    if (wp.mode == WaypointMode::RtlHome) {
      needs_home = true;
      break;
    }
  }
  if (needs_home && !home_) {
    outcome.errors.push_back({-1, "home", "home_position_unavailable for rtl_home"});
    return outcome;
  }

  plan_ = plan;
  ++revision_;
  resetMissionRuntime();
  clear_pending_ = false;

  if (!origin_) {
    published_path_.clear();
    if (actionInFlight()) {
      requestStopAndTransition(PendingTransition::StartPlan, now_s);
    } else {
      state_ = ExecutorState::WaitingOrigin;
    }
    outcome.ok = true;
    return outcome;
  }

  if (!projectAndValidatePlan()) {
    outcome.errors.push_back({-1, "geofence", error_message_});
    return outcome;
  }
  updatePublishedPathForPlan();

  if (actionInFlight()) {
    requestStopAndTransition(PendingTransition::StartPlan, now_s);
  } else {
    startMissionOrReady(now_s);
  }

  outcome.ok = true;
  return outcome;
}

bool MissionExecutor::setMavrosWaypoints(const std::vector<Waypoint> & waypoints, double now_s)
{
  if (state_ == ExecutorState::Estop) {
    return false;
  }

  std::vector<Waypoint> filtered;
  for (size_t i = config_.skip_home ? 1 : 0; i < waypoints.size(); ++i) {
    const auto & wp = waypoints[i];
    if ((wp.command == kNavWaypoint || wp.command == kNavSplineWaypoint) &&
      isGlobalFrame(wp.frame) && validCoordinates(wp.point) &&
      (wp.point.lat != 0.0 || wp.point.lon != 0.0))
    {
      filtered.push_back(wp);
    }
  }

  const auto hash = mavrosFingerprint(filtered);
  if (has_mavros_waypoints_ && hash == mavros_fingerprint_ &&
    filtered.size() == last_mavros_filtered_.size() &&
    std::equal(filtered.begin(), filtered.end(), last_mavros_filtered_.begin(),
      [](const Waypoint & a, const Waypoint & b) {
        return a.command == b.command && sameGeoPoint(a.point, b.point);
      }))
  {
    return false;
  }

  has_mavros_waypoints_ = true;
  mavros_fingerprint_ = hash;
  last_mavros_filtered_ = filtered;

  if (filtered.empty()) {
    ++revision_;
    plan_.reset();
    resetMissionRuntime();
    published_path_.clear();
    clear_pending_ = true;
    pending_transition_ = actionInFlight() ? PendingTransition::Abort : PendingTransition::None;
    state_ = ExecutorState::Cleared;
    return true;
  }

  const auto plan = fromMavrosWaypoints(waypoints, config_.skip_home, config_.validation, ++mavros_seq_);
  plan_ = plan;
  ++revision_;
  resetMissionRuntime();
  clear_pending_ = false;

  if (!origin_) {
    published_path_.clear();
    if (actionInFlight()) {
      requestStopAndTransition(PendingTransition::StartPlan, now_s);
    } else {
      state_ = ExecutorState::WaitingOrigin;
    }
    return true;
  }

  // Legacy MAVROS path projection without breaking existing M3 tests.
  projected_waypoints_.clear();
  projected_waypoints_.reserve(plan_->waypoints.size());
  for (const auto & wp : plan_->waypoints) {
    projected_waypoints_.push_back(project(*origin_, wp.point));
  }
  orientPoses(projected_waypoints_);
  updatePublishedPathForPlan();

  if (actionInFlight()) {
    requestStopAndTransition(PendingTransition::StartPlan, now_s);
  } else {
    startMissionOrReady(now_s);
  }
  return true;
}

void MissionExecutor::buildTraversalOrder()
{
  traversal_order_.clear();
  if (!plan_) {
    return;
  }
  const size_t n = plan_->waypoints.size();
  traversal_order_.reserve(n);
  if (!ping_pong_reversed_) {
    for (size_t i = 0; i < n; ++i) {
      traversal_order_.push_back(i);
    }
  } else {
    for (size_t i = n; i-- > 0;) {
      traversal_order_.push_back(i);
    }
  }
}

void MissionExecutor::startMissionOrReady(double now_s)
{
  if (!plan_ || plan_->waypoints.empty()) {
    state_ = ExecutorState::Cleared;
    return;
  }
  if (!origin_) {
    state_ = ExecutorState::WaitingOrigin;
    return;
  }
  ping_pong_reversed_ = false;
  loop_iteration_ = 1;
  buildTraversalOrder();
  order_cursor_ = 0;
  if (!plan_->auto_start) {
    state_ = ExecutorState::Ready;
    need_send_ = false;
    return;
  }
  startNextLegFromCursor(now_s);
}

void MissionExecutor::rebuildLeg(size_t start_order_pos)
{
  active_leg_indices_.clear();
  active_leg_poses_.clear();
  active_leg_subindex_ = 0;
  if (!plan_ || start_order_pos >= traversal_order_.size()) {
    return;
  }

  const NavProfile leg_profile = plan_->waypoints[traversal_order_[start_order_pos]].nav_profile;
  for (size_t pos = start_order_pos; pos < traversal_order_.size(); ++pos) {
    const size_t wp_idx = traversal_order_[pos];
    const auto & wp = plan_->waypoints[wp_idx];
    if (pos > start_order_pos && wp.nav_profile != leg_profile) {
      break;
    }
    if (pos > start_order_pos && costmapBoundsEnabled()) {
      double dx = 0.0, dy = 0.0, lim_x = 0.0, lim_y = 0.0;
      if (!isPoseWithinCostmap(projected_waypoints_[wp_idx], dx, dy, lim_x, lim_y)) {
        break;
      }
    }
    active_leg_indices_.push_back(wp_idx);
    active_leg_poses_.push_back(projected_waypoints_[wp_idx]);
    if (wp.mode != WaypointMode::Normal) {
      break;
    }
  }

  if (active_leg_poses_.size() > 1) {
    orientPoses(active_leg_poses_);
    for (size_t i = 0; i < active_leg_indices_.size(); ++i) {
      if (plan_->waypoints[active_leg_indices_[i]].heading_deg) {
        active_leg_poses_[i].yaw = compassDegToEnuYawRad(
          *plan_->waypoints[active_leg_indices_[i]].heading_deg);
      }
    }
  }
}

void MissionExecutor::startNextLegFromCursor(double now_s)
{
  if (!plan_ || order_cursor_ >= traversal_order_.size()) {
    handleSequenceComplete(now_s);
    return;
  }
  rebuildLeg(order_cursor_);
  if (active_leg_poses_.empty()) {
    handleSequenceComplete(now_s);
    return;
  }
  if (costmapBoundsEnabled()) {
    double dx = 0.0, dy = 0.0, lim_x = 0.0, lim_y = 0.0;
    if (!isPoseWithinCostmap(active_leg_poses_.front(), dx, dy, lim_x, lim_y)) {
      const size_t wp_idx = active_leg_indices_.front();
      error_message_ = formatOutOfBoundsError(
        "wp[" + std::to_string(wp_idx) + "]", dx, dy, lim_x, lim_y);
      active_leg_indices_.clear();
      active_leg_poses_.clear();
      active_leg_subindex_ = 0;
      state_ = ExecutorState::Failed;
      need_send_ = false;
      desired_send_kind_ = NavActionKind::None;
      return;
    }
  }
  state_ = ExecutorState::Navigating;
  desired_hold_goal_checker_ = false;
  desired_send_kind_ = (config_.use_single_action && active_leg_poses_.size() == 1) ?
    NavActionKind::SendToPose : NavActionKind::SendThroughPoses;
  need_send_ = true;
}

void MissionExecutor::enterWaypointAction(size_t wp_idx, double now_s)
{
  if (!plan_ || wp_idx >= plan_->waypoints.size()) {
    handleSequenceComplete(now_s);
    return;
  }
  const auto & wp = plan_->waypoints[wp_idx];
  const Pose & anchor = projected_waypoints_[wp_idx];

  switch (wp.mode) {
    case WaypointMode::Normal:
      advancePastCurrentWaypoint(now_s);
      return;

    case WaypointMode::Hold:
      enterHold(anchor, wp.hold_s, wp.hold_type, wp.hold_radius_m, std::nullopt, false, now_s);
      return;

    case WaypointMode::HeadingHold: {
        const double target_yaw = compassDegToEnuYawRad(*wp.heading_deg);
        hold_anchor_ = anchor;
        hold_anchor_.yaw = target_yaw;
        hold_duration_s_ = wp.hold_s;
        hold_elapsed_before_pause_s_ = 0.0;
        hold_started_s_ = 0.0;
        hold_timer_started_ = false;
        hold_type_ = wp.hold_type;
        hold_radius_m_ = wp.hold_radius_m;
        hold_target_yaw_rad_ = target_yaw;
        hold_is_terminal_ = false;
        hold_return_retries_ = 0;

        if (boat_pose_) {
          const double delta = wrapAngle(target_yaw - boat_pose_->yaw);
          if (std::abs(delta) > config_.heading_tolerance_rad) {
            state_ = ExecutorState::Spinning;
            desired_send_kind_ = NavActionKind::SendSpin;
            desired_spin_delta_rad_ = delta;
            need_send_ = true;
            return;
          }
        }
        enterHold(hold_anchor_, wp.hold_s, wp.hold_type, wp.hold_radius_m, target_yaw, false, now_s);
        return;
      }

    case WaypointMode::Orbit:
      enterOrbit(wp_idx, now_s);
      return;

    case WaypointMode::RtlHome: {
        std::string err;
        if (!home_ || !startDirectRtl(*home_, wp.rtl_speed_mps, now_s, err)) {
          state_ = ExecutorState::Failed;
          error_message_ = err.empty() ? "home_position_unavailable" : err;
          need_send_ = false;
        }
        return;
      }

    case WaypointMode::RtlPoint: {
        std::string err;
        if (!wp.rtl_target || !startDirectRtl(*wp.rtl_target, wp.rtl_speed_mps, now_s, err)) {
          state_ = ExecutorState::Failed;
          error_message_ = err.empty() ? "rtl_target_missing" : err;
          need_send_ = false;
        }
        return;
      }

    case WaypointMode::BacktrackRtl: {
        std::string err;
        if (!startBacktrackRtl(wp.rtl_speed_mps, now_s, err)) {
          state_ = ExecutorState::Failed;
          error_message_ = err;
          need_send_ = false;
        }
        return;
      }
  }
}

void MissionExecutor::enterHold(
  const Pose & anchor, double hold_s, HoldType hold_type, double hold_radius_m,
  std::optional<double> target_yaw_rad, bool is_terminal_hold, double now_s)
{
  hold_anchor_ = anchor;
  hold_duration_s_ = hold_s;
  hold_elapsed_before_pause_s_ = 0.0;
  hold_started_s_ = now_s;
  hold_timer_started_ = true;
  hold_type_ = hold_type;
  hold_radius_m_ = hold_radius_m;
  hold_target_yaw_rad_ = target_yaw_rad;
  hold_is_terminal_ = is_terminal_hold;
  hold_return_retries_ = 0;
  hold_grace_until_s_ = -1e9;
  clearDirectHoldState();
  state_ = ExecutorState::Holding;
  need_send_ = false;
  desired_send_kind_ = NavActionKind::None;
}

void MissionExecutor::buildOrbitLapPoses(
  const Pose & center, double radius_m, OrbitDirection dir)
{
  const int n = std::max(6, config_.orbit_points_per_lap);
  const double sign = dir == OrbitDirection::Cw ? -1.0 : 1.0;
  const double step = sign * (2.0 * kPi / static_cast<double>(n));
  double start_angle = 0.0;
  if (boat_pose_) {
    const double dx = boat_pose_->east - center.east;
    const double dy = boat_pose_->north - center.north;
    if (std::hypot(dx, dy) > 1e-3) {
      start_angle = std::atan2(dy, dx);
    }
  }
  orbit_lap_poses_.clear();
  orbit_lap_poses_.reserve(static_cast<size_t>(n));
  for (int k = 1; k <= n; ++k) {
    const double theta = start_angle + step * static_cast<double>(k);
    const double tangent_yaw = wrapAngle(theta + sign * (kPi / 2.0));
    orbit_lap_poses_.push_back({
      center.east + radius_m * std::cos(theta),
      center.north + radius_m * std::sin(theta),
      tangent_yaw,
    });
  }
}

void MissionExecutor::enterOrbit(size_t wp_idx, double now_s)
{
  const auto & wp = plan_->waypoints[wp_idx];
  orbit_center_ = projected_waypoints_[wp_idx];
  orbit_radius_m_ = wp.orbit_radius_m;
  orbit_dir_ = wp.orbit_dir;
  orbit_target_laps_ = wp.orbit_laps;
  orbit_target_s_ = wp.orbit_s;
  orbit_laps_completed_ = 0;
  orbit_started_s_ = now_s;

  buildOrbitLapPoses(orbit_center_, orbit_radius_m_, orbit_dir_);
  if (costmapBoundsEnabled()) {
    for (size_t i = 0; i < orbit_lap_poses_.size(); ++i) {
      double dx = 0.0, dy = 0.0, lim_x = 0.0, lim_y = 0.0;
      if (!isPoseWithinCostmap(orbit_lap_poses_[i], dx, dy, lim_x, lim_y)) {
        error_message_ = formatOutOfBoundsError(
          "orbit[" + std::to_string(i) + "]", dx, dy, lim_x, lim_y);
        state_ = ExecutorState::Failed;
        need_send_ = false;
        desired_send_kind_ = NavActionKind::None;
        return;
      }
    }
  }
  published_path_ = orbit_lap_poses_;
  state_ = ExecutorState::Orbiting;
  desired_hold_goal_checker_ = false;
  desired_send_kind_ = NavActionKind::SendThroughPoses;
  need_send_ = true;
}

bool MissionExecutor::startDirectRtl(
  GeoPoint target, std::optional<double> speed_mps, double /*now_s*/, std::string & err_out)
{
  if (!origin_) {
    err_out = "origin_unavailable";
    return false;
  }
  const auto errs = validatePointGeofence(target, *origin_, config_.validation, -1, "rtl_target");
  if (!errs.empty()) {
    err_out = errs.front().reason;
    return false;
  }
  Pose dest = project(*origin_, target);
  if (costmapBoundsEnabled()) {
    double dx = 0.0, dy = 0.0, lim_x = 0.0, lim_y = 0.0;
    if (!isPoseWithinCostmap(dest, dx, dy, lim_x, lim_y)) {
      err_out = formatOutOfBoundsError("rtl_target", dx, dy, lim_x, lim_y);
      return false;
    }
  }
  if (boat_pose_) {
    const double dx = dest.east - boat_pose_->east;
    const double dy = dest.north - boat_pose_->north;
    if (std::hypot(dx, dy) > 1e-3) {
      dest.yaw = std::atan2(dy, dx);
    }
  }
  rtl_poses_ = {dest};
  rtl_speed_mps_ = speed_mps;
  rtl_use_through_ = false;
  published_path_ = rtl_poses_;
  state_ = ExecutorState::Returning;
  desired_hold_goal_checker_ = false;
  desired_send_kind_ = NavActionKind::SendToPose;
  need_send_ = true;
  return true;
}

bool MissionExecutor::startBacktrackRtl(
  std::optional<double> speed_mps, double /*now_s*/, std::string & err_out)
{
  if (!origin_) {
    err_out = "origin_unavailable";
    return false;
  }
  std::vector<Pose> route;
  for (auto it = breadcrumbs_.rbegin(); it != breadcrumbs_.rend(); ++it) {
    if (boat_pose_ && route.empty() &&
      std::hypot(it->east - boat_pose_->east, it->north - boat_pose_->north) <
      config_.backtrack_min_point_dist_m)
    {
      continue;
    }
    if (!route.empty() &&
      std::hypot(it->east - route.back().east, it->north - route.back().north) <
      config_.backtrack_min_point_dist_m)
    {
      continue;
    }
    route.push_back(*it);
  }

  if (home_) {
    const auto errs = validatePointGeofence(*home_, *origin_, config_.validation, -1, "home");
    if (!errs.empty()) {
      err_out = errs.front().reason;
      return false;
    }
    const Pose home_pose = project(*origin_, *home_);
    if (route.empty() ||
      std::hypot(home_pose.east - route.back().east, home_pose.north - route.back().north) >= 1.0)
    {
      route.push_back(home_pose);
    }
  }

  if (route.empty()) {
    err_out = "home_position_and_breadcrumbs_unavailable";
    return false;
  }
  if (costmapBoundsEnabled()) {
    for (size_t i = 0; i < route.size(); ++i) {
      double dx = 0.0, dy = 0.0, lim_x = 0.0, lim_y = 0.0;
      if (!isPoseWithinCostmap(route[i], dx, dy, lim_x, lim_y)) {
        err_out = formatOutOfBoundsError(
          "backtrack_rtl[" + std::to_string(i) + "]", dx, dy, lim_x, lim_y);
        return false;
      }
    }
  }

  orientPoses(route);
  rtl_poses_ = std::move(route);
  rtl_speed_mps_ = speed_mps;
  rtl_use_through_ = rtl_poses_.size() > 1;
  published_path_ = rtl_poses_;
  state_ = ExecutorState::Returning;
  desired_hold_goal_checker_ = false;
  desired_send_kind_ = rtl_use_through_ ? NavActionKind::SendThroughPoses : NavActionKind::SendToPose;
  need_send_ = true;
  return true;
}

void MissionExecutor::advancePastCurrentWaypoint(double now_s)
{
  if (!plan_) {
    state_ = ExecutorState::Succeeded;
    return;
  }
  // Move cursor past the completed leg (or single active waypoint).
  const size_t step = active_leg_indices_.empty() ? 1 : active_leg_indices_.size();
  order_cursor_ += step;
  active_leg_indices_.clear();
  active_leg_poses_.clear();
  active_leg_subindex_ = 0;

  if (order_cursor_ < traversal_order_.size()) {
    updatePublishedPathForPlan();
    startNextLegFromCursor(now_s);
  } else {
    handleSequenceComplete(now_s);
  }
}

void MissionExecutor::handleSequenceComplete(double now_s)
{
  if (!plan_) {
    state_ = ExecutorState::Succeeded;
    return;
  }
  const bool should_repeat = (plan_->repeat_count == 0) || (loop_iteration_ < plan_->repeat_count);
  if (should_repeat && plan_->loop_mode != LoopMode::None) {
    ++loop_iteration_;
    if (plan_->loop_mode == LoopMode::PingPong) {
      ping_pong_reversed_ = !ping_pong_reversed_;
    }
    buildTraversalOrder();
    order_cursor_ = (plan_->loop_mode == LoopMode::PingPong && traversal_order_.size() > 1) ? 1 : 0;
    updatePublishedPathForPlan();
    startNextLegFromCursor(now_s);
    return;
  }

  switch (plan_->on_complete) {
    case OnCompleteAction::Idle:
      state_ = ExecutorState::Succeeded;
      need_send_ = false;
      return;

    case OnCompleteAction::Hold: {
        const size_t last_idx = traversal_order_.empty() ? 0 : traversal_order_.back();
        const Pose anchor = last_idx < projected_waypoints_.size() ?
          projected_waypoints_[last_idx] : (boat_pose_ ? *boat_pose_ : Pose{});
        enterHold(
          anchor, 0.0, plan_->default_hold_type, plan_->default_hold_radius_m,
          std::nullopt, true, now_s);
        return;
      }

    case OnCompleteAction::RtlHome: {
        std::string err;
        if (!home_ || !startDirectRtl(*home_, plan_->default_speed_mps, now_s, err)) {
          state_ = ExecutorState::Failed;
          error_message_ = err.empty() ? "home_position_unavailable" : err;
        }
        return;
      }

    case OnCompleteAction::RtlPoint: {
        std::string err;
        if (!plan_->rtl_target ||
          !startDirectRtl(*plan_->rtl_target, plan_->default_speed_mps, now_s, err))
        {
          state_ = ExecutorState::Failed;
          error_message_ = err.empty() ? "rtl_target_missing" : err;
        }
        return;
      }

    case OnCompleteAction::BacktrackRtl: {
        std::string err;
        if (!startBacktrackRtl(plan_->default_speed_mps, now_s, err)) {
          state_ = ExecutorState::Failed;
          error_message_ = err;
        }
        return;
      }
  }
}

void MissionExecutor::requestStopAndTransition(PendingTransition next, double /*now_s*/)
{
  pending_transition_ = next;
  need_send_ = false;
}

void MissionExecutor::applyPendingTransition(double now_s)
{
  const PendingTransition next = pending_transition_;
  pending_transition_ = PendingTransition::None;
  switch (next) {
    case PendingTransition::None:
      return;

    case PendingTransition::StartPlan:
      startMissionOrReady(now_s);
      return;

    case PendingTransition::StartNextLeg:
      updatePublishedPathForPlan();
      startNextLegFromCursor(now_s);
      return;

    case PendingTransition::Pause:
      state_ = ExecutorState::Paused;
      need_send_ = false;
      return;

    case PendingTransition::Abort:
      state_ = ExecutorState::Cleared;
      need_send_ = false;
      return;

    case PendingTransition::Estop:
      state_ = ExecutorState::Estop;
      need_send_ = false;
      return;

    case PendingTransition::Skip:
      advancePastCurrentWaypoint(now_s);
      return;

    case PendingTransition::RtlHome: {
        std::string err;
        if (!home_ || !startDirectRtl(*home_, pending_rtl_speed_, now_s, err)) {
          state_ = ExecutorState::Failed;
          error_message_ = err.empty() ? "home_position_unavailable" : err;
        }
        return;
      }

    case PendingTransition::RtlPoint: {
        std::string err;
        if (!pending_rtl_target_ ||
          !startDirectRtl(*pending_rtl_target_, pending_rtl_speed_, now_s, err))
        {
          state_ = ExecutorState::Failed;
          error_message_ = err.empty() ? "rtl_target_missing" : err;
        }
        return;
      }

    case PendingTransition::BacktrackRtl: {
        std::string err;
        if (!startBacktrackRtl(pending_rtl_speed_, now_s, err)) {
          state_ = ExecutorState::Failed;
          error_message_ = err;
        }
        return;
      }
  }
}

CommandOutcome MissionExecutor::handleCommand(const MissionCommand & cmd, double now_s)
{
  CommandOutcome outcome;
  if (state_ == ExecutorState::Estop && cmd.command != CommandType::ClearEstop) {
    outcome.errors.push_back({-1, "estop", "estop_active; send clear_estop first"});
    return outcome;
  }

  switch (cmd.command) {
    case CommandType::ClearEstop:
      if (state_ == ExecutorState::Estop) {
        state_ = ExecutorState::WaitingMission;
        error_message_.clear();
      }
      outcome.ok = true;
      return outcome;

    case CommandType::Estop:
      ++revision_;
      plan_.reset();
      resetMissionRuntime();
      published_path_.clear();
      clear_pending_ = true;
      if (actionInFlight()) {
        requestStopAndTransition(PendingTransition::Estop, now_s);
      } else {
        pending_transition_ = PendingTransition::None;
        state_ = ExecutorState::Estop;
      }
      outcome.ok = true;
      return outcome;

    case CommandType::Abort:
      ++revision_;
      plan_.reset();
      resetMissionRuntime();
      published_path_.clear();
      clear_pending_ = true;
      if (actionInFlight()) {
        requestStopAndTransition(PendingTransition::Abort, now_s);
      } else {
        pending_transition_ = PendingTransition::None;
        state_ = ExecutorState::Cleared;
      }
      outcome.ok = true;
      return outcome;

    case CommandType::Start:
      if (state_ != ExecutorState::Ready) {
        outcome.errors.push_back({-1, "command", "mission is not in READY state"});
        return outcome;
      }
      startNextLegFromCursor(now_s);
      outcome.ok = true;
      return outcome;

    case CommandType::Pause:
      if (state_ == ExecutorState::Paused) {
        outcome.ok = true;
        return outcome;
      }
      if (!isActiveNavigationState(state_) && state_ != ExecutorState::Holding) {
        outcome.errors.push_back({-1, "command", "no active mission to pause"});
        return outcome;
      }
      if (state_ == ExecutorState::Holding || state_ == ExecutorState::HoldReturning) {
        hold_elapsed_before_pause_s_ += std::max(0.0, now_s - hold_started_s_);
        clearDirectHoldState();
        resume_state_ = ExecutorState::Holding;
      } else if (state_ == ExecutorState::Navigating) {
        order_cursor_ += active_leg_subindex_;
        active_leg_indices_.clear();
        active_leg_poses_.clear();
        active_leg_subindex_ = 0;
        resume_state_ = ExecutorState::Navigating;
      } else {
        resume_state_ = state_;
      }
      if (actionInFlight()) {
        requestStopAndTransition(PendingTransition::Pause, now_s);
      } else {
        state_ = ExecutorState::Paused;
        need_send_ = false;
      }
      outcome.ok = true;
      return outcome;

    case CommandType::Resume:
      if (state_ == ExecutorState::Holding && hold_duration_s_ == 0.0) {
        if (hold_is_terminal_) {
          state_ = ExecutorState::Succeeded;
        } else {
          advancePastCurrentWaypoint(now_s);
        }
        outcome.ok = true;
        return outcome;
      }
      if (state_ != ExecutorState::Paused) {
        outcome.errors.push_back({-1, "command", "mission is not PAUSED or indefinitely HOLDING"});
        return outcome;
      }
      if (resume_state_ == ExecutorState::Holding) {
        hold_started_s_ = now_s;
        state_ = ExecutorState::Holding;
        need_send_ = false;
      } else if (resume_state_ == ExecutorState::Orbiting) {
        buildOrbitLapPoses(orbit_center_, orbit_radius_m_, orbit_dir_);
        published_path_ = orbit_lap_poses_;
        state_ = ExecutorState::Orbiting;
        desired_send_kind_ = NavActionKind::SendThroughPoses;
        need_send_ = true;
      } else if (resume_state_ == ExecutorState::Returning) {
        state_ = ExecutorState::Returning;
        desired_send_kind_ = rtl_use_through_ ?
          NavActionKind::SendThroughPoses : NavActionKind::SendToPose;
        need_send_ = true;
      } else {
        startNextLegFromCursor(now_s);
      }
      outcome.ok = true;
      return outcome;

    case CommandType::Skip:
      if (!plan_) {
        outcome.errors.push_back({-1, "command", "no active mission to skip"});
        return outcome;
      }
      if (state_ == ExecutorState::Holding || state_ == ExecutorState::Paused ||
        state_ == ExecutorState::Ready)
      {
        if (hold_is_terminal_) {
          state_ = ExecutorState::Succeeded;
        } else {
          advancePastCurrentWaypoint(now_s);
        }
        outcome.ok = true;
        return outcome;
      }
      if (state_ == ExecutorState::Navigating || state_ == ExecutorState::Spinning ||
        state_ == ExecutorState::HoldReturning || state_ == ExecutorState::Orbiting)
      {
        clearDirectHoldState();
        if (state_ == ExecutorState::Navigating && !active_leg_indices_.empty()) {
          // Skip only the current waypoint within the leg.
          order_cursor_ += active_leg_subindex_ + 1;
          active_leg_indices_.clear();
          active_leg_poses_.clear();
          active_leg_subindex_ = 0;
          if (actionInFlight()) {
            requestStopAndTransition(PendingTransition::StartNextLeg, now_s);
          } else {
            updatePublishedPathForPlan();
            startNextLegFromCursor(now_s);
          }
        } else if (actionInFlight()) {
          requestStopAndTransition(PendingTransition::Skip, now_s);
        } else {
          advancePastCurrentWaypoint(now_s);
        }
        outcome.ok = true;
        return outcome;
      }
      outcome.errors.push_back({-1, "command", "cannot skip in current state"});
      return outcome;

    case CommandType::RtlHome: {
        if (!origin_) {
          outcome.errors.push_back({-1, "origin", "origin_unavailable"});
          return outcome;
        }
        if (!home_) {
          outcome.errors.push_back({-1, "home", "home_position_unavailable"});
          return outcome;
        }
        const auto errs = validatePointGeofence(*home_, *origin_, config_.validation, -1, "home");
        if (!errs.empty()) {
          outcome.errors = errs;
          return outcome;
        }
        pending_rtl_speed_ = cmd.speed_mps;
        if (actionInFlight()) {
          requestStopAndTransition(PendingTransition::RtlHome, now_s);
        } else {
          std::string err;
          if (!startDirectRtl(*home_, cmd.speed_mps, now_s, err)) {
            outcome.errors.push_back({-1, "rtl_home", err});
            return outcome;
          }
        }
        outcome.ok = true;
        return outcome;
      }

    case CommandType::RtlPoint: {
        if (!origin_) {
          outcome.errors.push_back({-1, "origin", "origin_unavailable"});
          return outcome;
        }
        if (!cmd.rtl_target) {
          outcome.errors.push_back({-1, "rtl_target", "required for rtl_point"});
          return outcome;
        }
        const auto errs = validatePointGeofence(
          *cmd.rtl_target, *origin_, config_.validation, -1, "rtl_target");
        if (!errs.empty()) {
          outcome.errors = errs;
          return outcome;
        }
        pending_rtl_target_ = *cmd.rtl_target;
        pending_rtl_speed_ = cmd.speed_mps;
        if (actionInFlight()) {
          requestStopAndTransition(PendingTransition::RtlPoint, now_s);
        } else {
          std::string err;
          if (!startDirectRtl(*cmd.rtl_target, cmd.speed_mps, now_s, err)) {
            outcome.errors.push_back({-1, "rtl_point", err});
            return outcome;
          }
        }
        outcome.ok = true;
        return outcome;
      }

    case CommandType::BacktrackRtl: {
        if (!origin_) {
          outcome.errors.push_back({-1, "origin", "origin_unavailable"});
          return outcome;
        }
        if (!home_ && breadcrumbs_.empty()) {
          outcome.errors.push_back({-1, "home", "home_position_and_breadcrumbs_unavailable"});
          return outcome;
        }
        pending_rtl_speed_ = cmd.speed_mps;
        if (actionInFlight()) {
          requestStopAndTransition(PendingTransition::BacktrackRtl, now_s);
        } else {
          std::string err;
          if (!startBacktrackRtl(cmd.speed_mps, now_s, err)) {
            outcome.errors.push_back({-1, "backtrack_rtl", err});
            return outcome;
          }
        }
        outcome.ok = true;
        return outcome;
      }
  }
  return outcome;
}

bool MissionExecutor::costmapBoundsEnabled() const
{
  return boat_pose_.has_value() &&
         std::isfinite(config_.global_costmap_half_width_m) &&
         std::isfinite(config_.global_costmap_half_height_m) &&
         config_.global_costmap_half_width_m > 0.0 &&
         config_.global_costmap_half_height_m > 0.0;
}

bool MissionExecutor::isPoseWithinCostmap(
  const Pose & pose, double & dx_out, double & dy_out,
  double & lim_x_out, double & lim_y_out) const
{
  if (!boat_pose_) {
    dx_out = dy_out = lim_x_out = lim_y_out = 0.0;
    return true;
  }
  const double margin = std::isfinite(config_.costmap_bounds_margin_m) ?
    std::max(0.0, config_.costmap_bounds_margin_m) : 0.0;
  lim_x_out = std::max(0.0, config_.global_costmap_half_width_m - margin);
  lim_y_out = std::max(0.0, config_.global_costmap_half_height_m - margin);
  dx_out = pose.east - boat_pose_->east;
  dy_out = pose.north - boat_pose_->north;
  return std::abs(dx_out) <= lim_x_out && std::abs(dy_out) <= lim_y_out;
}

std::string MissionExecutor::formatOutOfBoundsError(
  const std::string & label, double dx, double dy, double lim_x, double lim_y) const
{
  std::ostringstream oss;
  oss.imbue(std::locale::classic());
  oss << std::fixed << std::setprecision(1)
      << "goal_outside_costmap: " << label << " offset ("
      << dx << ", " << dy << ")m exceeds rolling costmap +/-("
      << lim_x << ", " << lim_y << ")m";
  return oss.str();
}

double MissionExecutor::remainingHoldSeconds(double now_s) const
{
  if (hold_duration_s_ <= 0.0) {
    return 0.0;
  }
  const double elapsed = hold_elapsed_before_pause_s_ +
    (state_ == ExecutorState::Paused ? 0.0 : std::max(0.0, now_s - hold_started_s_));
  return std::max(0.0, hold_duration_s_ - elapsed);
}

double MissionExecutor::currentHoldDistance() const
{
  if (!boat_pose_) {
    return 0.0;
  }
  return std::hypot(boat_pose_->east - hold_anchor_.east, boat_pose_->north - hold_anchor_.north);
}

double MissionExecutor::effectiveHoldTriggerRadius() const
{
  return std::max(hold_radius_m_, config_.hold_min_trigger_radius_m);
}

double MissionExecutor::effectiveHoldStopRadius() const
{
  const double trigger_r = effectiveHoldTriggerRadius();
  return std::min(config_.hold_stop_radius_m, config_.hold_stop_ratio_of_trigger * trigger_r);
}

void MissionExecutor::clearDirectHoldState()
{
  hold_sub_mode_ = HoldSubMode::None;
  settle_next_mode_ = HoldSubMode::None;
  hold_align_for_reverse_ = false;
  settle_wait_attitude_ = false;
  settle_min_until_s_ = 0.0;
  submode_started_s_ = 0.0;
  reverse_started_s_ = 0.0;
  reverse_min_dist_m_ = 0.0;
  reverse_progress_stamp_s_ = 0.0;
  reverse_progress_dist_m_ = 0.0;
  reverse_cmd_u_ = 0.0;
  has_last_direct_cmd_s_ = false;
  reverse_realign_count_ = 0;
}

void MissionExecutor::startReverseApproach(double now_s)
{
  hold_sub_mode_ = HoldSubMode::ReverseApproach;
  submode_started_s_ = now_s;
  reverse_started_s_ = now_s;
  const double dist = currentHoldDistance();
  reverse_min_dist_m_ = dist;
  reverse_progress_stamp_s_ = now_s;
  reverse_progress_dist_m_ = dist;
  reverse_cmd_u_ = 0.0;
  has_last_direct_cmd_s_ = false;
  reverse_entry_trip_seq_ = reverse_guard_.trip_seq;
  if (boat_pose_) {
    hold_ref_yaw_rad_ = boat_pose_->yaw;
  }
}

void MissionExecutor::startSettling(
  double now_s, double min_duration_s, bool wait_attitude, HoldSubMode next_mode)
{
  hold_sub_mode_ = HoldSubMode::Settling;
  submode_started_s_ = now_s;
  settle_min_until_s_ = now_s + std::max(0.0, min_duration_s);
  settle_wait_attitude_ = wait_attitude;
  settle_next_mode_ = next_mode;
  reverse_cmd_u_ = 0.0;
  has_last_direct_cmd_s_ = false;
}

void MissionExecutor::escalateHoldToNav2Fallback(double /*now_s*/)
{
  clearDirectHoldState();
  if (costmapBoundsEnabled()) {
    double dx = 0.0, dy = 0.0, lim_x = 0.0, lim_y = 0.0;
    if (!isPoseWithinCostmap(hold_anchor_, dx, dy, lim_x, lim_y)) {
      error_message_ = formatOutOfBoundsError("hold_anchor", dx, dy, lim_x, lim_y);
      state_ = ExecutorState::Failed;
      need_send_ = false;
      desired_send_kind_ = NavActionKind::None;
      return;
    }
  }
  state_ = ExecutorState::HoldReturning;
  hold_sub_mode_ = HoldSubMode::Nav2Fallback;
  desired_hold_goal_checker_ = true;
  desired_send_kind_ = NavActionKind::SendToPose;
  need_send_ = true;
}

void MissionExecutor::enterDirectHoldReturn(double now_s)
{
  clearDirectHoldState();
  state_ = ExecutorState::HoldReturning;
  need_send_ = false;
  desired_send_kind_ = NavActionKind::None;
  desired_hold_goal_checker_ = true;

  if (!boat_pose_) {
    escalateHoldToNav2Fallback(now_s);
    return;
  }

  const double dist = currentHoldDistance();
  const double bearing = std::atan2(
    hold_anchor_.north - boat_pose_->north, hold_anchor_.east - boat_pose_->east);
  const double alpha_fwd = wrapAngle(bearing - boat_pose_->yaw);
  const double alpha_rev = wrapAngle(bearing - (boat_pose_->yaw + kPi));

  const bool guard_allows_reverse =
    !reverse_guard_.received ||
    (reverse_guard_.enabled && reverse_guard_.cooldown_remaining_s <= 0.0 &&
    reverse_guard_.attitude_settled &&
    reverse_guard_.blocked_reason != "disabled" &&
    reverse_guard_.blocked_reason != "baseline_invalid" &&
    reverse_guard_.blocked_reason != "odom_invalid");

  const bool can_reverse = config_.hold_reverse_enabled &&
    dist <= config_.hold_reverse_max_distance_m && guard_allows_reverse;

  const bool prefer_reverse = can_reverse &&
    (std::abs(alpha_rev) <= config_.hold_reverse_cone_rad ||
    (hold_target_yaw_rad_.has_value() && (std::abs(alpha_rev) + 0.15 < std::abs(alpha_fwd))));

  if (prefer_reverse) {
    if (std::abs(alpha_rev) <= config_.hold_align_enter_rad) {
      startReverseApproach(now_s);
    } else {
      hold_sub_mode_ = HoldSubMode::SpinToAlign;
      hold_align_for_reverse_ = true;
      submode_started_s_ = now_s;
    }
  } else {
    if (std::abs(alpha_fwd) <= config_.hold_align_enter_rad) {
      hold_sub_mode_ = HoldSubMode::ForwardApproach;
      submode_started_s_ = now_s;
    } else {
      hold_sub_mode_ = HoldSubMode::SpinToAlign;
      hold_align_for_reverse_ = false;
      submode_started_s_ = now_s;
    }
  }
}

void MissionExecutor::completeDirectHoldReturn(double now_s)
{
  clearDirectHoldState();
  hold_return_retries_ = 0;
  hold_grace_until_s_ = now_s + config_.hold_post_return_grace_s;
  if (!hold_is_terminal_ && hold_duration_s_ > 0.0 && hold_timer_started_ &&
    remainingHoldSeconds(now_s) <= 0.0)
  {
    advancePastCurrentWaypoint(now_s);
    return;
  }
  const bool enough_time_to_respin = hold_is_terminal_ || hold_duration_s_ <= 0.0 ||
    remainingHoldSeconds(now_s) > config_.hold_min_remaining_to_respin_s;
  if (enough_time_to_respin && hold_target_yaw_rad_ && boat_pose_) {
    const double delta = wrapAngle(*hold_target_yaw_rad_ - boat_pose_->yaw);
    if (std::abs(delta) > config_.heading_tolerance_rad) {
      state_ = ExecutorState::Spinning;
      desired_send_kind_ = NavActionKind::SendSpin;
      desired_spin_delta_rad_ = delta;
      need_send_ = true;
      return;
    }
  }
  state_ = ExecutorState::Holding;
  need_send_ = false;
  desired_send_kind_ = NavActionKind::None;
}

DirectHoldCommand MissionExecutor::computeDirectHoldCommand(double now_s)
{
  DirectHoldCommand out;
  if (!isDirectHoldActive() || pending_transition_ != PendingTransition::None) {
    return out;
  }
  out.active = true;

  // Guard against stale /odom: immediately zero velocity and revoke reverse permit.
  if (!boat_pose_ || !has_last_odom_s_ || !std::isfinite(now_s) ||
    (now_s - last_odom_s_) > config_.hold_odom_timeout_s)
  {
    reverse_cmd_u_ = 0.0;
    return out;
  }

  // Global hold-timer expiry check during direct hold.
  if (!hold_is_terminal_ && hold_duration_s_ > 0.0 && hold_timer_started_ &&
    remainingHoldSeconds(now_s) <= 0.0)
  {
    clearDirectHoldState();
    advancePastCurrentWaypoint(now_s);
    out.active = false;
    return out;
  }

  const double dist = currentHoldDistance();
  const double stop_r = effectiveHoldStopRadius();
  if (dist <= stop_r) {
    completeDirectHoldReturn(now_s);
    out.active = false;
    return out;
  }

  // Obstacle STOP escalation from collision_monitor.
  if (collision_stop_active_ &&
    (now_s - collision_stop_since_s_) >= config_.hold_collision_stop_timeout_s)
  {
    if (hold_sub_mode_ == HoldSubMode::ReverseApproach) {
      startSettling(now_s, config_.hold_spin_to_reverse_settle_s, false, HoldSubMode::SpinToAlign);
      return out;
    }
    escalateHoldToNav2Fallback(now_s);
    out.active = false;
    return out;
  }

  const double bearing = std::atan2(
    hold_anchor_.north - boat_pose_->north, hold_anchor_.east - boat_pose_->east);
  const double dt = has_last_direct_cmd_s_ ?
    std::clamp(now_s - last_direct_cmd_s_, 0.005, 0.25) : 0.05;
  last_direct_cmd_s_ = now_s;
  has_last_direct_cmd_s_ = true;

  switch (hold_sub_mode_) {
    case HoldSubMode::SpinToAlign: {
        if ((now_s - submode_started_s_) > config_.spin_time_allowance_s) {
          escalateHoldToNav2Fallback(now_s);
          out.active = false;
          return out;
        }
        const double target_yaw = hold_align_for_reverse_ ? wrapAngle(bearing - kPi) : bearing;
        const double err = wrapAngle(target_yaw - boat_pose_->yaw);
        if (std::abs(err) <= config_.hold_align_exit_rad) {
          if (hold_align_for_reverse_) {
            startSettling(
              now_s, config_.hold_spin_to_reverse_settle_s, false, HoldSubMode::ReverseApproach);
          } else {
            hold_sub_mode_ = HoldSubMode::ForwardApproach;
            submode_started_s_ = now_s;
          }
          return out;
        }
        const double rate = std::clamp(
          1.2 * std::abs(err), config_.hold_spin_min_rate_radps, config_.hold_spin_max_rate_radps);
        out.angular_z_radps = (err >= 0.0) ? rate : -rate;
        return out;
      }

    case HoldSubMode::Settling: {
        const bool min_done = now_s >= settle_min_until_s_ - 1e-6;
        const bool att_done = !settle_wait_attitude_ || reverse_guard_.attitude_settled ||
          (now_s - submode_started_s_) >= 6.0;
        if (min_done && att_done) {
          if (settle_next_mode_ == HoldSubMode::ReverseApproach) {
            const bool guard_ok = !reverse_guard_.received ||
              (reverse_guard_.enabled && reverse_guard_.cooldown_remaining_s <= 0.0 &&
              reverse_guard_.attitude_settled &&
              reverse_guard_.blocked_reason != "disabled" &&
              reverse_guard_.blocked_reason != "baseline_invalid");
            if (guard_ok && config_.hold_reverse_enabled &&
              dist <= config_.hold_reverse_max_distance_m)
            {
              startReverseApproach(now_s);
            } else {
              hold_sub_mode_ = HoldSubMode::SpinToAlign;
              hold_align_for_reverse_ = false;
              submode_started_s_ = now_s;
            }
          } else {
            hold_sub_mode_ = HoldSubMode::SpinToAlign;
            hold_align_for_reverse_ = false;
            submode_started_s_ = now_s;
          }
        }
        return out;
      }

    case HoldSubMode::ReverseApproach: {
        // Check reverse guard trip or hard block from fcu_bridge.
        const bool guard_tripped =
          reverse_guard_.trip_seq > reverse_entry_trip_seq_ ||
          reverse_guard_.blocked_reason == "reverse_attitude_limit" ||
          reverse_guard_.blocked_reason == "reverse_rpm_limit" ||
          reverse_guard_.blocked_reason == "reverse_pwm_limit" ||
          reverse_guard_.blocked_reason == "baseline_invalid" ||
          reverse_guard_.blocked_reason == "disabled";
        if (guard_tripped) {
          startSettling(now_s, config_.hold_trip_settle_min_s, true, HoldSubMode::SpinToAlign);
          return out;
        }

        // Closest-point-of-approach stop: anchor crossed ahead of bow (d_along >= 0).
        const double d_along =
          (hold_anchor_.east - boat_pose_->east) * std::cos(boat_pose_->yaw) +
          (hold_anchor_.north - boat_pose_->north) * std::sin(boat_pose_->yaw);
        if (d_along >= 0.0) {
          startSettling(now_s, config_.hold_spin_to_reverse_settle_s, false, HoldSubMode::SpinToAlign);
          return out;
        }

        // Divergence / duration / stall watchdog against headwind or current > max reverse speed.
        reverse_min_dist_m_ = std::min(reverse_min_dist_m_, dist);
        const bool diverged = dist > (reverse_min_dist_m_ + config_.hold_reverse_diverge_margin_m);
        const bool timed_out = (now_s - reverse_started_s_) >= config_.hold_reverse_max_duration_s;
        bool stalled = false;
        if ((now_s - reverse_progress_stamp_s_) >= config_.hold_reverse_stall_window_s) {
          if ((reverse_progress_dist_m_ - dist) < config_.hold_reverse_stall_min_progress_m) {
            stalled = true;
          } else {
            reverse_progress_stamp_s_ = now_s;
            reverse_progress_dist_m_ = dist;
          }
        }
        if (diverged || timed_out || stalled) {
          startSettling(now_s, config_.hold_spin_to_reverse_settle_s, false, HoldSubMode::SpinToAlign);
          return out;
        }

        // Heading realignment check (suppressed near anchor < 1.2 m to avoid stop-spin-reverse chatter).
        const double alpha_rev = wrapAngle(bearing - (boat_pose_->yaw + kPi));
        if (dist >= config_.hold_reverse_no_realign_dist_m &&
          std::abs(alpha_rev) > config_.hold_reverse_realign_rad)
        {
          if (reverse_realign_count_ < config_.hold_reverse_max_realigns) {
            ++reverse_realign_count_;
            hold_sub_mode_ = HoldSubMode::SpinToAlign;
            hold_align_for_reverse_ = true;
            submode_started_s_ = now_s;
            reverse_cmd_u_ = 0.0;
          } else {
            startSettling(
              now_s, config_.hold_spin_to_reverse_settle_s, false, HoldSubMode::SpinToAlign);
          }
          return out;
        }

        const double target_mag = std::clamp(
          0.18 * dist, config_.hold_reverse_min_speed_mps, config_.hold_reverse_max_speed_mps);
        const double target_u = -target_mag;
        const double max_step = config_.hold_reverse_max_accel_mps2 * dt;
        reverse_cmd_u_ += std::clamp(target_u - reverse_cmd_u_, -max_step, max_step);
        reverse_cmd_u_ = std::clamp(reverse_cmd_u_, -config_.hold_reverse_max_speed_mps, 0.0);

        const double yaw_err = wrapAngle(hold_ref_yaw_rad_ - boat_pose_->yaw);
        out.publish_reverse_permit = true;
        out.linear_x_mps = reverse_cmd_u_;
        out.angular_z_radps = std::clamp(0.4 * yaw_err, -0.10, 0.10);
        return out;
      }

    case HoldSubMode::ForwardApproach: {
        if (dist > config_.hold_direct_max_distance_m + 1.5) {
          escalateHoldToNav2Fallback(now_s);
          out.active = false;
          return out;
        }
        const double alpha_fwd = wrapAngle(bearing - boat_pose_->yaw);
        if (dist >= config_.hold_reverse_no_realign_dist_m && std::abs(alpha_fwd) > 0.65) {
          hold_sub_mode_ = HoldSubMode::SpinToAlign;
          hold_align_for_reverse_ = false;
          submode_started_s_ = now_s;
          return out;
        }
        const double speed_scale = std::clamp(1.0 - 0.5 * std::abs(alpha_fwd), 0.35, 1.0);
        const double target_u = std::clamp(
          0.30 * dist, config_.hold_forward_min_speed_mps, config_.hold_forward_max_speed_mps) *
          speed_scale;
        out.linear_x_mps = std::max(config_.hold_forward_min_speed_mps * 0.75, target_u);
        out.angular_z_radps = std::clamp(0.8 * alpha_fwd, -0.25, 0.25);
        return out;
      }

    default:
      out.active = false;
      return out;
  }
}

void MissionExecutor::tick(double now_s)
{
  // Enforce global hold countdown expiry across ALL non-terminal hold-related states.
  if (pending_transition_ == PendingTransition::None &&
    !hold_is_terminal_ && hold_duration_s_ > 0.0 && hold_timer_started_ &&
    (state_ == ExecutorState::Holding || state_ == ExecutorState::HoldReturning ||
    state_ == ExecutorState::Spinning) &&
    remainingHoldSeconds(now_s) <= 0.0)
  {
    clearDirectHoldState();
    if (actionInFlight()) {
      requestStopAndTransition(PendingTransition::Skip, now_s);
    } else {
      advancePastCurrentWaypoint(now_s);
    }
    return;
  }

  if (state_ == ExecutorState::Holding && pending_transition_ == PendingTransition::None) {
    if (hold_type_ == HoldType::StationKeep && boat_pose_) {
      const double dist = currentHoldDistance();
      const double trigger_r = effectiveHoldTriggerRadius();
      const bool too_little_time_left = !hold_is_terminal_ && hold_duration_s_ > 0.0 &&
        remainingHoldSeconds(now_s) < config_.hold_min_remaining_to_return_s;
      const bool in_grace = now_s < hold_grace_until_s_ && dist <= (trigger_r + 1.0);
      if (dist > trigger_r && !too_little_time_left && !in_grace) {
        if (config_.enable_direct_hold_control && dist <= config_.hold_direct_max_distance_m) {
          enterDirectHoldReturn(now_s);
        } else {
          escalateHoldToNav2Fallback(now_s);
        }
      }
    }
  } else if (state_ == ExecutorState::Orbiting && pending_transition_ == PendingTransition::None) {
    if (orbit_target_s_ > 0.0 && (now_s - orbit_started_s_) >= orbit_target_s_) {
      if (actionInFlight()) {
        requestStopAndTransition(PendingTransition::Skip, now_s);
      } else {
        advancePastCurrentWaypoint(now_s);
      }
    }
  }
}

NavDirective MissionExecutor::nextDirective()
{
  if (clear_pending_) {
    return {NavActionKind::ClearAll, {}, {}, 0.0, 0.0, false};
  }
  if (actionInFlight()) {
    const bool wants_cancel =
      pending_transition_ != PendingTransition::None ||
      state_ == ExecutorState::Cleared ||
      state_ == ExecutorState::Estop;
    if (wants_cancel && action_accepted_ && !cancel_requested_) {
      return {NavActionKind::CancelActive, {}, {}, 0.0, 0.0, false};
    }
    return {};
  }
  if (!need_send_) {
    return {};
  }

  NavDirective d;
  d.kind = desired_send_kind_;
  d.use_hold_goal_checker = desired_hold_goal_checker_;

  switch (desired_send_kind_) {
    case NavActionKind::SendThroughPoses:
      if (state_ == ExecutorState::Orbiting) {
        d.poses = orbit_lap_poses_;
      } else if (state_ == ExecutorState::Returning) {
        d.poses = rtl_poses_;
      } else {
        d.poses = active_leg_poses_;
      }
      return d;

    case NavActionKind::SendToPose:
      if (state_ == ExecutorState::HoldReturning) {
        d.target_pose = hold_anchor_;
        if (boat_pose_) {
          const double dx = hold_anchor_.east - boat_pose_->east;
          const double dy = hold_anchor_.north - boat_pose_->north;
          if (std::hypot(dx, dy) > 1e-3) {
            d.target_pose.yaw = std::atan2(dy, dx);
          }
        }
      } else if (state_ == ExecutorState::Returning && !rtl_poses_.empty()) {
        d.target_pose = rtl_poses_.back();
      } else if (!active_leg_poses_.empty()) {
        d.target_pose = active_leg_poses_.front();
      }
      return d;

    case NavActionKind::SendSpin:
      d.spin_delta_rad = desired_spin_delta_rad_;
      d.spin_time_allowance_s = config_.spin_time_allowance_s;
      return d;

    default:
      return {};
  }
}

void MissionExecutor::onActionSent()
{
  action_sent_ = true;
  action_accepted_ = false;
  cancel_requested_ = false;
  need_send_ = false;
  last_sent_token_ = ++dispatch_token_;
}

void MissionExecutor::onActionAccepted()
{
  action_accepted_ = true;
}

void MissionExecutor::onCancelRequested()
{
  cancel_requested_ = true;
}

void MissionExecutor::onCancelFailed()
{
  cancel_requested_ = false;
}

void MissionExecutor::onClearSent()
{
  clear_pending_ = false;
}

void MissionExecutor::onNavFeedback(int poses_remaining)
{
  if (state_ != ExecutorState::Navigating || active_leg_indices_.empty() || poses_remaining <= 0) {
    return;
  }
  const size_t total = active_leg_indices_.size();
  const size_t clamped = std::min(total, static_cast<size_t>(poses_remaining));
  const size_t sub = total - clamped;
  if (sub > active_leg_subindex_) {
    active_leg_subindex_ = sub;
  }
}

void MissionExecutor::onActionFinished(ActionResult result, double now_s)
{
  action_sent_ = false;
  action_accepted_ = false;
  cancel_requested_ = false;

  if (pending_transition_ != PendingTransition::None) {
    applyPendingTransition(now_s);
    return;
  }

  if (result == ActionResult::Rejected) {
    // Nav2 lifecycle may not be active yet; retry sending on next tick.
    if (isActiveNavigationState(state_)) {
      need_send_ = true;
    }
    return;
  }

  if (result == ActionResult::Canceled) {
    if (state_ != ExecutorState::Cleared && state_ != ExecutorState::Estop &&
      state_ != ExecutorState::Paused)
    {
      state_ = ExecutorState::Paused;
    }
    return;
  }

  if (result == ActionResult::Aborted) {
    if (state_ == ExecutorState::HoldReturning) {
      clearDirectHoldState();
      if (!hold_is_terminal_ && hold_duration_s_ > 0.0 && hold_timer_started_ &&
        remainingHoldSeconds(now_s) <= 0.0)
      {
        advancePastCurrentWaypoint(now_s);
        return;
      }
      ++hold_return_retries_;
      if (hold_return_retries_ <= config_.max_hold_return_retries) {
        state_ = ExecutorState::Holding;
        need_send_ = false;
        return;
      }
      state_ = ExecutorState::Failed;
      error_message_ = "hold_return_aborted";
      return;
    }
    if (state_ == ExecutorState::Spinning) {
      if (boat_pose_ && hold_target_yaw_rad_ &&
        std::abs(wrapAngle(*hold_target_yaw_rad_ - boat_pose_->yaw)) <= config_.heading_tolerance_rad)
      {
        state_ = ExecutorState::Holding;
        hold_started_s_ = now_s;
        return;
      }
      state_ = ExecutorState::Failed;
      error_message_ = "spin_aborted";
      return;
    }
    state_ = ExecutorState::Failed;
    error_message_ = "nav2_aborted";
    return;
  }

  // ActionResult::Succeeded
  switch (state_) {
    case ExecutorState::Navigating: {
        const size_t terminal_wp = active_leg_indices_.empty() ?
          (order_cursor_ < traversal_order_.size() ? traversal_order_[order_cursor_] : 0) :
          active_leg_indices_.back();
        enterWaypointAction(terminal_wp, now_s);
        return;
      }

    case ExecutorState::Spinning:
      if (!hold_timer_started_) {
        hold_started_s_ = now_s;
        hold_timer_started_ = true;
      }
      state_ = ExecutorState::Holding;
      need_send_ = false;
      return;

    case ExecutorState::HoldReturning:
      clearDirectHoldState();
      hold_return_retries_ = 0;
      hold_grace_until_s_ = now_s + config_.hold_post_return_grace_s;
      if (!hold_is_terminal_ && hold_duration_s_ > 0.0 && hold_timer_started_ &&
        remainingHoldSeconds(now_s) <= 0.0)
      {
        advancePastCurrentWaypoint(now_s);
        return;
      }
      if (hold_target_yaw_rad_ && boat_pose_) {
        const bool enough_time_to_respin = !config_.enable_direct_hold_control ||
          hold_is_terminal_ || hold_duration_s_ <= 0.0 ||
          remainingHoldSeconds(now_s) > config_.hold_min_remaining_to_respin_s;
        const double delta = wrapAngle(*hold_target_yaw_rad_ - boat_pose_->yaw);
        if (enough_time_to_respin && std::abs(delta) > config_.heading_tolerance_rad) {
          state_ = ExecutorState::Spinning;
          desired_send_kind_ = NavActionKind::SendSpin;
          desired_spin_delta_rad_ = delta;
          need_send_ = true;
          return;
        }
      }
      state_ = ExecutorState::Holding;
      need_send_ = false;
      return;

    case ExecutorState::Orbiting: {
        ++orbit_laps_completed_;
        const bool laps_done = orbit_target_laps_ > 0 && orbit_laps_completed_ >= orbit_target_laps_;
        const bool time_done = orbit_target_s_ > 0.0 && (now_s - orbit_started_s_) >= orbit_target_s_;
        if (laps_done || time_done) {
          advancePastCurrentWaypoint(now_s);
        } else {
          buildOrbitLapPoses(orbit_center_, orbit_radius_m_, orbit_dir_);
          published_path_ = orbit_lap_poses_;
          desired_send_kind_ = NavActionKind::SendThroughPoses;
          need_send_ = true;
        }
        return;
      }

    case ExecutorState::Returning:
      state_ = ExecutorState::Succeeded;
      need_send_ = false;
      return;

    default:
      return;
  }
}

ExecutorStatus MissionExecutor::status(double now_s) const
{
  ExecutorStatus s;
  s.state = state_;
  s.revision = revision_;
  s.home_available = home_.has_value();
  s.estop_active = state_ == ExecutorState::Estop;
  s.fcu_bridge_state = fcu_bridge_state_;
  s.error = error_message_;
  s.loop_iteration = plan_ ? loop_iteration_ : 0;
  s.orbit_lap = orbit_laps_completed_;
  s.use_hold_goal_checker = desired_hold_goal_checker_ &&
    (state_ == ExecutorState::HoldReturning);
  s.hold_sub_mode = hold_sub_mode_;

  if (plan_) {
    s.source = plan_->source;
    s.mission_id = plan_->mission_id;
    s.waypoint_count = plan_->waypoints.size();
    s.nav_profile = plan_->default_nav_profile;

    size_t wp_idx = 0;
    bool has_wp = false;
    if (state_ == ExecutorState::Navigating && active_leg_subindex_ < active_leg_indices_.size()) {
      wp_idx = active_leg_indices_[active_leg_subindex_];
      has_wp = true;
    } else if (!active_leg_indices_.empty() &&
      (state_ == ExecutorState::Holding || state_ == ExecutorState::HoldReturning ||
      state_ == ExecutorState::Spinning || state_ == ExecutorState::Orbiting))
    {
      wp_idx = active_leg_indices_.back();
      has_wp = true;
    } else if (order_cursor_ < traversal_order_.size()) {
      wp_idx = traversal_order_[order_cursor_];
      has_wp = true;
    } else if (!plan_->waypoints.empty()) {
      wp_idx = plan_->waypoints.size() - 1;
      has_wp = true;
    }

    if (has_wp && wp_idx < plan_->waypoints.size()) {
      const auto & wp = plan_->waypoints[wp_idx];
      s.current_index = static_cast<int>(wp_idx);
      s.current_waypoint_id = wp.id;
      s.current_mode = toString(wp.mode);
      s.nav_profile = wp.nav_profile;
      if (state_ == ExecutorState::Navigating || state_ == ExecutorState::Orbiting) {
        s.speed_limit_mps = wp.speed_mps;
      }
    }
  }

  if (state_ == ExecutorState::Returning) {
    s.speed_limit_mps = rtl_speed_mps_;
    s.current_mode = rtl_use_through_ ? "backtrack_rtl" : "rtl";
  }

  if (state_ == ExecutorState::Holding || state_ == ExecutorState::HoldReturning) {
    s.hold_remaining_s = remainingHoldSeconds(now_s);
    s.hold_distance_m = currentHoldDistance();
  }

  // Only send hold heartbeat when no Nav2 action is in flight and boat is intentionally stationary.
  s.hold_heartbeat = !actionInFlight() && !need_send_ && !isActiveNavigationState(state_);
  return s;
}

}  // namespace usv_mission_adapter
