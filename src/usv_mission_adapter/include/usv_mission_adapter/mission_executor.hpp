#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "usv_mission_adapter/mission.hpp"
#include "usv_mission_adapter/mission_plan.hpp"

namespace usv_mission_adapter
{
enum class ExecutorState
{
  WaitingMission,
  WaitingOrigin,
  Ready,
  Cleared,
  Navigating,
  Spinning,
  Holding,
  HoldReturning,
  Orbiting,
  Returning,
  Paused,
  Succeeded,
  Failed,
  Estop,
};

const char * toString(ExecutorState state);

enum class NavActionKind
{
  None,
  ClearAll,
  CancelActive,
  SendThroughPoses,
  SendToPose,
  SendSpin,
};

enum class ActionResult
{
  Succeeded,
  Canceled,
  Aborted,
  Rejected,
};

struct ExecutorConfig
{
  bool skip_home{true};
  bool use_single_action{false};
  bool pause_on_bridge_inactive{true};
  double heading_tolerance_rad{0.15};
  double spin_time_allowance_s{30.0};
  double backtrack_sample_spacing_m{5.0};
  double backtrack_min_point_dist_m{3.0};
  size_t max_breadcrumbs{500};
  int orbit_points_per_lap{12};
  int max_hold_return_retries{10};
  double global_costmap_half_width_m{0.0};
  double global_costmap_half_height_m{0.0};
  double costmap_bounds_margin_m{2.0};
  ValidationConfig validation;
};

struct NavDirective
{
  NavActionKind kind{NavActionKind::None};
  std::vector<Pose> poses;
  Pose target_pose{};
  double spin_delta_rad{0.0};
  double spin_time_allowance_s{30.0};
  bool use_hold_goal_checker{false};
};

struct CommandOutcome
{
  bool ok{false};
  std::vector<ValidationWarning> warnings;
  std::vector<ValidationError> errors;
};

struct ExecutorStatus
{
  ExecutorState state{ExecutorState::WaitingMission};
  std::string source{"none"};
  std::string mission_id;
  uint64_t revision{0};
  size_t waypoint_count{0};
  int current_index{-1};
  int64_t current_waypoint_id{0};
  std::string current_mode{"normal"};
  NavProfile nav_profile{NavProfile::Standard};
  double hold_remaining_s{0.0};
  double hold_distance_m{0.0};
  int orbit_lap{0};
  int loop_iteration{0};
  std::optional<double> speed_limit_mps;
  bool home_available{false};
  bool estop_active{false};
  std::string fcu_bridge_state{"UNKNOWN"};
  std::string error;
  bool hold_heartbeat{false};
  bool use_hold_goal_checker{false};
};

class MissionExecutor
{
public:
  explicit MissionExecutor(const ExecutorConfig & config = ExecutorConfig{});

  bool setOrigin(GeoPoint origin, double now_s = 0.0);
  bool setHomePosition(GeoPoint home);
  void onOdometry(Pose pose, double now_s);
  void onFcuBridgeState(const std::string & bridge_state, bool pause_trigger = false);

  // Submit a validated JSON mission plan.
  CommandOutcome submitPlan(const MissionPlan & plan, double now_s);

  // Submit a validated JSON runtime command.
  CommandOutcome handleCommand(const MissionCommand & cmd, double now_s);

  // Legacy MAVROS mission input (preserves M3 fingerprint / clear semantics).
  bool setMavrosWaypoints(const std::vector<Waypoint> & waypoints, double now_s);

  // Advance time-driven state (hold countdown, drift check, orbit timeout).
  void tick(double now_s);

  // Compute the next Nav2 action to issue (call repeatedly after state changes).
  NavDirective nextDirective();

  // Action lifecycle callbacks from the ROS node.
  void onActionSent();
  void onActionAccepted();
  void onCancelRequested();
  void onCancelFailed();
  void onClearSent();
  void onNavFeedback(int poses_remaining);
  void onActionFinished(ActionResult result, double now_s);

  const std::vector<Pose> & publishedPath() const {return published_path_;}
  uint64_t revision() const {return revision_;}
  ExecutorStatus status(double now_s) const;

private:
  enum class PendingTransition
  {
    None,
    StartPlan,
    StartNextLeg,
    Pause,
    Abort,
    Estop,
    Skip,
    RtlHome,
    RtlPoint,
    BacktrackRtl,
  };

  void resetMissionRuntime();
  bool projectAndValidatePlan();
  void updatePublishedPathForPlan();
  void startMissionOrReady(double now_s);
  void startNextLegFromCursor(double now_s);
  void enterWaypointAction(size_t wp_idx, double now_s);
  void enterHold(const Pose & anchor, double hold_s, HoldType hold_type, double hold_radius_m,
    std::optional<double> target_yaw_rad, bool is_terminal_hold, double now_s);
  void enterOrbit(size_t wp_idx, double now_s);
  bool startDirectRtl(GeoPoint target, std::optional<double> speed_mps, double now_s,
    std::string & err_out);
  bool startBacktrackRtl(std::optional<double> speed_mps, double now_s, std::string & err_out);
  void advancePastCurrentWaypoint(double now_s);
  void handleSequenceComplete(double now_s);
  void buildTraversalOrder();
  void rebuildLeg(size_t start_order_pos);
  void buildOrbitLapPoses(const Pose & center, double radius_m, OrbitDirection dir);
  void recordBreadcrumb(Pose pose);
  void applyPendingTransition(double now_s);
  void requestStopAndTransition(PendingTransition next, double now_s);
  bool actionInFlight() const {return action_sent_;}
  bool costmapBoundsEnabled() const;
  bool isPoseWithinCostmap(
    const Pose & pose, double & dx_out, double & dy_out,
    double & lim_x_out, double & lim_y_out) const;
  std::string formatOutOfBoundsError(
    const std::string & label, double dx, double dy, double lim_x, double lim_y) const;
  double remainingHoldSeconds(double now_s) const;
  double currentHoldDistance() const;

  ExecutorConfig config_;

  std::optional<GeoPoint> origin_;
  std::optional<GeoPoint> home_;
  std::optional<Pose> boat_pose_;
  std::string fcu_bridge_state_{"UNKNOWN"};
  bool bridge_was_active_{false};

  std::optional<MissionPlan> plan_;
  std::vector<Pose> projected_waypoints_;
  std::vector<Pose> published_path_;
  std::vector<size_t> traversal_order_;
  size_t order_cursor_{0};
  bool ping_pong_reversed_{false};
  int loop_iteration_{1};

  // Current active leg metadata (indices into plan_->waypoints)
  std::vector<size_t> active_leg_indices_;
  std::vector<Pose> active_leg_poses_;
  size_t active_leg_subindex_{0};

  // Hold / heading_hold state
  Pose hold_anchor_{};
  double hold_duration_s_{0.0};
  double hold_elapsed_before_pause_s_{0.0};
  double hold_started_s_{0.0};
  bool hold_timer_started_{false};
  HoldType hold_type_{HoldType::StationKeep};
  double hold_radius_m_{2.5};
  std::optional<double> hold_target_yaw_rad_;
  bool hold_is_terminal_{false};
  int hold_return_retries_{0};

  // Orbit state
  Pose orbit_center_{};
  double orbit_radius_m_{0.0};
  OrbitDirection orbit_dir_{OrbitDirection::Cw};
  int orbit_target_laps_{0};
  double orbit_target_s_{0.0};
  int orbit_laps_completed_{0};
  double orbit_started_s_{0.0};
  std::vector<Pose> orbit_lap_poses_;

  // RTL state
  std::vector<Pose> rtl_poses_;
  std::optional<double> rtl_speed_mps_;
  bool rtl_use_through_{false};
  std::optional<GeoPoint> pending_rtl_target_;
  std::optional<double> pending_rtl_speed_;

  // Breadcrumb trail in map ENU for backtrack_rtl
  std::vector<Pose> breadcrumbs_;

  // Action lifecycle tracking
  ExecutorState state_{ExecutorState::WaitingMission};
  ExecutorState resume_state_{ExecutorState::Navigating};
  PendingTransition pending_transition_{PendingTransition::None};
  std::string error_message_;
  uint64_t revision_{0};
  uint64_t last_sent_token_{0};
  uint64_t dispatch_token_{0};
  bool action_sent_{false};
  bool action_accepted_{false};
  bool cancel_requested_{false};
  bool clear_pending_{false};
  bool need_send_{false};
  NavActionKind desired_send_kind_{NavActionKind::None};
  double desired_spin_delta_rad_{0.0};
  bool desired_hold_goal_checker_{false};

  // Legacy MAVROS deduplication
  bool has_mavros_waypoints_{false};
  uint64_t mavros_fingerprint_{0};
  std::vector<Waypoint> last_mavros_filtered_;
  uint64_t mavros_seq_{0};
};

}  // namespace usv_mission_adapter
