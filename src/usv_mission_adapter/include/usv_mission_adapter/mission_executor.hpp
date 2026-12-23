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

enum class HoldSubMode
{
  None,
  SpinToAlign,
  Settling,
  ReverseApproach,
  ForwardApproach,
  Nav2Fallback,
};

const char * toString(HoldSubMode mode);

struct ReverseGuardFeedback
{
  bool received{false};
  bool enabled{false};
  bool permitted{false};
  bool attitude_settled{true};
  double cooldown_remaining_s{0.0};
  uint64_t trip_seq{0};
  std::string blocked_reason;
};

struct DirectHoldCommand
{
  bool active{false};
  bool publish_reverse_permit{false};
  double linear_x_mps{0.0};
  double angular_z_radps{0.0};
};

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
  bool enable_direct_hold_control{false};
  bool hold_reverse_enabled{false};
  double hold_stop_radius_m{0.70};
  double hold_min_trigger_radius_m{0.80};
  double hold_stop_ratio_of_trigger{0.55};
  double hold_direct_max_distance_m{6.0};
  double hold_reverse_max_distance_m{3.5};
  double hold_reverse_max_speed_mps{0.20};
  double hold_reverse_min_speed_mps{0.15};
  double hold_reverse_max_accel_mps2{0.12};
  double hold_reverse_max_duration_s{15.0};
  double hold_forward_max_speed_mps{0.45};
  double hold_forward_min_speed_mps{0.20};
  double hold_spin_max_rate_radps{0.38};
  double hold_spin_min_rate_radps{0.12};
  double hold_align_enter_rad{0.21};
  double hold_align_exit_rad{0.14};
  double hold_reverse_cone_rad{0.61};
  double hold_reverse_realign_rad{0.31};
  double hold_reverse_no_realign_dist_m{1.2};
  double hold_spin_to_reverse_settle_s{0.4};
  double hold_trip_settle_min_s{1.2};
  double hold_reverse_diverge_margin_m{0.5};
  double hold_reverse_stall_window_s{4.0};
  double hold_reverse_stall_min_progress_m{0.20};
  double hold_collision_stop_timeout_s{1.5};
  double hold_odom_timeout_s{0.4};
  double hold_min_remaining_to_return_s{5.0};
  double hold_min_remaining_to_respin_s{10.0};
  double hold_post_return_grace_s{3.0};
  int hold_reverse_max_realigns{2};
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
  HoldSubMode hold_sub_mode{HoldSubMode::None};
};

class MissionExecutor
{
public:
  explicit MissionExecutor(const ExecutorConfig & config = ExecutorConfig{});

  bool setOrigin(GeoPoint origin, double now_s = 0.0);
  bool setHomePosition(GeoPoint home);
  void onOdometry(Pose pose, double now_s);
  void onFcuBridgeState(const std::string & bridge_state, bool pause_trigger = false);
  void onReverseGuardFeedback(const ReverseGuardFeedback & feedback);
  void onCollisionMonitorState(bool stop_active, double now_s);

  // Compute direct-hold velocity command (call at 20 Hz when running).
  DirectHoldCommand computeDirectHoldCommand(double now_s);
  bool isDirectHoldActive() const;
  bool isNavActionInFlight() const {return action_sent_;}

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
  double effectiveHoldTriggerRadius() const;
  double effectiveHoldStopRadius() const;
  void clearDirectHoldState();
  void enterDirectHoldReturn(double now_s);
  void startReverseApproach(double now_s);
  void startSettling(double now_s, double min_duration_s, bool wait_attitude, HoldSubMode next_mode);
  void escalateHoldToNav2Fallback(double now_s);
  void completeDirectHoldReturn(double now_s);

  ExecutorConfig config_;

  std::optional<GeoPoint> origin_;
  std::optional<GeoPoint> home_;
  std::optional<Pose> boat_pose_;
  bool has_last_odom_s_{false};
  double last_odom_s_{0.0};
  std::string fcu_bridge_state_{"UNKNOWN"};
  bool bridge_was_active_{false};
  ReverseGuardFeedback reverse_guard_;
  bool collision_stop_active_{false};
  double collision_stop_since_s_{0.0};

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
  double hold_grace_until_s_{-1e9};
  HoldSubMode hold_sub_mode_{HoldSubMode::None};
  HoldSubMode settle_next_mode_{HoldSubMode::None};
  bool hold_align_for_reverse_{false};
  bool settle_wait_attitude_{false};
  double settle_min_until_s_{0.0};
  double submode_started_s_{0.0};
  double hold_ref_yaw_rad_{0.0};
  double reverse_started_s_{0.0};
  double reverse_min_dist_m_{0.0};
  double reverse_progress_stamp_s_{0.0};
  double reverse_progress_dist_m_{0.0};
  double reverse_cmd_u_{0.0};
  double last_direct_cmd_s_{0.0};
  bool has_last_direct_cmd_s_{false};
  uint64_t reverse_entry_trip_seq_{0};
  int reverse_realign_count_{0};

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
