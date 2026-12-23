#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "geographic_msgs/msg/geo_point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "mavros_msgs/msg/gpsraw.hpp"
#include "mavros_msgs/msg/home_position.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/msg/waypoint_list.hpp"
#include "mavros_msgs/srv/waypoint_pull.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/msg/collision_monitor_state.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "usv_mission_adapter/mission_executor.hpp"
#include "usv_mission_adapter/msg/mission_status.hpp"
#include "usv_mission_adapter/srv/submit_mission_json.hpp"
#include "usv_mission_adapter/telemetry.hpp"
#include "usv_mission_adapter/ws_gateway.hpp"

namespace usv_mission_adapter
{
namespace
{
using namespace std::chrono_literals;
using Through = nav2_msgs::action::NavigateThroughPoses;
using Single = nav2_msgs::action::NavigateToPose;
using Spin = nav2_msgs::action::Spin;
using Pull = mavros_msgs::srv::WaypointPull;
using Clock = std::chrono::steady_clock;

struct EulerRpy
{
  double roll{};
  double pitch{};
  double yaw{};
};

EulerRpy quaternionRpy(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-6) {
    return {};
  }
  const double x = q.x / norm;
  const double y = q.y / norm;
  const double z = q.z / norm;
  const double w = q.w / norm;
  const double sinr_cosp = 2.0 * (w * x + y * z);
  const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);
  const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
  const double pitch = std::asin(sinp);
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);
  return {roll, pitch, yaw};
}

int64_t systemEpochMs()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

geometry_msgs::msg::PoseStamped toPoseStamped(
  const Pose & pose, const std_msgs::msg::Header & header)
{
  geometry_msgs::msg::PoseStamped out;
  out.header = header;
  out.pose.position.x = pose.east;
  out.pose.position.y = pose.north;
  out.pose.orientation.z = std::sin(pose.yaw / 2.0);
  out.pose.orientation.w = std::cos(pose.yaw / 2.0);
  return out;
}

bool isHardPauseReason(const std::string & reason)
{
  return reason == "fcu_mode_mismatch" ||
         reason == "fcu_disarmed" ||
         reason == "fcu_disconnected" ||
         reason == "geofence_breach" ||
         reason == "critical_battery" ||
         reason == "overspeed" ||
         reason == "propulsion_fouled" ||
         reason == "propulsion_stalled";
}

std::string formatErrors(const std::vector<ValidationError> & errors)
{
  std::ostringstream oss;
  for (size_t i = 0; i < errors.size(); ++i) {
    if (i > 0) {
      oss << "; ";
    }
    if (errors[i].index >= 0) {
      oss << "wp[" << errors[i].index << "].";
    }
    oss << errors[i].field << ": " << errors[i].reason;
  }
  return oss.str();
}

std::string formatWarnings(const std::vector<ValidationWarning> & warnings)
{
  std::ostringstream oss;
  for (size_t i = 0; i < warnings.size(); ++i) {
    if (i > 0) {
      oss << "; ";
    }
    if (warnings[i].index >= 0) {
      oss << "wp[" << warnings[i].index << "].";
    }
    oss << warnings[i].field << " " << warnings[i].requested
        << "->" << warnings[i].applied << " (" << warnings[i].reason << ")";
  }
  return oss.str();
}

}  // namespace

class MissionAdapterNode : public rclcpp::Node
{
public:
  MissionAdapterNode()
  : Node("mission_adapter"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    start_time_(Clock::now())
  {
    allow_spin_ = declare_parameter("allow_spin", true);
    ExecutorConfig cfg;
    cfg.skip_home = declare_parameter("skip_home", true);

    const auto durability = declare_parameter<std::string>("waypoint_qos", "transient_local");
    auto wp_qos = rclcpp::QoS(1).reliable();
    if (durability == "transient_local") {
      wp_qos.transient_local();
    } else if (durability != "volatile") {
      throw std::invalid_argument("waypoint_qos must be transient_local or volatile");
    }

    const auto single_action = declare_parameter<std::string>(
      "single_waypoint_action", "navigate_through_poses");
    if (single_action != "navigate_through_poses" && single_action != "navigate_to_pose") {
      throw std::invalid_argument("Invalid single_waypoint_action");
    }
    cfg.use_single_action = single_action == "navigate_to_pose";

    mission_source_ = declare_parameter<std::string>("mission_source", "both");
    if (mission_source_ != "both" && mission_source_ != "json" && mission_source_ != "mavros") {
      throw std::invalid_argument("mission_source must be both, json, or mavros");
    }

    cfg.pause_on_bridge_inactive = declare_parameter("pause_on_bridge_inactive", true);
    cfg.heading_tolerance_rad = declare_parameter("heading_tolerance_rad", 0.15);
    cfg.spin_time_allowance_s = declare_parameter("spin_time_allowance_s", 30.0);
    cfg.backtrack_sample_spacing_m = declare_parameter("backtrack_sample_spacing_m", 5.0);
    cfg.global_costmap_half_width_m = declare_parameter("global_costmap_half_width_m", 0.0);
    cfg.global_costmap_half_height_m = declare_parameter("global_costmap_half_height_m", 0.0);
    cfg.costmap_bounds_margin_m = declare_parameter("costmap_bounds_margin_m", 2.0);
    cfg.enable_direct_hold_control = declare_parameter("enable_direct_hold_control", true);
    cfg.hold_reverse_enabled = declare_parameter("hold_reverse_enabled", false);
    cfg.hold_stop_radius_m = declare_parameter("hold_stop_radius_m", cfg.hold_stop_radius_m);
    cfg.hold_direct_max_distance_m = declare_parameter(
      "hold_direct_max_distance_m", cfg.hold_direct_max_distance_m);
    cfg.hold_reverse_max_distance_m = declare_parameter(
      "hold_reverse_max_distance_m", cfg.hold_reverse_max_distance_m);
    cfg.hold_reverse_max_speed_mps = declare_parameter(
      "hold_reverse_max_speed_mps", cfg.hold_reverse_max_speed_mps);
    cfg.hold_reverse_min_speed_mps = declare_parameter(
      "hold_reverse_min_speed_mps", cfg.hold_reverse_min_speed_mps);
    cfg.hold_reverse_max_accel_mps2 = declare_parameter(
      "hold_reverse_max_accel_mps2", cfg.hold_reverse_max_accel_mps2);
    cfg.hold_reverse_max_duration_s = declare_parameter(
      "hold_reverse_max_duration_s", cfg.hold_reverse_max_duration_s);
    cfg.hold_min_remaining_to_return_s = declare_parameter(
      "hold_min_remaining_to_return_s", cfg.hold_min_remaining_to_return_s);
    cfg.hold_min_remaining_to_respin_s = declare_parameter(
      "hold_min_remaining_to_respin_s", cfg.hold_min_remaining_to_respin_s);
    cfg.hold_post_return_grace_s = declare_parameter(
      "hold_post_return_grace_s", cfg.hold_post_return_grace_s);
    const auto hold_reverse_permit_topic = declare_parameter<std::string>(
      "hold_reverse_permit_topic", "/usv/mission/hold_reverse_permit");
    const auto direct_hold_cmd_vel_topic = declare_parameter<std::string>(
      "direct_hold_cmd_vel_topic", "/cmd_vel_nav");
    const auto collision_monitor_state_topic = declare_parameter<std::string>(
      "collision_monitor_state_topic", "/collision_monitor_state");
    if (!std::isfinite(cfg.global_costmap_half_width_m) ||
      cfg.global_costmap_half_width_m < 0.0 ||
      !std::isfinite(cfg.global_costmap_half_height_m) ||
      cfg.global_costmap_half_height_m < 0.0 ||
      !std::isfinite(cfg.costmap_bounds_margin_m) ||
      cfg.costmap_bounds_margin_m < 0.0)
    {
      throw std::invalid_argument("Invalid global_costmap bounds parameters");
    }

    auto & vc = cfg.validation;
    vc.max_payload_bytes = static_cast<size_t>(
      std::max<int64_t>(1024, declare_parameter<int64_t>("max_payload_bytes", 65536)));
    vc.max_waypoints = static_cast<size_t>(
      std::max<int64_t>(1, declare_parameter<int64_t>("max_waypoints", 200)));
    vc.min_speed_mps = declare_parameter("min_speed_mps", 0.20);
    vc.max_override_speed_mps = declare_parameter("max_override_speed_mps", 2.80);
    vc.default_hold_radius_m = declare_parameter("default_hold_radius_m", 2.5);
    vc.max_hold_s = declare_parameter("max_hold_s", 3600.0);
    vc.min_orbit_radius_m = declare_parameter("min_orbit_radius_m", 4.0);
    vc.geofence_center_x = declare_parameter("geofence_center_x", 0.0);
    vc.geofence_center_y = declare_parameter("geofence_center_y", 0.0);
    vc.geofence_radius = declare_parameter("geofence_radius", 250.0);
    if (!std::isfinite(vc.min_speed_mps) || vc.min_speed_mps <= 0.0 ||
      !std::isfinite(vc.max_override_speed_mps) || vc.max_override_speed_mps < vc.min_speed_mps)
    {
      throw std::invalid_argument("Invalid speed validation bounds");
    }
    validation_config_ = vc;
    executor_ = std::make_unique<MissionExecutor>(cfg);

    const bool enable_telemetry = declare_parameter("enable_telemetry", true);
    const double telemetry_rate_hz = declare_parameter("telemetry_rate_hz", 5.0);
    const double telemetry_stale_timeout_s = declare_parameter("telemetry_stale_timeout_s", 3.0);
    const int64_t battery_cells = declare_parameter<int64_t>("battery_cells", 7);
    const double battery_full_v = declare_parameter("battery_full_v", 29.0);
    const double battery_low_v = declare_parameter("battery_low_v", 25.2);
    const double battery_critical_v = declare_parameter("battery_critical_v", 24.5);
    if (!std::isfinite(telemetry_rate_hz) ||
      (telemetry_rate_hz != 0.0 && (telemetry_rate_hz < 0.5 || telemetry_rate_hz > 20.0)))
    {
      throw std::invalid_argument("telemetry_rate_hz must be 0.0 or within [0.5, 20.0]");
    }
    if (!std::isfinite(telemetry_stale_timeout_s) || telemetry_stale_timeout_s <= 0.0) {
      throw std::invalid_argument("Invalid telemetry_stale_timeout_s");
    }
    if (battery_cells <= 0 || !std::isfinite(battery_full_v) || !std::isfinite(battery_low_v) ||
      !std::isfinite(battery_critical_v) || battery_critical_v <= 0.0 ||
      battery_critical_v > battery_low_v || battery_low_v >= battery_full_v)
    {
      throw std::invalid_argument("Invalid battery telemetry voltage configuration");
    }
    TelemetryConfig tcfg;
    tcfg.geofence_radius_m = vc.geofence_radius;
    tcfg.stale_timeout_s = telemetry_stale_timeout_s;
    tcfg.battery_cells = static_cast<int>(battery_cells);
    tcfg.battery_full_v = battery_full_v;
    tcfg.battery_low_v = battery_low_v;
    tcfg.battery_critical_v = battery_critical_v;
    telemetry_ = std::make_unique<TelemetryAggregator>(tcfg);

    standard_planner_id_ = declare_parameter<std::string>("standard_planner_id", "HybridAStar");
    cautious_planner_id_ = declare_parameter<std::string>("cautious_planner_id", "GridAStar2D");
    standard_controller_id_ = declare_parameter<std::string>("standard_controller_id", "FollowPath");
    cautious_controller_id_ = declare_parameter<std::string>("cautious_controller_id", "FollowPathSafe");
    general_goal_checker_id_ = declare_parameter<std::string>(
      "general_goal_checker_id", "general_goal_checker");
    hold_goal_checker_id_ = declare_parameter<std::string>(
      "hold_goal_checker_id", "hold_goal_checker");

    const auto speed_limit_topic = declare_parameter<std::string>(
      "speed_limit_topic", "/speed_limit");
    const auto speed_override_topic = declare_parameter<std::string>(
      "speed_limit_override_topic", "/usv/mission/speed_limit_override");

    through_ = rclcpp_action::create_client<Through>(this, "navigate_through_poses");
    single_ = rclcpp_action::create_client<Single>(this, "navigate_to_pose");
    spin_ = rclcpp_action::create_client<Spin>(this, "spin");

    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/usv/mission/waypoints_local", rclcpp::QoS(1).transient_local());
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/usv/mission_adapter/status", rclcpp::QoS(1).transient_local());
    typed_status_pub_ = create_publisher<msg::MissionStatus>(
      "/usv/mission/status", rclcpp::QoS(1).transient_local());
    speed_limit_pub_ = create_publisher<nav2_msgs::msg::SpeedLimit>(speed_limit_topic, 10);
    speed_override_pub_ = create_publisher<std_msgs::msg::Float64>(speed_override_topic, 10);
    planner_selector_pub_ = create_publisher<std_msgs::msg::String>(
      "/planner_selector", rclcpp::QoS(1).transient_local());
    controller_selector_pub_ = create_publisher<std_msgs::msg::String>(
      "/controller_selector", rclcpp::QoS(1).transient_local());
    goal_checker_selector_pub_ = create_publisher<std_msgs::msg::String>(
      "/goal_checker_selector", rclcpp::QoS(1).transient_local());
    hold_pub_ = create_publisher<std_msgs::msg::Header>("/usv/mission/hold", 1);
    reverse_permit_pub_ = create_publisher<std_msgs::msg::Header>(hold_reverse_permit_topic, 1);
    direct_cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      direct_hold_cmd_vel_topic, 1);
    telemetry_pub_ = create_publisher<std_msgs::msg::String>("/usv/telemetry", 10);

    origin_sub_ = create_subscription<geographic_msgs::msg::GeoPointStamped>(
      "/mavros/global_position/gp_origin", rclcpp::QoS(1).transient_local(),
      [this](const geographic_msgs::msg::GeoPointStamped & message) {
        const GeoPoint pt{message.position.latitude, message.position.longitude};
        if (validCoordinates(pt)) {
          origin_ = pt;
          telemetry_->updateOrigin(pt);
        }
        if (executor_->setOrigin(pt, steadySeconds())) {
          publishPath();
          advance();
        }
      });

    home_sub_ = create_subscription<mavros_msgs::msg::HomePosition>(
      "/mavros/home_position/home", rclcpp::QoS(1),
      [this](const mavros_msgs::msg::HomePosition & message) {
        const GeoPoint pt{message.geo.latitude, message.geo.longitude};
        telemetry_->updateHome(pt);
        if (executor_->setHomePosition(pt)) {
          publishStatus(false);
        }
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS().keep_last(1),
      [this](const nav_msgs::msg::Odometry & msg) {onOdometry(msg);});

    bridge_status_sub_ = create_subscription<std_msgs::msg::String>(
      "/usv/fcu_bridge/status", rclcpp::QoS(1),
      [this](const std_msgs::msg::String & msg) {onBridgeStatus(msg);});

    collision_state_sub_ = create_subscription<nav2_msgs::msg::CollisionMonitorState>(
      collision_monitor_state_topic, rclcpp::QoS(1),
      [this](const nav2_msgs::msg::CollisionMonitorState & msg) {
        executor_->onCollisionMonitorState(
          msg.action_type == nav2_msgs::msg::CollisionMonitorState::STOP, steadySeconds());
      });

    fcu_state_sub_ = create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", rclcpp::SensorDataQoS().keep_last(1),
      [this](const mavros_msgs::msg::State & msg) {
        FcuStateSample sample;
        sample.connected = msg.connected;
        sample.armed = msg.armed;
        sample.guided = msg.guided;
        sample.manual_input = msg.manual_input;
        sample.system_status = msg.system_status;
        sample.mode = msg.mode;
        telemetry_->updateFcuState(sample, steadySeconds());
      });

    global_pos_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "/mavros/global_position/global", rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::NavSatFix & msg) {
        GlobalPositionSample sample;
        sample.lat = msg.latitude;
        sample.lon = msg.longitude;
        sample.alt_m = msg.altitude;
        telemetry_->updateGlobalPosition(sample, steadySeconds());
      });

    gnss_raw_sub_ = create_subscription<mavros_msgs::msg::GPSRAW>(
      "/mavros/gpsstatus/gps1/raw", rclcpp::SensorDataQoS().keep_last(1),
      [this](const mavros_msgs::msg::GPSRAW & msg) {
        GnssRawSample sample;
        sample.fix_type = msg.fix_type;
        sample.satellites = msg.satellites_visible;
        sample.eph_raw = msg.eph;
        telemetry_->updateGnssRaw(sample, steadySeconds());
      });

    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "/mavros/battery", rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::BatteryState & msg) {
        BatterySample sample;
        sample.voltage_v = static_cast<double>(msg.voltage);
        sample.current_a = static_cast<double>(msg.current);
        sample.percentage = static_cast<double>(msg.percentage);
        telemetry_->updateBattery(sample, steadySeconds());
      });

    if (mission_source_ != "json") {
      waypoints_sub_ = create_subscription<mavros_msgs::msg::WaypointList>(
        "/mavros/mission/waypoints", wp_qos,
        [this](const mavros_msgs::msg::WaypointList & message) {
          std::vector<Waypoint> waypoints;
          waypoints.reserve(message.waypoints.size());
          for (const auto & waypoint : message.waypoints) {
            waypoints.push_back({{waypoint.x_lat, waypoint.y_long}, waypoint.command, waypoint.frame});
          }
          if (executor_->setMavrosWaypoints(waypoints, steadySeconds())) {
            publishPath();
            advance();
          }
        });

      const auto interval = declare_parameter("pull_interval_s", 2.0);
      if (!std::isfinite(interval) || interval < 0.05 || interval > 3600.0) {
        throw std::invalid_argument("Invalid pull_interval_s");
      }
      if (declare_parameter("auto_pull", true)) {
        pull_ = create_client<Pull>("/mavros/mission/pull");
        pull_timer_ = create_wall_timer(
          std::chrono::duration<double>(interval), [this]() {pull();});
      }
    }

    if (mission_source_ != "mavros") {
      submit_srv_ = create_service<srv::SubmitMissionJson>(
        "~/submit_json",
        [this](
          const std::shared_ptr<srv::SubmitMissionJson::Request> req,
          std::shared_ptr<srv::SubmitMissionJson::Response> res)
        {
          bool accepted = false;
          res->ack_json = handleJsonPayload(req->json_payload, accepted);
          res->accepted = accepted;
        });

      const bool enable_ws = declare_parameter("enable_ws_gateway", true);
      if (enable_ws) {
        WsGatewayConfig ws_cfg;
        ws_cfg.bind_address = declare_parameter<std::string>("ws_bind_address", "0.0.0.0");
        const int64_t port = declare_parameter<int64_t>("ws_port", 8765);
        if (port < 0 || port > 65535) {
          throw std::invalid_argument("Invalid ws_port");
        }
        ws_cfg.port = static_cast<uint16_t>(port);
        ws_cfg.path = declare_parameter<std::string>("ws_path", "/ws/mission");
        ws_cfg.max_message_bytes = validation_config_.max_payload_bytes;
        const auto token_env = declare_parameter<std::string>(
          "ws_auth_token_env", "USV_MISSION_WS_TOKEN");
        if (!token_env.empty()) {
          if (const char * env_val = std::getenv(token_env.c_str())) {
            ws_cfg.auth_token = env_val;
          }
        }
        if (ws_cfg.auth_token.empty() && ws_cfg.bind_address != "127.0.0.1") {
          RCLCPP_WARN(
            get_logger(),
            "WebSocket gateway bound to %s without auth token (set env %s in deployment)",
            ws_cfg.bind_address.c_str(), token_env.c_str());
        }
        ws_gateway_ = std::make_unique<WsGateway>(
          ws_cfg,
          [this](uint64_t client_id, std::string payload) {
            std::lock_guard<std::mutex> lock(ws_rx_mutex_);
            ws_rx_queue_.emplace_back(client_id, std::move(payload));
          },
          [this](const std::string & msg) {
            if (msg.rfind("Rejected", 0) == 0) {
              RCLCPP_WARN(get_logger(), "WS: %s", msg.c_str());
            } else {
              RCLCPP_INFO(get_logger(), "WS: %s", msg.c_str());
            }
          });
        ws_gateway_->start();
        RCLCPP_INFO(
          get_logger(), "5G WebSocket mission gateway listening on %s:%u%s",
          ws_cfg.bind_address.c_str(), ws_gateway_->boundPort(), ws_cfg.path.c_str());
      }
    }

    const double hold_hz = declare_parameter("hold_heartbeat_hz", 5.0);
    if (!std::isfinite(hold_hz) || hold_hz < 1.0 || hold_hz > 50.0) {
      throw std::invalid_argument("Invalid hold_heartbeat_hz");
    }
    hold_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / hold_hz), [this]() {publishHoldHeartbeat();});
    ws_drain_timer_ = create_wall_timer(20ms, [this]() {drainWsInbound();});
    direct_hold_timer_ = create_wall_timer(50ms, [this]() {onDirectHoldTick();});
    advance_timer_ = create_wall_timer(100ms, [this]() {advance();});
    ws_status_timer_ = create_wall_timer(1000ms, [this]() {publishStatus(true);});
    if (enable_telemetry && telemetry_rate_hz > 0.0) {
      ws_telemetry_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / telemetry_rate_hz),
        [this]() {publishTelemetry();});
    }

    publishPath();
    publishStatus(false);
  }

  ~MissionAdapterNode() override
  {
    if (ws_gateway_) {
      ws_gateway_->stop();
    }
  }

private:
  double steadySeconds() const
  {
    return std::chrono::duration<double>(Clock::now() - start_time_).count();
  }

  void onOdometry(const nav_msgs::msg::Odometry & msg)
  {
    geometry_msgs::msg::PoseStamped pose_in;
    pose_in.header = msg.header;
    pose_in.pose = msg.pose.pose;
    geometry_msgs::msg::PoseStamped pose_map;
    if (msg.header.frame_id == "map") {
      pose_map = pose_in;
    } else {
      try {
        pose_map = tf_buffer_.transform(pose_in, "map");
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    const EulerRpy rpy = quaternionRpy(pose_map.pose.orientation);
    const double now_s = steadySeconds();
    const Pose p{
      pose_map.pose.position.x,
      pose_map.pose.position.y,
      rpy.yaw};
    executor_->onOdometry(p, now_s);

    // Twist is expressed in child_frame_id=base_link (FLU); never rotate by yaw.
    if (msg.child_frame_id == "base_link") {
      OdometrySample sample;
      sample.east_m = pose_map.pose.position.x;
      sample.north_m = pose_map.pose.position.y;
      sample.z_m = pose_map.pose.position.z;
      sample.roll_rad = rpy.roll;
      sample.pitch_rad = rpy.pitch;
      sample.yaw_rad = rpy.yaw;
      sample.surge_mps = msg.twist.twist.linear.x;
      sample.sway_mps = msg.twist.twist.linear.y;
      sample.yaw_rate_radps = msg.twist.twist.angular.z;
      telemetry_->updateOdometry(sample, now_s);
    }
  }

  void onBridgeStatus(const std_msgs::msg::String & msg)
  {
    const auto doc = nlohmann::json::parse(msg.data, nullptr, false);
    if (doc.is_discarded() || !doc.is_object() || !doc.contains("state") ||
      !doc["state"].is_string())
    {
      return;
    }
    const std::string state = doc["state"].get<std::string>();
    bool hard_pause = false;
    std::vector<std::string> reasons;
    if (doc.contains("reasons") && doc["reasons"].is_array()) {
      for (const auto & item : doc["reasons"]) {
        if (item.is_string()) {
          const auto reason = item.get<std::string>();
          if (isHardPauseReason(reason)) {
            hard_pause = true;
          }
          reasons.push_back(reason);
        }
      }
    }
    // The local MPC reports a single standby_reason instead of reasons[].
    // A missing path is expected between legs and must not pause the mission.
    if (doc.contains("standby_reason") && doc["standby_reason"].is_string()) {
      const auto reason = doc["standby_reason"].get<std::string>();
      hard_pause = hard_pause || reason == "disarmed" || reason == "state_timeout" ||
        reason == "no_state" || reason.rfind("wrong_mode(", 0) == 0;
      reasons.push_back(reason);
    }
    if (doc.contains("reverse_guard") && doc["reverse_guard"].is_object()) {
      const auto & rg = doc["reverse_guard"];
      ReverseGuardFeedback fb;
      fb.received = true;
      fb.enabled = rg.value("enabled", false);
      fb.permitted = rg.value("permitted", false);
      fb.attitude_settled = rg.value("attitude_settled", true);
      if (rg.contains("cooldown_remaining_s") && rg["cooldown_remaining_s"].is_number()) {
        fb.cooldown_remaining_s = rg["cooldown_remaining_s"].get<double>();
      }
      if (rg.contains("trip_seq") && rg["trip_seq"].is_number_unsigned()) {
        fb.trip_seq = rg["trip_seq"].get<uint64_t>();
      }
      if (rg.contains("blocked_reason") && rg["blocked_reason"].is_string()) {
        fb.blocked_reason = rg["blocked_reason"].get<std::string>();
      }
      executor_->onReverseGuardFeedback(fb);
    }
    executor_->onFcuBridgeState(state, hard_pause);
    if (!executor_->isDirectHoldActive() && direct_hold_was_active_) {
      stopDirectHoldOutput();
    }

    SafetySample safety;
    safety.bridge_state = state;
    safety.reasons = std::move(reasons);
    if (doc.contains("distance_from_home_m") && doc["distance_from_home_m"].is_number()) {
      safety.distance_from_home_m = doc["distance_from_home_m"].get<double>();
    }
    telemetry_->updateSafety(safety);
  }

  std::string handleJsonPayload(const std::string & payload, bool & accepted_out)
  {
    auto parsed = parseMissionJson(payload, validation_config_, origin_);
    if (parsed.ok && parsed.plan && !allow_spin_) {
      for (size_t i = 0; i < parsed.plan->waypoints.size(); ++i) {
        if (parsed.plan->waypoints[i].mode == WaypointMode::HeadingHold) {
          parsed.ok = false;
          parsed.errors.push_back({static_cast<int>(i), "mode",
            "heading_hold requires a Spin server, disabled on this boat"});
        }
      }
    }
    if (parsed.type == EnvelopeType::Ping && parsed.ok) {
      accepted_out = true;
      return buildPongJson(parsed.seq);
    }
    if (!parsed.ok) {
      accepted_out = false;
      RCLCPP_WARN(
        get_logger(), "RX JSON rejected (seq=%llu, mission_id=%s): %s",
        static_cast<unsigned long long>(parsed.seq),
        parsed.mission_id.c_str(),
        formatErrors(parsed.errors).c_str());
      return buildAckJson(parsed);
    }

    CommandOutcome outcome;
    if (parsed.type == EnvelopeType::Mission && parsed.plan) {
      outcome = executor_->submitPlan(*parsed.plan, steadySeconds());
    } else if (parsed.type == EnvelopeType::Command && parsed.command) {
      outcome = executor_->handleCommand(*parsed.command, steadySeconds());
    }

    auto warnings = parsed.warnings;
    warnings.insert(warnings.end(), outcome.warnings.begin(), outcome.warnings.end());
    auto errors = parsed.errors;
    errors.insert(errors.end(), outcome.errors.begin(), outcome.errors.end());
    accepted_out = outcome.ok && errors.empty();

    if (accepted_out) {
      if (!executor_->isDirectHoldActive() && direct_hold_was_active_) {
        stopDirectHoldOutput();
      }
      publishPath();
      advance();
    }

    const auto st = executor_->status(steadySeconds());
    if (parsed.type == EnvelopeType::Mission && parsed.plan) {
      if (accepted_out) {
        RCLCPP_INFO(
          get_logger(),
          "RX WS mission accepted: mission_id=%s seq=%llu waypoints=%zu auto_start=%s "
          "repeat=%d loop=%s on_complete=%s -> state=%s",
          parsed.plan->mission_id.c_str(),
          static_cast<unsigned long long>(parsed.seq),
          parsed.plan->waypoints.size(),
          parsed.plan->auto_start ? "true" : "false",
          parsed.plan->repeat_count,
          toString(parsed.plan->loop_mode),
          toString(parsed.plan->on_complete),
          toString(st.state));
        const size_t max_log_wps = std::min<size_t>(parsed.plan->waypoints.size(), 10U);
        for (size_t i = 0; i < max_log_wps; ++i) {
          const auto & wp = parsed.plan->waypoints[i];
          if (wp.speed_mps) {
            RCLCPP_INFO(
              get_logger(),
              "  WP #%zu (id=%lld): lat=%.7f lon=%.7f mode=%s nav=%s speed=%.2fm/s",
              i + 1, static_cast<long long>(wp.id), wp.point.lat, wp.point.lon,
              toString(wp.mode), toString(wp.nav_profile), *wp.speed_mps);
          } else {
            RCLCPP_INFO(
              get_logger(),
              "  WP #%zu (id=%lld): lat=%.7f lon=%.7f mode=%s nav=%s speed=default",
              i + 1, static_cast<long long>(wp.id), wp.point.lat, wp.point.lon,
              toString(wp.mode), toString(wp.nav_profile));
          }
        }
        if (parsed.plan->waypoints.size() > max_log_wps) {
          RCLCPP_INFO(
            get_logger(), "  ... (%zu more waypoints omitted)",
            parsed.plan->waypoints.size() - max_log_wps);
        }
        if (!warnings.empty()) {
          RCLCPP_WARN(
            get_logger(), "RX WS mission warnings (seq=%llu): %s",
            static_cast<unsigned long long>(parsed.seq), formatWarnings(warnings).c_str());
        }
      } else {
        RCLCPP_WARN(
          get_logger(), "RX WS mission rejected (mission_id=%s seq=%llu): %s",
          parsed.plan->mission_id.c_str(),
          static_cast<unsigned long long>(parsed.seq),
          formatErrors(errors).c_str());
      }
    } else if (parsed.type == EnvelopeType::Command && parsed.command) {
      if (accepted_out) {
        RCLCPP_INFO(
          get_logger(), "RX WS command accepted: cmd=%s seq=%llu mission_id=%s -> state=%s",
          toString(parsed.command->command),
          static_cast<unsigned long long>(parsed.seq),
          parsed.command->mission_id.c_str(),
          toString(st.state));
        if (!warnings.empty()) {
          RCLCPP_WARN(
            get_logger(), "RX WS command warnings (seq=%llu): %s",
            static_cast<unsigned long long>(parsed.seq), formatWarnings(warnings).c_str());
        }
      } else {
        RCLCPP_WARN(
          get_logger(), "RX WS command rejected (cmd=%s seq=%llu): %s",
          toString(parsed.command->command),
          static_cast<unsigned long long>(parsed.seq),
          formatErrors(errors).c_str());
      }
    }

    return buildAckJson(parsed.seq, parsed.mission_id, accepted_out, warnings, errors);
  }

  void drainWsInbound()
  {
    std::deque<std::pair<uint64_t, std::string>> batch;
    {
      std::lock_guard<std::mutex> lock(ws_rx_mutex_);
      batch.swap(ws_rx_queue_);
    }
    for (auto & item : batch) {
      bool accepted = false;
      std::string reply = handleJsonPayload(item.second, accepted);
      if (ws_gateway_) {
        ws_gateway_->sendTo(item.first, std::move(reply));
      }
    }
  }

  void pull()
  {
    if (!pull_) {
      return;
    }
    if (pull_request_) {
      if (Clock::now() < pull_deadline_) {
        return;
      }
      pull_->remove_pending_request(*pull_request_);
      pull_request_.reset();
    }
    if (pull_->service_is_ready()) {
      auto request = pull_->async_send_request(
        std::make_shared<Pull::Request>(), [this](rclcpp::Client<Pull>::SharedFuture) {
          pull_request_.reset();
        });
      pull_request_ = request.request_id;
      pull_deadline_ = Clock::now() + 30s;
    }
  }

  void publishPath()
  {
    path_.header.stamp = now();
    path_.header.frame_id = "map";
    path_.poses.clear();
    const auto & poses = executor_->publishedPath();
    path_.poses.reserve(poses.size());
    for (const auto & pose : poses) {
      path_.poses.push_back(toPoseStamped(pose, path_.header));
    }
    path_pub_->publish(path_);
  }

  void syncControlSelectorsAndSpeed(const ExecutorStatus & st, bool force = false)
  {
    const std::string planner = st.nav_profile == NavProfile::Cautious ?
      cautious_planner_id_ : standard_planner_id_;
    const std::string controller = st.nav_profile == NavProfile::Cautious ?
      cautious_controller_id_ : standard_controller_id_;
    const std::string checker = st.use_hold_goal_checker ?
      hold_goal_checker_id_ : general_goal_checker_id_;

    if (force || planner != last_planner_id_) {
      std_msgs::msg::String msg;
      msg.data = planner;
      planner_selector_pub_->publish(msg);
      last_planner_id_ = planner;
    }
    if (force || controller != last_controller_id_) {
      std_msgs::msg::String msg;
      msg.data = controller;
      controller_selector_pub_->publish(msg);
      last_controller_id_ = controller;
    }
    if (force || checker != last_goal_checker_id_) {
      std_msgs::msg::String msg;
      msg.data = checker;
      goal_checker_selector_pub_->publish(msg);
      last_goal_checker_id_ = checker;
    }

    const double effective_speed = st.speed_limit_mps.value_or(0.0);
    if (force || !last_speed_limit_published_ ||
      std::abs(effective_speed - *last_speed_limit_published_) > 1e-4)
    {
      nav2_msgs::msg::SpeedLimit sl;
      sl.header.stamp = now();
      sl.header.frame_id = "base_link";
      sl.percentage = false;
      sl.speed_limit = effective_speed;
      speed_limit_pub_->publish(sl);

      std_msgs::msg::Float64 ov;
      ov.data = effective_speed;
      speed_override_pub_->publish(ov);
      last_speed_limit_published_ = effective_speed;
    }
  }

  void stopDirectHoldOutput()
  {
    direct_hold_was_active_ = false;
    geometry_msgs::msg::TwistStamped zero;
    zero.header.stamp = now();
    zero.header.frame_id = "base_link";
    direct_cmd_vel_pub_->publish(zero);
  }

  void onDirectHoldTick()
  {
    const double t = steadySeconds();
    executor_->tick(t);
    if (executor_->isDirectHoldActive() && !executor_->isNavActionInFlight()) {
      action_in_flight_status_.clear();
      const auto cmd = executor_->computeDirectHoldCommand(t);
      if (cmd.active) {
        if (cmd.publish_reverse_permit) {
          std_msgs::msg::Header permit;
          permit.stamp = now();
          permit.frame_id = "base_link";
          reverse_permit_pub_->publish(permit);
        }
        geometry_msgs::msg::TwistStamped vel;
        vel.header.stamp = now();
        vel.header.frame_id = "base_link";
        vel.twist.linear.x = cmd.linear_x_mps;
        vel.twist.angular.z = cmd.angular_z_radps;
        direct_cmd_vel_pub_->publish(vel);
        direct_hold_was_active_ = true;
        return;
      }
    }
    if (direct_hold_was_active_) {
      stopDirectHoldOutput();
      advance();
    }
  }

  void publishHoldHeartbeat()
  {
    const auto st = executor_->status(steadySeconds());
    if (st.hold_heartbeat) {
      std_msgs::msg::Header h;
      h.stamp = now();
      h.frame_id = "base_link";
      hold_pub_->publish(h);
    }
  }

  template<typename ActionT>
  void sendAction(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename ActionT::Goal & goal)
  {
    using Handle = rclcpp_action::ClientGoalHandle<ActionT>;
    typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
    executor_->onActionSent();
    goal_revision_ = executor_->revision();
    ++goals_sent_;
    action_in_flight_status_ = "SENDING";

    if constexpr (std::is_same_v<ActionT, Through>) {
      options.feedback_callback = [this](
        typename Handle::SharedPtr,
        const std::shared_ptr<const Through::Feedback> feedback)
        {
          if (feedback) {
            executor_->onNavFeedback(feedback->number_of_poses_remaining);
            const auto st = executor_->status(steadySeconds());
            syncControlSelectorsAndSpeed(st);
          }
        };
    }

    options.goal_response_callback = [this](typename Handle::SharedPtr handle) {
        if (handle) {
          if constexpr (std::is_same_v<ActionT, Through>) {
            through_goal_ = handle;
          } else if constexpr (std::is_same_v<ActionT, Single>) {
            single_goal_ = handle;
          } else {
            spin_goal_ = handle;
          }
          executor_->onActionAccepted();
          ++goals_accepted_;
          action_in_flight_status_.clear();
        } else {
          executor_->onActionFinished(ActionResult::Rejected, steadySeconds());
          action_in_flight_status_ = "REJECTED";
          next_send_attempt_ = Clock::now() + 500ms;
        }
        publishStatus(false);
      };

    options.result_callback = [this](const typename Handle::WrappedResult & result) {
        through_goal_.reset();
        single_goal_.reset();
        spin_goal_.reset();
        action_in_flight_status_.clear();
        ActionResult mapped = ActionResult::Aborted;
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            mapped = ActionResult::Succeeded;
            break;
          case rclcpp_action::ResultCode::CANCELED:
            ++goals_canceled_;
            mapped = ActionResult::Canceled;
            break;
          default:
            mapped = ActionResult::Aborted;
            break;
        }
        executor_->onActionFinished(mapped, steadySeconds());
        publishPath();
        advance();
      };

    client->async_send_goal(goal, options);
  }

  template<typename ActionT>
  void cancelAction(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & goal)
  {
    if (!client->action_server_is_ready() || Clock::now() < next_cancel_attempt_) {
      return;
    }
    executor_->onCancelRequested();
    action_in_flight_status_ = "CANCELING";
    const auto revision = goal_revision_;
    using Reply = typename rclcpp_action::Client<ActionT>::CancelResponse;
    try {
      client->async_cancel_goal(goal, [this, revision](typename Reply::SharedPtr reply) {
          if (revision == goal_revision_ && reply->return_code != Reply::ERROR_NONE) {
            executor_->onCancelFailed();
          }
        });
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      executor_->onCancelFailed();
    }
    next_cancel_attempt_ = Clock::now() + 250ms;
  }

  template<typename ActionT>
  bool cancelAll(const typename rclcpp_action::Client<ActionT>::SharedPtr & client)
  {
    if (!client->action_server_is_ready()) {
      return false;
    }
    using Reply = typename rclcpp_action::Client<ActionT>::CancelResponse;
    ++clear_requests_in_flight_;
    client->async_cancel_all_goals([this](typename Reply::SharedPtr) {
        --clear_requests_in_flight_;
      });
    return true;
  }

  void advance()
  {
    const double t = steadySeconds();
    executor_->tick(t);
    const auto st = executor_->status(t);
    syncControlSelectorsAndSpeed(st);

    const auto directive = executor_->nextDirective();
    if (directive.kind == NavActionKind::ClearAll) {
      const bool through = cancelAll<Through>(through_);
      const bool single = cancelAll<Single>(single_);
      const bool spin = cancelAll<Spin>(spin_);
      if (through || single || spin) {
        ++clears_sent_;
        executor_->onClearSent();
      }
    } else if (clear_requests_in_flight_ == 0) {
      if (directive.kind == NavActionKind::CancelActive) {
        if (through_goal_) {cancelAction<Through>(through_, through_goal_);}
        if (single_goal_) {cancelAction<Single>(single_, single_goal_);}
        if (spin_goal_) {cancelAction<Spin>(spin_, spin_goal_);}
      } else if (Clock::now() >= next_send_attempt_) {
        if (directive.kind == NavActionKind::SendThroughPoses && !directive.poses.empty()) {
          if (through_->action_server_is_ready()) {
            syncControlSelectorsAndSpeed(st, true);
            Through::Goal goal;
            std_msgs::msg::Header hdr;
            hdr.stamp = now();
            hdr.frame_id = "map";
            goal.poses.reserve(directive.poses.size());
            for (const auto & p : directive.poses) {
              goal.poses.push_back(toPoseStamped(p, hdr));
            }
            sendAction<Through>(through_, goal);
          } else {
            action_in_flight_status_ = "WAITING_NAV2";
          }
        } else if (directive.kind == NavActionKind::SendToPose) {
          if (single_->action_server_is_ready()) {
            syncControlSelectorsAndSpeed(st, true);
            Single::Goal goal;
            std_msgs::msg::Header hdr;
            hdr.stamp = now();
            hdr.frame_id = "map";
            goal.pose = toPoseStamped(directive.target_pose, hdr);
            sendAction<Single>(single_, goal);
          } else {
            action_in_flight_status_ = "WAITING_NAV2";
          }
        } else if (directive.kind == NavActionKind::SendSpin) {
          if (spin_->action_server_is_ready()) {
            Spin::Goal goal;
            goal.target_yaw = static_cast<float>(directive.spin_delta_rad);
            goal.time_allowance = rclcpp::Duration::from_seconds(directive.spin_time_allowance_s);
            sendAction<Spin>(spin_, goal);
          } else {
            action_in_flight_status_ = "WAITING_NAV2";
          }
        }
      }
    }
    publishStatus(false);
  }

  void publishStatus(bool force_ws_broadcast)
  {
    const auto st = executor_->status(steadySeconds());
    std::string state_str = toString(st.state);
    if (!action_in_flight_status_.empty() &&
      (st.state == ExecutorState::Navigating || st.state == ExecutorState::HoldReturning ||
      st.state == ExecutorState::Spinning || st.state == ExecutorState::Orbiting ||
      st.state == ExecutorState::Returning))
    {
      state_str = action_in_flight_status_;
    }

    nlohmann::json doc;
    doc["type"] = "status";
    doc["version"] = 1;
    doc["state"] = state_str;
    doc["source"] = st.source;
    doc["mission_id"] = st.mission_id;
    doc["revision"] = st.revision;
    doc["waypoint_count"] = st.waypoint_count;
    doc["current_index"] = st.current_index;
    doc["current_waypoint_id"] = st.current_waypoint_id;
    doc["current_mode"] = st.current_mode;
    doc["nav_profile"] = toString(st.nav_profile);
    doc["hold_remaining_s"] = st.hold_remaining_s;
    doc["hold_distance_m"] = st.hold_distance_m;
    doc["hold_sub_mode"] = toString(st.hold_sub_mode);
    doc["orbit_lap"] = st.orbit_lap;
    doc["loop_iteration"] = st.loop_iteration;
    if (st.speed_limit_mps) {
      doc["speed_limit_mps"] = *st.speed_limit_mps;
    } else {
      doc["speed_limit_mps"] = nullptr;
    }
    doc["home_available"] = st.home_available;
    doc["estop_active"] = st.estop_active;
    doc["fcu_bridge_state"] = st.fcu_bridge_state;
    doc["error"] = st.error;
    // Legacy M3 counters
    doc["goal_revision"] = goal_revision_;
    doc["goals_sent"] = goals_sent_;
    doc["goals_accepted"] = goals_accepted_;
    doc["goals_canceled"] = goals_canceled_;
    doc["clears_sent"] = clears_sent_;

    const std::string payload = doc.dump();
    std_msgs::msg::String raw_msg;
    raw_msg.data = payload;
    status_pub_->publish(raw_msg);

    msg::MissionStatus typed;
    typed.header.stamp = now();
    typed.header.frame_id = "map";
    typed.state = state_str;
    typed.source = st.source;
    typed.mission_id = st.mission_id;
    typed.revision = st.revision;
    typed.waypoint_count = static_cast<uint32_t>(st.waypoint_count);
    typed.current_index = st.current_index;
    typed.current_waypoint_id = st.current_waypoint_id;
    typed.current_mode = st.current_mode;
    typed.nav_profile = toString(st.nav_profile);
    typed.hold_remaining_s = st.hold_remaining_s;
    typed.hold_distance_m = st.hold_distance_m;
    typed.orbit_lap = st.orbit_lap;
    typed.loop_iteration = st.loop_iteration;
    typed.speed_limit_active = st.speed_limit_mps.has_value();
    typed.speed_limit_mps = st.speed_limit_mps.value_or(0.0);
    typed.home_available = st.home_available;
    typed.estop_active = st.estop_active;
    typed.fcu_bridge_state = st.fcu_bridge_state;
    typed.error = st.error;
    typed_status_pub_->publish(typed);

    const bool log_changed = state_str != last_logged_state_ ||
      st.current_index != last_logged_index_ ||
      st.revision != last_logged_revision_;
    if (log_changed) {
      last_logged_state_ = state_str;
      last_logged_index_ = st.current_index;
      last_logged_revision_ = st.revision;
      if (st.state == ExecutorState::Failed && !st.error.empty()) {
        RCLCPP_WARN(
          get_logger(),
          "Mission state -> %s (source=%s mission_id=%s wp=%d/%zu id=%lld mode=%s error=%s)",
          state_str.c_str(), st.source.c_str(), st.mission_id.c_str(),
          st.current_index, st.waypoint_count,
          static_cast<long long>(st.current_waypoint_id),
          st.current_mode.c_str(), st.error.c_str());
      } else {
        RCLCPP_INFO(
          get_logger(),
          "Mission state -> %s (source=%s mission_id=%s wp=%d/%zu id=%lld mode=%s fcu_bridge=%s)",
          state_str.c_str(), st.source.c_str(), st.mission_id.c_str(),
          st.current_index, st.waypoint_count,
          static_cast<long long>(st.current_waypoint_id),
          st.current_mode.c_str(), st.fcu_bridge_state.c_str());
      }
    }

    const bool state_changed = state_str != last_broadcast_state_ ||
      st.current_index != last_broadcast_index_ ||
      st.revision != last_broadcast_revision_;
    if (ws_gateway_ && (force_ws_broadcast || state_changed)) {
      last_broadcast_state_ = state_str;
      last_broadcast_index_ = st.current_index;
      last_broadcast_revision_ = st.revision;
      ws_gateway_->broadcast(payload);
    }
  }

  void publishTelemetry()
  {
    const double now_s = steadySeconds();
    const auto st = executor_->status(now_s);
    telemetry_->setEstopActive(st.estop_active);
    const std::string payload = telemetry_->buildTelemetryJson(now_s, systemEpochMs());

    std_msgs::msg::String raw_msg;
    raw_msg.data = payload;
    telemetry_pub_->publish(raw_msg);

    if (ws_gateway_) {
      ws_gateway_->broadcastTelemetry(payload);
    }
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  Clock::time_point start_time_;
  bool allow_spin_{true};
  std::string mission_source_;
  ValidationConfig validation_config_;
  std::optional<GeoPoint> origin_;
  std::unique_ptr<MissionExecutor> executor_;
  std::unique_ptr<TelemetryAggregator> telemetry_;
  std::unique_ptr<WsGateway> ws_gateway_;
  std::mutex ws_rx_mutex_;
  std::deque<std::pair<uint64_t, std::string>> ws_rx_queue_;

  std::string standard_planner_id_, cautious_planner_id_;
  std::string standard_controller_id_, cautious_controller_id_;
  std::string general_goal_checker_id_, hold_goal_checker_id_;
  std::string last_planner_id_, last_controller_id_, last_goal_checker_id_;
  std::optional<double> last_speed_limit_published_;
  std::string last_broadcast_state_;
  int last_broadcast_index_{-2};
  uint64_t last_broadcast_revision_{0};
  std::string last_logged_state_;
  int last_logged_index_{-2};
  uint64_t last_logged_revision_{0};

  nav_msgs::msg::Path path_;
  std::string action_in_flight_status_;
  bool direct_hold_was_active_{false};
  uint64_t goal_revision_{}, goals_sent_{}, goals_accepted_{}, goals_canceled_{}, clears_sent_{};
  unsigned clear_requests_in_flight_{};
  std::optional<int64_t> pull_request_;
  Clock::time_point pull_deadline_{}, next_cancel_attempt_{}, next_send_attempt_{};

  rclcpp::Subscription<mavros_msgs::msg::WaypointList>::SharedPtr waypoints_sub_;
  rclcpp::Subscription<geographic_msgs::msg::GeoPointStamped>::SharedPtr origin_sub_;
  rclcpp::Subscription<mavros_msgs::msg::HomePosition>::SharedPtr home_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bridge_status_sub_;
  rclcpp::Subscription<nav2_msgs::msg::CollisionMonitorState>::SharedPtr collision_state_sub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr fcu_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr global_pos_sub_;
  rclcpp::Subscription<mavros_msgs::msg::GPSRAW>::SharedPtr gnss_raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<msg::MissionStatus>::SharedPtr typed_status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr telemetry_pub_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr speed_override_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr planner_selector_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr controller_selector_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr goal_checker_selector_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr hold_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr reverse_permit_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr direct_cmd_vel_pub_;

  rclcpp::Service<srv::SubmitMissionJson>::SharedPtr submit_srv_;
  rclcpp::Client<Pull>::SharedPtr pull_;
  rclcpp_action::Client<Through>::SharedPtr through_;
  rclcpp_action::Client<Single>::SharedPtr single_;
  rclcpp_action::Client<Spin>::SharedPtr spin_;
  rclcpp_action::ClientGoalHandle<Through>::SharedPtr through_goal_;
  rclcpp_action::ClientGoalHandle<Single>::SharedPtr single_goal_;
  rclcpp_action::ClientGoalHandle<Spin>::SharedPtr spin_goal_;
  rclcpp::TimerBase::SharedPtr pull_timer_, advance_timer_, hold_timer_, direct_hold_timer_,
    ws_drain_timer_, ws_status_timer_, ws_telemetry_timer_;
};

}  // namespace usv_mission_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<usv_mission_adapter::MissionAdapterNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("usv_mission_adapter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
