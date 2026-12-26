#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nlohmann/json.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/buffer_interface.h"

#include "usv_nmpc_controller/nmpc_core.hpp"
#include "usv_nmpc_controller/nmpc_constants.hpp"
#include "usv_nmpc_controller/reference_trajectory.hpp"
#include "usv_nmpc_controller/utils.hpp"

namespace usv_nmpc_controller
{
namespace
{
using Thrust = geometry_msgs::msg::Vector3Stamped;
using Path = nav_msgs::msg::Path;
using Status = std_msgs::msg::String;

struct PathTransform
{
  tf2::Transform local_from_plan = tf2::Transform::getIdentity();
  tf2::TimePoint stamp{};
  bool valid{};
};

struct Telemetry
{
  NmpcStepOutput out;
  builtin_interfaces::msg::Time stamp = builtin_interfaces::msg::Time();
  std::uint64_t solve_count{};
  bool collision_blocked{};
  bool pending{};
  std::uint8_t max_cost{0};
  double inflation_speed_scale{1.0};
};

struct CostmapEval
{
  bool lethal{false};
  std::uint8_t max_cost{0};
};

bool transformsApproxEqual(const tf2::Transform & a, const tf2::Transform & b)
{
  const auto origin_delta = a.getOrigin() - b.getOrigin();
  if (origin_delta.length2() > 1e-12) {
    return false;
  }
  const auto qa = a.getRotation();
  const auto qb = b.getRotation();
  const double dot = std::abs(
    qa.x() * qb.x() + qa.y() * qb.y() + qa.z() * qb.z() + qa.w() * qb.w());
  return dot > 1.0 - 1e-9;
}
}  // namespace

class NmpcController final : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & owner,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    auto node = owner.lock();
    if (!node) {
      throw nav2_core::InvalidController("USV NMPC parent node expired");
    }
    const auto param = [&](const char * suffix, auto value) {
        const auto key = name + "." + suffix;
        nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(value));
        return node->get_parameter(key).get_value<decltype(value)>();
      };
    try {
      if (!costmap) {
        throw std::invalid_argument("USV NMPC costmap is null");
      }
      NmpcConfig c;
      auto & h = c.hydro;
      h.mass = param("mass", h.mass);
      h.Iz = param("Iz", h.Iz);
      h.xg = param("xg", h.xg);
      h.d_thruster = param("d_thruster", h.d_thruster);
      h.Xu_dot = param("Xu_dot", h.Xu_dot);
      h.Yv_dot = param("Yv_dot", h.Yv_dot);
      h.Yr_dot = param("Yr_dot", h.Yr_dot);
      h.Nv_dot = param("Nv_dot", h.Nv_dot);
      h.Nr_dot = param("Nr_dot", h.Nr_dot);
      h.Xu = param("Xu", h.Xu);
      h.Yv = param("Yv", h.Yv);
      h.Yr = param("Yr", h.Yr);
      h.Nv = param("Nv", h.Nv);
      h.Nr = param("Nr", h.Nr);
      h.Xuu = param("Xuu", h.Xuu);
      h.Yvv = param("Yvv", h.Yvv);
      h.Yrr = param("Yrr", h.Yrr);
      h.Nvv = param("Nvv", h.Nvv);
      h.Nrr = param("Nrr", h.Nrr);
      half_length_ = param("half_length", 0.6);
      half_beam_ = param("half_beam", 0.31);
      const double t_max_forward = param("T_max_forward", 25.0);
      const double t_max_reverse = param("T_max_reverse", 25.0);
      const double cruise_max_reverse_thrust =
        param("cruise_max_reverse_thrust", 0.0);
      c.T_max = t_max_forward;
      const double bounded_rev = std::clamp(
        cruise_max_reverse_thrust, 0.0, std::abs(t_max_reverse));
      c.T_min = (bounded_rev > 0.0) ? -bounded_rev : 0.0;
      c.dT_max = param("dT_max", 80.0);
      c.cruise_speed = param("cruise_speed", 0.8);
      max_override_speed_ = param("max_override_speed", 1.2);
      c.eso_enabled = param("eso_enabled", true);
      c.gp_enabled = param("gp_enabled", true);
      c.ppo_enabled = param("ppo_enabled", true);
      approach_distance_ = param("approach_distance", 3.5);
      min_approach_speed_ = param("min_approach_speed", 0.25);
      wz_max_ = param("wz_max", 0.50);
      accel_max_ = param("accel_max", 0.45);
      approach_stop_distance_ = param("approach_stop_distance", 0.50);
      curvature_speed_limit_enabled_ = param("curvature_speed_limit_enabled", true);
      lat_accel_max_ = param("lat_accel_max", 0.38);
      curvature_wz_margin_ = param("curvature_wz_margin", 0.80);
      min_curvature_speed_ = param("min_curvature_speed", 0.35);
      curvature_decel_mps2_ = param("curvature_decel_mps2", 0.25);
      inflation_slowdown_cost_ = param(
        "inflation_slowdown_cost", static_cast<std::int64_t>(128));
      min_inflation_speed_scale_ = param("min_inflation_speed_scale", 0.45);
      const double transform_tolerance = param("transform_tolerance", 0.25);
      enable_costmap_collision_check_ = param("enable_costmap_collision_check", true);

      const double numeric_values[] = {
        h.mass, h.Iz, h.xg, h.d_thruster,
        h.Xu_dot, h.Yv_dot, h.Yr_dot, h.Nv_dot, h.Nr_dot,
        h.Xu, h.Yv, h.Yr, h.Nv, h.Nr,
        h.Xuu, h.Yvv, h.Yrr, h.Nvv, h.Nrr,
        half_length_, half_beam_, c.T_max, t_max_reverse, c.T_min, c.dT_max,
        c.cruise_speed, cruise_max_reverse_thrust, max_override_speed_,
        approach_distance_, min_approach_speed_, wz_max_, accel_max_,
        approach_stop_distance_, lat_accel_max_, curvature_wz_margin_,
        min_curvature_speed_, curvature_decel_mps2_, min_inflation_speed_scale_,
        transform_tolerance
      };
      for (double value : numeric_values) {
        if (!std::isfinite(value)) {
          throw std::invalid_argument("USV NMPC parameters must be finite");
        }
      }
      if (transform_tolerance < 0.0 || approach_distance_ < 0.0 ||
        min_approach_speed_ < 0.0 || c.cruise_speed < 0.0 ||
        max_override_speed_ <= 0.0 || half_length_ < 0.0 || half_beam_ < 0.0 ||
        cruise_max_reverse_thrust < 0.0 || t_max_reverse < 0.0 ||
        wz_max_ <= 0.0 || accel_max_ <= 0.0 || approach_stop_distance_ < 0.0 ||
        lat_accel_max_ <= 0.0 || curvature_wz_margin_ <= 0.0 ||
        curvature_wz_margin_ > 1.0 || min_curvature_speed_ < 0.0 ||
        curvature_decel_mps2_ <= 0.0 || inflation_slowdown_cost_ < 1 ||
        inflation_slowdown_cost_ > 252 || min_inflation_speed_scale_ <= 0.0 ||
        min_inflation_speed_scale_ > 1.0)
      {
        throw std::invalid_argument("Invalid USV NMPC configuration bounds");
      }

      cfg_ = c;
      tf_tolerance_ = tf2::durationFromSec(transform_tolerance);
      tf_ = std::move(tf);
      costmap_ = std::move(costmap);
      clock_ = node->get_clock();
      local_frame_ = costmap_->getGlobalFrameID();
      buildFootprintPoints();
      speed_limit_ = max_override_speed_;

      active_ = false;
      solve_count_ = 0;
      ref_sequence_ = 0;
      has_prev_tick_ = false;
      last_tick_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      reference_dirty_ = true;
      reference_error_.clear();
      telemetry_ = Telemetry{};
      active_stop_distance_ = approach_stop_distance_;
      inflation_speed_scale_ = 1.0;
      last_max_cost_ = 0;
      plan_ = Path{};
      ref_cache_ = ReferenceCache{};
      path_transform_ = PathTransform{};

      core_ = std::make_unique<NmpcCore>(cfg_);
      if (!core_->gp_hash_matched() && cfg_.gp_enabled) {
        RCLCPP_WARN(node->get_logger(),
          "%s: GP hash mismatch; continuing with Nav2 hydro + TrustGate arbitration (MC-1). "
          "Re-run retrain_gp_nav2_hydro.py to regenerate matched GP weights.",
          name.c_str());
      }

      thrust_pub_ = node->create_publisher<Thrust>("/usv/mppi_thrust", rclcpp::QoS(10));
      traj_pub_ = node->create_publisher<Path>("/nmpc/predicted_trajectory", rclcpp::QoS(10));
      status_pub_ = node->create_publisher<Status>("/nmpc/status", rclcpp::QoS(10));

      trajectory_msg_ = Path{};
      trajectory_msg_.header.frame_id = local_frame_;
      trajectory_msg_.poses.resize(static_cast<std::size_t>(kNmpcN + 1));
      for (auto & pose : trajectory_msg_.poses) {
        pose.header.frame_id = local_frame_;
      }

      timer_ = node->create_wall_timer(
        std::chrono::milliseconds(5), [this] {publishTelemetry();});
      timer_->cancel();
      RCLCPP_INFO(node->get_logger(), "%s uses USV NMPC controller", name.c_str());
    } catch (const nav2_core::InvalidController &) {
      throw;
    } catch (const std::exception & e) {
      throw nav2_core::InvalidController(e.what());
    }
  }

  void cleanup() override
  {
    const std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    const std::lock_guard<std::mutex> lock(mutex_);
    active_ = false;
    timer_.reset();
    core_.reset();
    traj_pub_.reset();
    status_pub_.reset();
    thrust_pub_.reset();
    costmap_.reset();
    tf_.reset();
    clock_.reset();
    plan_ = Path{};
    ref_cache_ = ReferenceCache{};
    path_transform_ = PathTransform{};
    trajectory_msg_ = Path{};
    telemetry_ = Telemetry{};
    active_stop_distance_ = approach_stop_distance_;
    inflation_speed_scale_ = 1.0;
    last_max_cost_ = 0;
    has_prev_tick_ = false;
    last_tick_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    reference_dirty_ = true;
    reference_error_.clear();
    solve_count_ = 0;
    ref_sequence_ = 0;
    footprint_points_.clear();
  }

  void activate() override
  {
    const std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    const std::lock_guard<std::mutex> lock(mutex_);
    if (core_) {
      core_->reset();
    }
    has_prev_tick_ = false;
    last_tick_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    telemetry_.pending = false;
    active_stop_distance_ = approach_stop_distance_;
    inflation_speed_scale_ = 1.0;
    last_max_cost_ = 0;
    solve_count_ = 0;
    if (traj_pub_) {
      traj_pub_->on_activate();
    }
    if (status_pub_) {
      status_pub_->on_activate();
    }
    if (thrust_pub_) {
      thrust_pub_->on_activate();
    }
    active_ = true;
    if (timer_) {
      timer_->reset();
    }
  }

  void deactivate() override
  {
    const std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    const std::lock_guard<std::mutex> lock(mutex_);
    active_ = false;
    if (timer_) {
      timer_->cancel();
    }
    has_prev_tick_ = false;
    last_tick_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    telemetry_.pending = false;
    active_stop_distance_ = approach_stop_distance_;
    inflation_speed_scale_ = 1.0;
    last_max_cost_ = 0;
    if (core_) {
      core_->reset();
    }
    if (thrust_pub_ && clock_) {
      Thrust msg;
      msg.header.stamp = clock_->now();
      msg.header.frame_id = "base_link";
      msg.vector.x = 0.0;
      msg.vector.y = 0.0;
      msg.vector.z = 0.0;
      thrust_pub_->publish(msg);
      thrust_pub_->on_deactivate();
    }
    if (status_pub_) {
      status_pub_->on_deactivate();
    }
    if (traj_pub_) {
      traj_pub_->on_deactivate();
    }
  }

  void setPlan(const Path & plan) override
  {
    PathTransform refreshed;
    bool have_refreshed = false;
    if (!plan.header.frame_id.empty()) {
      have_refreshed = lookupPathTransform(plan.header.frame_id, tf_tolerance_, refreshed);
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!core_) {
      plan_ = plan;
      reference_dirty_ = true;
      return;
    }
    bool same_goal = false;
    if (!plan_.poses.empty() && !plan.poses.empty() &&
      path_transform_.valid &&
      (have_refreshed || plan.header.frame_id == local_frame_))
    {
      const auto & previous = plan_.poses.back().pose.position;
      const auto & next = plan.poses.back().pose.position;
      const tf2::Vector3 previous_goal =
        path_transform_.local_from_plan * tf2::Vector3(previous.x, previous.y, 0.0);
      const tf2::Transform next_transform = have_refreshed ?
        refreshed.local_from_plan : tf2::Transform::getIdentity();
      const tf2::Vector3 next_goal =
        next_transform * tf2::Vector3(next.x, next.y, 0.0);
      same_goal = std::hypot(
        next_goal.x() - previous_goal.x(), next_goal.y() - previous_goal.y()) < 0.5;
    } else if (!plan_.poses.empty() && !plan.poses.empty() &&
      plan_.header.frame_id == plan.header.frame_id)
    {
      const auto & previous = plan_.poses.back().pose.position;
      const auto & next = plan.poses.back().pose.position;
      same_goal = std::hypot(next.x - previous.x, next.y - previous.y) < 0.5;
    }
    if (same_goal) {
      core_->reset_path_progress();
    } else {
      core_->reset();
      has_prev_tick_ = false;
      last_tick_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      inflation_speed_scale_ = 1.0;
      last_max_cost_ = 0;
    }
    plan_ = plan;
    reference_dirty_ = true;
    if (plan_.poses.empty() || plan_.header.frame_id.empty()) {
      path_transform_ = PathTransform{};
      ref_cache_ = ReferenceCache{};
      return;
    }
    if (have_refreshed) {
      path_transform_ = refreshed;
    } else if (plan_.header.frame_id == local_frame_) {
      path_transform_ = PathTransform{};
      path_transform_.local_from_plan = tf2::Transform::getIdentity();
      path_transform_.stamp = tf2::TimePointZero;
      path_transform_.valid = true;
    } else {
      path_transform_ = PathTransform{};
    }
    if (path_transform_.valid) {
      rebuildReferenceLocked();
    }
  }

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!core_ || !std::isfinite(speed_limit)) {
      return;
    }
    const double ceiling = max_override_speed_;
    double next_limit = speed_limit_;
    if (speed_limit == 0.0) {
      next_limit = ceiling;
    } else {
      const double candidate = percentage ? speed_limit * ceiling / 100.0 : speed_limit;
      next_limit = std::clamp(candidate, 0.0, ceiling);
    }
    if (std::abs(next_limit - speed_limit_) <= 1e-9) {
      return;
    }
    speed_limit_ = next_limit;
    reference_dirty_ = true;
    if (!plan_.poses.empty() && path_transform_.valid) {
      rebuildReferenceLocked();
    }
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!active_ || !core_ || plan_.poses.empty() || plan_.header.frame_id.empty()) {
      throw nav2_core::InvalidPath("USV NMPC has no active reference path");
    }
    const auto now = clock_->now();
    if (now.nanoseconds() <= 0) {
      throw nav2_core::NoValidControl("USV NMPC clock is not ready");
    }

    bool transform_updated = false;
    if (plan_.header.frame_id == local_frame_) {
      if (!path_transform_.valid) {
        path_transform_ = PathTransform{};
        path_transform_.local_from_plan = tf2::Transform::getIdentity();
        path_transform_.stamp = tf2::TimePointZero;
        path_transform_.valid = true;
        transform_updated = true;
      }
    } else {
      PathTransform updated;
      const tf2::Duration timeout = path_transform_.valid ?
        tf2::Duration::zero() : tf_tolerance_;
      if (lookupPathTransform(plan_.header.frame_id, timeout, updated)) {
        if (!path_transform_.valid ||
          !transformsApproxEqual(updated.local_from_plan, path_transform_.local_from_plan))
        {
          transform_updated = true;
        }
        path_transform_ = updated;
      }
      if (!path_transform_.valid) {
        throw nav2_core::ControllerTFError("USV NMPC path transform is unavailable");
      }
      (void)pathTransformChecked(pose.header.stamp);
    }

    double px = 0.0;
    double py = 0.0;
    double psi = 0.0;
    poseInLocal(pose, px, py, psi);
    const double u = velocity.linear.x;
    const double v = velocity.linear.y;
    const double r = velocity.angular.z;
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(psi) ||
      !std::isfinite(u) || !std::isfinite(v) || !std::isfinite(r))
    {
      throw nav2_core::NoValidControl("Non-finite odometry in USV NMPC");
    }

    if (goal_checker != nullptr) {
      geometry_msgs::msg::Pose pose_tolerance{};
      geometry_msgs::msg::Twist velocity_tolerance{};
      (void)goal_checker->getTolerances(pose_tolerance, velocity_tolerance);
      const double xy_tolerance = std::max(
        std::abs(pose_tolerance.position.x),
        std::abs(pose_tolerance.position.y));
      if (std::isfinite(xy_tolerance) && xy_tolerance > 1e-3) {
        const double desired_stop_dist =
          std::min(approach_stop_distance_, 0.5 * xy_tolerance);
        if (std::abs(desired_stop_dist - active_stop_distance_) > 1e-3) {
          active_stop_distance_ = desired_stop_dist;
          reference_dirty_ = true;
        }
      }
    }

    if (reference_dirty_ || transform_updated) {
      if (!rebuildReferenceLocked()) {
        throw nav2_core::NoValidControl(
          reference_error_.empty() ? "USV NMPC reference path is invalid" : reference_error_);
      }
      if (transform_updated) {
        core_->reset_path_progress();
      }
    }

    const double effective_cruise = std::max(0.0, std::min(cfg_.cruise_speed, speed_limit_));
    Vector6d state6;
    state6 << px, py, psi, u, v, r;

    double dt_ctrl = has_prev_tick_ ? (now - last_tick_time_).seconds() : kNmpcCtrlDt;
    if (has_prev_tick_ && (dt_ctrl <= 0.0 || dt_ctrl > 0.6)) {
      core_->reset();
      has_prev_tick_ = false;
      dt_ctrl = kNmpcCtrlDt;
    }
    dt_ctrl = std::clamp(dt_ctrl, 1e-3, kNmpcDt);

    const CostmapEval cur_eval = evaluateFootprintCost(px, py, psi);
    const double step_speed_scale = std::min(
      inflation_speed_scale_,
      computeInflationTargetScale(cur_eval.max_cost));
    CostmapEval pred_eval;
    const auto collision_cb = [this, &pred_eval](
      const Eigen::Matrix<double, 6, kNmpcN + 1> & x_pred) {
        pred_eval = evaluateTrajectoryCostmap(x_pred);
        return pred_eval.lethal;
      };

    const auto record_failure = [&](const NmpcStepOutput & failure) {
        if (failure.collision_blocked) {
          telemetry_.max_cost = pred_eval.max_cost;
          inflation_speed_scale_ = std::min(
            inflation_speed_scale_, min_inflation_speed_scale_);
        } else {
          telemetry_.max_cost = cur_eval.max_cost;
        }
        telemetry_.inflation_speed_scale = inflation_speed_scale_;
        telemetry_.out = failure;
        telemetry_.stamp = now;
        telemetry_.solve_count = solve_count_;
        telemetry_.collision_blocked = failure.collision_blocked;
        telemetry_.pending = true;
      };

    NmpcStepOutput out;
    try {
      out = core_->step(
        state6, ref_cache_, effective_cruise, dt_ctrl, collision_cb,
        step_speed_scale);
    } catch (const std::exception & e) {
      out = NmpcStepOutput{};
      out.error = e.what();
      record_failure(out);
      publishThrust(now, 0.0, 0.0);
      core_->notify_zero_thrust_applied();
      last_tick_time_ = now;
      has_prev_tick_ = true;
      throw nav2_core::NoValidControl(e.what());
    }
    if (!out.valid) {
      record_failure(out);
      publishThrust(now, 0.0, 0.0);
      core_->notify_zero_thrust_applied();
      last_tick_time_ = now;
      has_prev_tick_ = true;
      throw nav2_core::NoValidControl(
        out.error.empty() ? "USV NMPC failed to find a valid trajectory" : out.error);
    }

    last_tick_time_ = now;
    has_prev_tick_ = true;
    ++solve_count_;
    const std::uint8_t combined_cost =
      std::max(cur_eval.max_cost, pred_eval.max_cost);
    last_max_cost_ = combined_cost;
    inflation_speed_scale_ = filterInflationScale(
      step_speed_scale, computeInflationTargetScale(combined_cost));
    telemetry_.out = out;
    telemetry_.stamp = now;
    telemetry_.solve_count = solve_count_;
    telemetry_.collision_blocked = false;
    telemetry_.max_cost = combined_cost;
    telemetry_.inflation_speed_scale = inflation_speed_scale_;
    telemetry_.pending = true;

    publishThrust(now, out.T_left, out.T_right);

    geometry_msgs::msg::TwistStamped output;
    output.header.stamp = now;
    output.header.frame_id = "base_link";
    const double alpha = std::clamp(dt_ctrl / kNmpcDt, 0.0, 1.0);
    const double u0 = out.X_pred(3, 0);
    const double u1 = out.X_pred(3, 1);
    const double r0 = out.X_pred(5, 0);
    const double r1 = out.X_pred(5, 1);
    output.twist.linear.x = (1.0 - alpha) * u0 + alpha * u1;
    output.twist.angular.z = (1.0 - alpha) * r0 + alpha * r1;
    return output;
  }

private:
  bool lookupPathTransform(
    const std::string & source, tf2::Duration timeout, PathTransform & result)
  {
    if (source == local_frame_) {
      result.local_from_plan = tf2::Transform::getIdentity();
      result.stamp = tf2::TimePointZero;
      result.valid = true;
      return true;
    }
    if (!tf_) {
      return false;
    }
    try {
      const auto transform = tf_->lookupTransform(
        local_frame_, source, tf2::TimePointZero, timeout);
      tf2::fromMsg(transform.transform, result.local_from_plan);
      result.stamp = tf2_ros::fromMsg(transform.header.stamp);
      result.valid = true;
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  const tf2::Transform & pathTransformChecked(
    const builtin_interfaces::msg::Time & stamp) const
  {
    const auto requested = tf2_ros::fromMsg(stamp);
    const auto delta = requested - path_transform_.stamp;
    const bool stale = requested != tf2::TimePointZero &&
      path_transform_.stamp != tf2::TimePointZero &&
      (delta > tf_tolerance_ || delta < -tf_tolerance_);
    if (!path_transform_.valid || stale) {
      throw nav2_core::ControllerTFError(
        "USV NMPC path transform is unavailable or stale");
    }
    return path_transform_.local_from_plan;
  }

  void poseInLocal(
    const geometry_msgs::msg::PoseStamped & pose,
    double & x, double & y, double & psi) const
  {
    if (pose.header.frame_id.empty() || pose.header.frame_id == local_frame_) {
      x = pose.pose.position.x;
      y = pose.pose.position.y;
      psi = tf2::getYaw(pose.pose.orientation);
      return;
    }
    tf2::Transform robot;
    tf2::fromMsg(pose.pose, robot);
    if (pose.header.frame_id == plan_.header.frame_id &&
      plan_.header.frame_id != local_frame_)
    {
      const auto & local_from_plan = pathTransformChecked(pose.header.stamp);
      robot = local_from_plan * robot;
    } else {
      if (!tf_) {
        throw nav2_core::ControllerTFError("USV NMPC TF buffer is unavailable");
      }
      try {
        const auto transform = tf_->lookupTransform(
          local_frame_, pose.header.frame_id,
          tf2_ros::fromMsg(pose.header.stamp), tf_tolerance_);
        tf2::Transform local_from_pose;
        tf2::fromMsg(transform.transform, local_from_pose);
        robot = local_from_pose * robot;
      } catch (const tf2::TransformException &) {
        throw nav2_core::ControllerTFError("USV NMPC pose transform is unavailable");
      }
    }
    x = robot.getOrigin().x();
    y = robot.getOrigin().y();
    psi = tf2::getYaw(robot.getRotation());
  }

  void buildFootprintPoints()
  {
    footprint_points_.clear();
    const double hl = half_length_;
    const double hb = half_beam_;
    const double xs[] = {-hl, -0.5 * hl, 0.0, 0.5 * hl, hl};
    for (double x : xs) {
      footprint_points_.emplace_back(x, hb);
      footprint_points_.emplace_back(x, -hb);
    }
    const double ys[] = {-0.5 * hb, 0.0, 0.5 * hb};
    for (double y : ys) {
      footprint_points_.emplace_back(hl, y);
      footprint_points_.emplace_back(-hl, y);
    }
    footprint_points_.emplace_back(0.0, 0.0);
  }

  CostmapEval evaluateFootprintCost(double x, double y, double psi) const
  {
    CostmapEval eval;
    if (!enable_costmap_collision_check_ || !costmap_) {
      return eval;
    }
    auto * map = costmap_->getCostmap();
    if (map == nullptr || map->getSizeInCellsX() == 0 || map->getSizeInCellsY() == 0) {
      return eval;
    }
    const std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(psi)) {
      eval.lethal = true;
      return eval;
    }
    const double c = std::cos(psi);
    const double s = std::sin(psi);
    for (const auto & point : footprint_points_) {
      const double wx = x + c * point.first - s * point.second;
      const double wy = y + s * point.first + c * point.second;
      unsigned int mx = 0;
      unsigned int my = 0;
      if (map->worldToMap(wx, wy, mx, my)) {
        const auto cost = static_cast<std::uint8_t>(map->getCost(mx, my));
        if (cost > eval.max_cost) {
          eval.max_cost = cost;
        }
        if (cost >= 253) {
          eval.lethal = true;
        }
      }
    }
    return eval;
  }

  CostmapEval evaluateTrajectoryCostmap(
    const Eigen::Matrix<double, 6, kNmpcN + 1> & x_pred) const
  {
    CostmapEval eval;
    if (!enable_costmap_collision_check_ || !costmap_) {
      return eval;
    }
    auto * map = costmap_->getCostmap();
    if (map == nullptr || map->getSizeInCellsX() == 0 || map->getSizeInCellsY() == 0) {
      return eval;
    }
    const std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    for (int k = 1; k <= kNmpcN; ++k) {
      const double x = x_pred(0, k);
      const double y = x_pred(1, k);
      const double psi = x_pred(2, k);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(psi)) {
        eval.lethal = true;
        continue;
      }
      const double c = std::cos(psi);
      const double s = std::sin(psi);
      for (const auto & point : footprint_points_) {
        const double wx = x + c * point.first - s * point.second;
        const double wy = y + s * point.first + c * point.second;
        unsigned int mx = 0;
        unsigned int my = 0;
        if (map->worldToMap(wx, wy, mx, my)) {
          const auto cost = static_cast<std::uint8_t>(map->getCost(mx, my));
          if (cost > eval.max_cost) {
            eval.max_cost = cost;
          }
          if (cost >= 253) {
            eval.lethal = true;
          }
        }
      }
    }
    return eval;
  }

  double computeInflationTargetScale(std::uint8_t max_cost) const
  {
    const double cost = static_cast<double>(max_cost);
    const double low = static_cast<double>(inflation_slowdown_cost_);
    if (cost < low) {
      return 1.0;
    }
    if (max_cost >= 252 || low >= 252.0) {
      return min_inflation_speed_scale_;
    }
    const double ratio = (cost - low) / (252.0 - low);
    return 1.0 + ratio * (min_inflation_speed_scale_ - 1.0);
  }

  double filterInflationScale(double cur, double target) const
  {
    const double alpha = target < cur ? 0.5 : 0.2;
    return std::clamp(
      cur + alpha * (target - cur), min_inflation_speed_scale_, 1.0);
  }

  void publishThrust(const rclcpp::Time & stamp, double left, double right)
  {
    if (!thrust_pub_) {
      return;
    }
    Thrust msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "base_link";
    msg.vector.x = left;
    msg.vector.y = right;
    msg.vector.z = 0.0;
    thrust_pub_->publish(msg);
  }

  bool rebuildReferenceLocked()
  {
    ReferenceInput ref_input;
    ref_cache_ = ReferenceCache{};
    reference_error_.clear();
    reference_dirty_ = true;
    if (plan_.poses.empty()) {
      reference_error_ = "USV NMPC reference path is empty";
      return false;
    }
    if (plan_.header.frame_id.empty()) {
      reference_error_ = "USV NMPC reference path has no frame";
      return false;
    }
    if (!path_transform_.valid) {
      reference_error_ = "USV NMPC reference transform is unavailable";
      return false;
    }

    const auto & transform = path_transform_.local_from_plan;
    const std::size_t plan_size = plan_.poses.size();
    std::vector<double> plan_x;
    std::vector<double> plan_y;
    plan_x.reserve(plan_size);
    plan_y.reserve(plan_size);
    for (const auto & stamped_pose : plan_.poses) {
      const auto & point = stamped_pose.pose.position;
      const tf2::Vector3 transformed = transform * tf2::Vector3(point.x, point.y, point.z);
      plan_x.push_back(transformed.x());
      plan_y.push_back(transformed.y());
    }

    std::vector<double> cumulative(plan_size, 0.0);
    for (std::size_t i = 1; i < plan_size; ++i) {
      cumulative[i] = cumulative[i - 1] +
        std::hypot(plan_x[i] - plan_x[i - 1], plan_y[i] - plan_y[i - 1]);
    }
    const double total_length = cumulative.back();
    std::vector<double> sample_x;
    std::vector<double> sample_y;
    const double spacing = 0.25;
    if (total_length < 1e-6) {
      sample_x.push_back(plan_x.front());
      sample_y.push_back(plan_y.front());
    } else {
      sample_x.reserve(static_cast<std::size_t>(total_length / spacing) + 2);
      sample_y.reserve(static_cast<std::size_t>(total_length / spacing) + 2);
      std::size_t segment = 0;
      const auto append_sample = [&](double arc) {
          while (segment + 1 < cumulative.size() &&
            cumulative[segment + 1] + 1e-9 < arc)
          {
            ++segment;
          }
          if (segment + 1 >= cumulative.size()) {
            sample_x.push_back(plan_x.back());
            sample_y.push_back(plan_y.back());
            return;
          }
          const double segment_length = cumulative[segment + 1] - cumulative[segment];
          double ratio = segment_length > 1e-9 ?
            (arc - cumulative[segment]) / segment_length : 0.0;
          ratio = std::clamp(ratio, 0.0, 1.0);
          sample_x.push_back(
            plan_x[segment] + ratio * (plan_x[segment + 1] - plan_x[segment]));
          sample_y.push_back(
            plan_y[segment] + ratio * (plan_y[segment + 1] - plan_y[segment]));
        };
      const int full_steps = static_cast<int>(
        std::floor(total_length / spacing + 1e-9));
      for (int step = 0; step <= full_steps; ++step) {
        append_sample(std::min(static_cast<double>(step) * spacing, total_length));
      }
      if (static_cast<double>(full_steps) * spacing < total_length - 1e-6) {
        append_sample(total_length);
      }
    }

    const std::size_t count = sample_x.size();
    std::vector<double> headings(count, 0.0);
    if (count == 1) {
      tf2::Quaternion quaternion;
      tf2::fromMsg(plan_.poses.front().pose.orientation, quaternion);
      const tf2::Quaternion local_quaternion = transform.getRotation() * quaternion;
      headings[0] = tf2::getYaw(local_quaternion);
    } else {
      for (std::size_t i = 0; i < count; ++i) {
        std::size_t first = 0;
        std::size_t second = 0;
        if (i == 0) {
          first = 0;
          second = 1;
        } else if (i + 1 == count) {
          first = i - 1;
          second = i;
        } else {
          first = i - 1;
          second = i + 1;
        }
        const double dx = sample_x[second] - sample_x[first];
        const double dy = sample_y[second] - sample_y[first];
        if (std::hypot(dx, dy) > 1e-9) {
          headings[i] = std::atan2(dy, dx);
        } else if (i > 0) {
          headings[i] = headings[i - 1];
        } else {
          headings[i] = 0.0;
        }
      }
    }

    std::vector<double> arcs(count, 0.0);
    for (std::size_t i = 1; i < count; ++i) {
      arcs[i] = arcs[i - 1] +
        std::hypot(sample_x[i] - sample_x[i - 1], sample_y[i] - sample_y[i - 1]);
    }
    const double total_arc = arcs.back();
    const double target_speed = std::max(
      0.0, std::min(cfg_.cruise_speed, speed_limit_));
    const double approach_distance = std::max(0.0, approach_distance_);
    const double stop_dist = std::min(
      std::max(0.0, active_stop_distance_), approach_distance);
    const double end_speed = std::min(
      std::max(0.0, min_approach_speed_), target_speed);
    std::vector<double> speeds(count, target_speed);
    if (approach_distance > 1e-9) {
      for (std::size_t i = 0; i < count; ++i) {
        const double remaining = std::max(0.0, total_arc - arcs[i]);
        if (remaining < approach_distance) {
          const double linear_target = target_speed *
            std::clamp(remaining / approach_distance, 0.0, 1.0);
          if (stop_dist > 1e-4 && remaining < stop_dist) {
            const double taper = std::clamp(remaining / stop_dist, 0.0, 1.0);
            speeds[i] = std::min(
              target_speed, std::max(linear_target, end_speed * taper));
          } else {
            speeds[i] = std::min(
              target_speed, std::max(end_speed, linear_target));
          }
        }
      }
    }

    if (curvature_speed_limit_enabled_ && count >= 7 && total_arc >= 2.0) {
      constexpr std::size_t kSpan = 3;
      std::vector<double> smooth_kappa(count, 0.0);
      for (std::size_t i = kSpan; i + kSpan < count; ++i) {
        const double ds = arcs[i + kSpan] - arcs[i - kSpan];
        if (ds > 1e-6) {
          smooth_kappa[i] = std::abs(wrap_to_pi(
            headings[i + kSpan] - headings[i - kSpan])) / ds;
        }
      }
      for (std::size_t i = 0; i < kSpan; ++i) {
        smooth_kappa[i] = smooth_kappa[kSpan];
      }
      for (std::size_t i = count - kSpan; i < count; ++i) {
        smooth_kappa[i] = smooth_kappa[count - kSpan - 1];
      }
      for (std::size_t i = 0; i < count; ++i) {
        const double kappa = smooth_kappa[i];
        if (kappa <= 1e-4) {
          continue;
        }
        const double u_lat = std::sqrt(lat_accel_max_ / kappa);
        const double u_wz = (curvature_wz_margin_ * wz_max_) / kappa;
        const double u_pt = std::max(
          std::min(min_curvature_speed_, target_speed),
          std::min(u_lat, u_wz));
        speeds[i] = std::min(speeds[i], u_pt);
      }
      for (std::size_t i = count - 1; i > 0; --i) {
        const double ds = arcs[i] - arcs[i - 1];
        speeds[i - 1] = std::min(
          speeds[i - 1],
          std::sqrt(speeds[i] * speeds[i] + 2.0 * curvature_decel_mps2_ * ds));
      }
      for (std::size_t i = 1; i < count; ++i) {
        const double ds = arcs[i] - arcs[i - 1];
        speeds[i] = std::min(
          speeds[i],
          std::sqrt(speeds[i - 1] * speeds[i - 1] + 2.0 * accel_max_ * ds));
      }
    }

    std::vector<double> yaw_rates(count, 0.0);
    if (count >= 2) {
      std::vector<double> segment_kappa(count - 1, 0.0);
      for (std::size_t i = 0; i + 1 < count; ++i) {
        const double ds = std::max(1e-6, arcs[i + 1] - arcs[i]);
        const double dpsi = wrap_to_pi(headings[i + 1] - headings[i]);
        segment_kappa[i] = dpsi / ds;
      }
      for (std::size_t i = 0; i < count; ++i) {
        double kappa = 0.0;
        if (i == 0) {
          kappa = segment_kappa[0];
        } else if (i + 1 == count) {
          kappa = segment_kappa[count - 2];
        } else {
          kappa = 0.5 * (segment_kappa[i - 1] + segment_kappa[i]);
        }
        yaw_rates[i] = speeds[i] * kappa;
      }
    }

    std::vector<double> times(count, 0.0);
    for (std::size_t i = 1; i < count; ++i) {
      const double ds = arcs[i] - arcs[i - 1];
      const double average_speed = std::max(
        0.05, 0.5 * (speeds[i - 1] + speeds[i]));
      times[i] = times[i - 1] + ds / average_speed;
    }

    std::vector<double> accelerations(count, 0.0);
    if (count >= 2) {
      std::vector<double> segment_accel(count - 1, 0.0);
      for (std::size_t i = 0; i + 1 < count; ++i) {
        const double dt = times[i + 1] - times[i];
        segment_accel[i] = dt > 1e-9 ? (speeds[i + 1] - speeds[i]) / dt : 0.0;
      }
      for (std::size_t i = 0; i < count; ++i) {
        if (i == 0) {
          accelerations[i] = segment_accel[0];
        } else if (i + 1 == count) {
          accelerations[i] = segment_accel[count - 2];
        } else {
          accelerations[i] = 0.5 * (segment_accel[i - 1] + segment_accel[i]);
        }
      }
    }

    ref_input.path.resize(count);
    ref_input.profile.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
      ref_input.path[i] = {sample_x[i], sample_y[i], headings[i]};
      ref_input.profile[i] = {
        speeds[i], accelerations[i], yaw_rates[i], times[i]};
    }
    const auto stamp = plan_.header.stamp;
    if (stamp.sec != 0 || stamp.nanosec != 0) {
      ref_input.path_stamp = {
        static_cast<int>(stamp.sec), static_cast<int>(stamp.nanosec)};
      ref_input.profile_stamp = ref_input.path_stamp;
    }
    ++ref_sequence_;
    ref_input.path_sequence = ref_sequence_;
    ref_input.profile_sequence = ref_sequence_;
    try {
      ref_cache_ = ReferenceCache::build(ref_input, target_speed, 0.6);
    } catch (const std::exception & e) {
      reference_error_ = e.what();
      ref_cache_ = ReferenceCache{};
      reference_dirty_ = true;
      return false;
    }
    reference_dirty_ = false;
    return true;
  }

  void publishTelemetry()
  {
    const std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    Telemetry sample;
    {
      const std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock || !active_) {
        return;
      }
      if (telemetry_.pending) {
        sample = telemetry_;
        telemetry_.pending = false;
      }
    }
    if (!sample.pending) {
      return;
    }
    if (traj_pub_ && sample.out.valid) {
      trajectory_msg_.header.stamp = sample.stamp;
      trajectory_msg_.header.frame_id = local_frame_;
      for (int t = 0; t <= kNmpcN; ++t) {
        auto & pose = trajectory_msg_.poses[static_cast<std::size_t>(t)];
        pose.header.stamp = rclcpp::Time(sample.stamp) +
          rclcpp::Duration::from_seconds(static_cast<double>(t) * kNmpcDt);
        pose.header.frame_id = local_frame_;
        pose.pose.position.x = sample.out.X_pred(0, t);
        pose.pose.position.y = sample.out.X_pred(1, t);
        pose.pose.position.z = 0.0;
        const double psi = sample.out.X_pred(2, t);
        pose.pose.orientation.x = 0.0;
        pose.pose.orientation.y = 0.0;
        pose.pose.orientation.z = std::sin(0.5 * psi);
        pose.pose.orientation.w = std::cos(0.5 * psi);
      }
      traj_pub_->publish(trajectory_msg_);
    }
    if (status_pub_) {
      Status status;
      status.data = nlohmann::json{
        {"solve_count", sample.solve_count},
        {"solve_ms", sample.out.solve_ms},
        {"policy_ms", sample.out.policy_ms},
        {"beta_gp", sample.out.beta_gp},
        {"gp_hash_matched", sample.out.gp_hash_matched},
        {"q_ct", sample.out.q_ct},
        {"q_psi", sample.out.q_psi},
        {"rd", sample.out.rd},
        {"rho_eso", sample.out.rho_eso},
        {"T_left", sample.out.T_left},
        {"T_right", sample.out.T_right},
        {"collision_blocked", sample.collision_blocked},
        {"max_cost", static_cast<unsigned int>(sample.max_cost)},
        {"inflation_speed_scale", sample.inflation_speed_scale}
      }.dump();
      status_pub_->publish(status);
    }
  }

  std::mutex mutex_;
  std::mutex publication_mutex_;
  bool active_{};
  tf2::Duration tf_tolerance_{};
  std::string local_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_lifecycle::LifecyclePublisher<Path>::SharedPtr traj_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Status>::SharedPtr status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Thrust>::SharedPtr thrust_pub_;
  std::unique_ptr<NmpcCore> core_;
  NmpcConfig cfg_;
  double half_length_{0.6};
  double half_beam_{0.31};
  double max_override_speed_{1.2};
  double speed_limit_{1.2};
  double approach_distance_{3.5};
  double min_approach_speed_{0.25};
  double wz_max_{0.50};
  double accel_max_{0.45};
  double approach_stop_distance_{0.50};
  bool curvature_speed_limit_enabled_{true};
  double lat_accel_max_{0.38};
  double curvature_wz_margin_{0.80};
  double min_curvature_speed_{0.35};
  double curvature_decel_mps2_{0.25};
  std::int64_t inflation_slowdown_cost_{128};
  double min_inflation_speed_scale_{0.45};
  double active_stop_distance_{0.50};
  double inflation_speed_scale_{1.0};
  std::uint8_t last_max_cost_{0};
  bool enable_costmap_collision_check_{true};
  std::vector<std::pair<double, double>> footprint_points_;
  Path plan_;
  Path trajectory_msg_;
  ReferenceCache ref_cache_;
  PathTransform path_transform_;
  Telemetry telemetry_;
  rclcpp::Time last_tick_time_{0, 0, RCL_ROS_TIME};
  bool has_prev_tick_{false};
  bool reference_dirty_{true};
  std::string reference_error_;
  std::uint64_t solve_count_{};
  std::uint64_t ref_sequence_{};
};
}  // namespace usv_nmpc_controller

PLUGINLIB_EXPORT_CLASS(usv_nmpc_controller::NmpcController, nav2_core::Controller)
