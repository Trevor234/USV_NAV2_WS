#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_util/node_utils.hpp"
#include "nlohmann/json.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "usv_mppi_cuda/mppi_math.hpp"
#include "usv_mppi_cuda/mppi_solver.hpp"
#include "usv_mppi_cuda/path_projection.hpp"

namespace usv_mppi_cuda
{
namespace
{
using Thrust = geometry_msgs::msg::Vector3Stamped;
using Path = nav_msgs::msg::Path;
using Status = std_msgs::msg::String;
using SteadyClock = std::chrono::steady_clock;

State planar(const geometry_msgs::msg::Pose & pose)
{
  return {static_cast<float>(pose.position.x), static_cast<float>(pose.position.y),
    static_cast<float>(tf2::getYaw(pose.orientation))};
}

struct PathTransform
{
  tf2::Transform local_from_plan = tf2::Transform::getIdentity();
  tf2::TimePoint stamp{};
  bool valid{};
};

struct Telemetry
{
  std::array<State, max_time_steps + 1> states{};
  builtin_interfaces::msg::Time stamp;
  Solution solution;
  float solve_ms{}, u_cmd{}, r_cmd{};
  bool pending{};
};
}  // namespace

class MppiController final : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & owner,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    auto node = owner.lock();
    if (!node) {throw nav2_core::InvalidController("USV MPPI parent node expired");}
    const auto param = [&](const char * suffix, auto value) {
        const auto key = name + "." + suffix;
        nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(value));
        return node->get_parameter(key).get_value<decltype(value)>();
      };
    const auto number = [&](const char * key, float & value) {
        value = static_cast<float>(param(key, static_cast<double>(value)));
      };
    try {
      Settings c;
      c.model = parseMotionModel(param("motion_model", std::string("lag_diffdrive")));
      c.batch_size = param("batch_size", c.batch_size);
      c.time_steps = param("time_steps", c.time_steps);
      c.iteration_count = param("iteration_count", c.iteration_count);
      c.fossen_substeps = param("fossen_substeps", c.fossen_substeps);
      const auto seed = param("seed", 42);
      if (seed < 0) {throw std::invalid_argument("MPPI seed must be nonnegative");}
      c.seed = static_cast<std::uint64_t>(seed);
      number("model_dt", c.model_dt);
      double frequency = 20.0;
      node->get_parameter("controller_frequency", frequency);
      c.control_dt = static_cast<float>(1.0 / frequency);
      if (std::abs(c.control_dt - c.model_dt) < 1.e-6f) {c.control_dt = c.model_dt;}
      number("temperature", c.temperature);
      number("noise_corr_rho", c.noise_corr_rho);
      if (c.model == MotionModel::fossen_3dof) {
        c.noise_std = {2.5f, 2.5f};
      }
      number("noise_std_a", c.noise_std.a);
      number("noise_std_b", c.noise_std.b);
      number("cruise_speed", c.cruise_speed);
      number("lookahead", c.lookahead);
      number("lookahead_time", c.lookahead_time);
      number("min_lookahead", c.min_lookahead);
      number("max_lookahead", c.max_lookahead);
      number("approach_distance", c.approach_distance);
      number("min_approach_speed", c.min_approach_speed);
      number("approach_stop_distance", c.approach_stop_distance);
      number("path_align_huber_delta", c.path_align_huber_delta);
      number("sideslip_coeff", c.sideslip_coeff);
      c.curvature_speed_limit_enabled = param(
        "curvature_speed_limit_enabled", c.curvature_speed_limit_enabled);
      number("lat_accel_max", c.lat_accel_max);
      number("curvature_wz_margin", c.curvature_wz_margin);
      number("min_curvature_speed", c.min_curvature_speed);
      number("curvature_decel_mps2", c.curvature_decel_mps2);
      number("curvature_react_time_s", c.curvature_react_time_s);
      number("half_length", c.half_length);
      number("half_beam", c.half_beam);
      number("costmap_weight", c.costmap_weight);
      number("path_align_weight", c.path_align_weight);
      number("path_follow_weight", c.path_follow_weight);
      number("path_angle_weight", c.path_angle_weight);
      number("goal_weight", c.goal_weight);
      number("goal_angle_weight", c.goal_angle_weight);
      number("forward_weight", c.forward_weight);
      number("rate_weight", c.rate_weight);
      number("effort_weight", c.effort_weight);
      c.collision_cost = param("collision_cost", c.collision_cost);

      auto & l = c.lag;
      number("vx_min", l.vx_min);
      number("vx_max", l.vx_max);
      number("max_override_speed", l.max_override_speed);
      allow_speed_limit_override_ = param("allow_speed_limit_override", false);
      number("wz_max", l.wz_max);
      number("ax_min", l.ax_min);
      number("ax_max", l.ax_max);
      number("az_max", l.az_max);
      number("ax_min_cmd", l.ax_min_cmd);
      number("ax_max_cmd", l.ax_max_cmd);
      number("az_max_cmd", l.az_max_cmd);
      number("tau_u", l.tau_u);
      number("tau_r", l.tau_r);
      auto & f = c.fossen;
      number("mass", f.mass);
      number("Iz", f.Iz);
      number("xg", f.xg);
      number("d_thruster", f.d_thruster);
      number("Xu_dot", f.Xu_dot);
      number("Yv_dot", f.Yv_dot);
      number("Yr_dot", f.Yr_dot);
      number("Nv_dot", f.Nv_dot);
      number("Nr_dot", f.Nr_dot);
      number("Xu", f.Xu);
      number("Yv", f.Yv);
      number("Yr", f.Yr);
      number("Nv", f.Nv);
      number("Nr", f.Nr);
      number("Xuu", f.Xuu);
      number("Yvv", f.Yvv);
      number("Yrr", f.Yrr);
      number("Nvv", f.Nvv);
      number("Nrr", f.Nrr);
      number("T_max_forward", f.T_max_forward);
      number("T_max_reverse", f.T_max_reverse);
      number("dT_max", f.dT_max);

      number("prune_distance", prune_distance_);
      projection_config_.window_back_m =
        param("projection_window_back_m", projection_config_.window_back_m);
      projection_config_.window_ahead_m =
        param("projection_window_ahead_m", projection_config_.window_ahead_m);
      projection_config_.heading_weight_m =
        param("projection_heading_weight_m", projection_config_.heading_weight_m);
      projection_config_.min_heading_cos =
        param("projection_min_heading_cos", projection_config_.min_heading_cos);
      projection_config_.relocalize_dist_m =
        param("projection_relocalize_dist_m", projection_config_.relocalize_dist_m);
      const auto & pc = projection_config_;
      if (!std::isfinite(pc.window_back_m) || !std::isfinite(pc.window_ahead_m) ||
        !std::isfinite(pc.heading_weight_m) || !std::isfinite(pc.min_heading_cos) ||
        !std::isfinite(pc.relocalize_dist_m) || pc.window_back_m < 0.0 ||
        pc.window_ahead_m <= 0.0 || pc.heading_weight_m < 0.0 ||
        pc.min_heading_cos < -1.0 || pc.min_heading_cos > 1.0 ||
        pc.relocalize_dist_m <= 0.0)
      {
        throw std::invalid_argument("Invalid USV MPPI path projection configuration");
      }
      const auto tolerance = param("transform_tolerance", 0.25);
      if (!std::isfinite(tolerance) || tolerance < 0 || !std::isfinite(prune_distance_) ||
        prune_distance_ <= 0)
      {
        throw std::invalid_argument("Invalid USV MPPI path or transform configuration");
      }
      tf_tolerance_ = tf2::durationFromSec(tolerance);
      tf_ = std::move(tf);
      costmap_ = std::move(costmap);
      clock_ = node->get_clock();
      local_frame_ = costmap_->getGlobalFrameID();
      auto * map = costmap_->getCostmap();
      {
        const std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
        map_storage_.resize(static_cast<std::size_t>(map->getSizeInCellsX()) *
          map->getSizeInCellsY());
      }
      solver_ = makeSolver(c, param("backend", std::string("auto")), map_storage_.size());
      speed_limit_ = c.lag.vx_max;
      speed_limit_override_ = false;

      trajectory_pub_ = node->create_publisher<Path>("/mppi/optimal_trajectory", 1);
      status_pub_ = node->create_publisher<Status>("/mppi/status", 1);
      if (c.model == MotionModel::fossen_3dof) {
        thrust_pub_ = node->create_publisher<Thrust>("/usv/mppi_thrust", 1);
      }
      trajectory_msg_.header.frame_id = local_frame_;
      trajectory_msg_.poses.resize(c.time_steps + 1);
      for (auto & pose : trajectory_msg_.poses) {pose.header.frame_id = local_frame_;}
      thrust_msg_.header.frame_id = "base_link";
      timer_ = node->create_wall_timer(
        std::chrono::milliseconds(5), [this] {publishTelemetry();});
      timer_->cancel();
      RCLCPP_INFO(node->get_logger(), "%s uses %s MPPI (%s, %d samples, %d steps)", name.c_str(),
        solver_->backend(), motionModelName(c.model), solver_->settings().batch_size, c.time_steps);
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
    solver_.reset();
    trajectory_pub_.reset();
    status_pub_.reset();
    thrust_pub_.reset();
    costmap_.reset();
    tf_.reset();
    clock_.reset();
    std::vector<unsigned char>().swap(map_storage_);
    plan_ = Path();
    projection_tracker_.reset();
    path_transform_ = PathTransform();
    trajectory_msg_ = Path();
    telemetry_ = Telemetry();
  }

  void activate() override
  {
    const std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    const std::lock_guard<std::mutex> lock(mutex_);
    solver_->reset();
    projection_tracker_.reset();
    last_cycle_ = {};
    telemetry_.pending = false;
    trajectory_pub_->on_activate();
    status_pub_->on_activate();
    if (thrust_pub_) {thrust_pub_->on_activate();}
    active_ = true;
    timer_->reset();
  }

  void deactivate() override
  {
    const std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    const std::lock_guard<std::mutex> lock(mutex_);
    active_ = false;
    timer_->cancel();
    telemetry_.pending = false;
    if (thrust_pub_) {
      thrust_msg_.header.stamp = clock_->now();
      thrust_msg_.vector = geometry_msgs::msg::Vector3();
      thrust_pub_->publish(thrust_msg_);
      thrust_pub_->on_deactivate();
    }
    status_pub_->on_deactivate();
    trajectory_pub_->on_deactivate();
  }

  void setPlan(const Path & plan) override
  {
    const std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    bool needs_transform;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      needs_transform = plan.header.frame_id != plan_.header.frame_id || !path_transform_.valid;
      plan_ = plan;
      projection_tracker_.syncPlan(plan_.poses.size(), [this](std::size_t i) -> ProjectionPoint {
        const auto & p = plan_.poses[i].pose.position;
        return {p.x, p.y};
      });
      if (needs_transform) {path_transform_ = PathTransform();}
    }
    if (needs_transform && !plan.header.frame_id.empty()) {
      refreshTransform(plan.header.frame_id, tf_tolerance_);
    }
  }

  void setSpeedLimit(const double & limit, const bool & percentage) override
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!solver_ || !std::isfinite(limit)) {return;}
    const auto & l = solver_->settings().lag;
    // Nav2 CostmapFilterInfo uses zero for "no speed limit".
    if (limit == 0.0) {
      speed_limit_ = l.vx_max;
      speed_limit_override_ = false;
      return;
    }
    if (allow_speed_limit_override_ && !percentage) {
      const double ceiling = std::max(
        static_cast<double>(l.vx_max), static_cast<double>(l.max_override_speed));
      speed_limit_ = static_cast<float>(std::clamp(limit, 0.0, ceiling));
      speed_limit_override_ = true;
      return;
    }
    speed_limit_override_ = false;
    speed_limit_ = static_cast<float>(
      std::clamp(percentage ? limit * l.vx_max / 100.0 : limit, 0.0,
      static_cast<double>(l.vx_max)));
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!active_ || plan_.poses.empty() || plan_.header.frame_id.empty()) {
      throw nav2_core::InvalidPath("USV MPPI has no active reference path");
    }
    const auto started = SteadyClock::now();
    if (clock_->now().nanoseconds() <= 0) {
      throw nav2_core::NoValidControl("USV MPPI clock is not ready");
    }
    if (started - last_cycle_ > std::chrono::milliseconds(250)) {solver_->reset();}
    last_cycle_ = started;
    problem_.state = robotState(pose);
    problem_.state.u = velocity.linear.x;
    problem_.state.v = velocity.linear.y;
    problem_.state.r = velocity.angular.z;
    const auto & s = problem_.state;
    if (!std::isfinite(s.x) || !std::isfinite(s.y) || !std::isfinite(s.psi) ||
      !std::isfinite(s.u) || !std::isfinite(s.v) || !std::isfinite(s.r))
    {
      throw nav2_core::NoValidControl("Non-finite odometry in USV MPPI");
    }
    problem_.speed_limit = speed_limit_;
    problem_.speed_limit_override = speed_limit_override_;
    problem_.ignore_goal_angle = false;
    if (goal_checker != nullptr) {
      geometry_msgs::msg::Pose pose_tol;
      geometry_msgs::msg::Twist vel_tol;
      if (goal_checker->getTolerances(pose_tol, vel_tol)) {
        problem_.ignore_goal_angle = std::abs(tf2::getYaw(pose_tol.orientation)) >= 2.8;
      }
    }
    problem_.curvature_speed_cap = 1.e6f;
    updatePath(pathTransform(pose.header.stamp));
    copyCostmap();

    Solution result;
    const auto solve_started = SteadyClock::now();
    try {
      result = solver_->solve(problem_);
    } catch (const std::exception & e) {
      throw nav2_core::NoValidControl(e.what());
    }
    const auto solve_ms =
      std::chrono::duration<float, std::milli>(SteadyClock::now() - solve_started).count();
    geometry_msgs::msg::TwistStamped output;
    output.header.stamp = clock_->now();
    output.header.frame_id = "base_link";
    const bool fossen = solver_->settings().model == MotionModel::fossen_3dof;
    if (result.valid) {
      output.twist.linear.x = fossen ? result.next.u : result.command.a;
      output.twist.linear.y = fossen ? result.next.v : 0.0;
      output.twist.angular.z = fossen ? result.next.r : result.command.b;
    }
    telemetry_.solution = result;
    telemetry_.u_cmd = output.twist.linear.x;
    telemetry_.r_cmd = output.twist.angular.z;
    telemetry_.stamp = output.header.stamp;
    telemetry_.solve_ms = solve_ms;
    telemetry_.pending = true;
    std::copy_n(solver_->trajectory(), solver_->settings().time_steps + 1,
      telemetry_.states.begin());
    if (!result.valid) {
      throw nav2_core::NoValidControl("USV MPPI found no collision-free trajectory");
    }
    return output;
  }

private:
  void refreshTransform(const std::string & source, tf2::Duration timeout)
  {
    PathTransform updated;
    if (source == local_frame_) {
      updated.valid = true;
    } else {
      try {
        const auto transform = tf_->lookupTransform(local_frame_, source, tf2::TimePointZero, timeout);
        tf2::fromMsg(transform.transform, updated.local_from_plan);
        updated.stamp = tf2_ros::fromMsg(transform.header.stamp);
        updated.valid = true;
      } catch (const tf2::TransformException &) {
        // Keep the last sample through transient TF lookup failures. The
        // control callback rejects it once it exceeds its time tolerance.
        return;
      }
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    if (plan_.header.frame_id == source) {path_transform_ = updated;}
  }

  const tf2::Transform & pathTransform(const builtin_interfaces::msg::Time & stamp) const
  {
    const auto requested = tf2_ros::fromMsg(stamp);
    const auto delta = requested - path_transform_.stamp;
    const bool stale = requested != tf2::TimePointZero &&
      path_transform_.stamp != tf2::TimePointZero &&
      (delta > tf_tolerance_ || delta < -tf_tolerance_);
    if (!path_transform_.valid || stale) {
      throw nav2_core::ControllerTFError("USV MPPI path transform is unavailable or stale");
    }
    return path_transform_.local_from_plan;
  }

  State robotState(const geometry_msgs::msg::PoseStamped & pose) const
  {
    // Nav2 supplies the current pose in the local costmap frame. The plan
    // frame is also accepted when an external caller supplies its own pose.
    if (pose.header.frame_id == local_frame_) {return planar(pose.pose);}
    if (pose.header.frame_id != plan_.header.frame_id) {
      throw nav2_core::ControllerTFError("USV MPPI pose frame differs from costmap and path frames");
    }
    tf2::Transform robot;
    tf2::fromMsg(pose.pose, robot);
    robot = pathTransform(pose.header.stamp) * robot;
    const auto & origin = robot.getOrigin();
    return {static_cast<float>(origin.x()), static_cast<float>(origin.y()),
      static_cast<float>(tf2::getYaw(robot.getRotation()))};
  }

  void updatePath(const tf2::Transform & local_from_plan)
  {
    auto & path = problem_.path;
    const auto position = [&local_from_plan](const auto & pose) {
        const auto & p = pose.pose.position;
        return local_from_plan * tf2::Vector3(p.x, p.y, p.z);
      };
    const auto & goal = plan_.poses.back();
    path.goal = planar(goal.pose);
    const auto g = position(goal);
    tf2::Quaternion q;
    tf2::fromMsg(goal.pose.orientation, q);
    path.goal.x = g.x();
    path.goal.y = g.y();
    path.goal.psi = tf2::getYaw(local_from_plan.getRotation() * q);

    // Find the closest projection in plan coordinates using the tracked search
    // window so crossings and self-intersections preserve branch continuity.
    // Only transform the local crop into odom, sampling at roughly 0.25 m with
    // a fixed bound.
    const auto plan_from_local = local_from_plan.inverse();
    const auto robot = plan_from_local *
      tf2::Vector3(problem_.state.x, problem_.state.y, 0.0);
    const double robot_yaw = static_cast<double>(problem_.state.psi) +
      tf2::getYaw(plan_from_local.getRotation());
    const auto proj = projection_tracker_.project(
      plan_.poses.size(),
      [this](std::size_t i) -> ProjectionPoint {
        const auto & p = plan_.poses[i].pose.position;
        return {p.x, p.y};
      },
      robot.x(), robot.y(), robot_yaw, projection_config_);
    const std::size_t start = proj.segment_index;
    const double fraction = proj.segment_fraction;
    auto last = position(plan_.poses[start]);
    if (start + 1 < plan_.poses.size()) {
      last = last.lerp(position(plan_.poses[start + 1]), fraction);
    }
    path.size = 0;
    const auto append = [&path](const tf2::Vector3 & point) {
        auto & entry = path.points[path.size++];
        entry = {static_cast<float>(point.x()), static_cast<float>(point.y())};
      };
    append(last);
    const float speed_ceiling = effectiveSpeedCeiling(
      solver_->settings(), problem_.speed_limit, problem_.speed_limit_override);
    const double effective_prune = std::max<double>(
      prune_distance_,
      6.0 * std::max<double>(std::max(0.0f, problem_.state.u), speed_ceiling));
    const double spacing = std::max(0.25, effective_prune / (max_path_points - 2.0));
    double progress = 0.0;
    for (std::size_t i = start + 1; i < plan_.poses.size(); ++i) {
      const auto next = position(plan_.poses[i]);
      const double length = std::hypot(next.x() - last.x(), next.y() - last.y());
      if (length > 1.e-6) {
        while (spacing * path.size <= std::min<double>(effective_prune, progress + length) &&
          path.size < max_path_points - 1)
        {
          append(last.lerp(next, (spacing * path.size - progress) / length));
        }
        if (progress + length >= effective_prune) {
          if (spacing * (path.size - 1) < effective_prune - 1.e-5) {
            append(last.lerp(next, (effective_prune - progress) / length));
          }
          break;
        }
        progress += length;
        if (i + 1 == plan_.poses.size() && spacing * (path.size - 1) < progress - 1.e-5) {
          append(next);
        }
      }
      last = next;
    }
    // Accumulate true global remaining arc length directly in plan_ frame (rigid TF preserves length).
    double total_remaining = 0.0;
    if (start + 1 < plan_.poses.size()) {
      const auto & p0 = plan_.poses[start].pose.position;
      const auto & p1 = plan_.poses[start + 1].pose.position;
      total_remaining += (1.0 - fraction) * std::hypot(p1.x - p0.x, p1.y - p0.y);
      for (std::size_t i = start + 1; i + 1 < plan_.poses.size(); ++i) {
        const auto & a = plan_.poses[i].pose.position;
        const auto & b = plan_.poses[i + 1].pose.position;
        total_remaining += std::hypot(b.x - a.x, b.y - a.y);
      }
    }
    path.total_remaining_s = static_cast<float>(total_remaining);
    preparePath(path);
  }

  void copyCostmap()
  {
    auto * map = costmap_->getCostmap();
    const std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    const auto width = map->getSizeInCellsX(), height = map->getSizeInCellsY();
    const auto size = static_cast<std::size_t>(width) * height;
    if (!size || size > map_storage_.size()) {
      throw nav2_core::NoValidControl("USV MPPI local costmap exceeds configured capacity");
    }
    std::memcpy(map_storage_.data(), map->getCharMap(), size);
    problem_.map = {map_storage_.data(), static_cast<int>(width), static_cast<int>(height),
      static_cast<float>(map->getOriginX()), static_cast<float>(map->getOriginY()),
      static_cast<float>(1.0 / map->getResolution())};
  }

  // Keep ROS message serialization and JSON formatting off the control callback.
  void publishTelemetry()
  {
    const std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    Telemetry sample;
    std::string plan_frame;
    {
      const std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock || !active_) {return;}
      plan_frame = plan_.header.frame_id;
      if (telemetry_.pending) {
        sample = telemetry_;
        telemetry_.pending = false;
      }
    }
    if (!plan_frame.empty() && plan_frame != local_frame_) {
      refreshTransform(plan_frame, tf2::Duration::zero());
    }
    if (!sample.pending) {return;}
    const auto & c = solver_->settings();
    const auto & s = sample.solution;
    if (thrust_pub_) {
      thrust_msg_.header.stamp = sample.stamp;
      thrust_msg_.vector.x = s.valid ? s.command.a : 0.0;
      thrust_msg_.vector.y = s.valid ? s.command.b : 0.0;
      thrust_pub_->publish(thrust_msg_);
    }
    if (s.valid) {
      trajectory_msg_.header.stamp = sample.stamp;
      for (int t = 0; t <= c.time_steps; ++t) {
        const auto & state = sample.states[t];
        auto & pose = trajectory_msg_.poses[t];
        pose.header.stamp = rclcpp::Time(sample.stamp) +
          rclcpp::Duration::from_seconds(t * c.model_dt);
        pose.pose.position.x = state.x;
        pose.pose.position.y = state.y;
        pose.pose.orientation.z = std::sin(0.5 * state.psi);
        pose.pose.orientation.w = std::cos(0.5 * state.psi);
      }
      trajectory_pub_->publish(trajectory_msg_);
    }
    Status status;
    status.data = nlohmann::json{
      {"backend", solver_->backend()}, {"motion_model", motionModelName(c.model)},
      {"batch_size", c.batch_size}, {"time_steps", c.time_steps}, {"solve_time_ms", sample.solve_ms},
      {"min_cost", s.min_cost}, {"collision_ratio", s.collision_ratio}, {"ess", s.ess},
      {"curvature_speed_cap", s.curvature_speed_cap},
      {"u_cmd", sample.u_cmd}, {"r_cmd", sample.r_cmd}}.dump();
    status_pub_->publish(status);
  }

  std::mutex mutex_, publication_mutex_;
  bool active_{};
  tf2::Duration tf_tolerance_{};
  float prune_distance_{8.0f}, speed_limit_{};
  bool allow_speed_limit_override_{false}, speed_limit_override_{false};
  std::string local_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_lifecycle::LifecyclePublisher<Path>::SharedPtr trajectory_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Status>::SharedPtr status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Thrust>::SharedPtr thrust_pub_;
  std::unique_ptr<MppiSolver> solver_;
  std::vector<unsigned char> map_storage_;
  Problem problem_;
  Path plan_, trajectory_msg_;
  ProjectionConfig projection_config_{};
  PathProjectionTracker projection_tracker_{};
  PathTransform path_transform_;
  Thrust thrust_msg_;
  Telemetry telemetry_;
  SteadyClock::time_point last_cycle_;
};
}  // namespace usv_mppi_cuda

PLUGINLIB_EXPORT_CLASS(usv_mppi_cuda::MppiController, nav2_core::Controller)
