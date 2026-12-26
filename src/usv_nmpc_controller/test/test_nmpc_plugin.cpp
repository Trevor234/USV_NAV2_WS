#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nlohmann/json.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;
using ClockMsg = rosgraph_msgs::msg::Clock;
using ThrustMsg = geometry_msgs::msg::Vector3Stamped;
using StatusMsg = std_msgs::msg::String;
using PathMsg = nav_msgs::msg::Path;

std::atomic<int> g_node_counter{0};

class MockGoalChecker final : public nav2_core::GoalChecker
{
public:
  explicit MockGoalChecker(double xy_tolerance)
  : xy_tolerance_(xy_tolerance)
  {
  }

  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &,
    const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override
  {
  }

  void reset() override
  {
  }

  bool isGoalReached(
    const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &) override
  {
    return false;
  }

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & velocity_tolerance) override
  {
    pose_tolerance = geometry_msgs::msg::Pose{};
    velocity_tolerance = geometry_msgs::msg::Twist{};
    pose_tolerance.position.x = xy_tolerance_;
    pose_tolerance.position.y = xy_tolerance_;
    return true;
  }

private:
  double xy_tolerance_;
};

class NmpcPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    const int id = g_node_counter.fetch_add(1);
    const std::string suffix = std::to_string(id);

    rclcpp::NodeOptions options;
    options.append_parameter_override("use_sim_time", true);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "nmpc_plugin_test_" + suffix, options);

    clock_pub_ = node_->create_publisher<ClockMsg>("/clock", rclcpp::ClockQoS());
    thrust_sub_ = node_->create_subscription<ThrustMsg>(
      "/usv/mppi_thrust", rclcpp::QoS(10),
      [this](const ThrustMsg::ConstSharedPtr msg) {
        thrust_messages_.push_back(*msg);
      });
    status_sub_ = node_->create_subscription<StatusMsg>(
      "/nmpc/status", rclcpp::QoS(10),
      [this](const StatusMsg::ConstSharedPtr msg) {
        latest_status_ = msg->data;
        has_status_ = true;
      });
    trajectory_sub_ = node_->create_subscription<PathMsg>(
      "/nmpc/predicted_trajectory", rclcpp::QoS(10),
      [this](const PathMsg::ConstSharedPtr msg) {
        latest_trajectory_ = *msg;
        has_trajectory_ = true;
      });

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());

    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
      "nmpc_costmap_" + suffix, true);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("global_frame", "odom")).successful);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("robot_base_frame", "base_link")).successful);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("rolling_window", false)).successful);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("width", 40)).successful);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("height", 40)).successful);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("resolution", 0.25)).successful);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("origin_x", -20.0)).successful);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("origin_y", -20.0)).successful);
    ASSERT_TRUE(costmap_->set_parameter(
      rclcpp::Parameter("plugins", std::vector<std::string>{})).successful);
    ASSERT_EQ(
      costmap_->configure().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

    auto * map = costmap_->getCostmap();
    ASSERT_NE(map, nullptr);
    map->resizeMap(160, 160, 0.25, -20.0, -20.0);
    std::fill_n(
      map->getCharMap(), 160u * 160u, static_cast<unsigned char>(0));

    geometry_msgs::msg::TransformStamped odom_to_base;
    odom_to_base.header.frame_id = "odom";
    odom_to_base.child_frame_id = "base_link";
    odom_to_base.transform.rotation.w = 1.0;

    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_->setUsingDedicatedThread(true);
    ASSERT_TRUE(tf_->setTransform(odom_to_base, "nmpc_plugin_test", true));

    const auto costmap_tf = costmap_->getTfBuffer();
    ASSERT_NE(costmap_tf, nullptr);
    ASSERT_TRUE(
      costmap_tf->setTransform(odom_to_base, "nmpc_plugin_test", true));
    ASSERT_EQ(
      costmap_->activate().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller");

    spinFor(std::chrono::milliseconds(50));
  }

  void TearDown() override
  {
    if (controller_) {
      controller_->deactivate();
      controller_->cleanup();
      controller_.reset();
    }
    loader_.reset();
    if (costmap_) {
      const auto state_id = costmap_->get_current_state().id();
      if (state_id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        costmap_->deactivate();
      }
      if (costmap_->get_current_state().id() !=
        lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
      {
        costmap_->cleanup();
      }
      costmap_.reset();
    }
    tf_.reset();
    executor_.reset();
    clock_pub_.reset();
    thrust_sub_.reset();
    status_sub_.reset();
    trajectory_sub_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  template<typename Predicate>
  bool waitUntil(Predicate predicate, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!predicate()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
      executor_->spin_some(std::chrono::milliseconds(2));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
  }

  void spinFor(std::chrono::milliseconds duration)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some(std::chrono::milliseconds(2));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  bool setClockNs(std::int64_t ns)
  {
    ClockMsg msg;
    msg.clock.sec = static_cast<std::int32_t>(ns / 1000000000LL);
    msg.clock.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline) {
      clock_pub_->publish(msg);
      executor_->spin_some(std::chrono::milliseconds(2));
      if (node_->get_clock()->now().nanoseconds() == ns) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return node_->get_clock()->now().nanoseconds() == ns;
  }

  bool configureAndActivate()
  {
    controller_ = loader_->createUniqueInstance(
      "usv_nmpc_controller::NmpcController");
    if (!controller_) {
      return false;
    }
    try {
      controller_->configure(node_, "FollowPath", tf_, costmap_);
      controller_->activate();
    } catch (...) {
      controller_.reset();
      return false;
    }
    spinFor(std::chrono::milliseconds(50));
    return true;
  }

  void deactivateAndCleanupController()
  {
    if (controller_) {
      controller_->deactivate();
      controller_->cleanup();
      controller_.reset();
    }
  }

  nav_msgs::msg::Path makeStraightPath(double goal_x) const
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    const auto append_pose = [&path](double x) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = path.header.frame_id;
        pose.pose.position.x = x;
        pose.pose.orientation.w = 1.0;
        path.poses.push_back(pose);
      };
    const double spacing = 0.25;
    const int full_steps = static_cast<int>(
      std::floor(goal_x / spacing + 1e-9));
    for (int i = 0; i <= full_steps; ++i) {
      append_pose(static_cast<double>(i) * spacing);
    }
    if (static_cast<double>(full_steps) * spacing < goal_x - 1e-9) {
      append_pose(goal_x);
    }
    return path;
  }

  geometry_msgs::msg::PoseStamped makeRobotPose() const
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.orientation.w = 1.0;
    return pose;
  }

  geometry_msgs::msg::PoseStamped makeRobotPose(
    double x, std::int64_t stamp_ns) const
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = rclcpp::Time(stamp_ns);
    pose.pose.position.x = x;
    pose.pose.orientation.w = 1.0;
    return pose;
  }

  geometry_msgs::msg::PoseStamped makeRobotPose(
    double x, double y, double yaw, std::int64_t stamp_ns) const
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = rclcpp::Time(stamp_ns);
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.z = std::sin(0.5 * yaw);
    pose.pose.orientation.w = std::cos(0.5 * yaw);
    return pose;
  }

  nav_msgs::msg::Path makeTightTurnPath() const
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    constexpr double kStraightM = 10.0;
    constexpr double kRadiusM = 3.0;
    constexpr double kExitM = 8.0;
    constexpr double kSpacingM = 0.25;
    const double arc_length = 0.5 * kPi * kRadiusM;
    const double total_length = kStraightM + arc_length + kExitM;
    const int count = static_cast<int>(std::ceil(total_length / kSpacingM));
    for (int i = 0; i <= count; ++i) {
      const double s = std::min(
        total_length, static_cast<double>(i) * kSpacingM);
      double x = 0.0;
      double y = 0.0;
      double yaw = 0.0;
      if (s <= kStraightM) {
        x = s;
      } else if (s <= kStraightM + arc_length) {
        const double phi = (s - kStraightM) / kRadiusM;
        x = kStraightM + kRadiusM * std::sin(phi);
        y = kRadiusM * (1.0 - std::cos(phi));
        yaw = phi;
      } else {
        x = kStraightM + kRadiusM;
        y = kRadiusM + (s - kStraightM - arc_length);
        yaw = 0.5 * kPi;
      }
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = path.header.frame_id;
      pose.pose.position.x = x;
      pose.pose.position.y = y;
      pose.pose.orientation.z = std::sin(0.5 * yaw);
      pose.pose.orientation.w = std::cos(0.5 * yaw);
      path.poses.push_back(pose);
    }
    return path;
  }

  bool setMapToOdom(double x, std::int64_t stamp_ns)
  {
    geometry_msgs::msg::TransformStamped map_to_odom;
    map_to_odom.header.frame_id = "map";
    map_to_odom.child_frame_id = "odom";
    map_to_odom.header.stamp = rclcpp::Time(stamp_ns);
    map_to_odom.transform.translation.x = x;
    map_to_odom.transform.rotation.w = 1.0;
    return tf_->setTransform(map_to_odom, "nmpc_plugin_test", false);
  }

  bool paintObstacle(
    double x_min, double y_min, double x_max, double y_max,
    unsigned char cost)
  {
    auto * map = costmap_->getCostmap();
    if (map == nullptr) {
      return false;
    }
    unsigned int mx_min = 0;
    unsigned int my_min = 0;
    unsigned int mx_max = 0;
    unsigned int my_max = 0;
    if (!map->worldToMap(x_min, y_min, mx_min, my_min) ||
      !map->worldToMap(x_max, y_max, mx_max, my_max))
    {
      return false;
    }
    if (mx_max <= mx_min || my_max <= my_min) {
      return false;
    }
    const std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(
      *map->getMutex());
    for (unsigned int y = my_min; y < my_max; ++y) {
      for (unsigned int x = mx_min; x < mx_max; ++x) {
        map->setCost(x, y, cost);
      }
    }
    return true;
  }

  bool waitForStatusSolveCount(
    std::uint64_t expected, std::chrono::milliseconds timeout)
  {
    return waitUntil([this, expected]() {
        if (!has_status_) {
          return false;
        }
        try {
          const auto parsed = nlohmann::json::parse(latest_status_);
          return parsed.at("solve_count").get<std::uint64_t>() == expected;
        } catch (const std::exception &) {
          return false;
        }
      }, timeout);
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  rclcpp::executors::SingleThreadedExecutor::UniquePtr executor_;
  rclcpp::Publisher<ClockMsg>::SharedPtr clock_pub_;
  rclcpp::Subscription<ThrustMsg>::SharedPtr thrust_sub_;
  rclcpp::Subscription<StatusMsg>::SharedPtr status_sub_;
  rclcpp::Subscription<PathMsg>::SharedPtr trajectory_sub_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  pluginlib::UniquePtr<nav2_core::Controller> controller_;

  std::vector<ThrustMsg> thrust_messages_;
  std::string latest_status_;
  bool has_status_{false};
  PathMsg latest_trajectory_;
  bool has_trajectory_{false};
};

TEST_F(NmpcPluginTest, PluginlibLoadAndLifecycle)
{
  controller_ = loader_->createUniqueInstance(
    "usv_nmpc_controller::NmpcController");
  ASSERT_NE(controller_, nullptr);
  ASSERT_NO_THROW(controller_->configure(node_, "FollowPath", tf_, costmap_));
  ASSERT_NO_THROW(controller_->activate());
  spinFor(std::chrono::milliseconds(50));

  ASSERT_TRUE(setClockNs(1000000000LL));
  const auto path = makeStraightPath(10.0);
  const auto pose = makeRobotPose();
  const geometry_msgs::msg::Twist velocity;

  EXPECT_NO_THROW(controller_->setPlan(path));
  geometry_msgs::msg::TwistStamped command;
  ASSERT_NO_THROW(
    command = controller_->computeVelocityCommands(pose, velocity, nullptr));
  EXPECT_EQ(command.header.frame_id, "base_link");
  EXPECT_TRUE(std::isfinite(command.twist.linear.x));
  EXPECT_TRUE(std::isfinite(command.twist.angular.z));

  EXPECT_NO_THROW(controller_->deactivate());
  EXPECT_NO_THROW(controller_->cleanup());
  controller_.reset();
}

TEST_F(NmpcPluginTest, FullRate20HzSolveAndBaseLinkFrame)
{
  ASSERT_TRUE(configureAndActivate());
  ASSERT_TRUE(setClockNs(1000000000LL));
  const auto path = makeStraightPath(20.0);
  controller_->setPlan(path);
  const auto pose = makeRobotPose();
  const geometry_msgs::msg::Twist velocity;
  thrust_messages_.clear();

  double prev_left = 0.0;
  double prev_right = 0.0;
  for (int i = 0; i < 20; ++i) {
    const std::int64_t clock_ns = 1000000000LL +
      static_cast<std::int64_t>(i) * 50000000LL;
    ASSERT_TRUE(setClockNs(clock_ns)) << "tick " << i;
    const std::size_t thrust_before = thrust_messages_.size();
    geometry_msgs::msg::TwistStamped command;
    ASSERT_NO_THROW(
      command = controller_->computeVelocityCommands(pose, velocity, nullptr))
      << "tick " << i;
    EXPECT_EQ(command.header.frame_id, "base_link") << "tick " << i;
    EXPECT_TRUE(std::isfinite(command.twist.linear.x)) << "tick " << i;
    EXPECT_TRUE(std::isfinite(command.twist.angular.z)) << "tick " << i;
    ASSERT_TRUE(waitUntil(
      [this, thrust_before]() {
        return thrust_messages_.size() > thrust_before;
      }, std::chrono::milliseconds(500))) << "tick " << i;
    ASSERT_EQ(thrust_messages_.size(), thrust_before + 1u) << "tick " << i;
    const auto & thrust = thrust_messages_.back();
    EXPECT_EQ(thrust.header.frame_id, "base_link") << "tick " << i;
    const double stamp_delta = std::abs(
      (rclcpp::Time(thrust.header.stamp) -
      rclcpp::Time(command.header.stamp)).seconds());
    EXPECT_LT(stamp_delta, 1e-6) << "tick " << i;
    EXPECT_LE(std::abs(thrust.vector.x - prev_left), 80.0 * 0.05 + 1e-2)
      << "tick " << i << " left thrust delta";
    EXPECT_LE(std::abs(thrust.vector.y - prev_right), 80.0 * 0.05 + 1e-2)
      << "tick " << i << " right thrust delta";
    prev_left = thrust.vector.x;
    prev_right = thrust.vector.y;
  }

  ASSERT_TRUE(waitForStatusSolveCount(20u, std::chrono::milliseconds(1000)));
  const auto status = nlohmann::json::parse(latest_status_);
  EXPECT_EQ(status.at("solve_count").get<std::uint64_t>(), 20u);
  EXPECT_TRUE(status.at("gp_hash_matched").get<bool>());
  EXPECT_FALSE(status.at("collision_blocked").get<bool>());

  ASSERT_TRUE(waitUntil(
    [this]() {
      return has_trajectory_;
    }, std::chrono::milliseconds(500)));
  EXPECT_EQ(latest_trajectory_.header.frame_id, "odom");
  ASSERT_EQ(latest_trajectory_.poses.size(), 21u);
  for (const auto & stamped_pose : latest_trajectory_.poses) {
    EXPECT_EQ(stamped_pose.header.frame_id, "odom");
  }

  deactivateAndCleanupController();
}

TEST_F(NmpcPluginTest, ObstacleCollisionZeroThrustAndThrow)
{
  ASSERT_TRUE(configureAndActivate());
  ASSERT_TRUE(setClockNs(1000000000LL));
  const auto path = makeStraightPath(20.0);
  controller_->setPlan(path);
  const auto pose = makeRobotPose();
  const geometry_msgs::msg::Twist velocity;
  geometry_msgs::msg::TwistStamped command;
  ASSERT_NO_THROW(
    command = controller_->computeVelocityCommands(pose, velocity, nullptr));
  ASSERT_TRUE(waitUntil(
    [this]() {
      return !thrust_messages_.empty();
    }, std::chrono::milliseconds(500)));

  ASSERT_TRUE(paintObstacle(1.0, -0.5, 2.0, 0.5, 254));
  ASSERT_TRUE(setClockNs(1050000000LL));
  thrust_messages_.clear();

  bool threw_no_valid_control = false;
  try {
    (void)controller_->computeVelocityCommands(pose, velocity, nullptr);
  } catch (const nav2_core::NoValidControl &) {
    threw_no_valid_control = true;
  } catch (const std::exception & error) {
    ADD_FAILURE() << "Unexpected exception: " << error.what();
  }
  EXPECT_TRUE(threw_no_valid_control);

  ASSERT_TRUE(waitUntil(
    [this]() {
      return !thrust_messages_.empty();
    }, std::chrono::milliseconds(500)));
  const auto & thrust = thrust_messages_.back();
  EXPECT_EQ(thrust.header.frame_id, "base_link");
  EXPECT_DOUBLE_EQ(thrust.vector.x, 0.0);
  EXPECT_DOUBLE_EQ(thrust.vector.y, 0.0);

  ASSERT_TRUE(paintObstacle(1.0, -0.5, 2.0, 0.5, 0));
  ASSERT_TRUE(setClockNs(1100000000LL));
  thrust_messages_.clear();
  geometry_msgs::msg::TwistStamped resumed_command;
  ASSERT_NO_THROW(
    resumed_command = controller_->computeVelocityCommands(pose, velocity, nullptr));
  EXPECT_EQ(resumed_command.header.frame_id, "base_link");
  EXPECT_TRUE(std::isfinite(resumed_command.twist.linear.x));
  EXPECT_TRUE(std::isfinite(resumed_command.twist.angular.z));
  ASSERT_TRUE(waitUntil(
    [this]() {
      return !thrust_messages_.empty();
    }, std::chrono::milliseconds(500)));
  const auto & resumed_thrust = thrust_messages_.back();
  EXPECT_EQ(resumed_thrust.header.frame_id, "base_link");
  EXPECT_LE(std::abs(resumed_thrust.vector.x), 80.0 * 0.05 + 1e-2);
  EXPECT_LE(std::abs(resumed_thrust.vector.y), 80.0 * 0.05 + 1e-2);

  deactivateAndCleanupController();
}

TEST_F(NmpcPluginTest, ReplanGoalContinuityAndSpeedLimit)
{
  ASSERT_TRUE(configureAndActivate());
  ASSERT_TRUE(setClockNs(1000000000LL));
  const auto path = makeStraightPath(20.0);
  controller_->setPlan(path);
  const auto pose = makeRobotPose();
  const geometry_msgs::msg::Twist velocity;
  geometry_msgs::msg::TwistStamped command;
  ASSERT_NO_THROW(
    command = controller_->computeVelocityCommands(pose, velocity, nullptr));
  ASSERT_TRUE(waitForStatusSolveCount(1u, std::chrono::milliseconds(1000)));

  EXPECT_NO_THROW(controller_->setSpeedLimit(0.4, false));
  ASSERT_TRUE(setClockNs(1050000000LL));
  ASSERT_NO_THROW(
    command = controller_->computeVelocityCommands(pose, velocity, nullptr));
  EXPECT_EQ(command.header.frame_id, "base_link");
  ASSERT_TRUE(waitForStatusSolveCount(2u, std::chrono::milliseconds(1000)));

  EXPECT_NO_THROW(controller_->setSpeedLimit(50.0, true));
  ASSERT_TRUE(setClockNs(1100000000LL));
  ASSERT_NO_THROW(
    command = controller_->computeVelocityCommands(pose, velocity, nullptr));
  EXPECT_EQ(command.header.frame_id, "base_link");
  EXPECT_TRUE(std::isfinite(command.twist.linear.x));
  EXPECT_TRUE(std::isfinite(command.twist.angular.z));
  ASSERT_TRUE(waitForStatusSolveCount(3u, std::chrono::milliseconds(1000)));
  ASSERT_TRUE(waitUntil(
    [this]() {
      return thrust_messages_.size() >= 3u;
    }, std::chrono::milliseconds(500)));
  const double prev_replan_left = thrust_messages_.back().vector.x;
  const double prev_replan_right = thrust_messages_.back().vector.y;
  const double prev_replan_speed = command.twist.linear.x;

  auto replanned = path;
  replanned.poses.back().pose.position.x += 0.3;
  EXPECT_NO_THROW(controller_->setPlan(replanned));
  ASSERT_TRUE(setClockNs(1150000000LL));
  geometry_msgs::msg::TwistStamped continued;
  ASSERT_NO_THROW(
    continued = controller_->computeVelocityCommands(pose, velocity, nullptr));
  EXPECT_EQ(continued.header.frame_id, "base_link");
  EXPECT_TRUE(std::isfinite(continued.twist.linear.x));
  EXPECT_TRUE(std::isfinite(continued.twist.angular.z));
  EXPECT_NEAR(continued.twist.linear.x, prev_replan_speed, 0.05);

  ASSERT_TRUE(waitForStatusSolveCount(4u, std::chrono::milliseconds(1000)));
  ASSERT_TRUE(waitUntil(
    [this]() {
      return thrust_messages_.size() >= 4u;
    }, std::chrono::milliseconds(500)));
  const auto & last_thrust = thrust_messages_.back();
  EXPECT_EQ(last_thrust.header.frame_id, "base_link");
  EXPECT_LE(std::abs(last_thrust.vector.x - prev_replan_left), 80.0 * 0.05 + 1e-2);
  EXPECT_LE(std::abs(last_thrust.vector.y - prev_replan_right), 80.0 * 0.05 + 1e-2);

  spinFor(std::chrono::milliseconds(50));
  ASSERT_TRUE(has_status_);
  const auto status = nlohmann::json::parse(latest_status_);
  EXPECT_EQ(status.at("solve_count").get<std::uint64_t>(), 4u);

  deactivateAndCleanupController();
}

TEST_F(NmpcPluginTest, TransformJumpResetsPathProgress)
{
  ASSERT_TRUE(configureAndActivate());
  ASSERT_TRUE(setClockNs(1000000000LL));
  ASSERT_TRUE(setMapToOdom(0.0, 1000000000LL));

  auto path = makeStraightPath(20.0);
  path.header.frame_id = "map";
  for (auto & pose : path.poses) {
    pose.header.frame_id = "map";
  }
  controller_->setPlan(path);

  const geometry_msgs::msg::Twist velocity;
  const std::int64_t tick_stamps_ns[3] = {
    1000000000LL, 1050000000LL, 1100000000LL};
  const double robot_x[3] = {0.0, 0.05, 0.10};
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(setClockNs(tick_stamps_ns[i])) << "tick " << i;
    ASSERT_TRUE(setMapToOdom(0.0, tick_stamps_ns[i])) << "tick " << i;
    const auto pose = makeRobotPose(robot_x[i], tick_stamps_ns[i]);
    geometry_msgs::msg::TwistStamped command;
    ASSERT_NO_THROW(
      command = controller_->computeVelocityCommands(pose, velocity, nullptr))
      << "tick " << i;
    EXPECT_EQ(command.header.frame_id, "base_link") << "tick " << i;
    EXPECT_TRUE(std::isfinite(command.twist.linear.x)) << "tick " << i;
    EXPECT_TRUE(std::isfinite(command.twist.angular.z)) << "tick " << i;
    ASSERT_TRUE(waitForStatusSolveCount(
      static_cast<std::uint64_t>(i + 1), std::chrono::milliseconds(1000)))
      << "tick " << i;
  }

  ASSERT_TRUE(setMapToOdom(2.5, 1150000000LL));
  ASSERT_TRUE(setClockNs(1150000000LL));
  thrust_messages_.clear();

  const auto jumped_pose = makeRobotPose(2.5, 1150000000LL);
  geometry_msgs::msg::TwistStamped jumped_command;
  ASSERT_NO_THROW(
    jumped_command = controller_->computeVelocityCommands(
      jumped_pose, velocity, nullptr));
  EXPECT_EQ(jumped_command.header.frame_id, "base_link");
  EXPECT_TRUE(std::isfinite(jumped_command.twist.linear.x));
  EXPECT_TRUE(std::isfinite(jumped_command.twist.angular.z));

  ASSERT_TRUE(waitUntil(
    [this]() {
      return !thrust_messages_.empty();
    }, std::chrono::milliseconds(500)));
  const auto & jumped_thrust = thrust_messages_.back();
  EXPECT_EQ(jumped_thrust.header.frame_id, "base_link");
  EXPECT_TRUE(std::isfinite(jumped_thrust.vector.x));
  EXPECT_TRUE(std::isfinite(jumped_thrust.vector.y));

  ASSERT_TRUE(waitForStatusSolveCount(4u, std::chrono::milliseconds(1000)));
  spinFor(std::chrono::milliseconds(50));
  ASSERT_TRUE(has_status_);
  const auto status = nlohmann::json::parse(latest_status_);
  EXPECT_EQ(status.at("solve_count").get<std::uint64_t>(), 4u);

  deactivateAndCleanupController();
}

TEST_F(NmpcPluginTest, CurvatureSpeedProfileDeceleratesBeforeTightTurn)
{
  (void)node_->declare_parameter<double>("FollowPath.lat_accel_max", 0.12);
  ASSERT_TRUE(configureAndActivate());
  ASSERT_TRUE(setClockNs(1000000000LL));
  const auto path = makeTightTurnPath();
  controller_->setPlan(path);

  constexpr double kArcStartX = 10.0;
  constexpr double kArcRadius = 3.0;
  constexpr double kArcSample = 0.25;
  const double entry_phi = kArcSample / kArcRadius;
  const auto pose = makeRobotPose(
    kArcStartX + kArcRadius * std::sin(entry_phi),
    kArcRadius * (1.0 - std::cos(entry_phi)),
    entry_phi, 1000000000LL);
  geometry_msgs::msg::Twist velocity;
  velocity.linear.x = 0.8;
  thrust_messages_.clear();
  geometry_msgs::msg::TwistStamped command;
  ASSERT_NO_THROW(
    command = controller_->computeVelocityCommands(pose, velocity, nullptr));
  EXPECT_EQ(command.header.frame_id, "base_link");
  EXPECT_TRUE(std::isfinite(command.twist.linear.x));
  EXPECT_LT(command.twist.linear.x, 0.8);
  ASSERT_TRUE(waitUntil(
    [this]() {
      return !thrust_messages_.empty();
    }, std::chrono::milliseconds(500)));
  const auto & thrust = thrust_messages_.back();
  EXPECT_GE(thrust.vector.x, 0.0);
  EXPECT_GE(thrust.vector.y, 0.0);

  deactivateAndCleanupController();
}

TEST_F(NmpcPluginTest, InflationZoneTriggersPreventiveSlowdownAndGoalCheckerTaper)
{
  ASSERT_TRUE(configureAndActivate());
  ASSERT_TRUE(setClockNs(1000000000LL));
  controller_->setPlan(makeStraightPath(10.0));
  const auto pose = makeRobotPose();
  const geometry_msgs::msg::Twist velocity;
  ASSERT_TRUE(paintObstacle(1.0, -0.5, 2.0, 0.5, 200));
  thrust_messages_.clear();
  geometry_msgs::msg::TwistStamped command;
  ASSERT_NO_THROW(
    command = controller_->computeVelocityCommands(pose, velocity, nullptr));
  EXPECT_TRUE(std::isfinite(command.twist.linear.x));
  ASSERT_TRUE(waitForStatusSolveCount(1u, std::chrono::milliseconds(1000)));
  ASSERT_TRUE(waitUntil(
    [this]() {
      return !thrust_messages_.empty();
    }, std::chrono::milliseconds(500)));
  EXPECT_GE(thrust_messages_.back().vector.x, 0.0);
  EXPECT_GE(thrust_messages_.back().vector.y, 0.0);
  ASSERT_TRUE(has_status_);
  const auto status = nlohmann::json::parse(latest_status_);
  EXPECT_EQ(status.at("max_cost").get<unsigned int>(), 200u);
  const double inflation_scale = status.at("inflation_speed_scale").get<double>();
  EXPECT_LT(inflation_scale, 1.0);
  EXPECT_GE(inflation_scale, 0.45);

  ASSERT_TRUE(paintObstacle(1.0, -0.5, 2.0, 0.5, 254));
  ASSERT_TRUE(setClockNs(1050000000LL));
  thrust_messages_.clear();
  bool threw_no_valid_control = false;
  try {
    (void)controller_->computeVelocityCommands(pose, velocity, nullptr);
  } catch (const nav2_core::NoValidControl &) {
    threw_no_valid_control = true;
  } catch (const std::exception & error) {
    ADD_FAILURE() << "Unexpected exception: " << error.what();
  }
  EXPECT_TRUE(threw_no_valid_control);
  ASSERT_TRUE(waitUntil(
    [this]() {
      return !thrust_messages_.empty();
    }, std::chrono::milliseconds(500)));
  EXPECT_DOUBLE_EQ(thrust_messages_.back().vector.x, 0.0);
  EXPECT_DOUBLE_EQ(thrust_messages_.back().vector.y, 0.0);

  ASSERT_TRUE(paintObstacle(1.0, -0.5, 2.0, 0.5, 0));
  ASSERT_TRUE(setClockNs(1100000000LL));
  thrust_messages_.clear();
  MockGoalChecker goal_checker(0.7);
  const auto near_goal_pose = makeRobotPose(9.75, 0.0, 0.0, 1100000000LL);
  geometry_msgs::msg::TwistStamped goal_command;
  ASSERT_NO_THROW(
    goal_command = controller_->computeVelocityCommands(
      near_goal_pose, velocity, &goal_checker));
  EXPECT_EQ(goal_command.header.frame_id, "base_link");
  EXPECT_TRUE(std::isfinite(goal_command.twist.linear.x));
  ASSERT_TRUE(waitUntil(
    [this]() {
      return !thrust_messages_.empty();
    }, std::chrono::milliseconds(500)));
  EXPECT_GE(thrust_messages_.back().vector.x, 0.0);
  EXPECT_GE(thrust_messages_.back().vector.y, 0.0);

  deactivateAndCleanupController();
}
}  // namespace
