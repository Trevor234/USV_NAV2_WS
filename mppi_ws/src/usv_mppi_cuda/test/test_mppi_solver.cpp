#include <cmath>
#include <random>

#include "gtest/gtest.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

#include "usv_mppi_cuda/mppi_math.hpp"
#include "usv_mppi_cuda/mppi_solver.hpp"

namespace usv_mppi_cuda
{
namespace
{
TEST(FootprintCollision, DetectsInteriorAndBetweenPoseCells)
{
  Settings c;
  c.half_length = 0.605f;
  c.half_beam = 0.31f;
  std::vector<unsigned char> cells(40 * 40, 0);
  CostmapView map{cells.data(), 40, 40, -2.0f, -2.0f, 10.0f};
  State at{};
  EXPECT_EQ(footprintCost(c, map, at), 0);

  // A cell fully inside the bow, not at the centre or any corner.
  cells[21 * 40 + 24] = 254;
  EXPECT_GE(footprintCost(c, map, at), 253);
  cells[21 * 40 + 24] = 0;

  // Neither endpoint overlaps this cell. The moving hull does.
  State a{}, b{};
  a.x = -0.9f;
  b.x = 0.9f;
  cells[20 * 40 + 20] = 254;
  EXPECT_EQ(footprintCost(c, map, a), 0);
  EXPECT_EQ(footprintCost(c, map, b), 0);
  EXPECT_GE(sweptFootprintCost(c, map, a, b), 253);
}

class SolverTest : public testing::TestWithParam<MotionModel>
{
protected:
  void SetUp() override
  {
    c.model = GetParam();
    c.batch_size = 259;  // Also exercises a partially filled CUDA block.
    c.iteration_count = 2;
    p.map = {map.data(), 100, 120, -2.05f, -3.05f, 10.0f};
    p.state = {0.02f, 0.11f, 0.17f, 0.24f, 0.02f, -0.03f};
    p.path.size = 28;
    for (int i = 0; i < p.path.size; ++i) {
      p.path.points[i] = {i * 0.25f, 0.3f * std::sin(0.1f * i)};
    }
    p.path.goal = {6.75f, p.path.points[27].y, -0.1f};
    preparePath(p.path);
    std::mt19937 random(430);
    std::normal_distribution<float> draw;
    const float scale = c.model == MotionModel::fossen_3dof ? 2.5f : 0.5f;
    noise.resize(static_cast<std::size_t>(c.batch_size) * c.time_steps);
    for (auto & value : noise) {value = {scale * draw(random), scale * draw(random)};}
    for (int y = 17; y < 23; ++y) {
      for (int x = 28; x < 43; ++x) {map[y * 100 + x] = 254;}
    }
    for (int y = 23; y < 26; ++y) {
      for (int x = 28; x < 43; ++x) {map[y * 100 + x] = 127;}
    }
  }

  void compare(MppiSolver & a, MppiSolver & b, double tolerance, bool inject = true)
  {
    const auto * tensor = inject ? noise.data() : nullptr;
    double max_error = 0.0;
    for (int cycle = 0; cycle < 3; ++cycle) {
      const auto ra = a.solve(p, tensor, inject ? noise.size() : 0);
      const auto rb = b.solve(p, tensor, inject ? noise.size() : 0);
      ASSERT_TRUE(ra.valid);
      ASSERT_TRUE(rb.valid);
      EXPECT_NEAR(ra.min_cost, rb.min_cost, tolerance);
      EXPECT_NEAR(ra.collision_ratio, rb.collision_ratio, tolerance);
      EXPECT_NEAR(ra.next.u, rb.next.u, tolerance);
      EXPECT_NEAR(ra.next.v, rb.next.v, tolerance);
      EXPECT_NEAR(ra.next.r, rb.next.r, tolerance);
      for (int i = 0; i < c.batch_size; ++i) {
        EXPECT_EQ(a.scores()[i].collisions, b.scores()[i].collisions) << i;
        EXPECT_NEAR(a.scores()[i].cost, b.scores()[i].cost, tolerance) << i;
        max_error = std::max(max_error, std::abs(a.scores()[i].cost - b.scores()[i].cost));
      }
      for (int i = 0; i < c.time_steps; ++i) {
        EXPECT_NEAR(a.controls()[i].a, b.controls()[i].a, tolerance) << i;
        EXPECT_NEAR(a.controls()[i].b, b.controls()[i].b, tolerance) << i;
        const auto sa = a.trajectory()[i + 1], sb = b.trajectory()[i + 1];
        EXPECT_NEAR(sa.x, sb.x, tolerance) << i;
        EXPECT_NEAR(sa.y, sb.y, tolerance) << i;
        EXPECT_NEAR(sa.psi, sb.psi, tolerance) << i;
        EXPECT_NEAR(sa.u, sb.u, tolerance) << i;
        EXPECT_NEAR(sa.v, sb.v, tolerance) << i;
        EXPECT_NEAR(sa.r, sb.r, tolerance) << i;
      }
      p.state = ra.next;
    }
    RecordProperty("max_sample_cost_absolute_error", std::to_string(max_error));
  }

  Settings c;
  Problem p;
  std::vector<unsigned char> map = std::vector<unsigned char>(100 * 120);
  std::vector<Control> noise;
};

TEST_P(SolverTest, FixedNoiseDeterministic)
{
  auto a = makeSolver(c, "cpu", map.size());
  auto b = makeSolver(c, "cpu", map.size());
  compare(*a, *b, 0.0);
}

TEST_P(SolverTest, CudaMatchesCpu)
{
  if (!cudaAvailable()) {GTEST_SKIP() << "CUDA build/device unavailable";}
  auto a = makeSolver(c, "cpu", map.size());
  auto b = makeSolver(c, "cuda", map.size());
  compare(*a, *b, 9.99e-5);
}

TEST_P(SolverTest, CudaMatchesCpuSeededPhilox)
{
  if (!cudaAvailable()) {GTEST_SKIP() << "CUDA build/device unavailable";}
  c.time_steps = 41;  // Exercise a solve beginning in the middle of a Philox block.
  if (c.model == MotionModel::fossen_3dof) {c.noise_std = {2.5f, 2.5f};}
  auto a = makeSolver(c, "cpu", map.size());
  auto b = makeSolver(c, "cuda", map.size());
  compare(*a, *b, 9.99e-5, false);
}

TEST_P(SolverTest, CommandAndDynamicsLimits)
{
  auto solver = makeSolver(c, "cpu", map.size());
  p.map = {};
  Control previous{};
  for (int cycle = 0; cycle < 4; ++cycle) {
    const auto result = solver->solve(p, noise.data(), noise.size());
    ASSERT_TRUE(result.valid);
    for (int t = 0; t < c.time_steps; ++t) {
      const Control cmd = solver->controls()[t];
      const Control prior = t ? solver->controls()[t - 1] : previous;
      const float dt = t ? c.model_dt : c.control_dt;
      if (c.model == MotionModel::lag_diffdrive) {
        EXPECT_GE(cmd.a, c.lag.vx_min);
        EXPECT_LE(cmd.a, c.lag.vx_max);
        EXPECT_LE(std::abs(cmd.b), c.lag.wz_max);
        EXPECT_LE(cmd.a - prior.a, c.lag.ax_max_cmd * dt + 1.e-6f);
        EXPECT_GE(cmd.a - prior.a, c.lag.ax_min_cmd * dt - 1.e-6f);
        EXPECT_LE(std::abs(cmd.b - prior.b), c.lag.az_max_cmd * dt + 1.e-6f);
        const auto & before = solver->trajectory()[t];
        const auto & after = solver->trajectory()[t + 1];
        EXPECT_LE(after.u - before.u, c.lag.ax_max * c.model_dt + 1.e-6f);
        EXPECT_GE(after.u - before.u, c.lag.ax_min * c.model_dt - 1.e-6f);
        EXPECT_LE(std::abs(after.r - before.r), c.lag.az_max * c.model_dt + 1.e-6f);
      } else {
        EXPECT_LE(std::abs(cmd.a), 25.0f);
        EXPECT_LE(std::abs(cmd.b), 25.0f);
        EXPECT_LE(std::abs(cmd.a - prior.a), 80.0f * dt + 1.e-6f);
        EXPECT_LE(std::abs(cmd.b - prior.b), 80.0f * dt + 1.e-6f);
      }
      const auto & state = solver->trajectory()[t + 1];
      EXPECT_LE(std::abs(state.psi), pi);
    }
    p.state = result.next;
    previous = result.command;
  }
  // Force saturation on both axes while crossing the heading wrap boundary.
  State state{0, 0, pi - 0.01f, -10.0f, 0.0f, 10.0f};
  if (c.model == MotionModel::lag_diffdrive) {
    const auto after = advance(c, state, {1.0f, -1.0f}, c.model_dt);
    EXPECT_NEAR(after.u - state.u, c.lag.ax_max * c.model_dt, 1.e-6);
    EXPECT_NEAR(after.r - state.r, -c.lag.az_max * c.model_dt, 1.e-6);
    EXPECT_LT(after.psi, 0.0f);
  } else {
    const Control high = project(c, {100.0f, -100.0f}, {24.0f, -24.0f}, c.model_dt, 1.0f);
    EXPECT_FLOAT_EQ(high.a, 25.0f);
    EXPECT_FLOAT_EQ(high.b, -25.0f);
    const Control rising = project(c, {100.0f, -100.0f}, {}, c.model_dt, 1.0f);
    EXPECT_FLOAT_EQ(rising.a, 8.0f);
    EXPECT_FLOAT_EQ(rising.b, -8.0f);
  }
}

INSTANTIATE_TEST_SUITE_P(Models, SolverTest,
  testing::Values(MotionModel::lag_diffdrive, MotionModel::fossen_3dof),
  [](const auto & value) {return motionModelName(value.param);});

TEST(Fossen, EquilibriumAndYawSign)
{
  Settings c;
  c.model = MotionModel::fossen_3dof;
  State straight, turning;
  for (int i = 0; i < 350; ++i) {
    straight = advance(c, straight, {4.0f, 4.0f}, 0.1f);
    turning = advance(c, turning, {-2.0f, 2.0f}, 0.1f);
  }
  EXPECT_NEAR(straight.u, 0.739, 0.02);
  EXPECT_FLOAT_EQ(straight.r, 0.0f);
  EXPECT_GT(turning.r, 0.1f);
  EXPECT_GT(advance(c, {}, {-2.0f, 2.0f}, 0.05f).psi, 0.0f);
}

TEST(MppiSolver, AvoidsLethalBlock)
{
  Settings c;
  c.batch_size = 1024;
  c.time_steps = 60;
  c.lag.wz_max = 0.8f;
  c.lag.az_max_cmd = 1.6f;
  c.cruise_speed = 0.75f;
  std::vector<unsigned char> map(160 * 100);
  Problem p;
  p.state = {0.0f, 0.0f, 0.0f, 0.45f};
  p.map = {map.data(), 160, 100, -2.0f, -5.0f, 10.0f};
  for (int y = 48; y <= 52; ++y) {
    for (int x = 35; x <= 39; ++x) {map[y * 160 + x] = 254;}
  }
  p.path.size = 25;
  for (int i = 0; i < p.path.size; ++i) {
    const float x = i * 0.25f;
    p.path.points[i] = {x, std::min(x * 0.65f, 0.95f)};
  }
  p.path.goal = {6.0f, 0.95f};
  preparePath(p.path);
  State straight = p.state;
  for (int t = 0; t < 25; ++t) {straight = advance(c, straight, {0.7f, 0}, c.model_dt);}
  EXPECT_GE(footprintCost(c, p.map, straight), 253);
  auto solver = makeSolver(c, "cpu", map.size());
  const auto result = solver->solve(p);
  ASSERT_TRUE(result.valid);
  EXPECT_GT(result.collision_ratio, 0.0);
  const auto * trace = solver->trajectory();
  for (int t = 0; t <= c.time_steps; ++t) {
    EXPECT_LT(footprintCost(c, p.map, trace[t]), 253);
    // Test the whole hull rectangle against the obstacle, with its grid margin.
    for (float x = -0.6f; x <= 0.601f; x += 0.05f) {
      for (float y = -0.3f; y <= 0.301f; y += 0.05f) {
        const auto & s = trace[t];
        EXPECT_LT(mapCost(p.map, s.x + x * std::cos(s.psi) - y * std::sin(s.psi),
          s.y + x * std::sin(s.psi) + y * std::cos(s.psi)), 253);
      }
    }
  }
  EXPECT_GT(trace[c.time_steps].x, 1.9f);
  EXPECT_GT(trace[c.time_steps].y, 0.45f);
  EXPECT_EQ(mapCost(p.map, -2.001f, 0.0f), 255);
}

class PluginTest : public testing::Test
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};

TEST_F(PluginTest, LoadsAndRunsLifecycle)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("mppi_plugin_test");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("mppi_test_costmap");
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{})).successful);
  ASSERT_EQ(costmap->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  costmap->getCostmap()->resizeMap(200, 200, 0.1, -10., -10.);
  auto * cells = costmap->getCostmap()->getCharMap();
  std::fill_n(cells, 200 * 200, 0);
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf->setUsingDedicatedThread(true);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = costmap->getGlobalFrameID();
  transform.child_frame_id = "path_frame";
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf->setTransform(transform, "test", true));
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto controller = loader.createUniqueInstance("usv_mppi_cuda::MppiController");
  node->declare_parameter("FollowPath.backend", "cpu");
  node->declare_parameter("FollowPath.batch_size", 32);
  controller->configure(node, "FollowPath", tf, costmap);
  controller->activate();
  nav_msgs::msg::Path path;
  path.header.frame_id = "path_frame";
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = path.header.frame_id;
  pose.pose.orientation.w = 1.0;
  for (int i = 0; i < 200; ++i) {
    pose.pose.position.x = i * 0.1;
    path.poses.push_back(pose);
  }
  controller->setPlan(path);
  controller->setSpeedLimit(20.0, true);
  pose.pose.position.x = 0.0;
  const auto result = controller->computeVelocityCommands(pose, geometry_msgs::msg::Twist(), nullptr);
  EXPECT_EQ(result.header.frame_id, "base_link");
  EXPECT_GT(result.header.stamp.sec, 0);
  EXPECT_GT(result.twist.linear.x, 0.0);
  EXPECT_LE(result.twist.linear.x, 0.8 * 0.2);
  controller->deactivate();
  controller->cleanup();
}

TEST_F(PluginTest, SpeedLimitOverrideAllowsAboveDefaultAndRestoresOnZero)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("mppi_override_test");
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("mppi_override_costmap");
  ASSERT_TRUE(costmap->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{})).successful);
  ASSERT_EQ(costmap->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  costmap->getCostmap()->resizeMap(200, 200, 0.1, -10., -10.);
  std::fill_n(costmap->getCostmap()->getCharMap(), 200 * 200, 0);
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf->setUsingDedicatedThread(true);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = costmap->getGlobalFrameID();
  transform.child_frame_id = "path_frame";
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf->setTransform(transform, "test", true));
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto controller = loader.createUniqueInstance("usv_mppi_cuda::MppiController");
  node->declare_parameter("FollowPath.backend", "cpu");
  node->declare_parameter("FollowPath.batch_size", 32);
  node->declare_parameter("FollowPath.vx_max", 0.8);
  node->declare_parameter("FollowPath.cruise_speed", 0.6);
  node->declare_parameter("FollowPath.ax_max_cmd", 1.3);
  node->declare_parameter("FollowPath.allow_speed_limit_override", true);
  node->declare_parameter("FollowPath.max_override_speed", 2.8);
  controller->configure(node, "FollowPath", tf, costmap);
  controller->activate();

  nav_msgs::msg::Path path;
  path.header.frame_id = "path_frame";
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = path.header.frame_id;
  pose.pose.orientation.w = 1.0;
  for (int i = 0; i < 200; ++i) {
    pose.pose.position.x = i * 0.1;
    path.poses.push_back(pose);
  }
  controller->setPlan(path);

  // Override to 1.6 m/s (above default vx_max=0.8 m/s)
  controller->setSpeedLimit(1.6, false);
  pose.pose.position.x = 0.0;
  geometry_msgs::msg::Twist vel;
  vel.linear.x = 1.4;
  geometry_msgs::msg::TwistStamped cmd;
  for (int step = 0; step < 30; ++step) {
    cmd = controller->computeVelocityCommands(pose, vel, nullptr);
  }
  EXPECT_GT(cmd.twist.linear.x, 1.0);
  EXPECT_LE(cmd.twist.linear.x, 1.6 + 1e-3);

  // Zero restores default vx_max = 0.8 m/s smoothly
  controller->setSpeedLimit(0.0, false);
  vel.linear.x = 0.6;
  for (int step = 0; step < 30; ++step) {
    cmd = controller->computeVelocityCommands(pose, vel, nullptr);
  }
  EXPECT_LE(cmd.twist.linear.x, 0.8 + 1e-3);

  controller->deactivate();
  controller->cleanup();
}
}  // namespace
}  // namespace usv_mppi_cuda
