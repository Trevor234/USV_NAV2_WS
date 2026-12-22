#include <cmath>
#include <random>

#include "gtest/gtest.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

#include "usv_mppi_cuda/mppi_math.hpp"
#include "usv_mppi_cuda/mppi_solver.hpp"
#include "usv_mppi_cuda/path_projection.hpp"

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

std::vector<ProjectionPoint> sampleFigureEight(double radius, double spacing)
{
  constexpr int dense_count = 40000;
  constexpr double two_pi = 6.28318530717958647692;
  const auto curve = [radius](double t) -> ProjectionPoint {
      const double s = std::sin(t);
      const double c = std::cos(t);
      const double denom = 1.0 + s * s;
      return {radius * c / denom, radius * s * c / denom};
    };
  std::vector<ProjectionPoint> dense;
  dense.reserve(dense_count + 1);
  for (int i = 0; i <= dense_count; ++i) {
    dense.push_back(curve(two_pi * i / dense_count));
  }
  std::vector<double> cumulative(dense.size(), 0.0);
  for (std::size_t i = 1; i < dense.size(); ++i) {
    cumulative[i] = cumulative[i - 1] + std::hypot(
      dense[i].x - dense[i - 1].x, dense[i].y - dense[i - 1].y);
  }
  const double total = cumulative.back();
  const auto count = static_cast<int>((total - 1e-6) / spacing) + 1;
  std::vector<ProjectionPoint> out;
  out.reserve(static_cast<std::size_t>(count));
  std::size_t cursor = 0;
  for (int k = 0; k < count; ++k) {
    const double target = k * spacing;
    while (cursor + 1 < cumulative.size() && cumulative[cursor + 1] < target) {++cursor;}
    if (cursor + 1 >= cumulative.size()) {
      out.push_back(dense.back());
      continue;
    }
    const double seg = cumulative[cursor + 1] - cumulative[cursor];
    const double t = seg > 1e-12 ? (target - cumulative[cursor]) / seg : 0.0;
    const auto & a = dense[cursor];
    const auto & b = dense[cursor + 1];
    out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
  }
  return out;
}

std::pair<std::size_t, std::size_t> figureEightCrossings(
  const std::vector<ProjectionPoint> & path)
{
  const std::size_t half = path.size() / 2;
  std::size_t first = 0, second = half;
  double first_d = 1e30, second_d = 1e30;
  for (std::size_t i = 0; i < half; ++i) {
    const double d = std::hypot(path[i].x, path[i].y);
    if (d < first_d) {first_d = d; first = i;}
  }
  for (std::size_t i = half; i < path.size(); ++i) {
    const double d = std::hypot(path[i].x, path[i].y);
    if (d < second_d) {second_d = d; second = i;}
  }
  return {first, second};
}

double tangentYaw(const std::vector<ProjectionPoint> & path, std::size_t i)
{
  if (i + 1 < path.size()) {
    return std::atan2(path[i + 1].y - path[i].y, path[i + 1].x - path[i].x);
  }
  return std::atan2(path[i].y - path[i - 1].y, path[i].x - path[i - 1].x);
}

ProjectionPoint offsetPoint(
  const std::vector<ProjectionPoint> & path, std::size_t i, double lateral)
{
  double dx, dy;
  if (i + 1 < path.size()) {
    dx = path[i + 1].x - path[i].x;
    dy = path[i + 1].y - path[i].y;
  } else {
    dx = path[i].x - path[i - 1].x;
    dy = path[i].y - path[i - 1].y;
  }
  const double len = std::hypot(dx, dy);
  return {path[i].x - (dy / len) * lateral, path[i].y + (dx / len) * lateral};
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

TEST(PathProjection, Figure8CrossingNoJump)
{
  const auto path = sampleFigureEight(10.0, 0.25);
  ASSERT_GT(path.size(), 100u);
  ASSERT_LT(std::hypot(path[0].x - 10.0, path[0].y), 0.01);
  const auto crossings = figureEightCrossings(path);
  const std::size_t first_cross = crossings.first;
  const std::size_t second_cross = crossings.second;
  ASSERT_GT(first_cross, 0u);
  ASSERT_GT(second_cross, first_cross + 10u);
  ASSERT_LT(std::hypot(path[first_cross].x, path[first_cross].y), 0.2);
  ASSERT_LT(std::hypot(path[second_cross].x, path[second_cross].y), 0.2);
  const std::size_t midpoint = (first_cross + second_cross) / 2;
  const ProjectionConfig cfg;
  for (const double lateral : {0.8, -0.8}) {
    PathProjectionTracker tracker;
    const auto fn = [&path](std::size_t i) -> ProjectionPoint {return path[i];};
    tracker.syncPlan(path.size(), fn);
    std::size_t previous = 0;
    std::size_t max_step = 0;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
      const auto robot = offsetPoint(path, i, lateral);
      const double yaw = tangentYaw(path, i);
      const auto result = tracker.project(path.size(), fn, robot.x, robot.y, yaw, cfg);
      ASSERT_GE(result.segment_index, previous) << "step " << i << " lateral " << lateral;
      max_step = std::max(max_step, result.segment_index - previous);
      previous = result.segment_index;
      if (i + 2 >= first_cross && i <= first_cross + 2) {
        EXPECT_LT(result.segment_index, midpoint) << "jumped to branch 2 at " << i;
      }
      if (i + 2 >= second_cross && i <= second_cross + 2) {
        EXPECT_GT(result.segment_index, midpoint) << "jumped to branch 1 at " << i;
        EXPECT_GE(result.segment_index, second_cross > 4 ? second_cross - 4 : 0u)
          << "left branch 2 at " << i;
      }
    }
    EXPECT_LE(max_step, 8u) << "branch jump detected with lateral " << lateral;
    EXPECT_GE(tracker.cursorIndex(), path.size() - 4) << "did not finish path";
    EXPECT_TRUE(tracker.initialized());
  }
}

TEST(PathProjection, SameFingerprintPreservesCursor)
{
  const auto path = sampleFigureEight(10.0, 0.25);
  const auto crossings = figureEightCrossings(path);
  const std::size_t target = (crossings.first + crossings.second) / 2;
  const ProjectionConfig cfg;
  PathProjectionTracker tracker;
  const auto fn = [&path](std::size_t i) -> ProjectionPoint {return path[i];};
  tracker.syncPlan(path.size(), fn);
  for (std::size_t i = 0; i <= target; ++i) {
    const double yaw = tangentYaw(path, i);
    tracker.project(path.size(), fn, path[i].x, path[i].y, yaw, cfg);
  }
  const std::size_t before = tracker.cursorIndex();
  ASSERT_TRUE(tracker.initialized());
  ASSERT_GT(before, crossings.first);
  const auto copy = path;
  tracker.syncPlan(copy.size(), [&copy](std::size_t i) -> ProjectionPoint {
    return copy[i];
  });
  EXPECT_TRUE(tracker.initialized());
  EXPECT_EQ(tracker.cursorIndex(), before);
}

TEST(PathProjection, ReplanAtCrossingSelectsAlignedBranch)
{
  const auto path = sampleFigureEight(10.0, 0.25);
  const auto crossings = figureEightCrossings(path);
  const std::size_t first_cross = crossings.first;
  const std::size_t second_cross = crossings.second;
  const double branch2_yaw = tangentYaw(path, second_cross);
  const ProjectionConfig cfg;
  PathProjectionTracker tracker;
  tracker.reset();
  const auto fn = [&path](std::size_t i) -> ProjectionPoint {return path[i];};
  const auto result = tracker.project(path.size(), fn, 0.0, 0.0, branch2_yaw, cfg);
  EXPECT_TRUE(tracker.initialized());
  EXPECT_TRUE(result.relocalized);
  EXPECT_GT(result.segment_index, (first_cross + second_cross) / 2);
  EXPECT_NEAR(static_cast<double>(result.segment_index),
    static_cast<double>(second_cross), 3.0);
}

TEST(PathProjection, OffTrackRelocalizesSafely)
{
  std::vector<ProjectionPoint> path;
  path.reserve(201);
  for (int i = 0; i <= 200; ++i) {path.push_back({i * 0.25, 0.0});}
  const ProjectionConfig cfg;
  PathProjectionTracker tracker;
  const auto fn = [&path](std::size_t i) -> ProjectionPoint {return path[i];};
  tracker.syncPlan(path.size(), fn);
  const auto initial = tracker.project(path.size(), fn, 0.0, 0.0, 0.0, cfg);
  ASSERT_TRUE(tracker.initialized());
  ASSERT_EQ(initial.segment_index, 0u);
  const std::size_t far_index = 120;
  const double far_x = path[far_index].x;
  ASSERT_GT(far_x, cfg.relocalize_dist_m);
  const auto jumped = tracker.project(path.size(), fn, far_x, 0.0, 0.0, cfg);
  EXPECT_TRUE(jumped.relocalized);
  const std::size_t diff = jumped.segment_index >= far_index ?
    jumped.segment_index - far_index : far_index - jumped.segment_index;
  EXPECT_LE(diff, 1u);
  EXPECT_EQ(tracker.cursorIndex(), jumped.segment_index);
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

TEST(MppiSolver, DubinsLoopDoesNotDeadlockAndLongStraightDoesNotPrematurelySlow)
{
  Settings c;
  c.batch_size = 512;
  c.time_steps = 40;
  c.cruise_speed = 0.80f;
  c.lag.vx_max = 0.80f;
  c.lag.wz_max = 0.45f;
  c.approach_distance = 3.5f;
  c.min_approach_speed = 0.25f;
  c.approach_stop_distance = 0.5f;

  // 1) Reproduce 2026-12-21 14:08:42 HOLD_RETURNING: boat 1.0 m ahead of hold point facing
  //    away, with a 22.5 m Dubins teardrop loop leading back to the hold point.
  Problem loop_p;
  loop_p.state = {0.0f, 1.0f, pi * 0.5f, 0.01f, 0.0f, 0.0f};
  loop_p.ignore_goal_angle = true;
  loop_p.path.size = 41;
  for (int i = 0; i < loop_p.path.size; ++i) {
    // First 10 m of the 22.5 m teardrop arc heading north-then-east.
    const float th = pi * 0.5f - (pi * 0.5f) * (static_cast<float>(i) / 40.0f);
    loop_p.path.points[i] = {3.5f * (1.0f - std::sin(th)), 1.0f + 3.5f * std::cos(th)};
  }
  // True Euclidean goal is only 1.0 m behind the boat, while global remaining arc is 22.5 m.
  loop_p.path.goal = {0.0f, 0.0f, -pi * 0.5f};
  loop_p.path.total_remaining_s = 22.5f;
  preparePath(loop_p.path);

  auto solver = makeSolver(c, "cpu", 1);
  Solution res;
  for (int step = 0; step < 30; ++step) {
    res = solver->solve(loop_p);
    ASSERT_TRUE(res.valid);
    loop_p.state = res.next;
  }
  EXPECT_GE(res.command.a, 0.40f);

  // 2) Long straight leg with 8 m local crop but 35 m global remaining arc must not slow down.
  Problem straight_p;
  straight_p.state = {0.0f, 0.0f, 0.0f, 0.80f, 0.0f, 0.0f};
  straight_p.path.size = 33;
  for (int i = 0; i < straight_p.path.size; ++i) {
    straight_p.path.points[i] = {i * 0.25f, 0.0f};
  }
  straight_p.path.goal = {35.0f, 0.0f, 0.0f};
  straight_p.path.total_remaining_s = 35.0f;
  preparePath(straight_p.path);
  auto straight_solver = makeSolver(c, "cpu", 1);
  for (int step = 0; step < 40; ++step) {
    res = straight_solver->solve(straight_p);
    ASSERT_TRUE(res.valid);
  }
  EXPECT_GE(res.command.a, 0.72f);

  // 3) approachSpeed keeps >= 0.25 m/s at d_eff = 0.8 m and tapers linearly below 0.5 m.
  EXPECT_NEAR(approachSpeed(c, straight_p, 0.8f), 0.25f, 1e-4f);
  EXPECT_NEAR(approachSpeed(c, straight_p, 0.25f), 0.125f, 1e-4f);
  EXPECT_NEAR(approachSpeed(c, straight_p, 0.0f), 0.0f, 1e-4f);
}

TEST(MppiSolver, CurvatureBrakingEnvelopeRespectsSpeedLimitsAndIgnoresJitter)
{
  Settings c;
  c.batch_size = 512;
  c.time_steps = 40;
  c.cruise_speed = 0.80f;
  c.lag.vx_max = 0.80f;
  c.lag.max_override_speed = 2.50f;
  c.lag.wz_max = 0.45f;
  c.lag.ax_max_cmd = 0.35f;
  c.lag.ax_min_cmd = -0.45f;
  c.curvature_speed_limit_enabled = true;
  c.lat_accel_max = 0.38f;
  c.curvature_wz_margin = 0.80f;
  c.min_curvature_speed = 0.50f;
  c.curvature_decel_mps2 = 0.30f;
  c.curvature_react_time_s = 0.75f;

  // 1) R = 4.3 m bend starting 3 m ahead at 1.95 m/s -> continuous slowdown to ~1.28 m/s.
  Problem bend;
  bend.state = {0.0f, 0.0f, 0.0f, 1.95f, 0.0f, 0.0f};
  bend.speed_limit = 1.95f;
  bend.speed_limit_override = true;
  bend.path.size = 49;
  constexpr float kRadius = 4.3f;
  for (int i = 0; i < bend.path.size; ++i) {
    const float s = i * 0.25f;
    if (s <= 3.0f) {
      bend.path.points[i] = {s, 0.0f};
    } else {
      const float th = (s - 3.0f) / kRadius;
      bend.path.points[i] = {3.0f + kRadius * std::sin(th), kRadius * (1.0f - std::cos(th))};
    }
  }
  bend.path.goal = {bend.path.points[48].x, bend.path.points[48].y, 2.0f};
  bend.path.total_remaining_s = 30.0f;
  preparePath(bend.path);

  auto solver = makeSolver(c, "cpu", 1);
  const auto bend_res = solver->solve(bend);
  ASSERT_TRUE(bend_res.valid);
  // 3.75 m before full-curvature entry: envelope begins smoothly tapering below 1.95 m/s (~1.73).
  EXPECT_LT(bend_res.curvature_speed_cap, 1.82f);
  EXPECT_GT(bend_res.curvature_speed_cap, 1.25f);

  // Inside the R = 4.3 m arc: cap settles right at steady-state curve speed sqrt(0.38 * 4.3) ~= 1.28.
  Problem in_arc = bend;
  for (int i = 0; i < in_arc.path.size; ++i) {
    const float th = (i * 0.25f) / kRadius;
    in_arc.path.points[i] = {kRadius * std::sin(th), kRadius * (1.0f - std::cos(th))};
  }
  in_arc.path.goal = {in_arc.path.points[48].x, in_arc.path.points[48].y, 2.5f};
  in_arc.path.total_remaining_s = 30.0f;
  preparePath(in_arc.path);
  auto arc_solver = makeSolver(c, "cpu", 1);
  const auto arc_res = arc_solver->solve(in_arc);
  ASSERT_TRUE(arc_res.valid);
  EXPECT_NEAR(arc_res.curvature_speed_cap, std::sqrt(0.38f * kRadius), 0.08f);

  // 2) External low speed limit (0.16 m/s) MUST NEVER be raised by min_curvature_speed (0.50 m/s).
  Problem low_lim = bend;
  low_lim.state.u = 0.16f;
  low_lim.speed_limit = 0.16f;
  low_lim.speed_limit_override = false;
  auto low_solver = makeSolver(c, "cpu", 1);
  const auto low_res = low_solver->solve(low_lim);
  ASSERT_TRUE(low_res.valid);
  EXPECT_LE(low_res.curvature_speed_cap, 0.16f + 1e-4f);
  EXPECT_LE(low_res.command.a, 0.16f + 1e-4f);

  // 3) Straight line with +/-2.5 deg (5 deg step) HybridAStar quantization jitter does not brake.
  Problem jitter;
  jitter.state = {0.0f, 0.0f, 0.0f, 1.95f, 0.0f, 0.0f};
  jitter.speed_limit = 1.95f;
  jitter.speed_limit_override = true;
  jitter.path.size = 49;
  float x = 0.0f, y = 0.0f;
  for (int i = 0; i < jitter.path.size; ++i) {
    jitter.path.points[i] = {x, y};
    const float h = ((i % 2) == 0 ? 1.0f : -1.0f) * (2.5f * pi / 180.0f);
    x += 0.25f * std::cos(h);
    y += 0.25f * std::sin(h);
  }
  jitter.path.goal = {x, y, 0.0f};
  jitter.path.total_remaining_s = 30.0f;
  preparePath(jitter.path);
  auto jitter_solver = makeSolver(c, "cpu", 1);
  const auto jitter_res = jitter_solver->solve(jitter);
  ASSERT_TRUE(jitter_res.valid);
  EXPECT_NEAR(jitter_res.curvature_speed_cap, 1.95f, 1e-3f);

  // 4) Short path (< 7 points / < 2.0 m) bypasses curvature speed limiting.
  Problem short_p;
  short_p.state = {0.0f, 0.0f, 0.0f, 0.80f, 0.0f, 0.0f};
  short_p.speed_limit = 0.80f;
  short_p.path.size = 5;
  short_p.path.points[0] = {0.0f, 0.0f};
  short_p.path.points[1] = {0.25f, 0.0f};
  short_p.path.points[2] = {0.45f, 0.20f};
  short_p.path.points[3] = {0.45f, 0.45f};
  short_p.path.points[4] = {0.25f, 0.65f};
  short_p.path.goal = {0.25f, 0.65f, pi};
  preparePath(short_p.path);
  auto short_solver = makeSolver(c, "cpu", 1);
  const auto short_res = short_solver->solve(short_p);
  ASSERT_TRUE(short_res.valid);
  EXPECT_NEAR(short_res.curvature_speed_cap, 0.80f, 1e-3f);
}

TEST(MppiSolver, AlgebraicSideslipAndCogAlignment)
{
  Settings c;
  c.model = MotionModel::lag_diffdrive;
  c.sideslip_coeff = 0.35f;

  // Forward left turn: u > 0, r > 0 -> outward right sideslip v < 0.
  State turning{0.0f, 0.0f, 0.0f, 1.5f, 0.0f, 0.30f};
  const State next = advance(c, turning, {1.5f, 0.30f}, 0.1f);
  EXPECT_NEAR(next.v, -0.35f * 1.5f * 0.30f, 1e-4f);
  EXPECT_LT(next.y, 0.0f);  // Outward lateral displacement during left turn.

  // Negative drift u < 0 must clamp max(0, u) so sideslip does not flip sign.
  State reverse_drift{0.0f, 0.0f, 0.0f, -0.2f, 0.0f, 0.30f};
  const State next_rev = advance(c, reverse_drift, {0.0f, 0.30f}, 0.05f);
  EXPECT_FLOAT_EQ(next_rev.v, 0.0f);

  // At u = 1.5 m/s, COG heading chi = psi + atan2(v, u) aligned with path heading has lower cost
  // than pure bow heading psi aligned with path heading.
  Problem p;
  p.path.size = 2;
  p.path.points[0] = {0.0f, 0.0f};
  p.path.points[1] = {20.0f, 0.0f};
  p.path.goal = {20.0f, 0.0f, 0.0f};
  p.path.total_remaining_s = 20.0f;
  preparePath(p.path);
  const float slip = std::atan2(-0.20f, 1.5f);
  State bow_aligned{0.0f, 0.0f, 0.0f, 1.5f, -0.20f, 0.0f};
  State cog_aligned{0.0f, 0.0f, -slip, 1.5f, -0.20f, 0.0f};
  PathMatch match{0.0f, 0.0f, 0.0f};
  const float cost_bow = criticCost(c, p, bow_aligned, {1.5f, 0.0f}, {1.5f, 0.0f}, match, 0.0f, 0);
  const float cost_cog = criticCost(c, p, cog_aligned, {1.5f, 0.0f}, {1.5f, 0.0f}, match, 0.0f, 0);
  EXPECT_LT(cost_cog, cost_bow);
}

TEST(MppiSolver, PseudoHuberPreventsFarOffTrackCollapseAndReportsEss)
{
  Settings huber_cfg;
  huber_cfg.batch_size = 1024;
  huber_cfg.time_steps = 40;
  huber_cfg.cruise_speed = 0.80f;
  huber_cfg.lag.vx_max = 0.80f;
  huber_cfg.lag.wz_max = 0.45f;
  huber_cfg.path_align_weight = 10.0f;
  huber_cfg.path_align_huber_delta = 1.0f;

  Settings quad_cfg = huber_cfg;
  quad_cfg.path_align_huber_delta = 0.0f;

  // Boat is 20 m south of an eastbound straight path, pointing east.
  Problem p;
  p.state = {0.0f, -20.0f, 0.0f, 0.80f, 0.0f, 0.0f};
  p.path.size = 41;
  for (int i = 0; i < p.path.size; ++i) {
    p.path.points[i] = {i * 0.5f, 0.0f};
  }
  p.path.goal = {40.0f, 0.0f, 0.0f};
  p.path.total_remaining_s = 40.0f;
  preparePath(p.path);

  auto huber_solver = makeSolver(huber_cfg, "cpu", 1);
  auto quad_solver = makeSolver(quad_cfg, "cpu", 1);

  const auto quad_res = quad_solver->solve(p);
  ASSERT_TRUE(quad_res.valid);

  Problem sim = p;
  double ess_sum = 0.0;
  int sign_flips = 0;
  float prev_r = 0.0f;
  constexpr int kSteps = 60;
  for (int step = 0; step < kSteps; ++step) {
    const auto res = huber_solver->solve(sim);
    ASSERT_TRUE(res.valid);
    EXPECT_TRUE(std::isfinite(res.ess));
    ess_sum += res.ess;
    if (step > 0 && res.command.b * prev_r < -0.02f) {
      ++sign_flips;
    }
    prev_r = res.command.b;
    sim.state = res.next;
  }
  const double mean_ess = ess_sum / static_cast<double>(kSteps);
  EXPECT_GT(mean_ess, quad_res.ess);
  EXPECT_GT(mean_ess, 5.0);
  EXPECT_LE(sign_flips, 1);
  EXPECT_GT(sim.state.psi, 0.25f);
  EXPECT_GT(sim.state.y, p.state.y + 0.2f);  // Converged smoothly northward toward path.
}
}  // namespace
}  // namespace usv_mppi_cuda
