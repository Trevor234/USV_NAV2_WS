#include <cmath>
#include <limits>

#include "gtest/gtest.h"
#include "usv_mission_adapter/mission.hpp"

using namespace usv_mission_adapter;

TEST(Projection, EquatorLingangAndDateline)
{
  auto point = project({0.0, 0.0}, {0.001, 0.001});
  EXPECT_NEAR(point.east, 111.319490793, 1e-8);
  EXPECT_NEAR(point.north, 111.319490793, 1e-8);
  point = project({30.88985, 121.8928}, {30.89085, 121.8938});
  EXPECT_NEAR(point.east, 95.529474087, 1e-8);
  EXPECT_NEAR(point.north, 111.319490793, 1e-8);
  EXPECT_NEAR(project({0.0, 179.999}, {0.0, -179.999}).east, 222.638981586, 1e-6);
}

TEST(Mission, FiltersAndOrientsWaypoints)
{
  Mission mission(true);
  mission.setOrigin({0, 0});
  const std::vector<Waypoint> waypoints{
    {{0.01, 0.01}, 16}, {{0, 0}, 16}, {{0, 0.001}, 16}, {{0, 0.001}, 82},
    {{0.001, 0.001}, 82}, {{1, 4}, 21}, {{100, 2}, 16}, {{1, 181}, 16},
    {{std::numeric_limits<double>::infinity(), 1}, 16},
    {{1, std::numeric_limits<double>::quiet_NaN()}, 16}, {{1, 2}, 16, 1},
  };
  EXPECT_TRUE(mission.setWaypoints(waypoints));
  ASSERT_EQ(mission.poses().size(), 3U);
  for (const auto & pose : mission.poses()) {
    EXPECT_NEAR(pose.yaw, std::acos(0.0), 1e-12);
  }
  EXPECT_FALSE(mission.setWaypoints(waypoints));

  Mission keep_home(false);
  keep_home.setOrigin({0, 0});
  keep_home.setWaypoints({waypoints.front()});
  ASSERT_EQ(keep_home.poses().size(), 1U);
  EXPECT_NEAR(keep_home.poses().front().yaw, std::acos(0.0) / 2.0, 1e-12);
}

TEST(Mission, WaitsReplacesClearsAndDoesNotResendFinishedGoals)
{
  Mission mission(false);
  EXPECT_EQ(mission.state(), PlanState::WaitingMission);
  EXPECT_TRUE(mission.setWaypoints({{{30.001, 121}, 16}}));
  EXPECT_EQ(mission.state(), PlanState::WaitingOrigin);
  EXPECT_EQ(mission.nextAction(), Action::None);
  EXPECT_TRUE(mission.setOrigin({30, 121}));
  EXPECT_EQ(mission.nextAction(), Action::Send);
  mission.sent();
  EXPECT_FALSE(mission.setWaypoints({{{30.001, 121}, 16}}));
  EXPECT_TRUE(mission.setWaypoints({{{30.002, 121}, 16}}));
  EXPECT_EQ(mission.nextAction(), Action::None);
  mission.accepted();
  EXPECT_EQ(mission.nextAction(), Action::Cancel);
  mission.cancelRequested();
  EXPECT_EQ(mission.nextAction(), Action::None);
  mission.finished();
  EXPECT_EQ(mission.nextAction(), Action::Send);
  mission.sent();
  mission.accepted();
  EXPECT_TRUE(mission.setWaypoints({{{0, 0}, 16}}));
  EXPECT_EQ(mission.state(), PlanState::Empty);
  EXPECT_TRUE(mission.poses().empty());
  EXPECT_EQ(mission.nextAction(), Action::Clear);
  mission.cleared();
  EXPECT_EQ(mission.nextAction(), Action::Cancel);
  mission.finished();
  EXPECT_EQ(mission.nextAction(), Action::None);
  EXPECT_FALSE(mission.setWaypoints({}));
}

TEST(Mission, RetriesRejectedRevisionAndDoesNotRepeatAcceptedRevision)
{
  Mission mission(false);
  mission.setOrigin({30, 121});
  mission.setWaypoints({{{30.001, 121}, 16}});
  ASSERT_EQ(mission.nextAction(), Action::Send);
  mission.sent();
  EXPECT_EQ(mission.nextAction(), Action::None);
  mission.finished();  // Nav2 rejected the goal before activation.
  ASSERT_EQ(mission.nextAction(), Action::Send);
  mission.sent();
  mission.accepted();
  mission.finished();
  EXPECT_EQ(mission.nextAction(), Action::None);
}
