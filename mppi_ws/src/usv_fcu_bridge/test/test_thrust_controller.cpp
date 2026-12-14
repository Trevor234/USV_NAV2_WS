#include <limits>

#include "gtest/gtest.h"
#include "usv_fcu_bridge/thrust_controller.hpp"

using namespace usv_fcu_bridge;

namespace
{
const ThrustConfig config{0.25, -2.272063, -11.571784, -3.105, -0.71, 25.0, 25.0,
  80.0, 12.0, 9.0, 0.3, 1.0};

geometry_msgs::msg::TwistStamped command()
{
  geometry_msgs::msg::TwistStamped msg;
  msg.header.frame_id = "base_link";
  msg.header.stamp.sec = 1;
  msg.twist.linear.x = 1.0;
  return msg;
}
}  // namespace

TEST(Thrust, DragFeedforwardAndYawSign)
{
  VrxThrust backend(config);
  const auto straight = backend.allocate(1.0, 0.0, 1.0, 0.0, 1.0);
  EXPECT_NEAR(straight.left, (2.272063 + 11.571784) / 2, 1e-9);
  EXPECT_DOUBLE_EQ(straight.left, straight.right);
  const auto turn = backend.allocate(1.0, 0.2, 1.0, 0.2, 1.0);
  EXPECT_GT(turn.right, turn.left);
  EXPECT_NEAR(0.25 * (turn.right - turn.left), 3.105 * 0.2 + 0.71 * 0.04, 1e-9);
}

TEST(Thrust, LimitsInBothDirections)
{
  VrxThrust backend(config);
  EXPECT_DOUBLE_EQ(backend.allocate(4.0, 0.0, 0.0, 0.0, 0.02).right, 1.6);
  EXPECT_DOUBLE_EQ(backend.allocate(4.0, 0.0, 0.0, 0.0, 1.0).right, 25.0);
  EXPECT_DOUBLE_EQ(backend.allocate(-4.0, 0.0, 0.0, 0.0, 0.02).left, 23.4);
  EXPECT_DOUBLE_EQ(backend.allocate(-4.0, 0.0, 0.0, 0.0, 1.0).left, -25.0);
}

TEST(Thrust, WatchdogAndInvalidCommands)
{
  VrxThrust backend(config);
  ThrustController controller(backend, config);
  constexpr int64_t now = 1000000000;
  ASSERT_TRUE(controller.setOdometry(0.0, 0.0, now, now));
  ASSERT_TRUE(controller.setCommand(command(), now));
  EXPECT_GT(controller.update(now, 0.02).left, 0.0);
  EXPECT_EQ(controller.update(now + 300000001, 0.02).left, 0.0);
  auto invalid = command();
  invalid.header.frame_id = "odom";
  EXPECT_FALSE(controller.setCommand(invalid, now));
  EXPECT_EQ(controller.update(now, 0.02).right, 0.0);
  invalid = command();
  invalid.twist.linear.y = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(controller.setCommand(invalid, now));
  EXPECT_FALSE(controller.setCommand(command(), now - 1));
  EXPECT_FALSE(controller.setCommand(command(), now + 300000001));
}

TEST(Thrust, FcuModeContract)
{
  EXPECT_TRUE(validateFcuModeContract("mavros_guided_vel", {"GUIDED"}));
  EXPECT_FALSE(validateFcuModeContract("mavros_guided_vel", {"MANUAL"}));
  EXPECT_FALSE(validateFcuModeContract("mavros_guided_vel", {"GUIDED", "GUIDED"}));
  EXPECT_TRUE(validateFcuModeContract("mavros_rc_thrust", {"MANUAL"}));
  EXPECT_FALSE(validateFcuModeContract("mavros_rc_thrust", {}));
  EXPECT_TRUE(validateFcuModeContract("vrx_thrust", {}));
  EXPECT_TRUE(validateFcuModeContract("vrx_thrust", {"SIM"}));
  EXPECT_FALSE(validateFcuModeContract("vrx_thrust", {"GUIDED"}));
  EXPECT_FALSE(validateFcuModeContract("unknown", {}));
}
