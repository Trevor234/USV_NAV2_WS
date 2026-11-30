#include <limits>

#include "gtest/gtest.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "usv_localization/odom_tf_bridge.hpp"

using usv_localization::convertOdometry;

namespace
{
nav_msgs::msg::Odometry sample()
{
  nav_msgs::msg::Odometry msg;
  msg.header.frame_id = "map";
  msg.header.stamp.sec = 12;
  msg.child_frame_id = "base_link";
  msg.pose.pose.position.x = 4.0;
  msg.pose.pose.position.y = 2.0;
  tf2::Quaternion q;
  q.setRPY(0.261799388, -0.174532925, 1.0);
  msg.pose.pose.orientation = tf2::toMsg(q);
  msg.twist.twist.linear.x = 1.4;
  msg.twist.twist.linear.y = -0.3;
  return msg;
}

geometry_msgs::msg::Transform identity()
{
  geometry_msgs::msg::Transform t;
  t.rotation.w = 1.0;
  return t;
}
}  // namespace

TEST(OdomTfBridge, PoseAndTwistContract)
{
  auto map_from_odom = identity();
  map_from_odom.translation.x = 1.0;
  tf2::Quaternion yaw;
  yaw.setRPY(0.0, 0.0, 1.5707963267948966);
  map_from_odom.rotation = tf2::toMsg(yaw);
  const auto msg = sample();
  const auto out = convertOdometry(msg, map_from_odom);
  ASSERT_TRUE(out);
  EXPECT_EQ(out->base.header.frame_id, "odom");
  EXPECT_EQ(out->base.child_frame_id, "base_link");
  EXPECT_EQ(out->base.header.stamp, msg.header.stamp);
  EXPECT_NEAR(out->base.transform.translation.x, 2.0, 1e-12);
  EXPECT_NEAR(out->base.transform.translation.y, -3.0, 1e-12);
  EXPECT_EQ(out->odometry.twist, msg.twist);
}

TEST(OdomTfBridge, LevelAndPreserveHeading)
{
  const auto msg = sample();
  const auto out = convertOdometry(msg, identity());
  ASSERT_TRUE(out);
  tf2::Quaternion base, correction;
  tf2::fromMsg(out->base.transform.rotation, base);
  tf2::fromMsg(out->stabilized.transform.rotation, correction);
  double roll, pitch, yaw;
  tf2::Matrix3x3(base * correction).getRPY(roll, pitch, yaw);
  EXPECT_NEAR(roll, 0.0, 1e-6);
  EXPECT_NEAR(pitch, 0.0, 1e-6);
  EXPECT_NEAR(yaw, 1.0, 1e-6);
  EXPECT_EQ(out->stabilized.transform.translation.x, 0.0);
}

TEST(OdomTfBridge, RejectInvalidInputs)
{
  auto msg = sample();
  msg.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(convertOdometry(msg, identity()));
  msg = sample();
  msg.twist.twist.angular.z = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(convertOdometry(msg, identity()));
  msg = sample();
  msg.pose.pose.orientation = geometry_msgs::msg::Quaternion{};
  msg.pose.pose.orientation.w = 0.0;
  EXPECT_FALSE(convertOdometry(msg, identity()));
  msg.pose.pose.orientation.w = 1e-8;
  EXPECT_FALSE(convertOdometry(msg, identity()));
}
