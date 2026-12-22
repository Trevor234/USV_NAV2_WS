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

TEST(OdomTfBridge, StabilizedTransformFromImuMatchesOdomLeveling)
{
  sensor_msgs::msg::Imu imu;
  imu.header.frame_id = "base_link";
  imu.header.stamp.sec = 15;
  imu.header.stamp.nanosec = 250000000;
  tf2::Quaternion q;
  q.setRPY(0.22, -0.14, -1.8);
  imu.orientation = tf2::toMsg(q);

  const auto stabilized = usv_localization::stabilizedTransformFromImu(imu);
  ASSERT_TRUE(stabilized);
  EXPECT_EQ(stabilized->header.frame_id, "base_link");
  EXPECT_EQ(stabilized->child_frame_id, "base_stabilized");
  EXPECT_EQ(stabilized->header.stamp.sec, 15);
  EXPECT_EQ(stabilized->header.stamp.nanosec, 250000000U);

  tf2::Quaternion correction;
  tf2::fromMsg(stabilized->transform.rotation, correction);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q * correction).getRPY(roll, pitch, yaw);
  EXPECT_NEAR(roll, 0.0, 1e-6);
  EXPECT_NEAR(pitch, 0.0, 1e-6);
  EXPECT_NEAR(yaw, -1.8, 1e-6);

  imu.orientation_covariance[0] = -1.0;
  EXPECT_FALSE(usv_localization::stabilizedTransformFromImu(imu));
}

TEST(OdomTfBridge, BuildMappingOdometryPreserves3DPose)
{
  auto msg = sample();
  msg.pose.pose.position.z = 0.42;
  const auto out = usv_localization::buildMappingOdometry(msg);
  ASSERT_TRUE(out);
  EXPECT_EQ(out->header.frame_id, "map");
  EXPECT_EQ(out->child_frame_id, "base_hull");
  EXPECT_DOUBLE_EQ(out->pose.pose.position.x, 4.0);
  EXPECT_DOUBLE_EQ(out->pose.pose.position.y, 2.0);
  EXPECT_DOUBLE_EQ(out->pose.pose.position.z, 0.42);
  EXPECT_EQ(out->twist, msg.twist);

  msg.header.frame_id = "odom";
  EXPECT_FALSE(usv_localization::buildMappingOdometry(msg));
}

TEST(OdomTfBridge, ValidFixAndRtkGate)
{
  sensor_msgs::msg::NavSatFix fix;
  fix.header.frame_id = "base_link";
  fix.status.status = 2;
  fix.latitude = 31.2;
  fix.longitude = 121.5;
  fix.altitude = 12.3;
  EXPECT_TRUE(usv_localization::validFix(fix));

  fix.header.frame_id = "gnss_link";
  EXPECT_TRUE(usv_localization::validFix(fix));

  fix.status.status = -1;
  EXPECT_FALSE(usv_localization::validFix(fix));
  fix.status.status = 0;
  fix.latitude = 95.0;
  EXPECT_FALSE(usv_localization::validFix(fix));

  EXPECT_TRUE(usv_localization::rtkGateSatisfied(6, 18000, true, true));
  EXPECT_FALSE(usv_localization::rtkGateSatisfied(5, 18000, true, true));
  EXPECT_FALSE(usv_localization::rtkGateSatisfied(6, 0, true, true));
  EXPECT_FALSE(usv_localization::rtkGateSatisfied(6, 36001, true, true));
  EXPECT_TRUE(usv_localization::rtkGateSatisfied(5, 0, false, false));
}

TEST(OdomTfBridge, DecodeEkfStatusReportAndGnssWarnings)
{
  mavros_msgs::msg::Mavlink raw;
  raw.framing_status = mavros_msgs::msg::Mavlink::FRAMING_OK;
  raw.magic = mavros_msgs::msg::Mavlink::MAVLINK_V20;
  raw.msgid = 193U;
  // flags at offset 20..21: attitude(0), vel_h(1), pos_h_rel(3), pos_h_abs(4), gps_glitch(15)
  const uint16_t flags = (1U << 0) | (1U << 1) | (1U << 3) | (1U << 4) | (1U << 15);
  std::array<uint8_t, 26> bytes{};
  bytes[20] = static_cast<uint8_t>(flags & 0xFFU);
  bytes[21] = static_cast<uint8_t>((flags >> 8U) & 0xFFU);
  raw.len = 22U;
  raw.payload64.resize(4U, 0ULL);
  for (size_t i = 0; i < raw.len; ++i) {
    raw.payload64[i / 8U] |= static_cast<uint64_t>(bytes[i]) << ((i % 8U) * 8U);
  }

  const auto est = usv_localization::decodeEkfStatusReport(raw);
  ASSERT_TRUE(est.has_value());
  EXPECT_TRUE(est->attitude_status_flag);
  EXPECT_TRUE(est->velocity_horiz_status_flag);
  EXPECT_FALSE(est->velocity_vert_status_flag);
  EXPECT_TRUE(est->pos_horiz_rel_status_flag);
  EXPECT_TRUE(est->pos_horiz_abs_status_flag);
  EXPECT_FALSE(est->const_pos_mode_status_flag);
  EXPECT_TRUE(est->gps_glitch_status_flag);

  // MAVLink v2 zero-truncated packet (high flag byte 0x00 truncated -> len=21)
  mavros_msgs::msg::Mavlink trunc = raw;
  trunc.payload64.assign(4U, 0ULL);
  trunc.payload64[2] = static_cast<uint64_t>(0x1BU) << 32U;  // offset 20 = 0x1B, offset 21 = 0x00
  trunc.len = 21U;
  const auto est_trunc = usv_localization::decodeEkfStatusReport(trunc);
  ASSERT_TRUE(est_trunc.has_value());
  EXPECT_TRUE(est_trunc->attitude_status_flag);
  EXPECT_TRUE(est_trunc->pos_horiz_abs_status_flag);
  EXPECT_FALSE(est_trunc->gps_glitch_status_flag);

  // Non-193 or bad framing returns nullopt
  raw.msgid = 32U;
  EXPECT_FALSE(usv_localization::decodeEkfStatusReport(raw).has_value());
  raw.msgid = 193U;
  raw.framing_status = mavros_msgs::msg::Mavlink::FRAMING_BAD_CRC;
  EXPECT_FALSE(usv_localization::decodeEkfStatusReport(raw).has_value());

  // GNSS quality warnings
  usv_localization::GnssWarningConfig cfg{6U, 12U};
  auto ok = usv_localization::evaluateGnssQuality(6U, 30U, cfg);
  EXPECT_FALSE(ok.rtk_degraded);
  EXPECT_FALSE(ok.low_satellites);

  auto deg = usv_localization::evaluateGnssQuality(3U, 7U, cfg);
  EXPECT_TRUE(deg.rtk_degraded);
  EXPECT_TRUE(deg.low_satellites);

  auto unk_sats = usv_localization::evaluateGnssQuality(5U, 255U, cfg);
  EXPECT_TRUE(unk_sats.rtk_degraded);
  EXPECT_FALSE(unk_sats.low_satellites);
}
