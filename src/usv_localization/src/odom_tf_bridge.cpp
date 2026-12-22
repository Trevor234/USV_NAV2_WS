#include "usv_localization/odom_tf_bridge.hpp"

#include <algorithm>
#include <cmath>

#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace usv_localization
{
namespace
{
template<typename Vector>
bool finiteVector(const Vector & v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

template<typename Covariance>
bool finiteCovariance(const Covariance & covariance)
{
  return std::all_of(covariance.begin(), covariance.end(), [](double n) {return std::isfinite(n);});
}

std::optional<tf2::Quaternion> normalized(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-6) {
    return std::nullopt;
  }
  return tf2::Quaternion(q.x / norm, q.y / norm, q.z / norm, q.w / norm);
}

std::array<double, 3> rpy(const tf2::Quaternion & q)
{
  std::array<double, 3> angles{};
  tf2::Matrix3x3(q).getRPY(angles[0], angles[1], angles[2]);
  return angles;
}
}  // namespace

bool validImu(const sensor_msgs::msg::Imu & imu)
{
  return finiteVector(imu.orientation) && std::isfinite(imu.orientation.w) &&
         (imu.orientation_covariance[0] == -1.0 || normalized(imu.orientation)) &&
         finiteVector(imu.angular_velocity) && finiteVector(imu.linear_acceleration) &&
         finiteCovariance(imu.orientation_covariance) &&
         finiteCovariance(imu.angular_velocity_covariance) &&
         finiteCovariance(imu.linear_acceleration_covariance);
}

std::optional<OdomUpdate> convertOdometry(
  const nav_msgs::msg::Odometry & input, const geometry_msgs::msg::Transform & map_from_odom,
  const sensor_msgs::msg::Imu * imu)
{
  const auto & pose = input.pose.pose;
  const auto & twist = input.twist.twist;
  const auto q = normalized(pose.orientation);
  const auto map_rotation = normalized(map_from_odom.rotation);
  if (input.header.frame_id != "map" || input.child_frame_id != "base_link" ||
    !q || !map_rotation || !finiteVector(map_from_odom.translation) ||
    !finiteVector(pose.position) || !finiteVector(twist.linear) ||
    !finiteVector(twist.angular) || !finiteCovariance(input.pose.covariance) ||
    !finiteCovariance(input.twist.covariance))
  {
    return std::nullopt;
  }

  auto attitude = *q;
  OdomUpdate out;
  out.odometry = input;
  out.odometry.header.frame_id = "odom";
  if (imu && validImu(*imu)) {
    if (imu->orientation_covariance[0] != -1.0) {
      const auto imu_angles = rpy(*normalized(imu->orientation));
      attitude.setRPY(imu_angles[0], imu_angles[1], rpy(*q)[2]);
    }
    if (imu->angular_velocity_covariance[0] != -1.0) {
      out.odometry.twist.twist.angular = imu->angular_velocity;
      for (size_t i = 0; i < 3; ++i) {
        for (size_t j = 0; j < 3; ++j) {
          auto & covariance = out.odometry.twist.covariance;
          covariance[(i + 3) * 6 + j + 3] = imu->angular_velocity_covariance[i * 3 + j];
          covariance[(i + 3) * 6 + j] = 0.0;
          covariance[j * 6 + i + 3] = 0.0;
        }
      }
    }
  }
  const auto & t = map_from_odom.translation;
  const auto rotation = map_rotation->inverse();
  const auto p = tf2::quatRotate(
    rotation, tf2::Vector3(pose.position.x - t.x, pose.position.y - t.y, pose.position.z - t.z));
  auto odom_attitude = rotation * attitude;
  odom_attitude.normalize();
  out.odometry.pose.pose.position.x = p.x();
  out.odometry.pose.pose.position.y = p.y();
  out.odometry.pose.pose.position.z = p.z();
  out.odometry.pose.pose.orientation = tf2::toMsg(odom_attitude);

  // Pose covariance is expressed in the pose frame. Rotate all four 3x3 blocks.
  const tf2::Matrix3x3 basis(rotation);
  for (size_t i = 0; i < 6; ++i) {
    for (size_t j = 0; j < 6; ++j) {
      double value = 0.0;
      for (size_t k = 0; k < 3; ++k) {
        for (size_t l = 0; l < 3; ++l) {
          value += basis[i % 3][k] *
            input.pose.covariance[(i / 3 * 3 + k) * 6 + j / 3 * 3 + l] * basis[j % 3][l];
        }
      }
      out.odometry.pose.covariance[i * 6 + j] = value;
    }
  }

  out.base.header = out.odometry.header;
  out.base.child_frame_id = "base_link";
  out.base.transform.translation = tf2::toMsg(p);
  out.base.transform.rotation = out.odometry.pose.pose.orientation;
  out.rpy = rpy(attitude);
  tf2::Quaternion level;
  level.setRPY(0.0, 0.0, out.rpy[2]);
  out.stabilized.header = input.header;
  out.stabilized.header.frame_id = "base_link";
  out.stabilized.child_frame_id = "base_stabilized";
  tf2::convert(attitude.inverse() * level, out.stabilized.transform.rotation);
  if (!finiteVector(out.odometry.pose.pose.position) ||
    !finiteCovariance(out.odometry.pose.covariance))
  {
    return std::nullopt;
  }
  return out;
}

std::optional<geometry_msgs::msg::TransformStamped> stabilizedTransformFromImu(
  const sensor_msgs::msg::Imu & imu)
{
  if (!validImu(imu) || imu.orientation_covariance[0] == -1.0) {
    return std::nullopt;
  }
  const auto q = normalized(imu.orientation);
  if (!q) {
    return std::nullopt;
  }
  const auto angles = rpy(*q);
  tf2::Quaternion level;
  level.setRPY(0.0, 0.0, angles[2]);
  geometry_msgs::msg::TransformStamped stabilized;
  stabilized.header.stamp = imu.header.stamp;
  stabilized.header.frame_id = "base_link";
  stabilized.child_frame_id = "base_stabilized";
  tf2::convert(q->inverse() * level, stabilized.transform.rotation);
  return stabilized;
}

std::optional<nav_msgs::msg::Odometry> buildMappingOdometry(
  const nav_msgs::msg::Odometry & input, const std::string & frame_id,
  const std::string & child_frame_id)
{
  const auto & pose = input.pose.pose;
  const auto & twist = input.twist.twist;
  const auto q = normalized(pose.orientation);
  if (input.header.frame_id != "map" || input.child_frame_id != "base_link" ||
    frame_id.empty() || child_frame_id.empty() || !q ||
    !finiteVector(pose.position) || !finiteVector(twist.linear) ||
    !finiteVector(twist.angular) || !finiteCovariance(input.pose.covariance) ||
    !finiteCovariance(input.twist.covariance))
  {
    return std::nullopt;
  }
  nav_msgs::msg::Odometry out = input;
  out.header.frame_id = frame_id;
  out.child_frame_id = child_frame_id;
  out.pose.pose.orientation = tf2::toMsg(*q);
  return out;
}

bool validFix(const sensor_msgs::msg::NavSatFix & fix)
{
  return (fix.header.frame_id == "base_link" || fix.header.frame_id == "gnss_link") &&
         fix.status.status >= 0 &&
         std::isfinite(fix.latitude) && fix.latitude >= -90.0 && fix.latitude <= 90.0 &&
         std::isfinite(fix.longitude) && fix.longitude >= -180.0 && fix.longitude <= 180.0 &&
         std::isfinite(fix.altitude) &&
         finiteCovariance(fix.position_covariance);
}

bool rtkGateSatisfied(
  uint8_t fix_type, uint16_t yaw_cdeg, bool require_rtk_fixed, bool require_dual_antenna_yaw)
{
  if (require_rtk_fixed && fix_type != 6U) {
    return false;
  }
  if (require_dual_antenna_yaw && (yaw_cdeg == 0U || yaw_cdeg > 36000U)) {
    return false;
  }
  return true;
}

std::optional<mavros_msgs::msg::EstimatorStatus> decodeEkfStatusReport(
  const mavros_msgs::msg::Mavlink & msg)
{
  constexpr uint32_t kMsgIdEkfStatusReport = 193U;
  constexpr size_t kMinV1Len = 22U;
  constexpr size_t kMaxLen = 26U;
  if (msg.framing_status != mavros_msgs::msg::Mavlink::FRAMING_OK ||
    msg.msgid != kMsgIdEkfStatusReport ||
    msg.len > kMaxLen ||
    msg.payload64.size() * 8U < msg.len)
  {
    return std::nullopt;
  }
  if (msg.magic == mavros_msgs::msg::Mavlink::MAVLINK_V10 && msg.len < kMinV1Len) {
    return std::nullopt;
  }

  // Unpack little-endian bytes with MAVLink v2 zero-extension up to 26 bytes.
  std::array<uint8_t, kMaxLen> payload{};
  for (size_t i = 0; i < msg.len; ++i) {
    const uint64_t word = msg.payload64[i / 8U];
    payload[i] = static_cast<uint8_t>((word >> ((i % 8U) * 8U)) & 0xFFU);
  }
  const uint16_t flags = static_cast<uint16_t>(
    static_cast<uint16_t>(payload[20]) | (static_cast<uint16_t>(payload[21]) << 8U));

  mavros_msgs::msg::EstimatorStatus out;
  out.header = msg.header;
  out.attitude_status_flag = (flags & (1U << 0)) != 0U;
  out.velocity_horiz_status_flag = (flags & (1U << 1)) != 0U;
  out.velocity_vert_status_flag = (flags & (1U << 2)) != 0U;
  out.pos_horiz_rel_status_flag = (flags & (1U << 3)) != 0U;
  out.pos_horiz_abs_status_flag = (flags & (1U << 4)) != 0U;
  out.pos_vert_abs_status_flag = (flags & (1U << 5)) != 0U;
  out.pos_vert_agl_status_flag = (flags & (1U << 6)) != 0U;
  out.const_pos_mode_status_flag = (flags & (1U << 7)) != 0U;
  out.pred_pos_horiz_rel_status_flag = (flags & (1U << 8)) != 0U;
  out.pred_pos_horiz_abs_status_flag = (flags & (1U << 9)) != 0U;
  out.gps_glitch_status_flag = (flags & (1U << 15)) != 0U;
  out.accel_error_status_flag = false;
  return out;
}

GnssWarningFlags evaluateGnssQuality(
  uint8_t fix_type, uint8_t satellites_visible, const GnssWarningConfig & config)
{
  GnssWarningFlags flags;
  flags.rtk_degraded = fix_type < config.min_fix_type;
  flags.low_satellites = satellites_visible != 255U && satellites_visible < config.min_satellites;
  return flags;
}
}  // namespace usv_localization
