// Copyright 2026 jkjkzhang
// SPDX-License-Identifier: Apache-2.0

// The map has one owner, separate from both Nav2 obstacle maps. Point-LIO
// supplies a registered scan in lio_init and an end pose at the L1 IMU.
// If that scan is not trusted, project the SAME raw scan with FCU XYZ and
// orientation. Never insert both, and never feed a fallback into the LIO tree.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
using Odom = nav_msgs::msg::Odometry;
using Health = diagnostic_msgs::msg::DiagnosticArray;
using Pose = geometry_msgs::msg::PoseStamped;
using Path = nav_msgs::msg::Path;
using Trigger = std_srvs::srv::Trigger;
using Transform = tf2::Transform;
using Vec = tf2::Vector3;
using XYZ = std::array<float, 3>;
using Stamp = int64_t;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

Stamp stamp(const std_msgs::msg::Header & header)
{
  return static_cast<Stamp>(header.stamp.sec) * 1000000000 + header.stamp.nanosec;
}

bool finite(const Vec & v)
{
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

std::optional<Transform> pose_of(const Odom & odom)
{
  const auto & p = odom.pose.pose;
  tf2::Quaternion q;
  tf2::fromMsg(p.orientation, q);
  Vec xyz(p.position.x, p.position.y, p.position.z);
  if (!finite(xyz) || !(std::abs(q.length2() - 1.) <= 0.01)) {
    return {};
  }
  return Transform(q.normalized(), xyz);
}

double rotation_deg(const Transform & a, const Transform & b)
{
  return a.getRotation().angleShortestPath(b.getRotation()) * 180.0 / M_PI;
}

Transform interpolate(const Transform & a, const Transform & b, double weight)
{
  return Transform(
    a.getRotation().slerp(b.getRotation(), weight), a.getOrigin().lerp(b.getOrigin(), weight));
}

struct Geometry
{
  std::array<int, 4> fields{-1, -1, -1, -1};

  explicit Geometry(const Cloud & cloud)
  {
    if (!cloud.width || !cloud.height || cloud.is_bigendian ||
      static_cast<size_t>(cloud.width) * cloud.point_step > cloud.row_step ||
      static_cast<size_t>(cloud.height) * cloud.row_step > cloud.data.size())
    {
      throw std::runtime_error("invalid_cloud_layout");
    }
    const std::array<std::string, 4> names{"x", "y", "z", "time"};
    for (const auto & f : cloud.fields) {
      const auto it = std::find(names.begin(), names.end(), f.name);
      if (it == names.end()) {continue;}
      auto & slot = fields[it - names.begin()];
      if (slot >= 0 || f.datatype != Field::FLOAT32 || f.count != 1 ||
        static_cast<size_t>(f.offset) + sizeof(float) > cloud.point_step ||
        f.offset > static_cast<uint32_t>(std::numeric_limits<int>::max()))
      {
        throw std::runtime_error("invalid_cloud_field");
      }
      for (const int offset : fields) {
        if (offset >= 0 && std::abs(offset - static_cast<int>(f.offset)) < 4) {
          throw std::runtime_error("overlapping_cloud_fields");
        }
      }
      slot = static_cast<int>(f.offset);
    }
    if (fields[0] < 0 || fields[1] < 0 || fields[2] < 0) {
      throw std::runtime_error("missing_xyz");
    }
  }

  float read(const uint8_t * p, size_t n) const
  {
    float value;
    std::memcpy(&value, p + fields[n], sizeof(float));
    return value;
  }

  template<class Fn>
  void visit(const Cloud & cloud, Fn function) const
  {
    for (size_t row = 0; row < cloud.height; ++row) {
      const auto * data = cloud.data.data() + row * cloud.row_step;
      for (size_t col = 0; col < cloud.width; ++col) {
        const auto * p = data + col * cloud.point_step;
        const double dt = fields[3] >= 0 ? read(p, 3) : 0.;
        if (!std::isfinite(dt) || std::abs(dt) > 0.25) {
          throw std::runtime_error("invalid_point_time");
        }
        Vec point(read(p, 0), read(p, 1), read(p, 2));
        if (finite(point)) {
          function(point, static_cast<Stamp>(std::llround(dt * 1e9)));
        }
      }
    }
  }
};

struct Scan
{
  Cloud::ConstSharedPtr cloud;
  Geometry layout;
  Clock::time_point received = Clock::now();
  Stamp first;
  Stamp last;

  explicit Scan(const Cloud::ConstSharedPtr & msg)
  : cloud(msg), layout(*msg), first(stamp(msg->header)),
    last(std::numeric_limits<Stamp>::min())
  {
    // Match the L1 preprocess blind radius and end-time convention.
    layout.visit(*msg, [this](const Vec & p, Stamp dt) {
        if (p.length2() > 0.25) {
          auto t = stamp(cloud->header) + dt;
          first = std::min(first, t);
          last = std::max(last, t);
        }
      });
    if (last <= 0) {throw std::runtime_error("no_valid_returns");}
    first = std::min(first, last);
  }
};

struct VoxelHash
{
  size_t operator()(const std::array<int, 3> & key) const
  {
    return (static_cast<size_t>(key[0]) * 73856093U) ^
           (static_cast<size_t>(key[1]) * 19349663U) ^
           (static_cast<size_t>(key[2]) * 83492791U);
  }
};

Cloud output_cloud(const std::vector<XYZ> & points, const std_msgs::msg::Header & header)
{
  Cloud cloud;
  cloud.header = header;
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.width = points.size();
  for (uint32_t i = 0; i < 3; ++i) {
    Field f;
    f.name = std::string(1, "xyz"[i]);
    f.offset = i * sizeof(float);
    f.datatype = Field::FLOAT32;
    f.count = 1;
    cloud.fields.push_back(f);
  }
  cloud.point_step = sizeof(XYZ);
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.data.resize(cloud.row_step);
  if (!points.empty()) {
    std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
  }
  return cloud;
}

template<class T>
void trim(std::map<Stamp, T> & history, Stamp since)
{
  history.erase(history.begin(), history.lower_bound(since));
}

template<class T>
auto nearest(const std::map<Stamp, T> & samples, Stamp time, Stamp tolerance)
{
  auto it = samples.lower_bound(time - tolerance);
  if (it == samples.end() || it->first > time + tolerance) {return samples.end();}
  while (std::next(it) != samples.end() &&
    std::abs(std::next(it)->first - time) < std::abs(it->first - time))
  {
    ++it;
  }
  return it;
}

class BoatMapper : public rclcpp::Node
{
public:
  BoatMapper()
  : Node("boat_mapper"), buffer_(get_clock()), listener_(buffer_)
  {
    raw_cloud_topic_ = declare_parameter("raw_cloud_topic", "/lidar/points");
    lidar_ = declare_parameter("lidar_frame", "lidar_link");
    imu_ = declare_parameter("imu_frame", "lidar_imu_link");
    world_frame_ = declare_parameter("world_frame", "map");
    fcu_child_frame_ = declare_parameter("fcu_child_frame", "base_hull");
    join_wait_ = declare_parameter("join_wait_s", 0.25);
    gap_ = declare_parameter("pose_gap_s", 0.25);
    max_step_ = declare_parameter("max_fcu_step_m", 2.);
    max_turn_ = declare_parameter("max_fcu_turn_deg", 45.);
    distance_limit_ = declare_parameter("max_lio_error_m", 0.8);
    angle_limit_ = declare_parameter("max_lio_error_deg", 5.);
    recover_frames_ = declare_parameter("rejoin_frames", 3);
    voxel_ = declare_parameter("voxel_size_m", 0.15);
    int cap = declare_parameter("max_voxels", 400000);
    int path_cap = declare_parameter("max_path_poses", 12000);
    directory_ = declare_parameter("save_directory", "~/.ros/usv_maps");
    if (directory_.rfind("~/", 0) == 0 && std::getenv("HOME")) {
      directory_ = std::string(std::getenv("HOME")) + directory_.substr(1);
    }
    for (double x : {join_wait_, gap_, max_step_, max_turn_, distance_limit_, angle_limit_,
        voxel_})
    {
      if (!std::isfinite(x) || x <= 0.) {throw std::invalid_argument("invalid mapping limits");}
    }
    if (recover_frames_ < 1 || join_wait_ > 0.75 || gap_ > 0.5 || voxel_ < 0.01 || cap <= 0 ||
      path_cap <= 0)
    {
      throw std::invalid_argument("invalid mapping time or size limits");
    }
    max_voxels_ = cap;
    max_poses_ = path_cap;

    auto sensor = rclcpp::SensorDataQoS().keep_last(12);
    auto latched = rclcpp::QoS(1).transient_local();
    fcu_sub_ = create_subscription<Odom>(
      "/odometry/fcu_3d", rclcpp::SensorDataQoS().keep_last(60),
      [this](Odom::ConstSharedPtr m) {fcu(*m);});
    lio_sub_ = create_subscription<Odom>(
      "/aft_mapped_to_init", sensor, [this](Odom::ConstSharedPtr m) {
        auto pose = pose_of(*m);
        if (m->header.frame_id == "lio_init" && m->child_frame_id == "base_link_lio" &&
        pose && recent(stamp(m->header)))
        {
          lio_.insert_or_assign(stamp(m->header), *pose);
        }
      });
    world_sub_ = create_subscription<Cloud>(
      "/cloud_registered", sensor, [this](Cloud::ConstSharedPtr m) {
        if (m->header.frame_id == "lio_init" && recent(stamp(m->header))) {
          registered_[stamp(m->header)] = m;
        }
      });
    quality_sub_ = create_subscription<Health>(
      "/point_lio/tracking_status", rclcpp::QoS(12).transient_local(),
      [this](Health::ConstSharedPtr m) {quality(*m);});
    raw_sub_ = create_subscription<Cloud>(
      raw_cloud_topic_, sensor, [this](Cloud::ConstSharedPtr m) {
        const auto t = stamp(m->header);
        if (m->header.frame_id != lidar_ || !recent(t) || t <= previous_input_) {return;}
        previous_input_ = t;
        try {
          Scan scan(m);
          if (scan.last <= last_output_ ||
          (!pending_.empty() && scan.last <= pending_.back().last)) {return;}
          if (pending_.size() >= 20) {pending_.pop_front();}
          pending_.push_back(std::move(scan));
        } catch (const std::exception & e) {
          set_state("PAUSED", e.what());
        }
      });

    pose_pub_ = create_publisher<Pose>("/usv/mapping/pose", 5);
    scan_pub_ = create_publisher<Cloud>("/usv/mapping/cloud", 2);
    map_pub_ = create_publisher<Cloud>("/usv/mapping/map", latched);
    path_pub_ = create_publisher<Path>("/usv/mapping/path", latched);
    status_pub_ = create_publisher<std_msgs::msg::String>("/usv/mapping/status", latched);
    save_ = create_service<Trigger>(
      "/usv/mapping/save", [this](
        Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        save(*response);
      });
    timer_ = create_wall_timer(10ms, [this]() {process();});
    report_ = create_wall_timer(1s, [this]() {snapshot();});
  }

private:
  bool recent(Stamp t) const
  {
    auto age = now().nanoseconds() - t;
    return t > 0 && age >= -100000000 && age <= 1000000000;
  }

  void fcu(const Odom & msg)
  {
    auto t = stamp(msg.header);
    if (msg.header.frame_id != world_frame_ || msg.child_frame_id != fcu_child_frame_ ||
      !recent(t) ||
      (!fcu_.empty() && t <= fcu_.rbegin()->first)) {return;}
    auto pose = pose_of(msg);
    if (!pose) {return;}
    if (!fcu_.empty()) {
      auto & prev = *fcu_.rbegin();
      const auto dt = (t - prev.first) * 1e-9;
      // Guard local-origin or heading resets. A pause must not repaint old
      // landmarks at the new origin. Keep the old map available for export.
      if (pose->getOrigin().distance(prev.second.getOrigin()) > max_step_ + 2.0 * dt ||
        rotation_deg(*pose, prev.second) > max_turn_ + 60.0 * dt)
      {
        reset_ = true;
      }
    }
    fcu_.insert_or_assign(t, *pose);
    trim(fcu_, t - 2000000000);
  }

  std::optional<Transform> at(Stamp t) const
  {
    auto next = fcu_.lower_bound(t);
    if (next == fcu_.end()) {return {};}
    if (next->first == t) {return next->second;}
    if (next == fcu_.begin()) {return {};}
    auto prev = std::prev(next);
    auto span = next->first - prev->first;
    if (span * 1e-9 > gap_) {return {};}
    return interpolate(prev->second, next->second, static_cast<double>(t - prev->first) / span);
  }

  void quality(const Health & msg)
  {
    if (!recent(stamp(msg.header)) || msg.status.size() != 1) {return;}
    const auto & status = msg.status.front();
    if (status.name != "point_lio/tracking") {return;}
    std::map<std::string, std::string> values;
    for (const auto & kv : status.values) {values[kv.key] = kv.value;}
    const auto state = values["state"];
    const bool good = state == "TRACKING" && status.level == 0 &&
      values["pose_valid"] == "true" && values["map_update_allowed"] == "true";
    // The heartbeat time is the publication time. Only the assessment field
    // identifies the scan that was actually tested by the estimator.
    try {
      const double assessment = std::stod(values.at("last_assessment_stamp"));
      if (!std::isfinite(assessment) || assessment <= 0. || assessment > 9.0e9) {return;}
      auto t = static_cast<Stamp>(std::llround(assessment * 1e9));
      if (recent(t)) {assessed_[t] = good;}
    } catch (const std::exception &) {
      return;
    }
  }

  bool load_mount()
  {
    if (mounted_) {return true;}
    try {
      tf2::fromMsg(buffer_.lookupTransform(
          "base_hull", lidar_, tf2::TimePointZero).transform, hull_from_lidar_);
      tf2::fromMsg(buffer_.lookupTransform(
          "base_hull", imu_, tf2::TimePointZero).transform, hull_from_imu_);
      mounted_ = true;
    } catch (const tf2::TransformException &) {
      return false;
    }
    return true;
  }

  bool project_fcu(const Scan & scan, std::vector<XYZ> & points)
  {
    // Validate the complete interval before committing any point. No latest
    // pose substitution, even if only the last few milliseconds are missing.
    const auto start = stamp(scan.cloud->header);
    const auto span = scan.last - scan.first;
    const size_t intervals = static_cast<size_t>((span + 4999999) / 5000000);
    std::vector<Transform> transforms;
    for (size_t i = 0; i <= intervals; ++i) {
      auto pose = at(scan.first + (intervals ? span * i / intervals : 0));
      if (!pose) {return false;}
      transforms.push_back(*pose * hull_from_lidar_);
    }
    scan.layout.visit(*scan.cloud, [&](const Vec & point, Stamp dt) {
        if (point.length2() <= 0.25) {return;}
        if (!intervals) {
          append(points, transforms.front() * point);
          return;
        }
        const double sample = static_cast<double>(start + dt - scan.first) * intervals / span;
        const size_t index = std::min(static_cast<size_t>(sample), intervals - 1);
        append(points, (transforms[index] * point).lerp(
            transforms[index + 1] * point, sample - index));
      });
    return !points.empty();
  }

  static void append(std::vector<XYZ> & points, const Vec & p)
  {
    if (finite(p) && p.length2() < 1.0e12) {
      points.push_back(
        {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())});
    }
  }

  bool agrees(const Transform & pose, const Transform & reference) const
  {
    return pose.getOrigin().distance(reference.getOrigin()) <= distance_limit_ &&
           rotation_deg(pose, reference) <= angle_limit_;
  }

  bool process_scan(const Scan & scan)
  {
    if (reset_) {
      set_state("PAUSED", "fcu_pose_jump_restart_mapping");
      return true;
    }
    if (!recent(scan.last)) {
      set_state("PAUSED", "invalid_scan_stamp");
      return true;
    }
    const bool expired = Clock::now() - scan.received >= std::chrono::duration<double>(join_wait_);
    if (!load_mount()) {
      if (expired) {set_state("PAUSED", "missing_mount_tf");}
      return expired;
    }
    auto reference = at(scan.last);
    const auto lio = nearest(lio_, scan.last, 2000000);
    auto quality = nearest(assessed_, scan.last, 2000000);
    const bool paired = lio != lio_.end() && registered_.count(lio->first) &&
      quality != assessed_.end() && std::abs(quality->first - lio->first) <= 5000;
    const bool rejected = quality != assessed_.end() && !quality->second;
    if (!expired && (!reference || (!paired && !rejected))) {return false;}

    std::vector<XYZ> points;
    Transform pose;
    std::string reason = rejected ? "lio_quality" : "lio_unavailable";
    // In a healthy segment keep a fixed spatial alignment. Re-estimating
    // this every scan would silently turn the entire path into FCU odometry.
    if (paired && !rejected) {
      const auto t = lio->first;
      const auto local_hull = lio->second * hull_from_imu_.inverse();
      const auto matched = at(t);
      if (t - last_output_ > 500000000) {
        alignment_.reset();
        candidate_.reset();
      }
      // Only the first pair may establish the initial map in one scan.
      // After a fallback verify several motions against ONE trial alignment.
      // Using an independent alignment each time would give zero residual.
      if (matched && !alignment_) {
        if (!candidate_ || !agrees(*candidate_ * local_hull, *matched)) {
          candidate_ = *matched * local_hull.inverse();
          confirmations_ = 0;
        }
        ++confirmations_;
        if (!last_output_ || confirmations_ >= recover_frames_) {
          alignment_ = *matched * local_hull.inverse();
          candidate_.reset();
          reason = "aligned";
        } else {
          reason = "lio_rejoining";
        }
      } else if (!matched) {
        candidate_.reset();
      }
      if (alignment_ && (matched || t - last_verified_ <= 1000000000)) {
        pose = *alignment_ * local_hull;
        if (matched && !agrees(pose, *matched)) {
          reason = "lio_fcu_disagreement";
        } else {
          const auto & cloud = *registered_.at(t);
          try {
            Geometry(cloud).visit(cloud, [&](const Vec & p, Stamp) {
                append(points, *alignment_ * p);
              });
          } catch (const std::runtime_error &) {
            points.clear();
          }
          if (!points.empty() && t > last_output_) {
            if (matched) {last_verified_ = t;}
            if (reason != "aligned") {
              reason = matched ? "tracking" : "brief_fcu_gap";
            }
            publish(t, pose, points, "POINT_LIO", reason);
            return true;
          }
          reason = "invalid_registered_scan";
        }
      }
    } else {
      candidate_.reset();
    }

    points.clear();
    if (!reference || !project_fcu(scan, points)) {
      // We already waited for the end pose above. FCU samples arrive in
      // increasing order, so a missing earlier sample cannot be filled in.
      // Retrying here would count one scan as multiple rejoin confirmations.
      set_state("PAUSED", "no_synchronized_pose");
      alignment_.reset();
      candidate_.reset();
      return true;
    }
    alignment_.reset();
    publish(scan.last, *reference, points, "FCU", reason);
    return true;
  }

  void process()
  {
    const Stamp since = now().nanoseconds() - 1500000000;
    trim(lio_, since);
    trim(registered_, since);
    trim(assessed_, since);
    while (!pending_.empty() && process_scan(pending_.front())) {
      auto limit = pending_.front().last + 2000001;
      trim(lio_, limit);
      trim(registered_, limit);
      trim(assessed_, limit);
      pending_.pop_front();
    }
  }

  void publish(
    Stamp time, const Transform & hull, const std::vector<XYZ> & points,
    const std::string & mode, const std::string & reason)
  {
    Pose pose;
    pose.header.frame_id = world_frame_;
    pose.header.stamp = rclcpp::Time(time);
    pose.pose.position.x = hull.getOrigin().x();
    pose.pose.position.y = hull.getOrigin().y();
    pose.pose.position.z = hull.getOrigin().z();
    pose.pose.orientation = tf2::toMsg(hull.getRotation());
    pose_pub_->publish(pose);
    scan_pub_->publish(output_cloud(points, pose.header));
    for (const auto & point : points) {
      if (map_.size() >= max_voxels_) {break;}
      std::array<int, 3> key;
      for (size_t i = 0; i < 3; ++i) {
        key[i] = static_cast<int>(std::floor(point[i] / voxel_));
      }
      map_.emplace(key, point);
    }
    // Decimate only the long visualization path. The pose topic preserves
    // one sample per published cloud, with exactly the same timestamp.
    if (path_.empty() || time - stamp(path_.back().header) >= 200000000 || mode != source_) {
      path_.push_back(pose);
      if (path_.size() > max_poses_) {path_.pop_front();}
    }
    latest_ = pose;
    dirty_ = true;
    last_output_ = time;
    if (mode == "POINT_LIO") {++lio_count_;} else {++fcu_count_;}
    set_state(mode, reason);
  }

  void set_state(const std::string & mode, const std::string & reason)
  {
    if (source_ != mode || reason_ != reason) {
      source_ = mode;
      reason_ = reason;
      status();
    }
  }

  void status()
  {
    std::ostringstream stream;
    stream << "{\"source\":\"" << source_ << "\",\"reason\":\"" << reason_
           << "\",\"stamp_ns\":" << last_output_ << ",\"lio_scans\":" << lio_count_
           << ",\"fcu_scans\":" << fcu_count_ << ",\"voxels\":" << map_.size()
           << ",\"map_full\":" << (map_.size() >= max_voxels_ ? "true" : "false") << "}";
    std_msgs::msg::String msg;
    msg.data = stream.str();
    status_pub_->publish(msg);
  }

  void snapshot()
  {
    if (reset_) {
      set_state("PAUSED", "fcu_pose_jump_restart_mapping");
    } else if (previous_input_ && !recent(previous_input_)) {
      set_state("PAUSED", "no_recent_scan");
    }
    status();
    if (!dirty_) {return;}
    std::vector<XYZ> points;
    points.reserve(map_.size());
    for (const auto & item : map_) {points.push_back(item.second);}
    map_pub_->publish(output_cloud(points, latest_.header));
    Path msg;
    msg.header = latest_.header;
    msg.poses.assign(path_.begin(), path_.end());
    if (stamp(msg.poses.back().header) != last_output_) {msg.poses.push_back(latest_);}
    path_pub_->publish(msg);
    dirty_ = false;
  }

  void save(Trigger::Response & response) const
  {
    namespace fs = std::filesystem;
    if (map_.empty()) {
      response.message = "No valid map points";
      return;
    }
    try {
      fs::create_directories(directory_);
      const auto base = fs::path(directory_) / (world_frame_ + "_" + std::to_string(last_output_));
      auto file = base;
      file += ".pcd";
      if (fs::exists(file)) {
        response.message = "Snapshot already exists: " + file.string();
        return;
      }
      std::ofstream out;
      out.exceptions(std::ios::failbit | std::ios::badbit);
      out.open(file, std::ios::binary);
      out << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH "
          << map_.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
          << map_.size() << "\nDATA binary\n";
      for (const auto & item : map_) {
        out.write(reinterpret_cast<const char *>(item.second.data()), sizeof(XYZ));
      }
      out.close();
      response.success = true;
      response.message = file.string();
    } catch (const std::exception & e) {
      response.message = e.what();
    }
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::string raw_cloud_topic_, lidar_, imu_, world_frame_, fcu_child_frame_;
  std::string directory_, source_{"PAUSED"}, reason_{"waiting_for_scan"};
  double join_wait_, gap_, max_step_, max_turn_, distance_limit_, angle_limit_, voxel_;
  size_t max_voxels_, max_poses_, lio_count_{0}, fcu_count_{0};
  int recover_frames_, confirmations_{0};
  Stamp previous_input_{0}, last_output_{0}, last_verified_{0};
  bool reset_{false}, mounted_{false}, dirty_{false};
  Transform hull_from_lidar_, hull_from_imu_;
  std::optional<Transform> alignment_, candidate_;
  std::deque<Scan> pending_;
  std::map<Stamp, Transform> lio_, fcu_;
  std::map<Stamp, Cloud::ConstSharedPtr> registered_;
  std::map<Stamp, bool> assessed_;
  std::unordered_map<std::array<int, 3>, XYZ, VoxelHash> map_;
  Pose latest_;
  std::deque<Pose> path_;
  rclcpp::Subscription<Cloud>::SharedPtr raw_sub_, world_sub_;
  rclcpp::Subscription<Odom>::SharedPtr fcu_sub_, lio_sub_;
  rclcpp::Subscription<Health>::SharedPtr quality_sub_;
  rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr scan_pub_, map_pub_;
  rclcpp::Publisher<Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<Trigger>::SharedPtr save_;
  rclcpp::TimerBase::SharedPtr timer_, report_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BoatMapper>());
  rclcpp::shutdown();
  return 0;
}
