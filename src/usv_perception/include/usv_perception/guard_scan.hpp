#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "usv_perception/water_filter_math.hpp"

namespace usv_perception
{
// Fixed-capacity history for the real-boat collision monitor only. Keep measured
// hits, never the merged result, so clear frames cannot extend a hit's lifetime.
class GuardScan
{
public:
  struct Pose
  {
    double x, y, yaw;  // odom <- base_stabilized at acquisition time
  };

  GuardScan(std::size_t bins, double seconds)
  : step_(scanStep(bins)), rays_(bins)
  {
    if (bins < 2 || bins > 36000 || !std::isfinite(seconds) || seconds < 0.2 || seconds > 3.0) {
      throw std::invalid_argument("Invalid guard scan geometry or memory duration");
    }
    lifetime_ns_ = std::llround(seconds * 1e9);
    for (auto & frame : frames_) {frame.hits.reserve(bins);}
    for (std::size_t i = 0; i < bins; ++i) {
      const double angle = i * step_ - scan_pi;
      rays_[i] = {std::cos(angle), std::sin(angle)};
    }
  }

  // Reject duplicate / out-of-order acquisition times before publishing either
  // sensor stream. A clock reset starts a new epoch, without pre-reset obstacles.
  bool accept(int64_t stamp, int64_t now)
  {
    if (now < last_stamp_ - 100000000LL) {
      for (auto & frame : frames_) {frame.hits.clear();}
      last_pose_.reset();
      last_stamp_ = 0;
    }
    if (stamp <= last_stamp_) {return false;}
    last_stamp_ = stamp;
    return true;
  }

  // A late odometry sample may complete an earlier scan's TF interval.
  // Only retry missing transforms when the current one is available.
  template<typename Lookup>
  void recoverPoses(Lookup lookup)
  {
    for (auto & frame : frames_) {
      if (!frame.pose && !frame.hits.empty() && last_stamp_ - frame.stamp < lifetime_ns_) {
        frame.pose = lookup(frame.stamp);
      }
    }
  }

  void merge(
    const sensor_msgs::msg::LaserScan & live, const std::optional<Pose> & pose,
    sensor_msgs::msg::LaserScan & guard)
  {
    if (live.ranges.size() != rays_.size()) {
      throw std::invalid_argument("Guard scan bin count changed");
    }
    guard = live;
    // If odom briefly lags, freeze the last projection, keep the live beams and
    // age out history normally. Unlocated hits stay body-relative until TF catches up.
    if (pose) {last_pose_ = pose;}
    for (auto & frame : frames_) {
      if (frame.hits.empty()) {continue;}
      if (last_stamp_ - frame.stamp >= lifetime_ns_) {
        frame.hits.clear();
        continue;
      }
      double dx = 0.0, dy = 0.0, c = 1.0, s = 0.0;
      if (frame.pose && last_pose_) {
        const auto & p = *last_pose_;
        const double tx = frame.pose->x - p.x, ty = frame.pose->y - p.y;
        dx = std::cos(p.yaw) * tx + std::sin(p.yaw) * ty;
        dy = -std::sin(p.yaw) * tx + std::cos(p.yaw) * ty;
        c = std::cos(frame.pose->yaw - p.yaw);
        s = std::sin(frame.pose->yaw - p.yaw);
      }
      for (const auto & hit : frame.hits) {
        const Point3 point{
          static_cast<float>(dx + c * hit.x - s * hit.y),
          static_cast<float>(dy + s * hit.x + c * hit.y), 0.0f};
        const float distance = scanRange(point);
        if (!std::isfinite(distance) || distance > live.range_max) {continue;}
        // A remembered obstacle crossing the scan minimum is still a threat.
        auto & beam = guard.ranges[scanIndex(point, rays_.size(), step_)];
        beam = std::min(beam, std::max(distance, live.range_min));
      }
    }

    auto & frame = frames_[next_];
    frame.stamp = last_stamp_;
    frame.pose = pose;
    frame.hits.clear();
    for (std::size_t i = 0; i < rays_.size(); ++i) {
      const float d = live.ranges[i];
      if (std::isfinite(d) && d >= live.range_min && d <= live.range_max) {
        frame.hits.push_back({d * rays_[i].x, d * rays_[i].y});
      }
    }
    if (!frame.hits.empty()) {next_ = (next_ + 1) % frames_.size();}
  }

private:
  struct XY {double x, y;};
  struct Frame
  {
    int64_t stamp{0};
    std::optional<Pose> pose;
    std::vector<XY> hits;
  };

  double step_;
  std::vector<XY> rays_;
  std::array<Frame, 64> frames_;  // over 3 s at 20 Hz, bounded even on a noisy clock
  std::size_t next_{0};
  int64_t lifetime_ns_, last_stamp_{0};
  std::optional<Pose> last_pose_;
};
}  // namespace usv_perception
