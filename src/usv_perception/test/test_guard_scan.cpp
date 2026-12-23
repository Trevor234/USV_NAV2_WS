#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"
#include "usv_perception/guard_scan.hpp"
#include "usv_perception/virtual_scan.hpp"

using namespace usv_perception;

namespace
{
using Scan = sensor_msgs::msg::LaserScan;
using Pose = GuardScan::Pose;
constexpr int64_t start = 10000000000LL;

Scan emptyScan()
{
  auto scan = makeVirtualScan({}, 360, 0.20f, 30.0f);
  scan.header.frame_id = "base_stabilized";
  scan.header.stamp.sec = 10;
  return scan;
}

int finiteCount(const Scan & scan)
{
  return std::count_if(scan.ranges.begin(), scan.ranges.end(),
    [](float d) {return std::isfinite(d);});
}

TEST(GuardScan, ReprojectsInOdomAndDoesNotRenewOldHits)
{
  GuardScan guard(360, 1.5);
  const auto empty = emptyScan();
  Scan live = empty, result;
  live.ranges[180] = 1.0f;
  live.ranges[270] = 3.0f;
  ASSERT_TRUE(guard.accept(start, start));
  guard.merge(live, Pose{100, -20, 0}, result);
  EXPECT_EQ(live.ranges, result.ranges);

  // Move forward, then turn left 90 degrees. The front target is now to starboard.
  const Pose turned{100.6, -20, scan_pi / 2};
  live = empty;
  live.header.stamp.nanosec = 500000000;
  live.ranges[90] = 8.0f;
  ASSERT_TRUE(guard.accept(start + 500000000, start + 500000000));
  guard.merge(live, turned, result);
  EXPECT_FLOAT_EQ(result.ranges[90], 0.4f);
  EXPECT_FLOAT_EQ(live.ranges[90], 8.0f);
  EXPECT_EQ(result.header, live.header);
  EXPECT_TRUE(std::isinf(result.ranges[180]));
  EXPECT_EQ(finiteCount(result), 2);

  ASSERT_TRUE(guard.accept(start + 1499999999, start + 1499999999));
  guard.merge(empty, turned, result);
  EXPECT_FLOAT_EQ(result.ranges[90], 0.4f);
  ASSERT_TRUE(guard.accept(start + 1500000000, start + 1500000000));
  guard.merge(empty, turned, result);
  EXPECT_EQ(finiteCount(result), 1);
  EXPECT_FLOAT_EQ(result.ranges[90], 8.0f);
  ASSERT_TRUE(guard.accept(start + 2000000000, start + 2000000000));
  guard.merge(empty, turned, result);
  EXPECT_EQ(finiteCount(result), 0);
}

TEST(GuardScan, StationaryBinsKeepNearestWithoutMultiplicationOrInfinityRing)
{
  GuardScan guard(360, 1.5);
  Scan live = emptyScan(), result;
  live.ranges[0] = 0.7f;
  live.ranges[90] = 0.41f;
  for (int i = 0; i < 80; ++i) {
    const int64_t stamp = start + i * 100000000LL;
    ASSERT_TRUE(guard.accept(stamp, stamp));
    guard.merge(live, Pose{5, 2, 0.7}, result);
    EXPECT_EQ(live.ranges, result.ranges);
  }
  live.ranges[90] = 0.37f;
  ASSERT_TRUE(guard.accept(start + 8000000000, start + 8000000000));
  guard.merge(live, Pose{5, 2, 0.7}, result);
  EXPECT_EQ(finiteCount(result), 2);
  EXPECT_FLOAT_EQ(result.ranges[90], 0.37f);
}

TEST(GuardScan, MissingOdomKeepsLiveAndExpiresFrozenHits)
{
  GuardScan guard(360, 1.5);
  Scan live = emptyScan(), result;
  live.ranges[180] = 0.8f;
  ASSERT_TRUE(guard.accept(start, start));
  guard.merge(live, Pose{15, 20, 0}, result);
  ASSERT_TRUE(guard.accept(start + 500000000, start + 500000000));
  guard.merge(emptyScan(), Pose{15.7, 20, 0}, result);
  EXPECT_FLOAT_EQ(result.ranges[180], live.range_min);
  live = emptyScan();
  live.ranges[90] = 0.4f;
  ASSERT_TRUE(guard.accept(start + 600000000, start + 600000000));
  guard.merge(live, std::nullopt, result);
  EXPECT_FLOAT_EQ(result.ranges[180], live.range_min);
  EXPECT_FLOAT_EQ(result.ranges[90], 0.4f);
  ASSERT_TRUE(guard.accept(start + 1600000000, start + 1600000000));
  guard.merge(emptyScan(), std::nullopt, result);
  EXPECT_EQ(live.ranges, result.ranges);
  ASSERT_TRUE(guard.accept(start + 2200000000, start + 2200000000));
  guard.merge(emptyScan(), Pose{23, 22, 0.1}, result);
  EXPECT_EQ(finiteCount(result), 0);
}

TEST(GuardScan, ReprojectsUnlocatedHitsWhenOdometryCatchesUp)
{
  GuardScan guard(360, 1.5);
  Scan live = emptyScan(), result;
  live.ranges[180] = 0.8f;
  ASSERT_TRUE(guard.accept(start, start));
  guard.merge(live, std::nullopt, result);
  ASSERT_TRUE(guard.accept(start + 200000000, start + 200000000));
  guard.recoverPoses([](int64_t ns) {
      EXPECT_EQ(ns, start);
      return Pose{10, 11, 0};
    });
  guard.merge(emptyScan(), Pose{10.2, 11, scan_pi / 2}, result);
  EXPECT_FLOAT_EQ(result.ranges[90], 0.6f);
  EXPECT_EQ(finiteCount(result), 1);
}

TEST(GuardScan, RejectsDuplicateAndLatePacketsAndResetsOnClockRewind)
{
  EXPECT_THROW(GuardScan(360, NAN), std::invalid_argument);
  EXPECT_THROW(GuardScan(360, -1), std::invalid_argument);
  EXPECT_THROW(GuardScan(360, 3.1), std::invalid_argument);
  GuardScan guard(360, 1.5);
  Scan live = emptyScan(), result;
  live.ranges[90] = 0.4f;
  ASSERT_TRUE(guard.accept(start, start));
  guard.merge(live, std::nullopt, result);
  EXPECT_FALSE(guard.accept(start, start + 50000000));
  EXPECT_FALSE(guard.accept(start - 10000000, start + 50000000));
  ASSERT_TRUE(guard.accept(start - 5000000000, start - 5000000000));
  guard.merge(emptyScan(), std::nullopt, result);
  EXPECT_EQ(finiteCount(result), 0);
}
}  // namespace
