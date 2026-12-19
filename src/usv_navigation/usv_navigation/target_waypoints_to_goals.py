#!/usr/bin/env python3
"""Convert a sequence of WGS84 waypoints into a metric ``PoseArray``.

This is the multi-waypoint analogue of ``target_to_goal``: it reads an ordered
list of lat/lon/alt points (``geographic_msgs/GeoPath``), validates the whole
route as one unit, transforms each point to the ``camera_init`` frame, and
publishes a single ``geometry_msgs/PoseArray`` on ``/goal_poses``.
``geodetic_goal_planner`` retains the whole list and selects nearby goals for
Nav2's ``ComputePathThroughPoses`` when rolling-horizon planning is enabled.

Validation is deliberately strict: a single invalid waypoint rejects the whole
route.  On a real boat, silently dropping a waypoint and planning the remaining
subset would let the operator believe N points were planned while the hull only
visits a fraction of them.
"""

import copy
import math
from typing import List, Optional, Tuple

from geographic_msgs.msg import GeoPath
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import Buffer, TransformException, TransformListener

from .geodesy import (lat_lon_to_utm, quaternion_to_yaw, validate_lat_lon,
                      yaw_to_quaternion)


class TargetWaypointsToGoals(Node):
    def __init__(self):
        super().__init__('target_waypoints_to_goals')
        self.declare_parameter('waypoints_topic', '/target/geopath')
        self.declare_parameter('gps_topic', '/gps/fix')
        self.declare_parameter('goals_topic', '/goal_poses')
        self.declare_parameter('global_frame', 'camera_init')
        self.declare_parameter('utm_frame', 'utm')
        self.declare_parameter('goal_altitude_m', 0.0)
        self.declare_parameter('tf_timeout_s', 0.5)
        self.declare_parameter('max_waypoints', 200)
        self.declare_parameter('strict_waypoint_validation', True)
        self.declare_parameter('reject_zone_mismatch', True)
        self.declare_parameter('max_waypoint_distance_m', 5000.0)
        self.declare_parameter('max_segment_distance_m', 0.0)
        self.declare_parameter('waypoints_transient_local', False)

        self._global_frame = str(self.get_parameter('global_frame').value)
        self._utm_frame = str(self.get_parameter('utm_frame').value)
        self._goal_altitude = float(self.get_parameter('goal_altitude_m').value)
        self._tf_timeout = float(self.get_parameter('tf_timeout_s').value)
        self._max_waypoints = int(self.get_parameter('max_waypoints').value)
        self._strict = bool(self.get_parameter('strict_waypoint_validation').value)
        self._reject_zone = bool(self.get_parameter('reject_zone_mismatch').value)
        self._max_waypoint_dist = float(
            self.get_parameter('max_waypoint_distance_m').value)
        self._max_segment_dist = float(
            self.get_parameter('max_segment_distance_m').value)

        self._boat: Optional[NavSatFix] = None
        self._last_waypoints: Optional[GeoPath] = None
        self._last_goal_key = None

        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._goals_pub = self.create_publisher(
            PoseArray, str(self.get_parameter('goals_topic').value), latched)
        self.create_subscription(
            GeoPath, str(self.get_parameter('waypoints_topic').value),
            self._on_waypoints, latched if bool(
                self.get_parameter('waypoints_transient_local').value) else q)
        self.create_subscription(
            NavSatFix, str(self.get_parameter('gps_topic').value),
            self._on_boat, q)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        # The UTM->global transform can move while navsat/LIO corrects the
        # local frame. Rebuild the metric route periodically so RTK corrections
        # are reflected in the goals instead of only at initial reception.
        self.create_timer(0.2, self._retry_latest_waypoints)
        self.get_logger().info(
            f'{self.get_parameter("waypoints_topic").value} -> '
            f'{self.get_parameter("goals_topic").value} '
            f'({self._global_frame}); strict={self._strict}, '
            f'reject_zone={self._reject_zone}')

    def _on_boat(self, msg):
        if msg.status.status >= NavSatStatus.STATUS_FIX and validate_lat_lon(
                msg.latitude, msg.longitude):
            waiting = self._waiting_for_fix()
            self._boat = msg
            if waiting and self._last_waypoints is not None:
                self._rebuild_goals()

    def _waiting_for_fix(self):
        return self._boat is None and (self._reject_zone or self._max_waypoint_dist > 0.0)

    def _reject_route(self, reason: str):
        """Reject the whole route and clear it downstream.

        A rejection must publish an empty PoseArray, not just drop the input:
        otherwise geodetic_goal_planner keeps replanning the *previous* route
        and the boat keeps uploading it, while the operator believes the new
        route was taken.  Silent is the dangerous case here.
        """
        self.get_logger().error(f'rejected route: {reason}')
        self._last_waypoints = None
        self._last_goal_key = None
        empty = PoseArray()
        empty.header.stamp = self.get_clock().now().to_msg()
        empty.header.frame_id = self._global_frame
        self._goals_pub.publish(empty)

    def _on_waypoints(self, msg: GeoPath):
        if not msg.poses:
            # Every empty route stops execution. Preserve the adapter's
            # mission ID on a rejected edit so a correction keeps progress.
            self._last_waypoints = None
            self._last_goal_key = None
            empty = PoseArray()
            empty.header.stamp = copy.deepcopy(msg.header.stamp)
            empty.header.frame_id = self._global_frame
            self._goals_pub.publish(empty)
            self.get_logger().warn('cleared /goal_poses from empty /target/geopath')
            return
        if len(msg.poses) > self._max_waypoints:
            # Do not silently truncate an operator's route: the published goal
            # list must represent exactly what was requested.
            self._reject_route(
                f'{len(msg.poses)} waypoints exceeds '
                f'max_waypoints={self._max_waypoints}')
            return

        old = self._last_waypoints
        # A replacement must invalidate the old execution reference even when
        # its new UTM transform is not available yet. Appends keep the mission
        # stamp and progress; a failed validation still clears them below.
        # A restarted converter may receive a retained mission and static TF
        # before its first fix while the planner still has an older route.
        if self._waiting_for_fix() or (old is not None and msg.header.stamp != old.header.stamp):
            empty = PoseArray()
            empty.header.frame_id = self._global_frame
            empty.header.stamp = self.get_clock().now().to_msg()
            self._goals_pub.publish(empty)

        # Keep the complete input route. It may need to be transformed again
        # after a later RTK/navsat correction or while TF is still starting.
        self._last_waypoints = copy.deepcopy(msg)
        if not (msg.header.stamp.sec or msg.header.stamp.nanosec):
            self._last_waypoints.header.stamp = self.get_clock().now().to_msg()
        self._last_goal_key = None
        self._rebuild_goals()

    def _retry_latest_waypoints(self):
        if self._last_waypoints is not None:
            self._rebuild_goals()

    def _rebuild_goals(self):
        """Validate and transform the latest geodetic route if possible."""
        msg = self._last_waypoints
        if msg is None:
            return
        if self._waiting_for_fix():
            # A TF alone cannot establish the boat's UTM zone or distance.
            # Leave the input pending and do not mark it validated.
            self.get_logger().warn('waiting for boat fix to validate waypoints',
                                   throttle_duration_sec=5.0)
            return

        # ---- pass 1: validate every point and convert to UTM as one unit ----
        utm_points: List[Tuple[float, float]] = []
        # 输入航点显式指定的朝向（ENU yaw，弧度），与 utm_points 一一对应。
        # None = 该点没指定朝向，退回"沿用上一段航向"。
        #
        # 判据：geo_pose.header.frame_id 非空即视为"带朝向"。
        # 为什么能这样用：geographic_msgs 没有别的字段能表达"朝向是否有效"，
        # 而本节点【从不读取】GeoPoseStamped 的 frame_id（已验证）。
        #
        # ⚠️ 不能用"四元数是否为 0"来判：正东在 ENU 里就是 yaw=0
        # （四元数 z=0, w=1），与"未指定"无法区分。所以约定由生产者负责：
        #   有朝向 → frame_id='wgs84' + ENU 四元数（mavlink 桥下载的航点）
        #   无朝向 → frame_id=''（其余来源，或飞控没给朝向的航点）
        supplied_yaws: List[Optional[float]] = []
        reference_zone = reference_north = None
        for index, geo_pose in enumerate(msg.poses):
            try:
                lat = float(geo_pose.pose.position.latitude)
                lon = float(geo_pose.pose.position.longitude)
                alt = float(geo_pose.pose.position.altitude)
            except (TypeError, ValueError):
                lat = lon = alt = float('nan')
            supplied_yaw = None
            if geo_pose.header.frame_id:
                try:
                    candidate = float(quaternion_to_yaw(geo_pose.pose.orientation))
                    if math.isfinite(candidate):
                        supplied_yaw = candidate
                except (TypeError, ValueError):
                    supplied_yaw = None
            if not validate_lat_lon(lat, lon) or not math.isfinite(alt):
                if self._strict:
                    self._reject_route(
                        f'waypoint {index} has invalid lat/lon/alt')
                    return
                self.get_logger().warn(
                    f'skipping invalid waypoint {index} '
                    f'(strict_waypoint_validation=false)')
                continue
            east, north, zone, northern = lat_lon_to_utm(lat, lon)
            if reference_zone is None:
                reference_zone = zone
                reference_north = northern
            elif (self._reject_zone and
                  (zone != reference_zone or northern != reference_north)):
                self._reject_route(
                    f'waypoint {index} UTM zone {zone} ({northern}) differs '
                    f'from route zone {reference_zone} ({reference_north})')
                return
            utm_points.append((east, north))
            supplied_yaws.append(supplied_yaw)

        if not utm_points:
            self._reject_route('no valid waypoints after filtering')
            return

        # ---- pass 2: distance limits relative to the boat and neighbours ----
        if self._boat is not None:
            boat_easting, boat_northing, boat_zone, boat_north = lat_lon_to_utm(
                self._boat.latitude, self._boat.longitude)
            if (self._reject_zone and reference_zone is not None and
                    (boat_zone != reference_zone or boat_north != reference_north)):
                self._reject_route(
                    f'boat UTM zone {boat_zone} differs from '
                    f'route zone {reference_zone}')
                return
            # Validate range when accepting the mission. Passed waypoints may
            # later lie outside the rolling map and must not abort its tail.
            if self._max_waypoint_dist > 0.0 and self._last_goal_key is None:
                for index, (east, north) in enumerate(utm_points):
                    distance = math.hypot(east - boat_easting,
                                          north - boat_northing)
                    if distance > self._max_waypoint_dist:
                        self._reject_route(
                            f'waypoint {index} is {distance:.1f}m from the '
                            f'boat, exceeds {self._max_waypoint_dist:.1f}m')
                        return

        if self._max_segment_dist > 0.0:
            for index in range(1, len(utm_points)):
                prev = utm_points[index - 1]
                curr = utm_points[index]
                distance = math.hypot(curr[0] - prev[0], curr[1] - prev[1])
                if distance > self._max_segment_dist:
                    self._reject_route(
                        f'segment {index - 1}->{index} is {distance:.1f}m, '
                        f'exceeds {self._max_segment_dist:.1f}m')
                    return

        # ---- pass 3: TF lookup, then build goals with yaw from the next point --
        try:
            transform = self._tf.lookup_transform(
                self._global_frame, self._utm_frame, rclpy.time.Time(),
                timeout=Duration(seconds=self._tf_timeout))
        except TransformException as exc:
            self.get_logger().warn(
                f'cannot transform waypoints to {self._global_frame}: {exc}')
            return

        goals = PoseArray()
        goals.header.stamp = copy.deepcopy(msg.header.stamp)
        goals.header.frame_id = self._global_frame

        last_yaw = 0.0
        for index, (east, north) in enumerate(utm_points):
            supplied = supplied_yaws[index] if index < len(supplied_yaws) else None
            if supplied is not None:
                # 输入显式指定的朝向优先 —— 这是操作者在 Mission Planner 里
                # 设的，直接采用并更新"沿用值"，供后续未指定的点继承。
                yaw = supplied
                last_yaw = supplied
            else:
                if index + 1 < len(utm_points):
                    nxt_east, nxt_north = utm_points[index + 1]
                    d_east = nxt_east - east
                    d_north = nxt_north - north
                    # Only a leg with actual length defines a heading.  A
                    # zero-length leg (duplicate consecutive waypoints) would
                    # make atan2(0, 0) return 0.0 silently -- forcing the
                    # heading to East -- so it must not overwrite the carried
                    # value.
                    if math.hypot(d_east, d_north) > 1e-6:
                        last_yaw = math.atan2(d_north, d_east)
                # The final waypoint has no successor.  Carry the last leg's
                # heading rather than forcing 0.0 (East): SmacPlannerHybrid
                # consumes the goal orientation as the terminal heading, so a
                # northbound route would otherwise be planned to arrive facing
                # East.  (A single-waypoint route keeps 0.0 -- there is no leg.)
                yaw = last_yaw

            pose_utm = PoseStamped()
            pose_utm.header.stamp = goals.header.stamp
            pose_utm.header.frame_id = self._utm_frame
            pose_utm.pose.position.x = east
            pose_utm.pose.position.y = north
            pose_utm.pose.position.z = self._goal_altitude
            pose_utm.pose.orientation = yaw_to_quaternion(yaw)

            goal = do_transform_pose_stamped(pose_utm, transform)
            pose = Pose()
            pose.position.x = float(goal.pose.position.x)
            pose.position.y = float(goal.pose.position.y)
            pose.position.z = float(goal.pose.position.z)
            pose.orientation = goal.pose.orientation
            goals.poses.append(pose)

        # Avoid flooding /goal_poses at 5 Hz when TF is unchanged, while still
        # republishing as soon as RTK/navsat moves the route in the metric frame.
        key = tuple((round(p.position.x, 2), round(p.position.y, 2),
                     round(p.position.z, 2), round(p.orientation.z, 4),
                     round(p.orientation.w, 4)) for p in goals.poses)
        if key == self._last_goal_key:
            return
        self._last_goal_key = key
        self._goals_pub.publish(goals)
        self.get_logger().info(
            f'published {len(goals.poses)} waypoint goal(s) on /goal_poses '
            f'in {self._global_frame}')



def main(args=None):
    rclpy.init(args=args)
    node = TargetWaypointsToGoals()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
