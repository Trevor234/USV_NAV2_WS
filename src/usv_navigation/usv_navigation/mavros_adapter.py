#!/usr/bin/env python3
"""Adapt MAVROS topics into the interfaces the geodetic chain already consumes.

Why this node exists
--------------------
The real boat used to parse MAVLink itself (``mavlink_rtk_bridge``) and publish
``/gps/fix`` + ``/gps/heading`` + ``/target/geopath``.  MAVROS now owns the UART
and hands us the same information, but in different message types.  Rather than
teach every downstream node about MAVROS types, this node re-publishes the three
interfaces the rest of the stack already speaks:

  /gps/antenna_fix  sensor_msgs/NavSatFix   <- /mavros/gpsstatus/gps1/raw
  /gps/heading      std_msgs/Float64        <- GPSRAW.yaw (dual-antenna RTK)
  /target/geopath   geographic_msgs/GeoPath <- /mavros/mission/waypoints

The standalone default fix topic is /gps/fix. Real launches override it
to /gps/antenna_fix. Only odom_tf_bridge_node publishes the boat-centre
/gps/fix used for navigation and geodetic conversion.

Two conversions are easy to get wrong and are deliberate here
-------------------------------------------------------------
**RTK quality is preserved.**  ``GPSRAW.fix_type`` distinguishes
``RTK_FLOAT`` (5) from ``RTK_FIXED`` (6).  ``NavSatStatus`` cannot express that
difference -- ``_fix_status`` collapses everything >=5 into ``GBAS_FIX`` -- so
the raw value is republished in the JSON on ``gps_status_topic``.  Without it a
float solution looks identical to a fixed one.

**Heading is a compass angle, not a ROS yaw.**  MAVLink reports heading
clockwise from North; ROS planar yaw is counter-clockwise from East:
``yaw_enu = pi/2 - radians(compass)``.  Publishing the compass value directly
rotates the whole map by 90 degrees and mirrors it.

The GPSRAW ``yaw`` field is only populated when the flight controller emits
``GPS_RAW_INT`` with a heading -- i.e. when the moving baseline is configured on
GPS1.  A value of 0 or 0xFFFF means "unavailable" and is rejected rather than
published as a real heading of due north.

MAVROS quirk worth knowing: MAVROS listens to ``GPS_RAW_INT`` (msgid 24) but
**not** ``GPS2_RAW`` (124).  A dual-antenna baseline wired to the second GPS
port would never reach this node.
"""

import copy
import json
import math
import time

from geographic_msgs.msg import GeoPath, GeoPoseStamped
from mavros_msgs.msg import GPSRAW, WaypointList
from mavros_msgs.srv import WaypointPull
from sensor_msgs.msg import NavSatFix, NavSatStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String


# MAV_CMD_NAV_WAYPOINT / MAV_CMD_NAV_SPLINE_WAYPOINT.  A Mission Planner task
# also contains command-only items (DO_CHANGE_SPEED, ...) whose x/y are 0; if
# those were treated as positions the route would gain a waypoint at (0, 0).
_NAV_WAYPOINT_COMMANDS = frozenset((16, 82))


class MavrosAdapter(Node):
    """Republish MAVROS topics on the interfaces the geodetic chain expects."""

    def __init__(self):
        super().__init__('mavros_adapter')

        self.declare_parameter('gps_raw_topic', '/mavros/gpsstatus/gps1/raw')
        self.declare_parameter('mission_topic', '/mavros/mission/waypoints')
        self.declare_parameter('fix_topic', '/gps/fix')
        self.declare_parameter('heading_topic', '/gps/heading')
        self.declare_parameter('heading_source_topic', '/gps/heading_source')
        self.declare_parameter('gps_status_topic', '/gps/status')
        self.declare_parameter('route_topic', '/target/geopath')
        self.declare_parameter('frame_id', 'gps_link')
        self.declare_parameter('heading_offset_deg', 0.0)
        self.declare_parameter('heading_timeout_s', 2.5)
        self.declare_parameter('default_horizontal_accuracy_m', 2.0)
        self.declare_parameter('default_vertical_accuracy_m', 3.0)
        self.declare_parameter('min_fix_type', 3)
        self.declare_parameter('publish_mission_route', True)
        self.declare_parameter('skip_home_waypoint', True)
        self.declare_parameter('mission_pull_service', '/mavros/mission/pull')
        self.declare_parameter('mission_pull_period_s', 2.0)

        self._gps_raw_topic = str(self.get_parameter('gps_raw_topic').value)
        self._mission_topic = str(self.get_parameter('mission_topic').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._heading_offset = float(
            self.get_parameter('heading_offset_deg').value)
        self._heading_timeout = float(
            self.get_parameter('heading_timeout_s').value)
        self._default_hacc = float(
            self.get_parameter('default_horizontal_accuracy_m').value)
        self._default_vacc = float(
            self.get_parameter('default_vertical_accuracy_m').value)
        self._min_fix_type = int(self.get_parameter('min_fix_type').value)
        self._publish_mission_route = bool(
            self.get_parameter('publish_mission_route').value)
        self._skip_home = bool(self.get_parameter('skip_home_waypoint').value)

        # Retain the mission for converters that start after MAVROS. GPS and
        # status outputs also retain the latest sample for startup consumers.
        # Input telemetry uses its own, weaker QoS below.
        qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._fix_pub = self.create_publisher(
            NavSatFix, str(self.get_parameter('fix_topic').value), qos)
        self._heading_pub = self.create_publisher(
            Float64, str(self.get_parameter('heading_topic').value), qos)
        self._source_pub = self.create_publisher(
            String, str(self.get_parameter('heading_source_topic').value), qos)
        self._status_pub = self.create_publisher(
            String, str(self.get_parameter('gps_status_topic').value), qos)
        route_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._route_pub = self.create_publisher(
            GeoPath, str(self.get_parameter('route_topic').value), route_qos)

        # Input QoS is independent of the latched output QoS. GPS telemetry is
        # commonly BEST_EFFORT/VOLATILE and cannot satisfy a latched reader.
        sensor_qos = QoSProfile(
            depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            GPSRAW, self._gps_raw_topic, self._on_gps_raw, sensor_qos)
        self._pull_future = None
        self._pull_sent_at = 0.0
        if self._publish_mission_route:
            # Observe short bursts in order: clearing then uploading the same
            # points constitutes a new mission. A depth-one reader can drop
            # the clear before the executor runs. Only the latest resulting
            # GeoPath is retained for late-joining converters.
            mission_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(
                WaypointList, self._mission_topic, self._on_mission, mission_qos)
            self._pull_client = self.create_client(
                WaypointPull, str(self.get_parameter('mission_pull_service').value))
            self.create_timer(max(0.2, float(
                self.get_parameter('mission_pull_period_s').value)),
                self._pull_mission)

        self._last_heading_time = 0.0
        self._last_fix_time = 0.0
        self._last_route_signature = None
        self._mission_seen = False
        self._mission_stamp_ns = 0
        self._last_route = None
        self._mission_update = 'none'
        self._mission_observation = 'none' if self._publish_mission_route else 'disabled'
        self._mission_revision = 0
        self._mission_list_time = None
        self._mission_error = None
        self._last_fix_data = None
        self._last_heading_deg = None

        self.create_timer(1.0, self._publish_status)
        self.get_logger().info(
            f'MAVROS adapter: {self._gps_raw_topic} -> '
            f'{self.get_parameter("fix_topic").value}, '
            f'{self.get_parameter("heading_topic").value}'
            + (f'; mission {self._mission_topic} -> '
               f'{self.get_parameter("route_topic").value}'
               if self._publish_mission_route else '; mission route disabled'))

    @staticmethod
    def _fix_status(fix_type: int) -> int:
        """Map MAVLink GPS_FIX_TYPE onto NavSatStatus.

        Note this loses the RTK float/fixed distinction; ``fix_type`` is
        republished verbatim in the status JSON for exactly that reason.
        """
        if fix_type < 2:
            return NavSatStatus.STATUS_NO_FIX
        if fix_type == 4:
            return NavSatStatus.STATUS_SBAS_FIX
        if fix_type >= 5:
            return NavSatStatus.STATUS_GBAS_FIX
        return NavSatStatus.STATUS_FIX

    def _on_gps_raw(self, msg: GPSRAW):
        latitude = msg.lat * 1e-7
        longitude = msg.lon * 1e-7
        altitude = msg.alt * 1e-3
        if not (-90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0):
            return

        # h_acc/v_acc arrive in mm and may be zero when the FC does not
        # populate them; a zero variance would tell the EKF "perfect fix".
        h_acc = msg.h_acc * 1e-3 if msg.h_acc else self._default_hacc
        v_acc = msg.v_acc * 1e-3 if msg.v_acc else self._default_vacc
        if not (math.isfinite(h_acc) and h_acc > 0.0):
            h_acc = self._default_hacc
        if not (math.isfinite(v_acc) and v_acc > 0.0):
            v_acc = self._default_vacc

        fix = NavSatFix()
        fix.header.stamp = self.get_clock().now().to_msg()
        fix.header.frame_id = self._frame_id
        fix.status.status = self._fix_status(int(msg.fix_type))
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude = latitude
        fix.longitude = longitude
        fix.altitude = altitude
        fix.position_covariance[0] = h_acc ** 2
        fix.position_covariance[4] = h_acc ** 2
        fix.position_covariance[8] = v_acc ** 2
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self._fix_pub.publish(fix)
        self._last_fix_time = time.monotonic()

        self._last_fix_data = {
            'source': 'GPSRAW',
            'fix_type': int(msg.fix_type),
            'satellites_visible': int(msg.satellites_visible),
            'latitude': latitude,
            'longitude': longitude,
            'altitude': altitude,
            'h_acc': h_acc,
            'v_acc': v_acc,
        }

        # Dual-antenna heading, in centidegrees.  0 and 0xFFFF both mean
        # "unavailable" -- publishing either as a real heading would claim the
        # boat points due north.
        raw_yaw = int(msg.yaw)
        if raw_yaw not in (0, 0xFFFF) and int(msg.fix_type) >= self._min_fix_type:
            self._publish_heading(raw_yaw * 0.01, 'GPSRAW.yaw')

    def _publish_heading(self, compass_deg: float, source: str):
        compass_deg = (compass_deg + self._heading_offset) % 360.0
        # Compass (CW from North) -> ROS ENU yaw (CCW from East).
        yaw_enu = (math.pi / 2.0 - math.radians(compass_deg) + math.pi) % (
            2.0 * math.pi) - math.pi
        self._heading_pub.publish(Float64(data=yaw_enu))
        self._source_pub.publish(String(data=source))
        self._last_heading_time = time.monotonic()
        self._last_heading_deg = compass_deg

    def _on_mission(self, msg):
        """Convert the FC mission into a geodetic route.

        Only navigation items carry a position.  ``seq`` is dense, and
        ``skip_home`` drops the first item (ArduPilot stores the home/launch
        point as item 0 when the mission is uploaded by a GCS).
        """
        self._mission_list_time = time.monotonic()
        self._mission_observation = 'unchanged'
        error = None
        poses = []
        skipped = 0
        for index, waypoint in enumerate(msg.waypoints):
            if int(waypoint.command) not in _NAV_WAYPOINT_COMMANDS:
                skipped += 1
                continue
            if self._skip_home and index == 0:
                skipped += 1
                continue
            # Local NED/ENU mission coordinates cannot be read as latitude and
            # longitude even if their numeric values happen to be in range.
            if int(waypoint.frame) not in (0, 3, 5, 6, 10, 11):
                error = f'FC waypoint {index} uses a non-global frame'
                break
            latitude = float(waypoint.x_lat)
            longitude = float(waypoint.y_long)
            yaw_deg = float(waypoint.param4)
            if not (math.isfinite(latitude) and math.isfinite(longitude) and
                    -90.0 <= latitude <= 90.0 and
                    -180.0 <= longitude <= 180.0 and
                    math.isfinite(float(waypoint.z_alt)) and not math.isinf(yaw_deg)):
                error = f'FC waypoint {index} has invalid coordinates or heading'
                break
            # Non-navigation commands and Home were already filtered. Skipping
            # an unresolved NAV point here could connect two unintended legs.
            if abs(latitude) < 1e-6 and abs(longitude) < 1e-6:
                error = f'FC waypoint {index} has an unresolved zero position'
                break
            pose = GeoPoseStamped()
            pose.pose.position.latitude = latitude
            pose.pose.position.longitude = longitude
            pose.pose.position.altitude = float(waypoint.z_alt)
            # param4 carries the operator's heading for NAV_WAYPOINT.  A NaN
            # means "no constraint"; leave frame_id empty so downstream falls
            # back to "reuse the previous segment's heading".
            if math.isfinite(yaw_deg):
                yaw_enu = math.pi / 2.0 - math.radians(yaw_deg % 360.0)
                yaw_enu = (yaw_enu + math.pi) % (2.0 * math.pi) - math.pi
                pose.pose.orientation.z = math.sin(yaw_enu / 2.0)
                pose.pose.orientation.w = math.cos(yaw_enu / 2.0)
                pose.header.frame_id = 'wgs84'
            else:
                pose.pose.orientation.w = 1.0
                pose.header.frame_id = ''
            poses.append(pose)

        was_rejected = self._mission_error is not None
        if error and error != self._mission_error:
            self.get_logger().error(f'{error}; rejecting the entire route')
        self._mission_error = error
        if error or not poses:
            if error:
                self._mission_observation = 'rejected'
            if not self._mission_seen or (
                    self._last_route is not None and (not error or not was_rejected)):
                self._mission_seen = True
                self._mission_update = 'cleared'
                self._mission_revision += 1
                if not error:
                    self._mission_observation = 'cleared'
                empty = GeoPath()
                empty.header.frame_id = 'wgs84'
                # Reject the update immediately, but keep the last validated
                # identity for a correction. Otherwise a bad append followed by
                # the original list silently restarts a cancelled mission.
                if error and self._last_route is not None:
                    empty.header.stamp = copy.deepcopy(self._last_route.header.stamp)
                else:
                    # Explicit clear has no mission ID. A later upload is new.
                    self._last_route_signature = None
                    self._last_route = None
                self._route_pub.publish(empty)
                self.get_logger().warn(
                    f'cleared target route: {error or "no navigation waypoints"}')
            return

        signature = tuple(
            (round(p.pose.position.latitude, 7),
             round(p.pose.position.longitude, 7),
             round(p.pose.position.altitude, 2),
             p.header.frame_id,
             round(p.pose.orientation.z, 6),
             round(p.pose.orientation.w, 6)) for p in poses)
        # Compare the entire ordered navigation sequence, not just its first
        # point or the FC's current_seq. Identical uploads/pulls are unchanged;
        # a strictly longer sequence with the complete old prefix is an append;
        # all other changes replace the mission and reset its local progress.
        restored = signature == self._last_route_signature
        if restored and not was_rejected:
            return
        previous = self._last_route_signature
        self._mission_seen = True
        appended = (previous is not None and len(signature) > len(previous) and
                    signature[:len(previous)] == previous)
        self._last_route_signature = signature

        path = GeoPath()
        if appended or restored:
            # Stable mission identity lets the metric planner retain progress.
            path.header.stamp = copy.deepcopy(self._last_route.header.stamp)
            self._mission_update = 'appended' if appended else 'restored'
        else:
            path.header.stamp = self._new_mission_stamp()
            self._mission_update = 'replaced'
        self._mission_observation = self._mission_update
        self._mission_revision += 1
        path.header.frame_id = 'wgs84'
        for pose in poses:
            pose.header.stamp = path.header.stamp
            path.poses.append(pose)
        self._last_route = copy.deepcopy(path)
        self._route_pub.publish(path)
        self.get_logger().info(
            f'published {len(poses)} waypoints as target route '
            f'({skipped} non-nav/home items skipped); {self._mission_update}')

    def _new_mission_stamp(self):
        # Distinct identities even if ROS time is paused or a clock steps back.
        self._mission_stamp_ns = max(
            self.get_clock().now().nanoseconds, self._mission_stamp_ns + 1)
        return rclpy.time.Time(nanoseconds=self._mission_stamp_ns).to_msg()

    def _pull_mission(self):
        """Read the FC mission even when the built-in MPC planner is disabled."""
        if self._pull_future is not None:
            if not self._pull_future.done():
                if time.monotonic() - self._pull_sent_at < 5.0:
                    return
                self._pull_future.cancel()
                self.get_logger().warn('FC mission pull timed out; retrying',
                                       throttle_duration_sec=5.0)
            else:
                try:
                    response = self._pull_future.result()
                    if not response.success:
                        self.get_logger().warn('FC mission pull failed',
                                               throttle_duration_sec=5.0)
                except Exception as exc:
                    self.get_logger().warn(f'FC mission pull failed: {exc}',
                                           throttle_duration_sec=5.0)
            self._pull_future = None
        if self._pull_client.service_is_ready():
            self._pull_future = self._pull_client.call_async(WaypointPull.Request())
            self._pull_sent_at = time.monotonic()

    def _publish_status(self):
        now = time.monotonic()
        data = {
            'source': 'mavros_adapter',
            'gps_topic': self._gps_raw_topic,
            'mission_topic': self._mission_topic,
            'fix_age_s': (now - self._last_fix_time) if self._last_fix_time else None,
            'heading_age_s': (now - self._last_heading_time)
            if self._last_heading_time else None,
            'heading_available': (
                self._last_heading_time > 0.0 and
                now - self._last_heading_time <= self._heading_timeout),
            'heading_deg': self._last_heading_deg,
            'heading_offset_deg': self._heading_offset,
            'min_fix_type': self._min_fix_type,
            'route_signature_count': (
                len(self._last_route_signature)
                if self._last_route_signature and not self._mission_error else 0),
            # Last actual route change survives repeated polls. The latest
            # list observation independently shows unchanged or rejected input.
            'mission_update': self._mission_update,
            'mission_revision': self._mission_revision,
            'mission_observation': self._mission_observation,
            'mission_error': self._mission_error,
            'mission_list_age_s': (None if self._mission_list_time is None else
                                   now - self._mission_list_time),
            'mission_id_ns': self._mission_stamp_ns,
            'fix': self._last_fix_data,
        }
        self._status_pub.publish(
            String(data=json.dumps(data, separators=(',', ':'))))


def main(args=None):
    rclpy.init(args=args)
    node = MavrosAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
