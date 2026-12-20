"""Connect the JSON mission executor to the boat's rolling planner."""

import copy
import math
import time

from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import TransformException

from .geodesy import lat_lon_to_utm, utm_to_lat_lon


# Inverse pair of usv_mission_adapter/src/mission.cpp::project. The adapter's
# local ENU plane must never be interpreted as Point-LIO's camera_init frame.
def project(origin, latitude, longitude):
    lat, lon = origin
    return (math.radians(math.remainder(longitude - lon, 360.0))
            * 6378137.0 * math.cos(math.radians(lat)),
            math.radians(latitude - lat) * 6378137.0)


def unproject(origin, east, north):
    lat, lon = origin
    return (lat + math.degrees(north / 6378137.0),
            lon + math.degrees(east / (6378137.0 * math.cos(math.radians(lat)))))


class MissionActions:
    """Own one navigation action and report actual waypoint progress."""

    def __init__(self, node):
        from usv_mission_adapter.msg import MissionStatus

        self.node = node
        self.global_frame = getattr(node, '_global_frame', 'map')
        self.origin = self.zone = self.handle = None
        self.busy = False
        self.last_status = 0.0
        self.estop = False
        self.origin_pub = node.create_publisher(
            GeoPointStamped, '/usv/rolling/origin',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom_pub = node.create_publisher(Odometry, '/usv/rolling/odom', 1)
        node.create_subscription(NavSatFix, '/gps/fix', self.fix, qos_profile_sensor_data)
        node.create_subscription(MissionStatus, '/usv/mission/status', self.status, 1)
        self.servers = [
            ActionServer(node, action, '/usv/rolling/' + name, self.execute,
                         goal_callback=self.accept,
                         cancel_callback=lambda _: CancelResponse.ACCEPT)
            for action, name in [(NavigateToPose, 'navigate_to_pose'),
                                 (NavigateThroughPoses, 'navigate_through_poses')]]
        node.create_timer(0.05, self.tick)

    def status(self, msg):
        self.last_status = time.monotonic()
        self.estop = msg.estop_active
        if self.estop and self.handle is not None and not self.done.done():
            self.node._on_cancel(None)

    def fix(self, msg):
        if self.origin is not None or msg.status.status < 0:
            return
        try:
            _, _, zone, north = lat_lon_to_utm(msg.latitude, msg.longitude)
            frame = getattr(self, 'global_frame', 'map')
            t = self.node._tf.lookup_transform('utm', frame, Time()).transform.translation
            origin = utm_to_lat_lon(t.x, t.y, zone, north)
            if lat_lon_to_utm(*origin)[2:] != (zone, north):
                return
        except (TransformException, ValueError, OverflowError):
            return
        self.origin, self.zone = origin, (zone, north)
        out = GeoPointStamped()
        out.header.stamp = self.node.get_clock().now().to_msg()
        out.header.frame_id = 'wgs84'
        out.position.latitude, out.position.longitude = origin
        self.origin_pub.publish(out)

    def odometry(self, msg):
        frame = getattr(self, 'global_frame', 'map')
        if self.origin is None or msg.header.frame_id != frame:
            return
        try:
            tf = self.node._tf.lookup_transform('utm', frame, Time())
            pose = do_transform_pose_stamped(
                PoseStamped(header=msg.header, pose=msg.pose.pose), tf).pose
            p = pose.position
            p.x, p.y = project(self.origin, *utm_to_lat_lon(p.x, p.y, *self.zone))
        except (TransformException, ValueError, OverflowError):
            return
        out = copy.deepcopy(msg)
        out.header.frame_id = 'map'
        out.pose.pose = pose
        self.odom_pub.publish(out)

    def convert(self, poses):
        frame = getattr(self, 'global_frame', 'map')
        tf = self.node._tf.lookup_transform(frame, 'utm', Time())
        stamp = self.node.get_clock().now().to_msg()
        route = []
        for original in poses:
            if original.header.frame_id != 'map':
                raise ValueError('expected mission ENU map frame')
            pose = copy.deepcopy(original)
            p = pose.pose.position
            x, y, zone, north = lat_lon_to_utm(*unproject(self.origin, p.x, p.y))
            if (zone, north) != self.zone:
                raise ValueError('mission crosses UTM zone or hemisphere')
            p.x, p.y = x, y
            pose.header.frame_id = 'utm'
            local = do_transform_pose_stamped(pose, tf)
            local.header.stamp = stamp
            local.pose.position.z = 0.0
            route.append(local)
        return route

    def accept(self, request):
        if (self.busy or self.origin is None or self.estop or
                time.monotonic() - self.last_status > 2.0):
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    async def execute(self, handle):
        self.handle = handle
        self.done = Future()
        self.through = isinstance(handle.request, NavigateThroughPoses.Goal)
        action = NavigateThroughPoses if self.through else NavigateToPose
        poses = handle.request.poses if self.through else [handle.request.pose]
        try:
            self.node._accept_route(self.convert(poses), 'json')
            success = await self.done
        except (TransformException, ValueError, OverflowError) as exc:
            self.node._abort_route(str(exc))
            success = False
        finally:
            self.handle = None
            self.busy = False
        if handle.is_cancel_requested:
            handle.canceled()
        elif success:
            handle.succeed()
        else:
            handle.abort()
        return action.Result()

    def finish(self, success):
        if self.handle is not None and not self.done.done():
            self.done.set_result(success)

    def tick(self):
        if self.handle is None or self.done.done():
            return
        if self.handle.is_cancel_requested or self.estop:
            self.node._on_cancel(None)
        elif time.monotonic() - self.last_status > 2.0:
            self.node._abort_route('mission gateway heartbeat lost')
        elif self.through:
            remaining = len(self.node._route) - self.node._next_waypoint
            self.handle.publish_feedback(NavigateThroughPoses.Feedback(
                number_of_poses_remaining=max(0, remaining)))
