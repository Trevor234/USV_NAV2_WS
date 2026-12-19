"""Pure algorithm tests for the dynamic-obstacle preprocessing stage."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import TransformStamped
import pytest
from rclpy.time import Time
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer

from usv_navigation.dynamic_obstacle_tracker import (
    _centroid,
    _grid_clusters,
    _transform_xy,
    DynamicObstacleTracker,
    Track,
)


def test_grid_clusters_rejects_singleton_and_keeps_two_objects():
    first = [(4.0 + 0.1 * i, 1.0 + 0.1 * (i % 2)) for i in range(5)]
    second = [(8.0 + 0.1 * i, -2.0) for i in range(4)]
    clusters = _grid_clusters(
        first + second + [(15.0, 15.0)], cell_size=0.8, min_points=3,
        max_extent=8.0, max_points=250)
    assert len(clusters) == 2
    centroids = sorted(_centroid(cluster) for cluster in clusters)
    assert centroids[0][0] == 4.2
    assert centroids[1][0] == 8.15


def test_grid_clusters_rejects_oversized_shore_component():
    shoreline = [(float(i) * 0.4, 10.0) for i in range(30)]
    assert _grid_clusters(shoreline, cell_size=0.8, min_points=3,
                          max_extent=8.0, max_points=250) == []


def test_transform_xy_applies_translation_and_yaw():
    transform = SimpleNamespace(
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=2.0, y=-1.0),
            rotation=SimpleNamespace(x=0.0, y=0.0,
                                     z=0.7071067812, w=0.7071067812)))
    x, y = _transform_xy((1.0, 0.0), transform)
    assert abs(x - 2.0) < 1e-6
    assert abs(y - 0.0) < 1e-6


def test_elevated_return_uses_z_before_projecting_to_xy():
    transform = TransformStamped()
    transform.transform.rotation.x = math.sin(math.pi / 12)
    transform.transform.rotation.w = math.cos(math.pi / 12)
    assert _transform_xy((0., 0.), transform, 2.) == pytest.approx((0., -1.))


@pytest.fixture
def tracker():
    # In-memory TF only. No ROS context, executor, DDS traffic or hardware.
    tracker = DynamicObstacleTracker.__new__(DynamicObstacleTracker)
    tracker.world_frame = 'camera_init'
    tracker.base_frame = 'base_link'
    tracker._tf_buffer = Buffer()
    tracker.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=10.5))
    tracker.get_logger = Mock()
    tracker._tracks = {}
    tracker._next_id = 1
    tracker._static_cells = set()
    tracker._started_at = tracker._last_measurement_stamp = tracker.startup_ignore_s = 0.
    tracker.publish_range = 35.
    tracker.horizon, tracker.pred_step, tracker.pred_radius = 2., 1., 1.5
    tracker.timeout, tracker.max_missed = 1.5, 1
    tracker.cluster_cell, tracker.cluster_extent = 0.8, 8.
    tracker.cluster_min, tracker.cluster_max = 3, 250
    tracker.alpha, tracker.beta = 0.65, 0.2
    tracker.match_distance, tracker.max_speed = 4., 3.
    tracker.min_hits, tracker.new_hold, tracker.speed_threshold = 2, 0.8, 0.15
    return tracker


def set_boat_pose(tracker, seconds, x, y, yaw=0.):
    pose = TransformStamped()
    pose.header = Header(frame_id=tracker.world_frame, stamp=Time(seconds=seconds).to_msg())
    pose.child_frame_id = tracker.base_frame
    pose.transform.translation.x = x
    pose.transform.translation.y = y
    pose.transform.rotation.z = math.sin(yaw / 2)
    pose.transform.rotation.w = math.cos(yaw / 2)
    tracker._tf_buffer.set_transform(pose, 'test')


def scan(seconds, distance=None):
    header = Header(frame_id='base_link', stamp=Time(seconds=seconds).to_msg())
    points = [] if distance is None else [(distance, y, 0.8) for y in (-0.1, 0., 0.1)]
    return point_cloud2.create_cloud_xyz32(header, points)


@pytest.mark.parametrize('x,y', [(0., 0.), (145., -80.), (-3400., 400.)])
def test_publish_range_moves_with_boat_and_uses_one_pose(tracker, x, y):
    set_boat_pose(tracker, 10., x, y, math.pi / 2)
    # At the TF stamp the obstacle is 34 m ahead, then at the limit, then outside.
    tracker._tracks[1] = Track(1, x, y + 34., vy=1., last_update=10., last_seen=10.)
    tracker._cloud_pub = Mock()
    tracker._pose_pub = Mock()
    tracker._marker_pub = Mock()
    tracker._metrics_pub = Mock()
    tracker._publish()
    cloud = tracker._cloud_pub.publish.call_args.args[0]
    poses = tracker._pose_pub.publish.call_args.args[0]
    assert cloud.header.frame_id == 'base_link'
    assert poses.header.frame_id == 'camera_init'
    assert cloud.header.stamp == poses.header.stamp == Time(seconds=10.).to_msg()
    points = point_cloud2.read_points(cloud)
    assert len(points) == len(poses.poses) == 10  # two centres with their crosses
    assert points['x'][::5] == pytest.approx([34., 35.])
    assert points['y'][::5] == pytest.approx([0., 0.])
    assert [p.position.y for p in poses.poses[::5]] == pytest.approx([y + 34., y + 35.])


def test_near_world_origin_is_not_near_distant_boat(tracker):
    set_boat_pose(tracker, 10., 100., 50.)
    _, world, base = tracker._project_predictions([Track(1, 1., 0.)], Time(seconds=10.))
    assert world == base == []


def test_moving_boat_uses_interpolated_scan_pose_and_rejects_duplicates(tracker):
    set_boat_pose(tracker, 10., 100., 5.)
    set_boat_pose(tracker, 10.5, 102., 5.)
    tracker._on_scan(scan(10., 10.))
    tracker._on_scan(scan(10.25, 9.))
    tracker._on_scan(scan(10.25, 8.))
    tracker._on_scan(scan(10., 7.))
    track = tracker._tracks[1]
    assert track.hits == 2
    assert (track.x, track.y, track.speed) == pytest.approx((110., 5., 0.))
    assert track.last_seen == 10.25


def test_static_map_uses_world_frame_and_ignores_nonfinite_returns(tracker):
    tracker.static_voxel = 0.75
    tracker.static_match = 1.
    background = point_cloud2.create_cloud_xyz32(
        Header(frame_id='camera_init'), [(110., -0.1, 1.), (math.inf, 2., 1.)])
    background.is_dense = True
    tracker._on_static_map(background)
    tracker._on_static_map(scan(10., 0.))
    assert tracker._static_cells == {(146, -1)}
    set_boat_pose(tracker, 10., 100., 0.)
    tracker._on_scan(scan(10., 10.))
    assert not tracker._tracks


def test_no_latest_fallback_for_unavailable_scan_pose(tracker):
    set_boat_pose(tracker, 10., 100., 0.)
    tracker._on_scan(scan(10.25, 10.))
    assert tracker._tracks == {}
    tracker._on_scan(scan(0., 10.))
    assert tracker._tracks[1].x == pytest.approx(110.)
    assert tracker._tracks[1].last_seen == 10.5


def test_empty_scans_count_as_misses_and_old_tracks_cannot_reassociate(tracker):
    tracker._update_tracks([(8., 1.)], 10.)
    tracker._on_scan(scan(10.25))
    assert tracker._tracks[1].missed == 1
    tracker._on_scan(scan(10.5))
    assert not tracker._tracks
    tracker._update_tracks([(8., 1.)], 11.)
    tracker._update_tracks([(9., 1.)], 13.)
    assert list(tracker._tracks) == [3]
    assert tracker._tracks[3].speed == 0.


def test_no_pose_or_stale_pose_yields_empty_predictions(tracker):
    track = Track(1, 10., 0., last_update=10., last_seen=10.)
    now = Time(seconds=10.5)
    assert tracker._project_predictions([track], now) == (now, [], [])
    set_boat_pose(tracker, 8., 0., 0.)
    assert tracker._project_predictions([track], now) == (now, [], [])
