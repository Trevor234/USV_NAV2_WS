"""Check the chart publisher and the feedback gate without a vehicle or ROS graph."""

import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Transform
import numpy as np
import pytest
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix

from usv_navigation.geodesy import lat_lon_to_utm
from usv_navigation.shore_map import check_overlay, grid_message, planar_transform, ShoreMap


CHART = Path(__file__).resolve().parents[1] / 'config/shore_example.geojson'


def test_overlay_checks_only_visible_cells_and_rejects_erasures():
    mask = np.zeros((6, 5), dtype=np.uint8)
    mask[1, 0] = mask[4, 3] = 1
    stamp = Time(seconds=10).to_msg()
    full = grid_message(8., -1., mask, stamp)
    assert full.header.frame_id == 'camera_init'
    assert set(full.data) == {-1, 100}
    check_overlay(full, 8., -1., mask)
    # Lower left quadrant of the visible map starts inside the chart.
    window = np.zeros((8, 4), dtype=np.uint8)
    window[2, 1] = window[6, 3] = 1
    live = grid_message(9., 0., window, stamp)
    check_overlay(live, 8., -1., mask)
    live.data[9] = 0
    with pytest.raises(ValueError, match='missing static'):
        check_overlay(live, 8., -1., mask)
    live.info.origin.position.x += 100.
    check_overlay(live, 8., -1., mask)
    live.header.frame_id = 'lio_init'
    with pytest.raises(ValueError, match='geometry'):
        check_overlay(live, 8., -1., mask)


def test_utm_rotation_and_reject_tilt():
    tf = Transform()
    tf.rotation.w = tf.rotation.z = math.sqrt(.5)
    tf.translation.x, tf.translation.y = 111., -234.
    assert planar_transform(tf) == pytest.approx((111., -234., math.pi/2))
    tf.rotation.x = 0.01
    with pytest.raises(ValueError, match='tilted'):
        planar_transform(tf)


def test_wait_for_valid_registration_and_stop_on_reset():
    node, tf = Mock(), Mock()
    publisher, status = Mock(), Mock()
    node.create_publisher.side_effect = [publisher, status]
    node.get_clock().now.return_value = Time(seconds=10)
    node.count_publishers.return_value = 1
    node.get_subscriptions_info_by_topic.return_value = [SimpleNamespace(node_name='rviz2')]
    transform = Transform()
    e, n, _, _ = lat_lon_to_utm(30., 117.)
    transform.translation.x, transform.translation.y = -e, -n
    tf.lookup_transform.return_value = SimpleNamespace(transform=transform)
    chart = ShoreMap(node, tf, str(CHART), 3.)
    chart.refresh()
    assert 'GPS' in chart.problem()
    fix = NavSatFix(latitude=30., longitude=111.)
    fix.status.status = fix.status.STATUS_FIX
    fix.header.stamp = Time(seconds=10).to_msg()
    chart.on_fix(fix)
    chart.refresh()
    assert 'zone' in chart.problem()
    publisher.publish.assert_not_called()
    fix.longitude = 117.
    chart.refresh()
    tf.lookup_transform.assert_called_with('camera_init', 'utm', Time())
    grid = publisher.publish.call_args.args[0]
    assert abs(grid.info.origin.position.x) < 10.
    assert 'static layer' in chart.problem()
    node.get_subscriptions_info_by_topic.return_value = [
        SimpleNamespace(node_name='global_costmap')]
    old = copy.deepcopy(grid)
    old.header.stamp = Time(seconds=9).to_msg()
    chart.on_costmap(old)
    chart.refresh()
    assert chart.problem()  # A replay from before chart publication cannot authorize motion.
    node.get_clock().now.return_value = Time(seconds=11)
    grid.header.stamp = Time(seconds=11).to_msg()
    chart.on_costmap(grid)
    chart.refresh()
    assert not chart.problem()
    assert json.loads(status.publish.call_args.args[0].data)['state'] == 'READY'
    publisher.publish.assert_called_once()
    erased = copy.deepcopy(grid)
    erased.header.stamp.nanosec = 1
    erased.data[erased.data.index(100)] = -1
    chart.on_costmap(erased)
    assert chart.problem()
    chart.on_costmap(grid)
    assert chart.problem()  # An older success cannot reverse a failed check.
    grid.header.stamp.nanosec = 2
    chart.on_costmap(grid)
    assert not chart.problem()
    chart.grid_time -= 4.
    chart.on_costmap(grid)
    assert chart.problem()  # Identical sequence replay does not extend the deadline.
    node.get_clock().now.return_value = Time(seconds=14)
    chart.refresh()
    assert 'GPS' in chart.problem()
    fix.header.stamp = Time(seconds=14).to_msg()
    transform.translation.x += 2.
    chart.refresh()
    assert 'restart' in chart.problem()
    transform.translation.x -= 2.
    chart.refresh()
    assert 'restart' in chart.problem()
    publisher.publish.assert_called_once()
