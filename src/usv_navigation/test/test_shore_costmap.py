"""Exercise the real rolling Nav2 costmap and Smac planner without a controller."""

import math
from pathlib import Path
from runpy import run_path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from usv_navigation.shore_config import enable_shore_layer, SHORE_TOPIC
from usv_navigation.shore_map import grid_message
from usv_navigation.waterline import configure_obstacle_layer, obstacle_memory_s
import yaml


def test_obstacle_memory_bounds():
    for value in (0.2, 1, 3.0):
        seconds = obstacle_memory_s({'obstacle_guard': {'memory_s': value}})
        assert isinstance(seconds, float) and seconds == value
    for value in (None, True, '1.5', math.nan, math.inf, -math.inf, 0.199, 3.001):
        with pytest.raises(ValueError, match='obstacle_guard.memory_s'):
            obstacle_memory_s({'obstacle_guard': {'memory_s': value}})
    with pytest.raises(ValueError, match='obstacle_guard.memory_s'):
        obstacle_memory_s({})


def test_shore_survives_clearing_and_rolling_window(tmp_path, monkeypatch):
    """A static barrier survives a clearing ray and a full trip out of the window."""
    bringup = Path(__file__).resolve().parents[2] / 'usv_nav2_bringup'
    merge = run_path(str(bringup / 'launch/nav2_stack.launch.py'))['merge']
    params = yaml.safe_load((bringup / 'config/nav2_params_base.yaml').read_text())
    merge(params, yaml.safe_load((bringup / 'config/nav2_params_real_safe.yaml').read_text()))
    grid = params['global_costmap']['global_costmap']['ros__parameters']
    # Keep a fixed test interval even if the operator tunes the real boat.
    memory_s = 1.5
    configure_obstacle_layer(grid['obstacle_layer'], memory_s=memory_s)
    enable_shore_layer(params)
    assert grid['plugins'] == ['shore_layer', 'obstacle_layer', 'inflation_layer']
    assert 'shore_layer' not in params['local_costmap']['local_costmap']['ros__parameters']['plugins']
    assert grid['obstacle_layer']['scan']['clearing']
    assert grid['obstacle_layer']['scan']['observation_persistence'] == 0.0
    assert not grid['obstacle_layer']['cloud']['clearing']
    assert grid['obstacle_layer']['cloud']['observation_persistence'] == memory_s
    # Inspect every update on costmap_raw without reconstructing incremental patches.
    grid['always_send_full_costmap'] = True
    grid['publish_frequency'] = grid['update_frequency']
    config = tmp_path / 'shore.yaml'
    config.write_text(yaml.safe_dump(params))
    binary = Path(get_package_prefix('nav2_planner')) / 'lib/nav2_planner/planner_server'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', '189')
    rclpy.init(args=[], domain_id=189)
    node = rclpy.create_node('shore_costmap_test')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    shore = node.create_publisher(OccupancyGrid, SHORE_TOPIC, latched)
    live = node.create_publisher(PointCloud2, '/perception/obstacles_cloud', qos_profile_sensor_data)
    scan = node.create_publisher(LaserScan, '/perception/scan', qos_profile_sensor_data)
    tf = TransformBroadcaster(node)
    state = node.create_client(ChangeState, '/planner_server/change_state')
    planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    grids = []
    node.create_subscription(Costmap, '/global_costmap/costmap_raw', grids.append, 1)

    # Publish just once, before the static layer subscribes. A 4 m square
    # blocks the direct path. An isolated shore cell lies beyond sensor range.
    res = grid['resolution']
    centre = res / 2.
    side = round(40. / res)
    mask = np.zeros((side, side), dtype=bool)
    mask[round(18. / res):round(22. / res), round(10. / res):round(14. / res)] = True
    mask[round(31. / res), round(34. / res)] = True
    shore.publish(grid_message(0., -20., mask, node.get_clock().now().to_msg(), resolution=res))

    boat_x, hit_x = centre, 6.
    # Hybrid A* disallows unknown space. Observe open water around the barrier
    # using clearing rays, keeping unsurveyed cells outside the scan unknown.
    bins = 720
    rays = LaserScan(angle_min=-math.pi, angle_max=math.pi - math.tau / bins,
                     angle_increment=math.tau / bins, range_min=0.35, range_max=30.,
                     ranges=[math.inf] * bins)

    def sensors():
        stamp = node.get_clock().now().to_msg()
        pose = TransformStamped(header=Header(frame_id='map', stamp=stamp),
                                child_frame_id='base_link')
        pose.transform.translation.x = boat_x
        pose.transform.translation.y = centre
        pose.transform.rotation.w = 1.
        level = TransformStamped(header=Header(frame_id='base_link', stamp=stamp),
                                 child_frame_id='base_stabilized')
        level.transform.rotation.w = 1.
        tf.sendTransform([pose, level])
        rays.header = Header(frame_id='base_stabilized', stamp=stamp)
        rays.ranges[bins // 2] = hit_x
        points = [(hit_x, 0., 0.5)]
        # Lose the side return entirely as the forward ray sees past the first obstacle.
        rays.ranges[bins // 4] = 6. if hit_x == 6. else math.inf
        if hit_x == 6.:
            points.append((0., -6., 0.5))
        scan.publish(rays)
        live.publish(create_cloud_xyz32(rays.header, points))

    node.create_timer(0.05, sensors)

    def cost(x, y=0.):
        if not grids:
            return None
        meta = grids[-1].metadata
        i = math.floor((x + centre - meta.origin.position.x) / meta.resolution)
        j = math.floor((y + centre - meta.origin.position.y) / meta.resolution)
        if 0 <= i < meta.size_x and 0 <= j < meta.size_y:
            return grids[-1].data[j * meta.size_x + i]
        return None

    log = tmp_path / 'planner.log'

    def wait(ready, timeout=10.):
        deadline = time.monotonic() + timeout
        while not ready():
            assert process.poll() is None and time.monotonic() < deadline, log.read_text()[-2500:]
            rclpy.spin_once(node, timeout_sec=0.05)

    with log.open('w') as stream:
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config)],
                                   stdout=stream, stderr=subprocess.STDOUT)
    try:
        wait(state.service_is_ready)
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            change = state.call_async(ChangeState.Request(transition=Transition(id=step)))
            wait(change.done, 20.)
            assert change.result().success, log.read_text()[-2500:]
        wait(lambda: cost(6.) == cost(0., -6.) == cost(34., 11.) == 254)
        assert grids[-1].header.frame_id == 'map'
        # A no-return ray must not create a lethal cell at the virtual scan limit.
        assert cost(0., rays.range_max) in (0, 255)
        assert cost(38., 11.) == 255
        assert cost(12.) == 254
        # Fresh longer and no-return rays must not erase either recent hit.
        hit_x = 28.
        lost_at = time.monotonic()
        wait(lambda: cost(28.) == 254 and time.monotonic() - lost_at >= 0.5)
        assert cost(6.) == cost(0., -6.) == 254
        # With both rays still arriving, only the static shore should survive expiry.
        wait(lambda: cost(28.) == 254 and cost(6.) == cost(0., -6.) == 0, memory_s + 2.)
        assert time.monotonic() - lost_at >= memory_s - 0.2
        assert cost(12.) == 254

        wait(planner.server_is_ready)
        goal = ComputePathToPose.Goal(planner_id='HybridAStar')
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position.x = 24. + centre
        goal.goal.pose.position.y = centre
        goal.goal.pose.orientation.w = 1.
        request = planner.send_goal_async(goal)
        wait(request.done)
        assert request.result().accepted
        result = request.result().get_result_async()
        wait(result.done)
        plan = result.result().result
        assert plan.error_code == 0 and plan.path.poses, log.read_text()[-2500:]
        positions = [p.pose.position for p in plan.path.poses]
        crossing = [p for p in positions if 10. <= p.x < 14.]
        assert positions[-1].x > 22. and crossing and all(abs(p.y) >= 2. for p in crossing)

        shift = float(grid['width'])
        boat_x = shift + centre
        wait(lambda: cost(shift + hit_x) == 254 and cost(12.) is None)
        assert cost(shift + 12.) == 0
        boat_x = centre
        wait(lambda: cost(hit_x) == 254)
        assert cost(12.) == cost(34., 11.) == 254
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
