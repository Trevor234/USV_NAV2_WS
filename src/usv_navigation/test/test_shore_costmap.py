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
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from usv_navigation.shore_config import enable_shore_layer, SHORE_TOPIC
from usv_navigation.shore_map import grid_message
from usv_navigation.waterline import configure_obstacle_layer
import yaml


def test_shore_survives_clearing_and_rolling_window(tmp_path, monkeypatch):
    """A static barrier survives a clearing ray and a full trip out of the window."""
    bringup = Path(__file__).resolve().parents[2] / 'usv_nav2_bringup'
    merge = run_path(str(bringup / 'launch/nav2_stack.launch.py'))['merge']
    params = yaml.safe_load((bringup / 'config/nav2_params_base.yaml').read_text())
    merge(params, yaml.safe_load((bringup / 'config/nav2_params_real_safe.yaml').read_text()))
    grid = params['global_costmap']['global_costmap']['ros__parameters']
    configure_obstacle_layer(grid['obstacle_layer'])
    enable_shore_layer(params)
    assert grid['plugins'] == ['shore_layer', 'obstacle_layer', 'inflation_layer']
    assert 'shore_layer' not in params['local_costmap']['local_costmap']['ros__parameters']['plugins']
    assert grid['obstacle_layer']['scan']['clearing']
    assert not grid['obstacle_layer']['cloud']['clearing']
    # Inspect every update on costmap_raw without reconstructing incremental patches.
    grid['always_send_full_costmap'] = True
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
        scan.publish(rays)
        live.publish(create_cloud_xyz32(rays.header, [(hit_x, 0., 0.5)]))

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
        wait(lambda: cost(6.) == 254 and cost(34., 11.) == 254)
        assert grids[-1].header.frame_id == 'map'
        assert cost(38., 11.) == 255
        assert cost(12.) == 254
        # A ray now clears the former live hit and crosses the whole barrier.
        hit_x = 28.
        wait(lambda: cost(28.) == 254 and cost(6.) == 0)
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
