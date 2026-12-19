"""Exercise the real rolling Nav2 costmap and Smac planner without a controller."""

import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from usv_navigation.shore_config import enable_shore_layer
import yaml


def test_shore_survives_clearing_and_rolling_window(tmp_path, monkeypatch):
    """A static barrier survives a clearing ray and a full trip out of the window."""
    config = Path(__file__).resolve().parents[1] / 'config/nav2_params_real.yaml'
    params = yaml.safe_load(config.read_text())
    enable_shore_layer(params)
    config = tmp_path / 'shore.yaml'
    config.write_text(yaml.safe_dump(params))
    binary = Path(get_package_prefix('nav2_planner')) / 'lib/nav2_planner/planner_server'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', '189')
    rclpy.init(args=[], domain_id=189)
    node = rclpy.create_node('shore_costmap_test')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    shore = node.create_publisher(OccupancyGrid, '/usv/shore_map', latched)
    live = node.create_publisher(PointCloud2, '/usv/raw_obstacle_cloud', qos_profile_sensor_data)
    tf = TransformBroadcaster(node)
    state = node.create_client(ChangeState, '/planner_server/change_state')
    planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    grids = []
    node.create_subscription(Costmap, '/global_costmap/costmap_raw', grids.append, 1)

    # Publish just once, before the static layer subscribes. A 4 m square
    # blocks the direct path. An isolated shore cell lies beyond all rays.
    mask = OccupancyGrid(
        header=Header(frame_id='camera_init', stamp=node.get_clock().now().to_msg()))
    mask.info.width = mask.info.height = 80
    mask.info.resolution = 0.5
    mask.info.origin.position.y = -20.
    mask.info.origin.orientation.w = 1.
    mask.data = [-1] * (80 * 80)
    for j in range(36, 44):
        for i in range(20, 28):
            mask.data[j * 80 + i] = 100
    mask.data[62 * 80 + 24] = 100
    shore.publish(mask)

    boat_x, hit_x = 0.25, 6.

    def sensors():
        stamp = node.get_clock().now().to_msg()
        pose = TransformStamped(header=Header(frame_id='camera_init', stamp=stamp),
                                child_frame_id='base_link')
        pose.transform.translation.x = boat_x
        pose.transform.translation.y = 0.25
        pose.transform.rotation.w = 1.
        tf.sendTransform(pose)
        live.publish(create_cloud_xyz32(Header(frame_id='base_link', stamp=stamp),
                                        [(hit_x, 0., 0.5)]))

    node.create_timer(0.05, sensors)

    def cost(x, y):
        if not grids:
            return None
        meta = grids[-1].metadata
        i = math.floor((x - meta.origin.position.x) / meta.resolution)
        j = math.floor((y - meta.origin.position.y) / meta.resolution)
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
        wait(lambda: cost(6.25, 0.25) == 254 and cost(12.25, 11.25) == 254)
        assert grids[-1].header.frame_id == 'camera_init'
        assert cost(20.25, 11.25) == 255
        assert cost(12.25, 0.25) == 254
        # A ray now clears the former live hit and crosses the whole barrier.
        hit_x = 30.
        wait(lambda: cost(30.25, 0.25) == 254 and cost(6.25, 0.25) == 0)
        assert cost(12.25, 0.25) == 254

        wait(planner.server_is_ready)
        goal = ComputePathToPose.Goal(planner_id='GridBased')
        goal.goal.header.frame_id = 'camera_init'
        goal.goal.pose.position.x = 24.25
        goal.goal.pose.position.y = 0.25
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

        boat_x = 120.25
        wait(lambda: cost(150.25, 0.25) == 254 and cost(12.25, 0.25) is None)
        assert cost(132.25, 0.25) == 0
        boat_x = 0.25
        wait(lambda: cost(30.25, 0.25) == 254)
        assert cost(12.25, 0.25) == cost(12.25, 11.25) == 254
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
