"""Exercise the real rolling Nav2 costmap and Smac planner without a controller."""

import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.msg import Costmap
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from usv_navigation.fresh_forecast import FreshForecast
import yaml


def test_forecast(tmp_path, monkeypatch):
    """Forecast decay and freshness leave measured obstacles intact."""
    config = Path(__file__).resolve().parents[1] / 'config/nav2_params_real.yaml'
    params = yaml.safe_load(config.read_text())
    for name in ('local_costmap', 'global_costmap'):
        layers = params[name][name]['ros__parameters']
        forecast = layers['forecast_layer']
        assert forecast['plugin'] == 'nav2_costmap_2d::PluginContainerLayer'
        assert forecast['combination_method'] == 1
        assert forecast['dynamic_map']['map_topic'] == '/usv/dynamic_obstacle_map_fresh'
        assert layers['obstacle_layer']['lidar_cloud']['clearing']
    config = tmp_path / 'shore.yaml'
    config.write_text(yaml.safe_dump(params))
    binary = Path(get_package_prefix('nav2_planner')) / 'lib/nav2_planner/planner_server'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', '189')
    rclpy.init(args=[], domain_id=189)
    node = rclpy.create_node('shore_costmap_test')
    relay = FreshForecast()
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(relay)
    executor.add_node(node)
    live = node.create_publisher(PointCloud2, '/usv/raw_obstacle_cloud', qos_profile_sensor_data)
    pred = node.create_publisher(PointCloud2, '/usv/dynamic_obstacle_cloud', qos_profile_sensor_data)
    active = False
    replay = None
    saved = None
    tf = TransformBroadcaster(node)
    state = node.create_client(ChangeState, '/planner_server/change_state')
    grids = []
    node.create_subscription(Costmap, '/global_costmap/costmap_raw', grids.append, 1)

    boat_x, hit_x = 0.25, 6.

    def sensors():
        nonlocal saved
        stamp = node.get_clock().now().to_msg()
        pose = TransformStamped(header=Header(frame_id='map', stamp=stamp),
                                child_frame_id='base_link')
        pose.transform.translation.x = boat_x
        pose.transform.translation.y = 0.25
        pose.transform.rotation.w = 1.
        tf.sendTransform(pose)
        live.publish(create_cloud_xyz32(Header(frame_id='base_link', stamp=stamp),
                                        [(hit_x, 0., 0.5)]))
        if active:
            saved = create_cloud_xyz32(Header(frame_id='base_link', stamp=stamp), [(9., 0., 0.5), (6., 0., 0.5)])
            pred.publish(saved)
        elif replay is not None:
            pred.publish(replay)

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
            executor.spin_once( timeout_sec=0.05)

    with log.open('w') as stream:
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config)],
                                   stdout=stream, stderr=subprocess.STDOUT)
    try:
        wait(state.service_is_ready)
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            change = state.call_async(ChangeState.Request(transition=Transition(id=step)))
            wait(change.done, 20.)
            assert change.result().success, log.read_text()[-2500:]
        active = True
        wait(lambda: cost(6.25, 0.25) == cost(9.25, 0.25) == 254)
        print('PASS forecast marks and cannot clear coincident measured obstacle',flush=True)
        active = False
        wait(lambda: cost(9.25, 0.25) != 254)
        assert cost(6.25, 0.25) == 254
        print('PASS forecast-only cell expires and measured cell remains',flush=True)
        replay = saved
        deadline = time.monotonic() + 4.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            assert cost(9.25,0.25) != 254, 'old stamped forecast replay renewed the cell'
        print('PASS stale replay does not renew forecast',flush=True)
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        relay.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
