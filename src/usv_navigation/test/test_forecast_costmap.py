"""Exercise forecast decay on the real rolling Nav2 costmap without a controller."""

import math
from pathlib import Path
from runpy import run_path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.msg import Costmap
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from usv_navigation.fresh_forecast import FreshForecast
from usv_navigation.shore_config import enable_forecast_layer
from usv_navigation.waterline import configure_obstacle_layer, WORLD_Z_GUARD
import yaml


def test_forecast(tmp_path, monkeypatch):
    """Forecast decay and freshness leave measured obstacles intact."""
    bringup = Path(__file__).resolve().parents[2] / 'usv_nav2_bringup'
    merge = run_path(str(bringup / 'launch/nav2_stack.launch.py'))['merge']
    params = yaml.safe_load((bringup / 'config/nav2_params_base.yaml').read_text())
    merge(params, yaml.safe_load((bringup / 'config/nav2_params_real_safe.yaml').read_text()))
    enable_forecast_layer(params)
    for name in ('local_costmap', 'global_costmap'):
        layers = params[name][name]['ros__parameters']
        configure_obstacle_layer(layers['obstacle_layer'])
        assert layers['plugins'] == ['obstacle_layer', 'forecast_layer', 'inflation_layer']
        forecast = layers['forecast_layer']
        assert forecast['plugin'] == 'nav2_costmap_2d::PluginContainerLayer'
        assert forecast['combination_method'] == 1
        assert forecast['dynamic_map']['map_topic'] == '/usv/dynamic_obstacle_map_fresh'
        assert layers['obstacle_layer']['scan']['clearing']
        assert layers['obstacle_layer']['cloud']['marking']
    grid = params['global_costmap']['global_costmap']['ros__parameters']
    # Inspect every update on costmap_raw without reconstructing incremental patches.
    grid['always_send_full_costmap'] = True
    config = tmp_path / 'forecast.yaml'
    config.write_text(yaml.safe_dump(params))
    binary = Path(get_package_prefix('nav2_planner')) / 'lib/nav2_planner/planner_server'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', '188')
    overrides = {'map_resolution': grid['resolution'], **WORLD_Z_GUARD}
    args = ['--ros-args']
    for key, value in overrides.items():
        args.extend(['-p', f'fresh_forecast:{key}:={value}'])
    rclpy.init(args=args, domain_id=188)
    node = rclpy.create_node('forecast_costmap_test')
    relay = FreshForecast()
    assert relay.get_parameter('map_resolution').value == grid['resolution']
    executor = SingleThreadedExecutor()
    executor.add_node(relay)
    executor.add_node(node)
    live = node.create_publisher(PointCloud2, '/perception/obstacles_cloud', qos_profile_sensor_data)
    pred = node.create_publisher(PointCloud2, '/usv/dynamic_obstacle_cloud', qos_profile_sensor_data)
    active = False
    replay = None
    saved = None
    tf = TransformBroadcaster(node)
    state = node.create_client(ChangeState, '/planner_server/change_state')
    grids = []
    node.create_subscription(Costmap, '/global_costmap/costmap_raw', grids.append, 1)

    centre = grid['resolution'] / 2.
    measured, predicted = 6., 9.

    def sensors():
        nonlocal saved
        stamp = node.get_clock().now().to_msg()
        pose = TransformStamped(header=Header(frame_id='map', stamp=stamp),
                                child_frame_id='base_link')
        pose.transform.translation.x = centre
        pose.transform.translation.y = centre
        pose.transform.rotation.w = 1.
        level = TransformStamped(header=Header(frame_id='base_link', stamp=stamp),
                                 child_frame_id='base_stabilized')
        level.transform.rotation.w = 1.
        tf.sendTransform([pose, level])
        header = Header(frame_id='base_stabilized', stamp=stamp)
        live.publish(create_cloud_xyz32(header, [(measured, 0., 0.5)]))
        if active:
            saved = create_cloud_xyz32(header, [(predicted, 0., 0.5), (measured, 0., 0.5)])
            pred.publish(saved)
        elif replay is not None:
            pred.publish(replay)

    node.create_timer(0.05, sensors)

    def cost(distance):
        if not grids:
            return None
        meta = grids[-1].metadata
        i = math.floor((centre + distance - meta.origin.position.x) / meta.resolution)
        j = math.floor((centre - meta.origin.position.y) / meta.resolution)
        if 0 <= i < meta.size_x and 0 <= j < meta.size_y:
            return grids[-1].data[j * meta.size_x + i]
        return None

    log = tmp_path / 'planner.log'

    def wait(ready, timeout=10.):
        deadline = time.monotonic() + timeout
        while not ready():
            assert process.poll() is None and time.monotonic() < deadline, log.read_text()[-2500:]
            executor.spin_once(timeout_sec=0.05)

    with log.open('w') as stream:
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config)],
                                   stdout=stream, stderr=subprocess.STDOUT)
    try:
        wait(state.service_is_ready)
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            change = state.call_async(ChangeState.Request(transition=Transition(id=step)))
            wait(change.done, 20.)
            assert change.result().success, log.read_text()[-2500:]
        wait(lambda: cost(measured) == 254 and cost(predicted) == 0)
        active = True
        wait(lambda: cost(measured) == cost(predicted) == 254)
        active = False
        wait(lambda: cost(predicted) == 0)
        assert cost(measured) == 254
        replay = saved
        before_replay = len(grids)
        deadline = time.monotonic() + 4.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            assert cost(predicted) == 0, 'old stamped forecast replay renewed the cell'
            assert cost(measured) == 254
        assert len(grids) > before_replay
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        executor.shutdown()
        relay.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
