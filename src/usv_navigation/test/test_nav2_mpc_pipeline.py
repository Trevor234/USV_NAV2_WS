"""Plan around a synthetic obstacle using the installed Nav2 planner."""

import os
import copy
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path as NavPath
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Empty, Header
from tf2_ros import StaticTransformBroadcaster
import yaml

from usv_navigation.boat_addons import mppi_parameters

from usv_navigation.geodetic_goal_planner import GeodeticGoalPlanner
from usv_navigation.path_to_mpc_bridge import PathToMpcBridge


@pytest.mark.parametrize('far_route', [False, True])
def test_real_nav2_obstacle_plan_is_forwarded_and_cancelled(tmp_path, far_route):
    rclpy.init(domain_id=193)
    executor = SingleThreadedExecutor()
    io = Node('nav2_pipeline_test')
    planner = GeodeticGoalPlanner()
    bridge = PathToMpcBridge()
    # The process startup interval is unrelated to a planner request timeout.
    planner._server_timeout = 5.0
    planner._horizon = 25.0
    for node in (io, planner, bridge):
        executor.add_node(node)
    broadcaster = StaticTransformBroadcaster(io)
    transform = TransformStamped()
    transform.header.frame_id = 'camera_init'
    transform.child_frame_id = 'base_link'
    transform.transform.rotation.w = 1.0
    broadcaster.sendTransform(transform)
    cloud_pub = io.create_publisher(
        PointCloud2, '/usv/raw_obstacle_cloud', qos_profile_sensor_data)
    odom_pub = io.create_publisher(Odometry, '/odometry/filtered', qos_profile_sensor_data)
    cancel_pub = io.create_publisher(Empty, '/cancel_navigation', 10)
    paths = []
    io.create_subscription(NavPath, '/path/reference', paths.append, 10)
    params = Path(__file__).resolve().parents[1] / 'config/nav2_params_real.yaml'
    if far_route:
        root = Path(__file__).resolve().parents[3]
        real, _ = mppi_parameters(
            params, root / 'src/usv_cloud_filter/config/cloud_filter_params_real.yaml',
            root / 'mppi_ws/src/usv_nav2_bringup/config')
        params = tmp_path / 'nav2_hybrid.yaml'
        params.write_text(yaml.safe_dump(real))
        bridge._profile_pub = None
    commands = [
        [str(Path(get_package_prefix('nav2_planner')) / 'lib/nav2_planner/planner_server'),
         '--ros-args', '--params-file', str(params), '-r', 'plan:=/nav2/planner_plan'],
        [str(Path(get_package_prefix('nav2_lifecycle_manager')) /
             'lib/nav2_lifecycle_manager/lifecycle_manager'), '--ros-args',
         '-p', 'autostart:=true', '-p', 'node_names:=[planner_server]'],
    ]
    env = dict(os.environ, ROS_DOMAIN_ID='193')
    processes = []
    logs = []
    for index, command in enumerate(commands):
        log = (tmp_path / f'nav2_{index}.log').open('w+')
        logs.append(log)
        processes.append(subprocess.Popen(
            command, env=env, stdout=log, stderr=subprocess.STDOUT))
    points = [(10.0 + dx * 0.2, dy * 0.2, 0.5)
              for dx in range(-5, 6) for dy in range(-5, 6)]

    if far_route:
        # Beyond the planning horizon. Test both height limits and distinguish
        # an unobserved distant shore from a ray-confirmed clear cell.
        points.extend([(30.2, 3.2, -0.05), (32.2, -4.2, 3.1), (40.2, 9.2, 1.0)])

    def spin_sensors():
        now = io.get_clock().now().to_msg()
        cloud_pub.publish(create_cloud_xyz32(
            Header(stamp=now, frame_id='base_link'), points))
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'camera_init'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.0
        odom_pub.publish(odom)
        executor.spin_once(timeout_sec=0.05)

    try:
        deadline = time.monotonic() + 20.0
        while not planner._client.server_is_ready() and time.monotonic() < deadline:
            spin_sensors()
        assert planner._client.server_is_ready(), 'Nav2 planner did not activate'
        # Let the active costmap integrate the synthetic obstacle before planning.
        warmup = time.monotonic() + 1.5
        while time.monotonic() < warmup:
            spin_sensors()
        goal = PoseStamped()
        goal.header.frame_id = 'camera_init'
        goal.header.stamp = io.get_clock().now().to_msg()
        goal.pose.position.x = 20.0
        goal.pose.orientation.w = 1.0
        if far_route:
            distant = copy.deepcopy(goal)
            distant.pose.position.x = 200.0
            last = copy.deepcopy(goal)
            last.pose.position.x = 300.0
            planner._accept_route([goal, distant, last], 'multi-goal')
        else:
            planner._on_goal(goal)
        deadline = time.monotonic() + 12.0
        while not any(p.poses for p in paths) and time.monotonic() < deadline:
            spin_sensors()
        valid = [p for p in paths if p.poses]
        if not valid:
            pytest.fail('No forwarded Nav2 path: ' + '\n'.join(
                p.read_text()[-3000:] for p in tmp_path.glob('nav2_*.log')))
        route = valid[-1]
        assert route.header.frame_id == 'camera_init'
        assert route.poses[-1].pose.position.x == pytest.approx(
            25.0 if far_route else 20.0, abs=0.5)
        if far_route:
            assert len(planner._route) == 3
            assert planner._route[-1].pose.position.x == 300.0
            assert max(p.pose.position.x for p in route.poses) < 50.0
            grid = planner._costmap

            def cost(x, y):
                info = grid.info
                cx = int((x - info.origin.position.x) / info.resolution)
                cy = int((y - info.origin.position.y) / info.resolution)
                return grid.data[cy * info.width + cx]

            assert cost(30.2, 3.2) == 100
            assert cost(32.2, -4.2) == 100
            assert cost(40.2, 9.2) == -1
            # The same mission keeps its progress while a new path is sent.
            deadline = time.monotonic() + 5.0
            while planner._plan_sequence < 2 and time.monotonic() < deadline:
                spin_sensors()
            assert planner._plan_sequence >= 2 and planner._next_waypoint == 0
        assert max(abs(p.pose.position.y) for p in route.poses) > 1.0
        assert io.count_publishers('/path/reference') == 1
        paths.clear()
        deadline = time.monotonic() + 3.0
        while (not paths or paths[-1].poses) and time.monotonic() < deadline:
            cancel_pub.publish(Empty())
            spin_sensors()
        assert paths and not paths[-1].poses
        # A late server result must not recreate a cancelled execution path.
        paths.clear()
        until = time.monotonic() + 0.5
        while time.monotonic() < until:
            spin_sensors()
        assert not any(p.poses for p in paths)
    finally:
        for process in processes:
            process.terminate()
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        for log in logs:
            log.close()
        executor.shutdown()
        for node in (bridge, planner, io):
            node.destroy_node()
        rclpy.shutdown()
