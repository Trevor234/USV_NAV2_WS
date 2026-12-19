"""Exercise the navigation-only CUDA stack with a stationary synthetic boat.

Run after sourcing real_boat_env.sh. No MAVROS, hardware driver or FCU bridge
is launched. Each test case has its own local DDS domain.
"""

from collections import defaultdict
import ctypes
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[3]
DOMAINS = {'reference': 183, 'mission': 184, 'shore': 185}


def _require_pipeline():
    packages = pytest.importorskip('ament_index_python.packages')
    pytest.importorskip('sensor_msgs_py.point_cloud2')
    pytest.importorskip('tf2_ros')
    if not shutil.which('ros2'):
        pytest.skip('ROS 2 launch tools unavailable')
    required = {
        'nav2_controller': 'controller_server',
        'nav2_planner': 'planner_server',
        'nav2_collision_monitor': 'collision_monitor',
        'nav2_lifecycle_manager': 'lifecycle_manager',
        'usv_nav2_bringup': 'stamped_velocity_smoother',
        'usv_navigation': 'rolling_mppi',
    }
    try:
        for package, executable in required.items():
            prefix = Path(packages.get_package_prefix(package))
            if not (prefix / 'lib' / package / executable).is_file():
                pytest.skip(f'{package}/{executable} is not built')
        prefix = Path(packages.get_package_prefix('usv_mppi_cuda'))
    except packages.PackageNotFoundError as exc:
        pytest.skip(f'Optional MPPI stack unavailable. Source real_boat_env.sh. {exc}')
    water = ROOT / 'mppi_ws/install/usv_perception/lib/usv_perception/water_cloud_filter_node'
    if not water.is_file():
        pytest.skip('Optional MPPI water filter is not built')
    try:
        # A CPU-only build exports no CUDA runtime symbols.
        plugin = ctypes.CDLL(str(prefix / 'lib/libusv_mppi_controller.so'))
        count = ctypes.c_int()
        if plugin.cudaGetDeviceCount(ctypes.byref(count)) != 0 or count.value < 1:
            pytest.skip('No usable CUDA device')
    except (AttributeError, OSError) as exc:
        pytest.skip(f'CUDA controller unavailable: {exc}')


@pytest.fixture
def pipeline(tmp_path, monkeypatch, request):
    """Bring up only the software navigation launch in an unused local domain."""
    _require_pipeline()
    rclpy = pytest.importorskip('rclpy')
    domain = DOMAINS[request.param]
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    monkeypatch.setenv('USV_PROJECT_ROOT', str(ROOT))
    for key in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY'):
        monkeypatch.delenv(key, raising=False)

    mission = request.param if request.param in ('mission', 'shore') else None
    args = ['--ros-args', '--params-file', str(
        ROOT / 'src/usv_navigation/config/geodetic_io_real.yaml'),
        '-p', 'geodetic_goal_planner:goal_source:=mission',
        '-p', 'geodetic_goal_planner:require_lio_tracking:=false',
        '-p', 'geodetic_goal_planner:execution_status_topic:=/usv/fcu_bridge/status',
        '-p', 'path_to_mpc_bridge:require_obstacle_cloud:=true',
        '-p', 'path_to_mpc_bridge:publish_profile:=false'] if mission else []
    nav_file = ROOT / 'src/usv_navigation/config/nav2_params_real.yaml'
    if mission == 'shore':
        from usv_navigation.geodesy import lat_lon_to_utm, utm_to_lat_lon
        from usv_navigation.shore_config import enable_shore_layer
        e, n, zone, north = lat_lon_to_utm(30., 117.)
        corners = [(10.1, -1.9), (13.9, -1.9), (13.9, 1.9), (10.1, 1.9), (10.1, -1.9)]
        ring = [utm_to_lat_lon(e+x, n+y, zone, north)[::-1] for x, y in corners]
        chart = tmp_path / 'synthetic.geojson'
        chart.write_text(json.dumps({'type': 'FeatureCollection', 'features': [
            {'type': 'Feature', 'properties': {},
             'geometry': {'type': 'Polygon', 'coordinates': [ring]}}]}))
        args.extend(['-p', f'geodetic_goal_planner:shore_map:={chart}'])
        config = yaml.safe_load(nav_file.read_text())
        enable_shore_layer(config)
        nav_file = tmp_path / 'with_shore.yaml'
        nav_file.write_text(yaml.safe_dump(config))
    rclpy.init(args=args, domain_id=domain)
    context = rclpy.get_default_context()
    inputs = []
    node = rclpy.create_node('mppi_pipeline_probe', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    log = tmp_path / 'navigation.log'
    command = [
        'ros2', 'launch', 'usv_navigation', 'mppi_navigation.launch.py',
        f'params_file:={nav_file}',
        f'filter_config:={ROOT}/src/usv_cloud_filter/config/cloud_filter_params_real.yaml',
        'enable_dynamic_tracker:=false',
    ]
    child = None
    try:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if node.get_node_names() != [node.get_name()]:
                pytest.skip(f'ROS domain {domain} is occupied')
        if mission:
            from usv_navigation.geodetic_goal_planner import GeodeticGoalPlanner
            from usv_navigation.mavros_adapter import MavrosAdapter
            from usv_navigation.path_to_mpc_bridge import PathToMpcBridge
            from usv_navigation.target_waypoints_to_goals import TargetWaypointsToGoals
            for kind in (MavrosAdapter, TargetWaypointsToGoals,
                         GeodeticGoalPlanner, PathToMpcBridge):
                inputs.append(kind())
                executor.add_node(inputs[-1])
        with log.open('w') as stream:
            child = subprocess.Popen(command, cwd=tmp_path, start_new_session=True,
                                     stdout=stream, stderr=subprocess.STDOUT)
        yield node, executor, child, log, mission
    finally:
        if child is not None:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=5)
        executor.shutdown()
        for source in inputs:
            source.destroy_node()
        node.destroy_node()
        # Release the default context so the next case can select its own DDS domain.
        rclpy.try_shutdown()


@pytest.mark.parametrize('pipeline', ['reference', 'mission', 'shore'], indirect=True)
def test_mppi_cuda_replan_collision_and_cancel(pipeline):
    """Verify CUDA solving, Nav2 preemption, scan stopping and final cancellation."""
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
    from lifecycle_msgs.msg import State, TransitionEvent
    from nav_msgs.msg import Odometry, Path as NavPath
    from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
    from sensor_msgs.msg import Imu, LaserScan, PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Empty, Header, String
    from tf2_ros import StaticTransformBroadcaster

    node, executor, child, log, mission = pipeline
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tf = StaticTransformBroadcaster(node)
    # The boat remains level and stationary. Model the actual L1 offset and yaw
    # so the safety scan must undo the mounting transform to see a bow obstacle.
    mounting = ROOT / 'src/my_mapping_launcher/config/sensor_mounting_real.yaml'
    mount = yaml.safe_load(mounting.read_text())
    yaw = math.radians(mount['lidar']['rpy_deg'][2])
    dx, dy, _ = mount['lidar']['xyz_m']
    dz = mount['lidar_in_imu']['xyz_m'][2]
    sensor = TransformStamped(header=Header(frame_id='base_hull'), child_frame_id='unilidar_lidar')
    offset = sensor.transform.translation
    offset.x, offset.y, offset.z = dx, dy, dz
    sensor.transform.rotation.z = math.sin(yaw / 2)
    sensor.transform.rotation.w = math.cos(yaw / 2)
    tf.sendTransform([sensor] + [
        TransformStamped(header=Header(frame_id=parent), child_frame_id=child_frame)
        for parent, child_frame in [('camera_init', 'base_link'), ('base_link', 'base_hull'),
                                    ('base_link', 'base_stabilized')]])

    def lidar_axes(points):
        return [((x - dx) * math.cos(yaw) + (y - dy) * math.sin(yaw),
                 (y - dy) * math.cos(yaw) - (x - dx) * math.sin(yaw), z - dz)
                for x, y, z in points]

    imu = node.create_publisher(Imu, '/mavros/imu/data', 1)
    odom = node.create_publisher(Odometry, '/odometry/filtered', 1)
    raw = node.create_publisher(PointCloud2, '/usv/raw_obstacle_cloud', 1)
    lidar = node.create_publisher(PointCloud2, '/unilidar/cloud', 1)
    reference = None if mission else node.create_publisher(NavPath, '/path/reference', 1)
    cancel = node.create_publisher(Empty, '/cancel_navigation', 1)
    interrupted = set()
    clear_points = [(15.1, 3.1, 0.4), (15.11, 3.1, 0.4)]
    stop_points = [(x, y, 0.4) for x in (0.8, 0.81) for y in (-0.1, 0.1)]
    clear_scan, stop_scan = lidar_axes(clear_points), lidar_axes(stop_points)
    blocked = False

    def sensors():
        stamp = node.get_clock().now().to_msg()
        if 'imu' not in interrupted:
            imu.publish(Imu(header=Header(stamp=stamp, frame_id='base_link')))
        if 'odom' not in interrupted:
            odom.publish(Odometry(header=Header(stamp=stamp, frame_id='camera_init'),
                                  child_frame_id='base_link'))
        # Hold both costmaps clear; only the collision monitor sees the near obstacle.
        if 'cloud' not in interrupted:
            raw.publish(create_cloud_xyz32(
                Header(stamp=stamp, frame_id='base_link'), clear_points))
        if 'scan' not in interrupted:
            lidar.publish(create_cloud_xyz32(Header(stamp=stamp, frame_id='unilidar_lidar'),
                                             stop_scan if blocked else clear_scan))

    node.create_timer(0.05, sensors)
    commands = defaultdict(list)
    statuses = []
    execution = []
    goals = {}
    scans = []
    for topic in ('nav', 'smoothed', 'checked', 'velocity'):
        node.create_subscription(TwistStamped, '/usv/rolling/' + topic, commands[topic].append, 10)
    node.create_subscription(String, '/usv/plan_execution',
                             lambda m: execution.append(json.loads(m.data)), latched)
    node.create_subscription(String, '/mppi/status',
                             lambda m: statuses.append(json.loads(m.data)), 5)
    node.create_subscription(LaserScan, '/perception/scan', lambda m: scans.append(min(m.ranges)),
                             qos_profile_sensor_data)
    node.create_subscription(
        GoalStatusArray, '/usv/rolling/follow_path/_action/status',
        lambda m: goals.update((bytes(s.goal_info.goal_id.uuid), s.status)
                               for s in m.status_list), latched)

    def wait_for(condition, label, timeout=2.5):
        deadline = time.monotonic() + timeout
        while child.poll() is None and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.03)
            if condition():
                return
        counts = {topic: len(msgs) for topic, msgs in commands.items()}
        pytest.fail(f'{label}: goals={goals} status={statuses[-1:]} scans={scans[-3:]} '
                    f'counts={counts}\n{log.read_text(errors="replace")[-4800:]}')

    lifecycle = []
    node.create_subscription(TransitionEvent, '/collision_monitor/transition_event',
                             lambda m: lifecycle.append(m.goal_state.id), 10)
    wait_for(lambda: lifecycle[-1:] == [State.PRIMARY_STATE_ACTIVE] and scans and
             (mission or reference.get_subscription_count()) and
             cancel.get_subscription_count() and
             commands['velocity'], 'Nav2 activation', 35.0)
    assert node.count_subscribers('/usv/rolling/velocity') == 1
    assert node.count_publishers('/point_lio/tracking_status') == 0
    assert node.count_subscribers('/point_lio/tracking_status') == 0

    if mission:
        _exercise_mission(node, tf, latched, wait_for, commands['velocity'], statuses,
                          execution, interrupted, mission == 'shore')
        return

    def send_path(slope):
        header = Header(stamp=node.get_clock().now().to_msg(), frame_id='camera_init')
        path = NavPath(header=header)
        for i in range(33):
            point = PoseStamped(header=header)
            point.pose.position.x = i * 0.25
            point.pose.position.y = slope * point.pose.position.x
            point.pose.orientation.z = math.sin(math.atan(slope) / 2)
            point.pose.orientation.w = math.cos(math.atan(slope) / 2)
            path.poses.append(point)
        reference.publish(path)
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    velocity = commands['velocity']
    send_path(0.0)
    wait_for(lambda: len(goals) == 1 and statuses and
             all(seq and seq[-1].twist.linear.x > 0.02 for seq in commands.values()),
             'first command')
    assert statuses[-1]['backend'] == 'cuda'
    first = next(iter(goals))
    new_stamp = send_path(0.5)
    wait_for(lambda: len(goals) == 2 and goals[first] == GoalStatus.STATUS_ABORTED and
             GoalStatus.STATUS_EXECUTING in goals.values() and statuses[-1]['r_cmd'] > 0.02 and
             velocity[-1].twist.angular.z > 0.02, 'FollowPath preemption')
    wait_for(lambda: any(m['plan_stamp_ns'] == new_stamp and m['state'] == 'TRACKING'
                         for m in execution), 'feedback for replacement plan')
    second = next(key for key in goals if key != first)
    blocked = True
    wait_for(lambda: scans[-1] < 0.95 and commands['smoothed'][-1].twist.linear.x > 0 and
             commands['checked'][-1].twist.linear.x == 0.0 and velocity[-1].twist.linear.x == 0.0,
             'collision stop')
    blocked = False
    wait_for(lambda: scans[-1] > 5 and velocity[-1].twist.linear.x > 0.02, 'clear scan')
    cancel.publish(Empty())
    wait_for(lambda: goals[second] == GoalStatus.STATUS_CANCELED, 'goal cancellation')
    after = len(velocity)
    wait_for(lambda: len(velocity) >= after + 6, 'sustained zero output')
    assert all(v.twist.linear.x == v.twist.angular.z == 0 for v in velocity[after:])
    assert all(v.header.frame_id == 'base_link' and 0 <= v.twist.linear.x <= 0.8 and
               abs(v.twist.angular.z) <= 0.45 for v in velocity)
    # A cancel creates a new execution epoch. Require Nav2 feedback for
    # that goal before allowing positive velocity again.
    restart_stamp = send_path(0.0)
    wait_for(lambda: velocity[-1].twist.linear.x > 0.02 and any(
        m['plan_stamp_ns'] == restart_stamp and m['state'] == 'TRACKING' for m in execution),
        'fresh FollowPath feedback after cancellation')
    cancel.publish(Empty())
    wait_for(lambda: velocity[-1].twist.linear.x == 0., 'final cancel')


def _exercise_mission(node, tf, latched, wait_for, velocity, statuses, execution, interrupted,
                      shore):
    """Drive MAVROS waypoints through the metric planner, path bridge and real CUDA plugin."""
    from geometry_msgs.msg import TransformStamped
    from mavros_msgs.msg import Waypoint, WaypointList
    from nav_msgs.msg import Path as NavPath
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import Header, String

    from usv_navigation.geodesy import lat_lon_to_utm, utm_to_lat_lon

    lat, lon = 30.0, 117.0
    east, north, zone, hemisphere = lat_lon_to_utm(lat, lon)
    origin = TransformStamped(header=Header(frame_id='utm'), child_frame_id='camera_init')
    origin.transform.translation.x = east
    origin.transform.translation.y = north
    tf.sendTransform(origin)
    fix = node.create_publisher(NavSatFix, '/gps/fix', 5)
    position = NavSatFix(latitude=lat, longitude=lon,
                         status=NavSatStatus(status=NavSatStatus.STATUS_FIX))

    def publish_fix():
        position.header.stamp = node.get_clock().now().to_msg()
        fix.publish(position)

    node.create_timer(0.1, publish_fix)
    table = node.create_publisher(WaypointList, '/mavros/mission/waypoints', latched)
    routes, plans, paths = [], [], []
    node.create_subscription(
        String, '/gps/status', lambda m: routes.append(json.loads(m.data)), 10)
    node.create_subscription(String, '/usv/goal_status', lambda m: plans.append(m.data), 10)
    node.create_subscription(NavPath, '/path/reference', paths.append, 10)
    assert node.count_publishers('/path/reference') == 1

    def waypoint(x, y=0., heading=90.):
        la, lo = utm_to_lat_lon(east + x, north + y, zone, hemisphere)
        return Waypoint(frame=3, command=16, x_lat=la, y_long=lo, param4=heading)

    def tracked(mission_id, count):
        # Match the actual reference geometry to planner and controller feedback.
        # Appends retain the mission ID, so distinguish them by waypoint count.
        stamps = {m['plan_stamp_ns'] for m in execution if m['state'] == 'TRACKING'}
        refs = {}
        for path in paths:
            stamp = path.header.stamp.sec * 10**9 + path.header.stamp.nanosec
            if (path.header.frame_id == 'camera_init' and path.poses and stamp in stamps and any(
                    line.startswith('PLANNED') and f'route_stamp_ns={mission_id};' in line
                    and f'plan_stamp_ns={stamp};' in line and f'total={count};' in line
                    for line in plans)):
                refs[stamp] = path.poses[-1].pose.position
        return refs

    if shore:
        states = []
        node.create_subscription(String, '/usv/shore_status',
                                 lambda m: states.append(json.loads(m.data)), latched)
        table.publish(WaypointList(waypoints=[waypoint(0.), waypoint(24.)]))
        wait_for(lambda: states and states[-1]['state'] == 'READY',
                 'WGS84 static layer in global costmap', 10.)
        wait_for(lambda: routes and tracked(routes[-1]['mission_id_ns'], 1),
                 'CUDA MPPI follows detour', 10.)
        assert states[-1]['occupied'] == 64
        crosses = [p.pose.position for p in paths[-1].poses if 10. <= p.pose.position.x < 14.]
        assert crosses and all(abs(p.y) >= 2. for p in crosses)
        # A replacement ending inside the polygon must withdraw the detour.
        table.publish(WaypointList(waypoints=[waypoint(0.), waypoint(12.)]))
        wait_for(lambda: routes[-1]['mission_revision'] == 2 and not paths[-1].poses
                 and plans[-1].startswith('WAITING_MAP') and velocity[-1].twist.linear.x == 0.,
                 'target in exclusion cannot be executed', 6.)
        return

    mission = WaypointList(waypoints=[waypoint(0.), waypoint(12.)])
    table.publish(mission)
    wait_for(lambda: routes and routes[-1]['mission_revision'] == 1, 'read FC route', 5.)
    initial = routes[-1]['mission_id_ns']
    wait_for(lambda: tracked(initial, 1) and velocity[-1].twist.linear.x > 0.02,
             'mission via Hybrid A* to MPPI', 8.)
    assert statuses[-1]['backend'] == 'cuda'
    end = next(iter(tracked(initial, 1).values()))
    assert math.hypot(end.x - 12., end.y) < 0.5
    mission.current_seq = 1
    table.publish(mission)
    wait_for(lambda: routes[-1]['mission_observation'] == 'unchanged' and
             len(tracked(initial, 1)) >= 2, 'same route replanned without restarting', 6.)
    assert routes[-1]['mission_revision'] == 1

    mission.waypoints.append(waypoint(50., -15., 112.))
    table.publish(mission)
    wait_for(lambda: routes[-1]['mission_update'] == 'appended' and
             tracked(initial, 2) and velocity[-1].twist.linear.x > 0.02, 'append', 6.)
    assert routes[-1]['mission_id_ns'] == initial
    assert any('next_waypoint=0; total=2;' in m and 'local_horizon=1;' in m for m in plans)
    end = next(iter(tracked(initial, 2).values()))
    assert end.y < -3. and 24. < math.hypot(end.x, end.y) < 26.

    # Each dropout leaves all other data live and the mission in the planner.
    # Recovery requires a newly tracked reference, not reuse of the old goal.
    for source in ('cloud', 'imu', 'scan', 'odom'):
        before = len(execution)
        refs_before = len(paths)
        interrupted.add(source)
        wait_for(lambda: any(m['state'] == 'STOP_REQUESTED' for m in execution[before:]) and
                 velocity[-1].twist.linear.x == velocity[-1].twist.angular.z == 0.,
                 f'stop after losing {source}', 1.3)
        stopped = len(velocity)
        if source == 'cloud':
            wait_for(lambda: len(paths) > refs_before and not paths[-1].poses,
                     'cloud watchdog clears the reference independently of MPPI', 1.)
        wait_for(lambda: len(velocity) >= stopped + 8, f'sustained stop without {source}')
        assert all(v.twist.linear.x == v.twist.angular.z == 0. for v in velocity[stopped:])
        restored_at = node.get_clock().now().nanoseconds
        interrupted.remove(source)
        wait_for(lambda: max(tracked(initial, 2)) > restored_at and
                 velocity[-1].twist.linear.x > 0.02,
                 f'replan after {source} returns', 6.)

    mission.waypoints = [waypoint(0.), waypoint(12., 5., 67.), waypoint(50., 20., 67.)]
    table.publish(mission)
    wait_for(lambda: routes[-1]['mission_revision'] == 3 and
             routes[-1]['mission_id_ns'] != initial, 'route replacement', 5.)
    assert routes[-1]['mission_update'] == 'replaced'
    replacement = routes[-1]['mission_id_ns']
    wait_for(lambda: tracked(replacement, 2) and velocity[-1].twist.linear.x > 0.02
             and velocity[-1].twist.angular.z > 0.02,
             'new mission being tracked', 6.)
    end = next(iter(tracked(replacement, 2).values()))
    assert end.y > 8. and 24. < math.hypot(end.x, end.y) < 26.
    table.publish(WaypointList())
    wait_for(lambda: routes[-1]['mission_update'] == 'cleared' and not paths[-1].poses and
             velocity[-1].twist.linear.x == 0., 'empty mission stops execution', 5.)
    stopped = len(velocity)
    wait_for(lambda: len(velocity) >= stopped + 6, 'zero after clearing')
    assert all(v.twist.linear.x == v.twist.angular.z == 0. for v in velocity[stopped:])
    assert all(v.header.frame_id == 'base_link' and 0 <= v.twist.linear.x <= 0.8 and
               abs(v.twist.angular.z) <= 0.45 for v in velocity)
