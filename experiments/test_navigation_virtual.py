#!/usr/bin/env python3
"""Run the repository's geodetic/Nav2/MPC chain in a hardware-free world."""

import argparse
from collections import Counter
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from mavros_msgs.msg import OverrideRCIn
from nav2_msgs.action import ComputePathThroughPoses
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Float64MultiArray, Header, String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener
import yaml

from usv_navigation.bench_inputs import BenchInputs
from usv_navigation.geodesy import yaw_to_quaternion
from usv_navigation.geodetic_goal_planner import GeodeticGoalPlanner
from usv_navigation.geodetic_path_publisher import GeodeticPathPublisher
from usv_navigation.path_to_mpc_bridge import PathToMpcBridge
from usv_navigation.target_waypoints_to_goals import TargetWaypointsToGoals
from usv_navigation.virtual_boat import VirtualBoat, hull_hits_box, pwm_to_thrust


ROOT = Path(__file__).resolve().parents[1]
BOX = (9.0, 11.0, -1.0, 1.0)
GOAL = (20.0, 0.0)


class VirtualWorld(Node):
    """Simulate test RC actuation and publish a known virtual obstacle field."""

    def __init__(self, vehicle, control, hull):
        super().__init__('virtual_navigation_world')
        self.model = VirtualBoat(vehicle)
        self.control, self.hull = control, hull
        self.thrust = np.zeros(2)
        self.last_command = 0.0
        self.last_step = time.monotonic()
        self.started = self.last_step
        self.counts = Counter()
        self.first_plan = []
        self.latest_plan = []
        self.trace = []
        self.solver_times = []
        self.status = {}
        self.goal_status = ''
        self.collision = False
        self.valid_controls = 0
        self.profile_synced = False
        self.solved = 0
        self.solver_failures = 0
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.source_pub = self.create_publisher(Odometry, '/aft_mapped_to_init', 10)
        self.imu_pub = self.create_publisher(Imu, '/bench/imu', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/usv/raw_obstacle_cloud', 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        sensor = TransformStamped()
        sensor.header.stamp = self.get_clock().now().to_msg()
        sensor.header.frame_id, sensor.child_frame_id = 'base_link', 'gps_link'
        sensor.transform.rotation.w = 1.0
        self.static_tf.sendTransform(sensor)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(OverrideRCIn, '/bench/control/rc_override', self._rc, 10)
        self.create_subscription(String, '/mpc/status', self._status, 10)
        self.create_subscription(String, '/usv/goal_status', self._goal_status, 10)
        self.create_subscription(NavPath, '/path/reference', self._plan, 10)
        self.create_subscription(Float64MultiArray, '/path/reference_profile',
                                 lambda _: self.counts.update(['profile']), 10)
        self.create_subscription(NavPath, '/mpc/predicted_trajectory',
                                 lambda _: self.counts.update(['prediction']), 10)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 lambda _: self.counts.update(['costmap']),
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self._step)
        self.create_timer(0.2, self._cloud)

    def _rc(self, msg):
        self.thrust = pwm_to_thrust(msg.channels, self.control)
        self.last_command = time.monotonic()
        self.counts['rc'] += 1
        self.valid_controls += int(np.linalg.norm(self.thrust) > 0.1)

    def _status(self, msg):
        self.status = json.loads(msg.data)
        self.counts['mpc_status'] += 1
        if self.status.get('state') in ('ACTIVE', 'HOLD'):
            self.solved += int(self.status.get('success', False))
            self.solver_failures += int(not self.status.get('success', False))
            self.solver_times.append(self.status.get('solve_time_ms', 0.0))
            self.profile_synced |= self.status.get('profile_synced', False)

    def _goal_status(self, msg):
        self.goal_status = msg.data
        self.counts['goal_status'] += 1

    def _plan(self, msg):
        if not msg.poses:
            return
        self.counts['reference'] += 1
        self.latest_plan = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]
        if not self.first_plan:
            self.first_plan = self.latest_plan

    def _step(self):
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self.last_step))
        self.last_step = now
        force = self.thrust if now - self.last_command < 0.7 else np.zeros(2)
        self.model.advance(force, dt)
        x, y, yaw, u, v, r = self.model.state
        self.collision |= hull_hits_box(self.model.state, self.hull, BOX)
        self.trace.append([now - self.started, x, y, yaw, u, v, r, *force])
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header = Header(stamp=stamp, frame_id='camera_init')
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = float(x), float(y)
        odom.pose.pose.orientation = yaw_to_quaternion(float(yaw))
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = float(u), float(v)
        odom.twist.twist.angular.z = float(r)
        self.odom_pub.publish(odom)
        self.source_pub.publish(odom)
        transform = TransformStamped()
        transform.header, transform.child_frame_id = odom.header, 'base_link'
        transform.transform.translation.x, transform.transform.translation.y = float(x), float(y)
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(transform)
        imu = Imu()
        imu.header = Header(stamp=stamp, frame_id='base_link')
        imu.orientation = odom.pose.pose.orientation
        imu.angular_velocity.z, imu.linear_acceleration.z = float(r), 9.81
        self.imu_pub.publish(imu)

    def _cloud(self):
        x, y, yaw = self.model.state[:3]
        angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
        directions = np.column_stack([np.cos(angles + yaw), np.sin(angles + yaw)])
        safe_directions = np.where(abs(directions) < 1e-10, 1e-10, directions)

        def intersections(box):
            lower = (np.array([box[0], box[2]]) - [x, y]) / safe_directions
            upper = (np.array([box[1], box[3]]) - [x, y]) / safe_directions
            near = np.maximum(np.minimum(lower[:, 0], upper[:, 0]),
                              np.minimum(lower[:, 1], upper[:, 1]))
            far = np.minimum(np.maximum(lower[:, 0], upper[:, 0]),
                             np.maximum(lower[:, 1], upper[:, 1]))
            return near, far

        near, far = intersections(BOX)
        obstacle = np.where(far >= np.maximum(near, 0.0), np.maximum(near, 0.0), np.inf)
        _, boundary = intersections((-29.0, 29.0, -29.0, 29.0))
        distance = np.minimum(obstacle, boundary)
        points = np.column_stack([distance * np.cos(angles), distance * np.sin(angles),
                                  np.full(angles.size, 0.5)]).astype(np.float32)
        # This test validates planning/control, not LiDAR visibility: provide
        # the complete known box so unobserved back surfaces cannot explain a collision.
        gx, gy = np.meshgrid(np.linspace(BOX[0], BOX[1], 21),
                             np.linspace(BOX[2], BOX[3], 21))
        dx, dy = gx.ravel() - x, gy.ravel() - y
        known = np.column_stack([
            math.cos(yaw) * dx + math.sin(yaw) * dy,
            -math.sin(yaw) * dx + math.cos(yaw) * dy, np.full(dx.size, 0.5)])
        points = np.concatenate([points, known.astype(np.float32)])
        self.cloud_pub.publish(create_cloud_xyz32(
            Header(stamp=self.get_clock().now().to_msg(), frame_id='base_link'), points))
        self.counts['cloud'] += 1


def save_artifacts(output, world, report):
    """Keep machine-readable results and a standalone path/trajectory figure."""
    with (output / 'trajectory.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s', 'x', 'y', 'yaw', 'u', 'v', 'r', 'left_n', 'right_n'])
        writer.writerows(world.trace)
    report['first_reference_path'] = world.first_plan
    (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    figure, axes = plt.subplots(figsize=(10, 6))
    axes.add_patch(Rectangle((BOX[0], BOX[2]), BOX[1] - BOX[0], BOX[3] - BOX[2],
                             facecolor='tab:red', alpha=0.7, label='Virtual obstacle'))
    if world.first_plan:
        reference = np.asarray(world.first_plan)
        axes.plot(reference[:, 0], reference[:, 1], '--', label='First Nav2 reference')
    if world.trace:
        track = np.asarray(world.trace)
        axes.plot(track[:, 1], track[:, 2], label='Simulated boat trajectory')
    axes.scatter([0, GOAL[0]], [0, GOAL[1]], marker='x', color='black', label='Start / goal')
    axes.axis('equal')
    axes.grid(True)
    axes.set(xlabel='Local x (m)', ylabel='Local y (m)',
             title='Hardware-free matched-model test: ' + report['result'])
    axes.legend()
    figure.tight_layout()
    figure.savefig(output / 'trajectory.png', dpi=140)
    plt.close(figure)


def no_real_rc_interface(world):
    """Keep interrupted-run reporting safe after the ROS context shuts down."""
    if not rclpy.ok():
        return False
    return world.count_publishers('/mavros/rc/override') == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=180.0,
                        help='Total run deadline in seconds, including startup (default: 180)')
    parser.add_argument('--output', type=Path,
                        help='New output directory; defaults to .usv_logs/virtual_test_<time>')
    parser.add_argument('--rviz', action='store_true', help='Open the virtual-test RViz layout')
    parser.add_argument('--reference-offset', type=int,
                        help='Bench-only MPC lookahead override; default uses repository YAML')
    args = parser.parse_args()
    if args.timeout < 20.0:
        parser.error('--timeout must be at least 20 seconds')
    if args.reference_offset is not None and not 1 <= args.reference_offset <= 30:
        parser.error('--reference-offset must be between 1 and 30')
    if os.environ.get('ROS_DOMAIN_ID') != '211':
        parser.error('Use ./test_navigation.sh (isolated ROS_DOMAIN_ID=211)')
    output = (args.output or ROOT / '.usv_logs' /
              ('virtual_test_' + time.strftime('%Y%m%d_%H%M%S'))).resolve()
    output.mkdir(parents=True, exist_ok=False)
    print('Output: ' + str(output), flush=True)
    bringup = Path(get_package_share_directory('usv_bringup'))
    vehicle = yaml.safe_load((bringup / 'config/usv_params_B.yaml').read_text())[
        '/**']['ros__parameters']['vehicle']
    control_file = bringup / 'config/mpc_params_B.yaml'
    control = yaml.safe_load(control_file.read_text())['/**']['ros__parameters']
    navigation = ROOT / 'src/usv_navigation'
    params = yaml.safe_load((navigation / 'config/nav2_params_real.yaml').read_text())
    costmap = params['global_costmap']['global_costmap']['ros__parameters']
    costmap.update(resolution=0.25, width=60, height=60)
    costmap['obstacle_layer']['observation_sources'] = 'lidar_cloud'
    params_file = output / 'nav2.yaml'
    params_file.write_text(yaml.safe_dump(params))
    hull = json.loads(costmap['footprint'])
    node_params = yaml.safe_load((navigation / 'config/geodetic_io_real.yaml').read_text())
    node_params['bench_inputs'] = {'ros__parameters': {
        'goal_x': GOAL[0], 'goal_y': GOAL[1], 'goal_enabled': False,
        'odometry_source_label': 'synthetic Fossen model, not real LIO or GNSS'}}
    node_params['target_waypoints_to_goals']['ros__parameters'].update(
        waypoints_topic='/bench/target/geopath', gps_topic='/bench/gps/fix')
    node_params['geodetic_goal_planner']['ros__parameters'].update(
        server_timeout_s=6.0, require_execution_feedback=True, require_lio_tracking=False)
    node_params['path_to_mpc_bridge'] = {'ros__parameters': {
        'expected_frame': 'camera_init', 'publish_profile': True,
        'cruise_speed_mps': 0.7}}
    node_params['geodetic_path_publisher']['ros__parameters']['gps_topic'] = '/bench/gps/fix'
    python_params = output / 'inputs.yaml'
    python_params.write_text(yaml.safe_dump(node_params))

    processes, logs, nodes = [], [], []
    critical_processes = []
    executor = None
    world = None
    report = {'result': 'FAIL', 'synthetic': True, 'ros_domain_id': 211,
              'model': 'matched Fossen model; not hardware or independent physics validation',
              'goal': GOAL, 'obstacle_box': BOX, 'checks': {}, 'errors': [],
              'repository_reference_offset': control['reference_start_offset'],
              'bench_reference_offset_override': args.reference_offset}
    exit_code = 1

    def start(name, package, executable, arguments):
        binary = Path(get_package_prefix(package)) / 'lib' / package / executable
        log = (output / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(
            [str(binary), *arguments], stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        processes.append(process)
        if name != 'rviz':
            critical_processes.append((name, process))

    try:
        rclpy.init(args=['--ros-args', '--params-file', str(python_params)], domain_id=211)
        executor = SingleThreadedExecutor()
        world = VirtualWorld(vehicle, control, hull)
        inputs = BenchInputs()
        nodes = [world, inputs, TargetWaypointsToGoals(), GeodeticGoalPlanner(),
                 PathToMpcBridge(), GeodeticPathPublisher()]
        for node in nodes:
            executor.add_node(node)
            node.get_logger().set_level(rclpy.logging.LoggingSeverity.WARN)
        # Refuse an occupied test domain instead of joining another run.
        discovery_end = time.monotonic() + 1.0
        while time.monotonic() < discovery_end:
            executor.spin_once(timeout_sec=0.05)
        external = {'planner_server', 'mpc_controller_node', 'mavros', 'mavros_node'}
        if any(name in external for name, _ in world.get_node_names_and_namespaces()):
            raise RuntimeError('ROS domain 211 is occupied; stop the other test first')
        start('planner', 'nav2_planner', 'planner_server', [
            '--ros-args', '--params-file', str(params_file), '-r', 'plan:=/nav2/planner_plan'])
        start('lifecycle', 'nav2_lifecycle_manager', 'lifecycle_manager', [
            '--ros-args', '-r', '__node:=lifecycle_manager_virtual_test',
            '-p', 'autostart:=true', '-p', 'node_names:=[planner_server]'])
        start('navsat', 'robot_localization', 'navsat_transform_node', [
            '--ros-args', '-r', '__node:=navsat_transform_node', '--params-file',
            str(ROOT / 'src/usv_localization/config/navsat_real.yaml'),
            '-p', 'use_odometry_yaw:=true', '-r', 'imu:=/bench/imu',
            '-r', 'gps/fix:=/bench/gps/fix',
            '-r', 'odometry/filtered:=/aft_mapped_to_init'])
        mpc_arguments = [
            '--ros-args', '-r', '__node:=mpc_controller_node',
            '--params-file', str(control_file),
            '--params-file', str(bringup / 'config/usv_params_B.yaml'),
            '-p', 'odom_topic:=/odometry/filtered', '-p', 'imu_topic:=/bench/imu',
            '-p', 'state_topic:=/bench/fcu_state', '-p', 'path_frame:=camera_init',
            '-p', 'strict_frame_check:=true', '-p', 'require_profile:=true',
            '-p', 'require_fcu_state:=true', '-p', 'path_timeout_s:=3.0',
            '-p', 'rc_override_topic:=/bench/control/rc_override']
        if args.reference_offset is not None:
            mpc_arguments += ['-p', f'reference_start_offset:={args.reference_offset}']
        start('mpc', 'usv_mpc_cpp', 'mpc_node', mpc_arguments)
        if args.rviz:
            start('rviz', 'rviz2', 'rviz2', [
                '-d', str(ROOT / 'experiments/virtual_navigation.rviz')])
        ready_client = ActionClient(world, ComputePathThroughPoses, '/compute_path_through_poses')
        begun = time.monotonic()
        last_progress = begun - 10.0
        goal_sent = False
        while time.monotonic() - begun < args.timeout:
            executor.spin_once(timeout_sec=0.05)
            for name, process in critical_processes:
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited; inspect {output / (name + ".log")}')
            if (not goal_sent and ready_client.server_is_ready()
                    and world.counts['costmap'] >= 2
                    and world.buffer.can_transform('camera_init', 'utm', Time())):
                inputs.set_parameters([Parameter('goal_enabled', value=True)])
                goal_sent = True
                print('READY: publishing synthetic GNSS target 20 m east; obstacle at 10 m.',
                      flush=True)
            if world.collision:
                raise RuntimeError('Simulated boat footprint collided with the virtual obstacle')
            if 'ABORTED code=6' in world.goal_status:
                raise RuntimeError(world.goal_status)
            if 'SUCCEEDED code=4' in world.goal_status:
                report['mission_succeeded'] = True
                break
            if not goal_sent and time.monotonic() - begun > 30.0:
                raise RuntimeError('Startup deadline: planner/costmap/UTM transform not ready')
            if time.monotonic() - last_progress >= 10.0:
                state = world.model.state
                print(f"t={time.monotonic() - begun:.0f}s x={state[0]:.2f} y={state[1]:.2f} "
                      f"speed={math.hypot(state[3], state[4]):.2f} "
                      f"MPC={world.status.get('state', 'starting')} solved={world.solved} "
                      f"plans={world.counts['reference']}", flush=True)
                last_progress = time.monotonic()
        distance = float(np.linalg.norm(world.model.state[:2] - GOAL))
        lateral = max((abs(p[1]) for p in world.first_plan), default=0.0)
        report['checks'] = {
            'reference_path_received': bool(world.first_plan),
            'obstacle_detour_over_1m': lateral > 1.0,
            'speed_profile_received': world.counts['profile'] > 0,
            'mpc_profile_synchronized': world.profile_synced,
            'mpc_successful_solves_at_least_10': world.solved >= 10,
            'predicted_trajectory_received': world.counts['prediction'] > 0,
            'nonzero_simulated_rc_received': world.valid_controls > 0,
            'no_obstacle_collision': not world.collision,
            'mission_succeeded': report.get('mission_succeeded', False),
            'within_0_5m_of_goal': distance <= 0.5,
            'stopped_below_0_2mps': math.hypot(*world.model.state[3:5]) <= 0.2,
            'no_real_rc_interface': no_real_rc_interface(world),
        }
        report.update(counts=dict(world.counts), successful_solves=world.solved,
                      failed_solves=world.solver_failures, goal_distance_m=distance,
                      elapsed_s=round(time.monotonic() - begun, 2),
                      final_state=world.model.state.tolist(), goal_status=world.goal_status,
                      max_solve_ms=max(world.solver_times, default=0.0))
        if all(report['checks'].values()):
            report['result'], exit_code = 'PASS', 0
        else:
            report['errors'].append('One or more checks failed or the total deadline expired')
        ready_client.destroy()
    except (KeyboardInterrupt, ExternalShutdownException):
        report['errors'].append('Interrupted by user')
        exit_code = 130
    except Exception as exc:
        report['errors'].append(str(exc))
    finally:
        if world is not None and not report['checks']:
            distance = float(np.linalg.norm(world.model.state[:2] - GOAL))
            report['checks'] = {
                'reference_path_received': bool(world.first_plan),
                'obstacle_detour_over_1m': max(
                    (abs(p[1]) for p in world.first_plan), default=0.0) > 1.0,
                'speed_profile_received': world.counts['profile'] > 0,
                'mpc_profile_synchronized': world.profile_synced,
                'mpc_successful_solves_at_least_10': world.solved >= 10,
                'predicted_trajectory_received': world.counts['prediction'] > 0,
                'nonzero_simulated_rc_received': world.valid_controls > 0,
                'no_obstacle_collision': not world.collision,
                'mission_succeeded': report.get('mission_succeeded', False),
                'within_0_5m_of_goal': distance <= 0.5,
                'stopped_below_0_2mps': math.hypot(*world.model.state[3:5]) <= 0.2,
                'no_real_rc_interface': no_real_rc_interface(world),
            }
            report.update(goal_distance_m=distance, successful_solves=world.solved,
                          failed_solves=world.solver_failures,
                          max_solve_ms=max(world.solver_times, default=0.0))
        for process in processes:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for process in processes:
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=3)
        if world is not None:
            report.setdefault('final_state', world.model.state.tolist())
            report.setdefault('goal_status', world.goal_status)
            report.setdefault('counts', dict(world.counts))
            save_artifacts(output, world, report)
        else:
            (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        if executor is not None:
            executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for log in logs:
            log.close()
    print(json.dumps({'result': report['result'], 'checks': report['checks'],
                      'errors': report['errors'], 'report': str(output / 'report.json')},
                     ensure_ascii=False), flush=True)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
