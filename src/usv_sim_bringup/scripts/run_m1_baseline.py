#!/usr/bin/env python3
"""Run the isolated M1 Gazebo acceptance and write the measured baseline."""

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import math
import os
from pathlib import Path
import re
import signal
import statistics
import struct
import subprocess
import time
from xml.etree import ElementTree

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener
import yaml


GOALS = (18.0, 36.0, 54.0)
CONTROLLERS = ('FollowPathCPU', 'FollowPathSafe')
COMMAND_TOPICS = ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel')
SHARE = Path(get_package_share_directory('usv_sim_bringup'))
WORLD = SHARE / 'worlds/usv_buoy_field.sdf'
VEHICLE = Path(get_package_share_directory('usv_nav2_bringup')) / 'config/usv_vehicle_params.yaml'


@dataclass(frozen=True)
class Buoy:
    x: float
    y: float
    z: float
    radius: float
    height: float


def read_buoys():
    buoys = []
    for model in ElementTree.parse(WORLD).findall('.//world/model'):
        if not model.get('name', '').startswith('buoy_'):
            continue
        x, y, z, *_ = map(float, model.findtext('pose').split())
        cylinder = model.find('./link/collision/geometry/cylinder')
        buoys.append(Buoy(x, y, z, float(cylinder.findtext('radius')),
                          float(cylinder.findtext('length'))))
    return buoys


def package_version(package):
    return subprocess.check_output(
        ['dpkg-query', '-W', '-f=${Version}', package], text=True,
    ).strip()


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def planar_pose(odom):
    p = odom.pose.pose
    return p.position.x, p.position.y, yaw(p.orientation)


def xy_path(path):
    return [(point.pose.position.x, point.pose.position.y) for point in path.poses]


def polyline_distance(x, y, path):
    distance = math.inf
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        fraction = ((x - ax) * dx + (y - ay) * dy) / length_sq if length_sq else 0.0
        fraction = max(0.0, min(fraction, 1.0))
        distance = min(distance, math.hypot(x - ax - fraction * dx, y - ay - fraction * dy))
    return distance


def hull_clearance(pose, buoys, half_length, half_beam):
    x, y, heading = pose
    c, s = math.cos(heading), math.sin(heading)
    distances = []
    for buoy in buoys:
        dx, dy = buoy.x - x, buoy.y - y
        fore = abs(c * dx + s * dy) - half_length
        port = abs(-s * dx + c * dy) - half_beam
        distances.append(math.hypot(max(0.0, fore), max(0.0, port)) - buoy.radius)
    return min(distances)


def transform_xyz(transform, x, y, z):
    q, p = transform.rotation, transform.translation
    tx, ty, tz = 2 * (q.y * z - q.z * y), 2 * (q.z * x - q.x * z), 2 * (q.x * y - q.y * x)
    return (p.x + x + q.w * tx + q.y * tz - q.z * ty,
            p.y + y + q.w * ty + q.z * tx - q.x * tz,
            p.z + z + q.w * tz + q.x * ty - q.y * tx)


def xyz_points(msg, stride=1):
    endian = '>' if msg.is_bigendian else '<'
    offsets = {field.name: field.offset for field in msg.fields}
    unpack = struct.Struct(endian + 'f').unpack_from
    for row in range(msg.height):
        for col in range(0, msg.width, stride):
            start = row * msg.row_step + col * msg.point_step
            point = tuple(unpack(msg.data, start + offsets[axis])[0] for axis in ('x', 'y', 'z'))
            if all(map(math.isfinite, point)):
                yield point


def cpu_seconds(pid):
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')


def group_processes(group):
    rows = subprocess.check_output(['ps', '-eo', 'pid=,pgid=,stat=,comm='], text=True)
    return [row.strip() for row in rows.splitlines() if int(row.split()[1]) == group]


@contextmanager
def simulation(log_path, *arguments):
    with log_path.open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'usv_sim_bringup', 'sim_nav2.launch.py', 'headless:=true', *arguments],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            yield process
        finally:
            # ROS launch supervises and reaps its own children. Signal it first
            # so Gazebo can finish before escalating to the whole group.
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
            leftover = group_processes(process.pid)
            if leftover:
                os.killpg(process.pid, signal.SIGKILL)
                raise RuntimeError(f'Unreaped simulation processes: {leftover}')


class Probe(Node):
    def __init__(self, process, buoys, vehicle):
        super().__init__(f'm1_baseline_probe_{process.pid}')
        self.process = process
        self.buoys = buoys
        self.half_length = vehicle['vehicle']['length'] / 2
        self.half_beam = vehicle['vehicle']['beam'] / 2
        self.odom = self.raw = self.cloud = self.scan = self.imu = None
        self.samples = []
        self.path = []
        self.bad_commands = []
        self.frames = {topic: 0 for topic in COMMAND_TOPICS}
        self.last_command = {}
        self.controller_times = []
        self.recording = False
        self.buoy_evidence = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        for msg_type, topic, attribute in (
            (PointCloud2, '/lidar/points', 'raw'),
            (PointCloud2, '/perception/obstacles_cloud', 'cloud'),
            (LaserScan, '/perception/scan', 'scan'),
            (Imu, '/sim/imu', 'imu'),
        ):
            self.create_subscription(
                msg_type, topic, lambda msg, attr=attribute: setattr(self, attr, msg),
                qos_profile_sensor_data,
            )
        self.create_subscription(NavPath, '/plan_smoothed', self.on_path, qos_profile_sensor_data)
        for topic in COMMAND_TOPICS:
            self.create_subscription(
                TwistStamped, topic, lambda msg, name=topic: self.on_command(msg, name),
                qos_profile_sensor_data,
            )
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.compute = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.through = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')

    def on_path(self, path):
        self.path = xy_path(path)

    def on_odom(self, msg):
        self.odom = msg
        if self.recording:
            pose = planar_pose(msg)
            cte = polyline_distance(*pose[:2], self.path) if len(self.path) >= 2 else None
            clear = hull_clearance(pose, self.buoys, self.half_length, self.half_beam)
            self.samples.append((stamp(msg), *pose, clear, cte))

    def on_command(self, msg, topic):
        self.frames[topic] += 1
        self.last_command[topic] = msg
        if msg.header.frame_id != 'base_link' or stamp(msg) <= 0.0:
            self.bad_commands.append((topic, msg.header.frame_id, stamp(msg)))
        if self.recording and topic == '/cmd_vel_nav':
            self.controller_times.append((stamp(msg), time.monotonic()))

    def spin_until(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not predicate():
            if self.process.poll() is not None:
                raise RuntimeError(f'Simulation exited during {description}: {self.process.returncode}')
            if time.monotonic() >= deadline:
                raise TimeoutError(f'Timed out during {description}')
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, future, timeout, description):
        self.spin_until(future.done, timeout, description)
        return future.result()

    def ready(self, navigation=True):
        required = (
            ('map', 'odom'), ('odom', 'base_link'), ('base_link', 'lidar_link'),
            ('base_link', 'base_stabilized'), ('base_link', 'imu_link'), ('map', 'lidar_link'),
        )
        self.spin_until(
            lambda: self.odom and self.raw and self.cloud and self.scan and self.imu and
            all(self.tf.can_transform(parent, child, Time()) for parent, child in required),
            45, 'TF tree and LiDAR startup',
        )
        if self.imu.header.frame_id != 'imu_link':
            raise RuntimeError(f'Unexpected IMU frame: {self.imu.header.frame_id}')
        if navigation:
            self.spin_until(
                lambda: self.lifecycle.service_is_ready() and self.nav.server_is_ready() and
                self.compute.server_is_ready(), 20, 'Nav2 action servers',
            )
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                response = self.wait(self.lifecycle.call_async(GetState.Request()), 3, 'Nav2 state')
                if response.current_state.id == State.PRIMARY_STATE_ACTIVE:
                    break
                rclpy.spin_once(self, timeout_sec=0.15)
            else:
                raise RuntimeError('bt_navigator did not reach ACTIVE')

    def check_perception(self):
        def score():
            try:
                raw_tf = self.tf.lookup_transform(
                    'map', self.raw.header.frame_id, Time.from_msg(self.raw.header.stamp))
                cloud_tf = self.tf.lookup_transform(
                    'map', self.cloud.header.frame_id, Time.from_msg(self.cloud.header.stamp))
                scan_tf = self.tf.lookup_transform(
                    'map', self.scan.header.frame_id, Time.from_msg(self.scan.header.stamp))
            except TransformException:
                return False
            if (self.raw.height != 16 or self.raw.header.frame_id != 'lidar_link' or
                    self.cloud.header.frame_id != 'base_stabilized' or
                    self.scan.header.frame_id != 'base_stabilized'):
                raise RuntimeError('Unexpected layout or sensor frame')
            raw_water = sum(
                abs(transform_xyz(raw_tf.transform, *point)[2]) <= 0.035
                for point in xyz_points(self.raw, stride=8)
            )
            cloud = [transform_xyz(cloud_tf.transform, *point) for point in xyz_points(self.cloud)]
            scan = []
            for i, distance in enumerate(self.scan.ranges):
                if math.isfinite(distance):
                    angle = self.scan.angle_min + i * self.scan.angle_increment
                    scan.append(transform_xyz(scan_tf.transform, distance * math.cos(angle),
                                              distance * math.sin(angle), 0.0))

            def is_buoy(point, tolerance):
                x, y, _ = point
                return any(math.hypot(x - b.x, y - b.y) <= b.radius + tolerance for b in self.buoys)

            if not raw_water or not cloud or not scan:
                return False
            if any(z < 0.10 for _, _, z in cloud):
                raise RuntimeError('Filtered cloud still contains water-level returns')
            if not all(is_buoy(point, 0.20) for point in cloud):
                raise RuntimeError('Filtered cloud contains returns outside the known buoys')
            first_buoy = self.buoys[0]
            def first_buoy_hit(points, tolerance):
                return any(math.hypot(x - first_buoy.x, y - first_buoy.y) <=
                           first_buoy.radius + tolerance for x, y, _ in points)

            if not first_buoy_hit(cloud, 0.20) or not first_buoy_hit(scan, 0.25):
                raise RuntimeError('First navigation buoy is missing from a filtered sensor')
            if not all(is_buoy(point, 0.25) for point in scan):
                raise RuntimeError('Virtual scan contains returns outside the known buoys')
            self.buoy_evidence = (self.raw.height, raw_water, len(cloud), len(scan))
            return True

        self.spin_until(score, 15, 'timestamped water and buoy LiDAR validation')
        return self.buoy_evidence

    def check_smoother_timeout(self):
        source = self.create_publisher(TwistStamped, '/cmd_vel_nav', 1)
        self.spin_until(lambda: source.get_subscription_count() >= 2, 5, 'smoother discovery')
        started = stamp(self.odom)

        def send():
            msg = TwistStamped()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = self.odom.header.stamp
            msg.twist.linear.x = 0.32
            source.publish(msg)
            return stamp(self.odom) - started >= 0.65

        self.spin_until(send, 3, 'velocity smoother acceleration')
        last_input_time = stamp(self.odom)

        def stopped():
            out = self.last_command.get('/cmd_vel_smoothed')
            return out and stamp(out) > last_input_time + 0.2 and out.twist.linear.x == 0.0

        self.spin_until(stopped, 4, 'stamped smoother timeout and deceleration')
        self.destroy_publisher(source)

    def check_through_poses(self):
        self.spin_until(self.through.server_is_ready, 5, 'NavigateThroughPoses startup')
        goals = [self.goal(GOALS[-1] + offset) for offset in (2.0, 5.0)]
        request = NavigateThroughPoses.Goal(poses=goals)
        handle = self.wait(self.through.send_goal_async(request), 6, 'multi-goal acceptance')
        if not handle.accepted:
            raise RuntimeError('NavigateThroughPoses rejected the goal')
        result = self.wait(handle.get_result_async(), 65, 'multi-goal navigation')
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code:
            raise RuntimeError(f'NavigateThroughPoses failed: {result.result}')
        x, y, _ = planar_pose(self.odom)
        error = math.hypot(x - goals[-1].pose.position.x, y)
        if error > 2.0:
            raise RuntimeError(f'NavigateThroughPoses endpoint error: {error}')
        return error

    def goal(self, x):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.odom.header.stamp
        pose.pose.position.x = x
        pose.pose.orientation.w = 1.0
        return pose

    def check_grid(self):
        goal = ComputePathToPose.Goal(goal=self.goal(GOALS[0]), planner_id='GridAStar2D')
        handle = self.wait(self.compute.send_goal_async(goal), 6, 'GridAStar2D goal acceptance')
        if not handle.accepted:
            raise RuntimeError('GridAStar2D goal rejected')
        result = self.wait(handle.get_result_async(), 8, 'GridAStar2D path')
        path = xy_path(result.result.path)
        if (result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code or
                len(path) < 2 or min(polyline_distance(b.x, b.y, path) - b.radius
                                     for b in self.buoys) <= 0.0):
            raise RuntimeError('GridAStar2D did not produce a route around the buoys')
        return len(path)

    def navigate(self, x, pid, timeout):
        start = planar_pose(self.odom)
        dx, dy = x - start[0], -start[1]
        direct_distance = math.hypot(dx, dy)
        sweep_center = (start[0] + dx / 2, start[1] + dy / 2, math.atan2(dy, dx))
        direct_blocked = hull_clearance(
            sweep_center, self.buoys, self.half_length + direct_distance / 2, self.half_beam,
        ) <= 0.0
        self.path = []
        self.samples = []
        self.controller_times = []
        started = time.monotonic()
        started_sim = stamp(self.odom)
        started_cpu = cpu_seconds(pid)
        goal = NavigateToPose.Goal(pose=self.goal(x))
        self.recording = True
        try:
            handle = self.wait(self.nav.send_goal_async(goal), 7, 'navigation goal acceptance')
            if not handle.accepted:
                raise RuntimeError('NavigateToPose rejected the goal')
            result = handle.get_result_async()
            timed_out = False
            try:
                self.spin_until(result.done, timeout, f'navigation to x={x:.1f}')
            except TimeoutError:
                timed_out = True
                self.wait(handle.cancel_goal_async(), 5, 'navigation cancellation')
                self.spin_until(result.done, 5, 'canceled navigation result')
            status = result.result().status
            error_code = result.result().result.error_code
        finally:
            self.recording = False
        wall = time.monotonic() - started
        sim = stamp(self.odom) - started_sim
        cpu = 100 * (cpu_seconds(pid) - started_cpu) / wall
        final = planar_pose(self.odom)
        error = math.hypot(final[0] - x, final[1])
        cte = [sample[5] for sample in self.samples if sample[5] is not None]
        net_clearance = min((sample[4] for sample in self.samples), default=math.nan)
        times = self.controller_times
        hz_sim = hz_wall = math.nan
        if len(times) > 1 and times[-1][0] > times[0][0]:
            hz_sim = (len(times) - 1) / (times[-1][0] - times[0][0])
            hz_wall = (len(times) - 1) / (times[-1][1] - times[0][1])
        success = (status == GoalStatus.STATUS_SUCCEEDED and not error_code and not timed_out and
                   direct_blocked and error <= 2.0 and net_clearance > 0.0 and cte and
                   math.isfinite(hz_sim) and not self.bad_commands)
        return {
            'ok': bool(success), 'start': start, 'goal': x, 'final': final, 'error': error,
            'clearance': net_clearance, 'direct_blocked': direct_blocked, 'sim': sim, 'wall': wall,
            'cpu': cpu, 'hz_sim': hz_sim, 'hz_wall': hz_wall, 'status': status,
            'error_code': error_code, 'timed_out': timed_out,
            'cte_mean': statistics.mean(cte) if cte else math.nan,
            'cte_max': max(cte, default=math.nan), 'odom_samples': len(self.samples),
        }

    def check_dynamics(self, hydro):
        left = self.create_publisher(Float64, '/usv/thrust/left', 1)
        right = self.create_publisher(Float64, '/usv/thrust/right', 1)
        self.spin_until(
            lambda: left.get_subscription_count() and right.get_subscription_count(),
            8, 'Gazebo thrust bridge discovery',
        )

        def phase(duration, tl, tr):
            start = stamp(self.odom)
            series = []
            last = None

            def collect():
                nonlocal last
                t = stamp(self.odom)
                if last is None or t - last >= 0.079:
                    left.publish(Float64(data=tl))
                    right.publish(Float64(data=tr))
                    twist = self.odom.twist.twist
                    p = self.odom.pose.pose
                    series.append((t, twist.linear.x, twist.angular.z, p.position.z, yaw(p.orientation)))
                    last = t
                return t - start >= duration

            self.spin_until(collect, duration * 3 + 5, f'thrust ({tl}, {tr})')
            return series

        # Probe both surge directions from the origin; stay clear of the first buoy.
        reverse = phase(5.5, -3.0, -3.0)
        straight = phase(9.0, 4.0, 4.0)
        coast = phase(2.0, 0.0, 0.0)
        turn = phase(2.0, -2.0, 2.0)
        phase(0.25, 0.0, 0.0)
        a, b = abs(hydro['Xuu']), abs(hydro['Xu'])
        expected = (-b + math.sqrt(b * b + 4.0 * a * 8.0)) / (2.0 * a)
        speed = statistics.mean(s[1] for s in straight[-8:])
        reverse_speed = statistics.mean(s[1] for s in reverse[-8:])
        yaw_rate = statistics.mean(s[2] for s in turn[-8:])
        yaw_delta = math.remainder(turn[-1][4] - turn[0][4], 2 * math.pi)
        max_z = max(abs(s[3]) for s in reverse + straight + coast + turn)
        if (abs(speed - expected) > 0.08 or not -0.8 < reverse_speed < -0.45 or
                not 0.0 < coast[-1][1] < speed or yaw_rate <= 0.05 or
                yaw_delta <= 0.05 or max_z > 0.05):
            raise RuntimeError(f'Unexpected Gazebo dynamics: u={speed}, expected={expected}, '
                               f'reverse={reverse_speed}, coast={coast[-1][1]}, '
                               f'r={yaw_rate}, delta={yaw_delta}, |z|={max_z}')
        return expected, speed, reverse_speed, coast[-1][1], yaw_rate, yaw_delta, max_z


def controller_pid(process, log_path, probe):
    pattern = re.compile(r'\[controller_server-\d+\]: process started with pid \[(\d+)\]')
    match = None

    def found():
        nonlocal match
        match = pattern.search(log_path.read_text(errors='replace'))
        return match

    probe.spin_until(found, 10, 'controller_server process ID')
    pid = int(match.group(1))
    if not any(int(row.split()[0]) == pid for row in group_processes(process.pid)):
        raise RuntimeError('controller_server PID is outside the simulation process group')
    return pid


def write_report(path, results, grid, physics, evidence, multi_goal):
    nav_version = package_version('ros-jazzy-nav2-controller')
    gazebo_version = subprocess.check_output(['gz', 'sim', '--versions'], text=True).strip()
    cpu_model = next(line.partition(':')[2].strip() for line in Path('/proc/cpuinfo').read_text()
                     .splitlines() if line.startswith('model name'))
    expected, forward, reverse, coast, turn, heading, max_z = physics
    lines = [
        '# Milestone 1 CPU 导航仿真基线', '',
        f'Gazebo Sim {gazebo_version}，ROS 2 Jazzy，Nav2 controller Debian 包 `{nav_version}`。'
        f'主机 CPU 为 {cpu_model}。两组均在无头模式运行，'
        '各组从原点启航，依次以 ' + '、'.join(f'`({x:.0f}, 0)`' for x in GOALS) +
        ' m 为目标，目标航向均为 0 rad。',
        '每段任务都验证从实测起点直驶目标时，船体扫掠范围与至少一个浮标圆柱相交。', '',
        '| 控制器 | 目标 x (m) | 到达 | 终点误差 (m) | 最小浮标净距 (m) | '
        'CTE 均值 / 最大 (m) | 仿真 / 墙钟耗时 (s) | 周期 仿真 / 墙钟 (Hz) | CPU (%) |',
        '|---|---:|:---:|---:|---:|---:|---:|---:|---:|',
    ]
    for name, group in results.items():
        for row in group:
            lines.append(
                f'| {name} | {row["goal"]:.0f} | {"通过" if row["ok"] else "失败"} | '
                f'{row["error"]:.3f} | {row["clearance"]:.3f} | '
                f'{row["cte_mean"]:.3f} / {row["cte_max"]:.3f} | '
                f'{row["sim"]:.2f} / {row["wall"]:.2f} | '
                f'{row["hz_sim"]:.2f} / {row["hz_wall"]:.2f} | {row["cpu"]:.2f} |'
            )
    lines.extend(['', '## 验收明细', ''])
    for name, group in results.items():
        total = sum(row['ok'] for row in group)
        lines.append(f'- `{name}` 使用 `HybridAStar + ConstrainedSmoother`，成功 {total}/{len(group)}。')
    lines.append(f'- `GridAStar2D` 对第一段独立规划得到 {grid} 个路径点，路径绕开浮标。')
    for name, (rows, raw_water, cloud_count, scan_count) in evidence.items():
        lines.append(
            f'- `{name}` 的 TF 连通且能按点云和扫描时间戳查询。'
            f'原始 LiDAR 高度 {rows} 线，按每行每 8 列抽样得到 {raw_water} 个水面回波。'
            f'过滤后 {cloud_count} 个点和 {scan_count} 个有限扫描分箱均落在已知浮标附近。'
        )
    lines.extend([
        f'- 双桨各 +4 N 时，理论稳态 {expected:.3f} m/s，实测 {forward:.3f} m/s。'
        f'双桨各 −3 N 的实测纵速为 {reverse:.3f} m/s。断桨滑行 2 s 后纵速为 {coast:.3f} m/s。',
        f'- 左 −2 N、右 +2 N 时，实测艏摇角速度 {turn:.3f} rad/s，'
        f'航向增量 {heading:.3f} rad，动力学探测期间 `|z|` 最大 {max_z:.4f} m。',
        '- 三段速度话题均实际收到 `TwistStamped`，帧为 `base_link`，且时间戳有效。'
        '每组另行使速度平滑器输入超时，验证减速和零速消息的帧约定。',
        (f'- `NavigateThroughPoses` 完成两航点任务，终点误差 {multi_goal:.3f} m。'
         if multi_goal is not None else '- `NavigateThroughPoses` 尚无通过数据。'),
        '', '## 测量口径与复现', '',
        '- 浮标净距取每条里程计样本的有向船体矩形到各浮标圆柱外缘的最小平面距离。'
        'CTE 取船体原点到当前 `/plan_smoothed` 折线的最近距离，仅在收到平滑路径后采样。',
        '- 周期按 `/cmd_vel_nav` 的连续发布样本计算。CPU 为 `controller_server` 进程的'
        '用户态和内核态 CPU 时间之和除以任务墙钟时长，100% 对应一个逻辑核，包含该进程内的局部代价地图。',
        '- 水面由平面约束固定在世界 z=0，纵荡、横荡、艏摇由推进器、刚体和水动力模型计算。'
        '横摇、纵摇时的水平化和水面剔除由单测验证。',
        '', '```bash', 'source /opt/ros/jazzy/setup.bash', 'source install/local_setup.bash',
        'ros2 run usv_sim_bringup run_m1_baseline.py', '```', '',
    ])
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('\n'.join(lines), encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', type=Path, default=Path('docs/m1_cpu_baseline.md'))
    parser.add_argument('--logs', type=Path, default=Path('log/m1_baseline'))
    parser.add_argument('--task-timeout', type=float, default=100.0, help='Each goal wall-time limit')
    parser.add_argument('--domain-id', type=int, default=117)
    parser.add_argument('--controller', choices=CONTROLLERS, help='Debug only one controller')
    parser.add_argument('--skip-dynamics', action='store_true', help='Debug navigation only')
    args = parser.parse_args()
    args.logs.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_LOG_DIR'] = str((args.logs / 'ros').resolve())
    os.environ['GZ_PARTITION'] = f'usv_m1_{os.getpid()}'
    vehicle = yaml.safe_load(VEHICLE.read_text(encoding='utf-8'))
    buoys = read_buoys()
    rclpy.init()
    try:
        physics = None
        if not args.skip_dynamics:
            with simulation(args.logs / 'dynamics.log', 'start_navigation:=false') as process:
                probe = Probe(process, buoys, vehicle)
                try:
                    probe.ready(navigation=False)
                    physics = probe.check_dynamics(vehicle['hydrodynamics'])
                    print(f'Gazebo dynamics: {physics}', flush=True)
                finally:
                    probe.destroy_node()
        results, evidence = {}, {}
        grid = None
        multi_goal = None
        for name in (args.controller,) if args.controller else CONTROLLERS:
            log_path = args.logs / f'{name}.log'
            with simulation(log_path, f'controller_id:={name}') as process:
                probe = Probe(process, buoys, vehicle)
                try:
                    probe.ready()
                    evidence[name] = probe.check_perception()
                    print(f'{name} perception: {evidence[name]}', flush=True)
                    if grid is None:
                        grid = probe.check_grid()
                        print(f'GridAStar2D: {grid} poses', flush=True)
                    pid = controller_pid(process, log_path, probe)
                    results[name] = []
                    for x in GOALS:
                        row = probe.navigate(x, pid, args.task_timeout)
                        results[name].append(row)
                        print(f'{name}: {row}', flush=True)
                    if all(row['ok'] for row in results[name]):
                        probe.check_smoother_timeout()
                        if name == 'FollowPathSafe':
                            multi_goal = probe.check_through_poses()
                            print(f'NavigateThroughPoses endpoint error: {multi_goal:.3f} m', flush=True)
                    if probe.bad_commands or not all(probe.frames.values()):
                        raise RuntimeError(
                            f'TwistStamped contract failed: {probe.bad_commands}, counts {probe.frames}')
                finally:
                    probe.destroy_node()
        if physics and not args.controller:
            write_report(args.report, results, grid, physics, evidence, multi_goal)
        return 0 if all(row['ok'] for group in results.values() for row in group) else 1
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
