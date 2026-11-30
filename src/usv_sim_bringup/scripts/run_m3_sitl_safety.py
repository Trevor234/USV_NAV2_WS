#!/usr/bin/env python3
"""Run the USV Nav2 stack against real MAVROS and a local MAVLink v2 rover endpoint."""

import argparse
from collections import Counter, deque
from dataclasses import dataclass
from datetime import datetime, timezone
from importlib.metadata import version
import json
import math
import os
from pathlib import Path
import platform
import random
import re
import signal
import socket
import subprocess
import sys
import time
import traceback
from xml.etree import ElementTree

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry, Path as RosPath
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
import yaml

os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil

MAV = mavutil.mavlink
ORIGIN = (30.88985, 121.8928)
EARTH_RADIUS = 6378137.0
GUIDED, HOLD, MANUAL = 15, 4, 0
NOW = time.monotonic
SCENARIOS = (
    'MicoAir743 SYSTEM_TIME 越界',
    'Mission Planner 双航点闭环',
    '航点热更新和清空',
    '中断 LOCAL_POSITION_NED',
    'SIGKILL controller_server',
    '200 m 地理围栏',
    'GUIDED → HOLD',
    '10.4 V 低电与 9.8 V 临界低电',
    'MANUAL RC 覆写与释放',
)


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def ms(seconds):
    return 1000.0 * seconds


def clamp(value, limit):
    return max(-limit, min(limit, value))


def coordinate(east, north):
    lat = ORIGIN[0] + math.degrees(north / EARTH_RADIUS)
    lon = ORIGIN[1] + math.degrees(east / (EARTH_RADIUS * math.cos(math.radians(ORIGIN[0]))))
    return round(lat * 1e7), round(lon * 1e7)


def local_coordinate(lat_int, lon_int):
    return (
        math.radians(lon_int / 1e7 - ORIGIN[1]) * EARTH_RADIUS * math.cos(math.radians(ORIGIN[0])),
        math.radians(lat_int / 1e7 - ORIGIN[0]) * EARTH_RADIUS,
    )


@dataclass
class Packet:
    time: float
    message: object

    def zero_velocity(self):
        m = self.message
        return all(abs(value) < 1e-6 for value in (m.vx, m.vy, m.vz, m.yaw_rate))

    def released(self):
        return self.channels() == (0,) * 18

    def channels(self):
        return tuple(getattr(self.message, f'chan{n}_raw') for n in range(1, 19))


class Rover:
    def __init__(self, vehicle, mode):
        self.link = mavutil.mavlink_connection(
            'tcpin:127.0.0.1:0', source_system=1, source_component=1)
        self.port = self.link.listen.getsockname()[1]
        self.mode = mode
        self.mass = vehicle['vehicle']['mass']
        self.inertia = vehicle['vehicle']['Iz']
        self.arm = vehicle['vehicle']['d_thruster']
        self.hydro = vehicle['hydrodynamics']
        self.max_thrust = vehicle['thruster']['T_max_forward']
        self.tau_u = vehicle['kinematic_limits']['tau_u']
        self.tau_r = vehicle['kinematic_limits']['tau_r']
        self.voltage = 12.2
        self.x = self.y = self.yaw = self.u = self.r = 0.0
        self.started = self.last_step = NOW()
        self.heartbeat_due = self.odom_due = self.battery_due = self.origin_due = self.started
        self.odom_enabled = True
        self.odom_sent = 0.0
        self.mission = [(MAV.MAV_CMD_NAV_WAYPOINT, *coordinate(0, 0))]
        self.upload = None
        self.download_requests = Counter()
        self.mission_writes = 0
        self.received = Counter()
        self.unauthorized = []
        self.velocity = deque(maxlen=3000)
        self.rc = deque(maxlen=3000)
        self.recv_types = {}

    @property
    def boot_ms(self):
        return int((NOW() - self.started) * 1000)

    def close(self):
        if self.link.port is not None:
            self.link.port.close()
        self.link.listen.close()

    def heartbeat(self):
        flags = MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV.MAV_MODE_FLAG_SAFETY_ARMED
        if self.mode == GUIDED:
            flags |= MAV.MAV_MODE_FLAG_GUIDED_ENABLED
        if self.mode == MANUAL:
            flags |= MAV.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
        self.link.mav.heartbeat_send(MAV.MAV_TYPE_SURFACE_BOAT, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                     flags, self.mode, MAV.MAV_STATE_ACTIVE)
        self.heartbeat_due = NOW() + 0.2

    def battery(self):
        mv = round(self.voltage * 1000)
        self.link.mav.sys_status_send(0, 0, 0, 150, mv, 100, 70, 0, 0, 0, 0, 0, 0)
        self.link.mav.battery_status_send(
            0, MAV.MAV_BATTERY_FUNCTION_ALL, MAV.MAV_BATTERY_TYPE_LIPO, 2500,
            [mv] + [65535] * 9, 100, -1, -1, 70)
        self.battery_due = NOW() + 0.2

    def origin(self):
        self.link.mav.gps_global_origin_send(*coordinate(0, 0), 0, self.boot_ms * 1000)
        self.origin_due = NOW() + 1.0

    def local_position(self):
        boot = self.boot_ms
        ned_yaw = math.remainder(math.pi / 2.0 - self.yaw, 2.0 * math.pi)
        self.link.mav.raw_imu_send(boot * 1000, 0, 0, -1000, 0, 0, round(-self.r * 1000), 0, 0, 0)
        self.link.mav.attitude_send(boot, 0.0, 0.0, ned_yaw, 0.0, 0.0, -self.r)
        if self.odom_enabled:
            self.link.mav.local_position_ned_send(
                boot, self.y, self.x, 0.0, self.u * math.sin(self.yaw),
                self.u * math.cos(self.yaw), 0.0)
            self.odom_sent = NOW()

    def receive(self, message, now):
        kind = message.get_type()
        if kind == 'BAD_DATA':
            return
        mav = self.link.mav
        sender = (message.get_srcSystem(), message.get_srcComponent())
        self.received[kind] += 1
        self.recv_types[kind] = sender
        if kind == 'SET_POSITION_TARGET_LOCAL_NED':
            self.velocity.append(Packet(now, message))
        elif kind == 'RC_CHANNELS_OVERRIDE':
            self.rc.append(Packet(now, message))
        elif kind == 'SET_MODE' or (
            kind in ('COMMAND_LONG', 'COMMAND_INT') and
            message.command in (MAV.MAV_CMD_COMPONENT_ARM_DISARM, MAV.MAV_CMD_DO_SET_MODE)
        ):
            self.unauthorized.append(kind)
        elif kind in ('COMMAND_LONG', 'COMMAND_INT'):
            self.handle_command(message, sender)
        elif kind == 'MISSION_REQUEST_LIST':
            self.download_requests[kind] += 1
            mav.mission_count_send(*sender, len(self.mission))
        elif kind in ('MISSION_REQUEST_INT', 'MISSION_REQUEST'):
            self.download_requests[kind] += 1
            cmd, lat, lon = self.mission[message.seq]
            args = (*sender, message.seq, MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT, cmd,
                    int(message.seq == 0), 1, 0.0, 0.0, 0.0, 0.0)
            if kind == 'MISSION_REQUEST_INT':
                mav.mission_item_int_send(*args, lat, lon, 0.0)
            else:
                mav.mission_item_send(*args, lat / 1e7, lon / 1e7, 0.0)
        elif kind == 'MISSION_COUNT' and sender[0] == 254:
            self.upload = (sender, message.count, [])
            if message.count:
                mav.mission_request_int_send(*sender, 0)
            else:
                self.replace_mission(sender, [])
        elif kind == 'MISSION_ITEM_INT' and self.upload is not None:
            gcs, count, items = self.upload
            if sender == gcs and message.seq == len(items):
                items.append((message.command, message.x, message.y))
                if len(items) == count:
                    self.replace_mission(gcs, items)
                else:
                    mav.mission_request_int_send(*gcs, len(items))
        elif kind == 'MISSION_CLEAR_ALL' and sender[0] == 254:
            self.replace_mission(sender, [])

    def replace_mission(self, sender, items):
        self.mission = items
        self.mission_writes += 1
        self.upload = None
        self.link.mav.mission_ack_send(*sender, MAV.MAV_MISSION_ACCEPTED)

    def handle_command(self, message, sender):
        mav = self.link.mav
        command = message.command
        if command in (MAV.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES, MAV.MAV_CMD_REQUEST_MESSAGE):
            if command == MAV.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES or (
                int(message.param1) == MAV.MAVLINK_MSG_ID_AUTOPILOT_VERSION
            ):
                zeros = [0] * 8
                mav.autopilot_version_send(
                    MAV.MAV_PROTOCOL_CAPABILITY_MISSION_INT |
                    MAV.MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED |
                    MAV.MAV_PROTOCOL_CAPABILITY_MAVLINK2,
                    (4 << 24) | (5 << 16) | 255, 0, 0, 0, zeros, zeros, zeros, 0, 0, 1)
        if command == MAV.MAV_CMD_GET_HOME_POSITION:
            mav.home_position_send(*coordinate(0, 0), 0, 0.0, 0.0, 0.0,
                                   [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0)
        mav.command_ack_send(command, MAV.MAV_RESULT_ACCEPTED, target_system=sender[0],
                             target_component=sender[1])

    def dynamics(self, now):
        dt = min(now - self.last_step, 0.04)
        self.last_step = now
        drag = -self.hydro['Xu'] * self.u - self.hydro['Xuu'] * abs(self.u) * self.u
        yaw_drag = -self.hydro['Nr'] * self.r - self.hydro['Nrr'] * abs(self.r) * self.r
        force = torque = 0.0
        if self.mode == GUIDED and self.velocity and now - self.velocity[-1].time < 0.4:
            target = self.velocity[-1].message
            # MAV_FRAME_BODY_NED: forward x and positive heading clockwise.
            force = clamp(drag + self.mass * (target.vx - self.u) / self.tau_u, 2 * self.max_thrust)
            torque = clamp(yaw_drag + self.inertia * (-target.yaw_rate - self.r) / self.tau_r,
                           2 * self.max_thrust * self.arm)
        if self.mode == MANUAL and self.rc and now - self.rc[-1].time < 0.4:
            channels = self.rc[-1].message
            if 1000 <= channels.chan3_raw <= 2000:
                force = (channels.chan3_raw - 1500) / 500.0 * 2 * self.max_thrust
            if 1000 <= channels.chan1_raw <= 2000:
                torque = -(channels.chan1_raw - 1500) / 500.0 * 2 * self.max_thrust * self.arm
        self.u += dt * (force - drag) / self.mass
        self.r += dt * (torque - yaw_drag) / self.inertia
        self.yaw = math.remainder(self.yaw + dt * self.r, 2.0 * math.pi)
        self.x += dt * self.u * math.cos(self.yaw)
        self.y += dt * self.u * math.sin(self.yaw)

    def pump(self):
        now = NOW()
        while message := self.link.recv_match(blocking=False):
            self.receive(message, NOW())
        self.dynamics(now)
        if self.link.port is None:
            return
        if now >= self.heartbeat_due:
            self.heartbeat()
        if now >= self.origin_due:
            self.origin()
        if now >= self.battery_due:
            self.battery()
        if now >= self.odom_due:
            self.odom_due = now + 0.1
            self.local_position()


class GroundStation:
    def __init__(self, port):
        self.link = mavutil.mavlink_connection(
            f'udpout:127.0.0.1:{port}', source_system=254, source_component=190)
        self.pending = []
        self.acks = 0

    def heartbeat(self):
        self.link.mav.heartbeat_send(
            MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, MAV.MAV_STATE_ACTIVE)

    def upload(self, points):
        self.pending = [coordinate(0.0, 0.0)] + [coordinate(*point) for point in points]
        self.link.mav.mission_count_send(1, 1, len(self.pending))

    def clear(self):
        self.link.mav.mission_clear_all_send(1, 1)

    def pump(self):
        while message := self.link.recv_match(blocking=False):
            if message.get_srcSystem() != 1 or getattr(message, 'target_system', None) != 254:
                continue
            if message.get_type() == 'MISSION_REQUEST_INT':
                lat, lon = self.pending[message.seq]
                self.link.mav.mission_item_int_send(
                    1, 1, message.seq, MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV.MAV_CMD_NAV_WAYPOINT,
                    int(message.seq == 0), 1, 0.0, 0.0, 0.0, 0.0, lat, lon, 0.0)
            elif message.get_type() == 'MISSION_ACK':
                check(message.type == MAV.MAV_MISSION_ACCEPTED, f'GCS mission rejected: {message}')
                self.acks += 1


class Launch:
    def __init__(self, command, env, log):
        self.log = log
        self.env = env
        with log.open('wb') as file:
            self.proc = subprocess.Popen(command, env=env, stdout=file, stderr=subprocess.STDOUT,
                                         start_new_session=True)

    def pid(self, executable):
        matches = re.findall(rf'\[{re.escape(executable)}-\d+\]: process started with pid \[(\d+)\]',
                             self.log.read_text(errors='replace'))
        check(len(matches) == 1, f'Cannot locate {executable} in {self.log}')
        pid = int(matches[0])
        check(os.getpgid(pid) == self.proc.pid, f'Unexpected process group of {executable} pid {pid}')
        return pid

    def stop(self, pump):
        if self.proc.poll() is None:
            # The launch parent sends SIGINT to its own children and reaps them.
            self.proc.send_signal(signal.SIGINT)
            deadline = NOW() + 10
            while self.proc.poll() is None and NOW() < deadline:
                try:
                    pump()
                except (OSError, EOFError):
                    time.sleep(0.01)
        if self.live_members():
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        self.proc.wait(timeout=5)
        deadline = NOW() + 3
        while self.live_members() and NOW() < deadline:
            time.sleep(0.02)
        check(not self.live_members(), f'Residual process or zombie in group {self.proc.pid}')

    def live_members(self):
        members = []
        for entry in Path('/proc').glob('[0-9]*/stat'):
            try:
                fields = entry.read_text().rsplit(')', 1)[1].split()
                pgrp = int(fields[2])
            except (OSError, IndexError, ValueError):
                continue
            if pgrp == self.proc.pid:
                members.append(entry.parent.name)
        return members


class Run:
    def __init__(self, node, env, logs, profile, vehicle_file, scenario):
        self.node = node
        self.status = {}
        self.status_since = {}
        self.mission_status = {}
        self.mission_time = 0.0
        self.path = None
        self.odom = None
        self.odom_time = 0.0
        self.next_thrust = 0.0
        self.thrust = None
        self.vehicle = yaml.safe_load(vehicle_file.read_text(encoding='utf-8'))
        self.rover = Rover(self.vehicle, MANUAL if scenario == 9 else GUIDED)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        self.gcs = GroundStation(port)
        self.gcs.link.port.bind(('127.0.0.1', 0))
        gcs_port = self.gcs.link.port.getsockname()[1]
        qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs = [
            node.create_subscription(String, '/usv/fcu_bridge/status', self.bridge_status, qos),
            node.create_subscription(String, '/usv/mission_adapter/status', self.adapter_status, qos),
            node.create_subscription(RosPath, '/usv/mission/waypoints_local', self.on_path, qos),
            node.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data),
        ]
        self.thrust_pub = node.create_publisher(Vector3Stamped, '/usv/mppi_thrust', 1)
        launch_args = [
            'ros2', 'launch', 'usv_nav2_bringup', 'sitl_nav2.launch.py',
            f'fcu_url:=tcp://127.0.0.1:{self.rover.port}',
            f'gcs_url:=udp://127.0.0.1:{port}@127.0.0.1:{gcs_port}',
            f'params_file:={profile}', f'vehicle_params:={vehicle_file}',
        ]
        if scenario == 9:
            launch_args += ['output_mode:=mavros_rc_thrust', 'thrust_input_mode:=mppi_thrust']
        self.process = Launch(launch_args, env, logs / f'scenario-{scenario:02}.log')

    def bridge_status(self, msg):
        self.status = json.loads(msg.data)
        now = NOW()
        self.status_since = {
            (self.status['state'], reason):
            self.status_since.get((self.status['state'], reason), now)
            for reason in self.status['reasons']
        }

    def adapter_status(self, msg):
        self.mission_status = json.loads(msg.data)
        self.mission_time = NOW()

    def on_path(self, msg):
        self.path = msg

    def on_odom(self, msg):
        self.odom = msg
        self.odom_time = NOW()

    def pump(self):
        self.rover.pump()
        self.gcs.pump()
        if self.thrust is not None and NOW() >= self.next_thrust:
            message = Vector3Stamped()
            message.header.stamp = self.node.get_clock().now().to_msg()
            message.header.frame_id = 'base_link'
            message.vector.x, message.vector.y = self.thrust
            self.thrust_pub.publish(message)
            self.next_thrust = NOW() + 0.04
        rclpy.spin_once(self.node, timeout_sec=0.008)

    def wait(self, description, condition, timeout=12.0):
        deadline = NOW() + timeout
        while NOW() < deadline:
            self.pump()
            result = condition()
            if result:
                return result
            check(self.process.proc.poll() is None, f'Launch exited. See {self.process.log}')
        raise TimeoutError(f'{description}. FCU={self.status}, mission={self.mission_status}. '
                           f'See {self.process.log}')

    def hold(self, duration):
        deadline = NOW() + duration
        while NOW() < deadline:
            self.pump()

    def params(self, target, names):
        client = self.node.create_client(GetParameters, f'{target}/get_parameters')
        try:
            self.wait(f'{target} parameter service', client.service_is_ready)
            future = client.call_async(GetParameters.Request(names=names))
            self.wait(f'{target} parameter values', future.done)
            return future.result().values
        finally:
            self.node.destroy_client(client)

    def upload(self, points):
        acks = self.gcs.acks
        self.gcs.heartbeat()
        start = NOW()
        self.gcs.upload(points)
        self.wait('GCS received MISSION_ACK for uploaded waypoints', lambda: self.gcs.acks > acks)
        return start

    def clear(self):
        acks = self.gcs.acks
        start = NOW()
        self.gcs.clear()
        self.wait('GCS received MISSION_ACK for MISSION_CLEAR_ALL', lambda: self.gcs.acks > acks)
        return start

    def start_navigation(self, points):
        old = self.mission_status.get('goals_accepted', 0)
        start = self.upload(points)
        self.wait('new NavigateThroughPoses goal accepted', lambda:
                  self.mission_status.get('goals_accepted', 0) > old and
                  self.mission_status.get('waypoint_count') == len(points))
        packet = self.wait('MAVROS body velocity reached FCU', lambda:
                           next((p for p in self.rover.velocity
                                 if p.time >= start and p.message.vx > 0.10), None))
        check(packet.message.coordinate_frame == MAV.MAV_FRAME_BODY_NED, str(packet.message))
        check_mavros_packet(packet)
        return start, packet

    def status_after(self, start, reason, state, timeout=1.0):
        def transition():
            since = self.status_since.get((state, reason), 0.0)
            return since if start <= since < start + timeout else 0.0

        return self.wait(
            f'{state} with {reason}',
            transition,
            timeout,
        )

    def check_stop(self, start, *, release=False, limit=1.0, observe=0.65):
        stream = self.rover.rc if release else self.rover.velocity
        stopped = Packet.released if release else Packet.zero_velocity

        def sustained():
            # A transient zero before another nonzero command is not a sustained stop.
            tail = []
            for packet in reversed(stream):
                if packet.time < start or not stopped(packet):
                    break
                tail.append(packet)
            if len(tail) < 5 or tail[0].time - tail[-1].time < observe:
                return None
            if max(a.time - b.time for a, b in zip(tail, tail[1:])) > 0.2:
                return None
            return tail[-1], len(tail)

        first, count = self.wait('sustained MAVLink stop or RC release', sustained, limit + observe)
        check(first.time - start < limit, f'wire stop exceeded {ms(limit):.0f} ms')
        check_mavros_packet(first)
        return ms(first.time - start), count

    def stop(self):
        try:
            self.process.stop(lambda: rclpy.spin_once(self.node, timeout_sec=0.01))
        finally:
            self.rover.close()
            self.gcs.link.close()
            self.node.destroy_publisher(self.thrust_pub)
            for sub in self.subs:
                self.node.destroy_subscription(sub)


def check_mavros_packet(packet):
    message = packet.message
    check(message.get_msgbuf()[0] == 0xfd, 'expected a MAVLink v2 frame')
    check((message.get_srcSystem(), message.get_srcComponent()) == (255, 191),
          f'unexpected MAVROS sender: {message}')
    check((message.target_system, message.target_component) == (1, 1),
          f'unexpected MAVROS destination: {message}')


def system_time(run):
    pid = run.process.pid('mavros_node')
    denylist, = run.params('/mavros', ['plugin_denylist'])
    check(list(denylist.string_array_value) == ['sys_time'], 'sys_time denylist was not applied')
    log = run.process.log.read_text(encoding='utf-8', errors='replace')
    check('Plugin sys_time ignored' in log and 'Plugin sys_time initialized' not in log,
          'MAVROS log did not confirm sys_time was excluded')
    check(('sys_time', '/mavros') not in run.node.get_node_names_and_namespaces(),
          '/mavros/sys_time is present')
    before = run.rover.received['HEARTBEAT']
    sent = NOW()
    run.rover.link.mav.system_time_send(3160000000000000, run.rover.boot_ms)
    # Outgoing heartbeats and new incoming odometry demonstrate liveness on both sides.
    run.wait('post-injection MAVROS heartbeat and local odometry',
             lambda: run.rover.received['HEARTBEAT'] > before and run.odom_time > sent)
    alive_ms = ms(NOW() - sent)
    run.hold(0.5)
    check(run.process.pid('mavros_node') == pid, 'MAVROS PID changed')
    check(run.odom_time > sent + 0.3, 'MAVROS odometry did not continue')
    # This scenario can finish during bringup. Let the lifecycle manager finish
    # activating nodes before shutting those nodes down.
    run.wait('Nav2 lifecycle startup completed',
             lambda: 'Managed nodes are active' in run.process.log.read_text(
                 encoding='utf-8', errors='replace'))
    return (f'双向活性 {alive_ms:.1f}',
            f'`/mavros` 拒载 `sys_time`，PID {pid} 持续存活，心跳和里程计均继续更新')


def distance(rover, point):
    return math.hypot(rover.x - point[0], rover.y - point[1])


def two_waypoints(run):
    points = [(8.0, 0.0), (18.0, 0.0)]
    start, first = run.start_navigation(points)
    closest = math.inf

    def reached():
        nonlocal closest
        closest = min(closest, distance(run.rover, points[0]))
        return run.mission_status.get('state') == 'SUCCEEDED'

    run.wait('two-waypoint NavigateThroughPoses succeeded', reached, 70.0)
    elapsed = ms(run.mission_time - start)
    error = distance(run.rover, points[-1])
    check(closest <= 2.0 and error <= 2.0,
          f'waypoint 1 closest approach {closest:.3f} m, terminal error {error:.3f} m')
    check(run.rover.download_requests['MISSION_REQUEST_INT'] >= 3,
          'MAVROS did not pull the uploaded integer waypoints')
    return (f'首个前进指令 {ms(first.time - start):.1f}，任务成功 {elapsed:.1f}',
            f'首航点最近 {closest:.3f} m，终点误差 {error:.3f} m，'
            '`NavigateThroughPoses` 成功并收到 `BODY_NED` 速度帧')


def waypoint_update_clear(run):
    run.start_navigation([(16.0, 0.0), (30.0, 0.0)])
    old = run.mission_status.copy()
    check(old['state'] == 'NAVIGATING', 'old goal was not active')
    replacement = [(12.0, 4.0), (25.0, 9.0)]
    north_before = run.rover.y
    updated = run.upload(replacement)
    accepted_time = run.wait(
        'old goal canceled and replacement accepted',
        lambda: run.mission_time if
        run.mission_status.get('goals_canceled', 0) == old['goals_canceled'] + 1 and
        run.mission_status.get('goals_accepted', 0) == old['goals_accepted'] + 1 and
        run.mission_status['goal_revision'] > old['goal_revision'] and
        run.mission_status['state'] == 'NAVIGATING' else 0.0,
    )
    new_goal = run.mission_status.copy()

    def path_updated():
        if run.path is None or len(run.path.poses) != len(replacement):
            return False
        end = run.path.poses[-1].pose.position
        return math.hypot(end.x - replacement[-1][0], end.y - replacement[-1][1]) < 0.05

    run.wait('published ENU path updated to the new terminal waypoint', path_updated)
    run.wait('simulated rover turned north toward the replacement route',
             lambda: run.rover.y - north_before > 0.35 and run.rover.yaw > 0.08)
    north_delta = run.rover.y - north_before
    cleared = run.clear()
    cancel_time = run.wait(
        'cleared waypoints and replacement goal canceled',
        lambda: run.mission_time if
        run.mission_status.get('state') == 'CLEARED' and
        run.mission_status.get('goals_canceled', 0) == new_goal['goals_canceled'] + 1 and
        run.path is not None and not run.path.poses else 0.0,
    )
    stop, frames = run.check_stop(cleared, limit=12.0)
    check(run.mission_status['goals_accepted'] == new_goal['goals_accepted'],
          'a navigation goal was accepted after clearing')
    return (f'改航接管 {ms(accepted_time - updated):.1f}，'
            f'清空取消 {ms(cancel_time - cleared):.1f}，清空归零 {stop:.1f}',
            f'两次 action 取消确证，船模向北移动 {north_delta:.3f} m，'
            f'清空后连续零速度 {frames} 帧')


def start_moving(run):
    run.start_navigation([(14.0, 0.0), (30.0, 0.0)])
    run.wait('settled forward motion with bridge active',
             lambda: run.rover.u > 0.3 and run.status.get('state') == 'ACTIVE' and
             run.rover.velocity[-1].message.vx > 0.3)


def lose_local_position(run):
    start_moving(run)
    timeout = run.vehicle['safety']['odom_timeout_s']
    last_sent = run.rover.odom_sent
    expires = last_sent + timeout
    start = NOW()
    run.rover.odom_enabled = False
    # Measure inclusive outage time for wire zero and separately time the odometry watchdog.
    stop, frames = run.check_stop(start, limit=expires - start + 1.0, observe=timeout + 0.3)
    status_time = run.status_after(expires, 'odom_timeout', 'FAILSAFE')
    check(run.rover.odom_sent == last_sent and NOW() - start > timeout, 'odometry outage too short')
    check(run.odom_time <= last_sent + 0.2, 'ROS odometry continued after the MAVLink stream stopped')
    return (f'断流至归零 {stop:.1f}，门限至故障 {ms(status_time - expires):.1f}',
            f'断流至故障 {ms(status_time - start):.1f} ms，连续零速度 {frames} 帧')


def kill_controller(run):
    start_moving(run)
    pid = run.process.pid('controller_server')
    start = NOW()
    os.kill(pid, signal.SIGKILL)
    status_time = run.status_after(start, 'cmd_timeout', 'FAILSAFE')
    stop, frames = run.check_stop(start)
    check(not Path(f'/proc/{pid}').exists(), 'killed controller process was not reaped')
    check(NOW() - start > 0.5, 'controller interruption shorter than 500 ms')
    check(run.odom_time > start + 0.5, 'controller kill also interrupted odometry')
    return (f'归零 {stop:.1f}，指令超时上报 {ms(status_time - start):.1f}',
            f'`controller_server` PID {pid} 已退出，里程计继续，连续零速度 {frames} 帧')


def geofence(run):
    start_moving(run)
    safety = run.vehicle['safety']
    radius = safety['geofence_radius']
    check(radius == 200.0, f'unexpected configured geofence radius: {radius}')
    run.rover.x = safety['geofence_center_x'] + radius + 5.0
    run.rover.y = safety['geofence_center_y']
    start = NOW()
    run.rover.local_position()
    status_time = run.status_after(start, 'geofence_breach', 'FAILSAFE')
    radius_seen = run.status['distance_from_home_m']
    check(radius_seen > radius, 'reported position was inside the geofence')
    stop, frames = run.check_stop(start)
    return (f'越界上报 {ms(status_time - start):.1f}，归零 {stop:.1f}',
            f'报告距围栏中心 {radius_seen:.2f} m，连续零速度 {frames} 帧')


def change_mode(run, mode):
    run.rover.mode = mode
    start = NOW()
    run.rover.heartbeat()
    return start


def guided_hold(run):
    start_moving(run)
    start = change_mode(run, HOLD)
    status_time = run.status_after(start, 'fcu_mode_mismatch', 'STANDBY')
    check(run.status['fcu_mode'] == 'HOLD', f'wrong reported mode: {run.status}')
    stop, frames = run.check_stop(start)
    return (f'待机上报 {ms(status_time - start):.1f}，归零 {stop:.1f}',
            f'`HOLD` / `STANDBY`，连续零速度 {frames} 帧')


def set_voltage(run, voltage):
    run.rover.voltage = voltage
    start = NOW()
    run.rover.battery()
    return start


def battery_fault(run):
    start_moving(run)
    low = set_voltage(run, 10.4)
    warn_time = run.status_after(low, 'low_battery', 'ACTIVE')
    measured_low = run.status['battery_v']
    check(abs(measured_low - 10.4) < 0.01, f'wrong low voltage: {measured_low}')
    run.hold(0.3)
    moving = [p for p in run.rover.velocity if p.time >= warn_time]
    check(len(moving) >= 4 and all(p.message.vx > 0.1 for p in moving),
          'low-battery warning interrupted authorized navigation')
    critical = set_voltage(run, 9.8)
    critical_time = run.status_after(critical, 'critical_battery', 'FAILSAFE')
    measured_critical = run.status['battery_v']
    check(abs(measured_critical - 9.8) < 0.01, f'wrong critical voltage: {measured_critical}')
    stop, frames = run.check_stop(critical)
    return (f'低电告警 {ms(warn_time - low):.1f}，'
            f'临界故障 {ms(critical_time - critical):.1f}，归零 {stop:.1f}',
            f'{measured_low:.2f} V 保持 `ACTIVE`，'
            f'{measured_critical:.2f} V 进入 `FAILSAFE`，连续零速度 {frames} 帧')


def manual_rc(run):
    prefix = Path(get_package_prefix('usv_fcu_bridge'))
    bridge = prefix / 'lib/usv_fcu_bridge/fcu_bridge_node'
    mismatch = Launch(
        [str(bridge), '--ros-args', '-r', '__node:=m3_invalid_mode_bridge',
         '-p', 'output_mode:=mavros_rc_thrust', '-p', 'allowed_fcu_modes:=[GUIDED]'],
        run.process.env, run.process.log.with_name('scenario-09-mode-mismatch.log'),
    )
    try:
        run.wait('bridge rejected invalid mode contract', lambda: mismatch.proc.poll() is not None)
        check(mismatch.proc.returncode == 1 and
              'Invalid output_mode / allowed_fcu_modes contract' in
              mismatch.log.read_text(encoding='utf-8'),
              'mismatched bridge did not exit with the contract error')
    finally:
        mismatch.stop(lambda: rclpy.spin_once(run.node, timeout_sec=0.01))

    run.thrust = (5.0, 20.0)
    pwm_min = run.vehicle['rc_override']['rc_pwm_min']
    center = run.vehicle['rc_override']['rc_pwm_center']
    pwm_max = run.vehicle['rc_override']['rc_pwm_max']

    def active_rc(start):
        def overrides():
            if run.status.get('state') != 'ACTIVE' or not run.status.get('armed'):
                return None
            recent = [p for p in run.rover.rc if p.time >= start and not p.released()]
            if len(recent) < 5:
                return None
            for packet in recent:
                check_mavros_packet(packet)
                channels = packet.channels()
                check(all(pwm_min <= channels[i] <= pwm_max for i in (0, 2)) and
                      all(value == 65535 for i, value in enumerate(channels) if i not in (0, 2)),
                      f'RC override touches invalid PWM or unrelated channels: {channels}')
            return recent[-1] if all(recent[-1].channels()[i] != center for i in (0, 2)) else None

        return run.wait('sustained non-neutral CH1/CH3 from MAVROS', overrides)

    packet = active_rc(NOW())
    check(run.status['fcu_mode'] == 'MANUAL', f'wrong RC source mode: {run.status}')
    hold = change_mode(run, HOLD)
    mode_time = run.status_after(hold, 'fcu_mode_mismatch', 'STANDBY')
    release_mode, mode_frames = run.check_stop(hold, release=True)
    manual = change_mode(run, MANUAL)
    active_rc(manual)
    critical = set_voltage(run, 9.8)
    fault_time = run.status_after(critical, 'critical_battery', 'FAILSAFE')
    release_fault, fault_frames = run.check_stop(critical, release=True)
    ch1, _, ch3, *_ = packet.channels()
    return (f'切模式上报/释放 {ms(mode_time - hold):.1f}/{release_mode:.1f}，'
            f'故障上报/释放 {ms(fault_time - critical):.1f}/{release_fault:.1f}',
            f'错配退出码 1，CH1/CH3 为 {ch1}/{ch3} μs，'
            f'切模式和故障后分别连续 {mode_frames}/{fault_frames} 帧 18 通道全零')


DRIVERS = (
    system_time, two_waypoints, waypoint_update_clear, lose_local_position, kill_controller,
    geofence, guided_hold, battery_fault, manual_rc,
)


def run_scenario(node, env, logs, args, number):
    run = Run(node, env, logs, args.profile, args.vehicle_params, number)
    try:
        run.wait('MAVROS FCU connection and live odometry',
                 lambda: run.rover.link.port is not None and run.odom is not None and
                 run.status.get('fcu_mode') == ('MANUAL' if number == 9 else 'GUIDED'))
        response, evidence = DRIVERS[number - 1](run)
        check(run.process.proc.poll() is None, 'launch parent did not survive the scenario')
        run.process.pid('mavros_node')
        check(not run.rover.unauthorized, f'unauthorized MAVLink traffic: {run.rover.unauthorized}')
        return response, evidence
    finally:
        run.stop()


def write_report(path, results, logs, started, domain):
    def cell(value):
        return str(value).replace('|', '&#124;').replace('\n', ' ')

    def ros_package_version(name):
        manifest = Path(get_package_share_directory(name)) / 'package.xml'
        return ElementTree.parse(manifest).getroot().findtext('version')

    passed = sum(state == 'PASS' for _, state, _, _ in results)
    lines = [
        '# Milestone 3 MAVROS SITL 安全验收',
        '',
        f'运行时间 {started.astimezone().isoformat(timespec="seconds")}，'
        f'隔离 ROS_DOMAIN_ID={domain}，已选场景 {passed}/{len(results)} 通过。',
        f'原始 launch 日志位于 `{os.path.relpath(logs, path.parent)}`。',
        '',
        f'环境为 {platform.freedesktop_os_release()["PRETTY_NAME"]}（{platform.machine()}）、ROS 2 Jazzy、'
        f'Nav2 {ros_package_version("nav2_controller")}、MAVROS {ros_package_version("mavros")}、'
        f'pymavlink {version("pymavlink")}。',
        '',
        '实际运行 `mavros_node`、USV Nav2 栈、任务适配器和 FCU 桥接节点。回环 TCP 上的 Python 船模'
        '提供 MAVLink v2 FCU 端点并根据实际收到的速度指令推进动力学。回环 UDP 上的 GCS 端点'
        '通过 Mission Planner 兼容的 MAVLink 任务协议上传或清空任务。',
        '',
        '所有时延采用同一进程的单调时钟，从对应注入、航点上传或任务清空发出起算。'
        '归零和释放以持续安全序列的首个 MAVLink 帧计时，随后观察至少 650 ms 的连续安全输出。'
        '里程计断流以最后一帧 `LOCAL_POSITION_NED` 后 1.0 s 为故障门限，'
        '要求在门限后的 1.0 s 内归零并上报 `odom_timeout`，表中同时记录从断流开始的时间。',
        'MicoAir743 回归使用 `time_unix_usec=3160000000000000`，对应 2070-02-19 01:46:40 UTC。',
        '',
        '| # | 场景 | 结果 | 响应（ms） | 实测证据 |',
        '|---:|---|:---:|---|---|',
    ]
    for number, state, timing, evidence in results:
        lines.append('| ' + ' | '.join(map(cell, (
            number, SCENARIOS[number - 1], state, timing, evidence))) + ' |')
    lines += [
        '',
        '每项 PASS 均要求该场景的启动进程组清空，且 FCU 端收到的非授权改模式和解锁/上锁报文为 0。',
        'RC 测试使用固定推力输入覆盖桥接及 MAVROS 链路。CH1 和 CH3 为实际覆写的通道，'
        '零值释放这两路，CH9–CH18 的零值按 MAVLink 规则忽略。'
        '[MAVLink RC_CHANNELS_OVERRIDE](https://mavlink.io/en/messages/common.html#RC_CHANNELS_OVERRIDE)',
        '',
        '## 复现',
        '',
        '本机 Python 3 环境需可导入 `pymavlink`，MAVROS 使用已安装的 GeographicLib EGM96-5 geoid 数据。',
        '在工作空间根目录执行以下命令。',
        '',
        '```bash',
        'source /opt/ros/jazzy/setup.bash',
        'source install/setup.bash',
        'ros2 run usv_sim_bringup run_m3_sitl_safety.py',
        '```',
        '',
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('\n'.join(lines), encoding='utf-8')


def main():
    config = Path(get_package_share_directory('usv_nav2_bringup')) / 'config'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, default=config / 'nav2_params_sim_fast.yaml')
    parser.add_argument('--vehicle-params', type=Path, default=config / 'usv_vehicle_params.yaml')
    parser.add_argument('--log-dir', type=Path, default=Path('log/m3_sitl'))
    parser.add_argument('--report', type=Path, help='Write the Markdown report here')
    parser.add_argument('--scenario', type=int, choices=range(1, 10), action='append',
                        help='Only run this scenario. Repeat to select multiple scenarios.')
    args = parser.parse_args()
    numbers = sorted(set(args.scenario or range(1, 10)))
    started = datetime.now(timezone.utc)
    logs = (args.log_dir / started.strftime('%Y%m%dT%H%M%S.%fZ')).resolve()
    for directory in (logs / 'ros', logs / 'tmp'):
        directory.mkdir(parents=True)
    report = args.report or (Path('docs/m3_sitl_safety.md') if len(numbers) == 9
                             else logs / 'report.md')
    print(f'M3 SITL logs: {logs}', flush=True)
    domain = random.SystemRandom().randrange(20, 101)
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_STATIC_PEERS='', ROS_LOG_DIR=str(logs / 'ros'), TMPDIR=str(logs / 'tmp'))
    env.pop('ROS_LOCALHOST_ONLY', None)
    os.environ.update({key: env[key] for key in (
        'ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS', 'ROS_LOG_DIR')})
    os.environ.pop('ROS_LOCALHOST_ONLY', None)

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    results = []
    rclpy.init(domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    try:
        for number in numbers:
            node = rclpy.create_node(f'm3_sitl_acceptance_{number}')
            try:
                print(f'[{number}/9] {SCENARIOS[number - 1]}', flush=True)
                response, evidence = run_scenario(node, env, logs, args, number)
                results.append((number, 'PASS', response, evidence))
                print(f'  PASS {response} ms', flush=True)
            except Exception as error:
                results.append((number, 'FAIL', '—', str(error)))
                traceback.print_exc()
            finally:
                node.destroy_node()
    except KeyboardInterrupt:
        print('M3 SITL interrupted', file=sys.stderr)
    finally:
        rclpy.try_shutdown()
        write_report(report, results, logs, started, domain)
    passed = sum(state == 'PASS' for _, state, _, _ in results)
    print(f'{passed}/{len(numbers)} PASS; report: {report}', flush=True)
    return 0 if passed == len(numbers) else 1


if __name__ == '__main__':
    sys.exit(main())
