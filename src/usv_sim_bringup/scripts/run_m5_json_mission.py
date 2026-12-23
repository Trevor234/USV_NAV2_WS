#!/usr/bin/env python3
"""End-to-end 5G WebSocket JSON mission & multi-mode SITL validation (M5)."""

import json
import math
import os
from pathlib import Path
import socket
import sys
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
import yaml

WS_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(WS_ROOT / 'scripts'))

from gcs_ws_mission import SimpleWsClient  # noqa: E402
from run_m3_sitl_safety import (  # noqa: E402
    GUIDED,
    Launch,
    ORIGIN,
    Rover,
    check,
    coordinate,
    NOW,
)
ORIGIN_LAT, ORIGIN_LON = ORIGIN


def enu_to_latlon(east: float, north: float) -> tuple[float, float]:
    lat_i, lon_i = coordinate(east, north)
    return lat_i / 1e7, lon_i / 1e7


def free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def wait_ws_telemetry(run, ws: SimpleWsClient, cond, desc: str, timeout: float = 10.0) -> dict:
    deadline = NOW() + timeout
    last = None
    while NOW() < deadline:
        run.pump()
        msg = ws.poll_json(timeout=0.02)
        if msg and msg.get('type') == 'telemetry':
            last = msg
            if cond(msg):
                return msg
    raise TimeoutError(f'Timed out waiting for WS telemetry ({desc}); last={last}')


class JsonSitlRun:
    def __init__(self, node, env, logs: Path, profile: Path, vehicle_file: Path, name: str):
        self.node = node
        self.vehicle = yaml.safe_load(vehicle_file.read_text(encoding='utf-8'))
        self.rover = Rover(self.vehicle, GUIDED)
        self.ws_port = free_tcp_port()
        self.token = 'sitl-test-token'
        self.bridge_status = {}
        self.mission_status = {}
        self.bridge_states_seen = []
        self.mission_states_seen = []
        self.max_vx_seen = 0.0
        self.odom = None

        qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs = [
            node.create_subscription(String, '/usv/fcu_bridge/status', self._on_bridge, qos),
            node.create_subscription(String, '/usv/mission_adapter/status', self._on_mission, qos),
            node.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data),
        ]

        run_env = env.copy()
        run_env['USV_MISSION_WS_TOKEN'] = self.token
        launch_args = [
            'ros2', 'launch', 'usv_sim_bringup', 'sitl_nav2.launch.py',
            f'fcu_url:=tcp://127.0.0.1:{self.rover.port}',
            f'params_file:={profile}',
            f'vehicle_params:={vehicle_file}',
            'mission_source:=json',
            'enable_ws_gateway:=true',
            'ws_bind_address:=127.0.0.1',
            f'ws_port:={self.ws_port}',
        ]
        self.process = Launch(launch_args, run_env, logs / f'{name}.log')

    def _on_bridge(self, msg):
        self.bridge_status = json.loads(msg.data)
        self.bridge_states_seen.append(
            (self.bridge_status.get('state'), tuple(self.bridge_status.get('reasons', [])))
        )

    def _on_mission(self, msg):
        self.mission_status = json.loads(msg.data)
        st = self.mission_status.get('state')
        if not self.mission_states_seen or self.mission_states_seen[-1] != st:
            self.mission_states_seen.append(st)

    def _on_odom(self, msg):
        self.odom = msg

    def pump(self):
        self.rover.pump()
        if self.rover.velocity:
            self.max_vx_seen = max(self.max_vx_seen, self.rover.velocity[-1].message.vx)
        rclpy.spin_once(self.node, timeout_sec=0.008)

    def wait(self, desc: str, cond, timeout: float = 40.0):
        deadline = NOW() + timeout
        while NOW() < deadline:
            self.pump()
            val = cond()
            if val:
                return val
            check(self.process.proc.poll() is None, f'Launch exited. See {self.process.log}')
        raise TimeoutError(
            f'{desc}. bridge={self.bridge_status}, mission={self.mission_status}, '
            f'rover=({self.rover.x:.2f},{self.rover.y:.2f},yaw={self.rover.yaw:.2f},u={self.rover.u:.2f}). '
            f'See {self.process.log}'
        )

    def wait_ready(self):
        self.wait('MAVROS connected and odometry flowing', lambda: self.odom is not None, 25.0)
        self.wait(
            'Nav2 lifecycle active',
            lambda: 'Managed nodes are active' in self.process.log.read_text(
                encoding='utf-8', errors='replace'),
            35.0,
        )
        # Ensure FCU home_position is published to MAVROS
        self.rover.link.mav.home_position_send(
            *coordinate(0, 0), 0, 0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0
        )
        self.wait(
            'mission_adapter received home_position',
            lambda: self.mission_status.get('home_available') is True,
            15.0,
        )

    def connect_ws(self, token=None) -> SimpleWsClient:
        tok = self.token if token is None else token
        return SimpleWsClient(f'ws://127.0.0.1:{self.ws_port}/ws/mission', token=tok, timeout=5.0)

    def close(self):
        for sub in self.subs:
            self.node.destroy_subscription(sub)
        self.process.stop(self.pump)
        self.rover.close()


def scenario_multimode_and_speed_override(node, env, logs, real_safe, vehicle):
    run = JsonSitlRun(node, env, logs, real_safe, vehicle, 'm5-01-multimode')
    ws = None
    try:
        run.wait_ready()

        # 1. Unauthorized WebSocket must be rejected
        rejected_unauth = False
        try:
            bad = run.connect_ws(token='wrong-token')
            bad.close()
        except ConnectionError:
            rejected_unauth = True
        check(rejected_unauth, 'WebSocket accepted invalid auth token')

        ws = run.connect_ws()

        # 1b. Verify live 5G WebSocket telemetry (position, heading, speed, battery, FCU mode)
        t0 = wait_ws_telemetry(
            run,
            ws,
            lambda m: (
                m['fcu']['connected'] is True
                and m['fcu']['armed'] is True
                and m['fcu']['mode'] == 'GUIDED'
                and m['position']['source'] == 'gnss'
                and m['gnss']['fix_type'] == 6
                and m['battery']['voltage_v'] is not None
                and m['home']['available'] is True
            ),
            'initial FCU + GNSS + battery + home telemetry',
            timeout=10.0,
        )
        check(abs(t0['position']['lat'] - ORIGIN_LAT) < 1e-4, f'Unexpected telemetry lat: {t0}')
        check(abs(t0['position']['lon'] - ORIGIN_LON) < 1e-4, f'Unexpected telemetry lon: {t0}')
        check(abs(t0['attitude']['heading_deg'] - 90.0) < 5.0, f'Unexpected heading_deg: {t0}')
        check(abs(t0['battery']['voltage_v'] - 26.8) < 0.1, f'Unexpected battery_v: {t0}')
        check(t0['battery']['cells'] == 7, f'Unexpected battery cells: {t0}')
        check(abs(t0['battery']['low_v'] - 25.2) < 1e-3, f'Unexpected battery low_v: {t0}')
        check(abs(t0['battery']['critical_v'] - 24.5) < 1e-3, f'Unexpected battery critical_v: {t0}')
        check(t0['gnss']['satellites'] == 18, f'Unexpected satellites: {t0}')
        check(abs(t0['gnss']['hdop'] - 0.65) < 0.05, f'Unexpected hdop: {t0}')
        check(t0['safety']['geofence_radius_m'] == 200.0, f'Unexpected geofence: {t0}')

        # 2. Invalid JSON rejected cleanly
        ws.send_json({
            'type': 'mission', 'version': 1, 'mission_id': 'bad-speed', 'seq': 1,
            'waypoints': [{'lat': ORIGIN_LAT + 0.0001, 'lon': ORIGIN_LON, 'speed_mps': -1.0}],
        })
        ack = ws.recv_ack(1)
        check(ack['result'] == 'rejected', f'Expected rejected ack, got {ack}')

        # 3. Upload real multi-mode mission with > 0.8 m/s speed override (1.5 m/s)
        wp1_lat, wp1_lon = enu_to_latlon(22.0, 0.0)
        wp2_lat, wp2_lon = enu_to_latlon(32.0, 0.0)
        wp3_lat, wp3_lon = enu_to_latlon(38.0, 0.0)
        mission = {
            'type': 'mission',
            'version': 1,
            'mission_id': 'm5-full',
            'seq': 2,
            'default_hold_radius_m': 2.5,
            'on_complete': 'rtl_home',
            'waypoints': [
                {'id': 1, 'lat': wp1_lat, 'lon': wp1_lon, 'speed_mps': 1.5, 'mode': 'normal'},
                {
                    'id': 2, 'lat': wp2_lat, 'lon': wp2_lon,
                    'speed_mps': 0.5, 'mode': 'hold', 'hold_s': 6.0,
                    'hold_type': 'station_keep', 'hold_radius_m': 2.5,
                },
                {
                    'id': 3, 'lat': wp3_lat, 'lon': wp3_lon,
                    'mode': 'heading_hold', 'heading_deg': 180.0, 'hold_s': 2.0,
                },
            ],
        }
        ws.send_json(mission)
        ack = ws.recv_ack(2)
        check(ack['result'] == 'accepted', f'Mission rejected: {ack}')

        # Verify speed override > 0.8 m/s passes all 3 layers (MPPI -> Smoother -> FCU bridge)
        run.wait(
            'speed override > 1.0 m/s reached FCU (above default 0.8 m/s)',
            lambda: run.max_vx_seen > 1.0,
            25.0,
        )

        # Verify moving telemetry over WebSocket reflects surge speed & east displacement
        t_move = wait_ws_telemetry(
            run,
            ws,
            lambda m: (
                m['velocity']['surge_mps'] is not None
                and m['velocity']['surge_mps'] > 0.3
                and m['position']['east_m'] is not None
                and m['position']['east_m'] > 1.0
                and m['safety']['bridge_state'] == 'ACTIVE'
            ),
            'in-motion surge speed and ACTIVE bridge telemetry',
            timeout=10.0,
        )
        check(t_move['velocity']['ground_speed_mps'] >= t_move['velocity']['surge_mps'] - 1e-3,
              f'Invalid ground_speed_mps: {t_move}')

        # Wait until boat arrives at wp2 and enters HOLDING
        run.wait(
            'entered HOLDING at waypoint 2',
            lambda: run.mission_status.get('state') == 'HOLDING' and
            run.mission_status.get('current_waypoint_id') == 2,
            60.0,
        )

        # Verify hold heartbeat keeps bridge in STANDBY + mission_hold (NO FAILSAFE!)
        run.wait(
            'FCU bridge entered STANDBY + mission_hold without cmd_timeout FAILSAFE',
            lambda: run.bridge_status.get('state') == 'STANDBY' and
            'mission_hold' in run.bridge_status.get('reasons', []),
            5.0,
        )

        # Inject 3.2 m drift (> 2.5 m default radius) to trigger Plan 2A HOLD_RETURNING
        run.rover.x += 3.2
        run.rover.local_position()
        run.wait(
            'drift > 2.5 m triggered HOLD_RETURNING',
            lambda: 'HOLD_RETURNING' in run.mission_states_seen,
            10.0,
        )

        # Wait for heading_hold Spin at wp3 and subsequent rtl_home return to (0, 0)
        run.wait(
            'entered RETURNING (rtl_home) after wp3 heading_hold',
            lambda: run.mission_status.get('state') == 'RETURNING',
            90.0,
        )
        run.wait(
            'mission SUCCEEDED back at home',
            lambda: run.mission_status.get('state') == 'SUCCEEDED',
            120.0,
        )
        home_err = math.hypot(run.rover.x, run.rover.y)
        check(home_err <= 2.5, f'rtl_home terminal error too large: {home_err:.2f} m')
        check(not run.rover.unauthorized, f'Unauthorized MAVLink cmds: {run.rover.unauthorized}')
        print(
            f'[PASS] Scenario 1: max_vx={run.max_vx_seen:.2f} m/s (>0.8), '
            f'states={run.mission_states_seen}, home_err={home_err:.2f} m',
            flush=True,
        )
    finally:
        if ws is not None:
            ws.close()
        run.close()


def scenario_commands_clamp_rtl_point_and_estop(node, env, logs, sim_fast, vehicle):
    run = JsonSitlRun(node, env, logs, sim_fast, vehicle, 'm5-02-commands')
    ws = None
    try:
        run.wait_ready()
        ws = run.connect_ws()

        # 1. Speed above 2.8 m/s ceiling clamps with warning
        wp_lat, wp_lon = enu_to_latlon(35.0, 0.0)
        rtl_lat, rtl_lon = enu_to_latlon(8.0, 6.0)
        ws.send_json({
            'type': 'mission', 'version': 1, 'mission_id': 'm5-cmd', 'seq': 10,
            'waypoints': [{'id': 1, 'lat': wp_lat, 'lon': wp_lon, 'speed_mps': 4.2, 'mode': 'normal'}],
        })
        ack = ws.recv_ack(10)
        check(ack['result'] == 'accepted_with_warnings', f'Expected warning ack, got {ack}')
        check(ack['warnings'][0]['applied'] == 2.8, f'Expected clamp to 2.8, got {ack}')

        run.wait('mission NAVIGATING', lambda: run.mission_status.get('state') == 'NAVIGATING', 15.0)
        run.wait('boat moving', lambda: run.rover.x > 2.0, 15.0)

        # 2. Pause -> PAUSED -> Resume -> NAVIGATING
        ws.send_json({'type': 'command', 'version': 1, 'seq': 11, 'command': 'pause'})
        check(ws.recv_ack(11)['result'] == 'accepted', 'pause rejected')
        run.wait('entered PAUSED', lambda: run.mission_status.get('state') == 'PAUSED', 10.0)

        ws.send_json({'type': 'command', 'version': 1, 'seq': 12, 'command': 'resume'})
        check(ws.recv_ack(12)['result'] == 'accepted', 'resume rejected')
        run.wait('resumed NAVIGATING', lambda: run.mission_status.get('state') == 'NAVIGATING', 10.0)

        # 3. Live rtl_point command -> navigates to specified (8, 6)
        ws.send_json({
            'type': 'command', 'version': 1, 'seq': 13, 'command': 'rtl_point',
            'rtl_target': {'lat': rtl_lat, 'lon': rtl_lon}, 'speed_mps': 1.2,
        })
        check(ws.recv_ack(13)['result'] == 'accepted', 'rtl_point rejected')
        run.wait('entered RETURNING (rtl_point)', lambda: run.mission_status.get('state') == 'RETURNING', 10.0)
        run.wait('rtl_point SUCCEEDED', lambda: run.mission_status.get('state') == 'SUCCEEDED', 45.0)
        err = math.hypot(run.rover.x - 8.0, run.rover.y - 6.0)
        check(err <= 2.5, f'rtl_point error too large: {err:.2f} m')

        # 4. Estop locks out missions until clear_estop & reflects in telemetry
        ws.send_json({'type': 'command', 'version': 1, 'seq': 14, 'command': 'estop'})
        check(ws.recv_ack(14)['result'] == 'accepted', 'estop rejected')
        run.wait('entered ESTOP', lambda: run.mission_status.get('state') == 'ESTOP', 10.0)

        run.rover.voltage = 24.4
        run.rover.battery()
        wait_ws_telemetry(
            run,
            ws,
            lambda m: (
                m['safety']['estop_active'] is True
                and 'low_battery' in m['safety']['reasons']
                and m['battery']['voltage_v'] is not None
                and abs(m['battery']['voltage_v'] - 24.4) < 0.1
            ),
            'estop_active=true, low_battery reason, and 24.4V (7S low) battery telemetry',
            timeout=10.0,
        )

        ws.send_json({
            'type': 'mission', 'version': 1, 'mission_id': 'm5-blocked', 'seq': 15,
            'waypoints': [{'lat': wp_lat, 'lon': wp_lon}],
        })
        check(ws.recv_ack(15)['result'] == 'rejected', 'Mission was not blocked during ESTOP')

        ws.send_json({'type': 'command', 'version': 1, 'seq': 16, 'command': 'clear_estop'})
        check(ws.recv_ack(16)['result'] == 'accepted', 'clear_estop rejected')
        run.wait('cleared ESTOP', lambda: run.mission_status.get('estop_active') is False, 10.0)

        check(not run.rover.unauthorized, f'Unauthorized MAVLink cmds: {run.rover.unauthorized}')
        print(
            f'[PASS] Scenario 2: clamp+pause/resume+rtl_point(err={err:.2f} m)+estop OK',
            flush=True,
        )
    finally:
        if ws is not None:
            ws.close()
        run.close()


def main() -> int:
    bringup = Path(get_package_share_directory('usv_nav2_bringup')) / 'config'
    sim_config = Path(get_package_share_directory('usv_sim_bringup')) / 'config'
    vehicle = bringup / 'usv_vehicle_params.yaml'
    real_safe = bringup / 'nav2/profiles/real_safe.yaml'
    sim_fast = sim_config / 'sim_fast.yaml'

    logs = WS_ROOT / 'log' / 'm5_json_sitl' / time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())
    logs.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '97'
    os.environ['ROS_DOMAIN_ID'] = '97'

    rclpy.init()
    node = rclpy.create_node('m5_json_sitl_verifier')
    try:
        scenario_multimode_and_speed_override(node, env, logs, real_safe, vehicle)
        scenario_commands_clamp_rtl_point_and_estop(node, env, logs, sim_fast, vehicle)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print('ALL M5 JSON WEBSOCKET SITL SCENARIOS PASSED', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
