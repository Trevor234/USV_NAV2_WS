"""Verify field startup check and small/large lake loop test scripts end-to-end."""

import base64
import hashlib
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import threading
import time

import pytest


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPTS_DIR = REPO_ROOT / 'scripts'
SHELL_SCRIPTS = (
    SCRIPTS_DIR / 'field_startup_check.sh',
    SCRIPTS_DIR / 'field_small_lake_test.sh',
    SCRIPTS_DIR / 'field_large_lake_test.sh',
)

if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import field_trial_runner as runner  # noqa: E402


class MockMissionWsServer:
    """Minimal stdlib RFC 6455 server simulating usv_mission_adapter WebSocket gateway."""

    GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'

    def __init__(
        self,
        trigger_estop_on_mission: int | None = None,
        battery_v: float = 27.2,
        fix_type: int = 6,
        fcu_mode: str = 'GUIDED',
        fcu_armed: bool = True,
    ):
        self.trigger_estop_on_mission = trigger_estop_on_mission
        self.battery_v = battery_v
        self.fix_type = fix_type
        self.fcu_mode = fcu_mode
        self.fcu_armed = fcu_armed
        self.received_missions: list[dict] = []
        self.received_commands: list[dict] = []
        self._stop = threading.Event()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(('127.0.0.1', 0))
        self.port = self._sock.getsockname()[1]
        self._sock.listen(4)
        self._sock.settimeout(0.2)
        self._thread = threading.Thread(target=self._serve, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        try:
            self._sock.close()
        except OSError:
            pass
        self._thread.join(timeout=2.0)

    @staticmethod
    def _send_text(conn: socket.socket, text: str) -> None:
        payload = text.encode('utf-8')
        header = bytearray([0x81])
        n = len(payload)
        if n < 126:
            header.append(n)
        elif n < 65536:
            header.append(126)
            header.extend(struct.pack('!H', n))
        else:
            header.append(127)
            header.extend(struct.pack('!Q', n))
        conn.sendall(bytes(header) + payload)

    @staticmethod
    def _recv_exact(conn: socket.socket, buf: bytearray, n: int) -> bytes:
        while len(buf) < n:
            chunk = conn.recv(max(4096, n - len(buf)))
            if not chunk:
                raise ConnectionError('EOF')
            buf.extend(chunk)
        out = bytes(buf[:n])
        del buf[:n]
        return out

    def _recv_frame(self, conn: socket.socket, buf: bytearray) -> str | None:
        b0, b1 = self._recv_exact(conn, buf, 2)
        opcode = b0 & 0x0F
        masked = (b1 & 0x80) != 0
        length = b1 & 0x7F
        if length == 126:
            length = struct.unpack('!H', self._recv_exact(conn, buf, 2))[0]
        elif length == 127:
            length = struct.unpack('!Q', self._recv_exact(conn, buf, 8))[0]
        mask = self._recv_exact(conn, buf, 4) if masked else b''
        payload = self._recv_exact(conn, buf, length)
        if masked:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        if opcode == 0x8:
            return None
        if opcode == 0x9:
            conn.sendall(bytes([0x8A, len(payload)]) + payload)
            return ''
        return payload.decode('utf-8')

    def _serve(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._sock.accept()
            except OSError:
                continue
            with conn:
                conn.settimeout(1.0)
                buf = bytearray()
                while b'\r\n\r\n' not in buf and not self._stop.is_set():
                    try:
                        chunk = conn.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    buf.extend(chunk)
                if b'\r\n\r\n' not in buf:
                    continue
                head_end = buf.index(b'\r\n\r\n')
                headers_raw = bytes(buf[:head_end]).decode('ascii', errors='replace')
                del buf[:head_end + 4]

                ws_key = ''
                for line in headers_raw.split('\r\n')[1:]:
                    if line.lower().startswith('sec-websocket-key:'):
                        ws_key = line.split(':', 1)[1].strip()
                accept = base64.b64encode(
                    hashlib.sha1((ws_key + self.GUID).encode('ascii')).digest(),
                ).decode('ascii')
                conn.sendall((
                    'HTTP/1.1 101 Switching Protocols\r\n'
                    'Upgrade: websocket\r\n'
                    'Connection: Upgrade\r\n'
                    f'Sec-WebSocket-Accept: {accept}\r\n\r\n'
                ).encode('ascii'))

                # Send initial telemetry so readiness checks evaluate immediately.
                self._send_text(conn, json.dumps({
                    'type': 'telemetry',
                    'version': 1,
                    'fcu': {'connected': True, 'armed': self.fcu_armed, 'mode': self.fcu_mode},
                    'position': {'lat': 30.8881, 'lon': 121.8952, 'source': 'gnss'},
                    'gnss': {'fix_type': self.fix_type, 'satellites': 18, 'hdop': 0.7},
                    'attitude': {'heading_deg': 90.0},
                    'velocity': {'ground_speed_mps': 0.7},
                    'battery': {'voltage_v': self.battery_v},
                    'safety': {'bridge_state': 'ACTIVE', 'estop_active': False},
                }))

                while not self._stop.is_set():
                    try:
                        text = self._recv_frame(conn, buf)
                    except socket.timeout:
                        continue
                    except (ConnectionError, OSError):
                        break
                    if text is None:
                        break
                    if not text:
                        continue
                    msg = json.loads(text)
                    mtype = msg.get('type')
                    if mtype == 'mission':
                        self.received_missions.append(msg)
                        idx = len(self.received_missions)
                        self._send_text(conn, json.dumps({
                            'type': 'ack',
                            'version': 1,
                            'seq': msg['seq'],
                            'mission_id': msg['mission_id'],
                            'result': 'accepted',
                            'warnings': [],
                            'errors': [],
                        }))
                        if self.trigger_estop_on_mission == idx:
                            self._send_text(conn, json.dumps({
                                'type': 'status',
                                'version': 1,
                                'mission_id': msg['mission_id'],
                                'state': 'ESTOP',
                                'estop_active': True,
                            }))
                            continue
                        # Emit NAVIGATING then terminal HOLDING / SUCCEEDED.
                        self._send_text(conn, json.dumps({
                            'type': 'status',
                            'version': 1,
                            'mission_id': msg['mission_id'],
                            'state': 'NAVIGATING',
                            'current_index': 0,
                            'waypoint_count': len(msg.get('waypoints', [])),
                            'fcu_bridge_state': 'ACTIVE',
                            'hold_remaining_s': 0.0,
                            'estop_active': False,
                        }))
                        final_state = 'HOLDING' if msg.get('on_complete') == 'hold' else 'SUCCEEDED'
                        self._send_text(conn, json.dumps({
                            'type': 'status',
                            'version': 1,
                            'mission_id': msg['mission_id'],
                            'state': final_state,
                            'current_index': max(0, len(msg.get('waypoints', [])) - 1),
                            'waypoint_count': len(msg.get('waypoints', [])),
                            'fcu_bridge_state': 'ACTIVE',
                            'hold_remaining_s': 0.0,
                            'estop_active': False,
                        }))
                    elif mtype == 'command':
                        self.received_commands.append(msg)


@pytest.mark.parametrize('script', SHELL_SCRIPTS, ids=lambda p: p.name)
def test_shell_scripts_syntax_executable_and_help(script):
    assert script.is_file()
    assert os.access(script, os.X_OK), f'{script.name} must be executable'
    res = subprocess.run(['bash', '-n', str(script)], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stderr
    help_res = subprocess.run([str(script), '--help'], capture_output=True, text=True, check=False)
    assert help_res.returncode == 0, help_res.stderr
    assert '用法:' in help_res.stdout
    content = script.read_text(encoding='utf-8')
    assert 'USV_NTRIP_PASSWORD=' not in content
    assert 'USV_MISSION_WS_TOKEN=' not in content


def test_lake_route_selection_matches_manifest():
    missions_dir = runner.resolve_missions_dir(None)
    small = [r['route_id'] for r in runner.select_lake_routes(missions_dir, 'small', '')]
    large = [r['route_id'] for r in runner.select_lake_routes(missions_dir, 'large', '')]
    assert small == ['S1', 'S2', 'S3', 'S4']
    assert large == [
        'B1_fwd', 'B1_rev', 'B2_fwd', 'B2_rev', 'B3_fwd', 'B3_rev',
        'B4', 'B5', 'B6', 'B7', 'B8',
    ]


def test_small_lake_script_two_full_loops_via_mock_ws():
    server = MockMissionWsServer()
    server.start()
    try:
        proc = subprocess.run(
            [
                str(SCRIPTS_DIR / 'field_small_lake_test.sh'),
                '--attach',
                '--ws-port', str(server.port),
                '--warmup', '0.1',
                '--route-gap', '0.05',
                '--loop-pause', '0.2',
                '--max-loops', '2',
            ],
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )
        assert proc.returncode == 0, proc.stdout + proc.stderr
    finally:
        server.stop()

    ids = [m['mission_id'] for m in server.received_missions]
    assert ids == [
        'small-r1-S1', 'small-r1-S2', 'small-r1-S3', 'small-r1-S4',
        'small-r2-S1', 'small-r2-S2', 'small-r2-S3', 'small-r2-S4',
    ]
    seqs = [m['seq'] for m in server.received_missions]
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    assert all(m['auto_start'] is True for m in server.received_missions)
    assert all(m['on_complete'] == 'hold' for m in server.received_missions)


def test_large_lake_script_all_eleven_routes_via_mock_ws():
    server = MockMissionWsServer()
    server.start()
    try:
        proc = subprocess.run(
            [
                str(SCRIPTS_DIR / 'field_large_lake_test.sh'),
                '--attach',
                '--ws-port', str(server.port),
                '--warmup', '0.1',
                '--route-gap', '0.02',
                '--loop-pause', '0.1',
                '--max-loops', '1',
            ],
            capture_output=True,
            text=True,
            timeout=25,
            check=False,
        )
        assert proc.returncode == 0, proc.stdout + proc.stderr
    finally:
        server.stop()

    ids = [m['mission_id'] for m in server.received_missions]
    assert ids == [
        'large-r1-B1_fwd', 'large-r1-B1_rev',
        'large-r1-B2_fwd', 'large-r1-B2_rev',
        'large-r1-B3_fwd', 'large-r1-B3_rev',
        'large-r1-B4', 'large-r1-B5', 'large-r1-B6', 'large-r1-B7', 'large-r1-B8',
    ]


def test_estop_immediately_halts_loop():
    server = MockMissionWsServer(trigger_estop_on_mission=2)
    server.start()
    try:
        proc = subprocess.run(
            [
                str(SCRIPTS_DIR / 'field_small_lake_test.sh'),
                '--attach',
                '--ws-port', str(server.port),
                '--warmup', '0.1',
                '--route-gap', '0.02',
                '--loop-pause', '0.1',
                '--max-loops', '2',
            ],
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )
        assert proc.returncode == 4, proc.stdout + proc.stderr
    finally:
        server.stop()

    assert [m['mission_id'] for m in server.received_missions] == ['small-r1-S1', 'small-r1-S2']


def test_critical_battery_blocks_launch_before_first_route():
    server = MockMissionWsServer(battery_v=24.1)
    server.start()
    try:
        proc = subprocess.run(
            [
                str(SCRIPTS_DIR / 'field_large_lake_test.sh'),
                '--attach',
                '--ws-port', str(server.port),
                '--warmup', '0.1',
                '--routes', 'B1_fwd',
                '--max-loops', '1',
            ],
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
        assert proc.returncode == 3, proc.stdout + proc.stderr
    finally:
        server.stop()

    assert server.received_missions == []


def test_readiness_gates_pass_when_rtk_fixed_and_guided_armed():
    server = MockMissionWsServer(fix_type=6, fcu_mode='GUIDED', fcu_armed=True)
    server.start()
    try:
        proc = subprocess.run(
            [
                str(SCRIPTS_DIR / 'field_small_lake_test.sh'),
                '--attach',
                '--ws-port', str(server.port),
                '--warmup', '0.1',
                '--route-gap', '0.02',
                '--routes', 'S1',
                '--require-rtk-fixed',
                '--wait-fcu-ready',
                '--max-loops', '1',
            ],
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
        assert proc.returncode == 0, proc.stdout + proc.stderr
    finally:
        server.stop()

    assert [m['mission_id'] for m in server.received_missions] == ['small-r1-S1']


def test_lake_scripts_default_to_expected_trial_profiles():
    expected = {
        'field_small_lake_test.sh': 'lake_trials',
        'field_large_lake_test.sh': 'large_lake',
    }
    for script_name, profile in expected.items():
        content = (SCRIPTS_DIR / script_name).read_text(encoding='utf-8')
        assert f'TRIAL_PROFILE="{profile}"' in content, script_name
        assert '"trial_profile:=${TRIAL_PROFILE}"' in content, script_name
        assert '--trial-profile)' in content, script_name


def test_deploy_orin_packages_field_trial_scripts_and_sources_install_before_test():
    deploy_script = SCRIPTS_DIR / 'deploy' / 'deploy_orin.sh'
    if not deploy_script.is_file():
        pytest.skip('deploy_orin.sh is absent in release snapshot')
    res = subprocess.run(['bash', '-n', str(deploy_script)], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stderr
    content = deploy_script.read_text(encoding='utf-8')
    for required in (
        'field_startup_check.sh',
        'field_small_lake_test.sh',
        'field_large_lake_test.sh',
        'field_trial_runner.py',
    ):
        assert required in content, f'deploy_orin.sh missing {required}'
    assert content.index('source ./install/local_setup.bash') < content.index('colcon test ')

