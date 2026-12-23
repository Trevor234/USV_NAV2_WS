"""Verify NTRIP RTK launch wiring, credential isolation, and loopback RTCM injection."""

import base64
import json
import os
from pathlib import Path
import socket
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
import pytest
import yaml

from test_lidar_integration import bringup_share, inspect_launch, load_yaml


NTRIP_NODE = ('usv_fcu_bridge', 'ntrip_rtcm_node')


def _crc24q(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


def _build_rtcm3(msg_type: int, payload_len: int) -> bytes:
    payload = bytearray((i * 29 + 7) & 0xFF for i in range(payload_len))
    if payload_len >= 2:
        payload[0] = (msg_type >> 4) & 0xFF
        payload[1] = ((msg_type & 0x0F) << 4) | (payload[1] & 0x0F)
    header = bytes([0xD3, (payload_len >> 8) & 0x03, payload_len & 0xFF])
    body = header + bytes(payload)
    crc = _crc24q(body)
    return body + bytes([(crc >> 16) & 0xFF, (crc >> 8) & 0xFF, crc & 0xFF])


def test_ntrip_template_has_no_secrets_and_valid_defaults(bringup_share):
    cfg = load_yaml(bringup_share / 'config/hardware/ntrip_params.yaml.example')
    params = cfg['ntrip_rtcm_node']['ros__parameters']
    assert params['host'] == 'caster.example.invalid'
    assert params['mountpoint'] == '<NTRIP_MOUNTPOINT>'
    assert params['username'] == ''
    assert params['password'] == ''
    assert params['host_env'] == 'USV_NTRIP_HOST'
    assert params['port_env'] == 'USV_NTRIP_PORT'
    assert params['mountpoint_env'] == 'USV_NTRIP_MOUNTPOINT'
    assert params['username_env'] == 'USV_NTRIP_USERNAME'
    assert params['password_env'] == 'USV_NTRIP_PASSWORD'
    assert params['rtcm_topic'] == '/mavros/gps_rtk/send_rtcm'
    assert params['status_topic'] == '/usv/ntrip_status'
    assert 1 <= params['max_rtcm_chunk_bytes'] <= 720


@pytest.mark.parametrize('launch_name', ['real_orin.launch.py', 'real_usv.launch.py'])
def test_ntrip_is_opt_in_by_default(bringup_share, inspect_launch, launch_name):
    nodes, configs = inspect_launch(bringup_share / 'launch' / launch_name)
    assert configs['enable_ntrip'] == 'false'
    assert NTRIP_NODE not in nodes


@pytest.mark.parametrize('launch_name', ['real_orin.launch.py', 'real_usv.launch.py'])
def test_ntrip_enabled_with_env_only(bringup_share, inspect_launch, launch_name):
    nodes, configs = inspect_launch(
        bringup_share / 'launch' / launch_name, enable_ntrip='true',
    )
    assert configs['enable_ntrip'] == 'true'
    assert NTRIP_NODE in nodes
    name, files = nodes[NTRIP_NODE]
    assert name.rsplit('/', 1)[-1] == 'ntrip_rtcm_node'
    assert files == []


def test_ntrip_supports_standard_ros_yaml_and_version_override(
    bringup_share, inspect_launch, tmp_path,
):
    params_file = tmp_path / 'ntrip_params.yaml'
    params_file.write_text(
        yaml.safe_dump({
            'ntrip_rtcm_node': {
                'ros__parameters': {
                    'host': '127.0.0.1',
                    'port': 8002,
                    'mountpoint': 'RTCM32_GGB',
                },
            },
        }),
        encoding='utf-8',
    )
    nodes, _ = inspect_launch(
        bringup_share / 'launch/real_usv.launch.py',
        enable_ntrip='true',
        ntrip_params_file=str(params_file),
        ntrip_version='1',
    )
    name, files = nodes[NTRIP_NODE]
    assert name.rsplit('/', 1)[-1] == 'ntrip_rtcm_node'
    assert files[0] == params_file
    [overrides] = load_yaml(files[1]).values()
    assert overrides['ros__parameters'] == {'ntrip_version': 1}


def test_ntrip_supports_legacy_flat_yaml_layout(bringup_share, inspect_launch, tmp_path):
    params_file = tmp_path / 'legacy_ntrip.yaml'
    params_file.write_text(
        yaml.safe_dump({
            'ntrip': {
                'host': '127.0.0.1',
                'port': 2101,
                'mountpoint': 'AUTO',
            },
        }),
        encoding='utf-8',
    )
    nodes, _ = inspect_launch(
        bringup_share / 'launch/real_orin.launch.py',
        enable_ntrip='true',
        ntrip_params_file=str(params_file),
        ntrip_version='2',
    )
    name, [generated] = nodes[NTRIP_NODE]
    assert name.rsplit('/', 1)[-1] == 'ntrip_rtcm_node'
    [params] = load_yaml(generated).values()
    assert params['ros__parameters'] == {
        'host': '127.0.0.1',
        'port': 2101,
        'mountpoint': 'AUTO',
        'ntrip_version': 2,
    }


def test_ntrip_rejects_missing_or_invalid_params_file(bringup_share, inspect_launch, tmp_path):
    with pytest.raises(ValueError, match='ntrip_params_file'):
        inspect_launch(
            bringup_share / 'launch/real_orin.launch.py',
            enable_ntrip='true',
            ntrip_params_file=str(tmp_path / 'missing.yaml'),
        )
    bad_file = tmp_path / 'bad.yaml'
    bad_file.write_text('other_section:\n  foo: bar\n', encoding='utf-8')
    with pytest.raises(ValueError, match='ntrip_params_file'):
        inspect_launch(
            bringup_share / 'launch/real_orin.launch.py',
            enable_ntrip='true',
            ntrip_params_file=str(bad_file),
        )


def test_ntrip_node_loopback_end_to_end():
    """Run the compiled ntrip_rtcm_node against a local mock NTRIP 2.0 chunked caster."""
    rclpy = pytest.importorskip('rclpy')
    from mavros_msgs.msg import RTCM
    from std_msgs.msg import String

    executable = Path(get_package_prefix('usv_fcu_bridge')) / 'lib/usv_fcu_bridge/ntrip_rtcm_node'
    assert executable.is_file(), f'Missing compiled binary: {executable}'

    frame_small = _build_rtcm3(1005, 19)
    frame_large = _build_rtcm3(1127, 860)  # 866 bytes > 720 Mavros limit -> must split cleanly.
    secret_pw = 'TestOnlySecret123!'
    received_req = {}
    received_gga = []
    server_ready = threading.Event()
    send_rtcm_event = threading.Event()
    stop_server = threading.Event()

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', 0))
    port = srv.getsockname()[1]
    srv.listen(2)
    srv.settimeout(0.5)

    def serve():
        server_ready.set()
        while not stop_server.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            with conn:
                conn.settimeout(0.2)
                data = b''
                while b'\r\n\r\n' not in data and not stop_server.is_set():
                    try:
                        chunk = conn.recv(1024)
                    except socket.timeout:
                        continue
                    if not chunk:
                        return
                    data += chunk
                received_req['raw'] = data.decode('ascii', errors='replace')
                header = (
                    b'HTTP/1.1 200 OK\r\n'
                    b'Ntrip-Version: Ntrip/2.0\r\n'
                    b'Transfer-Encoding: chunked\r\n'
                    b'Content-Type: gnss/data\r\n\r\n'
                )
                conn.sendall(header)
                # Receive initial GGA from client while waiting for DDS discovery to complete.
                buf = b''
                rtcm_sent = False
                while not stop_server.is_set():
                    if not rtcm_sent and send_rtcm_event.is_set():
                        for payload in (frame_small, frame_large):
                            conn.sendall(
                                f'{len(payload):x}\r\n'.encode('ascii') + payload + b'\r\n',
                            )
                        rtcm_sent = True
                    try:
                        chunk = conn.recv(1024)
                        if not chunk:
                            break
                        buf += chunk
                        if b'$GPGGA,' in buf and b'\r\n' in buf and not received_gga:
                            received_gga.append(buf.decode('ascii', errors='replace'))
                    except socket.timeout:
                        continue

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    assert server_ready.wait(2.0)

    suffix = f'_{os.getpid()}_{port}'
    rtcm_topic = f'/test_ntrip{suffix}/send_rtcm'
    status_topic = f'/test_ntrip{suffix}/status'
    env = os.environ.copy()
    env.update({
        'USV_NTRIP_HOST': '127.0.0.1',
        'USV_NTRIP_PORT': str(port),
        'USV_NTRIP_MOUNTPOINT': 'RTCM32_TEST',
        'USV_NTRIP_USERNAME': 'boat_user',
        'USV_NTRIP_PASSWORD': secret_pw,
    })

    rtcm_chunks = []
    status_messages = []
    rclpy.init()
    proc = None
    try:
        tester = rclpy.create_node(f'ntrip_tester{suffix}')
        tester.create_subscription(RTCM, rtcm_topic, lambda m: rtcm_chunks.append(bytes(m.data)), 20)
        tester.create_subscription(String, status_topic, lambda m: status_messages.append(m.data), 10)
        proc = subprocess.Popen(
            [
                str(executable),
                '--ros-args',
                '-p', f'rtcm_topic:={rtcm_topic}',
                '-p', f'status_topic:={status_topic}',
                '-p', 'fallback_lat:=30.8899123',
                '-p', 'fallback_lon:=121.8929456',
                '-p', 'gga_interval_s:=1.0',
            ],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            rclpy.spin_once(tester, timeout_sec=0.05)
            if (
                not send_rtcm_event.is_set()
                and tester.count_publishers(rtcm_topic) >= 1
                and status_messages
            ):
                # Allow DDS matched subscription handshake to settle before streaming RTCM.
                time.sleep(0.15)
                send_rtcm_event.set()
            if len(rtcm_chunks) >= 3 and status_messages and received_gga:
                latest = json.loads(status_messages[-1])
                if latest.get('connected') and latest.get('rtcm_frames', 0) >= 2:
                    break
        tester.destroy_node()
    finally:
        stop_server.set()
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2.0)
        srv.close()
        thread.join(timeout=2.0)
        rclpy.shutdown()

    expected_auth = base64.b64encode(f'boat_user:{secret_pw}'.encode('ascii')).decode('ascii')
    assert 'GET /RTCM32_TEST HTTP/1.1\r\n' in received_req.get('raw', '')
    assert f'Authorization: Basic {expected_auth}\r\n' in received_req.get('raw', '')
    assert 'Ntrip-GGA: $GPGGA,' in received_req.get('raw', '')
    assert any('$GPGGA,' in g for g in received_gga)

    assert len(rtcm_chunks) == 3
    assert all(len(c) <= 720 for c in rtcm_chunks)
    assert rtcm_chunks[0] == frame_small
    assert rtcm_chunks[1] + rtcm_chunks[2] == frame_large

    assert status_messages
    for raw_status in status_messages:
        assert secret_pw not in raw_status
        assert 'boat_user' not in raw_status
    latest = json.loads(status_messages[-1])
    assert latest['connected'] is True
    assert latest['state'] == 'streaming'
    assert latest['rtcm_frames'] >= 2
    assert latest['rtcm_chunks'] >= 3
    assert latest['bad_crc_count'] == 0
