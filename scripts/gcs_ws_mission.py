#!/usr/bin/env python3
"""Zero-dependency 5G WebSocket GCS client for USV JSON missions (RFC 6455)."""

import argparse
import base64
import hashlib
import json
import os
import select
import socket
import struct
import sys
import time
import unicodedata
from pathlib import Path
from urllib.parse import urlparse

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent


class SimpleWsClient:
    """Minimal stdlib-only RFC 6455 text WebSocket client."""

    GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'

    def __init__(self, url: str, token: str = '', timeout: float = 5.0):
        parsed = urlparse(url)
        if parsed.scheme != 'ws':
            raise ValueError(f'Only ws:// URLs are supported (got {url})')
        host = parsed.hostname or '127.0.0.1'
        port = parsed.port or 80
        path = parsed.path or '/'
        if parsed.query:
            path += '?' + parsed.query

        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        key = base64.b64encode(os.urandom(16)).decode('ascii')
        headers = [
            f'GET {path} HTTP/1.1',
            f'Host: {host}:{port}',
            'Upgrade: websocket',
            'Connection: Upgrade',
            f'Sec-WebSocket-Key: {key}',
            'Sec-WebSocket-Version: 13',
        ]
        if token:
            headers.append(f'Authorization: Bearer {token}')
        req = '\r\n'.join(headers) + '\r\n\r\n'
        self.sock.sendall(req.encode('ascii'))

        buf = b''
        while b'\r\n\r\n' not in buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError('Connection closed during WebSocket handshake')
            buf += chunk
        head, self._rx = buf.split(b'\r\n\r\n', 1)
        status_line = head.split(b'\r\n', 1)[0].decode('ascii', errors='replace')
        if ' 101 ' not in status_line:
            raise ConnectionError(f'WebSocket upgrade rejected: {status_line}')
        expected = base64.b64encode(
            hashlib.sha1((key + self.GUID).encode('ascii')).digest()
        ).decode('ascii')
        if expected.encode('ascii') not in head:
            raise ConnectionError('Invalid Sec-WebSocket-Accept header')

    def _recv_exact(self, n: int) -> bytes:
        while len(self._rx) < n:
            chunk = self.sock.recv(max(4096, n - len(self._rx)))
            if not chunk:
                raise ConnectionError('WebSocket peer closed connection')
            self._rx += chunk
        out = self._rx[:n]
        self._rx = self._rx[n:]
        return out

    def send_text(self, text: str) -> None:
        payload = text.encode('utf-8')
        mask = os.urandom(4)
        header = bytearray([0x81])  # FIN + text opcode
        length = len(payload)
        if length < 126:
            header.append(0x80 | length)
        elif length < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack('!H', length))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack('!Q', length))
        header.extend(mask)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(bytes(header) + masked)

    def send_json(self, obj: dict) -> None:
        self.send_text(json.dumps(obj, separators=(',', ':')))

    def recv_text(self, timeout: float = 5.0) -> str:
        self.sock.settimeout(timeout)
        while True:
            b0, b1 = self._recv_exact(2)
            opcode = b0 & 0x0F
            masked = (b1 & 0x80) != 0
            length = b1 & 0x7F
            if length == 126:
                length = struct.unpack('!H', self._recv_exact(2))[0]
            elif length == 127:
                length = struct.unpack('!Q', self._recv_exact(8))[0]
            mask = self._recv_exact(4) if masked else b''
            payload = self._recv_exact(length)
            if masked:
                payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
            if opcode == 0x9:  # Ping -> send Pong
                self._send_control(0xA, payload)
                continue
            if opcode == 0xA:  # Pong
                continue
            if opcode == 0x8:  # Close
                raise ConnectionError('WebSocket peer sent close frame')
            return payload.decode('utf-8')

    def _send_control(self, opcode: int, payload: bytes) -> None:
        mask = os.urandom(4)
        header = bytes([0x80 | opcode, 0x80 | len(payload)]) + mask
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(header + masked)

    def poll_json(self, timeout: float = 0.05) -> dict | None:
        if not self._rx:
            ready, _, _ = select.select([self.sock], [], [], timeout)
            if not ready:
                return None
        return json.loads(self.recv_text(timeout=max(2.0, timeout)))

    def recv_ack(self, seq: int, timeout: float = 5.0) -> dict:
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f'Timed out waiting for ack seq={seq}')
            msg = json.loads(self.recv_text(timeout=remaining))
            if msg.get('type') in ('ack', 'pong') and msg.get('seq') == seq:
                return msg

    def close(self) -> None:
        try:
            self._send_control(0x8, b'')
        except OSError:
            pass
        self.sock.close()


def _missions_dir_candidates():
    yield REPO_ROOT / 'src' / 'usv_nav2_bringup' / 'missions' / 'lake_trials'
    try:
        from ament_index_python.packages import get_package_share_directory
        yield Path(get_package_share_directory('usv_nav2_bringup')) / 'missions' / 'lake_trials'
    except Exception:
        pass
    yield (
        SCRIPT_DIR.parent / 'install' / 'usv_nav2_bringup' / 'share' /
        'usv_nav2_bringup' / 'missions' / 'lake_trials'
    )


def resolve_missions_dir(explicit: str | None) -> Path:
    if explicit:
        path = Path(explicit).expanduser()
        if not path.is_dir():
            raise ValueError(f'Missions directory not found: {path}')
        return path
    for candidate in _missions_dir_candidates():
        if candidate.is_dir():
            return candidate
    raise ValueError(
        'Unable to locate lake_trials missions directory; pass --missions-dir explicitly'
    )


def load_route_manifest(missions_dir: Path) -> list[dict]:
    manifest_path = missions_dir / 'nav2_routes_manifest.json'
    if not manifest_path.is_file():
        raise ValueError(f'Route manifest not found: {manifest_path}')
    with manifest_path.open(encoding='utf-8') as f:
        document = json.load(f)
    routes = document.get('routes') if isinstance(document, dict) else None
    if not isinstance(routes, list) or not routes:
        raise ValueError(f'No routes found in manifest: {manifest_path}')
    return routes


def _display_width(text: str) -> int:
    return sum(2 if unicodedata.east_asian_width(ch) in ('W', 'F') else 1 for ch in text)


def _pad(text: str, width: int) -> str:
    return text + ' ' * max(0, width - _display_width(text))


def print_route_table(routes: list[dict]) -> None:
    headers = ['route_id', 'lake', 'direction', 'anchors', 'len_m', 'v_mps', 'desc']
    rows = []
    for route in routes:
        length = route.get('total_length_m')
        speed = route.get('default_speed_mps')
        rows.append([
            str(route.get('route_id', '')),
            str(route.get('lake', '')),
            str(route.get('direction', '')),
            str(route.get('anchor_count', route.get('anchors', ''))),
            '' if length is None else f'{float(length):.2f}',
            '' if speed is None else f'{float(speed):.2f}',
            str(route.get('desc', '')),
        ])
    widths = [
        max(_display_width(row[i]) for row in [headers, *rows])
        for i in range(len(headers))
    ]
    print('  '.join(_pad(headers[i], widths[i]) for i in range(len(headers))).rstrip())
    print('  '.join('-' * widths[i] for i in range(len(headers))))
    for row in rows:
        print('  '.join(_pad(row[i], widths[i]) for i in range(len(headers))).rstrip())


def resolve_route_json(missions_dir: Path, route_id: str) -> Path:
    wanted = route_id.strip().lower()
    if not wanted:
        raise ValueError('Route ID cannot be empty')
    manifest_path = missions_dir / 'nav2_routes_manifest.json'
    if manifest_path.is_file():
        for route in load_route_manifest(missions_dir):
            entry_id = str(route.get('route_id', ''))
            if entry_id.lower() == wanted:
                json_rel = route.get('json_file') or f'json/{entry_id}.json'
                json_path = missions_dir / str(json_rel)
                if not json_path.is_file():
                    raise ValueError(f'Route {entry_id} JSON file not found: {json_path}')
                return json_path
    json_dir = missions_dir / 'json'
    if json_dir.is_dir():
        for candidate in sorted(json_dir.glob('*.json')):
            if candidate.stem.lower() == wanted:
                return candidate
    raise ValueError(
        f"Unknown route '{route_id}'; run with --list-routes to see available routes"
    )


def load_route_payload(missions_dir: Path, route_id: str) -> dict:
    json_path = resolve_route_json(missions_dir, route_id)
    with json_path.open(encoding='utf-8') as f:
        payload = json.load(f)
    if not isinstance(payload, dict):
        raise ValueError(f'Mission payload must be a JSON object: {json_path}')
    return payload


def main() -> int:
    parser = argparse.ArgumentParser(description='Send JSON mission/commands over 5G WebSocket')
    parser.add_argument('--url', default='ws://127.0.0.1:8765/ws/mission')
    parser.add_argument('--token-env', default='USV_MISSION_WS_TOKEN')
    parser.add_argument('--mission-file', help='Path to JSON mission file')
    parser.add_argument('--route', help='Lake-trial route ID (e.g. B8, s1); case-insensitive')
    parser.add_argument(
        '--missions-dir',
        help='Directory containing nav2_routes_manifest.json and json/*.json '
             '(auto-discovered from repo, ROS share, or install tree when omitted)',
    )
    parser.add_argument(
        '--list-routes',
        action='store_true',
        help='List the 15 lake-trial routes from nav2_routes_manifest.json and exit',
    )
    parser.add_argument(
        '--auto-start',
        action='store_true',
        help='Set auto_start=true when sending --mission-file or --route',
    )
    parser.add_argument('--command', help='Runtime command (pause, resume, skip, rtl_home, abort, estop, ...)')
    parser.add_argument('--rtl-lat', type=float, default=None)
    parser.add_argument('--rtl-lon', type=float, default=None)
    parser.add_argument('--speed', type=float, default=None)
    parser.add_argument('--seq', type=int, default=int(time.time()))
    parser.add_argument('--watch', action='store_true', help='Stream status/telemetry messages after command')
    parser.add_argument(
        '--watch-filter',
        choices=['all', 'status', 'telemetry'],
        default='all',
        help='Filter streamed WebSocket messages when watching',
    )
    args = parser.parse_args()

    if args.list_routes:
        try:
            missions_dir = resolve_missions_dir(args.missions_dir)
            routes = load_route_manifest(missions_dir)
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            print(f'Error: {exc}', file=sys.stderr)
            return 2
        print_route_table(routes)
        return 0

    if args.route and args.mission_file:
        parser.error('--route and --mission-file are mutually exclusive')
    if args.route and args.command:
        parser.error('--route and --command are mutually exclusive')
    if args.auto_start and not (args.route or args.mission_file):
        parser.error('--auto-start requires --route or --mission-file')

    mission_payload = None
    if args.route:
        try:
            missions_dir = resolve_missions_dir(args.missions_dir)
            mission_payload = load_route_payload(missions_dir, args.route)
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            print(f'Error: {exc}', file=sys.stderr)
            return 2
    elif args.mission_file:
        try:
            with open(args.mission_file, encoding='utf-8') as f:
                mission_payload = json.load(f)
        except (OSError, json.JSONDecodeError) as exc:
            print(f'Error: failed to read mission file: {exc}', file=sys.stderr)
            return 2
        if not isinstance(mission_payload, dict):
            print('Error: mission payload must be a JSON object', file=sys.stderr)
            return 2
    if mission_payload is not None:
        if args.speed is not None:
            mission_payload['default_speed_mps'] = args.speed
        if args.auto_start:
            mission_payload['auto_start'] = True

    token = os.environ.get(args.token_env, '')
    client = SimpleWsClient(args.url, token=token)
    try:
        if mission_payload is not None:
            seq = int(mission_payload.get('seq', args.seq))
            mission_payload['seq'] = seq
            client.send_json(mission_payload)
            print(json.dumps(client.recv_ack(seq), ensure_ascii=False, indent=2))
        elif args.command:
            payload = {
                'type': 'command',
                'version': 1,
                'seq': args.seq,
                'command': args.command,
            }
            if args.rtl_lat is not None and args.rtl_lon is not None:
                payload['rtl_target'] = {'lat': args.rtl_lat, 'lon': args.rtl_lon}
            if args.speed is not None:
                payload['speed_mps'] = args.speed
            client.send_json(payload)
            print(json.dumps(client.recv_ack(args.seq), ensure_ascii=False, indent=2))
        if args.watch or (mission_payload is None and not args.command):
            while True:
                raw = client.recv_text(timeout=10.0)
                if args.watch_filter != 'all':
                    try:
                        parsed = json.loads(raw)
                    except json.JSONDecodeError:
                        continue
                    if parsed.get('type') != args.watch_filter:
                        continue
                print(raw, flush=True)
    finally:
        client.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
