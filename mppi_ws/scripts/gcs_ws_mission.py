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
from urllib.parse import urlparse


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


def main() -> int:
    parser = argparse.ArgumentParser(description='Send JSON mission/commands over 5G WebSocket')
    parser.add_argument('--url', default='ws://127.0.0.1:8765/ws/mission')
    parser.add_argument('--token-env', default='USV_MISSION_WS_TOKEN')
    parser.add_argument('--mission-file', help='Path to JSON mission file')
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

    token = os.environ.get(args.token_env, '')
    client = SimpleWsClient(args.url, token=token)
    try:
        if args.mission_file:
            with open(args.mission_file, encoding='utf-8') as f:
                payload = json.load(f)
            seq = int(payload.get('seq', args.seq))
            payload['seq'] = seq
            client.send_json(payload)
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
        if args.watch or (not args.mission_file and not args.command):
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
