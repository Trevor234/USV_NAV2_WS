"""Fail-closed interpretation of Point-LIO's scan-quality heartbeat."""

import math
import time


class TrackingHealth:
    """Require a fresh TRACKING heartbeat; latch LOST until process restart."""

    def __init__(self, timeout=1.0):
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError('Point-LIO status timeout must be positive')
        self.timeout = timeout
        self.received = None
        self.state = 'MISSING'
        self.valid = False
        self.lost = False
        self.detail = 'no tracking heartbeat'

    def receive(self, msg, ros_now_ns, now=None):
        self.received = time.monotonic() if now is None else now
        self.valid = False
        self.state = 'INVALID'
        self.detail = 'invalid tracking heartbeat'
        matches = [s for s in msg.status if s.name == 'point_lio/tracking']
        if len(matches) != 1:
            return
        status = matches[0]
        values = {kv.key: kv.value for kv in status.values}
        self.state = values.get('state', 'INVALID')
        self.detail = values.get('reason', status.message)
        self.lost = self.lost or self.state == 'LOST'
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (ros_now_ns - stamp) * 1e-9
        if stamp <= 0 or age > self.timeout or age < -0.5:
            self.detail = 'stale tracking heartbeat stamp'
            return
        # diagnostic_msgs/DiagnosticStatus.level is an IDL byte in Jazzy;
        # deserialized Python messages carry b'\x00', not the integer 0.
        self.valid = (self.state == 'TRACKING' and status.level in (0, b'\x00') and
                      values.get('pose_valid') == 'true' and
                      values.get('map_update_allowed') == 'true')

    def reason(self, now=None):
        now = time.monotonic() if now is None else now
        if self.lost:
            return 'LOST: restart the navigation session in a known frame'
        if self.received is None:
            return 'MISSING: no tracking heartbeat'
        if now - self.received > self.timeout:
            return 'STALE: tracking heartbeat timed out'
        if not self.valid:
            return f'{self.state}: {self.detail}'
        return ''
