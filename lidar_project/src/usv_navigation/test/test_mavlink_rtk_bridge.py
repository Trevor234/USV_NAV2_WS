"""Unit tests for the dependency-light MAVLink framing helpers."""

import math
import struct
import time
from types import SimpleNamespace

from usv_navigation.mavlink_rtk_bridge import (
    _crc_x25,
    _decode_mission_count,
    _decode_mission_item_int,
    _decode_position_target_global_int,
    _encode_mission_ack,
    _encode_mission_count,
    _encode_mission_clear_all,
    _encode_mission_item,
    _encode_mission_item_int,
    _encode_mission_request_int,
    _encode_mission_request_list,
    _encode_v2_message,
    MavlinkRtkBridge,
    MavlinkParser,
)


def _heartbeat_packet(seq=1, sysid=42, compid=1):
    # MAVLink HEARTBEAT payload: custom_mode, type, autopilot, base_mode,
    # system_status, mavlink_version.
    payload = struct.pack('<IBBBBB', 0, 2, 3, 0, 4, 3)
    header = bytes([len(payload), seq, sysid, compid, 0])
    crc = _crc_x25(header + payload + bytes([50]))
    return b'\xfe' + header + payload + struct.pack('<H', crc)


def test_parser_accepts_mavlink_v1_heartbeat():
    messages = MavlinkParser().feed(b'noise' + _heartbeat_packet())
    assert len(messages) == 1
    msg_id, payload, sysid, compid = messages[0]
    assert msg_id == 0
    assert len(payload) == 9
    assert (sysid, compid) == (42, 1)


def test_parser_recovers_after_bad_crc():
    bad = bytearray(_heartbeat_packet(seq=2))
    bad[-1] ^= 0xFF
    messages = MavlinkParser().feed(bytes(bad) + _heartbeat_packet(seq=3))
    assert len(messages) == 1
    assert messages[0][0] == 0


def _gps_raw_v2_packet():
    payload = bytearray(52)
    struct.pack_into('<q', payload, 0, 123456789)
    struct.pack_into('<i', payload, 8, int(31.2 * 1e7))
    struct.pack_into('<i', payload, 12, int(121.5 * 1e7))
    struct.pack_into('<i', payload, 16, 123450)
    payload[28] = 5
    payload[29] = 20
    struct.pack_into('<I', payload, 34, 25)
    struct.pack_into('<I', payload, 38, 40)
    struct.pack_into('<H', payload, 50, 9000)
    header = bytes([len(payload), 0, 0, 7, 42, 1, 24, 0, 0])
    crc = _crc_x25(header + payload + bytes([24]))
    return b'\xfd' + header + payload + struct.pack('<H', crc)


def test_parser_accepts_mavlink_v2_gps_raw_int():
    messages = MavlinkParser().feed(_gps_raw_v2_packet())
    assert len(messages) == 1
    assert messages[0][0] == 24
    assert messages[0][1][28] == 5
    assert struct.unpack_from('<H', messages[0][1], 50)[0] == 9000


def test_mission_count_frame_is_valid_and_contains_target():
    packet = _encode_mission_count(
        seq=9, source_system=255, source_component=190,
        target_system=1, target_component=1, count=12)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    msg_id, payload, sysid, compid = messages[0]
    assert (msg_id, sysid, compid) == (44, 255, 190)
    assert struct.unpack_from('<H', payload, 0)[0] == 12
    assert payload[2:5] == bytes([1, 1, 0])


def test_mission_clear_all_frame_is_valid_and_contains_target():
    packet = _encode_mission_clear_all(
        seq=10, source_system=255, source_component=190,
        target_system=1, target_component=1)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    msg_id, payload, sysid, compid = messages[0]
    assert (msg_id, sysid, compid) == (45, 255, 190)
    assert payload == bytes([1, 1, 0])


def test_mission_item_int_uses_e7_coordinates_and_compass_yaw():
    packet = _encode_mission_item_int(
        seq=10, source_system=255, source_component=190,
        target_system=1, target_component=1, item_seq=2,
        latitude=31.230416, longitude=121.473701, altitude=0.0,
        yaw_deg=90.0, acceptance_radius_m=1.5)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    msg_id, payload, _, _ = messages[0]
    assert msg_id == 73
    assert struct.unpack_from('<i', payload, 16)[0] == 312304160
    assert struct.unpack_from('<i', payload, 20)[0] == 1214737010
    assert struct.unpack_from('<f', payload, 4)[0] == 1.5
    assert struct.unpack_from('<H', payload, 28)[0] == 2
    assert struct.unpack_from('<H', payload, 30)[0] == 16
    assert payload[32:38] == bytes([1, 1, 3, 0, 1, 0])


def test_legacy_mission_request_uses_float_coordinate_item():
    packet = _encode_mission_item(
        seq=11, source_system=255, source_component=190,
        target_system=1, target_component=1, item_seq=2,
        latitude=31.230416, longitude=121.473701, altitude=0.0,
        yaw_deg=90.0, acceptance_radius_m=1.5)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    msg_id, payload, _, _ = messages[0]
    assert msg_id == 39
    assert abs(struct.unpack_from('<f', payload, 16)[0] - 31.230416) < 1e-5
    assert abs(struct.unpack_from('<f', payload, 20)[0] - 121.473701) < 1e-5
    assert struct.unpack_from('<H', payload, 28)[0] == 2
    assert struct.unpack_from('<H', payload, 30)[0] == 16
    assert payload[32:38] == bytes([1, 1, 3, 0, 1, 0])


def test_mission_item_int_uses_requested_frame():
    packet = _encode_mission_item_int(
        seq=12, source_system=255, source_component=190,
        target_system=1, target_component=1, item_seq=0,
        latitude=31.0, longitude=121.0, altitude=2.0, yaw_deg=0.0,
        acceptance_radius_m=1.0, frame=6)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    payload = messages[0][1]
    assert payload[34] == 6


def _position_target_global_int_payload(
        latitude=31.230416, longitude=121.473701, altitude=5.0, type_mask=0):
    # POSITION_TARGET_GLOBAL_INT wire order (common.xml, 53 bytes):
    # time_boot_ms u32, lat/lon i32 degrees*1e7, then NINE floats
    # (alt, vx, vy, vz, afx, afy, afz, yaw, yaw_rate), then type_mask u16,
    # target_system u8, target_component u8, coordinate_frame u8.
    return struct.pack(
        '<Iii9fHBBB',
        1234, int(round(latitude * 1e7)), int(round(longitude * 1e7)),
        altitude, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        type_mask, 1, 1, 6)


def test_position_target_global_int_decodes_e7_coordinates():
    payload = _position_target_global_int_payload()
    assert len(payload) == 53
    decoded = _decode_position_target_global_int(payload)
    assert decoded is not None
    latitude, longitude, altitude = decoded
    assert abs(latitude - 31.230416) < 1e-6
    assert abs(longitude - 121.473701) < 1e-6
    assert abs(altitude - 5.0) < 1e-6


def test_position_target_global_int_rejects_ignored_position():
    # Bit 0 (X_IGNORE) or bit 1 (Y_IGNORE) set means the position is not a
    # usable target, even though the coordinates are well formed.
    for mask in (0x0001, 0x0002):
        assert _decode_position_target_global_int(
            _position_target_global_int_payload(type_mask=mask)) is None


def test_position_target_global_int_accepts_zero_trimmed_payload():
    # MAVLink 2 zero-trims trailing bytes, so a payload cut before type_mask
    # must still decode: an absent type_mask means "ignore nothing".
    trimmed = _position_target_global_int_payload()[:16]
    assert len(trimmed) == 16
    decoded = _decode_position_target_global_int(trimmed)
    assert decoded is not None and abs(decoded[0] - 31.230416) < 1e-6


def test_position_target_global_int_rejects_out_of_range_and_short():
    assert _decode_position_target_global_int(
        _position_target_global_int_payload(latitude=99.0)) is None
    assert _decode_position_target_global_int(b'\x00' * 12) is None


def test_parser_accepts_inbound_position_target_global_int():
    # End-to-end framing check: the new msgid 87 CRC extra must let the
    # frame survive the parser instead of being dropped as unknown.
    payload = _position_target_global_int_payload()
    packet = _encode_v2_message(7, 42, 1, 87, payload, 150)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    assert messages[0][0] == 87
    decoded = _decode_position_target_global_int(messages[0][1])
    assert decoded is not None and abs(decoded[0] - 31.230416) < 1e-6


def test_mission_request_list_frame_targets_fc_and_has_crc_extra_132():
    # The download initiator.  CRC extra 132 must be right or the FC drops
    # the frame as a checksum error.
    packet = _encode_mission_request_list(
        seq=1, source_system=255, source_component=190,
        target_system=1, target_component=1)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    msg_id, payload, sysid, compid = messages[0]
    assert msg_id == 43
    assert sysid == 255 and compid == 190
    assert payload[0] == 1 and payload[1] == 1  # target_system/component
    assert payload[2] == 0  # mission_type = MISSION


def test_mission_request_int_frame_carries_sequence():
    packet = _encode_mission_request_int(
        seq=2, source_system=255, source_component=190,
        target_system=1, target_component=1, item_seq=3)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    msg_id, payload, _, _ = messages[0]
    assert msg_id == 51
    assert struct.unpack_from('<H', payload, 0)[0] == 3


def test_mission_ack_frame_encodes_accept():
    packet = _encode_mission_ack(
        seq=3, source_system=255, source_component=190,
        target_system=1, target_component=1, ack_type=0)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    msg_id, payload, _, _ = messages[0]
    assert msg_id == 47
    assert payload[0] == 1 and payload[1] == 1 and payload[2] == 0


def test_decode_mission_count_reads_uint16():
    assert _decode_mission_count(struct.pack('<H', 7)) == 7
    assert _decode_mission_count(b'\x00') is None


def test_decode_mission_item_int_round_trips_uploaded_item():
    # Round-trip through the existing upload encoder: what the boat sends is
    # exactly the shape the download decoder must read back.
    packet = _encode_mission_item_int(
        seq=9, source_system=255, source_component=190,
        target_system=1, target_component=1, item_seq=3,
        latitude=31.230416, longitude=121.473701, altitude=4.0,
        yaw_deg=0.0, acceptance_radius_m=1.0)
    messages = MavlinkParser().feed(packet)
    assert len(messages) == 1
    decoded = _decode_mission_item_int(messages[0][1])
    assert decoded is not None
    item_seq, command, latitude, longitude, altitude, yaw_deg = decoded
    assert item_seq == 3
    assert command == 16  # MAV_CMD_NAV_WAYPOINT
    # AP uses compass degrees: zero is an explicit north heading.  Only NaN
    # requests the current system yaw mode.
    assert yaw_deg == 0.0
    assert abs(latitude - 31.230416) < 1e-6
    assert abs(longitude - 121.473701) < 1e-6
    assert abs(altitude - 4.0) < 1e-6


def test_decode_mission_item_int_reports_non_nav_command():
    # A command-only item (DO_CHANGE_SPEED) carries lat/lon = 0.  The decoder
    # must surface that command so the caller can skip the item instead of
    # recording a bogus waypoint at (0, 0).
    payload = struct.pack(
        '<ffffiifHHBBBBBB',
        0.0, 0.0, 0.0, 0.0, 0, 0, 0.0, 2, 178, 255, 190, 3, 0, 1, 0)
    decoded = _decode_mission_item_int(payload)
    assert decoded is not None
    item_seq, command, latitude, longitude, altitude, yaw_deg = decoded
    assert item_seq == 2
    assert command == 178  # MAV_CMD_DO_CHANGE_SPEED
    assert latitude == 0.0 and longitude == 0.0
    assert yaw_deg is None


def test_decode_mission_item_int_rejects_short_payload():
    assert _decode_mission_item_int(b'\x00' * 20) is None


def _mission_item_int_payload(
        item_seq, command, latitude, longitude, altitude, yaw_deg=0.0):
    """Build a raw MISSION_ITEM_INT payload with an explicit command."""
    return struct.pack(
        '<ffffiifHHBBBBBB',
        0.0, 1.0, 0.0, yaw_deg,
        int(round(latitude * 1e7)), int(round(longitude * 1e7)),
        altitude, item_seq, command, 255, 190, 3, 0, 1, 0)


def test_decode_mission_item_int_preserves_ap_heading_and_nan():
    nonzero = _decode_mission_item_int(_mission_item_int_payload(
        0, 16, 31.0, 121.0, 0.0, yaw_deg=275.5))
    unspecified = _decode_mission_item_int(_mission_item_int_payload(
        1, 16, 31.1, 121.1, 0.0, yaw_deg=math.nan))
    assert nonzero is not None and abs(nonzero[5] - 275.5) < 1e-6
    assert unspecified is not None and unspecified[5] is None


def test_geo_yaw_conversion_convention():
    # The mission encoder receives compass degrees.  Check the expected
    # cardinal values independently of ROS message construction.
    from geometry_msgs.msg import Pose

    pose = Pose()
    # ENU yaw 0: east, therefore compass heading 90 degrees.
    assert abs(MavlinkRtkBridge._geo_yaw(pose) - 90.0) < 1e-6
    # ENU yaw +pi/2: north, therefore compass heading 0 degrees.
    pose.orientation.z = 2.0 ** -0.5
    pose.orientation.w = 2.0 ** -0.5
    assert abs(MavlinkRtkBridge._geo_yaw(pose) - 0.0) < 1e-6


class _CapturePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _FakeClock:
    def now(self):
        return self

    def to_msg(self):
        from builtin_interfaces.msg import Time
        return Time(sec=123)


def test_download_route_headers_are_independent_and_yaw_is_in_signature():
    publisher = _CapturePublisher()
    bridge = SimpleNamespace(
        _download_points=[
            (31.0, 121.0, 0.0, 0.0),
            (31.1, 121.1, 0.0, None),
        ],
        _download_signature=None,
        _route_pub=publisher,
        get_clock=lambda: _FakeClock(),
    )

    MavlinkRtkBridge._deliver_download_route(bridge)
    path = publisher.messages[-1]
    assert path.header.frame_id == 'wgs84'
    assert path.poses[0].header.frame_id == 'wgs84'
    assert path.poses[1].header.frame_id == ''
    assert path.poses[0].header is not path.poses[1].header
    # AP compass zero is north, which is +pi/2 in ROS ENU.
    assert abs(path.poses[0].pose.orientation.z - 2.0 ** -0.5) < 1e-6

    bridge._download_points[0] = (31.0, 121.0, 0.0, 90.0)
    MavlinkRtkBridge._deliver_download_route(bridge)
    assert len(publisher.messages) == 2


def test_active_upload_does_not_retry_while_ap_heartbeat_is_stale():
    calls = []
    bridge = SimpleNamespace(
        _mission_download_enabled=False,
        _mission_enabled=True,
        _initial_download_done=True,
        _mission_clear_requested=False,
        _mission_clear_pending=False,
        _mission_active={'signature': ('route',), 'points': [(1, 2)]},
        _mission_last_tx=time.monotonic() - 20.0,
        _mission_timeout=1.0,
        _mission_retries=1,
        _mission_max_retries=3,
        _try_start_mission_upload=lambda: None,
        _fc_link_live=lambda: False,
        _send_mission_count=lambda: calls.append('count'),
    )

    MavlinkRtkBridge._mission_tick(bridge)
    assert bridge._mission_retries == 1
    assert bridge._mission_active is not None
    assert calls == []


def test_empty_download_sends_ack_before_releasing_upload_gate():
    calls = []
    logger = SimpleNamespace(
        info=lambda _message: None,
        warn=lambda _message: None,
    )
    bridge = SimpleNamespace(
        _mission_download_enabled=True,
        _download_active={'phase': 'list', 'last_seq': -1},
        _download_retries=2,
        _download_points=['old'],
        _download_expected=1,
        _last_download_points=None,
        _last_download_time=0.0,
        _mission_download_max_points=100,
        _mission_addressing_ok=lambda _payload, _offset: True,
        _from_flight_controller=lambda _sysid, _compid: True,
        _deliver_download_route=lambda: calls.append('publish-clear'),
        _finish_download=lambda: calls.append('finish'),
        _send_download_ack=lambda _ack_type: calls.append('ack') or True,
        _handle_download_done=lambda: calls.append('release-upload'),
        get_logger=lambda: logger,
    )

    MavlinkRtkBridge._handle_mission_count(
        bridge, struct.pack('<H', 0), sysid=1, compid=1)
    assert calls == ['publish-clear', 'finish', 'ack']
