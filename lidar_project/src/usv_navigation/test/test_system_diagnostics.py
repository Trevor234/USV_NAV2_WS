"""Unit tests for the pre-flight checks (pure functions, no ROS graph)."""

import os
import tempfile
import time
from types import SimpleNamespace

from usv_navigation.system_diagnostics import (
    _result,
    build_status,
    check_device,
    check_device_in_use,
    check_processes,
    classify_cloud,
    classify_staleness,
    format_translation,
    parse_fuser_output,
    read_thermal_c,
    summarize_tf,
    SystemDiagnostics,
)


def test_check_device_missing_path_is_blocking_failure():
    result = check_device('/dev/definitely-not-a-real-device-xyz')
    assert result['ok'] is False
    assert result['level'] == 'error'
    assert result['blocking'] is True


def test_check_device_present_path_is_ok():
    # A usable serial device must be both readable and writable (the MAVLink
    # link carries telemetry in and mission uploads out), so the check requires
    # R+W.  Use a temporary file we own rather than a read-only system file.
    handle, path = tempfile.mkstemp()
    try:
        result = check_device(path)
        assert result['ok'] is True
        assert result['level'] == 'ok'
    finally:
        os.close(handle)
        os.unlink(path)


def test_check_device_readonly_path_fails():
    # /etc/hostname exists but is not writable: same shape as a tty the account
    # cannot write to (the classic "not in the dialout group" failure).
    result = check_device('/etc/hostname')
    assert result['ok'] is False
    assert result['blocking'] is True
    assert '权限' in result['detail']


def test_check_device_empty_path_reports_not_configured():
    result = check_device('')
    assert result['ok'] is False
    assert '未配置' in result['detail']


def test_parse_fuser_output_extracts_pids():
    # lsof -t prints bare pids; fuser prints "path: 123 456".
    assert parse_fuser_output('1234\n5678\n') == [1234, 5678]
    assert parse_fuser_output('/dev/ttyTHS1: 1234 5678') == [1234, 5678]
    assert parse_fuser_output('') == []
    assert parse_fuser_output('no digits here') == []


def test_check_device_in_use_skips_missing_device():
    result = check_device_in_use('/dev/definitely-not-a-real-device-xyz')
    # A missing device is already reported by check_device; do not double-fail.
    assert result['ok'] is True
    assert result['blocking'] is False


def test_check_processes_matches_substring_of_comm_name():
    names = {10: 'laserMapping', 11: 'bash', 12: 'cloud_filter_node'}
    results = check_processes(['laserMapping', 'cloud_filter'], names=names)
    assert all(r['ok'] for r in results)
    assert results[0]['level'] == 'ok'

    missing = check_processes(['nav2_controller'], names=names)
    assert missing[0]['ok'] is False
    # Missing nodes are advisory: different launch files start them.
    assert missing[0]['blocking'] is False
    assert missing[0]['level'] == 'warn'


def test_check_processes_excludes_own_pid():
    names = {42: 'system_diagnostics'}
    results = check_processes(['system_diagnostics'], names=names,
                              exclude_pids=[42])
    assert results[0]['ok'] is False


def test_build_status_gates_on_blocking_checks_only():
    checks = [
        _result('a', 'A', True, ''),
        _result('b', 'B', False, 'boom'),                     # blocking error
        _result('c', 'C', False, '', blocking=False),         # advisory warn
    ]
    status = build_status(checks, {'temperature_c': 45.0}, stamp=123.0)
    assert status['preflight_ok'] is False
    assert status['blocking_failures'] == ['b']
    assert status['counts']['ok'] == 1
    assert status['counts']['error'] == 1
    assert status['counts']['warn'] == 1
    assert status['stamp'] == 123.0


def test_build_status_ok_when_only_advisories_fail():
    checks = [
        _result('a', 'A', True, ''),
        _result('c', 'C', False, '', blocking=False),
    ]
    status = build_status(checks, {}, stamp=1.0)
    assert status['preflight_ok'] is True
    assert status['blocking_failures'] == []


def test_classify_cloud_frozen_topic_ignores_age():
    # structure_map_cloud freezes by design: an old age must not read as stale.
    assert classify_cloud(1234, 999.0, True, 3.0, 10.0) == 'ok'
    # ...but never receiving it at all is still a failure.
    assert classify_cloud(None, None, True, 3.0, 10.0) == 'error'


def test_classify_cloud_normal_topic_uses_age():
    assert classify_cloud(100, 0.5, False, 3.0, 10.0) == 'ok'
    assert classify_cloud(100, 5.0, False, 3.0, 10.0) == 'warn'
    assert classify_cloud(100, 20.0, False, 3.0, 10.0) == 'error'
    assert classify_cloud(None, None, False, 3.0, 10.0) == 'error'


def test_classify_cloud_zero_points_is_error_even_when_fresh():
    # A filter that publishes an empty cloud is failing (TF missing, everything
    # cropped, upstream dead).  Health used to depend on age alone, so an
    # all-empty stream displayed as 正常.
    assert classify_cloud(0, 0.1, False, 3.0, 10.0) == 'error'
    # Also true for a frozen topic: it converged to nothing.
    assert classify_cloud(0, 999.0, True, 3.0, 10.0) == 'error'


def test_cloud_report_and_link_check_reject_fresh_zero_point_cloud():
    topic = '/cloud/filtered'
    diagnostics = SimpleNamespace(
        _clouds={topic: {'points': 0, 'stamp': time.monotonic()}},
        _cloud_frozen=set(),
        _cloud_warn_age=3.0,
        _cloud_error_age=10.0,
    )
    report = SystemDiagnostics._cloud_report(diagnostics)
    assert report[topic]['level'] == 'error'

    link_owner = SimpleNamespace(
        _tf_target='map',
        _tf_source='base_link',
        _cloud_report=lambda: report,
    )
    checks = SystemDiagnostics._link_checks(
        link_owner,
        {'ok': True, 'translation': [0.0, 0.0, 0.0], 'detail': 'ok'})
    cloud_check = next(c for c in checks if c['id'] == 'cloud:' + topic)
    assert cloud_check['ok'] is False
    assert cloud_check['level'] == 'error'


def test_classify_staleness_buckets_by_age():
    # No data at all is an error: an absent cloud means a broken chain.
    assert classify_staleness(None, 2.0, 5.0) == 'error'
    assert classify_staleness(0.5, 2.0, 5.0) == 'ok'
    assert classify_staleness(3.0, 2.0, 5.0) == 'warn'
    assert classify_staleness(9.0, 2.0, 5.0) == 'error'


def test_summarize_tf_ok_path():
    result = summarize_tf(lambda t, s: (True, 'TF 正常', [1.0, 2.0, 3.0]),
                          'camera_init', 'base_link')
    assert result['ok'] is True
    assert result['translation'] == [1.0, 2.0, 3.0]


def test_summarize_tf_catches_lookup_exception():
    # A broken TF tree raises rather than returning a value.
    def boom(target, source):
        raise RuntimeError('frame does not exist')

    result = summarize_tf(boom, 'camera_init', 'base_link')
    assert result['ok'] is False
    assert 'frame does not exist' in result['detail']


def test_format_translation_handles_missing_values():
    assert format_translation(None) == '—'
    assert format_translation([]) == '—'
    assert format_translation([1.0, 2.0]) == '—'
    assert format_translation([1.234, -2.0, 0.5]) == '1.23, -2.00, 0.50'


def test_read_thermal_returns_none_or_float():
    value = read_thermal_c()
    assert value is None or isinstance(value, float)
    if isinstance(value, float):
        assert -40.0 < value < 150.0
