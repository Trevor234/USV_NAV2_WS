"""Verify external-planner launch wiring against a disconnected UDP endpoint."""

import os
from pathlib import Path
import signal
import socket
import subprocess
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node


def test_external_launch_has_gps_plugin_and_no_competing_planner(tmp_path):
    try:
        share = Path(get_package_share_directory('usv_bringup'))
    except PackageNotFoundError:
        pytest.skip('Build and source the MPC integration workspace')
    assert (share / 'launch/real.launch.py').is_file()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    command = ['ros2', 'launch', 'usv_bringup', 'real.launch.py',
               'external_planner:=true', 'use_ntrip:=false', 'telemetry:=false',
               'gcs_url:=udp://@127.0.0.1:9',
               f'fcu_url:=udp://127.0.0.1:{port}@127.0.0.1:9']
    context = Context()
    rclpy.init(context=context, domain_id=194)
    node = Node('external_launch_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    log_path = tmp_path / 'external_launch.log'
    log = log_path.open('w+')
    # Own process group lets shutdown reap all launch children as well.
    process = subprocess.Popen(command, env=dict(os.environ, ROS_DOMAIN_ID='194'),
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            assert process.poll() is None, log_path.read_text()[-4000:]
            gps = node.get_publishers_info_by_topic('/mavros/gpsstatus/gps1/raw')
            consumers = node.get_subscriptions_info_by_topic('/odometry/filtered')
            names = {c.node_name for c in consumers}
            if gps and {'mpc_controller_node', 'mode_manager_node'}.issubset(names):
                break
            executor.spin_once(timeout_sec=0.1)
        else:
            pytest.fail('External launch wiring missing: ' + log_path.read_text()[-4000:])
        assert node.count_publishers('/path/reference') == 0
        assert node.count_publishers('/path/reference_profile') == 0
        names = set(node.get_node_names())
        assert 'path_planner_node' not in names
        assert 'mission_bridge_node' not in names
        assert node.count_publishers('/mavros/gps_rtk/send_rtcm') == 0
    finally:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
        log.close()
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
