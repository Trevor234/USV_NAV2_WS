#!/usr/bin/env python3
"""Replay a short sensor bag against the installed real-boat Point-LIO guard.

Run after sourcing real_boat_env.sh. Only the estimator and bag player are
started, in isolated ROS domain 212. No flight controller or control node runs.
"""

import argparse
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node as LaunchNode
from launch_ros.utilities import evaluate_parameters
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
import yaml


def stamp(msg):
    return msg.sec + msg.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=12.)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    share = Path(get_package_share_directory('point_lio'))
    spec = importlib.util.spec_from_file_location(
        'lio_launch', share / 'launch/mapping_unilidar_l1.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description, launch_context = module.generate_launch_description(), LaunchContext()
    launch_context.launch_configurations.update(tracking_guard_enabled='true', rviz='false')
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(launch_context)
    mapping = next(a for a in description.entities if isinstance(a, LaunchNode))
    executable = Path(get_package_prefix('point_lio')) / 'lib/point_lio/pointlio_mapping'
    command = [str(executable), '--ros-args']
    for index, parameters in enumerate(evaluate_parameters(launch_context, mapping._Node__parameters)):
        if isinstance(parameters, dict):
            path = args.output / f'parameters_{index}.yaml'
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        else:
            path = parameters
        command += ['--params-file', str(path)]
    command += ['-p', 'use_sim_time:=true']
    env = dict(os.environ, ROS_DOMAIN_ID='212', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    context = Context()
    rclpy.init(context=context, domain_id=212)
    node = Node('lio_guard_replay_verifier', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    health, outputs = [], []

    def status(msg):
        for item in msg.status:
            if item.name == 'point_lio/tracking':
                health.append({kv.key: kv.value for kv in item.values})

    node.create_subscription(DiagnosticArray, '/point_lio/tracking_status', status,
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry, '/aft_mapped_to_init',
        lambda m: outputs.append(('odom', stamp(m.header.stamp))), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/cloud_registered',
        lambda m: outputs.append(('cloud', stamp(m.header.stamp))), qos_profile_sensor_data)
    node.create_subscription(NavPath, '/path',
        lambda m: outputs.append(('path', stamp(m.poses[-1].header.stamp))) if m.poses else None,
        qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf',
        lambda m: outputs.extend(('tf', stamp(t.header.stamp)) for t in m.transforms),
        qos_profile_sensor_data)
    processes, logs = [], []

    def start(name, cmd):
        log = (args.output / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append(process)
        return process

    try:
        estimator = start('estimator', command)
        deadline = time.monotonic() + 15.
        while not health and time.monotonic() < deadline:
            assert estimator.poll() is None, 'Estimator exited; inspect estimator.log'
            executor.spin_once(timeout_sec=0.05)
        assert health, 'No tracking heartbeat from installed Point-LIO'
        qos = args.output / 'playback_qos.yaml'
        qos.write_text(yaml.safe_dump({topic: {'reliability': 'reliable', 'history': 'keep_all'}
                                      for topic in ('/unilidar/cloud', '/unilidar/imu')}))
        player = start('player', ['ros2', 'bag', 'play', str(args.bag), '--clock', '100',
            '--delay', '1', '--playback-duration', str(args.duration),
            '--disable-keyboard-controls', '--qos-profile-overrides-path', str(qos)])
        deadline = time.monotonic() + args.duration + 30.
        while player.poll() is None and time.monotonic() < deadline:
            assert estimator.poll() is None, 'Estimator exited during replay'
            executor.spin_once(timeout_sec=0.05)
        assert player.poll() == 0, 'Bag playback failed or timed out'
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        states = {row['state'] for row in health}
        assert {'INITIALIZING', 'TRACKING', 'LOST'} <= states, states
        accepted = [float(row['last_assessment_stamp']) for row in health
                    if row['state'] == 'TRACKING']
        assert len(set(accepted)) >= 5, 'Never established useful tracking'
        assert {kind for kind, _ in outputs} == {'odom', 'cloud', 'path', 'tf'}
        for kind, timestamp in outputs:
            assert min(abs(timestamp - t) for t in accepted) <= 2e-6, (kind, timestamp)
        first_lost = next(i for i, row in enumerate(health) if row['state'] == 'LOST')
        lost = health[first_lost:]
        assert len(lost) >= 3
        assert all(row['state'] == 'LOST' and row['pose_valid'] == 'false' and
                   row['map_update_allowed'] == 'false' for row in lost)
        assert len({row['map_update_calls'] for row in lost}) == 1
        result = {'passed': True, 'states': sorted(states), 'lost_reason': lost[0]['reason'],
                  'accepted_scans': len(set(accepted)), 'lost_heartbeats': len(lost),
                  'output_counts': {k: sum(kind == k for kind, _ in outputs)
                                    for k in ('odom', 'cloud', 'path', 'tf')},
                  'frozen_map_update_count': int(lost[-1]['map_update_calls'])}
        (args.output / 'verification.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2))
    finally:
        (args.output / 'tracking_status.json').write_text(json.dumps(health, indent=2))
        (args.output / 'output_events.json').write_text(json.dumps(outputs))
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        for log in logs:
            log.close()
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


if __name__ == '__main__':
    main()
