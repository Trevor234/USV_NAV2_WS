#!/usr/bin/env python3
"""Measure M2 in the M1 buoy field and generate a comparison report."""

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import statistics
import subprocess

from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, String
import yaml

from run_m1_baseline import (
    GOALS, VEHICLE, Probe, controller_pid, package_version, read_buoys, simulation, stamp,
)

TRIALS = ('lag_diffdrive', 'fossen_3dof', 'FollowPathCPU', 'FollowPathSafe')
MODELS = TRIALS[:2]


def percentile(values, fraction):
    return sorted(values)[math.ceil(fraction * len(values)) - 1]


class MppiProbe(Probe):
    def __init__(self, process, buoys, vehicle):
        super().__init__(process, buoys, vehicle)
        self.thrust = []
        self.applied = ([], [])
        self.status = []
        self.trajectories = []
        self.commands = []
        self.velocity = []
        self.thruster = vehicle['thruster']
        self.create_subscription(String, '/mppi/status', self.on_status, qos_profile_sensor_data)
        self.create_subscription(
            NavPath, '/mppi/optimal_trajectory', self.on_trajectory, qos_profile_sensor_data)
        self.create_subscription(
            Vector3Stamped, '/usv/mppi_thrust', self.on_thrust, qos_profile_sensor_data)
        for index, side in enumerate(('left', 'right')):
            self.create_subscription(
                Float64, f'/usv/thrust/{side}',
                lambda msg, i=index: self.applied[i].append(msg.data) if self.recording else None,
                qos_profile_sensor_data,
            )

    def on_status(self, msg):
        if self.recording:
            self.status.append(json.loads(msg.data))

    def on_trajectory(self, msg):
        if self.recording:
            self.trajectories.append((msg.header.frame_id, stamp(msg), len(msg.poses)))

    def on_thrust(self, msg):
        if self.recording:
            self.thrust.append((stamp(msg), msg.header.frame_id, msg.vector.x, msg.vector.y,
                                msg.vector.z))

    def on_odom(self, msg):
        super().on_odom(msg)
        if self.recording:
            self.velocity.append(msg.twist.twist.linear.x)

    def on_command(self, msg, topic):
        super().on_command(msg, topic)
        if self.recording and topic == '/cmd_vel_nav':
            self.commands.append((stamp(msg), msg.twist.linear.x, msg.twist.angular.z))

    def measure(self, goal, pid, timeout, trial):
        self.status.clear()
        self.trajectories.clear()
        self.thrust.clear()
        for side in self.applied:
            side.clear()
        self.commands.clear()
        self.velocity.clear()
        row = self.navigate(goal, pid, timeout)
        row['peak_surge'] = max(self.velocity, default=0.0)
        steps = [(abs(b[1] - a[1]), abs(b[2] - a[2]))
                 for a, b in zip(self.commands, self.commands[1:])
                 if 0.03 <= b[0] - a[0] <= 0.08 and (b[1] != 0 or b[2] != 0)]
        if steps:
            row['p95_du'] = percentile([sample[0] for sample in steps], 0.95)
            row['p95_dr'] = percentile([sample[1] for sample in steps], 0.95)
        if trial in MODELS:
            times = [item['solve_time_ms'] for item in self.status]
            backends = {item['backend'] for item in self.status}
            models = {item['motion_model'] for item in self.status}
            row['status_samples'] = len(times)
            row['trajectory_samples'] = len(self.trajectories)
            row['ok'] &= bool(self.trajectories) and all(
                frame == 'odom' and ts > 0.0 and count == 41
                for frame, ts, count in self.trajectories)
            row['ok'] &= bool(times) and len(backends) == 1 and models == {trial}
            if times:
                row['backend'] = next(iter(backends))
                row['batch'] = self.status[0]['batch_size']
                row['steps'] = self.status[0]['time_steps']
                row['solve_ms'] = [statistics.mean(times), *[percentile(times, p)
                                                            for p in (0.5, 0.95, 0.99)]]
        if trial == 'fossen_3dof':
            low, high = -self.thruster['T_max_reverse'], self.thruster['T_max_forward']
            actuator = [value for side in self.applied for value in side]
            forces = [force for _, _, left, right, _ in self.thrust for force in (left, right)]
            valid = (bool(self.thrust) and bool(actuator) and
                     all(frame == 'base_link' and timestamp > 0 and z == 0
                         for timestamp, frame, _, _, z in self.thrust) and
                     all(low <= value <= high for value in forces + actuator) and
                     all(any(abs(value) > 0.1 for value in side) for side in self.applied))
            row['ok'] &= valid
            row['thrust_ok'] = valid
            row['thrust_samples'] = len(self.thrust)
            row['actuator_samples'] = [len(side) for side in self.applied]
            if forces and actuator:
                row['thrust_range'] = [min(forces), max(forces)]
                row['actuator_range'] = [min(actuator), max(actuator)]
        return row


def number(value, digits=3):
    return f'{value:.{digits}f}' if value is not None and math.isfinite(value) else '—'


def clean_values(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: clean_values(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean_values(item) for item in value]
    return value


def write_report(path, results, baselines, test_summary=None, bench_dir=None):
    nav = package_version('ros-jazzy-nav2-controller')
    gz = subprocess.check_output(['gz', 'sim', '--versions'], text=True).strip()
    cpu = next(line.partition(':')[2].strip() for line in
               Path('/proc/cpuinfo').read_text().splitlines() if line.startswith('model name'))
    lines = [
        '# Milestone 2 USV MPPI 与水面点云验证', '',
        f'Gazebo Sim {gz}，ROS 2 Jazzy，Nav2 controller {nav}，主机 CPU 为 {cpu}。',
        '无头运行 usv_buoy_field.sdf，各组从原点起航，以 (18,0)、(36,0)、'
        '(54,0) m 为连续任务，目标航向为 0 rad。规划器为 HybridAStar，'
        '平滑器为 ConstrainedSmoother。位置和航向容差沿用 M1 的 2.0 m 和 0.9 rad。', '',
        '| 控制器 / 模型 | 求解后端 | 目标 x (m) | 到达 | 终点误差 (m) | 最小浮标净距 (m) | '
        'CTE 均值 / 最大 (m) | 仿真 / 墙钟 (s) | 仿真 / 墙钟周期 (Hz) | CPU (%) |',
        '|---|---|---:|:---:|---:|---:|---:|---:|---:|---:|',
    ]
    for trial, trial_info in results.items():
        name = f'FollowPath / {trial}' if trial in MODELS else trial
        for row in trial_info['goals']:
            backend = row.get('backend', 'cpu' if trial not in MODELS else '—')
            lines.append(
                f'| {name} | {backend} | {row["goal"]:.0f} | '
                f'{"通过" if row["ok"] else "失败"} | {number(row["error"])} | '
                f'{number(row["clearance"])} | {number(row["cte_mean"])} / '
                f'{number(row["cte_max"])} | {number(row["sim"], 2)} / '
                f'{number(row["wall"], 2)} | {number(row["hz_sim"], 2)} / '
                f'{number(row["hz_wall"], 2)} | {number(row["cpu"], 2)} |')
    if baselines and baselines.exists():
        for line in baselines.read_text(encoding='utf-8').splitlines():
            if line.startswith(('| FollowPathCPU |', '| FollowPathSafe |')):
                lines.append(line.replace(' |', '（M1） | CPU |', 1))
        lines.extend(['', 'M1 行取自 [M1 CPU 仿真基线](m1_cpu_baseline.md)。'])
    lines.extend([
        '', '## 求解耗时和推力通路', '',
        '| 模型 | 目标 x (m) | 采样批量 × 步数 | 求解 / 轨迹样本 | 均值 / p50 / p95 / p99 (ms) | '
        '峰值纵速 (m/s) | p95 指令步差 Δu / Δr | MPPI / 仿真桥推力范围 (N) |',
        '|---|---:|---:|---:|---:|---:|---:|---:|',
    ])
    for trial in MODELS:
        for row in results.get(trial, {}).get('goals', []):
            steps = f'{row.get("batch", "—")} × {row.get("steps", "—")}'
            solve = ' / '.join(number(t) for t in row.get('solve_ms', [])) or '—'
            forces = ' / '.join(
                '至'.join(number(t, 2) for t in row[key])
                for key in ('thrust_range', 'actuator_range') if key in row) or '—'
            lines.append(
                f'| {trial} | {row["goal"]:.0f} | {steps} | '
                f'{row["status_samples"]} / {row.get("trajectory_samples", "—")} | '
                f'{solve} | {number(row["peak_surge"])} | {number(row.get("p95_du"))} / '
                f'{number(row.get("p95_dr"))} | {forces} |')
    lines.extend(['', '## 验收记录', ''])
    for trial, entry in results.items():
        rows = entry['goals']
        lines.append(
            f'- {trial} 通过 {sum(row["ok"] for row in rows)}/{len(GOALS)} 段，'
            f'LiDAR 后端为 {entry.get("perception_backend", "—")}，'
            f'传感器检查为 {entry.get("perception", "未完成")}（垂直线数、水面抽样回波、'
            f'保留点数、有限扫描分箱数）。进程组清理{"通过" if entry.get("process_group_clean") else "待确认"}。')
        if entry.get('error'):
            lines.append(f'  运行异常为 {entry["error"]}。')
        if trial == 'fossen_3dof':
            for row in rows:
                lines.append(
                    f'  目标 x={row["goal"]:.0f} m 收到 {row["thrust_samples"]} 条 MPPI 推力，'
                    f'左右执行话题样本数 {row["actuator_samples"]}，'
                    f'帧、范围及非零出力检查{"通过" if row["thrust_ok"] else "失败"}。')
    lines.extend(['', '## 仿真结论', ''])
    for trial in MODELS:
        rows = results.get(trial, {}).get('goals', [])
        if len(rows) == len(GOALS) and all(row['ok'] for row in rows):
            clearance = min(row['clearance'] for row in rows)
            elapsed = sum(row['sim'] for row in rows)
            latency = max(row['solve_ms'][2] for row in rows)
            lines.append(
                f'- {trial} 三段累计 {elapsed:.2f} s，最小船体净距 {clearance:.3f} m，'
                f'各段求解 p95 均在 {latency:.3f} ms 以内。')
    lines.extend([
        '', '浮标净距按里程计的船体有向矩形到浮标外缘测量。CTE 取船体中心到当前平滑路径的最短距离。'
        '控制周期取 /cmd_vel_nav，CPU 为 controller_server 进程 CPU 时间除以任务墙钟时间。'
        '求解耗时取 /mppi/status，涵盖求解器和 CUDA 传输同步。'
        '步差为相邻控制指令变化的绝对值，排除任务末尾的零速指令。', '',
        '推力仿真将 /usv/mppi_thrust 接入 Gazebo 左右推进器。'
        '仿真节点依据 Nav2 停车、碰撞监控和消息新鲜度限制推力。'
        '实际水面扰动与板端热状态未在本试验中覆盖。', '',
        '## 构建、单测和独立基准', '',
    ])
    fence = chr(96) * 3
    if test_summary and test_summary.exists():
        lines.extend([fence + 'text', test_summary.read_text().strip(), fence, ''])
    if bench_dir:
        lines.extend([
            '| 项目 | 后端 | 模型 / 规模 | 均值 / p50 / p95 / p99 (ms) |',
            '|---|---|---:|---:|',
        ])
        for file in sorted(bench_dir.glob('*.json')):
            contents = json.loads(file.read_text())
            for item in contents if isinstance(contents, list) else [contents]:
                label = (f'{item["motion_model"]} / {item["batch_size"]} × {item["time_steps"]}'
                         if 'batch_size' in item else f'{item["points"]} 点')
                stats = ' / '.join(number(item[f'{metric}_ms'])
                                   for metric in ('mean', 'p50', 'p95', 'p99'))
                lines.append(f'| {file.stem} | {item["backend"]} | {label} | {stats} |')
    lines.extend([
        '', '## 复现', '', fence + 'bash', 'source /opt/ros/jazzy/setup.bash',
        'source install/local_setup.bash',
        'ros2 run usv_sim_bringup run_m2_validation.py --controller all', fence, '',
    ])
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('\n'.join(lines), encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', choices=(*TRIALS, 'all'), default='all')
    parser.add_argument('--mppi-backend', choices=('auto', 'cpu', 'cuda'), default='auto')
    parser.add_argument('--perception-backend', choices=('auto', 'cpu', 'cuda'), default='auto')
    parser.add_argument('--logs', type=Path, default=Path('log/m2_validation'))
    parser.add_argument('--report', type=Path, default=Path('docs/m2_mppi_validation.md'))
    parser.add_argument('--baseline', type=Path, default=Path('docs/m1_cpu_baseline.md'))
    parser.add_argument('--domain-id', type=int, default=118)
    parser.add_argument('--task-timeout', type=float, default=110.0)
    parser.add_argument('--test-summary', type=Path)
    parser.add_argument('--benchmark-dir', type=Path)
    parser.add_argument('--report-only', action='store_true')
    args = parser.parse_args()
    args.logs.mkdir(parents=True, exist_ok=True)
    data_path = args.logs / 'results.json'
    results = json.loads(data_path.read_text()) if data_path.exists() else {}
    if args.report_only:
        write_report(args.report, results, args.baseline, args.test_summary, args.benchmark_dir)
        return 0

    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_LOG_DIR'] = str((args.logs / 'ros').resolve())
    os.environ['GZ_PARTITION'] = f'usv_m2_{os.getpid()}'
    scratch = args.logs / 'tmp'
    scratch.mkdir(exist_ok=True)
    os.environ['TMPDIR'] = str(scratch.resolve())
    os.environ['GZ_HOMEDIR'] = str(scratch.resolve())

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        for trial in TRIALS if args.controller == 'all' else (args.controller,):
            entry = {'goals': []}
            results[trial] = entry
            trial_log = args.logs / f'{trial}.log'

            def record():
                data_path.write_text(json.dumps(clean_values(results), indent=2, allow_nan=False)
                                     + '\n', encoding='utf-8')

            controller, model = ('FollowPath', trial) if trial in MODELS else (trial, MODELS[0])
            try:
                with simulation(trial_log, f'controller_id:={controller}',
                                f'mppi_motion_model:={model}',
                                f'mppi_backend:={args.mppi_backend}',
                                f'perception_backend:={args.perception_backend}') as process:
                    probe = MppiProbe(process, read_buoys(), yaml.safe_load(VEHICLE.read_text()))
                    try:
                        probe.ready()
                        entry['perception'] = probe.check_perception()
                        pid = controller_pid(process, trial_log, probe)
                        for goal in GOALS:
                            row = probe.measure(goal, pid, args.task_timeout, trial)
                            entry['goals'].append(row)
                            record()
                            print(f'{trial}: {row}', flush=True)
                            if not row['ok']:
                                break
                        entry['command_frames'] = probe.frames
                        if probe.bad_commands or not all(probe.frames.values()):
                            raise RuntimeError(f'TwistStamped contract failed: {probe.bad_commands}')
                        match = re.search(r'Using (cpu|cuda) water cloud filter',
                                          trial_log.read_text(errors='replace'))
                        entry['perception_backend'] = match.group(1) if match else 'unknown'
                    finally:
                        probe.destroy_node()
                entry['process_group_clean'] = True
            except (TimeoutError, RuntimeError) as error:
                print(f'{trial}: {error}', flush=True)
                entry['error'] = str(error)
            finally:
                record()
                write_report(args.report, results, args.baseline, args.test_summary, args.benchmark_dir)
        return int(any('error' in results[trial] or not results[trial].get('process_group_clean') or
                       len(results[trial]['goals']) != len(GOALS) or
                       not all(row['ok'] for row in results[trial]['goals'])
                       for trial in TRIALS if args.controller in ('all', trial)))
    except KeyboardInterrupt:
        return 130
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
