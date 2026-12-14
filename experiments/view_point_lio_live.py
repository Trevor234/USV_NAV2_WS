"""Live L1 + production guarded Point-LIO + RViz; closes only owned processes."""

import argparse
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, PointCloud2
from visualization_msgs.msg import Marker
import yaml


ROOT = Path(__file__).resolve().parents[1]


def stop(process):
    if process.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=wait)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/unilidar-l1')
    args = parser.parse_args()
    if not os.environ.get('DISPLAY'):
        parser.error('需要本机图形桌面 DISPLAY')
    if not Path(args.port).exists():
        parser.error(f'未找到雷达串口：{args.port}')
    busy = subprocess.run(['fuser', args.port], capture_output=True, text=True)
    if busy.returncode == 0:
        parser.error(f'串口已被占用：{busy.stdout.strip()}')
    out = ROOT / '.usv_logs' / ('point_lio_live_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    out.mkdir(parents=True)
    (out / 'supervisor.pid').write_text(str(os.getpid()))
    (ROOT / '.usv_logs/point_lio_live_latest.txt').write_text(str(out) + '\n')

    driver_params = {
        'use_sim_time': False, 'port': args.port, 'initialize_working_mode': False,
        'rotate_yaw_bias': 0.0, 'range_scale': 0.001, 'range_bias': 0.0,
        'range_min': 0.0, 'range_max': 50.0, 'cloud_scan_num': 18,
        'cloud_frame': 'unilidar_lidar', 'cloud_topic': '/unilidar/cloud',
        'imu_frame': 'unilidar_imu', 'imu_topic': '/unilidar/imu',
    }
    driver_file = out / 'driver_parameters.yaml'
    driver_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': driver_params}}))
    lio_share = Path(get_package_share_directory('point_lio'))
    rviz = yaml.safe_load((lio_share / 'rviz_cfg/loam_livox.rviz').read_text())
    manager = rviz['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = 'camera_init'
    manager['Views']['Current']['Distance'] = 14
    manager['Displays'] = [d for d in manager['Displays'] if d['Name'] in (
        'TF', 'Odometry', 'Path', 'CloudRegistered')]
    for display in manager['Displays']:
        if display['Class'] == 'rviz_default_plugins/Odometry':
            display['Topic']['Value'] = '/aft_mapped_to_init'
            display['Name'] = 'Raw Point-LIO pose (IMU origin)'
        if display['Class'] == 'rviz_default_plugins/PointCloud2':
            display['Name'] = 'Registered cloud (30 s accumulation)'
            display['Decay Time'] = 30
            display['Size (Pixels)'] = 3
    manager['Displays'].append({'Class': 'rviz_default_plugins/Marker',
        'Name': 'Tracking quality', 'Enabled': True, 'Topic': {
            'Value': '/point_lio/live_status_marker', 'Reliability Policy': 'Reliable',
            'Durability Policy': 'Transient Local'}})
    manager['Tools'] = [tool for tool in manager['Tools'] if tool['Class'] in (
        'rviz_default_plugins/Interact', 'rviz_default_plugins/MoveCamera',
        'rviz_default_plugins/Select', 'rviz_default_plugins/FocusCamera',
        'rviz_default_plugins/Measure')]
    (out / 'live.rviz').write_text(yaml.safe_dump(rviz, sort_keys=False))

    rclpy.init()
    node = rclpy.create_node('point_lio_live_viewer')
    processes = []
    status = {'mode': 'live', 'state': 'WAITING_FOR_LIDAR', 'cloud_count': 0, 'imu_count': 0,
              'registered_count': 0, 'odom_count': 0, 'raw_points': 0, 'result_dir': str(out),
              'domain': os.environ.get('ROS_DOMAIN_ID'), 'supervisor_pid': os.getpid()}
    cloud_times, imu_times = deque(maxlen=100), deque(maxlen=1000)
    def raw_cloud(message):
        status['cloud_count'] += 1
        status['raw_points'] = message.width * message.height
        cloud_times.append(time.monotonic())
    def imu(message):
        status['imu_count'] += 1
        imu_times.append(time.monotonic())
        g = message.angular_velocity
        status['gyro_norm_radps'] = math.sqrt(g.x*g.x + g.y*g.y + g.z*g.z)
    def registered(message):
        status['registered_count'] += 1
        status['registered_frame'] = message.header.frame_id
        status['registered_points'] = message.width * message.height
    def odometry(message):
        status['odom_count'] += 1
        p, v = message.pose.pose.position, message.twist.twist.linear
        status['xyz'] = [p.x, p.y, p.z]
        status['speed_mps'] = math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)
    def health(message):
        for item in message.status:
            values = {entry.key: entry.value for entry in item.values}
            previous = status['state']
            status.update(values)
            if status['state'] != previous:
                print(f"Point-LIO: {item.message}", flush=True)

    subscriptions = [
        node.create_subscription(PointCloud2, '/unilidar/cloud', raw_cloud, 100),
        node.create_subscription(Imu, '/unilidar/imu', imu, 2000),
        node.create_subscription(PointCloud2, '/cloud_registered', registered, 100),
        node.create_subscription(Odometry, '/aft_mapped_to_init', odometry, 100),
        node.create_subscription(DiagnosticArray, '/point_lio/tracking_status', health, 100),
    ]
    marker_pub = node.create_publisher(Marker, '/point_lio/live_status_marker',
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def snapshot():
        now = time.monotonic()
        for name, stamps in (('cloud', cloud_times), ('imu', imu_times)):
            status[name + '_hz'] = ((len(stamps)-1)/(stamps[-1]-stamps[0])
                                    if len(stamps) > 1 and stamps[-1] > stamps[0] else 0.)
            status[name + '_age_s'] = now - stamps[-1] if stamps else None
        status['updated_at'] = datetime.now().isoformat()
        temp = out / 'status.tmp'
        temp.write_text(json.dumps(status, indent=2, ensure_ascii=False))
        temp.replace(out / 'status.json')
        marker = Marker()
        marker.header.frame_id = 'camera_init'
        marker.ns = 'live_status'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.z = 3.
        marker.pose.orientation.w = 1.
        marker.scale.z = .4
        marker.color.a = 1.
        good = status['state'] == 'TRACKING'
        marker.color.r = .2 if good else 1.
        marker.color.g = 1. if good else .25
        marker.color.b = .2
        marker.text = f"LIVE L1 | {status['state']}\nPoints: {status['raw_points']} | IMU: {status['imu_hz']:.0f} Hz"
        if status['state'] == 'LOST':
            marker.text += '\nOUTPUT STOPPED - retained map, restart required'
        marker_pub.publish(marker)

    timer = node.create_timer(.5, snapshot)
    def spawn(name, command):
        with (out / f'{name}.log').open('w') as log:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       stdin=subprocess.DEVNULL, start_new_session=True)
        processes.append(process)
        status[name + '_pid'] = process.pid
        return process
    def interrupted(_sig, _frame):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    try:
        until = time.monotonic() + 2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        others = [name for name in node.get_node_names() if name != node.get_name()]
        if others:
            raise RuntimeError(f'预览 domain 已有节点，未启动第二套驱动：{others}')
        driver = spawn('driver', [str(Path(get_package_prefix('unitree_lidar_ros2')) /
                         'lib/unitree_lidar_ros2/unitree_lidar_ros2_node'),
                         '--ros-args', '--params-file', str(driver_file)])
        print(f'实时雷达：{args.port}；结果目录：{out}', flush=True)
        deadline = time.monotonic() + 20
        while status['cloud_count'] < 10 or status['imu_count'] < 200:
            rclpy.spin_once(node, timeout_sec=.05)
            if driver.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('雷达没有提供足够点云/IMU，请查看 driver.log')
        viewer = spawn('rviz', ['rviz2', '-d', str(out / 'live.rviz')])
        deadline = time.monotonic() + 15
        while node.count_subscribers('/cloud_registered') < 2:
            rclpy.spin_once(node, timeout_sec=.05)
            if viewer.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('RViz 未准备好订阅点云，请查看 rviz.log')
        lio = spawn('point_lio', ['ros2', 'launch', 'point_lio',
                                'mapping_unilidar_l1.launch.py',
                                'tracking_guard_enabled:=true', 'rviz:=false'])
        print('Point-LIO 与 RViz 已启动。关闭 RViz 或在此终端按 Ctrl+C 结束本次预览。', flush=True)
        while viewer.poll() is None:
            rclpy.spin_once(node, timeout_sec=.1)
            if driver.poll() is not None or lio.poll() is not None:
                raise RuntimeError('雷达或 Point-LIO 意外退出，请查看日志')
    except KeyboardInterrupt:
        pass
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        for process in reversed(processes):
            stop(process)
        status['running'] = False
        snapshot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
