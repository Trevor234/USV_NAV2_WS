"""Live L1 + production guarded Point-LIO + RViz; closes only owned processes."""

import argparse
from collections import deque
from copy import deepcopy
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
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, PointCloud2
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker
import yaml


ROOT = Path(__file__).resolve().parents[1]
BOAT_START = 'boat_start'


def installation(mount):
    """Pose of the L1 IMU in base_link, matching the two fixed URDF joints."""
    def joint(prefix):
        out = np.eye(4)
        xyz = list(map(float, mount[prefix + '_xyz'].split()))
        rpy = list(map(float, mount[prefix + '_rpy'].split()))
        if len(xyz) != 3 or len(rpy) != 3 or not np.isfinite(xyz + rpy).all():
            raise ValueError(f'Invalid {prefix} mount')
        out[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
        out[:3, 3] = xyz
        return out
    return joint('lidar') @ joint('lidar_imu_in_lidar')


def start_transform(base_from_imu, odom):
    """Anchor the LIO world once. The initial IMU pose includes gravity alignment."""
    pose = odom.pose.pose
    p, q = pose.position, pose.orientation
    quat = [q.x, q.y, q.z, q.w]
    if not np.isfinite([p.x, p.y, p.z, *quat]).all() or np.linalg.norm(quat) < 1e-6:
        return None
    world_from_imu = np.eye(4)
    world_from_imu[:3, :3] = Rotation.from_quat(quat).as_matrix()
    world_from_imu[:3, 3] = [p.x, p.y, p.z]
    anchor = base_from_imu @ np.linalg.inv(world_from_imu)
    tf = TransformStamped()
    tf.header.stamp = odom.header.stamp
    tf.header.frame_id = BOAT_START
    tf.child_frame_id = odom.header.frame_id
    t, r = tf.transform.translation, tf.transform.rotation
    t.x, t.y, t.z = anchor[:3, 3].tolist()
    r.x, r.y, r.z, r.w = Rotation.from_matrix(anchor[:3, :3]).as_quat().tolist()
    return tf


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
    parser.add_argument('--port')
    parser.add_argument('--already-streaming', action='store_true',
                        help='已持续出数的 L1，跳过待机和启动模式切换')
    parser.add_argument('--dry-run', action='store_true', help='只核对驱动、配置和话题')
    args = parser.parse_args()
    config = (Path(get_package_share_directory('usv_nav2_bringup'))
              / 'config/lidar_unitree_l1.yaml')
    driver_params = yaml.safe_load(config.read_text())['unitree_lidar_node']['ros__parameters']
    if not args.port:
        aliases = ('/dev/usv-lidar', '/dev/unilidar-l1')
        args.port = next((p for p in aliases if Path(p).exists()), driver_params['port'])
    driver_params['port'] = args.port
    if args.already_streaming:
        driver_params['initialize_working_mode'] = False
    mount_file = Path(get_package_share_directory('usv_description')) / 'config/lidar_mount.yaml'
    mount = yaml.safe_load(mount_file.read_text())
    base_from_imu = installation(mount)
    driver_bin = Path(get_package_prefix('usv_perception')) / 'lib/usv_perception/unitree_lidar_node'
    mask_bin = driver_bin.with_name('hull_mask_node')
    mask_config = config.with_name('lidar_hull_mask.yaml')
    mask_params = yaml.safe_load(mask_config.read_text())['hull_mask_node']['ros__parameters']
    mask_params.update(input_topic=driver_params['cloud_topic'],
                       sensor_frame=driver_params['cloud_frame'])
    for key in ('lidar_xyz', 'lidar_rpy'):
        mask_params[key] = list(map(float, mount[key].split()))
    masked_topic = mask_params['output_topic']
    lio_share = Path(get_package_share_directory('point_lio'))
    lio_bin = Path(get_package_prefix('point_lio')) / 'lib/point_lio/pointlio_mapping'
    for executable in (driver_bin, mask_bin, lio_bin):
        if not os.access(executable, os.X_OK):
            parser.error(f'未找到可执行文件 {executable}')
    cloud_topic = driver_params['cloud_topic']
    imu_topic = driver_params['imu_topic']
    world = 'lio_init'
    lio_command = [
        'ros2', 'launch', 'point_lio', 'mapping_unilidar_l1.launch.py',
        'tracking_guard_enabled:=true', 'rviz:=false', f'lio_world_frame:={world}',
        f'lid_topic:={masked_topic}', f'imu_topic:={imu_topic}',
    ]
    rviz = yaml.safe_load((lio_share / 'rviz_cfg/loam_livox.rviz').read_text())
    if args.dry_run:
        print(driver_bin, config, args.port, sep='\n')
        print(mount_file, mount['lidar_xyz'], mount['lidar_rpy'], sep='\n')
        print(mask_bin, mask_config, f'{cloud_topic} -> {masked_topic}', sep='\n')
        print(' '.join(lio_command))
        return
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

    driver_file = out / 'driver_parameters.yaml'
    driver_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': driver_params}}))
    mask_file = out / 'mask_parameters.yaml'
    mask_file.write_text(yaml.safe_dump({'hull_mask_node': {'ros__parameters': mask_params}}))
    manager = rviz['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = BOAT_START
    manager['Global Options']['Background Color'] = '10; 16; 23'
    manager['Views']['Current'].update({
        'Distance': 11., 'Pitch': 1.43, 'Yaw': math.pi, 'Target Frame': '<Fixed Frame>',
        'Focal Point': {'X': 0., 'Y': 0., 'Z': 0.4}})
    rviz['Window Geometry'].update({'X': 65, 'Y': 42, 'Width': 1780, 'Height': 960})
    manager['Displays'] = [d for d in manager['Displays'] if d['Name'] in (
        'Path', 'CloudRegistered')]
    for display in manager['Displays']:
        if display['Class'] == 'rviz_default_plugins/PointCloud2':
            display['Name'] = 'Height map (30 s)'
            display['Decay Time'] = 30
            display['Style'] = 'Points'
            display['Size (Pixels)'] = 2
    fresh = deepcopy(next(d for d in manager['Displays'] if d['Class'].endswith('PointCloud2')))
    fresh.update({'Name': 'Live cloud (0.3 s)', 'Decay Time': 0.3, 'Size (Pixels)': 4,
                  'Color Transformer': 'FlatColor', 'Color': '242; 252; 255', 'Enabled': True})
    manager['Displays'].append(fresh)
    manager['Displays'].append({
        'Class': 'rviz_default_plugins/Axes', 'Name': 'Start: red bow / green port',
        'Enabled': True, 'Reference Frame': BOAT_START, 'Length': 0.50, 'Radius': 0.019})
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
    static_tf = StaticTransformBroadcaster(node)
    processes = []
    status = {'mode': 'live', 'state': 'WAITING_FOR_LIDAR', 'cloud_count': 0, 'imu_count': 0,
              'registered_count': 0, 'odom_count': 0, 'raw_points': 0, 'result_dir': str(out),
              'masked_count': 0, 'masked_points': 0, 'lio_input': masked_topic,
              'domain': os.environ.get('ROS_DOMAIN_ID'), 'supervisor_pid': os.getpid()}
    cloud_times, imu_times = deque(maxlen=100), deque(maxlen=1000)
    def raw_cloud(message):
        status['cloud_count'] += 1
        status['raw_points'] = message.width * message.height
        cloud_times.append(time.monotonic())
    def masked_cloud(message):
        status['masked_count'] += 1
        status['masked_points'] = message.width * message.height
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
        if message.header.frame_id != world or message.child_frame_id != 'base_link_lio':
            return
        if not status.get('anchor_frame'):
            anchor = start_transform(base_from_imu, message)
            if anchor is None:
                return
            static_tf.sendTransform(anchor)
            status.update(anchor_frame=BOAT_START, lidar_xyz=mount['lidar_xyz'],
                          lidar_rpy=mount['lidar_rpy'])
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
        node.create_subscription(PointCloud2, cloud_topic, raw_cloud, 100),
        node.create_subscription(PointCloud2, masked_topic, masked_cloud, 10),
        node.create_subscription(Imu, imu_topic, imu, 2000),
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
        marker.header.frame_id = BOAT_START
        marker.ns = 'live_status'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = 2.1
        marker.pose.position.z = 2.8
        marker.pose.orientation.w = 1.
        marker.scale.z = .14
        marker.color.a = 1.
        good = status['state'] == 'TRACKING'
        marker.color.r = .2 if good else 1.
        marker.color.g = 1. if good else .25
        marker.color.b = .2
        marker.text = (f"LIVE L1 | {status['state']} | IMU {status['imu_hz']:.0f} Hz\n"
                       f"Raw {status['raw_points']}  ->  Masked {status['masked_points']}")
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
        mask = spawn('mask', [str(mask_bin), '--ros-args', '--params-file', str(mask_file)])
        driver = spawn('driver', [str(driver_bin), '--ros-args', '--params-file', str(driver_file)])
        print(f'实时雷达：{args.port}；结果目录：{out}', flush=True)
        deadline = time.monotonic() + 35
        while min(status['cloud_count'], status['masked_count']) < 10 or status['imu_count'] < 200:
            rclpy.spin_once(node, timeout_sec=.05)
            if driver.poll() is not None or mask.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('原始点云、屏蔽后点云或 IMU 不足，请查看 driver.log 和 mask.log')
        viewer = spawn('rviz', ['rviz2', '-d', str(out / 'live.rviz')])
        deadline = time.monotonic() + 15
        while node.count_subscribers('/cloud_registered') < 2:
            rclpy.spin_once(node, timeout_sec=.05)
            if viewer.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('RViz 未准备好订阅点云，请查看 rviz.log')
        lio = spawn('point_lio', lio_command)
        print('Point-LIO 与 RViz 已启动。关闭 RViz 或在此终端按 Ctrl+C 结束本次预览。', flush=True)
        while viewer.poll() is None:
            rclpy.spin_once(node, timeout_sec=.1)
            if any(process.poll() is not None for process in (driver, mask, lio)):
                raise RuntimeError('雷达、自船屏蔽或 Point-LIO 意外退出，请查看日志')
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
