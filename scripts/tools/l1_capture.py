"""Read untransformed Unitree L1 scans for stationary mounting calibration."""

from contextlib import contextmanager, nullcontext
import fcntl
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time


ROOT = Path(__file__).resolve().parents[2]
DRIVER_DOMAIN = 216


def _xyz(msg):
    """Read float32 XYZ by byte offsets, including row padding and mixed ring fields."""
    import numpy as np

    fields = [f for f in msg.fields if f.name in ('x', 'y', 'z')]
    if (len(fields) != 3 or {f.name for f in fields} != {'x', 'y', 'z'} or
            any(f.datatype != f.FLOAT32 or f.count != 1 or f.offset + 4 > msg.point_step
                for f in fields) or msg.row_step < msg.width * msg.point_step or
            len(msg.data) != msg.row_step * msg.height):
        raise RuntimeError('点云格式异常，要求有效的 FLOAT32 x、y、z 字段')
    offsets = sorted(f.offset for f in fields)
    if any(b - a < 4 for a, b in zip(offsets, offsets[1:])):
        raise RuntimeError('点云 XYZ 字段重叠')
    dtype = np.dtype({
        'names': [f.name for f in fields], 'offsets': [f.offset for f in fields],
        'formats': ['>f4' if msg.is_bigendian else '<f4'] * 3, 'itemsize': msg.point_step,
    })
    cloud = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                       strides=(msg.row_step, msg.point_step))
    points = np.stack([cloud[k] for k in 'xyz'], axis=-1).reshape(-1, 3)
    return points[np.isfinite(points).all(axis=1)]


@contextmanager
def _driver(port, topic, frame):
    """Hold the same session lock as scripts/deploy/orin_entry.py."""
    import yaml

    driver = ROOT / 'install/usv_perception/lib/usv_perception/unitree_lidar_node'
    config = ROOT / 'install/usv_nav2_bringup/share/usv_nav2_bringup/config/lidar_unitree_l1.yaml'
    if not config.is_file() or not os.access(driver, os.X_OK):
        raise RuntimeError('缺少本工作区 L1 驱动或参数，请先运行 ./build_real_boat.sh')
    cfg = yaml.safe_load(config.read_text())['unitree_lidar_node']['ros__parameters']
    if topic != cfg['cloud_topic'] or frame != cfg['cloud_frame']:
        raise ValueError('启动独立驱动时必须匹配已安装的 L1 话题和坐标系')
    if not port:
        aliases = ('/dev/usv-lidar', '/dev/unilidar-l1')
        ports = {Path(p).resolve() for p in aliases if Path(p).exists()}
        if len(ports) != 1:
            raise RuntimeError('未找到唯一的 L1 串口别名，请核对设备后用 --port 指定雷达串口')
        port = ports.pop()
    device = Path(port).resolve()
    if (not re.fullmatch(r'/dev/tty(?:USB|ACM)\d+', str(device)) or
            device == Path('/dev/usv-fcu').resolve() or not device.is_char_device() or
            not os.access(device, os.R_OK | os.W_OK)):
        raise RuntimeError(f'请检查 L1 的 USB 串口与读写权限，当前设备 {device}')
    state = Path.home() / '.local/state/usv-nav2'
    state.mkdir(parents=True, exist_ok=True, mode=0o700)
    with (state / 'lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('实船脚本或其他标定任务正在使用工作区') from exc
        busy = subprocess.run(['fuser', str(device)], capture_output=True, text=True)
        if busy.returncode != 1 or busy.stderr.strip():
            raise RuntimeError(f'串口 {device} 已被占用或无法确认空闲，请关闭其他雷达程序')
        command = [str(driver), '--ros-args', '--params-file', str(config),
                   '-p', 'transport:=serial', '-p', f'port:={device}']
        print(f'仅启动 L1 驱动，设备 {device}，本机 ROS 域 {DRIVER_DOMAIN}', flush=True)
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True,
                                   env=dict(os.environ, ROS_DOMAIN_ID=str(DRIVER_DOMAIN)))
        try:
            yield process
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def capture(*, topic='/lidar/points', frame='lidar_link', seconds=6.0, timeout=None,
            start_driver=False, port=None):
    """Return finite XYZ metres and valid frame count. By default only listen."""
    if timeout is None:
        timeout = 35.0 if start_driver else 12.0
    if not all(math.isfinite(v) and v > 0 for v in (seconds, timeout)):
        raise ValueError('采集时间和等待时间必须为正的有限秒数')
    if port and not start_driver:
        raise ValueError('仅启动独立雷达驱动时才能指定 --port')
    import numpy as np
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2

    old_env = {k: os.getenv(k) for k in (
        'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER')}
    context = Context()
    node = executor = None
    chunks = []
    source = first = last_valid = None
    max_gap = min(timeout, 1.5)
    last_stamp = 0

    def receive(msg):
        nonlocal first, last_valid, last_stamp, source
        pubs = node.get_publishers_info_by_topic(topic)
        if len(pubs) != 1 or (source is not None and pubs[0].endpoint_gid != source):
            raise RuntimeError(f'{topic} 发布者不唯一或发生切换，请只保留一台雷达')
        source = pubs[0].endpoint_gid
        if msg.header.frame_id != frame:
            raise RuntimeError(f'要求原始雷达坐标系 {frame}，收到 {msg.header.frame_id!r}')
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp <= last_stamp or msg.header.stamp.nanosec >= 1_000_000_000:
            raise RuntimeError('雷达时间戳无效、重复或倒退，请检查驱动时钟')
        last_stamp = stamp
        if msg.width and msg.height:
            points = _xyz(msg)
            if len(points):
                received = time.monotonic()
                if last_valid is not None and received - last_valid > max_gap:
                    raise RuntimeError('有效点云帧中断，请检查雷达和数据传输')
                last_valid = received
                if first is None:
                    first = received
                    print(f'开始采集 {topic}，请保持船体静止 {seconds:g} 秒', flush=True)
                chunks.append(points)

    try:
        if start_driver:
            os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
            os.environ.pop('ROS_STATIC_PEERS', None)
            os.environ.pop('ROS_DISCOVERY_SERVER', None)
        context.init(args=[], domain_id=DRIVER_DOMAIN if start_driver else None)
        node = Node('l1_mount_capture', context=context, start_parameter_services=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        node.create_subscription(PointCloud2, topic, receive, qos_profile_sensor_data)
        if start_driver:
            until = time.monotonic() + 1.
            while time.monotonic() < until:
                executor.spin_once(timeout_sec=.05)
            if node.get_node_names() != [node.get_name()] or source is not None:
                raise RuntimeError(f'标定域 {DRIVER_DOMAIN} 已有其他节点，未启动雷达')
        with (_driver(port, topic, frame) if start_driver else nullcontext()) as child:
            if start_driver:
                print(f'等待 L1 预热和首帧点云，最多 {timeout:g} 秒，预热不计入采集时间', flush=True)
            deadline = time.monotonic() + timeout
            while True:
                if child and child.poll() is not None:
                    raise RuntimeError(f'L1 驱动退出，退出码 {child.returncode}')
                executor.spin_once(timeout_sec=.1)
                now = time.monotonic()
                if first is None:
                    if now > deadline:
                        raise RuntimeError(f'未收到有效的 {topic} 点云，请检查雷达及 ROS 域')
                elif now - last_valid > max_gap:
                    raise RuntimeError('有效点云帧中断，请检查雷达和数据传输')
                elif last_valid - first >= seconds:
                    if len(chunks) < 3:
                        raise RuntimeError('采集不足 3 帧，请检查雷达是否断流或增加采集时间')
                    break
    finally:
        if executor:
            executor.shutdown()
        if node:
            node.destroy_node()
        context.try_shutdown()
        if start_driver:
            for key, value in old_env.items():
                if value is None:
                    os.environ.pop(key, None)
                else:
                    os.environ[key] = value
    return np.concatenate(chunks), len(chunks)
