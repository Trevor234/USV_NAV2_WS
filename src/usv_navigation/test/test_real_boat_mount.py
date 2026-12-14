"""Exercise production mounting with synthetic data and no sensor/control drivers."""

import ast
import importlib.util
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node as LaunchNode
from launch_ros.utilities import evaluate_parameters
import numpy as np
import pytest
import yaml


def production_launch():
    path = Path(get_package_share_directory('my_mapping_launcher')) / 'launch/real_boat_system.launch.py'
    spec = importlib.util.spec_from_file_location('real_mount_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return description, context


@pytest.mark.parametrize('args,expected', [([], 'mppi'), (['--controller', 'mpc'], 'mpc')])
def test_supervised_launch_selects_one_navigation_and_matching_feedback(args, expected):
    from usv_navigation.real_boat_runner import build_commands, parse_args

    root = Path(__file__).resolve().parents[3]
    commands = build_commands(root, parse_args(args))
    description, context = production_launch()
    for item in commands['sensors_navigation'][4:]:
        key, value = item.split(':=', 1)
        context.launch_configurations[key] = value
    includes = {}
    for action in description.entities:
        if not isinstance(action, TimerAction):
            continue
        for child in action.actions:
            if not isinstance(child, IncludeLaunchDescription):
                continue
            if child.condition and not child.condition.evaluate(context):
                continue
            source = child.launch_description_source
            source.get_launch_description(context)
            includes[Path(source.location).name] = {
                k: perform_substitutions(context, normalize_to_list_of_substitutions(v))
                for k, v in child.launch_arguments}
    mppi = expected == 'mppi'
    assert ('mppi_navigation.launch.py' in includes) == mppi
    assert ('navigation.launch.py' in includes) != mppi
    assert includes['mpc_integration.launch.py']['publish_profile'] == str(not mppi).lower()
    status = '/usv/fcu_bridge/status' if mppi else '/mpc/status'
    assert includes['geodetic_io.launch.py']['execution_status_topic'] == status


def test_production_mount_keeps_factory_calibration_and_uses_boat_odometry():
    description, context = production_launch()
    values = context.launch_configurations
    assert values['tracking_guard_enabled'] == 'true'
    assert float(values['lidar_y']) == -0.10
    assert float(values['lidar_yaw']) == pytest.approx(math.pi / 4)
    yaw = float(values['imu_yaw'])
    rotation = np.array([[math.cos(yaw), -math.sin(yaw), 0.],
                         [math.sin(yaw), math.cos(yaw), 0.], [0., 0., 1.]])
    lidar = np.array([float(values['lidar_' + a]) for a in 'xyz'])
    imu = np.array([float(values['imu_' + a]) for a in 'xyz'])
    config = Path(get_package_share_directory('point_lio')) / 'config/unilidar_l1.yaml'
    parameters = yaml.safe_load(config.read_text())
    # Find the ROS mapping parameters without relying on the node-name wildcard.
    mapping = next(v['ros__parameters']['mapping'] for v in parameters.values())
    assert rotation.T @ (lidar - imu) == pytest.approx(mapping['extrinsic_T'])
    assert mapping['extrinsic_R'] == [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    relay = next(a for timer in description.entities if isinstance(timer, TimerAction)
                 for a in timer.actions if isinstance(a, LaunchNode)
                 and a._Node__node_name == 'covariance_injector')
    params = evaluate_parameters(context, relay._Node__parameters)[0]
    assert params['transform_to_base']
    assert params['odom_output_child_frame'] == 'base_link'
    assert [params['imu_mount_' + a] for a in 'xyz'] == pytest.approx(imu)
    assert params['imu_mount_yaw'] == yaw


def test_real_hull_and_self_mask_are_centred_and_equal():
    nav = Path(get_package_share_directory('usv_navigation')) / 'config/nav2_params_real.yaml'
    cloud = Path(get_package_share_directory('usv_cloud_filter')) / 'config/cloud_filter_params_real.yaml'
    cfg = yaml.safe_load(nav.read_text())
    mask = yaml.safe_load(cloud.read_text())['obstacle_filter']['ros__parameters']
    mounting = Path(get_package_share_directory('my_mapping_launcher')) / 'config/sensor_mounting_real.yaml'
    hull = yaml.safe_load(mounting.read_text())['hull']
    assert [mask['self_x_min'], mask['self_x_max'],
            mask['self_y_min'], mask['self_y_max']] == [-0.605, 0.605, -0.31, 0.31]
    assert mask['self_x_max'] - mask['self_x_min'] == hull['length_m']
    assert mask['self_y_max'] - mask['self_y_min'] == hull['width_m']
    for name in ('local_costmap', 'global_costmap'):
        params = cfg[name][name]['ros__parameters']
        corners = np.array(ast.literal_eval(params['footprint']))
        assert corners.mean(axis=0) == pytest.approx([0., 0.])
        assert corners.max(axis=0) == pytest.approx([mask['self_x_max'], mask['self_y_max']])
        assert corners.min(axis=0) == pytest.approx([mask['self_x_min'], mask['self_y_min']])
        assert params['inflation_layer']['inflation_radius'] == 2.0


def test_native_localization_and_cloud_filter_with_real_mount(tmp_path):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus, PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Float64, Header
    from tf2_ros import Buffer, TransformListener

    # Select only production static TFs, relay, navsat, EKF and cloud filter.
    # Never include MAVROS, MPC, physical drivers or navigation/control nodes.
    share = get_package_share_directory('my_mapping_launcher')
    script = tmp_path / 'mount_only.py'
    script.write_text('''
import importlib.util
from pathlib import Path
from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch_ros.actions import Node
path = Path(SHARE) / 'launch/real_boat_system.launch.py'
spec = importlib.util.spec_from_file_location('real_mount', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
description = module.generate_launch_description()
context = LaunchContext()
selected = []
for action in description.entities:
    if isinstance(action, DeclareLaunchArgument):
        action.execute(context)
        selected.append(action)
    elif isinstance(action, Node) and action._Node__node_name.startswith('base_to_'):
        selected.append(action)
    elif isinstance(action, TimerAction):
        for child in action.actions:
            if isinstance(child, Node) and child._Node__node_name == 'covariance_injector':
                selected.append(child)
            elif isinstance(child, IncludeLaunchDescription):
                child.launch_description_source.get_launch_description(context)
                location = child.launch_description_source.location
                if Path(location).name in ('navsat_only.launch.py', 'ekf_fusion.launch.py',
                                            'cloud_filter.launch.py'):
                    selected.append(child)
service = LaunchService()
service.include_launch_description(LaunchDescription(selected))
raise SystemExit(service.run())
'''.replace('SHARE', repr(share)))
    context = Context()
    rclpy.init(context=context, domain_id=197)
    node = Node('mount_integration_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    received = {}
    subscriptions = [node.create_subscription(
        cls, topic, lambda msg, key=key: received.__setitem__(key, msg),
        qos_profile_sensor_data) for cls, topic, key in [
            (Odometry, '/odometry/filtered', 'odom'),
            (Odometry, '/odometry/gps', 'gps'),
            (PointCloud2, '/usv/raw_obstacle_cloud', 'cloud'),
            (Imu, '/gps/heading_local_imu', 'heading')]]
    odom_pub = node.create_publisher(Odometry, '/aft_mapped_to_init', 10)
    imu_pub = node.create_publisher(Imu, '/unilidar/imu', 10)
    gps_pub = node.create_publisher(NavSatFix, '/gps/fix', 10)
    heading_pub = node.create_publisher(Float64, '/gps/heading', 10)
    cloud_pub = node.create_publisher(PointCloud2, '/unilidar/cloud', 10)
    _, launch_context = production_launch()
    values = launch_context.launch_configurations
    lever = np.array([float(values['imu_' + a]) for a in 'xyz'])
    mount = np.array([float(values['lidar_' + a]) for a in 'xyz'])
    c = math.sqrt(0.5)
    rotation = np.array([[c, -c, 0.], [c, c, 0.], [0., 0., 1.]])
    expected_position = -rotation.T @ lever  # raw IMU is at world identity
    # Two external obstacles and one equipment return inside the hull.
    body_points = np.array([[3., 0., 0.], [0., 1., 0.], [0.1, 0.1, 0.]])
    lidar_points = (rotation.T @ (body_points - mount).T).T
    fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    log_path = tmp_path / 'mount.log'
    log = log_path.open('w')
    process = subprocess.Popen([sys.executable, str(script)],
                               env=dict(os.environ, ROS_DOMAIN_ID='197'),
                               stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
    try:
        deadline = time.monotonic() + 22.
        last_publish = 0.
        while time.monotonic() < deadline:
            assert process.poll() is None, log_path.read_text()[-5000:]
            if time.monotonic() - last_publish >= 0.05:
                stamp = node.get_clock().now().to_msg()
                odom = Odometry(header=Header(stamp=stamp, frame_id='camera_init'),
                                child_frame_id='base_link_lio')
                odom.pose.pose.orientation.w = 1.
                odom_pub.publish(odom)
                imu = Imu(header=Header(stamp=stamp, frame_id='unilidar_imu'))
                imu.orientation.w = 1.
                imu_pub.publish(imu)
                heading_pub.publish(Float64(data=0.4))
                gps_pub.publish(NavSatFix(
                    header=Header(stamp=stamp, frame_id='gps_link'),
                    status=NavSatStatus(status=NavSatStatus.STATUS_GBAS_FIX),
                    latitude=31.2, longitude=123., altitude=10.,
                    position_covariance=[0.01, 0., 0., 0., 0.01, 0., 0., 0., 0.1],
                    position_covariance_type=NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN))
                cloud_pub.publish(point_cloud2.create_cloud(
                    Header(stamp=stamp, frame_id='unilidar_lidar'), fields,
                    [[*p, 1.] for p in lidar_points]))
                last_publish = time.monotonic()
            executor.spin_once(timeout_sec=0.02)
            if all(k in received for k in ('odom', 'gps', 'cloud', 'heading')):
                p = received['odom'].pose.pose.position
                # The test listener discovers static transforms independently of
                # the filter and EKF. Wait for its own subscriptions as well.
                if (all(buffer.can_transform('boat_bottom', child, rclpy.time.Time())
                        for child in ('unilidar_lidar', 'camera_link')) and
                        np.linalg.norm(np.array([p.x, p.y]) - expected_position[:2]) < 0.02):
                    break
        assert all(k in received for k in ('odom', 'gps', 'cloud', 'heading')), log_path.read_text()[-5000:]
        odom = received['odom']
        assert odom.child_frame_id == 'base_link'
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        assert [p.x, p.y] == pytest.approx(expected_position[:2], abs=0.02)
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        assert yaw == pytest.approx(-math.pi / 4, abs=0.01)
        assert received['heading'].header.frame_id == 'base_link'
        cloud = received['cloud']
        assert cloud.header.frame_id == 'base_link'
        points = list(point_cloud2.read_points(cloud, field_names=('x', 'y', 'z')))
        assert len(points) == 2  # self return removed, real front/left preserved
        assert np.array([list(p) for p in points]) == pytest.approx(body_points[:2], abs=1e-5)
        # The 86 cm measurement and camera placement are represented in real TF.
        tf = buffer.lookup_transform('boat_bottom', 'unilidar_lidar', rclpy.time.Time())
        t = tf.transform.translation
        assert [t.x, t.y, t.z] == pytest.approx([0., -0.10, 0.86], abs=1e-8)
        tf = buffer.lookup_transform('boat_bottom', 'camera_link', rclpy.time.Time())
        t = tf.transform.translation
        assert [t.x, t.y, t.z] == pytest.approx([0.13, 0., 0.68], abs=1e-8)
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
