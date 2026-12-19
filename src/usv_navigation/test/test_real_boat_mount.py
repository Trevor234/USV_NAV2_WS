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
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node as LaunchNode
from launch_ros.utilities import evaluate_parameters
import numpy as np
import pytest
import yaml


def production_launch():
    path = (Path(get_package_share_directory('my_mapping_launcher'))
            / 'launch/real_boat_system.launch.py')
    spec = importlib.util.spec_from_file_location('real_mount_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return description, context


@pytest.mark.parametrize('args,expected', [
    ([], 'mppi'), (['--controller', 'mpc'], 'mpc'), (['--goal-source', 'mission'], 'mppi'),
    (['--shore-map', 'sample', '--goal-source', 'mission'], 'mppi'),
    (['--shore-map', 'sample', '--controller', 'mpc'], 'mpc')])
def test_supervised_launch_selects_one_navigation_and_matching_feedback(args, expected):
    from usv_navigation.real_boat_runner import build_commands, parse_args

    root = Path(__file__).resolve().parents[3]
    chart = str(root / 'src/usv_navigation/config/shore_example.geojson')
    args = [chart if arg == 'sample' else arg for arg in args]
    commands = build_commands(root, parse_args(args))
    description, context = production_launch()
    for item in commands['sensors_navigation'][4:]:
        key, value = item.split(':=', 1)
        context.launch_configurations[key] = value
    includes = {}
    for action in description.entities:
        if isinstance(action, OpaqueFunction):
            for child in action.execute(context):
                child.execute(context)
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
    assert 'ekf_fusion.launch.py' not in includes
    assert includes['navsat_only.launch.py']['odometry_topic'] == '/odometry/filtered'
    assert includes['navsat_only.launch.py']['use_odometry_yaw'] == 'true'
    assert includes['navsat_only.launch.py']['use_rtk_heading'] == 'false'
    assert includes['mapping_unilidar_l1.launch.py']['lio_world_frame'] == 'lio_init'
    assert includes['mapping_unilidar_l1.launch.py']['publish_body_cloud'] == 'true'
    assert includes['cloud_filter.launch.py']['independent_scans'] == 'true'
    assert includes['geodetic_io.launch.py']['require_lio_tracking'] == 'false'
    enabled = '--shore-map' in args
    assert includes['geodetic_io.launch.py']['shore_map'] == (chart if enabled else '')
    file = includes['mppi_navigation.launch.py' if mppi else 'navigation.launch.py']['params_file']
    before = yaml.safe_load((root / 'src/usv_navigation/config/nav2_params_real.yaml').read_text())
    after = yaml.safe_load(Path(file).read_text())
    assert after['local_costmap'] == before['local_costmap']
    plugins = after['global_costmap']['global_costmap']['ros__parameters']['plugins']
    assert plugins == (['shore_layer'] if enabled else []) + [
        'obstacle_layer', 'forecast_layer', 'inflation_layer']
    assert includes['mpc_integration.launch.py']['require_obstacle_cloud'] == 'true'
    if mppi:
        assert includes['mppi_navigation.launch.py']['require_lio_tracking'] == 'false'
    assert includes['mpc_integration.launch.py']['publish_profile'] == str(not mppi).lower()
    status = '/usv/fcu_bridge/status' if mppi else '/mpc/status'
    assert includes['geodetic_io.launch.py']['execution_status_topic'] == status
    assert includes['geodetic_io.launch.py']['goal_source'] == parse_args(args).goal_source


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
    assert not relay.condition.evaluate(context)
    context.launch_configurations['gps_protocol'] = 'bench'
    assert relay.condition.evaluate(context)
    params = evaluate_parameters(context, relay._Node__parameters)[0]
    assert params['transform_to_base']
    assert params['odom_output_child_frame'] == 'base_link'
    assert [params['imu_mount_' + a] for a in 'xyz'] == pytest.approx(imu)
    assert params['imu_mount_yaw'] == yaw


def test_real_hull_and_self_mask_are_centred_and_equal():
    nav = Path(get_package_share_directory('usv_navigation')) / 'config/nav2_params_real.yaml'
    cloud = (Path(get_package_share_directory('usv_cloud_filter'))
             / 'config/cloud_filter_params_real.yaml')
    cfg = yaml.safe_load(nav.read_text())
    mask = yaml.safe_load(cloud.read_text())['obstacle_filter']['ros__parameters']
    mounting = (Path(get_package_share_directory('my_mapping_launcher'))
                / 'config/sensor_mounting_real.yaml')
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


@pytest.mark.parametrize('protocol', ['mavros', 'bench'])
def test_native_localization_and_cloud_filter_with_real_mount(tmp_path, protocol):
    import rclpy
    from mavros_msgs.msg import GPSRAW
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus, PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Float64, Header
    from tf2_ros import Buffer, TransformListener

    fcu = protocol == 'mavros'
    # Select only production static TFs, positioning nodes and cloud filter.
    # Never include MAVROS, MPC, physical drivers or navigation/control nodes.
    share = get_package_share_directory('my_mapping_launcher')
    script = tmp_path / 'mount_only.py'
    script.write_text("""
import importlib.util
from pathlib import Path
from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
from launch_ros.actions import Node
path = Path(SHARE) / 'launch/real_boat_system.launch.py'
spec = importlib.util.spec_from_file_location('real_mount', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
description = module.generate_launch_description()
context = LaunchContext()
selected = [SetLaunchConfiguration('gps_protocol', PROTOCOL)]
for action in description.entities:
    if isinstance(action, DeclareLaunchArgument):
        action.execute(context)
        selected.append(action)
    elif isinstance(action, Node) and action._Node__node_name.startswith('base_to_'):
        selected.append(action)
    elif isinstance(action, TimerAction):
        for child in action.actions:
            if isinstance(child, Node) and child._Node__node_name in (
                    'covariance_injector', 'fcu_localization'):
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
""".replace('SHARE', repr(share)).replace('PROTOCOL', repr(protocol)))
    context = Context()
    rclpy.init(context=context, domain_id=197)
    node = Node('mount_integration_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    buffer = Buffer()
    node.tf_listener = TransformListener(buffer, node)
    received = {}
    node.probe_subscriptions = [node.create_subscription(
        cls, topic, lambda msg, key=key: received.__setitem__(key, msg),
        qos_profile_sensor_data) for cls, topic, key in [
            (Odometry, '/odometry/filtered', 'odom'),
            (Odometry, '/odometry/gps', 'gps'),
            (PointCloud2, '/usv/raw_obstacle_cloud', 'cloud'),
            (Imu, '/gps/heading_local_imu', 'heading'),
            (PointCloud2, '/usv/structure_cloud', 'structure')]]
    odom_pub = node.create_publisher(Odometry, '/aft_mapped_to_init', 10)
    imu_pub = node.create_publisher(Imu, '/mavros/imu/data' if fcu else '/unilidar/imu', 10)
    gps_pub = node.create_publisher(
        NavSatFix, '/mavros/global_position/global' if fcu else '/gps/fix', 10)
    if fcu:
        raw_pub = node.create_publisher(GPSRAW, '/mavros/gpsstatus/gps1/raw', 10)
        fcu_pub = node.create_publisher(Odometry, '/mavros/local_position/odom', 10)
    heading_pub = node.create_publisher(Float64, '/gps/heading', 10)
    cloud_pub = node.create_publisher(PointCloud2, '/unilidar/cloud', 10)
    _, launch_context = production_launch()
    values = launch_context.launch_configurations
    lever = np.array([float(values['imu_' + a]) for a in 'xyz'])
    mount = np.array([float(values['lidar_' + a]) for a in 'xyz'])
    c = math.sqrt(0.5)
    rotation = np.array([[c, -c, 0.], [c, c, 0.], [0., 0., 1.]])
    expected_position = np.array([23., -11.]) if fcu else -rotation.T @ lever
    expected_topics = ('odom', 'gps', 'cloud', 'structure' if fcu else 'heading')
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
                odom = Odometry(
                    header=Header(stamp=stamp, frame_id='lio_init' if fcu else 'camera_init'),
                    child_frame_id='base_link_lio')
                odom.pose.pose.orientation.w = 1.
                if fcu:
                    odom.pose.pose.position.x = 999.
                odom_pub.publish(odom)
                imu = Imu(header=Header(
                    stamp=stamp, frame_id='base_link' if fcu else 'unilidar_imu'))
                imu.orientation.w = 1.
                if fcu:
                    imu.orientation.z, imu.orientation.w = math.sin(0.2), math.cos(0.2)
                    raw_pub.publish(GPSRAW(fix_type=6, yaw=6708))
                    local = Odometry(header=Header(stamp=stamp, frame_id='map'),
                                     child_frame_id='base_link')
                    local.pose.pose.position.x, local.pose.pose.position.y = expected_position
                    local.pose.pose.orientation = imu.orientation
                    local.twist.twist.linear.x = 0.37
                    fcu_pub.publish(local)
                imu_pub.publish(imu)
                heading_pub.publish(Float64(data=0.4))
                gps_pub.publish(NavSatFix(
                    header=Header(stamp=stamp, frame_id='base_link' if fcu else 'gps_link'),
                    status=NavSatStatus(status=NavSatStatus.STATUS_GBAS_FIX),
                    latitude=31.2, longitude=123., altitude=10.,
                    position_covariance=[0.01, 0., 0., 0., 0.01, 0., 0., 0., 0.1],
                    position_covariance_type=NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN))
                cloud_pub.publish(point_cloud2.create_cloud(
                    Header(stamp=stamp, frame_id='unilidar_lidar'), fields,
                    [[*p, 1.] for p in lidar_points]))
                last_publish = time.monotonic()
            executor.spin_once(timeout_sec=0.02)
            if all(k in received for k in expected_topics):
                p = received['odom'].pose.pose.position
                # The test listener discovers static transforms independently of
                # the filter and EKF. Wait for its own subscriptions as well.
                if (all(buffer.can_transform('boat_bottom', child, rclpy.time.Time())
                        for child in ('unilidar_lidar', 'camera_link')) and
                        buffer.can_transform('utm', 'base_link', rclpy.time.Time()) and
                        np.linalg.norm(np.array([p.x, p.y]) - expected_position[:2]) < 0.02):
                    break
        assert all(k in received for k in expected_topics), log_path.read_text()[-5000:]
        odom = received['odom']
        assert odom.child_frame_id == 'base_link'
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        assert [p.x, p.y] == pytest.approx(expected_position[:2], abs=0.02)
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        if fcu:
            assert yaw == pytest.approx(0.4)
            assert odom.twist.twist.linear.x == pytest.approx(0.37)
            assert 'ekf_filter_node' not in node.get_node_names()
            assert 'heading_to_imu' not in node.get_node_names()
            assert 'covariance_injector' not in node.get_node_names()
            assert node.count_subscribers('/cloud_registered_body') == 0
            assert received['structure'].header.frame_id == 'base_link'
            assert received['structure'].width == 2
            assert received['gps'].header.frame_id == 'camera_init'
            geo = buffer.lookup_transform('utm', 'base_link', rclpy.time.Time())
            # Latitude 31.2, central meridian 123 E. No second antenna offset.
            assert geo.transform.translation.x == pytest.approx(500000., abs=0.02)
            assert not buffer.can_transform('lio_init', 'base_link', rclpy.time.Time())
        else:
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


@pytest.mark.parametrize('independent_scans', [False, True], ids=['lio-body', 'raw-only'])
def test_rolling_scan_levelled_at_point_times(tmp_path, independent_scans):
    """Check the legacy end-stamped body scan and the independent real L1 scan."""
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from tf2_ros import StaticTransformBroadcaster

    from usv_navigation.fcu_localization import FcuLocalization
    from usv_navigation.heading_to_imu import _quaternion_from_rpy

    _, launch = production_launch()
    mount = launch.launch_configurations
    prefix = Path(get_package_prefix('usv_cloud_filter'))
    params = prefix / 'share/usv_cloud_filter/config/cloud_filter_params_real.yaml'
    binary = prefix / 'lib/usv_cloud_filter/obstacle_filter'
    domain = 186
    rclpy.init(domain_id=domain)
    node = FcuLocalization()
    fixed = StaticTransformBroadcaster(node)
    sensor_from_hull = {}
    mounts = []
    sensors = [('unilidar_lidar', 'lidar')]
    if not independent_scans:
        sensors.append(('body', 'imu'))
    for name, prefix in sensors:
        angle = float(mount[f'{prefix}_yaw'])
        xyz = [float(mount[f'{prefix}_{a}']) for a in 'xyz']
        tf = TransformStamped(header=Header(frame_id='base_hull'), child_frame_id=name)
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
        tf.transform.rotation = _quaternion_from_rpy(0., 0., angle)
        mounts.append(tf)
        c, s = math.cos(angle), math.sin(angle)
        sensor_from_hull[name] = (np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]), xyz)
    fixed.sendTransform(mounts)
    raw = node.create_publisher(PointCloud2, '/unilidar/cloud', 5)
    inputs = {'unilidar_lidar': (raw, 0)}
    topics = ['raw_obstacle_cloud', 'structure_cloud']
    if independent_scans:
        # No LIO publisher, body TF or explicit motion_compensation option.
        options = ['-p', 'independent_scans:=true', '-p', 'structure_map_accumulate:=false']
        topics += ['safety_cloud', 'costmap_cloud', 'structure_map_cloud']
    else:
        inputs['body'] = (node.create_publisher(PointCloud2, '/cloud_registered_body', 5),
                          80_000_000)
        options = ['-p', 'motion_compensation:=true', '-r',
                   '/cloud_registered:=/cloud_registered_body']
    observed = {}
    for topic in topics:
        node.create_subscription(
            PointCloud2, '/usv/' + topic,
            lambda msg, t=topic: observed.update({t: msg}), qos_profile_sensor_data)
    fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate(('x', 'y', 'z', 'time'))]
    start_points = np.array([[10., 0., 0.05], [0., 9., 0.15], [18., -4., 0.4]])
    # Outside the safety height band but inside both structure bands.
    low_point = np.array([3.5, 2.5, -0.15])
    origin = np.array([70., -40., 0.]) if independent_scans else np.zeros(3)
    duration = 0.08

    def transmit():
        # A stationary target revisited as the boat turns, rolls, pitches and
        # advances. The last return belongs to the hull at all attitudes.
        t0 = node.get_clock().now().nanoseconds - 110_000_000
        samples = {name: [] for name in inputs}
        for i, xyz in enumerate(start_points):
            f = i / 2.
            roll, pitch, yaw = np.radians([8. - 16.*f, -5. + 10.*f, 4.*f])
            stamp = rclpy.time.Time(nanoseconds=t0 + i * 40_000_000).to_msg()
            imu = Imu(header=Header(stamp=stamp, frame_id='base_link'))
            imu.orientation = _quaternion_from_rpy(roll, pitch, yaw)
            node.on_imu(imu)
            odom = TransformStamped(header=Header(stamp=stamp, frame_id='camera_init'),
                                    child_frame_id='base_link')
            odom.transform.translation.x = float(origin[0] + 0.06*f)
            odom.transform.translation.y = float(origin[1])
            odom.transform.rotation = _quaternion_from_rpy(0., 0., yaw)
            node.tf.sendTransform(odom)
            cr, sr = math.cos(roll), math.sin(roll)
            cp, sp = math.cos(pitch), math.sin(pitch)
            cy, sy = math.cos(yaw), math.sin(yaw)
            yaw_inv = np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]])
            pitch_inv = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])
            roll_inv = np.array([[1, 0, 0], [0, cr, sr], [0, -sr, cr]])
            deck_rotation = roll_inv @ pitch_inv @ yaw_inv
            deck_point = deck_rotation @ (xyz - [0.06*f, 0., 0.])
            for name, (inv, offset) in sensor_from_hull.items():
                dt = duration * (f if name == 'unilidar_lidar' else f - 1.)
                samples[name].append([*(inv @ (deck_point - offset)), dt])
                if independent_scans and i == 1:
                    low = deck_rotation @ (low_point - [0.06*f, 0., 0.])
                    samples[name].append([*(inv @ (low - offset)), dt])
                if i == 2:
                    samples[name].append([*(inv @ ([0.60, 0., 1.] - np.array(offset))), dt])
        for name, (pub, delta) in inputs.items():
            header = Header(stamp=rclpy.time.Time(nanoseconds=t0 + delta).to_msg(), frame_id=name)
            pub.publish(point_cloud2.create_cloud(header, fields, samples[name]))
        return t0, yaw_inv @ (start_points - [0.06, 0., 0.]).T

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    log = (tmp_path / 'motion.log').open('w')
    proc = subprocess.Popen(
        [str(binary), '--ros-args', '--params-file', str(params), *options],
        env=dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),
        stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic() + 10.
        while time.monotonic() < deadline:
            assert proc.poll() is None
            if all(pub.get_subscription_count() for pub, _ in inputs.values()):
                observed.clear()
                t0, expected_end = transmit()
                spin(0.18)
                if len(observed) == len(topics):
                    break
            else:
                spin(0.05)
        assert set(observed) == set(topics), (tmp_path / 'motion.log').read_text()[-1500:]
        expected_clouds = {'raw_obstacle_cloud': (start_points, 'base_link', 0)}
        if independent_scans:
            assert raw.get_subscription_count() == 1
            assert node.count_subscribers('/cloud_registered') == 0
            assert node.count_subscribers('/cloud_registered_body') == 0
            structure = np.vstack([start_points, low_point])
            expected_clouds.update(
                safety_cloud=(start_points, 'base_link', 0),
                costmap_cloud=(structure, 'base_link', 0),
                structure_cloud=(structure, 'base_link', 0),
                structure_map_cloud=(structure + origin, 'camera_init', 0))
        else:
            expected_clouds['structure_cloud'] = (expected_end.T, 'base_link', 80_000_000)
        for key, (expected, frame, delta) in expected_clouds.items():
            msg = observed[key]
            assert msg.header.frame_id == frame
            assert rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds == t0 + delta
            points = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'])
            assert points.shape == expected.shape
            for point in expected:
                assert min(np.linalg.norm(points - point, axis=1)) < 1e-4
        observed.clear()
        malformed = point_cloud2.create_cloud(
            Header(stamp=rclpy.time.Time(nanoseconds=t0).to_msg(), frame_id='unilidar_lidar'),
            fields, [[8., 2., 0., 0.]])
        malformed.fields[2].name = 'missing_z'
        raw.publish(malformed)
        # Do not turn TF loss into a fresh empty observation or reuse old tilt.
        for stamp in (rclpy.time.Time().to_msg(), node.get_clock().now().to_msg()):
            raw.publish(point_cloud2.create_cloud(
                Header(stamp=stamp, frame_id='unilidar_lidar'), fields, [[8., 2., 0., 0.]]))
        spin(0.45)
        assert not observed
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
        log.close()
        node.destroy_node()
        rclpy.shutdown()


def test_collision_scan_uses_point_tilt_without_world_odometry(tmp_path):
    """The independent collision monitor must level a rolling scan even without map TF."""
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from tf2_ros import StaticTransformBroadcaster

    from usv_navigation.boat_addons import mppi_parameters
    from usv_navigation.fcu_localization import FcuLocalization
    from usv_navigation.heading_to_imu import _quaternion_from_rpy

    root = Path(__file__).resolve().parents[3]
    executable = root / 'mppi_ws/install/usv_perception/lib/usv_perception/water_cloud_filter_node'
    if not executable.is_file():
        pytest.skip('Independent MPPI collision filter has not been built')
    _, water = mppi_parameters(
        root / 'src/usv_navigation/config/nav2_params_real.yaml',
        root / 'src/usv_cloud_filter/config/cloud_filter_params_real.yaml',
        root / 'mppi_ws/src/usv_nav2_bringup/config')
    assert water['pointwise_tilt_compensation'] and not water['allow_latest_tf']
    params = tmp_path / 'water.yaml'
    params.write_text(yaml.safe_dump({'water_cloud_filter_node': {'ros__parameters': water}}))
    _, launch = production_launch()
    mount = launch.launch_configurations
    angle = float(mount['lidar_yaw'])
    xyz = np.array([float(mount[f'lidar_{a}']) for a in 'xyz'])
    c, s = math.cos(angle), math.sin(angle)
    mount_inv = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    domain = 187
    rclpy.init(domain_id=domain)
    node = FcuLocalization()
    fixed = StaticTransformBroadcaster(node)
    sensor = TransformStamped(header=Header(frame_id='base_hull'), child_frame_id='unilidar_lidar')
    offset = sensor.transform.translation
    offset.x, offset.y, offset.z = xyz
    sensor.transform.rotation = _quaternion_from_rpy(0., 0., angle)
    fixed.sendTransform([sensor, TransformStamped(
        header=Header(frame_id='base_link'), child_frame_id='base_stabilized')])
    raw = node.create_publisher(PointCloud2, '/unilidar/cloud', 5)
    observed = []
    node.create_subscription(
        PointCloud2, '/perception/obstacles_cloud', observed.append, qos_profile_sensor_data)
    fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate(('x', 'y', 'z', 'time'))]
    targets = np.array([[8.1, -1.2, 0.05], [0.2, 6.2, 0.15], [12.2, -4., 0.4]])
    samples = []
    angles = np.radians([[8., -10.], [0., 0.], [-8., 10.]])
    for i, (roll, pitch) in enumerate(angles):
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        pitch_inv = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])
        roll_inv = np.array([[1, 0, 0], [0, cr, sr], [0, -sr, cr]])
        point = roll_inv @ pitch_inv @ targets[i]
        samples.extend([[*(mount_inv @ (point - xyz)), i * 0.04]] * 2)
    # This hull return would cross x=0.605 m if levelled before masking.
    samples.extend([[*(mount_inv @ ([0.60, 0., -0.12] - xyz)), 0.]] * 2)

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.01)

    log = (tmp_path / 'collision.log').open('w')
    proc = subprocess.Popen(
        [str(executable), '--ros-args', '--params-file', str(params)],
        env=dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),
        stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic() + 10.
        while time.monotonic() < deadline and not observed:
            assert proc.poll() is None, (tmp_path / 'collision.log').read_text()[-1000:]
            if not raw.get_subscription_count():
                spin(0.05)
                continue
            t0 = node.get_clock().now().nanoseconds - 110_000_000
            for i, (roll, pitch) in enumerate(angles):
                stamp = rclpy.time.Time(nanoseconds=t0 + i * 40_000_000).to_msg()
                node.on_imu(Imu(header=Header(stamp=stamp, frame_id='base_link'),
                                orientation=_quaternion_from_rpy(roll, pitch, 0.)))
            header = Header(
                stamp=rclpy.time.Time(nanoseconds=t0).to_msg(), frame_id='unilidar_lidar')
            raw.publish(point_cloud2.create_cloud(header, fields, samples))
            spin(0.18)
        assert observed, (tmp_path / 'collision.log').read_text()[-1000:]
        msg = observed[-1]
        assert msg.header.frame_id == 'base_stabilized'
        assert msg.header.stamp == header.stamp
        points = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'])
        # The density filter keeps both returns in each occupied voxel.
        assert points.shape == (2 * len(targets), 3)
        for target in targets:
            assert np.count_nonzero(np.linalg.norm(points - target, axis=1) < 1e-4) == 2
        observed.clear()
        malformed = point_cloud2.create_cloud(header, fields, samples)
        malformed.fields[-1].datatype = PointField.FLOAT64
        raw.publish(malformed)
        raw.publish(point_cloud2.create_cloud(header, fields, [[8., 2., 0., 0.2]] * 2))
        spin(0.4)
        assert not observed
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
