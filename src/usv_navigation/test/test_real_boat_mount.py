"""Exercise the real_orin mount and perception chain without drivers or control outputs."""

import json
import math
import os
from pathlib import Path
import subprocess
import time
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node as LaunchNode
from launch_ros.utilities import evaluate_parameters
import numpy as np
import pytest
import yaml

from usv_localization.rigid_body import quaternion_from_rpy, rotation_matrix
from usv_navigation.heading_to_imu import _quaternion_from_rpy
from usv_navigation.waterline import height_band


def config(package, name):
    path = Path(get_package_share_directory(package)) / 'config' / name
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def launch_actions(package, filename, **overrides):
    """Expand the launch configuration without executing any ROS nodes."""
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    description = PythonLaunchDescriptionSource(str(path)).get_launch_description(context)
    actions = []
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            actions.extend(action.execute(context))
        else:
            actions.append(action)
    return context, actions


def launch_parameters(package, filename, executables, **overrides):
    context, actions = launch_actions(package, filename, **overrides)
    result = {}
    for node in actions:
        if not isinstance(node, LaunchNode) or node.node_executable not in executables:
            continue
        name = node.node_executable
        params = {}
        for item in evaluate_parameters(context, node._Node__parameters):
            if isinstance(item, Path):
                item = yaml.safe_load(item.read_text(encoding='utf-8'))[name]['ros__parameters']
            params.update(item)
        result[name] = params
    assert set(result) == set(executables)
    return result


@pytest.fixture(scope='module')
def production():
    return launch_parameters(
        'usv_nav2_bringup', 'real_orin.launch.py',
        ['odom_tf_bridge_node', 'unitree_lidar_node', 'hull_mask_node', 'water_cloud_filter_node',
         'obstacle_filter', 'dynamic_obstacle_tracker'],
        enable_mapping='true', enable_dynamic_tracker='true', perception_backend='cpu')


@pytest.fixture(scope='module')
def joints():
    """Expand the production description, including all fixed-axis RPY angles."""
    params = launch_parameters(
        'usv_description', 'description.launch.py', ['robot_state_publisher'])
    robot = ElementTree.fromstring(params['robot_state_publisher']['robot_description'])
    transforms = {}
    for joint in robot.findall("joint[@type='fixed']"):
        name = joint.find('child').get('link')
        transform = TransformStamped(child_frame_id=name)
        transform.header.frame_id = joint.find('parent').get('link')
        origin = joint.find('origin')
        xyz = np.array(origin.get('xyz').split(), dtype=float)
        rpy = np.array(origin.get('rpy', '0 0 0').split(), dtype=float)
        offset = transform.transform.translation
        offset.x, offset.y, offset.z = xyz.tolist()
        transform.transform.rotation = _quaternion_from_rpy(*rpy)
        transforms[name] = (transform, rotation_matrix(quaternion_from_rpy(rpy)), xyz)
    return transforms


def test_production_mount_and_point_lio_factory_calibration(joints, production):
    driver = production['unitree_lidar_node']
    mask = production['hull_mask_node']
    assert mask['sensor_frame'] == driver['cloud_frame'] == 'lidar_link'
    assert driver['imu_frame'] == 'lidar_imu_link'
    assert production['odom_tf_bridge_node']['input_odom_topic'] == '/mavros/local_position/odom'
    assert production['odom_tf_bridge_node']['publish_mapping_odom']
    assert production['odom_tf_bridge_node']['publish_imu_stabilized_tf']

    mount = config('usv_description', 'lidar_mount.yaml')
    hull, hull_rotation, hull_xyz = joints['base_hull']
    assert hull.header.frame_id == 'base_link'
    assert hull_rotation == pytest.approx(np.eye(3))
    assert hull_xyz == pytest.approx(np.zeros(3))
    bottom, _, bottom_xyz = joints['boat_bottom']
    assert bottom.header.frame_id == 'base_link'
    assert bottom_xyz == pytest.approx([0., 0., float(mount['boat_bottom_z'])])
    lidar, rotation, xyz = joints['lidar_link']
    assert lidar.header.frame_id == 'base_link'
    assert xyz[2] > bottom_xyz[2]
    assert xyz == pytest.approx(np.array(mount['lidar_xyz'].split(), dtype=float))
    assert xyz == pytest.approx(mask['lidar_xyz'])
    assert rotation == pytest.approx(rotation_matrix(quaternion_from_rpy(mask['lidar_rpy'])))

    # Point-LIO expects the inverse of the fixed lidar_link -> lidar_imu_link joint.
    imu, lidar_from_imu, imu_offset = joints['lidar_imu_link']
    assert imu.header.frame_id == 'lidar_link'
    mapping = config('point_lio', 'unilidar_l1.yaml')['/**']['ros__parameters']['mapping']
    assert not mapping['extrinsic_est_en']
    assert lidar_from_imu.T == pytest.approx(np.array(mapping['extrinsic_R']).reshape(3, 3))
    assert -lidar_from_imu.T @ imu_offset == pytest.approx(mapping['extrinsic_T'])


def test_production_hull_masks_and_dynamic_inputs(production):
    vehicle = config('usv_nav2_bringup', 'usv_vehicle_params.yaml')
    assert vehicle['footprint']['frame_id'] == 'base_link'
    corners = np.array(vehicle['footprint']['polygon'])
    extent = np.array([vehicle['vehicle']['length'], vehicle['vehicle']['beam']]) / 2
    assert corners.mean(axis=0) == pytest.approx([0., 0.])
    assert corners.min(axis=0) == pytest.approx(-extent)
    assert corners.max(axis=0) == pytest.approx(extent)
    obstacle = production['obstacle_filter']
    water = production['water_cloud_filter_node']
    assert water['guard_memory_s'] == vehicle['obstacle_guard']['memory_s']
    assert water['min_range'] == pytest.approx(0.20)
    assert obstacle['self_mask_mode'] == 'rectangle'
    for axis, half in zip('xy', extent):
        for side, limit in [('min', -half), ('max', half)]:
            assert obstacle[f'self_{axis}_{side}'] == pytest.approx(limit)
            assert water[f'hull_{side}_{axis}'] == pytest.approx(limit)

    mask = production['hull_mask_node']
    assert mask['input_topic'] == production['unitree_lidar_node']['cloud_topic']
    assert mask['output_topic'] != mask['input_topic']
    assert mask['output_topic'] == water['input_topic'] == obstacle['raw_input_topic']
    boxes = np.array(mask['boxes']).reshape(-1, 3, 2)
    assert boxes.size and np.isfinite(boxes).all() and (boxes[:, :, 0] < boxes[:, :, 1]).all()
    assert obstacle['independent_scans'] and obstacle['motion_compensation']
    tracker = production['dynamic_obstacle_tracker']
    assert tracker['input_topic'] == obstacle['raw_obstacle_output_topic']
    assert tracker['static_map_topic'] == obstacle['structure_map_output_topic']
    assert tracker['world_frame'] == obstacle['world_output_frame'] == 'map'
    assert tracker['base_frame'] == obstacle['output_frame'] == 'base_stabilized'
    _, low, high = height_band(vehicle, config('usv_description', 'lidar_mount.yaml'))
    assert (water['z_min'], water['z_max']) == pytest.approx((low, high))
    for prefix in ('raw_', 'structure_', ''):
        limits = obstacle[prefix + 'z_min'], obstacle[prefix + 'z_max']
        assert limits == pytest.approx((low, high))


def test_raised_l1_rail_masks_spare_a_target_ten_cm_outboard(production):
    mask = production['hull_mask_node']
    water = production['water_cloud_filter_node']
    boxes = np.array(mask['boxes']).reshape(-1, 3, 2)

    def masked(point):
        return np.any(np.all((point >= boxes[:, :, 0]) & (point <= boxes[:, :, 1]), axis=1))

    # Measured centroids of three recurring right rail clusters in deck axes.
    for point in ([0.045, -0.343, 0.273], [-0.155, -0.335, 0.266], [-0.035, -0.320, 0.439]):
        assert masked(point)
    # A narrow target alongside the L1 produces two distinct beams inside Stop.
    for x in (-0.074, -0.045):
        point = np.array([x, water['hull_min_y'] - 0.10, 0.132])
        assert not masked(point)
        assert np.linalg.norm(point - mask['lidar_xyz']) > water['min_range']
        assert np.linalg.norm(point[:2]) > water['min_range']


def test_real_costmaps_use_the_vehicle_footprint_and_cloud_marking():
    bringup = Path(get_package_share_directory('usv_nav2_bringup'))
    context, actions = launch_actions(
        'usv_nav2_bringup', 'nav2_stack.launch.py', enable_dynamic_tracker='true',
        waterline_filtered='true', params_file=str(bringup / 'config/nav2_params_real_safe.yaml'))
    planner = next(node for node in actions
                   if isinstance(node, LaunchNode) and node.node_executable == 'planner_server')
    [generated] = evaluate_parameters(context, planner._Node__parameters)
    active = yaml.safe_load(generated.read_text(encoding='utf-8'))
    vehicle = config('usv_nav2_bringup', 'usv_vehicle_params.yaml')
    monitor = active['collision_monitor']['ros__parameters']
    assert 'scan' in monitor['observation_sources']
    assert monitor['scan']['topic'] == '/perception/guard_scan'
    assert monitor['source_timeout'] == 0.6 and monitor['Stop']['min_points'] == 2
    for name in ('local_costmap', 'global_costmap'):
        costmap = active[name][name]['ros__parameters']
        layer = costmap['obstacle_layer']
        assert layer['cloud']['observation_persistence'] == vehicle['obstacle_guard']['memory_s']
        assert layer['scan']['topic'] == '/perception/scan'
        assert layer['scan']['observation_persistence'] == 0.
        assert layer['scan']['marking'] is False
        assert layer['scan']['clearing'] and layer['scan']['inf_is_valid']
        assert layer['cloud']['marking'] and not layer['cloud']['clearing']
        assert json.loads(costmap['footprint']) == vehicle['footprint']['polygon']
        assert 'forecast_layer' in costmap['plugins']
        assert costmap['inflation_layer']['inflation_radius'] > 0


@pytest.mark.parametrize('independent_scans', [False, True], ids=['lio-body', 'raw-only'])
def test_rolling_scan_levelled_at_point_times(tmp_path, independent_scans, production, joints):
    """Check both body-cloud and independent raw-scan levelling under REP-105 TF."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    prefix = Path(get_package_prefix('usv_cloud_filter'))

    if independent_scans:
        settings = dict(production['obstacle_filter'], structure_map_accumulate=False)
    else:
        settings = config('usv_cloud_filter', 'cloud_filter_params_real.yaml')[
            'obstacle_filter']['ros__parameters']
        settings.update(motion_compensation=True, input_topic='/cloud_registered_body')
    params = tmp_path / 'dynamic.yaml'
    params.write_text(yaml.safe_dump({'obstacle_filter': {'ros__parameters': settings}}))
    binary = prefix / 'lib/usv_cloud_filter/obstacle_filter'
    domain = 186
    rclpy.init(domain_id=domain)
    node = rclpy.create_node('rolling_scan_level_test')
    fixed = StaticTransformBroadcaster(node)
    dyn_tf = TransformBroadcaster(node)
    lidar, rotation, xyz = joints['lidar_link']
    mounts = [joints['base_hull'][0], lidar]
    sensor_from_hull = {'lidar_link': (rotation.T, xyz)}
    raw = node.create_publisher(PointCloud2, settings['raw_input_topic'], 5)
    inputs = {'lidar_link': (raw, 0)}
    topics = ['raw_obstacle_cloud', 'structure_cloud']
    if independent_scans:
        topics += ['safety_cloud', 'costmap_cloud', 'structure_map_cloud']
    else:
        # Point-LIO's body cloud uses the sensor's internal IMU frame.
        imu, lidar_from_imu, imu_offset = joints['lidar_imu_link']
        body = TransformStamped(header=imu.header, child_frame_id='body', transform=imu.transform)
        mounts.append(body)
        sensor_from_hull['body'] = (
            (rotation @ lidar_from_imu).T, xyz + rotation @ imu_offset)
        inputs['body'] = (node.create_publisher(PointCloud2, settings['input_topic'], 5),
                          80_000_000)
    fixed.sendTransform(mounts)
    observed = {}
    for topic in topics:
        node.create_subscription(
            PointCloud2, '/usv/' + topic,
            lambda msg, t=topic: observed.update({t: msg}), qos_profile_sensor_data)
    fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate(('x', 'y', 'z', 'time'))]
    start_points = np.array([[10., 0., 0.05], [0., 9., 0.15], [18., -4., 0.4]])
    below_band = np.array([3.5, 2.5, settings['raw_z_min'] - 0.05])
    above_band = np.array([2.5, 3.5, settings['raw_z_max'] + 0.05])
    if independent_scans:
        # All three height bands must agree on the real vehicle, even near the water.
        start_points[:, 2] = settings['raw_z_min'] + min(
            0.05, (settings['raw_z_max'] - settings['raw_z_min']) / 4) * np.arange(1, 4)
    origin = np.array([70., -40., 0.]) if independent_scans else np.zeros(3)
    duration = 0.08

    def transmit():
        t0 = node.get_clock().now().nanoseconds - 110_000_000
        samples = {name: [] for name in inputs}
        for i, xyz in enumerate(start_points):
            f = i / 2.
            roll, pitch, yaw = np.radians([8. - 16.*f, -5. + 10.*f, 4.*f])
            stamp = rclpy.time.Time(nanoseconds=t0 + i * 40_000_000).to_msg()
            # REP-105: map -> base_link carries full roll/pitch/yaw;
            # base_link -> base_stabilized removes roll/pitch (inverse tilt).
            base_tf = TransformStamped(header=Header(stamp=stamp, frame_id='map'),
                                       child_frame_id='base_link')
            base_tf.transform.translation.x = float(origin[0] + 0.06*f)
            base_tf.transform.translation.y = float(origin[1])
            base_tf.transform.rotation = _quaternion_from_rpy(roll, pitch, yaw)
            stab_tf = TransformStamped(header=Header(stamp=stamp, frame_id='base_link'),
                                       child_frame_id='base_stabilized')
            q_rp = _quaternion_from_rpy(roll, pitch, 0.0)
            stab_tf.transform.rotation.x = -q_rp.x
            stab_tf.transform.rotation.y = -q_rp.y
            stab_tf.transform.rotation.z = -q_rp.z
            stab_tf.transform.rotation.w = q_rp.w
            dyn_tf.sendTransform([base_tf, stab_tf])
            cr, sr = math.cos(roll), math.sin(roll)
            cp, sp = math.cos(pitch), math.sin(pitch)
            cy, sy = math.cos(yaw), math.sin(yaw)
            yaw_inv = np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]])
            pitch_inv = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])
            roll_inv = np.array([[1, 0, 0], [0, cr, sr], [0, -sr, cr]])
            deck_rotation = roll_inv @ pitch_inv @ yaw_inv
            deck_point = deck_rotation @ (xyz - [0.06*f, 0., 0.])
            for name, (inv, offset) in sensor_from_hull.items():
                dt = duration * (f if name == 'lidar_link' else f - 1.)
                samples[name].append([*(inv @ (deck_point - offset)), dt])
                if independent_scans and i == 1:
                    for outside in (below_band, above_band):
                        deck = deck_rotation @ (outside - [0.06*f, 0., 0.])
                        samples[name].append([*(inv @ (deck - offset)), dt])
                if i == 2:
                    hull_hit = np.array([0.99 * settings['self_x_max'], 0., 1.])
                    samples[name].append([*(inv @ (hull_hit - offset)), dt])
        for name, (pub, delta) in inputs.items():
            hdr = Header(stamp=rclpy.time.Time(nanoseconds=t0 + delta).to_msg(), frame_id=name)
            pub.publish(point_cloud2.create_cloud(hdr, fields, samples[name]))
        return t0, yaw_inv @ (start_points - [0.06, 0., 0.]).T

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    log = (tmp_path / 'motion.log').open('w')
    proc = subprocess.Popen(
        [str(binary), '--ros-args', '--params-file', str(params)],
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
        expected_clouds = {'raw_obstacle_cloud': (start_points, 'base_stabilized', 0)}
        if independent_scans:
            assert raw.get_subscription_count() == 1
            assert node.count_subscribers('/cloud_registered') == 0
            assert node.count_subscribers('/cloud_registered_body') == 0
            expected_clouds.update(
                safety_cloud=(start_points, 'base_stabilized', 0),
                costmap_cloud=(start_points, 'base_stabilized', 0),
                structure_cloud=(start_points, 'base_stabilized', 0),
                structure_map_cloud=(start_points + origin, 'map', 0))
        else:
            expected_clouds['structure_cloud'] = (expected_end.T, 'base_stabilized', 80_000_000)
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
            Header(stamp=rclpy.time.Time(nanoseconds=t0).to_msg(), frame_id='lidar_link'),
            fields, [[8., 2., 0., 0.]])
        malformed.fields[2].name = 'missing_z'
        raw.publish(malformed)
        for stamp in (rclpy.time.Time().to_msg(), node.get_clock().now().to_msg()):
            raw.publish(point_cloud2.create_cloud(
                Header(stamp=stamp, frame_id='lidar_link'), fields, [[8., 2., 0., 0.]]))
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
        rclpy.try_shutdown()


@pytest.mark.parametrize('waterline_profile', [False, True])
def test_collision_scan_uses_point_tilt_without_world_odometry(
        tmp_path, waterline_profile, production, joints):
    """C++ odom_tf_bridge_node + water_cloud_filter_node level rolling scans without map TF."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from tf2_ros import StaticTransformBroadcaster

    executable = (
        Path(get_package_prefix('usv_perception'))
        / 'lib/usv_perception/water_cloud_filter_node'
    )
    bridge_bin = (
        Path(get_package_prefix('usv_localization'))
        / 'lib/usv_localization/odom_tf_bridge_node'
    )
    assert executable.is_file() and bridge_bin.is_file()
    if waterline_profile:
        water = production['water_cloud_filter_node']
    else:
        water = config('usv_nav2_bringup', 'lidar_unitree_l1.yaml')[
            'water_cloud_filter_node']['ros__parameters']
        water['backend'] = 'cpu'
    assert water['pointwise_tilt_compensation'] and not water['allow_latest_tf']
    params = tmp_path / 'water.yaml'
    params.write_text(yaml.safe_dump({'water_cloud_filter_node': {'ros__parameters': water}}))
    sensor, rotation, xyz = joints['lidar_link']
    mount_inv = rotation.T
    domain = 187
    rclpy.init(domain_id=domain)
    node = rclpy.create_node('collision_scan_tilt_test')
    fixed = StaticTransformBroadcaster(node)
    fixed.sendTransform([joints['base_hull'][0], sensor])
    imu_pub = node.create_publisher(Imu, '/mavros/imu/data', 10)
    raw = node.create_publisher(PointCloud2, water['input_topic'], 5)
    observed = []
    guards = []
    node.create_subscription(
        LaserScan, '/perception/guard_scan', guards.append, qos_profile_sensor_data)
    node.create_subscription(
        PointCloud2, '/perception/obstacles_cloud', observed.append, qos_profile_sensor_data)
    fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate(('x', 'y', 'z', 'time'))]
    targets = np.array([[8.1, -1.2, 0.05], [0.2, 6.2, 0.15], [12.2, -4., 0.4]])
    if waterline_profile:
        targets[:, 2] = water['z_min'] + min(
            0.05, (water['z_max'] - water['z_min']) / 4) * np.arange(1, 4)
    copies = max(2, water['min_points_per_voxel'])
    samples = []
    angles = np.radians([[8., -10.], [0., 0.], [-8., 10.]])
    for i, (roll, pitch) in enumerate(angles):
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        pitch_inv = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])
        roll_inv = np.array([[1, 0, 0], [0, cr, sr], [0, -sr, cr]])
        point = roll_inv @ pitch_inv @ targets[i]
        samples.extend([[*(mount_inv @ (point - xyz)), i * 0.04]] * copies)
        if waterline_profile:
            # Each attitude sees returns below and above the allowed band.
            for target in ([4., 4., water['z_min'] - 0.03], [6., 4., water['z_max'] + 0.1]):
                rejected = roll_inv @ pitch_inv @ target
                samples.extend([[*(mount_inv @ (rejected - xyz)), i * 0.04]] * copies)
    hull_hit = [0.99 * water['hull_max_x'], 0., 0.1]
    samples.extend([[*(mount_inv @ (hull_hit - xyz)), 0.04]] * copies)

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.01)

    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    bridge_log = (tmp_path / 'bridge.log').open('w')
    bridge_proc = subprocess.Popen(
        [str(bridge_bin), '--ros-args', '-p', 'publish_imu_stabilized_tf:=true'],
        env=env, stdout=bridge_log, stderr=subprocess.STDOUT)
    log = (tmp_path / 'collision.log').open('w')
    proc = subprocess.Popen(
        [str(executable), '--ros-args', '--params-file', str(params)],
        env=env, stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic() + 10.
        while time.monotonic() < deadline and not observed:
            assert proc.poll() is None and bridge_proc.poll() is None, (
                tmp_path / 'collision.log').read_text()[-1000:]
            if not raw.get_subscription_count() or not imu_pub.get_subscription_count():
                spin(0.05)
                continue
            t0 = node.get_clock().now().nanoseconds - 110_000_000
            for i, (roll, pitch) in enumerate(angles):
                stamp = rclpy.time.Time(nanoseconds=t0 + i * 40_000_000).to_msg()
                imu_pub.publish(Imu(header=Header(stamp=stamp, frame_id='base_link'),
                                    orientation=_quaternion_from_rpy(roll, pitch, 0.)))
            spin(0.04)
            hdr = Header(
                stamp=rclpy.time.Time(nanoseconds=t0).to_msg(), frame_id='lidar_link')
            raw.publish(point_cloud2.create_cloud(hdr, fields, samples))
            spin(0.18)
        assert observed, (tmp_path / 'collision.log').read_text()[-1000:]
        msg = observed[-1]
        assert msg.header.frame_id == 'base_stabilized'
        assert msg.header.stamp == hdr.stamp
        points = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'])
        assert points.shape == (copies * len(targets), 3)
        for target in targets:
            assert np.count_nonzero(np.linalg.norm(points - target, axis=1) < 1e-4) == copies
        if waterline_profile:
            assert guards and guards[-1].header == msg.header
            assert np.isfinite(guards[-1].ranges).sum() == len(targets)
        else:
            assert not guards
        observed.clear()
        guards.clear()
        malformed = point_cloud2.create_cloud(hdr, fields, samples)
        malformed.fields[-1].datatype = PointField.FLOAT64
        raw.publish(malformed)
        raw.publish(point_cloud2.create_cloud(hdr, fields, [[8., 2., 0., 0.2]] * 2))
        spin(0.4)
        assert not observed and not guards
    finally:
        for child in (proc, bridge_proc):
            child.terminate()
        for child in (proc, bridge_proc):
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=5)
        log.close()
        bridge_log.close()
        node.destroy_node()
        rclpy.try_shutdown()
