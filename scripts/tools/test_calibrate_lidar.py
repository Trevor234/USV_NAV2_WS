"""Offline L1 extrinsics tests with known base_link geometry and noisy returns."""

import json
import sys
from types import SimpleNamespace

from calibrate_lidar import geometry, main, solve
from l1_capture import _xyz
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml


XYZ = np.array([0.036, 0.082, 0.021])
RPY = np.deg2rad([2.3, -1.7, -42.0])
ROTATION = Rotation.from_euler('xyz', RPY).as_matrix()


def scene(side=2.1, floor_gap=0.23, defect=None):
    params = {
        'bottom_z': -0.86667, 'floor_gap': floor_gap, 'front': 2.4, 'side': side,
        'guess_xyz': [0., 0.10, -0.00667], 'guess_rpy': [0., 0., -np.pi / 4],
    }
    rng = np.random.default_rng(734)
    count = 1500
    front = rng.uniform([2.4, -1.5, -0.76], [2.4, 1.5, 1.1], (count, 3))
    wall = rng.uniform([-1.6, side, -0.76], [1.7, side, 1.1], (count, 3))
    ground_z = params['bottom_z'] - floor_gap
    floor = rng.uniform([-1.9, -1.8, ground_z], [1.9, 1.8, ground_z], (count, 3))
    floor = floor[np.linalg.norm(floor[:, :2], axis=1) > 0.85]
    if defect == 'tilted':
        wall[:, 1] += wall[:, 2] * np.tan(np.deg2rad(7.))
    if defect == 'line':
        wall[:, 2] = 0.
    planes = {'front': front, 'side': wall, 'floor': floor}
    planes.pop(defect, None)
    base_points = np.vstack([*planes.values(), rng.uniform(-3., 3., (250, 3))])
    # Row-vector inverse of p_base = R * p_lidar + t.
    points = (base_points - XYZ) @ ROTATION
    points += rng.normal(0., 0.003, points.shape)
    rng.shuffle(points)
    return points, params


def assert_transform(result):
    np.testing.assert_allclose(result['lidar_xyz'], XYZ, atol=0.008)
    np.testing.assert_allclose(result['lidar_rpy'], RPY, atol=np.deg2rad(0.20))
    matrix = np.asarray(result['matrix'])
    assert matrix.shape == (4, 4)
    np.testing.assert_allclose(matrix[3], [0., 0., 0., 1.])
    np.testing.assert_allclose(matrix[:3, :3], ROTATION, atol=0.004)
    np.testing.assert_allclose(matrix[:3, 3], XYZ, atol=0.008)


@pytest.mark.parametrize(('side', 'gap'), [(2.1, 0.23), (-2.1, 0.)])
def test_lidar_to_base_link(side, gap):
    points, params = scene(side=side, floor_gap=gap)
    assert_transform(solve(points, **params))


def test_ceiling_replaces_floor():
    points, params = scene(side=-2.1, floor_gap=0.23, defect='floor')
    # A 2.70 m room puts the ceiling 1.60333 m above base_link.
    rng = np.random.default_rng(951)
    ceiling = rng.uniform([-1.9, -1.8, 1.60333], [1.9, 1.8, 1.60333], (1500, 3))
    returns = (ceiling - XYZ) @ ROTATION + rng.normal(0., 0.003, ceiling.shape)
    points = np.vstack([points, returns])
    rng.shuffle(points)
    assert_transform(solve(points, **params, ceiling_height=2.70))


def test_two_walls_and_measured_lidar_height():
    points, params = scene(floor_gap=0.23, defect='floor')
    # Height above floor = 0.23 m cradle + 0.86667 m datum + 0.021 m mount.
    result = solve(points, **params, lidar_height=1.11767)
    assert_transform(result)
    assert result['lidar_xyz'][2] == pytest.approx(0.021, abs=1.e-9)


def test_reject_conflicting_height_sources():
    points, params = scene()
    with pytest.raises(ValueError):
        solve(points, **params, ceiling_height=2.70, lidar_height=1.11767)


def test_bow_touches_wall():
    coords = geometry(-.86667, .21, .605, -.983)
    np.testing.assert_allclose(coords, [.605, -.983, -1.07667])
    with pytest.raises(ValueError, match='前墙'):
        geometry(-.86667, .21, .60, -.983)


def test_near_right_wall():
    # 0.775 m laser-to-wall distance, independently surveyed hull center at 0.693 m.
    points, params = scene(side=-0.693, floor_gap=0.)
    world = points @ ROTATION.T + XYZ
    front = np.abs(world[:, 0] - 2.4) < .02
    world[front, 0] -= 2.4 - 1.278
    visible = (world[:, 0] < 1.30) & (world[:, 1] > -.71)
    params['front'] = 1.278
    result = solve((world[visible] - XYZ) @ ROTATION, **params)
    np.testing.assert_allclose(result['lidar_xyz'], XYZ, atol=.008)
    assert result['lidar_xyz'][1] - params['side'] == pytest.approx(.775, abs=.008)
    params['side'] = -.48
    with pytest.raises(ValueError, match='侧墙'):
        solve(points, **params)


@pytest.mark.parametrize('defect', ['front', 'side', 'floor', 'tilted', 'line'])
def test_reject_underconstrained_or_nonorthogonal_scene(defect):
    points, params = scene(defect=defect)
    with pytest.raises(ValueError):
        solve(points, **params)


def test_near_pair_above_hull_with_surveyed_yaw(tmp_path, monkeypatch):
    rng = np.random.default_rng(8734)
    front = rng.uniform([.67, -.69, .05], [.67, 1.9, 2.28], (4000, 3))
    right = rng.uniform([-2.5, -.69, .05], [.67, -.69, 2.28], (4000, 3))
    rpy = [.6, -.9, 134.8]
    rot = Rotation.from_euler('xyz', rpy, degrees=True)
    pts = rot.inv().apply(np.vstack([front, right]) - [0., -.13, -.00667])
    pts += rng.normal(0., .007, pts.shape)
    np.save(tmp_path / 'points.npy', pts)
    dest = tmp_path / 'result'
    monkeypatch.setattr(sys, 'argv', [
        'calibrate_lidar', '--input', str(tmp_path / 'points.npy'), '--front', '.67',
        '--right', '.69', '--floor-gap', '.21', '--lidar-height', '1.07',
        '--yaw-guess-deg', '135', '--output', str(dest)])
    assert main() == 0
    report = json.loads((dest / 'result.json').read_text())
    np.testing.assert_allclose(np.degrees(report['lidar_rpy']), rpy, atol=.2)
    np.testing.assert_allclose(report['lidar_xyz'], [0., -.13, -.00667], atol=.008)


def test_demo_without_physical_mount(tmp_path, monkeypatch):
    monkeypatch.setattr('calibrate_lidar.MOUNT', tmp_path / 'absent.yaml')
    monkeypatch.setattr(sys, 'argv', ['calibrate_lidar', '--demo'])
    assert main() == 0


def test_file_workflow_and_repeatability(tmp_path, monkeypatch):
    """A replay is never its own control. Reject a 5 cm survey mismatch."""
    def replay(wall, path, front=2.4, previous=None):
        argv = ['calibrate_lidar', '--input', str(tmp_path / (wall + '.npy')),
                '--' + wall, '2.1', '--front', str(front), '--floor-gap', '0.23',
                '--yaw-guess-deg', '-45', '--output', str(tmp_path / path)]
        if previous:
            argv.extend(['--compare', str(previous)])
        monkeypatch.setattr(sys, 'argv', argv)
        return main()

    for wall, side in [('left', 2.1), ('right', -2.1)]:
        np.save(tmp_path / (wall + '.npy'), scene(side)[0])
    assert replay('left', 'first') == 0
    first = tmp_path / 'first' / 'result.json'
    with pytest.raises(FileExistsError):
        replay('right', 'first')
    with pytest.raises(ValueError, match='独立采集'):
        replay('left', 'repeat', previous=first)
    assert replay('right', 'second', previous=first) == 0
    candidate = yaml.safe_load((tmp_path / 'second' / 'candidate.yaml').read_text())
    assert set(candidate) == {'lidar_xyz', 'lidar_rpy'}
    np.testing.assert_allclose(np.fromstring(candidate['lidar_xyz'], sep=' '), XYZ, atol=.008)
    np.testing.assert_allclose(np.fromstring(candidate['lidar_rpy'], sep=' '), RPY, atol=.004)
    with pytest.raises(ValueError, match='两次差异'):
        replay('right', 'mismatch', 2.45, first)
    assert not (tmp_path / 'mismatch' / 'candidate.yaml').exists()
    report = json.loads((tmp_path / 'mismatch' / 'result.json').read_text())
    assert not report['comparison']['consistent']


@pytest.mark.parametrize('big_endian', [True, False])
def test_l1_mixed_fields_padded_rows(big_endian):
    fields = [SimpleNamespace(name=k, offset=4*i, count=1, datatype=4 if i == 5 else 7,
                              FLOAT32=7) for i, k in enumerate(('x', 'y', 'z', 'i', 't', 'ring'))]
    arr = np.array([[1, 2, 3, 4, 5, 0, 0], [6, 7, 8, 9, 10, 0, 0], [np.nan]*7],
                   dtype='>f4' if big_endian else '<f4')
    msg = SimpleNamespace(fields=fields, point_step=24, row_step=28, width=1, height=3,
                          is_bigendian=big_endian, data=arr.tobytes())
    np.testing.assert_array_equal(_xyz(msg), [[1, 2, 3], [6, 7, 8]])
    fields[1].offset = 2
    with pytest.raises(RuntimeError, match='重叠'):
        _xyz(msg)
