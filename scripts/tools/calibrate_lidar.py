"""Estimate base_link <- lidar_link from two walls and a vertical reference."""

import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


ROOT = Path(__file__).resolve().parents[2]
MOUNT = ROOT / 'src/usv_description/config/lidar_mount.yaml'
MIN_CELLS = 75
CELL_M = 0.06
TOLERANCE_M = 0.035
MAX_ROTATION_DEG = 15.
MAX_TRANSLATION_M = 0.30
MAX_SKEW_DEG = 1.5


def geometry(bottom_z, floor_gap, front, side):
    """Plane coordinates in the level boat frame. Right walls have negative Y."""
    if not np.isfinite([bottom_z, floor_gap, front, side]).all():
        raise ValueError('所有距离均需为有限数值，单位为米')
    if not (-3 < bottom_z < 0 and 0 <= floor_gap <= 2):
        raise ValueError('请核对船底基准和船底离地高度（允许 0 至 2 m）')
    # A 1.21 m hull with its bow flush to the wall has exactly 0.605 m clearance.
    if not (0.605 <= front <= 6 and 0.60 <= abs(side) <= 6):
        raise ValueError('船体中心至前墙需在 0.605 至 6 m 内，至侧墙需在 0.60 至 6 m 内')
    return np.array([front, side, bottom_z - floor_gap])


def average_cells(points):
    # Do not let many repeats of the same beam dominate the fit.
    ids = np.floor(points / CELL_M).astype(np.int32)
    _, labels, counts = np.unique(ids, axis=0, return_inverse=True, return_counts=True)
    labels = labels.ravel()
    return np.column_stack([np.bincount(labels, weights=a) / counts for a in points.T])


def plane(points, axis, coordinate, name, rng):
    """RANSAC in the approximate base frame, then orthogonal least squares."""
    # n @ q = d, with n pointing along the positive boat axis for BOTH wall sides.
    lateral = np.linalg.norm(np.delete(points, axis, axis=1), axis=1)
    inside = np.abs(points[:, axis] - coordinate) < 0.40 + 0.28 * lateral
    if axis != 2:
        # Prefer the patch directly opposite the boat. Distant background
        # otherwise dominates a temporary target board in an open space.
        inside &= lateral < 2.5
    region = points[inside]
    if len(region) < MIN_CELLS:
        raise ValueError(f'{name}附近回波太少，请核对方向、量距及遮挡')
    check = region[rng.choice(len(region), min(3500, len(region)), replace=False)]
    triples = region[rng.integers(len(region), size=(900, 3))]
    a, b, c = triples.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    norms = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(norms[:, None], 1.e-12)
    normals *= np.sign(normals[:, axis, None])
    offsets = (normals * a).sum(axis=1)
    valid = ((norms > 0.06) & (normals[:, axis] > math.cos(math.radians(MAX_ROTATION_DEG)))
             & (np.abs(offsets - coordinate) < MAX_TRANSLATION_M + 0.05))
    normals, offsets = normals[valid], offsets[valid]
    if not len(normals):
        raise ValueError(f'{name}未找到方向、距离均可信的平面，请检查摆放和当前外参初值')
    scores = np.empty(len(normals), dtype=int)
    for i in range(0, len(normals), 64):
        sub = slice(i, i + 64)
        delta = check @ normals[sub].T - offsets[sub]
        scores[sub] = np.count_nonzero(np.abs(delta) <= TOLERANCE_M, axis=0)
    best = scores.argmax()
    n, d = normals[best], offsets[best]
    for _ in range(4):
        support = region[np.abs(region @ n - d) <= TOLERANCE_M]
        if len(support) < max(MIN_CELLS, 0.12 * len(region)):
            raise ValueError(f'{name}有效平面点不足或杂物过多，请选一块更大、更干净的平面')
        center = support.mean(axis=0)
        _, _, basis = np.linalg.svd(support - center, full_matrices=False)
        n = basis[-1] * np.sign(basis[-1, axis])
        d = np.median(support @ n)
    # Reject narrow stripes and surfaces that can be confused with another plane.
    spread = np.diff(np.percentile(support @ basis[:2].T, [5, 95], axis=0), axis=0)[0]
    if spread.min() < 0.50:
        raise ValueError(f'{name}回波过于集中，两个方向都要有足够跨度，请增大可见面积')
    other = ((normals @ n > 0.998) & (np.abs(offsets - d) > 0.10)
             & (scores > scores[best] * 0.75))
    if other.any():
        raise ValueError(f'{name}附近存在两个可能的平行面，请移开遮挡物或换场地')
    return n, support


def vertical_reference(coords, floor_gap, ceiling_height, lidar_height):
    if ceiling_height is not None and lidar_height is not None:
        raise ValueError('请选择天花板净高或雷达中心离地高度中的一项')
    if ceiling_height is not None:
        if not math.isfinite(ceiling_height) or not 0.2 < coords[2] + ceiling_height < 9.:
            raise ValueError('请核对天花板距地面净高，单位为米')
        return '天花板'
    if lidar_height is not None:
        if not math.isfinite(lidar_height) or not floor_gap < lidar_height < floor_gap + 3:
            raise ValueError('雷达中心离地高度应大于船底离地高度，单位为米')
        return '实测雷达高度'
    return '地面'


def solve(points, *, bottom_z, floor_gap, front, side, guess_xyz, guess_rpy,
          ceiling_height=None, lidar_height=None):
    """Return metric XYZ and fixed-axis RPY radians, without changing the mount."""
    coords = geometry(bottom_z, floor_gap, front, side)
    reference = vertical_reference(coords, floor_gap, ceiling_height, lidar_height)
    if ceiling_height is not None:
        coords[2] += ceiling_height
    t0, rpy = np.asarray(guess_xyz, dtype=float), np.asarray(guess_rpy, dtype=float)
    if t0.shape != (3,) or rpy.shape != (3,) or not np.isfinite([t0, rpy]).all():
        raise ValueError('外参初值必须有 3 个有限的 XYZ 和 RPY 数值')
    r0 = Rotation.from_euler('xyz', rpy).as_matrix()
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError('需要 N×3 的原始 lidar_link 点坐标')
    pts = pts[np.isfinite(pts).all(axis=1) & (np.abs(pts) < 10.).all(axis=1)]
    rng = np.random.default_rng(345)
    if len(pts) > 180000:
        pts = pts[rng.choice(len(pts), 180000, replace=False)]
    approx = pts @ r0.T + t0
    outside = (np.abs(approx[:, 0]) > .78) | (np.abs(approx[:, 1]) > .48)
    if min(front, abs(side)) < 1.:
        # A nearby wall extends well above the hull. Keep its upper returns.
        outside |= (approx[:, 2] > .25)
    pts = average_cells(approx[outside])
    if reference == '地面' and (not len(pts) or np.min(pts[:, 2]) > coords[2] + .45):
        raise ValueError('未看到地面。可用 --lidar-height 指定雷达中心离地实测高度，'
                         '或用 --ceiling-height 指定水平天花板离地净高')
    names = ['前墙', '左墙' if side > 0 else '右墙']
    if lidar_height is None:
        names.append(reference)
    fits = [plane(pts, i, coords[i], name, rng) for i, name in enumerate(names)]
    normals = np.array([n for n, _ in fits])
    if lidar_height is not None:
        # Two perpendicular vertical walls determine attitude but never Z.
        up = np.cross(normals[0], normals[1])
        if up[2] <= 0.:
            raise ValueError('墙面方向异常，无法确定船体向上方向')
        normals = np.vstack([normals, up / np.linalg.norm(up)])
    angle_errors = np.degrees(np.arcsin(np.clip(normals @ normals.T - np.eye(3), -1, 1)))
    skew = float(np.abs(angle_errors).max())
    if skew > MAX_SKEW_DEG or np.linalg.det(normals) <= 0:
        raise ValueError(f'平面垂直度误差 {skew:.2f}°，请检查墙角和参考面')
    # Project measured plane normals onto SO(3). Each plane fixes one translation.
    u, _, vt = np.linalg.svd(normals)
    correction = u @ vt
    rotation = correction @ r0
    raw_support = [(support - t0) @ r0 for _, support in fits]
    offsets = np.array([np.median(p @ rotation[i]) for i, p in enumerate(raw_support)])
    if lidar_height is not None:
        offsets = np.append(offsets, -lidar_height)
    xyz = coords - offsets
    error_deg = float(np.degrees(Rotation.from_matrix(correction).magnitude()))
    if error_deg > MAX_ROTATION_DEG or np.max(np.abs(xyz - t0)) > MAX_TRANSLATION_M:
        raise ValueError('解与安装初值相差超过 15° 或某一轴超过 30 cm，请检查摆放和尺寸')
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = xyz
    quality = {}
    for i, support in enumerate(raw_support):
        errors = support @ rotation[i] - offsets[i]
        p95 = float(np.percentile(np.abs(errors), 95))
        if p95 > 0.04:
            raise ValueError(f'{names[i]}拟合残差过大，检查平整度、船体晃动及遮挡')
        quality[names[i]] = {'cells': len(errors), 'p95_m': p95,
                             'rms_m': float(np.sqrt(np.mean(errors**2)))}
    return {'lidar_xyz': xyz.tolist(),
            'lidar_rpy': Rotation.from_matrix(rotation).as_euler('xyz').tolist(),
            'matrix': matrix.tolist(), 'quality': quality, 'orthogonality_error_deg': skew,
            'rotation_change_deg': error_deg, 'vertical_reference': reference,
            'lidar_height_above_bottom_m': float(xyz[2] - bottom_z)}


def demonstration(bottom_z):
    """Synthetic, reproducible, no ROS or devices."""
    rng = np.random.default_rng(5432)
    front, side, gap = 2.4, 2., 0.18
    coords = geometry(bottom_z, gap, front, side)
    surfaces = []
    for axis, value in enumerate(coords):
        plane_points = rng.uniform([-2., -2., coords[2]], [front, side, 1.], (4000, 3))
        plane_points[:, axis] = value
        surfaces.append(plane_points)
    base = np.vstack([*surfaces, rng.uniform(-3., 3., (850, 3))])
    angle = Rotation.from_euler('xyz', [1.5, -2., -42.], degrees=True)
    raw = angle.inv().apply(base - [0.022, 0.113, -0.012])
    return raw + rng.normal(0., .006, raw.shape), front, side, gap


def measurements(args):
    front, gap = args.front, args.floor_gap
    if front is None:
        front = float(input('船体中心到正前墙的垂直距离（米） > '))
    if args.left is None and args.right is None:
        where = input('面对船头，侧墙在左还是右？输入 L 或 R > ').strip().lower()
        if where not in ('l', 'r', '左', '右'):
            raise ValueError('侧墙请输入 L 或 R')
        distance = float(input('船体中心到侧墙的垂直距离（米） > '))
        left = where in ('l', '左')
    else:
        left = args.left is not None
        distance = args.left if left else args.right
    if distance <= 0:
        raise ValueError('侧墙距离请填写正数')
    if gap is None:
        gap = float(input('船底中心基准到地面的垂直距离（米，贴地填 0） > '))
    return front, distance if left else -distance, gap


def arguments():
    parser = argparse.ArgumentParser(
        description='双墙与高度基准标定，输出 lidar_link 到 base_link 的矩阵。不会写入实船配置。',
        allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--demo', action='store_true', help='仅用合成数据自测')
    mode.add_argument('--start-driver', action='store_true', help='临时启动一台独立 L1 驱动')
    mode.add_argument('--listen', action='store_true', help='只监听已运行的原始雷达话题')
    mode.add_argument('--input', type=Path, help='离线读取上次采集的 points.npy')
    parser.add_argument('--front', type=float, help='船体中心至正前墙距离（米）')
    wall = parser.add_mutually_exclusive_group()
    wall.add_argument('--left', type=float, help='船体中心至左墙距离（正数，米）')
    wall.add_argument('--right', type=float, help='船体中心至右墙距离（正数，米）')
    parser.add_argument('--floor-gap', type=float, help='船底基准离地高度（米，贴地为 0）')
    vertical = parser.add_mutually_exclusive_group()
    vertical.add_argument('--lidar-height', type=float, help='实测雷达中心离地高度（米）')
    vertical.add_argument('--ceiling-height', type=float, help='水平天花板离地净高（米）')
    parser.add_argument('--yaw-guess-deg', type=float, help='人工核对安装朝向后的偏航初值（度）')
    parser.add_argument('--port', help='独立 L1 串口，例如 /dev/unilidar-l1')
    parser.add_argument('--seconds', type=float, default=6., help='静止采集秒数，默认 6')
    parser.add_argument('--compare', type=Path, help='与另一次独立采集的 result.json 对比')
    parser.add_argument('--output', type=Path, help='本次结果目录，需为新目录')
    args = parser.parse_args()
    if args.port and not args.start_driver:
        parser.error('--port 仅与 --start-driver 同用')
    if not 1 <= args.seconds <= 30:
        parser.error('采集时间请设置为 1 至 30 秒')
    if args.yaw_guess_deg is not None and not -180 <= args.yaw_guess_deg <= 180:
        parser.error('偏航初值应在 -180 至 180 度内')
    if args.demo and any(x is not None for x in (
            args.left, args.right, args.front, args.floor_gap, args.compare, args.output,
            args.lidar_height, args.ceiling_height, args.yaw_guess_deg)):
        parser.error('--demo 仅用于自测，不能指定实测尺寸或文件')
    return args


def values(sequence):
    return ' '.join(f'{v:.8f}' for v in sequence)


def print_result(result):
    print('各参考面拟合情况（残差不代表绝对安装精度）')
    for name, q in result['quality'].items():
        print(f"  {name}  {q['cells']} 格，均方根 {1000*q['rms_m']:.1f} mm，"
              f"绝对残差 P95 {1000*q['p95_m']:.1f} mm")
    print(f"高度基准为{result['vertical_reference']}，"
          f"平面最大垂直度误差 {result['orthogonality_error_deg']:.2f}°")
    print(f"雷达离船底 {result['lidar_height_above_bottom_m']:.4f} m，"
          f"相对拟合初值改变 {result['rotation_change_deg']:.2f}°")
    print('雷达 RPY（度，仅用于核对）', np.round(np.degrees(result['lidar_rpy']), 3))
    print('T_base_link_lidar_link   p_base = R × p_lidar + t')
    print(np.array2string(np.asarray(result['matrix']), precision=7, suppress_small=True))
    print('雷达 XYZ（米）   ', values(result['lidar_xyz']))
    print('雷达 RPY（弧度） ', values(result['lidar_rpy']))


def compare(result, previous):
    shift = np.linalg.norm(np.subtract(result['lidar_xyz'], previous['lidar_xyz']))
    r1 = Rotation.from_euler('xyz', previous['lidar_rpy'])
    r2 = Rotation.from_euler('xyz', result['lidar_rpy'])
    angle = math.degrees((r1.inv() * r2).magnitude())
    print(f'两次平移相差 {shift*1000:.1f} mm，旋转相差 {angle:.3f}°')
    return {'position_difference_m': float(shift), 'rotation_difference_deg': angle,
            'consistent': bool(shift <= .02 and angle <= .5)}


def main():
    args = arguments()
    if args.demo:
        bottom = -0.86667
        points, front, side, gap = demonstration(bottom)
        print('【模拟自测，请勿写入】真值 XYZ 0.022 0.113 -0.012 m，RPY 1.5 -2 -42°')
        result = solve(points, bottom_z=bottom, floor_gap=gap, front=front, side=side,
                       guess_xyz=[0., .10, -.00667], guess_rpy=[0., 0., -math.pi / 4])
        print_result(result)
        print('以上仅为模拟数据。没有打开雷达、保存标定值或修改参数。')
        return 0

    mount = yaml.safe_load(MOUNT.read_text(encoding='utf-8'))
    bottom = float(mount['boat_bottom_z'])
    guesses = {k: list(map(float, mount['lidar_' + k].split())) for k in ('xyz', 'rpy')}
    print('停机断开推进动力，在水平地面固定并调平船体。船头正对前墙，船身平行于侧墙。')
    print('从船体几何中心量到墙面。船底离地高度包含支架高度，与吃水无关。')
    print('当前初值 XYZ（米）', mount['lidar_xyz'], '  RPY（弧度）', mount['lidar_rpy'])
    if args.yaw_guess_deg is not None:
        guesses['rpy'][2] = math.radians(args.yaw_guess_deg)
        print(f'只在本次拟合中使用指定偏航初值 {args.yaw_guess_deg:g}°，未修改 TF。')
    front, side, gap = measurements(args)
    coords = geometry(bottom, gap, front, side)
    vertical_reference(coords, gap, args.ceiling_height, args.lidar_height)
    if min(front, abs(side)) < 1.0:
        print('墙面较近，请确认距离从船体中心量，并保持标定区域无遮挡。')
    previous = None
    if args.compare:
        previous = json.loads(args.compare.read_text(encoding='utf-8'))
        if (not isinstance(previous, dict) or previous.get('bottom_z') != bottom or
                previous.get('transform') != 'base_link <- lidar_link'):
            raise ValueError('对比文件的船底基准或坐标系不同')
        if args.input and args.input.resolve() == Path(previous['points_file']).resolve():
            raise ValueError('请用两次独立采集的数据复测')
    out = args.output or (Path.home() / '.local/share/usv-lidar-calibration' /
                          datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    out = out.expanduser().resolve()
    out.mkdir(exist_ok=False, parents=True, mode=0o700)
    frames = None
    if args.input:
        raw_file = args.input.resolve()
        if raw_file.suffix != '.npy':
            raise ValueError('请输入原始雷达 points.npy')
        points = np.load(raw_file, allow_pickle=False)
    else:
        from l1_capture import capture
        points, frames = capture(start_driver=args.start_driver, port=args.port,
                                 seconds=args.seconds)
        raw_file = out / 'points.npy'
        np.save(raw_file, points, allow_pickle=False)
    print(f'使用 {len(points)} 个原始点，文件 {raw_file}')
    digest = hashlib.sha256(np.ascontiguousarray(points).tobytes()).hexdigest()
    if previous and digest == previous.get('points_sha256'):
        raise ValueError('上次与本次点云完全相同，请重新采集')
    metadata = {
        'transform': 'base_link <- lidar_link', 'frames': frames, 'points_file': str(raw_file),
        'points_sha256': digest, 'bottom_z': bottom, 'floor_gap': gap, 'front': front,
        'side': side, 'guess_xyz': guesses['xyz'], 'guess_rpy': guesses['rpy'],
        'ceiling_height': args.ceiling_height, 'lidar_height': args.lidar_height,
        'configured_rpy': list(map(float, mount['lidar_rpy'].split())),
    }
    (out / 'survey.json').write_text(json.dumps(metadata, indent=2), encoding='utf-8')
    result = solve(points, bottom_z=bottom, floor_gap=gap, front=front, side=side,
                   guess_xyz=guesses['xyz'], guess_rpy=guesses['rpy'],
                   ceiling_height=args.ceiling_height, lidar_height=args.lidar_height)
    result.update(metadata)
    if previous is not None:
        result['comparison'] = compare(result, previous)
    report = out / 'result.json'
    report.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
                      encoding='utf-8')
    print('结果文件', report)
    if previous is not None and not result['comparison']['consistent']:
        raise ValueError('两次差异超过 2 cm 或 0.5°，暂不生成候选文件。请复核船体对齐和量距')
    print_result(result)
    print(f"点云拟合的雷达中心到前墙距离 {front - result['lidar_xyz'][0]:.4f} m，"
          f"到侧墙距离 {abs(side - result['lidar_xyz'][1]):.4f} m。")
    patch = {key: values(result[key]) for key in ('lidar_xyz', 'lidar_rpy')}
    (out / 'candidate.yaml').write_text(yaml.safe_dump(patch, sort_keys=False), encoding='utf-8')
    print('候选参数文件', out / 'candidate.yaml')
    print('未修改实船配置。请在复测一致后通过监控站「船体与安装」填入数值。')
    if previous is None:
        print('下次重新量距并采集时可追加 --compare', report)
    else:
        print('两次结果符合复测阈值，请再核对量距、船体对齐和安装方向。')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (KeyboardInterrupt, EOFError):
        sys.exit('已取消，未修改实船配置。')
    except (ValueError, RuntimeError, OSError, KeyError, TypeError, yaml.YAMLError) as exc:
        sys.exit(f'标定未通过，未修改实船配置。{exc}')
