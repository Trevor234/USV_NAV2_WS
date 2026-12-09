#!/usr/bin/env python3
"""离线 TSDF 融合与网格导出（Open3D）。

**职责边界**（第 2 节）：本脚本**不参与实时定位**。它只消费 RTAB-Map
优化后的轨迹与 RGB-D 帧，生成质量更高的最终模型。

**为什么用普通文件而不是 ROS 消息**（第 7 节）：Open3D 在 Jetson aarch64
上没有现成 wheel，必须装在独立 venv 里。如果让它直接读 ROS 消息，就得让
venv 和 ROS 的系统 Python 依赖互相妥协 —— 那会把 ROS 环境弄坏。
所以约定用**普通文件**交换数据：

    <session>/
      metadata.yaml      —— 会话参数、相机内参、深度尺度（本脚本必读）
      trajectory.txt     —— 每行: timestamp tx ty tz qx qy qz qw（优化后位姿）
      frames/            —— 000000.color.png / 000000.depth.png
      cloud.ply / mesh.ply / mesh.obj

**为什么深度必须按 depth_scale 换算**：驱动给的是 16UC1（毫米或 0.1mm），
不换算会让整个模型缩放错误（第 12 节的风险之一）。所以 metadata 里的
`depth_scale` 是必填项，缺失就拒绝运行。

用法：
    python3 open3d_fusion.py --session reconstruction_output/room_001
    python3 open3d_fusion.py --session ... --voxel 0.01 --no-mesh
"""

import argparse
import os
import sys


def _die(msg: str):
    """Print an error and exit.  Never returns."""
    print(f'错误: {msg}', file=sys.stderr)
    sys.exit(2)


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description='Offline TSDF fusion + mesh export for a reconstruction session')
    p.add_argument('--session', required=True,
                   help='Session directory produced by mapping.launch.py')
    p.add_argument('--voxel', type=float, default=0.0,
                   help='TSDF voxel size (m). 0 = read from metadata, '
                        'falling back to 0.015')
    p.add_argument('--trunc', type=float, default=0.0,
                   help='TSDF truncation distance (m). 0 = 6x voxel '
                        '(plan section 6 suggests 4-8x)')
    p.add_argument('--depth-min', type=float, default=0.0,
                   help='Minimum depth (m); 0 = from metadata')
    p.add_argument('--depth-max', type=float, default=0.0,
                   help='Maximum depth (m); 0 = from metadata')
    p.add_argument('--no-mesh', action='store_true',
                   help='Only fuse the point cloud, skip mesh extraction')
    p.add_argument('--no-color', action='store_true',
                   help='Fuse geometry only (no RGB)')
    return p.parse_args(argv)


def load_metadata(session: str) -> dict:
    """Read metadata.yaml.  Refuses to run without a usable depth_scale.

    Silently assuming a scale is exactly the failure mode that produces a
    model that is 1000x too small -- better to stop and make the operator
    record the real value.
    """
    path = os.path.join(session, 'metadata.yaml')
    if not os.path.isfile(path):
        _die(f'缺少 {path}。没有元数据就无法确定深度尺度与内参，'
             f'拒绝用猜测值生成一个尺寸错误的模型。')
    try:
        import yaml
    except ImportError:
        _die('需要 pyyaml 来读取 metadata.yaml')
    with open(path) as f:
        meta = yaml.safe_load(f) or {}
    return meta


def resolve_params(args, meta: dict):
    """Fill in defaults from metadata, then fall back to documented baselines."""
    voxel = args.voxel or float(meta.get('voxel_size_m', 0.015))
    trunc = args.trunc or voxel * 6.0
    dmin = args.depth_min or float(meta.get('depth_min_m', 0.4))
    dmax = args.depth_max or float(meta.get('depth_max_m', 4.0))
    scale = meta.get('depth_scale')
    if scale is None:
        _die('metadata.yaml 里没有 depth_scale。深度是 16UC1 的整数，'
             '缺了尺度换算会把模型整体缩放错。请先补上该字段。')
    return voxel, trunc, dmin, dmax, float(scale)


def main(argv=None) -> int:
    args = parse_args(argv)
    session = args.session
    if not os.path.isdir(session):
        _die(f'会话目录不存在: {session}')

    # 校验顺序：先 metadata（尺度/内参），再会话文件，最后才导入 Open3D。
    # 常见失败是 metadata 不完整，应该先于"文件不存在"和"依赖没装"报出来。
    meta = load_metadata(session)
    voxel, trunc, dmin, dmax, depth_scale = resolve_params(args, meta)

    # ---- 内参 ----
    intr = meta.get('intrinsics') or {}
    try:
        width = int(intr['width'])
        height = int(intr['height'])
        fx, fy = float(intr['fx']), float(intr['fy'])
        cx, cy = float(intr['cx']), float(intr['cy'])
    except (KeyError, TypeError, ValueError):
        _die('metadata.yaml 缺少有效内参 (intrinsics: width/height/fx/fy/cx/cy)。'
             '内参与当前分辨率不匹配会让模型错位（第 12 节）。')

    frames_dir = os.path.join(session, 'frames')
    traj_path = os.path.join(session, 'trajectory.txt')
    if not os.path.isdir(frames_dir):
        _die(f'缺少 {frames_dir}（RGB-D 帧序列）')
    if not os.path.isfile(traj_path):
        _die(f'缺少 {traj_path}（优化后轨迹）')

    # ---- 依赖放在【输入校验之后】再导入 ----
    # 缺 metadata / 缺内参是最常见的失败，应先于"没装 Open3D"报出来；
    # 否则环境问题会把真正的输入问题盖住，排查方向就错了。
    try:
        import numpy as np
        import open3d as o3d
    except ImportError as exc:
        _die(f'需要 Open3D 与 numpy（应装在独立 venv 里）: {exc}')

    intrinsic = o3d.camera.PinholeCameraIntrinsic(width, height, fx, fy, cx, cy)

    # ---- 位姿 ----
    poses = []
    with open(traj_path) as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            if len(parts) < 8:
                _die(f'trajectory.txt 第 {lineno} 行字段不足 8 个: {line!r}')
            try:
                vals = [float(v) for v in parts[:8]]
            except ValueError:
                _die(f'trajectory.txt 第 {lineno} 行有非数值: {line!r}')
            poses.append(vals)
    if not poses:
        _die('trajectory.txt 里没有位姿')

    print(f'会话      : {session}')
    print(f'体素/截断 : {voxel:.4f} m / {trunc:.4f} m  '
          f'({"截断=6×体素" if args.trunc == 0 else "手工指定"})')
    print(f'深度范围  : {dmin:.2f} - {dmax:.2f} m, depth_scale={depth_scale}')
    print(f'内参      : {width}x{height} fx={fx:.1f} fy={fy:.1f} '
          f'cx={cx:.1f} cy={cy:.1f}')
    print(f'位姿数    : {len(poses)}')

    volume = o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length=voxel,
        sdf_trunc=trunc,
        color_type=(o3d.pipelines.integration.TSDFVolumeColorType.NoColor
                    if args.no_color else
                    o3d.pipelines.integration.TSDFVolumeColorType.RGB8),
    )

    fused = 0
    for idx, pose in enumerate(poses):
        _, tx, ty, tz, qx, qy, qz, qw = pose
        color_path = os.path.join(frames_dir, f'{idx:06d}.color.png')
        depth_path = os.path.join(frames_dir, f'{idx:06d}.depth.png')
        if not (os.path.isfile(color_path) and os.path.isfile(depth_path)):
            # 帧与位姿索引必须一一对应；缺帧就跳过并计数，不静默错位。
            continue

        color = o3d.io.read_image(color_path)
        raw_depth = np.asarray(o3d.io.read_image(depth_path)).astype(np.float32)
        # 16UC1 是不可信的整数（米/毫米取决于驱动）—— 必须按 scale 换算
        depth_m = raw_depth * depth_scale
        depth_m[(depth_m < dmin) | (depth_m > dmax)] = 0.0
        depth = o3d.geometry.Image(depth_m.astype(np.float32))

        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            color, depth,
            depth_scale=1.0,          # 已在上面换算成米
            depth_trunc=dmax,
            convert_rgb_to_intensity=args.no_color,
        )
        # trajectory.txt 存的是相机→世界；TSDF 需要世界→相机
        T_cam_to_world = np.eye(4)
        T_cam_to_world[:3, :3] = o3d.geometry.get_rotation_matrix_from_quaternion(
            (qw, qx, qy, qz))
        T_cam_to_world[:3, 3] = (tx, ty, tz)
        volume.integrate(rgbd, intrinsic, np.linalg.inv(T_cam_to_world))
        fused += 1

    if fused == 0:
        _die('没有融合任何一帧 —— 检查 frames/ 的命名与 trajectory.txt 是否对应')

    print(f'已融合    : {fused} 帧')

    cloud = volume.extract_point_cloud()
    cloud_path = os.path.join(session, 'cloud.ply')
    o3d.io.write_point_cloud(cloud_path, cloud)
    print(f'点云      : {cloud_path}  ({len(cloud.points)} 点)')

    if not args.no_mesh:
        mesh = volume.extract_triangle_mesh()
        # 裁剪掉 TSDF 边界的碎面：不清的话模型外围会有一圈噪声壳
        mesh = mesh.crop(cloud.get_axis_aligned_bounding_box())
        mesh.compute_vertex_normals()
        mesh_path = os.path.join(session, 'mesh.ply')
        o3d.io.write_triangle_mesh(mesh_path, mesh)
        print(f'网格      : {mesh_path}  ({len(mesh.triangles)} 面)')
        obj_path = os.path.join(session, 'mesh.obj')
        o3d.io.write_triangle_mesh(obj_path, mesh)
        print(f'网格(OBJ) : {obj_path}')

    print('完成。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
