#!/usr/bin/env python3
"""PLY → PCD 转换，供 Jetson 上直接用 pcl_viewer 看。

为什么需要这个：
  * `pcl_viewer` 只接受 .PCD / .VTK，**不认 .PLY**；
  * 自带的 `pcl_converter` 在 arm64 上会 double-free 崩溃（实测）。
  * Jetson 上没有 CloudCompare / MeshLab（也没网装），所以要看完整的重建结果，
    最省事的路就是这里转一下再用 pcl_viewer。

输出 PCD 使用 PCL 的 `rgb` 打包约定（FIELDS x y z rgb，rgb 是 float32，
其位模式等于 0x00RRGGBB），这样 pcl_viewer 会按彩色显示。

用法：
    python3 ply_to_pcd.py session_cloud.ply            # 生成同名 .pcd
    python3 ply_to_pcd.py in.ply -o out.pcd
    pcl_viewer out.pcd
"""

import argparse
import os
import struct
import sys

import numpy as np

# PLY 属性类型 -> numpy dtype
_PLY_TO_NP = {
    'char': 'i1', 'uchar': 'u1', 'int8': 'i1', 'uint8': 'u1',
    'short': 'i2', 'ushort': 'u2', 'int16': 'i2', 'uint16': 'u2',
    'int': 'i4', 'uint': 'u4', 'int32': 'i4', 'uint32': 'u4',
    'float': 'f4', 'float32': 'f4', 'double': 'f8', 'float64': 'f8',
}


def read_ply_header(fh):
    """读出 PLY 头，返回 (格式, 各 element 的属性列表)。"""
    if fh.readline().strip() != b'ply':
        raise ValueError('不是 PLY 文件（缺少 ply 魔数）')
    fmt = fh.readline().strip().decode()
    elements = []
    while True:
        line = fh.readline()
        if not line:
            raise ValueError('PLY 头不完整（没有遇到 end_header）')
        parts = line.strip().decode().split()
        if not parts:
            continue
        if parts[0] == 'comment':
            continue
        if parts[0] == 'format':
            fmt = parts[1]
        elif parts[0] == 'element':
            elements.append({'name': parts[1], 'count': int(parts[2]),
                             'props': []})
        elif parts[0] == 'property':
            # property <type> <name>  （list 属性这里用不到，重建点云没有面）
            if parts[1] == 'list':
                raise ValueError('不支持含 list 属性的 PLY（带面的网格）')
            elements[-1]['props'].append((parts[1], parts[2]))
        elif parts[0] == 'end_header':
            break
    return fmt, elements


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('source', help='输入 .ply')
    ap.add_argument('-o', '--output', default='',
                    help='输出 .pcd（默认与输入同目录同名）')
    args = ap.parse_args()

    out = args.output or os.path.splitext(args.source)[0] + '.pcd'
    if not os.path.isfile(args.source):
        print(f'错误: 找不到 {args.source}', file=sys.stderr)
        return 2

    with open(args.source, 'rb') as fh:
        fmt, elements = read_ply_header(fh)
        if 'binary' not in fmt:
            print(f'错误: 只支持 binary PLY，实际是 {fmt}。'
                  f'（ASCII 的用 pcl_converter 或先转二进制）', file=sys.stderr)
            return 2
        if fmt.endswith('big_endian'):
            print('错误: 不支持 big-endian', file=sys.stderr)
            return 2

        vertex = next((e for e in elements if e['name'] == 'vertex'), None)
        if vertex is None:
            print('错误: PLY 里没有 vertex element', file=sys.stderr)
            return 2

        dtype = np.dtype([(n, _PLY_TO_NP[t]) for t, n in vertex['props']])
        n = vertex['count']
        data = np.frombuffer(fh.read(dtype.itemsize * n), dtype=dtype, count=n)

    missing = [c for c in ('x', 'y', 'z') if c not in data.dtype.names]
    if missing:
        print(f'错误: 缺少坐标属性 {missing}', file=sys.stderr)
        return 2

    xyz = np.stack([data['x'], data['y'], data['z']], axis=1).astype('<f4')

    has_rgb = all(c in data.dtype.names for c in ('red', 'green', 'blue'))
    if has_rgb:
        r = data['red'].astype('<u4')
        g = data['green'].astype('<u4')
        b = data['blue'].astype('<u4')
        packed = ((r << 16) | (g << 8) | b).astype('<u4')
        # PCL 约定：rgb 字段是 float32，其位模式就是 0x00RRGGBB
        rgb = packed.view('<f4').reshape(-1, 1)
        rec = np.hstack([xyz, rgb])
        fields, sizes, types = 'x y z rgb', '4 4 4 4', 'F F F F'
    else:
        rec = xyz
        fields, sizes, types = 'x y z', '4 4 4', 'F F F'

    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        f'FIELDS {fields}\n'
        f'SIZE {sizes}\n'
        f'TYPE {types}\n'
        f'COUNT {" ".join(["1"] * len(fields.split()))}\n'
        f'WIDTH {n}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {n}\n'
        'DATA binary\n'
    )

    with open(out, 'wb') as fh:
        fh.write(header.encode('ascii'))
        fh.write(rec.astype(rec.dtype.newbyteorder('<')).tobytes())

    print(f'{args.source} -> {out}')
    print(f'  点数 {n}，{"带颜色" if has_rgb else "无颜色"}')
    print(f'  查看: pcl_viewer {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
