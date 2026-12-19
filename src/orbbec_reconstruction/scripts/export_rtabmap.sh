#!/usr/bin/env bash
# 从 RTAB-Map 数据库导出轨迹与 RGB-D 帧序列（供 open3d_fusion.py 消费）
#
# 用法：
#   ./export_rtabmap.sh <session_dir>
#   例: ./export_rtabmap.sh reconstruction_output/room_001
#
# 产出（第 4 节的会话目录约定）：
#   <session>/trajectory.txt    每行: timestamp tx ty tz qx qy qz qw
#   <session>/frames/NNNNNN.color.png
#   <session>/frames/NNNNNN.depth.png
#   <session>/metadata.yaml     补全 depth_scale / 内参 / 阈值快照
#
# 为什么 metadata.yaml 是"必产出"：open3d_fusion.py 会拒绝在没有 depth_scale
# 的情况下运行（不换算会把模型整体缩放错）。所以这里必须把驱动实测到的
# 尺度写进去，而不是留空。
set -euo pipefail

SESSION="${1:-}"
if [ -z "$SESSION" ]; then
  echo "用法: $0 <session_dir>" >&2
  exit 2
fi
if [ ! -d "$SESSION" ]; then
  echo "错误: 会话目录不存在: $SESSION" >&2
  exit 2
fi

DB="$SESSION/session.db"
if [ ! -f "$DB" ]; then
  echo "错误: 找不到数据库 $DB" >&2
  echo "      先跑 mapping.launch.py 生成会话。" >&2
  exit 2
fi

source /opt/ros/jazzy/setup.bash 2>/dev/null || true

mkdir -p "$SESSION/frames"

echo "[export] 从 $DB 导出优化后轨迹 …"
# rtabmap-export 是【系统级】可执行（/opt/ros/jazzy/bin/），不在 rtabmap_util 包里，
# 所以用直接调用而不是 `ros2 run`。
#
# 参数名以本机 `rtabmap-export --help` 为准（以下均已实测确认）：
#   --poses          导出位姿
#   --poses_format 10   = stamp x y z qx qy qz qw（ROS 坐标系/四元数）
#                         这就是本包 trajectory.txt 的约定格式
#   --opt 2           用数据库里【已优化】的位姿，而不是重新算或直接用里程计位姿。
#                       用里程计原始位姿会让回环修正失效，闭环处会错层。
#   --images         导出图像（含深度，按 stamp 命名）
RTABMAP_EXPORT="${RTABMAP_EXPORT:-/opt/ros/jazzy/bin/rtabmap-export}"
if [ ! -x "$RTABMAP_EXPORT" ]; then
  RTABMAP_EXPORT="$(command -v rtabmap-export || true)"
fi
if [ -z "$RTABMAP_EXPORT" ] || [ ! -x "$RTABMAP_EXPORT" ]; then
  echo "错误: 找不到 rtabmap-export。它由 ros-jazzy-rtabmap 提供。" >&2
  exit 2
fi

"$RTABMAP_EXPORT" \
  --output_dir "$SESSION/exported" \
  --poses \
  --poses_format 10 \
  --opt 2 \
  --images \
  "$DB" \
  || { echo "错误: rtabmap-export 失败" >&2; exit 1; }

if [ -f "$SESSION/exported/poses.txt" ]; then
  mv "$SESSION/exported/poses.txt" "$SESSION/trajectory.txt"
  echo "[export] 轨迹 -> $SESSION/trajectory.txt"
else
  echo "错误: 没有生成 poses.txt —— 检查该 rtabmap 版本的 --poses 参数名" >&2
  exit 1
fi

# 帧文件按 rtabmap-export 的命名移动/重命名成 NNNNNN.color.png 约定
if [ -d "$SESSION/exported/rgb" ]; then
  i=0
  for f in "$SESSION/exported/rgb/"*.png; do
    [ -e "$f" ] || continue
    printf -v n '%06d' "$i"
    cp "$f" "$SESSION/frames/$n.color.png"
    i=$((i+1))
  done
  echo "[export] RGB 帧 $i 张"
fi
if [ -d "$SESSION/exported/depth" ]; then
  i=0
  for f in "$SESSION/exported/depth/"*.png; do
    [ -e "$f" ] || continue
    printf -v n '%06d' "$i"
    cp "$f" "$SESSION/frames/$n.depth.png"
    i=$((i+1))
  done
  echo "[export] 深度帧 $i 张"
fi

# ---- metadata.yaml ----
META="$SESSION/metadata.yaml"
if [ ! -f "$META" ]; then
  echo "[export] 未找到 metadata.yaml —— 生成模板，必须手工确认 depth_scale 后再跑融合" >&2
  cat > "$META" <<'YAML'
# ⚠️ depth_scale 必须与驱动实测一致，否则模型整体缩放错误。
#
# 查法【不能】用 ros2 param get —— 本机驱动没有暴露该参数
#   （ros2 param get /camera/camera depth_scale → Parameter not set）。
# 正确做法是【实测深度图的原始值】：
#   订阅 /camera/depth/image_raw，取有效像素中位数：
#     中位数 3016 → scale=0.001 得 3.02 m（室内合理）✓
#     中位数 3016 → scale=0.0001 得 0.30 m（不合理）✗
# 本机实测值见 config/measured/astra_pro_plus_20260912.yaml
session: "unknown"
depth_scale: null          # ← 必填，缺失时 open3d_fusion.py 会拒绝运行
depth_min_m: 0.4
depth_max_m: 4.0
voxel_size_m: 0.015
intrinsics:
  width: 640
  height: 480
  fx: null                 # ← 从 /camera/color/camera_info 抄
  fy: null
  cx: null
  cy: null
notes: "由 export_rtabmap.sh 生成的模板，请补齐 null 字段"
YAML
  echo "[export] 已写模板 $META（含 null 占位，融合前必须补齐）"
fi

echo "[export] 完成。下一步："
echo "    python3 open3d_fusion.py --session $SESSION"
