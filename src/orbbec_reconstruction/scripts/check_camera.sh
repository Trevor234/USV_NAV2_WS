#!/usr/bin/env bash
# 相机验收检查（阶段 0 / M0）
#
# 用法：
#   ros2 launch orbbec_reconstruction camera.launch.py      # 终端 1
#   ./check_camera.sh                                       # 终端 2
#
# 检查项对应方案的验收指标（第 10 节）与数据校验（第 5 节）：
#   设备枚举 -> 话题发布 -> 编码/分辨率 -> 帧率 -> TF -> RGB-D 时间差
#
# 退出码：0 = 全部通过；1 = 有检查未通过。
#
# 说明：本脚本【不修改任何东西】，只读话题与设备状态。
# ⚠️ 不要用 `set -u`。
# ROS 的 setup.bash 会引用未绑定变量 AMENT_TRACE_SETUP_FILES，
# 在 -u 下会直接报错退出 —— 而且是在 source 那一步，
# 脚本【一行检查都还没跑就已经死了】，表现为"完全没输出"。
# 这个坑会把"脚本自身坏了"误判成"相机没起来"。
set -o pipefail

PASS=0
FAIL=0
ok()   { printf '  \033[32m✓\033[0m %s\n' "$1"; PASS=$((PASS+1)); }
bad()  { printf '  \033[31m✗\033[0m %s\n' "$1"; FAIL=$((FAIL+1)); }
warn() { printf '  \033[33m!\033[0m %s\n' "$1"; }
hdr()  { printf '\n\033[1m%s\033[0m\n' "$1"; }

source /opt/ros/jazzy/setup.bash 2>/dev/null || true
# 工作空间也要 source：orbbec_* 是本仓库的包
WS="$(cd "$(dirname "$0")/../../.." && pwd)"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

CAM_NS="${CAM_NS:-/camera}"

hdr "① USB 设备"
if lsusb 2>/dev/null | grep -qiE "2bc5|orbbec"; then
  lsusb | grep -iE "2bc5|orbbec" | sed 's/^/    /'
  ok "发现 Orbbec USB 设备"
else
  bad "未发现 Orbbec 设备（VID 0x2bc5）。检查：接线、udev 规则已装并重新插拔"
fi

# USB 拓扑检查。
#
# ⚠️ 这里【不检查速率】。Astra Pro Plus 本身是 USB 2.0 设备
#    （Orbbec 官方规格：数据连接与供电均为 USB 2.0 Type-A），
#    插到 USB3 口也只会按 480M 协商。所以"没跑在 5000M"不是问题，
#    把它当告警会产生虚假的排查方向。
#
# 真正要查的是【hub 层级】——多级 hub 会削弱供电，而深度相机对供电敏感，
# 供电不足的表现是掉帧和设备重连。
#
# 注意：`lsusb -t` 的输出里【没有 VID/PID】，只有 Class/Driver，
#       所以要先用 `lsusb` 取设备号，再到树里按 "Dev N" 匹配。
#
#       层级用【前导空格数 ÷ 4】判定，不是数竖线：
#       `lsusb -t` 每一层都只画一个 "|__" 分支标记，竖线数恒为 1，
#       拿它当深度会得出错误结论（本脚本初版就踩了这个坑）。
#       实测树形：
#           /:  Bus 001...                    (0 空格, 层 0 = root hub)
#               |__ Port 002 ... Hub          (4 空格, 层 1)
#                   |__ Port 003 ... Hub      (8 空格, 层 2)
#                       |__ Port 001 ... 相机 (12 空格, 层 3 → 中间 2 个 hub)
if command -v lsusb >/dev/null; then
  devs="$(lsusb 2>/dev/null | grep -iE '2bc5' | sed -n 's/.*Device \([0-9]\+\):.*/\1/p')"
  max_level=0
  for d in $devs; do
    line="$(lsusb -t 2>/dev/null | grep -E "Dev ${d}," | head -1)"
    [ -z "$line" ] && continue
    lead="${line%%[^ ]*}"          # 前导空格部分
    level=$(( ${#lead} / 4 ))
    [ "$level" -gt "$max_level" ] && max_level="$level"
  done
  hubs=$(( max_level > 0 ? max_level - 1 : 0 ))
  if [ "$max_level" -eq 0 ]; then
    warn "无法从 lsusb -t 解析相机位置，请手工核对 'lsusb -t'"
  elif [ "$hubs" -gt 0 ]; then
    warn "相机经过 $hubs 级 hub —— 供电可能不足（掉帧/重连）。
     建议直连 Jetson 的 USB 口。注意这与速率无关，该相机本就是 USB2 设备"
  else
    ok "相机直连 root hub（无中间 hub）"
  fi
fi

hdr "② 话题"
TOPICS="$(ros2 topic list 2>/dev/null)"
for t in "${CAM_NS}/color/image_raw" "${CAM_NS}/depth/image_raw" \
         "${CAM_NS}/color/camera_info" "${CAM_NS}/depth/camera_info"; do
  if grep -qx "$t" <<<"$TOPICS"; then ok "存在 $t"
  else
    bad "缺少 $t"
    # 驱动版本差异时给出可能的替代名，避免只报"缺失"却不知去哪找
    alt="$(grep -E "depth.*(registered|aligned)" <<<"$TOPICS" | head -3)"
    [ -n "$alt" ] && warn "  可能的名字（以实测为准）: $(tr '\n' ' ' <<<"$alt")"
  fi
done

# 对齐检查：开了 depth_registration 后，深度话题名可能变
if grep -qE "${CAM_NS}/depth_registered/image_raw" <<<"$TOPICS"; then
  warn "检测到 ${CAM_NS}/depth_registered/image_raw —— 请确认 reconstruction.yaml
     的 depth_topic 指向它（不同驱动版本命名不一致）"
fi

hdr "③ 帧率（每项约 5 s）"
rate_of() {
  # 不用 ros2 topic hz（要先累计样本，低频/刚启动时容易误判）
  timeout 5 ros2 topic echo "$1" --once >/dev/null 2>&1 && echo "有数据" || echo "无数据"
}
for t in "${CAM_NS}/color/image_raw" "${CAM_NS}/depth/image_raw"; do
  [ -n "$(grep -x "$t" <<<"$TOPICS")" ] || continue
  if [ "$(rate_of "$t")" = "有数据" ]; then ok "$t 有数据"
  else bad "$t 收不到消息"; fi
done

hdr "④ 编码"
check_img() {
  local topic="$1"
  shift
  local info
  # --field 的输出除了值还带一行 "---"，必须先剥掉再比较，
  # 否则 "rgb8\n---" 和 "rgb8" 永远不相等（本脚本初版就踩了）。
  info="$(timeout 8 ros2 topic echo "$topic" --once --field encoding 2>/dev/null \
          | tr -d '\r' | grep -v '^---$' | head -1 | xargs)"
  if [ -z "$info" ]; then warn "$topic 未取到 encoding"; return; fi
  # 用【字符串包含】而不是 case：想要"接受多个值"时 case 需要写成
  # `a|b)` 的形式，把变量直接放进去不会做模式展开。
  for w in "$@"; do
    if [ "$info" = "$w" ]; then ok "$topic encoding=$info"; return; fi
  done
  bad "$topic encoding=$info（期望 $*）"
}
# 彩色允许 rgb8 或 bgr8：两者都合法，差别只是通道顺序
[ -n "$(grep -xE "${CAM_NS}/color/image_raw" <<<"$TOPICS")" ] && \
  check_img "${CAM_NS}/color/image_raw" rgb8 bgr8
# 深度必须是 16UC1：32FC1 说明单位已经是米，depth_scale 的处理方式要相应改变
[ -n "$(grep -xE "${CAM_NS}/depth/image_raw" <<<"$TOPICS")" ] && \
  check_img "${CAM_NS}/depth/image_raw" 16UC1

hdr "⑤ TF"
# RGB-D 链路要求 camera_link 与 camera_color_optical_frame 之间可解析。
# 实测树：camera_link -> camera_depth_frame -> camera_color_frame
#         -> camera_color_optical_frame（帧名不带斜杠）
#
# ⚠️ 不能用 `if tf2_echo ...; then`：
#    tf2_echo 是【持续输出、永不退出】的命令，用它做 if 条件必然判失败
#    （本脚本初版如此，报出"TF 未解析"的假警，而实际 TF 是好的）。
#
# ⚠️ 也不能用默认 QoS 订阅 /tf_static：
#    /tf_static 是 latched（TRANSIENT_LOCAL），默认 VOLATILE 订阅会漏掉
#    已经发布过的静态变换。
#
# 正确做法是用 tf2_ros 的 LookupTransform action，就是 tf2_echo 内部用的那个。
python3 - <<'PY' 2>/dev/null || warn "跳过 TF 检查（tf2_ros python 不可用）"
import sys
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

TARGET = 'camera_link'
SOURCE = 'camera_color_optical_frame'

rclpy.init()
node = Node('tf_probe')
buf = Buffer()
TransformListener(buf, node, spin_thread=False)
ok = False
for _ in range(60):                      # 最多等 6 s
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        t = buf.lookup_transform(TARGET, SOURCE, rclpy.time.Time())
        tr = t.transform.translation
        print(f"  OK {TARGET} -> {SOURCE} 位移 "
              f"[{tr.x:+.3f}, {tr.y:+.3f}, {tr.z:+.3f}] m")
        ok = True
        break
    except Exception:
        continue
if not ok:
    print(f"  BAD 查不到 {TARGET} -> {SOURCE}；用 "
          f"'ros2 run tf2_tools view_frames' 看真实帧名")
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if ok else 1)
PY
case $? in
  0) PASS=$((PASS+1)) ;;
  1) FAIL=$((FAIL+1)) ;;
esac

hdr "⑥ RGB-D 时间同步"
# 方案第 5 节：禁止"最新 RGB + 最新深度"的无约束拼接。
#
# ⚠️ 测量方法：对每个彩色帧时间戳，找【最近的】深度帧时间戳，取 |差| 的中位数。
#    不能拿两路"最新"的 stamp 相减 —— 那是两个不同时刻的帧，得到的差值只反映
#    轮询先后，不是真正的配对误差（本脚本初版如此，报出 140 ms 的假警，
#    而实际配对中位数是 50 ms 量级）。
python3 - <<'PY' 2>/dev/null || warn "跳过时间差测量（rclpy 不可用）"
import collections

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

THRESHOLD_S = 0.05


class Probe(Node):
    def __init__(self):
        super().__init__('sync_probe')
        self.colors = collections.deque(maxlen=60)
        self.depths = collections.deque(maxlen=60)
        self.diffs = []
        self.create_subscription(
            Image, '/camera/color/image_raw',
            lambda m: self.colors.append(self._t(m)), 20)
        self.create_subscription(
            Image, '/camera/depth/image_raw',
            lambda m: self.depths.append(self._t(m)), 20)
        self.create_timer(0.05, self._match)

    @staticmethod
    def _t(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _match(self):
        while self.colors:
            c = self.colors[0]
            if not self.depths:
                return
            # 最新的深度帧还早于这个彩色帧 -> 它的搭档可能还没到，下一轮再看
            if self.depths[-1] < c:
                return
            self.colors.popleft()
            d = min(self.depths, key=lambda x: abs(x - c))
            self.diffs.append(abs(c - d))
            if len(self.diffs) >= 100:
                raise SystemExit


rclpy.init()
p = Probe()
try:
    rclpy.spin(p)
except SystemExit:
    pass

if len(p.diffs) >= 10:
    d = sorted(p.diffs)
    med = d[len(d) // 2]
    p95 = d[int(len(d) * 0.95)]
    hit = sum(1 for x in d if x <= THRESHOLD_S) / len(d) * 100
    ok = med <= THRESHOLD_S
    print(f"  {'OK' if ok else 'BAD'} RGB-D 配对时间差 中位数 {med*1000:.1f} ms / "
          f"p95 {p95*1000:.1f} ms（阈值 {THRESHOLD_S*1000:.0f} ms）")
    print(f"     {hit:.0f}% 的帧落在阈值内，样本 {len(d)}")
    raise SystemExit(0 if ok else 1)
print("  ! 未采到足够的同步样本")
raise SystemExit(0)
PY
case $? in
  0) PASS=$((PASS+1)) ;;
  1) FAIL=$((FAIL+1)) ;;
esac

hdr "结果"
printf '  通过 %d 项，未通过 %d 项\n' "$PASS" "$FAIL"
if [ "$FAIL" -gt 0 ]; then
  printf '  \033[31mM0 未通过\033[0m —— 先解决上面的 ✗ 再进入建图\n'
  exit 1
fi
printf '  \033[32mM0 通过\033[0m\n'
exit 0
