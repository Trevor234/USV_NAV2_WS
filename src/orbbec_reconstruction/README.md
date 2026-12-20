# orbbec_reconstruction

Orbbec Astra Pro Plus 的独立 RGB-D 三维重建包。

**与主项目无关**：本包不接入 Point-LIO / GPS / Nav2 / 飞控，可单独使用。
技术方案见仓库根目录 `ORBBEC_3D_RECONSTRUCTION_PLAN.md`。

---

## 四个启动入口

| 入口 | 用途 | 何时用 |
|---|---|---|
| `camera.launch.py` | 只起相机 | 硬件验收（M0） |
| `mapping.launch.py` | 实时建图（相机+同步+里程计+RTAB-Map+RViz） | 采集与建图 |
| `record.launch.py` | **只录数据，不跑 SLAM** | 正式采集 |
| `playback_mapping.launch.py` | 用 MCAP 离线复现 | 调参 |

```bash
# ① 相机验收（先跑这个，别跳过）
ros2 launch orbbec_reconstruction camera.launch.py
./scripts/check_camera.sh          # 另一个终端

# ② 只录数据（推荐：实时 SLAM 会抢 CPU，拖累采集质量）
ros2 launch orbbec_reconstruction record.launch.py session_name:=room_001

# ③ 实时建图（快速看效果/调试）
ros2 launch orbbec_reconstruction mapping.launch.py session_name:=room_001

# ④ 离线复现（同一份数据反复调参）
ros2 launch orbbec_reconstruction playback_mapping.launch.py \
  bag_path:=reconstruction_output/room_001/raw

# ⑤ 导出点云/网格
./scripts/export_rtabmap.sh reconstruction_output/room_001
python3 orbbec_reconstruction/open3d_fusion.py --session reconstruction_output/room_001
```

---

## 为什么这样拆

**录制与建图分开**（第 4 节）。实时 SLAM 占 CPU/GPU，会拖累采集质量；
而先录后用，同一份 MCAP 能用不同参数反复处理 —— 这是"可复现"的前提。
实时跑一遍就无法复现上一轮，也就无法判断某个参数改动到底有没有用。

**节点拆成 `rgbd_sync → rgbd_odometry → rtabmap`**（第 3 节）。
任何一个环节失效都应有独立诊断，不用单个"大而全"进程掩盖故障来源。
实际排障时，看是哪个节点没出数据，比看一个大进程的混合日志快得多。

**Open3D 用普通文件交换数据，不读 ROS 消息**（第 7 节）。
Jetson aarch64 上没有 Open3D 的现成 wheel，必须装独立 venv；
若让 venv 和 ROS 的系统 Python 互相妥协，会把 ROS 环境弄坏。

---

## 会话目录结构

```
reconstruction_output/<session>/
├── metadata.yaml      ← depth_scale / 内参 / 阈值快照（融合脚本必读）
├── session.db         ← RTAB-Map 数据库
├── raw/               ← MCAP 录制
├── trajectory.txt     ← 优化后轨迹（export_rtabmap.sh 产出）
├── frames/            ← NNNNNN.color.png / NNNNNN.depth.png
├── cloud.ply          ← 融合点云
└── mesh.ply / mesh.obj
```

`reconstruction_output/` 已在 `.gitignore` 里 —— 数据量大且每次不同。

---

## 依赖

```bash
sudo apt install ros-jazzy-rtabmap-ros ros-jazzy-image-transport-plugins \
  ros-jazzy-depth-image-proc ros-jazzy-pcl-ros

# 相机驱动（本仓库内，不修改其源码）
sudo bash src/OrbbecSDK_ROS2/orbbec_camera/scripts/install_udev_rules.sh
colcon build --symlink-install \
  --packages-select orbbec_camera_msgs orbbec_description orbbec_camera

colcon build --symlink-install --packages-select orbbec_reconstruction
```

**Open3D 单独装**（`python3-open3d` 在 apt 里没有 aarch64 候选）：

```bash
python3 -m venv ~/venvs/open3d
~/venvs/open3d/bin/pip install open3d pyyaml
~/venvs/open3d/bin/python orbbec_reconstruction/open3d_fusion.py --session <dir>
```

---

## ⚠️ 三个必须先核实的点

**① `depth_scale` 必须实测，而且查不到**

深度图是 `16UC1` 整数，`depth_scale` 是"一个整数单位代表多少米"。
抄错会让**整个模型缩放错误**而**看不出任何异常**（形状、颜色、纹理全正常，
只是尺寸差一个数量级）。

**⚠️ 不能用 `ros2 param get` 查** —— 驱动只暴露了开关 `enable_depth_scale`，
真正的值在 `ob_camera_node.cpp` 内部由 SDK 的 `getValueScale()` 取用，从未发布：

```bash
ros2 param get /camera/camera depth_scale   # → Parameter not set
```

**正确做法**（`scripts/measure_depth_scale.py`，用驱动自己的点云反推）：

```bash
# 相机以 enable_point_cloud:=true 启动
python3 src/orbbec_reconstruction/scripts/measure_depth_scale.py
```

原理：驱动用 `getValueScale()` 算点云 Z（米），除以深度图原始值就是权威 scale。
本机实测 `0.00100000`（8 组样本，散度 1.7%）。

> 不要用"深度图中位数落在合理距离"来推断 —— 那依赖"我知道房间多大"的
> 先验，相机对着走廊或贴墙就会失效，且只能排除差一个数量级的错。

`open3d_fusion.py` 在缺 `depth_scale` 时**会拒绝运行**——这是刻意的。

**② 深度话题名必须以实测为准**

开了 `depth_registration:=true` 后，某些驱动版本会改发
`/camera/depth_registered/image_raw`。方案第 5 节明确要求
"用 `ros2 topic list` 获取真实话题，不在代码中假定名称"。

```bash
ros2 topic list | grep -E "depth|color"
```

命名不同就传 `depth_topic:=...` 覆盖。

**③ 别经多级 Hub（与速率无关）**

Astra Pro Plus **本身就是 USB 2.0 设备**（Orbbec 官方规格：数据与供电均为
USB 2.0 Type-A），插 USB3 口也只会按 480M 协商 —— **换口不会提速**，
"插错口"不是问题。

要关注的是**供电**：本机实测经过两级 Hub，而深度相机对供电敏感，
供电不足表现为掉帧与设备重连。要改善就直连 Jetson 的 USB 口。
`check_camera.sh` 检查的是 **hub 层级**，不是速率。

---

## 参数在哪

| 文件 | 内容 |
|---|---|
| `config/reconstruction.yaml` | 跨节点约定：话题名、坐标系、校验阈值 |
| `config/camera_astra_pro_plus.yaml` | 相机参数（640×480@30、硬件对齐、关 IR/点云） |
| `config/rtabmap_rgbd.yaml` | RTAB-Map 基线（深度 0.4–4 m、体素 0.05、回环 0.11） |

**基线策略**（第 6 节）：先用默认视觉特征和图优化器拿到基线数据，
**首轮不要同时改多组参数** —— 否则无法归因。

---

## 验收

`scripts/check_camera.sh` 覆盖 M0：设备枚举 / **hub 层级** / 话题 / 编码 /
帧率 / TF / RGB-D 时间差。退出码非零即未通过。

> 检查的是 hub 层级而非 USB 速率 —— 本相机是 USB 2.0 设备，速率不是变量，
> 供电（hub 级数）才是。

后续阶段（闭环漂移、尺寸误差、模型完整率）按方案第 10、11 节的流程实测，
**不放在单元测试里** —— 那些需要真实硬件与场景。

```bash
colcon test --packages-select orbbec_reconstruction
```

单测只覆盖纯逻辑：配置文件可解析且**关键项没被改坏**
（对齐必须开、点云必须关、深度范围两处必须一致）、launch 可编译、
融合脚本的拒错路径、脚本可执行性。
