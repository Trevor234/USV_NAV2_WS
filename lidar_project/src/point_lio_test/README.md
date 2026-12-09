# point_lio_test — Point-LIO 独立测试包

单独评估 Point-LIO 的 LiDAR-惯性里程计效果，**不启动** GPS、RTK、navsat、
EKF、Nav2、MPC、点云滤波中的任何一个。

## 为什么单独测

评估 LIO 效果必须把它隔离出来。**EKF 一跑，漂移就被悄悄修正了**——
而被修掉的那个漂移，恰恰是要测的东西。所以这个包里没有定位融合。

```
unitree_lidar_ros2_node ──→ /unilidar/cloud + /unilidar/imu
                                   ↓
                          pointlio_mapping
                                   ├─→ /aft_mapped_to_init   (里程计)
                                   ├─→ /cloud_registered     (地图, camera_init 系)
                                   ├─→ /cloud_registered_body(本体系, 台架检查用)
                                   └─→ TF camera_init → base_link_test
```

## 使用

```bash
cd /home/jetson/lidar_project
source /opt/ros/jazzy/setup.bash
colcon build --packages-select point_lio_test --symlink-install
source install/setup.bash

# 终端 1：启动 L1 + Point-LIO + RViz
ros2 launch point_lio_test lio_test.launch.py

# 指定串口 / 关掉 RViz
ros2 launch point_lio_test lio_test.launch.py lidar_port:=/dev/ttyUSB0 rviz:=false
```

**终端 2：跑评估**（推荐，这是本包的主要价值）

```bash
python3 src/point_lio_test/scripts/evaluate_lio.py --duration 30
```

---

## 评估脚本

`scripts/evaluate_lio.py` 观测 30 秒后输出通过/不通过：

| 检查项 | 判据 |
|---|---|
| 里程计频率 | 5–30 Hz（Point-LIO 每帧发一次） |
| NaN/Inf | 任何一条即判发散 |
| **静止漂移** | 最大偏移 < 15 cm 通过，> 50 cm 失败 |
| 静止航向漂移 | < 5° |
| 注册点云 | 中位数 > 100 点 |
| `time` 字段 | 必须存在（去畸变依赖它） |

```bash
# 记录原始数据供对比
python3 src/point_lio_test/scripts/evaluate_lio.py --json /tmp/run1.json

# 船在运动时（跳过静止漂移判定）
python3 src/point_lio_test/scripts/evaluate_lio.py --expect-motion
```

**静止漂移是最有价值的指标**：滤波器健康时漂几厘米，坏掉时会走开。
脚本测的是"到最远点的距离"而非"首尾之差"——因为滤波器可能先走开再走回来，
首尾相减会漏掉这种情况。

---

## 手动检查

```bash
# 里程计存活
ros2 topic hz /aft_mapped_to_init
ros2 topic echo /aft_mapped_to_init --once

# 点云
ros2 topic hz /cloud_registered

# TF 链
ros2 run tf2_ros tf2_echo camera_init base_link_test
```

**RViz**（已配好 `rviz/lio_test.rviz`）：
- Fixed Frame = `camera_init`
- 显示 `/cloud_registered`（按 Z 轴着色）+ `/path` 轨迹
- **静止时墙面应当纹丝不动**——墙在漂，就是 LIO 在漂

---

## 保存地图

```yaml
# config/point_lio_test_l1.yaml
pcd_save:
  pcd_save_en: true      # 本测试包默认开启（生产配置是关的）
```

输出到 `PCD/scans.pcd`，**只在收到 SIGINT 时写入**：

> ⚠️ **停止时请用 Ctrl-C，不要用 `kill -9`**。
> `laserMapping.cpp` 只在优雅退出时 flush PCD，强杀会静默丢弃整张地图。
> 运行时用 `ros2 param set` 打开 `pcd_save_en` 也不会触发写入。

---

## 与生产配置的关系

`config/point_lio_test_l1.yaml` 是 `point_lio_ros2/config/unilidar_l1.yaml`
的**副本**，刻意分开：调台架参数不会污染实船参数，反之亦然。

**只有两处不同**（其余必须保持同步）：

| 项 | 生产 | 本测试包 | 原因 |
|---|---|---|---|
| `odom_child_frame_id` | `base_link_lio` | `base_link_test` | 实船 EKF 占用 `base_link`；测试包无 EKF，用自己的帧名可**与实船栈同时运行**而不冲突 |
| `pcd_save_en` | `false` | `true` | 测试要看地图；生产要避免长跑时内存无界增长 |

**硬件相关参数**（改错了 ESKF 会崩，见 CLAUDE.md）：

```yaml
satu_acc: 30.0     # IMU 饱和值，必须匹配物理 IMU
satu_gyro: 35.0
acc_norm: 9.81     # IMU 以 m/s² 为单位时用 9.81，以 g 为单位时用 1.0
```

---

## 依赖

- `unitree_lidar_ros2`（L1 驱动）
- `point_lio`（Point-LIO 本体）
- 硬件：Unitree L1 接 USB，`/dev/ttyUSB0` 可读写（用户需在 `dialout` 组）

驱动**没有波特率参数**——SDK 内部固定，无需也无法配置。

---

## 本包不做什么

- **不做定位融合**——那正是要隔离掉的变量
- **不做障碍物过滤**——`usv_cloud_filter` 属于实船链，会改变点云
- **不测避障/规划**——那是 Nav2 的事
