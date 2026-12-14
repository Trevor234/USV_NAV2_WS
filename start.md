# 实船测试启动与关闭说明

项目目录：`/home/jetson/lidar_project`。

统一入口为 `./start_real_boat.sh`，自动加载 ROS 环境。默认使用 RViz 选点、实船定位、Nav2 滚动避障和 MPPI 速度控制。原动力学 MPC 仅在显式选择 `--controller mpc` 时启用。台架入口及其参数保持独立。

**首次测试请先断开推进器供电。** 核对飞控的 GUIDED 速度接口、转向符号和电压采样。当前 MPPI 飞控桥沿用 7S 电池阈值，低压 25.2 V，临界 24.5 V。电池规格不符时需先调整配置。不要仅凭软件就绪状态下水。

## 1. 接线与启动前准备

| 设备 | 当前默认接法与要求 |
| --- | --- |
| 飞控 | Jetson UART1，`/dev/ttyTHS1`，波特率 **921600** |
| 雷达 | Unitree L1，设备名 `/dev/unilidar-l1`；提前供电并确认旋转 |
| RTK | 双天线 RTK 接飞控，由 MAVROS 的 **GPS1** 输出定位和有效航向 |
| 差分 | 由已有基站/地面站提供；使用 Jetson NTRIP 时额外加 `--ntrip` |

如果 RTK 直接接 Jetson，或航向只从 GPS2 输出，需要先调整数据源，不能直接套用当前入口。
USB 直连的维特 RTK982 可按下方步骤独立调试。
启动时保持飞控未解锁、雷达固定；需要显示 RViz 时，在 Jetson 图形桌面的终端执行。

RTK 天线安装偏移当前默认是 `[0, 0, 0]`，不是已标定值。实船使用前，应按实测值传入
`--gps-offset X Y Z`：相对 `base_link`（船中心 XY、L1 IMU 安装高度），单位米，X 前、Y 左、Z 上。
双天线安装方向修正使用 `--heading-offset-deg`。启动参数不回写 YAML，每次启动需带上相同值。

### RTK982 通过 USB 接 Jetson

在项目根目录打开三个终端，依次执行：

```bash
./rtk982.sh receiver   # 终端 1，读取 UM982，115200 波特率
./rtk982.sh ntrip      # 终端 2，首次运行时按服务商资料填写连接信息
./rtk982.sh status     # 终端 3，每秒查看定位、定向和差分回写状态
```

接收机使用本次验证过的 USB 物理口（`by-path` 中的 `2.3`）。启动时查询型号，并在当前会话开启 GGA、GST 和 UNIHEADINGA 输出。
当前 Jetson 为 `6.8.12-1021-tegra` 单独安装了 `ch341` 模块。升级内核后，若 USB 转换器消失，先用 `modinfo ch341` 检查新内核的驱动。

账号保存在本机 `~/.config/usv-rtk982/ntrip.yaml`，权限为 `0600`。更换账号或挂载点时先停止差分客户端，运行 `./rtk982.sh configure` 后重启它。
查看 `/rtk982/fix` 可读经纬度；`/rtk982/status` 中 `gga_quality` 为 0 表示无定位，1 为单点，5 为 RTK 浮点，4 为 RTK 固定。
`rtcm_bytes_written` 持续增加表示 Jetson 正在向接收机写入差分帧。`baseline_heading_deg` 仅在双天线获得有效整数解时给出，是接收机基线航向。天线应在室外开阔处测试。
三个终端各按 `Ctrl+C` 停止。实船一键控制入口目前仍检查飞控 GPS1。

## 2. 首次构建与设备检查

首次部署或修改代码后构建；日常启动不需要重复构建：

```bash
cd /home/jetson/lidar_project
./build_real_boat.sh
```

检查安装包、设备权限和串口占用：

```bash
./start_real_boat.sh check
```

只预览启动命令，不连接硬件：

```bash
./start_real_boat.sh --dry-run
```

## 3. 一键启动

```bash
cd /home/jetson/lidar_project
./start_real_boat.sh
```

脚本启动 MAVROS、雷达、Point-LIO、RTK 适配、融合定位、Nav2、MPPI 和 RViz，
固定使用 `ROS_DOMAIN_ID=0`。启动器在以下条件满足后启动飞控桥。

- 飞控已连接且未解锁。
- RTK 固定解（`fix_type=6`），并有有效双天线航向。
- 点云、IMU、Point-LIO、GPS 里程计及融合里程计持续更新。
- 坐标变换、代价地图和规划器就绪，雷达初始化至少 20 秒。
- MPPI 控制器、速度平滑器和碰撞监测均已激活，增稳扫描持续到达，规划路径与速度话题连接正确。

启动器再核对飞控桥状态和 MAVROS 速度订阅。显示 **`READY`** 表示输入和软件链路就绪，程序会继续在后台运行。
默认最长等待 180 秒；缺少输入会列出原因，超时则关闭本次启动的进程。
启动检查期间按 Ctrl+C 可以取消；显示 READY 后关闭终端不会停止后台程序。

**脚本不会自动解锁或切换飞控模式。** 先检查位置、姿态、障碍物和规划路径，
确认允许执行任务后，由操作员负责飞控模式和解锁。MPPI 使用 GUIDED 速度接口。
READY 不代表安装标定或实船避障效果已经验证。

### Point-LIO 跟踪质量保护

实船入口默认开启保护，参数在 `src/point_lio_ros2/config/tracking_guard.yaml`。
启动检查、规划器和两种控制器都要求 `/point_lio/tracking_status` 持续报告
有效 `TRACKING`；EKF 仍在发布里程计，也不能绕过该检查。

| 状态 | 行为 |
| --- | --- |
| `INITIALIZING` | 等待配准质量连续合格，禁止规划执行；启动预热仍为至少 20 秒 |
| `TRACKING` | 允许发布有效 LIO 位姿、点云和地图更新，允许规划与跟踪 |
| `DEGRADED` | 立即暂停有效输出和地图更新；清空局部执行路径，保留任务进度；连续 3 帧合格后重新规划 |
| `LOST` | 锁定失效，停止 LIO 状态传播和地图更新，持续报告心跳，规划与跟踪不自动恢复 |
| 状态缺失或超时 | 暂停规划和跟踪，定位恢复后仍需新的规划路径 |

当前阈值：每帧至少 20 个平面匹配点、匹配比例至少 0.20、法向信息矩阵最小/最大
特征值比至少 0.01；持续不可靠 1 秒或输入/有效处理超时 1 秒进入 `LOST`。
初始化建立种子地图不属于正常跟踪地图更新。跟踪失效时，MPPI 取消 FollowPath 并请求零速度。旧 MPC 则释放 RC 覆盖。操作员仍需接管并验证船体已停稳。

查看状态：

```bash
./start_real_boat.sh ros2 topic echo /point_lio/tracking_status --once
```

`LOST` 后应先接管并停止航行，再重新初始化整套定位/导航会话并确认任务、坐标。
单独重启 Point-LIO 会重建局部原点，已有任务和控制器仍引用原来的坐标系。
该保护识别配准退化与断流，不能保证发现所有缓慢漂移，也不提供重定位。
旧台架入口保持原来的实验设置。

离线验证已录制数据中的输出抑制（只启动隔离域 212 的算法和回放进程）：

```bash
source ./real_boat_env.sh
python3 experiments/validate_point_lio_guard.py \
  --bag /path/to/sensor_bag --output /tmp/lio_guard_check --duration 12
```

输出目录需为新目录；查看 `verification.json`。此检查要求片段先能正常跟踪，再验证
输入结束后的失效锁定及地图冻结，不代表定位精度或实船停止性能通过验收。

## 4. 在 RViz 中选择目标

1. 等待点云、船体位置和 2D 代价地图出现；固定坐标系为 `camera_init`。
2. 点击顶部 **2D Goal Pose**，在空闲位置按住鼠标，拖出目标朝向后松开。
3. 绿色 `/path/reference` 显示 Nav2 的局部避障路径，紫色 `/mppi/optimal_trajectory` 显示 MPPI 预测轨迹。旧 MPC 的预测轨迹为蓝色。

MPPI 根据整段局部路径、融合里程计和局部代价地图滚动优化速度和转艏角速度。未解锁时也可查看预测轨迹，飞控桥保持零速度输出。

```text
雷达 + Point-LIO + RTK → 融合位姿 /odometry/filtered 和实时代价地图
RViz 目标 / 飞控任务 / JSON → Nav2 → /plan → 路径校验 → /path/reference
→ /usv/rolling/follow_path (FollowPath) → MPPI → /usv/rolling/nav
→ 速度平滑 → /usv/rolling/smoothed → 碰撞监测 → /usv/rolling/checked
→ 定位与任务状态检查 → /usv/rolling/velocity → 飞控桥
→ /mavros/setpoint_velocity/cmd_vel → MAVROS → 飞控
```

如需读取地面站已写入飞控的任务航点，启动时改用：

```bash
./start_real_boat.sh start --goal-source mission
```

该选项只读取任务作为导航输入，不把避障路径重新上传到飞控任务表。
使用飞控任务时，避免同时在 RViz 提交另一条目标。

### 完整任务与滚动避障

- 启动后读取全部有效导航航点（默认跳过 ArduPilot 的第 0 项 Home），
  最多 200 点；接收时每点距船上限 5 km，同一 UTM 分区。远处目标不受雷达范围限制。
- RViz 橙线 `/mission/route` 显示任务起点及全部航点的顺序连线，**不是已验证可通行的路径**。
  当前没有全域岸线地图，远处可能存在岸线、障碍物或死胡同。
- Nav2 每约 1 秒针对船周围 25 m 内的任务前缀规划；遇到更远目标，沿任务连线
  生成临时局部目标，并随船前进滚动更新。局部目标会限制在最新全局地图边界内，
  留 2 m 边界余量。全局地图仍为 100×100 m，不为远处航点无限扩图。
- 每次重规划将整段绿色 `/path/reference`（`nav_msgs/msg/Path`，坐标系 `camera_init`）交给 MPPI。临时局部目标不计作任务航点完成。仅旧 MPC 另读取 `/path/reference_profile` 的逐点速度剖面。
  25 m 是局部目标距离上限，不代表雷达保证观测到该范围内所有水面或障碍物。
- 临时规划失败会清空执行路径、保留任务并重试；定位或地图过期也会清空执行路径。
  控制器会停止跟踪旧路径，实际停车情况需结合船速和飞控状态确认。

### 运行中修改任务

在地面站**写入飞控**后生效，仅在地面站编辑但未上传不会触发更新。
MAVROS 任务列表有更新即处理，并每 2 秒主动拉取一次；检测延迟还取决于串口传输、
任务下载和规划耗时，不能保证严格 2 秒以内。

| 操作 | 处理方式 |
| --- | --- |
| 在原任务末尾追加点，原有点完全不变 | 保留已完成进度，只继续未完成部分；完成后追加也可继续 |
| 修改、删除、插入或重排原航点 | 作为新任务，从更新后列表的首个导航点开始，先清除旧路径再规划 |
| 清空飞控任务 | 清空 ROS 任务及执行路径 |
| 重复收到相同列表（包括完全相同的重新上传），或飞控 current_seq 改变 | 不重置任务，不让船返回旧航点 |

`WaypointList` 不含任务 ID，完全相同的重新上传无法与周期重复读取可靠区分。
当前只根据列表变化管理任务，不提供强制从头执行的话题接口。
任务完成后重复收到相同列表不会再次执行；取消后相同任务及其末尾追加保持取消，
防止轮询自动恢复已取消的航行。换成不同的新任务列表仍可正常接收。
查看 `/usv/goal_status` 的 `next_waypoint`（从 0 开始）、`total`、`local_horizon`，
以及 `/gps/status` 的 `mission_update` 可确认任务和规划状态。

`/mavros/mission/waypoints` 每条消息包含 `current_seq` 和有序的 `waypoints[]`。
当前实现跳过 Home 和非导航指令，按顺序比较全部有效导航点的位置及朝向；
`current_seq` 表示飞控的当前任务项索引，不作为新任务标识。
例如 `[A,B,C] → [A,B,C,D]` 是追加，`[A,B,C] → [A,E,F]` 是替换；
两者首点都相同，只比较首点无法区分。完全相同的列表保持进度。
此比较针对导航路线，不包含 `DO_CHANGE_SPEED` 等非导航指令的执行语义。

### 障碍物膨胀范围

当前实船全局、局部 costmap 的 `inflation_radius` 都为 **2.0 m**，
`cost_scaling_factor` 都为 **3.0**，作为当前约 1 m/s 参考速度下的初始调试值。
这是障碍栅格周围代价衰减区域的半径，不是整个 2 m 区域都不可通行。
衰减系数越大，代价随距离衰减越快。
最终碰撞判断还涉及船体 footprint、姿态、地图分辨率和障碍物本身的大小，
因此不能把 2 m 当作保证的船体最小避障距离。滚动规划范围仍为 25 m。

### 当前自船屏蔽

实船 `cloud_filter_params_real.yaml` 使用 `rectangle` 模式。点云先经 TF
转换到 `base_link`，再删除以下矩形范围内的点（单位 m，包含边界）：

```text
x ∈ [-0.605, 0.605]
y ∈ [-0.31, 0.31]
```

船体尺寸为已确认的 1.21×0.62 m，全局/局部 costmap footprint 使用同一轮廓。
屏蔽只判断 XY，没有独立 Z 范围；原始扫描仍保留 `base_link` 下 Z 为 -0.10～4.00 m 的点。
水线尚未测量，这个高度带不能解释为“水面以上”的高度。

### 实船安装外参（2026-11-16 更新）

实船启动直接读取 `src/my_mapping_launcher/config/sensor_mounting_real.yaml`，
不依赖 `water_detect`。以船底中心为测量基准，X 前、Y 左、Z 上：

| 设备 | 位置 X / Y / Z（m） | 安装方向 |
| --- | --- | --- |
| L1 点云原点 | 0 / -0.10 / 0.86 | X 朝船头左侧 45°，Z 朝上 |
| 相机安装参考点 | 0.13 / 0 / 0.68 | 与船体三轴平行，镜头朝船头 |

当前按测量点对应雷达点云原点、相机 `camera_link` 使用，是人工安装初值；
精确图像投影仍需验证相机测量点与光学中心的差别。
L1 内部 LiDAR–IMU 厂家外参保持 `[0.007698, 0.014655, -0.00667] m`、零旋转。

导航 `base_link` 的 XY 在船中心，X 朝船头，Y 朝左，Z 朝上；Z 原点取 L1 IMU
安装高度（按上述值为船底以上 **0.86667 m**），以保持二维 EKF 的高度基准。
`boat_bottom` TF 记录船底位置，`camera_link` TF 记录相机安装位置。
86 cm 是雷达到船底的距离，不是到水面的距离。

Point-LIO 内部仍解算 IMU 位姿；输出中继会同时换算船中心位置、船头姿态及船体速度，
包括转动产生的杆臂速度。RTK 航向按船头解释，合成的航向消息也明确标记为 `base_link`，
供定位模块直接使用；原始 IMU 消息保持传感器坐标。
`--heading-offset-deg` 只修正 RTK 天线基线到船头的安装偏角，**不要再人为加减雷达的 45°**。
`--gps-offset` 必须按上述新 `base_link` 重测/换算，不能直接沿用旧 IMU 原点坐标。

旧台架入口显式保留旧安装坐标和实验轮廓，不用于验证这次实船安装。

## 5. 常用启动选项

```bash
# 无图形界面运行
./start_real_boat.sh start --headless

# 使用已有 NTRIP 配置，并延长等待时间
./start_real_boat.sh start --ntrip --startup-timeout 300

# 显式指定飞控串口和波特率
./start_real_boat.sh start --fcu-port /dev/ttyTHS1 --baud 921600

# 重新初始化；有外参或其他自定义选项时，也要一并传入
./start_real_boat.sh restart
```

修改雷达设备路径用 `--lidar-port`。重复执行普通启动命令只显示当前状态，不会重复启动节点。

### 统一控制入口与任务来源

使用本目录的 `start_real_boat.sh`。默认控制器为 MPPI，`--goal-source rviz`、`--goal-source mission` 和 `--goal-source json` 共用同一套规划、控制与飞控输出。可用 `--controller mpc` 切回独立 MPC 和 RC 覆盖。两种控制器互斥，启动失败不会自动切换。旧的底层启动文件仅用于单独调试。

扩展基于 [USV_NAV2_WS 的 af7d0bf](https://github.com/Trevor234/USV_NAV2_WS/tree/af7d0bfa32c32afb3ed18de97ce5cf4e552cbde2)。`./build_real_boat.sh` 默认包含全部实船依赖，兼容原 `--addons` 参数。仅重编扩展的 7 个包可用 `./build_real_boat.sh --addons-only`。它们位于 `mppi_ws/`，通过 `COLCON_IGNORE` 避免和本地同名包冲突。不要在实船终端叠加整个扩展工作空间，也不要同时启动同事的独立实船入口。

MPC 和 MPPI 均要求 Point-LIO 心跳有效。心跳超时或降级后，恢复时会丢弃旧路径，等待 Nav2 生成新路径。自定义发布器应在 `/path/reference` 填写规划时的 ROS 时间戳。旧 MPC 还需给速度剖面填入相同时间戳。`LOST` 仍需重新启动定位。

以下命令只预览构建和启动参数。每次选一种组合，按第 1 节核对设备、天线位置和航向后，去掉 `--dry-run` 才会启动。

```bash
./start_real_boat.sh --goal-source mission --record light --dry-run
./start_real_boat.sh --goal-source json --record full --dry-run
./start_real_boat.sh --controller mpc --goal-source mission --dry-run
```

#### JSON 任务和遥测

`--goal-source json` 使用同事的 WebSocket 服务，默认监听 `ws://127.0.0.1:8765/ws/mission`。此模式关闭飞控任务下载，规划器忽略 RViz 点击。任务只在 Jetson 上执行，飞控任务表不变。

```bash
# 在另一个终端观察状态和遥测
python3 mppi_ws/scripts/gcs_ws_mission.py --watch

# 使用现场确认过的 WGS84 航点文件，建议先设 auto_start 为 false
python3 mppi_ws/scripts/gcs_ws_mission.py --mission-file ~/mission.json
python3 mppi_ws/scripts/gcs_ws_mission.py --command start
python3 mppi_ws/scripts/gcs_ws_mission.py --command pause
# 等状态变成 PAUSED 后再恢复
python3 mppi_ws/scripts/gcs_ws_mission.py --command resume
python3 mppi_ws/scripts/gcs_ws_mission.py --command abort
```

- 5G 远程接入优先用 VPN 或 SSH 隧道。要直接监听内网地址，在启动端和客户端分别用 `read -rs USV_MISSION_WS_TOKEN` 和 `export USV_MISSION_WS_TOKEN` 设置相同令牌。启动加 `--ws-bind <本机内网IPv4> --ws-port 8765`，客户端加 `--url ws://<该地址>:8765/ws/mission`。原生 `ws://` 没有加密，不要直接暴露到公网。
- 当前 JSON 任务重复发送同一 `mission_id` 和 `seq` 不会重新执行。修改任一标识后提交完整列表会替换任务。若只要追加剩余行程，应发送未完成点和新增点。飞控列表的前缀追加规则仅适用于 `mission` 模式。
- JSON 默认围栏半径 200 m，以本次 `camera_init` 原点为中心。经纬度按本船 UTM 和 TF 转换，跨区或跨半球的航段会拒绝。任务分段执行，橙线显示当前提交给规划器的航段，绿线显示实际局部路径。原始任务预览见 `/usv/mission/waypoints_local`，坐标是网关的局部 ENU。
- `/usv/mission/status` 给出执行进度，`/usv/telemetry` 提供遥测。ACK 表示请求已受理，执行结果以状态为准。网关状态中断超过 2 秒会清空路径，单个 WebSocket 客户端断线不会自动取消任务。软件 `estop` 不替代物理急停。
- 有效速度下限 0.20 m/s，上限随控制器选择，MPC 为 1.0 m/s，MPPI 为 0.8 m/s。超限请求会收到修正提示。`cautious` 档额外限速 0.6 m/s，仍用本地规划器。绕行半径至少 7 m。`heading_hold` 要求原地旋转，当前入口会明确拒绝。返航到 Home 需要飞控发布有效 Home。
- 消息字段见[任务协议](mppi_ws/docs/mission_json_protocol.md)和[地面站接口](mppi_ws/docs/gcs_integration_api.md)。其中独立系统的默认值以本节覆盖为准。

#### 默认 MPPI 控制器

MPPI 复用本地雷达驱动、外参、双代价地图和 25 m 滚动规划。仅在此模式下用前进型 Dubins 搜索，MPPI 跟踪 `/path/reference`，经速度平滑和碰撞监测后送至 `/mavros/setpoint_velocity/cmd_vel`。MAVROS 使用 `BODY_NED`，不启动 MPC 的 RC 覆盖输出。RViz 紫线为 `/mppi/optimal_trajectory`。新增的水面过滤器用 `/gps/heading_imu` 补偿横滚和俯仰，为碰撞监测提供 `/perception/scan`。

**先断开推进器供电做台架验证。** MPPI 的速度和角速度上限为 0.8 m/s 和 0.45 rad/s。扩展飞控桥和 JSON 电量遥测沿用同事的 7S 假设，低压 25.2 V，临界 24.5 V，满电参考 29.0 V。原 MPC 安全配置仍为 10.5/10.0 V。请核实实际电池、电压采样、GUIDED 速度指令和转向符号，未确认前不要据此下水。两种模式均由操作员切换模式和解锁。

#### 录制和停止

`--record light` 保留任务、遥测、定位、过滤后扫描和控制状态，包括 MPPI 预测轨迹或旧 MPC 速度剖面，排除 L1 原始点云、配准点云和主要代价地图栅格。`--record full` 加入这些数据，`--record all` 录制可发现的话题并应用通用排除规则。不传参数默认不录制。

录包保存在 `data/real_boat_bags/`，按 1024 MiB 或 600 秒分卷。启动时可用空间不足 2 GiB 会跳过录制。用 `./start_real_boat.sh status` 及会话内的 `recorder.log` 核对录制状态。

用 `./start_real_boat.sh stop` 正常停止会话。启动器会先请求本次录包节点写完缓存，再结束录包进程。检查 `recorder.log` 中的 `Recording stopped` 和 `messages lost`，再用 `./start_real_boat.sh ros2 bag info <录包目录>` 核对话题和消息数。文件可读并不能证明传输期间没有丢帧。

## 6. 状态、日志与取消目标

```bash
./start_real_boat.sh status
./start_real_boat.sh logs
./start_real_boat.sh ros2 topic echo /gps/status --once
./start_real_boat.sh ros2 topic echo /usv/fcu_bridge/status --once
./start_real_boat.sh ros2 topic echo /usv/goal_status --once
# 有正在跟踪的路径时查看求解状态和最终的飞控速度指令
./start_real_boat.sh ros2 topic echo /mppi/status --once
./start_real_boat.sh ros2 topic echo /mavros/setpoint_velocity/cmd_vel --once
# 使用 --controller mpc 时查看 /mpc/status

# 取消当前导航目标，保留传感器与导航程序
./start_real_boat.sh ros2 topic pub --once /cancel_navigation std_msgs/msg/Empty '{}'
```

启动日志位于 `.usv_logs/real_boat/<启动时间>/`。
运行中输入异常会显示 `DEGRADED`。现有安全监控策略是 `report`，不会因这个状态自动
切换飞控模式；需要操作员监控并接管。

## 7. 停止与彻底清理

水上结束测试时，**先通过遥控器切 HOLD／解除解锁，再停止软件**。
停止进程或释放 RC 覆盖不等于飞控急停。

只停止本次一键启动的程序：

```bash
./start_real_boat.sh stop
```

清理当前用户的全部 ROS/项目进程、手动启动的节点、RViz，以及所有终端：

```bash
./stop_all.sh
```

**此命令也会关闭当前终端和其他终端中的任务，包括 Codex、编辑器、SSH shell、
tmux/screen 会话，请先保存工作。** 清理任务独立运行，终端关闭后仍会继续。

其他清理方式：

```bash
./stop_all.sh --dry-run         # 只预览，不结束进程
./stop_all.sh --keep-terminals  # 清理 ROS/项目进程，保留终端
```

脚本会先尝试正常退出，超时后强制结束，并停止会自动重启节点的对应用户服务。
清理范围包括本机其他 ROS 工作空间，以及当前的 `usv-rosbridge.service` 和
`c1-app-slam.service`；不会修改它们的开机启动设置。

重新打开终端后复查：

```bash
cd /home/jetson/lidar_project
./stop_all.sh --status
./stop_all.sh --check --keep-terminals
```

最终报告在 `.usv_logs/stop_all/latest.json`：`CLEAN` 表示本轮检查通过，
`FAILED` 表示仍有残留或发生错误。复查命令返回 0 表示没有检测到残留 ROS/项目进程
或可见的指定串口占用。清理期间不要重新启动 ROS 任务。

更多细节：[实船启动说明](experiments/REAL_BOAT_ONE_CLICK.md)、
[清理范围、限制与服务恢复](experiments/STOP_ALL.md)。

## 8. 未接 RTK：固定原点预览点云和路径

雷达固定放置、只想在 costmap 上选目标观察路径时，可以使用独立台架模式：

```bash
cd /home/jetson/lidar_project
./bench_navigation.sh start-fixed
./view_hardware.sh
```

该模式使用真实雷达、固定原点的虚拟位姿和虚拟 GNSS，不启动 Point-LIO 或 MAVROS，
运行于 `ROS_DOMAIN_ID=194`。RViz 使用 `camera_init` 坐标系，通过 **2D Goal Pose**
选目标；绿色路径 `/path/reference` 发送给 MPC，蓝色显示预测轨迹，测试控制输出为
`/bench/control/rc_override`，不会送到飞控。船体图标始终停在原点，不模拟航行。

沿用实验自船屏蔽、1 m 膨胀和雷达原点以下至上方 5 cm 的高度筛选；高于此范围的
原始点云不会形成 costmap 障碍。可勾选 `L1 raw scan` 对照原始点云。
雷达移动后，这个固定坐标预览不能代表真实世界地图。

```bash
./bench_ros2.sh topic echo /bench/input_status --once
./bench_ros2.sh topic echo /mpc/status --once
./bench_ros2.sh topic echo /path/reference --once
./bench_navigation.sh stop
```

此模式不验证真实定位、飞控执行或实船避障能力，实船 YAML 参数保持独立。

## 9. 水体反射实验实船采集

```bash
cd /home/jetson/lidar_project
./start_water_collect.sh
```

该入口使用 `~/water_detect` 工作空间和 ROS 域 195。连接相机、L1 后，先显示实时
RGB 与点云；关键输入检查通过后按回车开始录制，Ctrl+C 结束并保存。
数据位于 `~/water_detect/data/bags/<时间>_<label>/bag/`，不需要 RTK 或 Point-LIO。
详细选项见 [水体反射实船采集说明](../water_detect/COLLECT_ON_WATER.md)。
岸线算法、实验报告和组会材料统一从 [岸线识别技术文档](../water_detect/docs/README.md) 查阅。
