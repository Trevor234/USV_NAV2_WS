# Milestone 5 · Jetson Orin Nano 台架测试指南

本文档用于指导在 **Jetson Orin Nano Super（`10.0.0.185`）** 上对 USV Nav2 全栈、MicoAir743 飞控链路、安全桥接以及新增的 **5G WebSocket JSON 多模式任务功能** 进行系统化台架验证。

> 上位机 JSON 字段与客户端示例见 [gcs_integration_api.md](gcs_integration_api.md)；Orin 系统安装、30 分钟热稳态压测与回滚运维见 [orin_deployment.md](orin_deployment.md)。

---

## 1. 台架安全前提与红线（开始前必签）

- [ ] **物理隔离推进器**：已拆除螺旋桨或物理断开电调/推进器主电源；飞控处于 **未武装（DISARMED）** 状态。
- [ ] **人工接管就绪**：遥控器已开机对频，操作员随时可切回 `HOLD` / `MANUAL` 并触发物理急停。
- [ ] **工作空间边界**：严禁访问或修改板端既有的 `/home/trevor/usv_mpc_ws_scheme_a`。所有操作限定在 `/home/trevor/usv_nav2_ws` 与 `/home/trevor/usv_nav2_current`。
- [ ] **凭据隔离**：`USV_MISSION_WS_TOKEN`、NTRIP 账号等私密信息只保存在板端 `/etc/default/usv-nav2`（权限 `640`）或当前 shell 环境变量中，**严禁写入 Git 仓库任何文件**。
- [ ] **安全契约红线**：实船始终满足 `auto_arm=false`、`auto_mode_switch=false`、`failsafe_mode="report"`、`plugin_denylist=["sys_time"]`、推进器与 RC 覆写 PWM 统一契约 `1000–2000 µs`（中位 `1500 µs`）；所有返航（`rtl_home`/`rtl_point`/`backtrack_rtl`）均在 ROS 侧由 Nav2 规划，**不切换飞控 RTL 模式**。

---

## 2. 板端硬件、环境与网络预检

登录 Orin（`ssh trevor@10.0.0.185`），确认发布版本、预检报告、串口权限与 5G 端口。

### 2.1 版本与预检

```bash
readlink -f /home/trevor/usv_nav2_current
git -C /home/trevor/usv_nav2_ws rev-parse --short=12 HEAD
cd /home/trevor/usv_nav2_current
mkdir -p ~/usv_nav2_ws/log/m5_bench
scripts/orin_preflight.sh | tee ~/usv_nav2_ws/log/m5_bench/preflight.txt
```

**通过判据**：
- [ ] 架构为 `aarch64`，Ubuntu `24.04`，CUDA `13.2`，无 Gazebo / VRX / `nav2_bringup` 仿真包；
- [ ] `trevor` 已在 `dialout` 组，`/dev/usv-fcu` 存在且当前会话 `read=yes write=yes`；
- [ ] GeographicLib EGM96-5 数据存在（`/usr/share/GeographicLib/geoids/egm96-5.pgm` 或 `/usr/local/share/...`）。

### 2.2 飞控 MAVLink 流速与 7S 电池电流板核对（Mission Planner / QGC）

确认连接 Orin 串口的对应 MAVLink 实例已配置：
- [ ] `SRx_POSITION`（或新固件 `MAVn_POSITION`）≥ `10` Hz；
- [ ] `SRx_EXTRA1`（`MAVn_EXTRA1`）≥ `20` Hz；
- [ ] `SRx_EXTRA2`（`MAVn_EXTRA2`，VFR_HUD）≥ `10` Hz；
- [ ] 串口波特率与 [mavros_orin.yaml](../src/usv_nav2_bringup/config/mavros_orin.yaml) 一致（`921600`）；
- [ ] **7S 电池与飞控电流板监测**（已取消独立外置 WeAct 电流计）：确认飞控 `BATT_MONITOR=4`（Analog Voltage and Current）且电压/电流板支持 7S 满电 `~29.0 V`（亏电 `~24.8 V`），使用万用表与电流钳表核准 `BATT_VOLT_MULT` / `BATT_AMP_PERVLT`；核对安全阈值为低电告警 `25.2 V`（3.60 V/节）、临界低电 `24.5 V`（3.50 V/节）。

### 2.3 配置 WebSocket 鉴权令牌与 5G 端口核验

在板端外置环境文件 `/etc/default/usv-nav2` 写入部署令牌与域 ID（**请替换为现场随机令牌**）：

```bash
sudo tee /etc/default/usv-nav2 >/dev/null <<'EOF'
ROS_DOMAIN_ID=0
USV_MISSION_WS_TOKEN=replace_with_site_secret_token
EOF
sudo chown root:trevor /etc/default/usv-nav2
sudo chmod 0640 /etc/default/usv-nav2
```

检查板端 IP 与防火墙（如启用 `ufw` 需放行 5G 网卡的 `8765/tcp`）：

```bash
ip -br addr
ss -tlnp | grep 8765 || true
```

---

## 3. 启动全栈与基础遥测检查

> 台架调试推荐先停止后台 `systemd` 服务，在前台终端观察完整日志；全部验收通过后再切回 `usv-nav2.service` 常驻。

### 3.1 前台启动（终端 A）

```bash
sudo systemctl stop usv-nav2.service 2>/dev/null || true
cd /home/trevor/usv_nav2_current
set -a && source /etc/default/usv-nav2 && set +a
source /opt/ros/jazzy/setup.bash
source ./install/local_setup.bash

ros2 launch usv_nav2_bringup real_orin.launch.py \
  mppi_backend:=cuda \
  output_mode:=mavros_guided_vel \
  mission_source:=both \
  enable_ws_gateway:=true \
  ws_bind_address:=0.0.0.0 \
  ws_port:=8765 \
  enable_telemetry:=true \
  telemetry_rate_hz:=5.0
```

> 说明：
> - `real_orin.launch.py` 默认已启用实船 Unitree L1 雷达（`enable_lidar:=true`、`lidar_source:=unitree_l1`，默认串口 `/dev/ttyUSB0`；若已配 udev 规则请追加 `lidar_port:=/dev/usv-lidar`）。
> - 若当前台架未接实体雷达，请追加 `enable_lidar:=false` 启动。
> - 如需测试 `MANUAL` + RC 覆写链路（`1000–2000 µs`），将启动参数改为 `output_mode:=mavros_rc_thrust thrust_input_mode:=inverse_dynamics`（或 `mppi_thrust`）。

### 3.2 只读遥测核对（终端 B）

```bash
cd /home/trevor/usv_nav2_current
set -a && source /etc/default/usv-nav2 && set +a
source /opt/ros/jazzy/setup.bash
source ./install/local_setup.bash

ros2 param get /mavros plugin_denylist
ros2 topic echo --once /mavros/state
ros2 topic echo --once /mavros/global_position/gp_origin
ros2 topic echo --once /mavros/home_position/home
ros2 topic hz /mavros/local_position/odom
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo map base_link
ros2 topic info -v /cmd_vel
ros2 topic echo --once /usv/fcu_bridge/status
ros2 topic echo --once /usv/mission_adapter/status
ros2 topic echo --once /usv/telemetry
```

**通过判据**：
- [ ] `plugin_denylist` 返回 `['sys_time']`，MAVROS 持续稳定在线，无 `SYSTEM_TIME` 崩溃，且未开启原有 MAVROS UDP `gcs_url` 转发端口；
- [ ] 终端 A 日志出现 `FollowPath uses cuda MPPI`、`Managed nodes are active`、`5G WebSocket mission gateway listening on 0.0.0.0:8765/ws/mission`；
- [ ] `/mavros/state` 中 `connected: true`；`/odom` 频率 ≥ 10 Hz 且 `header.frame_id == "odom"`、`child_frame_id == "base_link"`；
- [ ] `tf2_echo map base_link` 有持续有效变换；搬动船体向前/向左转动时，确认 `base_link` 满足 FLU（x 前、y 左、z 上）；
- [ ] `/cmd_vel` 消息类型为 `geometry_msgs/msg/TwistStamped`；
- [ ] `/usv/mission_adapter/status` 显示 `"home_available": true`（若为 `false`，先在室外或定位就绪后让飞控设置 Home 点）。

---

## 4. 安全桥接台架验证（无桨）

保持推进器隔离，依次验证以下安全行为（持续观察终端 B 的 `/usv/fcu_bridge/status` 与 `/mavros/setpoint_velocity/cmd_vel`）：

```bash
ros2 topic echo /usv/fcu_bridge/status
```

| 序号 | 操作 | 预期结果 | 结论 |
| --- | --- | --- | --- |
| S1 | 飞控处于 `HOLD` 或未武装状态 | `/usv/fcu_bridge/status` 为 `STANDBY`，`reasons` 含 `fcu_disarmed` / `fcu_mode_mismatch`；`/mavros/setpoint_velocity/cmd_vel` 持续全零（或 RC 覆写全零释放） | [ ] |
| S2 | 确认无任务时（静止待命） | `/usv/mission/hold` 以约 `5 Hz` 发送心跳；桥接保持 `STANDBY` 且 `reasons` 含 `mission_hold`，**不误报 `FAILSAFE` / `cmd_timeout`** | [ ] |
| S3 | 操作员遥控切至 `GUIDED` 并武装（无桨），下发一次短航点任务使桥接进入 `ACTIVE` 后，立即将遥控切回 `HOLD` | 桥接立即切回 `STANDBY` + `fcu_mode_mismatch`，速度指令归零；`mission_adapter` 自动转入 `PAUSED`；飞控端收到的未授权 `SET_MODE` / `ARM_DISARM` 报文为 **0** | [ ] |
| S4 | 切回 `GUIDED` 后，**不发 `resume`** 观察 10 秒 | 任务保持 `PAUSED`，不会在切回模式时意外自动续航 | [ ] |
| S5 | 模拟故障：在导航 `ACTIVE` 期间拔掉飞控串口或 `kill` 掉 `controller_server`（仅做完后重启栈） | 桥接在超时门限内（`odom_timeout_s=1.0s` / `cmd_timeout_s=0.5s`）进入 `FAILSAFE` 并归零输出；`failsafe_mode` 仅上报，不自动切换飞控模式 | [ ] |

---

## 5. 5G WebSocket 鉴权与协议联调

在开发机或上位机（与 Orin 互通 5G/局域网，以下示例 `ORIN_IP=10.0.0.185`）执行测试：

### 5.1 鉴权拒绝测试（应失败并返回 401）

```bash
USV_MISSION_WS_TOKEN="wrong_token" /usr/bin/python3 scripts/gcs_ws_mission.py \
  --url ws://10.0.0.185:8765/ws/mission --command abort
```

- [ ] 预期：握手被拒绝，输出 `WebSocket upgrade rejected: HTTP/1.1 401 Unauthorized`。

### 5.2 正确令牌连接、状态与 5 Hz 遥测监听

先在当前终端注入与板端 `/etc/default/usv-nav2` 一致的令牌：

```bash
export USV_MISSION_WS_TOKEN="<与板端一致的令牌>"
```

开启一个监听终端（同时打印 1 Hz `status` 与 5 Hz `telemetry` JSON，可用 `--watch-filter telemetry` 单独查看遥测）：

```bash
/usr/bin/python3 scripts/gcs_ws_mission.py \
  --url ws://10.0.0.185:8765/ws/mission --watch --watch-filter telemetry
```

- [ ] 预期：以约 `5 Hz` 持续收到 `{"type":"telemetry","version":1,...}`，包含 `fcu`（`connected`/`armed`/`mode`）、`position`（`lat`/`lon`/`east_m`/`north_m`）、`gnss`、`attitude`（真北 `heading_deg`）、`velocity`（`surge_mps`/`ground_speed_mps`）、`battery`（7S `voltage_v`/`current_a`/`remaining_pct`/`cells=7`/`low_v=25.2`/`critical_v=24.5`）、`home` 与 `safety`；
- [ ] 切换 `--watch-filter status`：每秒收到 `{"type":"status","version":1,...}`，包含 `state`、`current_index`、`home_available`、`fcu_bridge_state`、`speed_limit_mps` 等全部字段。

### 5.3 非法 JSON 原子拒收测试

生成测试文件 `/tmp/bad_mission.json`（含负速度）并下发：

```bash
cat >/tmp/bad_mission.json <<'EOF'
{
  "type": "mission", "version": 1, "mission_id": "bench-bad-01", "seq": 100,
  "waypoints": [{"lat": 30.8901, "lon": 121.8930, "speed_mps": -0.5}]
}
EOF
/usr/bin/python3 scripts/gcs_ws_mission.py \
  --url ws://10.0.0.185:8765/ws/mission --mission-file /tmp/bad_mission.json
```

- [ ] 预期：返回 `"result": "rejected"`，`errors` 指向 `index: 0, field: "speed_mps"`，且不影响当前任务状态。

---

## 6. 全模式与三层限速台架测试矩阵

> **坐标说明**：以下 JSON 中的经纬度应替换为 **当前台架 GNSS 原点（`/mavros/global_position/gp_origin`）周边 10–30 m 内** 的合法坐标，否则将触发 200 m 地理围栏拒收。
> 台架上船体不动时，可重点验证：**ACK 回执、`/usv/mission/waypoints_local` 投影路径、`/speed_limit`、`/usv/mission/speed_limit_override`、`/planner_selector`、`/controller_selector`、`/goal_checker_selector`、`/mavros/setpoint_velocity/cmd_vel` 及 `/mppi/status` CUDA 求解耗时**。

在 Orin 终端 B 可同步监控关键控制话题：

```bash
ros2 topic echo /speed_limit &
ros2 topic echo /usv/mission/speed_limit_override &
ros2 topic echo /planner_selector &
ros2 topic echo /controller_selector &
ros2 topic echo /mavros/setpoint_velocity/cmd_vel &
```

### 6.1 测试项清单

| 编号 | 测试项目 | 上位机下发动作 / JSON 要点 | 台架预期现象与通过判据 | 结论 |
| --- | --- | --- | --- | --- |
| M1 | **默认限速（不覆写）** | 航点省略 `speed_mps`（或设为 `null`） | `ACK=accepted`；`/speed_limit` 发 `0.0`，`/usv/mission/speed_limit_override` 发 `0.0`；`/mavros/setpoint_velocity/cmd_vel` 线速度 `≤ 0.80 m/s`（MPPI 期望 `0.60 m/s`） | [ ] |
| M2 | **超 0.8 m/s 限速三层放行** | 航点设 `"speed_mps": 1.5, "nav_profile": "standard"` | `ACK=accepted`（无 warning）；`/speed_limit` 与 `/usv/mission/speed_limit_override` 同步发 `1.5`；直线前向目标时 `/mavros/setpoint_velocity/cmd_vel` `linear.x` 可平滑加速并突破 `0.80 m/s`（不超过 `1.5 m/s`） | [ ] |
| M3 | **超安全上限自动钳位告警** | 航点设 `"speed_mps": 4.0` | `ACK.result == "accepted_with_warnings"`，`warnings[0]` 为 `clamped_to_max`、`applied: 2.8`；`/speed_limit` 发 `2.8`（严守 `safety.max_speed_mps=3.0` 安全边界） | [ ] |
| M4 | **谨慎档位（`nav_profile=cautious`）** | 航点设 `"nav_profile": "cautious", "speed_mps": 0.5` | `/planner_selector` 切至 `GridAStar2D`，`/controller_selector` 切至 `FollowPathSafe`（RPP 保守控制器） | [ ] |
| M5 | **`auto_start: false` 与 `start`** | 任务顶层设 `"auto_start": false`，随后发 `--command start` | 上传后停在 `READY` 不发目标；收到 `start` 后进入 `NAVIGATING` | [ ] |
| M6 | **定点停留 `hold`（默认 2.5 m / `drift`）** | 航点设 `"mode": "hold", "hold_s": 15, "hold_type": "station_keep", "hold_radius_m": 2.5`（可将点设在船体当前位置 1 m 内直接触发到达） | 进入 `HOLDING`，`hold_remaining_s` 递减；桥接进入 `STANDBY + mission_hold`；若人工将点设于距当前位置 > 2.5 m（或在水面实测漂出 2.5 m），切入 `HOLD_RETURNING` 且 `/goal_checker_selector` 切至 `hold_goal_checker` | [ ] |
| M7 | **无限期停留放行** | `"mode": "hold", "hold_s": 0` | 到达后 `HOLDING` 且 `hold_remaining_s == 0`；发送 `--command resume` 或 `--command skip` 后继续下一点 | [ ] |
| M8 | **定艏向停留 `heading_hold`** | `"mode": "heading_hold", "heading_deg": 180.0, "hold_s": 10`（距当前船头偏差 > 15°） | 到达后进入 `SPINNING`，调用 Nav2 `spin` 动作；观察 `/cmd_vel_nav` 与 `/mavros/setpoint_velocity/cmd_vel` 输出纯角速度（`linear.x == 0, angular.z != 0`）且 `header.frame_id == "base_link"` | [ ] |
| M9 | **绕点盘旋 `orbit`** | `"mode": "orbit", "orbit_radius_m": 6.0, "orbit_dir": "cw", "orbit_laps": 2` | 到达圆心附近后进入 `ORBITING`；`/usv/mission/waypoints_local` 发布 12 个切向圆周航点；`--command skip` 可提前退出盘旋 | [ ] |
| M10 | **巡逻循环（`cycle` / `ping_pong`）** | `"repeat_count": 2, "loop_mode": "ping_pong"` | 状态 `loop_iteration` 由 `1` 递增至 `2`，反向遍历不重复停留端点 | [ ] |
| M11 | **默认返航 `rtl_home` 与指定返航 `rtl_point`** | 分别发 `--command rtl_home` 与 `--command rtl_point --rtl-lat <lat> --rtl-lon <lon>` | `rtl_home` 在 `home_available=false` 时拒收，为 `true` 时进入 `RETURNING` 规划回 Home；`rtl_point` 进入 `RETURNING` 规划至指定点；**全过程不切飞控 RTL 模式** | [ ] |
| M12 | **原路返航 `backtrack_rtl`** | 航行一段距离后（或含 `backtrack_rtl` 航点）发 `--command backtrack_rtl` | 进入 `RETURNING`，`/usv/mission/waypoints_local` 按已记录轨迹逆序排布并指向 Home | [ ] |
| M13 | **实时控制 `pause` / `resume` / `abort` / `estop`** | 依次发送 `pause` → `resume` → `abort` → `estop` → 上传任务（应被拒）→ `clear_estop` | `pause` 保留航点进度；`abort` 清空路径并回 `CLEARED`；`estop` 锁定为 `ESTOP` 拒收新任务，`clear_estop` 后恢复 `WAITING_MISSION` | [ ] |
| M14 | **数传 MAVLink 兼容抽检** | 用 Mission Planner 经数传上传 2 个航点，随后清空任务 | `mission_source:=both` 下 `/usv/mission/waypoints_local` 正常更新并触发导航，清空后取消目标并归零 | [ ] |
| M15 | **CUDA MPPI 实时耗时检查** | 导航运行期间查看 `ros2 topic echo /mppi/status` | `backend` 为 `"cuda"`，单步 `solve_time_ms` 远低于控制周期预算（`p95 < 8.0 ms`） | [ ] |

---

## 7. Unitree L1 实船雷达台架验证（`enable_lidar:=true`）

`real_orin.launch.py` 默认启用 `enable_lidar:=true`、`lidar_source:=unitree_l1`，配置见 [lidar_unitree_l1.yaml](../src/usv_nav2_bringup/config/lidar_unitree_l1.yaml)，udev 规则模板见 [99-usv-lidar.rules](../scripts/deploy/99-usv-lidar.rules)。接上 Unitree L1 后在终端 B 执行以下核验：

```bash
ros2 topic hz /lidar/points
ros2 topic echo /lidar/points --once --field header --qos-profile sensor_data
ros2 topic echo /usv/lidar_status --once
ros2 topic hz /perception/obstacles_cloud
ros2 topic echo /perception/obstacles_cloud --once --field header --qos-profile sensor_data
ros2 topic hz /perception/scan
ros2 topic echo /perception/scan --once --field header --qos-profile sensor_data
ros2 run tf2_ros tf2_echo base_stabilized lidar_link
ros2 run tf2_ros tf2_echo boat_bottom lidar_link
```

**通过判据**：
- [ ] `/lidar/points` 约 `10 Hz`，`header.frame_id == "lidar_link"`；`/usv/lidar_status` 报告实际串口（`/dev/usv-lidar` 或 `/dev/ttyUSB0`）且持续计数更新；
- [ ] `boat_bottom → lidar_link` 平移为 `[0.0, -0.10, 0.86] m`、yaw 为 `+45°`（相对水线 `base_link` 为 `[0.0, -0.10, 0.76] m`）；
- [ ] 倾斜船体时 `base_stabilized` 消除横摇/纵摇并保留航向；两路滤波输出 `/perception/obstacles_cloud` 与 `/perception/scan` 帧均为 `base_stabilized`，且时间戳与输入点云一致；
- [ ] 在船前方 `0.8 m`（`Stop` 区域）和 `1.5 m`（`Slowdown` 区域）放置遮挡物，对照 `ros2 topic echo /cmd_vel_smoothed` 与 `ros2 topic echo /cmd_vel`，确认 `collision_monitor` 分别减速和归零，且输出帧仍保持 `TwistStamped` + `frame_id=base_link`。

---

## 8. 常见问题排错与一键回滚

### 8.1 常见故障速查

| 现象 | 排查要点 |
| --- | --- |
| WebSocket 连不上或超时 | 检查板端 `ss -tlnp \| grep 8765`、5G 网卡路由/NAT/防火墙；若走公网 5G 需经云中转/VPN |
| WebSocket 返回 `401` | 核对板端 `/etc/default/usv-nav2` 中的 `USV_MISSION_WS_TOKEN` 与上位机是否完全一致（无多余空格/换行） |
| `rtl_home` 被拒报 `home_position_unavailable` | 检查飞控 GPS 定位是否收敛，`ros2 topic echo --once /mavros/home_position/home` 是否有输出 |
| 航点上传报 `exceeds geofence radius` | 确认航点经纬度与当前 `/mavros/global_position/gp_origin` 距离 ≤ `200 m`（盘旋需含 `orbit_radius_m`） |
| 桥接始终 `STANDBY` | 查看 `/usv/fcu_bridge/status` 的 `reasons`：确认飞控已切到 `GUIDED`（或 `MANUAL`）且已武装 |
| `ros2 topic list` 看不到节点话题 | 检查终端与 `usv-nav2.service` 的 `ROS_DOMAIN_ID` 是否一致 |

### 8.2 台架通过后切换后台服务

```bash
sudo install -m 0644 /home/trevor/usv_nav2_ws/scripts/deploy/usv-nav2.service \
  /etc/systemd/system/usv-nav2.service
sudo systemctl daemon-reload
sudo systemctl start usv-nav2.service
systemctl status usv-nav2.service
journalctl -u usv-nav2.service -b -n 100 --no-pager
# 全部确认无误后再启用开机自启
sudo systemctl enable usv-nav2.service
```

### 8.3 应急一键回滚

若台架中发现任何异常，立即停止服务并原子回滚至上一已核验版本：

```bash
cd /home/trevor/usv_nav2_ws
sudo systemctl stop usv-nav2.service
scripts/deploy/rollback_orin.sh --list
scripts/deploy/rollback_orin.sh
readlink -f /home/trevor/usv_nav2_current
```

---

## 9. 台架验收签核记录

| 项目 | 记录值 |
| --- | --- |
| 测试日期与场地 | |
| 操作员 / 测试工程师 | |
| Git 版本（`git rev-parse --short=12 HEAD`） | |
| 发布目录（`readlink -f /home/trevor/usv_nav2_current`） | |
| 飞控固件版本与输出模式（`mavros_guided_vel` / `mavros_rc_thrust`） | |
| 第 1–4 节安全与基础检查（PASS / FAIL） | |
| 第 5–6 节 5G WebSocket 与全模式检查（PASS / FAIL） | |
| 异常记录与备注 | |
