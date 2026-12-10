# USV 上位机（GCS）5G WebSocket 升级、去 UDP 与 7S 电源监测改造详细计划

本文档面向**上位机开发与联调团队**（Web/Electron、Qt/C++ 或 Python/PyQt），定义将现有上位机从“UDP MAVLink + 外置 WeAct 电流计模式”全面升级为“**统一 5G WebSocket（任务控制 + 实时遥测）+ 飞控电流板 7S 整船电源监测架构**”的完整改造方案、数据模型、报文样例、UI/交互规范、分阶段排期与验收清单。

> **配套协议真值文档**
> - 接口字段与多语言示例：[gcs_integration_api.md](gcs_integration_api.md)
> - JSON 协议与模式语义：[mission_json_protocol.md](mission_json_protocol.md)
> - 船端联调与台架 SOP：[m5_bench_test_guide.md](m5_bench_test_guide.md)
> - 参考零依赖 Python 客户端：[gcs_ws_mission.py](../scripts/gcs_ws_mission.py)

---

## 1. 改造背景与目标架构

### 1.1 船端已完成变更（上游前提）

船端（Jetson Orin Nano Super，`usv_mission_adapter` + `usv_nav2_bringup` + `usv_fcu_bridge`）已完成以下升级并通过构建与端到端测试：

1. **彻底移除原有 MAVROS UDP 转发通道**：`real_orin.launch.py` 与 `mavros_orin.yaml` 已删除 `gcs_url` 配置，船端不再向远端推送任何 UDP MAVLink 流。
2. **统一 7S LiPo 电池与飞控电流板整船电源监测**：
   - 取消独立外置 **WeAct 电流计**，改由船端电源电流板直接接入飞控（MicoAir743 → MAVROS `/mavros/battery`）统一监测 **7S LiPo/三元锂** 整船电压与整船电流；
   - 实船安全阈值已统一更新为：**实测满电 `~29.0 V`、亏电 `~24.8 V`、低电告警 `25.2 V`（3.60 V/节）、临界低电 `24.5 V`（3.50 V/节）**；
   - 船端遥测自动过滤 MAVLink `65.535 V` 无效占位值；当飞控未报有效库仑计百分比时，自动按 7S `24.5–29.0 V` 线性估算 `remaining_pct`，并随帧下发 `cells: 7`、`low_v: 25.2`、`critical_v: 24.5`。
3. **统一 5G WebSocket 网关 + FRP `8765` 公网映射**：
   - 船端监听 `ws://<船端5G_IP>:8765/ws/mission`，公网通过 FRP 将船端 `127.0.0.1:8765` 映射至云端 `8765/tcp`（生产环境推荐在云端再套一层 Nginx TLS 反向代理暴露为 `wss://<域名>/ws/mission`）。
4. **单通道双工承载任务、控制与 5 Hz 实时遥测**：
   - **上行（GCS → USV）**：`mission`（7 种航点模式 + 巡逻循环 + 三层限速放行 `[0.20, 2.80] m/s`）、`command`（10 项实时指令）、`ping`；
   - **下行（USV → GCS）**：`ack`、`pong`、`status`（1 Hz + 状态变更即推）、**`telemetry`（默认 5 Hz 实时综合遥测）**。
5. **弱网背压保护**：船端 `WsGateway` 已拆分“高优先级控制/状态队列（64 条）”与“单槽最新遥测覆盖”，弱网阻塞时遥测永不挤丢 `ack`/`pong`/`status`，链路恢复后立即送达最新船位，杜绝积压回放。

### 1.2 改造前后架构对比

```mermaid
flowchart LR
    subgraph OLD["改造前（已废弃）"]
        O_FCU["船端 MAVROS"] -. "UDP MAVLink (gcs_url)" .-> O_GCS["旧上位机 UDP 解析器"]
        O_GCS -. "MAVLink 航点协议" .-> O_FCU
        O_WEACT["外置 WeAct 电流计"] -. "独立串口/总线采集" .-> O_GCS
    end

    subgraph NEW["改造后（目标架构）"]
        N_PWR["7S LiPo + 整船电源电流板"] -->|"电压/整船电流"| N_FCU["MicoAir743 飞控 (UART)"]
        N_FCU -->|"MAVROS /mavros/battery 等"| N_ORIN["Orin usv_mission_adapter (:8765/ws/mission)"]
        N_FRP["云端 FRP (:8765) / Nginx TLS (wss://)"]
        N_WS["上位机 WebSocket 引擎 (UsvWsClient)"]
        N_TEL["遥测 Store (5 Hz)"]
        N_MAP["电子海图与航点图层"]
        N_PLAN["多模式路径规划器"]
        N_CTRL["任务状态机与控制面板"]

        N_ORIN <-->|"5G / FRP 8765"| N_FRP
        N_FRP <-->|"ws:// 或 wss:// + Bearer Token"| N_WS
        N_WS -->|"telemetry (含 7S 电压/整船电流)"| N_TEL
        N_WS -->|"status / ack / pong"| N_CTRL
        N_TEL --> N_MAP
        N_TEL --> N_CTRL
        N_PLAN -->|"mission (JSON v1)"| N_WS
        N_CTRL -->|"command / ping"| N_WS
    end
```

### 1.3 不可违背的安全与工程红线

| 类别 | 约束要求 |
| --- | --- |
| **飞控接管权限** | 船端严格固定 `auto_arm=false`、`auto_mode_switch=false`、`failsafe_mode="report"`。上位机**不提供**远程解锁或切换飞控模式按钮；所有返航均在 ROS 2 侧由 Nav2 自主避障执行，**不切换**飞控 RTL 模式。 |
| **凭据与密钥管理** | WebSocket 令牌（与船端 `/etc/default/usv-nav2` 中的 `USV_MISSION_WS_TOKEN` 一致）及云端公网地址严禁硬编码进源码或提交 Git，须由本地运行配置、环境变量或系统密钥链注入；本地日志文件必须对令牌脱敏。 |
| **物理遥控优先** | 当现场操作员通过遥控器将飞控切离 `GUIDED`/`MANUAL`、上锁，或触发围栏/临界低电/超速故障时，船端自动将任务切入 `PAUSED`；恢复后不会自动窜船，上位机须提示人工确认后再显式发送 `resume`。 |
| **地理与速度上限** | 默认地理围栏半径 `200 m`；限速放行区间 `[0.20, 2.80] m/s`（留空/`null` 沿用船端巡航默认 `0.60 / 0.80 m/s`）；单条 JSON 上限 `65536` 字节，航点上限 `200` 个。 |

---

## 2. 分模块详细改造方案

### 模块 1：通信层重构（移除 UDP 与 WeAct 驱动，新建 WebSocket 引擎）

#### 1.1 清理与下线项
- **移除 UDP MAVLink 链路**：删除旧版 UDP 监听端口配置（如 `14550` / `14555`）、UDP Socket 收发线程及基于 UDP 的 MAVLink 遥测/航点协议代码。
- **移除外置 WeAct 电流计链路**：彻底下线旧版独立 WeAct 电流计串口/总线驱动、解析线程、端口选择 UI 及旧 3S 电池阈值（`10.5 V` / `10.0 V`）硬编码；整船电压、整船电流与剩余电量统一消费 5G WebSocket `telemetry.battery`。
- 若现场保留独立数传串口用于应急只读，应将其作为可选隔离驱动；**所有网络远程通信统一且仅使用 5G WebSocket 引擎**。

#### 1.2 多环境连接配置（局域网 / 公网 FRP / 生产 WSS）

| 预设环境 | 连接地址格式 | 鉴权传递方式 | 适用场景 |
| --- | --- | --- | --- |
| 局域网 / 5G 专网直连 | `ws://<船端局域网或5G_IP>:8765/ws/mission` | Header `Authorization: Bearer <token>`（浏览器用 `?token=<token>`） | 现场台架调试、同网段湖试 |
| 公网 FRP 转发 | `ws://<云端FRP_IP>:8765/ws/mission` | 同上（**公网暴露前船端必须启用非空令牌**） | 跨网 5G 联调与验证 |
| 生产公网加密（推荐） | `wss://<业务域名>/ws/mission` | 同上（由云端 Nginx 终止 TLS 反代至 `127.0.0.1:8765`） | 正式外场公网运行 |

#### 1.3 `UsvWsClient` 核心设计规范

| 能力项 | 具体实现规范 |
| --- | --- |
| **握手状态处理** | `101` 建链成功；`401 Unauthorized` 立即停止自动重连并弹窗提示“鉴权令牌错误”；`404` 提示路径须为 `/ws/mission`；`503` 提示“超过船端 8 客户端并发上限”并延迟 5 s 重试；网络断开/超时启动指数退避重连（`1s → 2s → 5s → 10s` 上限，带 ±20% 抖动）。 |
| **双层心跳与假死判定** | 除 RFC 6455 Ping/Pong 外，每 `5 s` 上行 `{"type":"ping","version":1,"seq":N}`；收到 `pong` 计算 RTT（ms）；连续 `15 s` 无任何下行帧或连续 `3` 次 `ping` 超时判定链路假死，主动关闭重建连接。 |
| **请求-ACK 管理器** | 维护全局单调递增 `seq`（`uint64`）与 `pendingAcks: Map<seq, Callback>`；所有 `mission` / `command` 默认 `5000 ms` 等 `ack`。若弱网超时，利用船端**相同 `mission_id + seq` 幂等特性**允许安全重发而不重启任务。 |
| **下行消息路由** | 解析 UTF-8 JSON 文本帧并按 `msg.type` 分发：`ack` / `pong` → 请求管理器；`status` → `MissionStatusStore`；`telemetry` → `TelemetryStore`；未知 `type` 仅记调试日志忽略，保证向后兼容。 |

---

### 模块 2：实时遥测模型、7S 电源监测与仪表盘改造（对接 `type: "telemetry"`）

#### 2.1 下行 `type: "telemetry"` 标准报文（5 Hz）

```json
{
  "type": "telemetry",
  "version": 1,
  "seq": 1024,
  "stamp_ms": 1765248601250,
  "fcu": {
    "connected": true,
    "armed": true,
    "mode": "GUIDED",
    "guided": true,
    "manual_input": false,
    "system_status": 4,
    "age_s": 0.12
  },
  "position": {
    "lat": 30.8899123,
    "lon": 121.8929456,
    "alt_m": 2.45,
    "east_m": 13.92,
    "north_m": 6.93,
    "source": "gnss",
    "age_s": 0.05
  },
  "gnss": {
    "fix_type": 6,
    "satellites": 18,
    "hdop": 0.65,
    "age_s": 0.18
  },
  "attitude": {
    "heading_deg": 84.3,
    "yaw_rad": 0.0995,
    "roll_deg": 1.2,
    "pitch_deg": -0.5,
    "age_s": 0.05
  },
  "velocity": {
    "ground_speed_mps": 0.78,
    "surge_mps": 0.77,
    "sway_mps": -0.04,
    "yaw_rate_radps": 0.03,
    "course_deg": 87.3,
    "age_s": 0.05
  },
  "battery": {
    "voltage_v": 26.82,
    "current_a": -12.4,
    "remaining_pct": 74.0,
    "cells": 7,
    "low_v": 25.2,
    "critical_v": 24.5,
    "age_s": 0.21
  },
  "home": {
    "available": true,
    "lat": 30.8898500,
    "lon": 121.8928000,
    "distance_m": 15.55
  },
  "safety": {
    "bridge_state": "ACTIVE",
    "reasons": [],
    "estop_active": false,
    "geofence_radius_m": 200.0
  }
}
```

#### 2.2 7S 电池与整船电流监测改造细则

| 项目 | 改造与显示规范 |
| --- | --- |
| **数据源** | 唯一来自 `telemetry.battery`（船端飞控电源电流板 → `/mavros/battery`）；严禁再读取任何旧外置 WeAct 电流计接口。 |
| **7S 电压阶梯与动态着色** | 实测 `7S` 电池（满电 `~29.0 V`、亏电 `~24.8 V`、低电 `25.2 V`、临界 `24.5 V`）。UI **不得硬编码阈值**，必须优先以船端实时下发的 `battery.low_v` 与 `battery.critical_v` 着色：`voltage_v > low_v` 绿色正常、`critical_v < voltage_v <= low_v` 黄色低电警告、`voltage_v <= critical_v` 红色临界告警；可附带显示平均单节电压 `voltage_v / cells`（如 `3.83 V/S`）。 |
| **整船电流与实时功率** | 直接读取 `battery.current_a`（单位 A）。按 ROS `sensor_msgs/BatteryState` 约定，放电电流通常为负值（如 `-12.4 A`），仪表盘展示“整船放电电流”建议取 `Math.abs(current_a)` 并标注方向；当 `voltage_v !== null && current_a !== null` 时计算并展示整船实时功率 `P = voltage_v * Math.abs(current_a)`（W）。 |
| **电量百分比 (`remaining_pct`)** | 船端已做自动兜底：飞控有库仑计百分比时优先透传，未上报时自动按 7S `24.5–29.0 V` 线性估算；上位机直接渲染 `0–100%` 进度条，为 `null` 时显示 `--`。 |
| **无效值与超时防护** | 船端已过滤 MAVLink `65.535 V` 占位值；前端对所有数值字段做 `null` 检查，当 `battery.age_s > 3.0` 或 `null` 时电池卡片置灰/标黄提示“电源遥测超时”。 |

#### 2.3 全量 8 组遥测字段到 UI 控件映射

| 分组 | 船端 JSON 字段 | 上位机展示与处理逻辑 |
| --- | --- | --- |
| **飞控 (`fcu`)** | `connected`, `armed`, `mode`, `guided`, `manual_input`, `system_status`, `age_s` | 顶部状态栏：连接灯、武装状态（`ARMED` 橙红 / `DISARMED` 灰）、当前飞控模式（`GUIDED` / `MANUAL` / `HOLD`）；`connected=false` 或 `age_s > 3.0` 置红告警。 |
| **位置 (`position`)** | `lat`, `lon`, `alt_m`, `east_m`, `north_m`, `source`, `age_s` | 展示 WGS84 经纬度（6–7 位小数）与 ENU 相对坐标（`E/N m`）；按 `source` 显示徽标：`gnss`（绿）、`local_projected`（黄，提示“GNSS 缺失，已切换局部反投影”）、`none`（红）。 |
| **GNSS (`gnss`)** | `fix_type`, `satellites`, `hdop`, `age_s` | `fix_type` 映射：`0`=无GPS、`1`=无定位、`2`=2D、`3`=3D、`4`=DGPS、`5`=RTK Float（黄绿）、`6`=RTK Fixed（绿）；同步展示可见星数与 HDOP，`null` 显示 `--`。 |
| **姿态 (`attitude`)** | `heading_deg`, `yaw_rad`, `roll_deg`, `pitch_deg`, `age_s` | 罗盘与船艏朝向直接读取 **`heading_deg`（地理真北顺时针 `0..360°`，北=0°、东=90°、南=180°、西=270°）**，严禁再次换算 ENU；姿态卡显示横滚 `roll_deg` 与纵摇 `pitch_deg`。 |
| **速度 (`velocity`)** | `ground_speed_mps`, `surge_mps`, `sway_mps`, `yaw_rate_radps`, `course_deg`, `age_s` | 主航速表展示 `ground_speed_mps`（支持 m/s 与节 kn 切换）；详情区展示艇体纵向速度 `surge_mps`、横向漂移 `sway_mps`、转向角速度 `yaw_rate_radps`（左转为正）及对地航迹角 `course_deg`（低速 ≤ 0.05 m/s 为 `null` 显示 `--`）。 |
| **电源 (`battery`)** | `voltage_v`, `current_a`, `remaining_pct`, `cells`, `low_v`, `critical_v`, `age_s` | 见 2.2 节 7S 电池与整船电流/功率卡片。 |
| **Home (`home`)** | `available`, `lat`, `lon`, `distance_m` | 顶部展示距 Home 距离（m）；`available == false` 时提示“等待飞控上报 Home 点”并置灰默认返航按钮。 |
| **安全 (`safety`)** | `bridge_state`, `reasons[]`, `estop_active`, `geofence_radius_m` | 全局安全横幅：`ACTIVE`（绿）、`STANDBY`（蓝/灰）、`FAILSAFE`（红底高亮）；`estop_active == true` 显示全宽红底“软件急停已锁定”横幅。 |

#### 2.4 遥测新鲜度分级与 18 种安全桥接告警码映射

**新鲜度分级（`age_s`）**

| 分组 | 正常（绿） | 陈旧警告（黄） | 断流/缺失（红） |
| --- | --- | --- | --- |
| WebSocket 链路 | 收到帧 `< 2 s` | `2–5 s` 无帧 | `> 5 s` 或断开 |
| `fcu.age_s` | `<= 1.5 s` | `1.5–3.0 s` | `> 3.0 s` 或 `null` |
| `position.age_s` / `attitude.age_s` / `velocity.age_s` | `<= 0.5 s` | `0.5–1.0 s` | `> 1.0 s` 或 `null` |
| `battery.age_s` | `<= 2.0 s` | `2.0–3.0 s` | `> 3.0 s` 或 `null` |

**`safety.reasons` 全部 18 种机器码中文映射（按严重度排序展示）**

| `reason` 机器码 | 级别 | 推荐中文告警文案 |
| --- | --- | --- |
| `critical_battery` | 严重（红） | 7S 电池临界低电（≤ 24.5 V / 3.50 V 节），已禁止推进输出 |
| `geofence_breach` | 严重（红） | 越出 200 m 地理围栏，已归零停止 |
| `overspeed` | 严重（红） | 船速超过安全上限（3.0 m/s），已触发保护 |
| `odom_timeout` / `odom_missing` / `odom_invalid` | 严重（红） | 里程计超时 / 缺失 / 无效，定位链异常 |
| `cmd_timeout` / `cmd_missing` / `cmd_invalid` | 严重（红） | Nav2 控制指令超时 / 缺失 / 帧异常 |
| `fcu_disconnected` / `fcu_state_timeout` / `fcu_state_missing` | 严重（红） | 飞控断开或状态心跳超时 |
| `battery_timeout` / `battery_missing` | 告警（黄/红） | 飞控电源遥测超时或缺失 |
| `low_battery` | 告警（黄） | 7S 电池低电预警（≤ 25.2 V / 3.60 V 节），建议尽快返航 |
| `fcu_disarmed` | 提示（蓝/黄） | 飞控未解锁（需现场操作员遥控解锁） |
| `fcu_mode_mismatch` | 提示（蓝/黄） | 飞控非允许模式（需遥控切至 `GUIDED` / `MANUAL`） |
| `mission_hold` | 正常（蓝） | 任务待命 / 定点停留保持中（正常静止待机） |

---

### 模块 3：电子海图与轨迹可视化升级

1. **实时船标与平滑插值**
   - 根据 `telemetry.position.lat/lon` 定位船标，按 `telemetry.attitude.heading_deg` 旋转船艏（0° 正北顺时针）；
   - 前端渲染循环（30–60 FPS）对 5 Hz 遥测做 `200 ms` 窗口内的位置/角度最短路径插值（超时停止外推），实现丝滑船标移动；
   - 可选叠加实时速度矢量线（`course_deg` + `ground_speed_mps`）和历史实航轨迹拖尾（环形缓冲默认保留 2000 点，支持清空）。
2. **Home 点与地理围栏层**
   - `telemetry.home.available == true` 时绘制 Home 锚点图标；
   - 绘制半径为 `telemetry.safety.geofence_radius_m`（默认 `200 m`）的半透明虚线地理围栏圆；规划或拖拽航点超出围栏时实时标红告警。
3. **多模式航点专属图层**
   - `normal`：编号圆点 + 连续实线航段；
   - `hold`：标注停留时长 `hold_s`（`0` 显示 `∞`）与方式（`定点`/`漂移`），绘制以 `hold_radius_m`（默认 `2.5 m`）为半径的虚线回位触发圆；
   - `heading_hold`：叠加真北 `heading_deg` 艏向箭头；
   - `orbit`：绘制以航点为圆心、半径 `orbit_radius_m` 的盘旋圆及 `cw`/`ccw` 方向箭头；
   - `rtl_home` / `rtl_point` / `backtrack_rtl`：标注返航徽章，并用虚线连接至 Home 或 `rtl_target`；
   - **执行进度联动**：依据 `status.current_waypoint_id` 置灰已通过航段、高亮当前执行航段；`HOLDING` 时浮层显示 `hold_remaining_s` 与 `hold_distance_m`，`ORBITING` 时显示当前第 `orbit_lap` 圈。

---

### 模块 4：多模式航点规划器与前置表单校验

#### 4.1 任务全局设置（`type: "mission"` 顶层字段）
- `mission_id`：自动生成唯一 ID（如 `YYYYMMDD-HHMMSS-01`，长度 `1..64`），可编辑。
- `auto_start`：开关“上传后立即执行”（默认开；关则上传后停在 `READY` 等点击“启动”）。
- `default_speed_mps`：**留空填 `null`（沿用船端默认安全巡航 0.60/0.80 m/s）**；输入正数支持 `0.20–2.80 m/s`（`> 0.80` 提示“三层高速放行”，超出范围提示将被船端钳位）。
- `default_hold_type`：`station_keep`（漂出回位）/ `drift`（静止漂移）。
- `default_hold_radius_m`：默认 `2.5 m`，范围 `[0.5, 50.0]`。
- `default_nav_profile`：`standard`（MPPI + HybridAStar）/ `cautious`（RPP 0.6 m/s + GridAStar2D）。
- 巡逻循环：`repeat_count`（`1`=单次、`2..1000`=N 次、`0`=无限循环）与 `loop_mode`（`none` / `cycle` 闭环 / `ping_pong` 折返；`repeat_count != 1` 时禁止选 `none` 并默认切到 `cycle`）。
- 终态动作 `on_complete`：`idle` / `hold` / `rtl_home` / `rtl_point` / `backtrack_rtl`；选 `rtl_point` 时须填写顶层 `rtl_target`。

#### 4.2 单航点属性面板（7 种模式条件联动）

| `mode` | 必填 / 特有字段 | 前端防呆校验与 UI 联动规则 |
| --- | --- | --- |
| `normal` | 仅坐标、可选 `speed_mps` / `nav_profile` | 强制 `hold_s = 0`（隐藏停留字段） |
| `hold` | `hold_s`（`0..3600`，`0`=无限停留）、`hold_type`、`hold_radius_m`（`0.5..50.0`） | `hold_s=0` 时提示“到达后需点恢复/跳过放行” |
| `heading_hold` | **`heading_deg`（必填，罗盘旋钮选角）** + `hold_s` / `hold_type` / `hold_radius_m` | 归一化到 `[0, 360)`，明确标注 `0°=北、90°=东` |
| `orbit` | **`orbit_radius_m`（必填，`4.0..100.0` m）**、`orbit_dir`（`cw`/`ccw`）、`orbit_laps`（`0..1000`）、`orbit_s`（`0..3600`） | 预检“圆心距围栏中心 + `orbit_radius_m` ≤ 围栏半径”；圈数与时长同为 `0` 提示“无限盘旋” |
| `rtl_home` | 可选 `rtl_speed_mps` | `status.home_available == false` 时警告“船端暂无 Home 点，上传会被拒收” |
| `rtl_point` | **`rtl_target`（若顶层未配则必填）**、可选 `rtl_speed_mps` | 支持地图点选返航目标，校验在围栏内 |
| `backtrack_rtl` | 可选 `rtl_speed_mps` | 提示沿船端每 5 m 记录的历史安全轨迹逆序返航 |

#### 4.3 前置校验、报文样例与 ACK 分级反馈

**典型综合多模式任务上传示例（上行）**
```json
{
  "type": "mission",
  "version": 1,
  "mission_id": "survey-20261209-01",
  "seq": 12,
  "auto_start": true,
  "default_speed_mps": null,
  "default_hold_type": "station_keep",
  "default_hold_radius_m": 2.5,
  "on_complete": "rtl_home",
  "waypoints": [
    {"id": 1, "lat": 30.89005, "lon": 121.89295, "speed_mps": 1.5, "mode": "normal", "nav_profile": "standard"},
    {"id": 2, "lat": 30.89020, "lon": 121.89310, "speed_mps": 0.5, "mode": "hold", "hold_s": 30, "nav_profile": "cautious"},
    {"id": 3, "lat": 30.89030, "lon": 121.89320, "mode": "heading_hold", "heading_deg": 90.0, "hold_s": 15},
    {"id": 4, "lat": 30.89040, "lon": 121.89330, "speed_mps": 0.6, "mode": "orbit", "orbit_radius_m": 6.0, "orbit_dir": "cw", "orbit_laps": 2}
  ]
}
```

**ACK 告警/错误回执示例（下行）与 UI 处理**
```json
{
  "type": "ack",
  "version": 1,
  "seq": 12,
  "mission_id": "survey-20261209-01",
  "result": "accepted_with_warnings",
  "warnings": [
    {"index": 0, "field": "speed_mps", "requested": 3.5, "applied": 2.8, "reason": "clamped_to_max"}
  ],
  "errors": []
}
```
- `result == "accepted"`：顶部绿条提示“任务已生效（seq=N）”。
- `result == "accepted_with_warnings"`：弹出黄色非阻断提示，逐条列出钳位详情（如 `clamped_to_max` / `clamped_to_min`）。
- `result == "rejected"`：弹出错误详情，按 `errors[].index`（`-1` 定位顶层配置、`>= 0` 滚动高亮对应航点行）与 `errors[].field` 标红，并明确提示“当前执行中的旧任务不受影响”。

---

### 模块 5：任务状态机与实时控制面板改造

上位机维护来自 `type: "status"`（1 Hz + 状态变更即推）的实时状态机，**严格按以下矩阵联动按钮使能状态**。

#### 5.1 18 种船端状态 × 10 项控制按钮使能矩阵

| 当前 `status.state` | 上传任务 | 启动 `start` | 暂停 `pause` | 恢复 `resume` | 跳过 `skip` | 三种返航 `rtl_*` | 中止 `abort` | 急停 `estop` | 解除急停 `clear_estop` |
| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `WAITING_MISSION` / `SUCCEEDED` / `CLEARED` / `FAILED` | ✅ | ❌ | ❌ | ❌ | ❌ | ✅\* | ❌ | ✅ | ❌ |
| `WAITING_ORIGIN` / `WAITING_NAV2` / `REJECTED` | ✅ | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ | ✅ | ❌ |
| `READY` | ✅ | **✅** | ❌ | ❌ | ❌ | ✅\* | ✅ | ✅ | ❌ |
| `SENDING` / `CANCELING` | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ | ❌ |
| `NAVIGATING` / `SPINNING` / `HOLD_RETURNING` / `ORBITING` | ✅（热替换） | ❌ | **✅** | ❌ | **✅** | **✅\*** | ✅ | ✅ | ❌ |
| `HOLDING` | ✅（热替换） | ❌ | **✅** | **✅**（`hold_s=0` 放行） | **✅** | **✅\*** | ✅ | ✅ | ❌ |
| `RETURNING` | ✅ | ❌ | **✅** | ❌ | ❌ | ❌ | ✅ | ✅ | ❌ |
| `PAUSED` | ✅ | ❌ | ❌ | **✅** | **✅** | **✅\*** | ✅ | ✅ | ❌ |
| **`ESTOP`** | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌（已锁定） | **✅** |

> \* 注：`rtl_home` 需同时满足 `status.home_available == true`（否则置灰并悬停提示“等待飞控上报 Home 点”）；`rtl_point` 点击后弹出坐标拾取/确认弹窗并支持指定返航限速 `speed_mps`。

#### 5.2 关键安全交互规范
- **软件急停（`estop`）**：固定置于顶部/工具栏最显眼位置，红色大按钮，**一键直发不弹确认框**；进入 `ESTOP` 后顶部全宽红底锁定提示，冻结一切任务与航行操作，仅允许二次确认后发送 `clear_estop`。
- **高危操作二次确认**：`abort`、`clear_estop`、航行中热替换任务、以及因遥控切模式/安全故障触发自动 `PAUSED` 后点击 `resume` 时，须弹窗确认当前水域和飞控状态安全。

---

### 模块 6：数据接口模型（TypeScript 参考）、诊断与黑匣子日志

#### 6.1 核心前端数据结构参考（Qt/Python 同构映射）

```ts
export interface TelemetryMessage {
  type: 'telemetry';
  version: 1;
  seq: number;
  stamp_ms: number;
  fcu: {
    connected: boolean;
    armed: boolean;
    mode: string;
    guided: boolean;
    manual_input: boolean;
    system_status: number;
    age_s: number | null;
  };
  position: {
    lat: number | null;
    lon: number | null;
    alt_m: number | null;
    east_m: number | null;
    north_m: number | null;
    source: 'gnss' | 'local_projected' | 'none';
    age_s: number | null;
  };
  gnss: {
    fix_type: number | null;
    satellites: number | null;
    hdop: number | null;
    age_s: number | null;
  };
  attitude: {
    heading_deg: number | null;
    yaw_rad: number | null;
    roll_deg: number | null;
    pitch_deg: number | null;
    age_s: number | null;
  };
  velocity: {
    ground_speed_mps: number | null;
    surge_mps: number | null;
    sway_mps: number | null;
    yaw_rate_radps: number | null;
    course_deg: number | null;
    age_s: number | null;
  };
  battery: {
    voltage_v: number | null;
    current_a: number | null;
    remaining_pct: number | null;
    cells: number;
    low_v: number | null;
    critical_v: number | null;
    age_s: number | null;
  };
  home: {
    available: boolean;
    lat: number | null;
    lon: number | null;
    distance_m: number | null;
  };
  safety: {
    bridge_state: 'ACTIVE' | 'STANDBY' | 'FAILSAFE' | string;
    reasons: string[];
    estop_active: boolean;
    geofence_radius_m: number | null;
  };
}
```

#### 6.2 诊断抽屉与日志黑匣子
1. **联调诊断抽屉**：实时显示 WS 连接地址（Token 脱敏）、连接时长、心跳 RTT（ms）、遥测接收频率（Hz）、各分组 `age_s` 以及最近 20 条收发帧摘要。
2. **本地 JSONL 黑匣子**：按日期自动落盘收发的 `mission`/`command`/`ack`/`status`/`telemetry`（附加本地接收时间戳，自动脱敏 Token），支持导出复盘与离线轨迹回放。
3. **任务文件导入/导出**：直接导出与导入标准 `type: "mission"` JSON v1 文件，可与船端 [gcs_ws_mission.py](../scripts/gcs_ws_mission.py) 无缝互通交叉测试。

---

## 3. 分阶段实施排期与交付里程碑

建议按 6 个增量阶段推进，每阶段均可独立对船端或本机 mock 服务验证闭环：

| 阶段 | 核心工作内容 | 产出与退出判据 | 建议工期 |
| --- | --- | --- | --- |
| **Phase 0：梳理与清理** | 盘点旧上位机中的 UDP MAVLink 模块、外置 WeAct 电流计采集代码及硬编码 3S 电池阈值（`10.5/10.0 V`）；确定配置/令牌安全存储方案 | 改造影响面清单、清理分支规划 | 0.5–1 天 |
| **Phase 1：WS 通信引擎** | 实现 `UsvWsClient`（多环境配置、Bearer/Query 鉴权、401 防死循环、指数退避重连、`ping/pong` RTT、`seq-ack` 超时与幂等管理）；下线旧 UDP 与 WeAct 驱动 | 能直连船端及经公网 FRP `8765` 建链，稳定收发 `ping`/`status`/`telemetry` | 1.5–2 天 |
| **Phase 2：遥测仪表与海图** | 构建 `TelemetryStore`、7S 电池/整船电流/功率卡片（动态读 `low_v`/`critical_v`）、`null`/`age_s` 分级显示、18 种 `safety.reasons` 告警横幅及海图船标/航向/围栏渲染 | 5 Hz 遥测渲染流畅无泄漏；7S 电量、整船电流、断 GNSS/断联告警表现准确 | 2–3 天 |
| **Phase 3：多模式任务规划** | 实现顶层配置与单点 7 模式表单、地图绘制 `hold`/`orbit`/`heading` 图层、前置防呆校验及 `ack` 告警/错误行级定位 | 7 种模式 + 巡逻循环 + 限速覆写生成的 JSON 全部通过船端校验 | 2.5–3 天 |
| **Phase 4：控制面板与状态机** | 实现 10 项实时控制指令、18×10 按钮使能矩阵、`estop` 红底锁定/解除、自动 `PAUSED` 人工恢复提示及 JSONL 黑匣子日志 | 所有状态按钮联动 100% 匹配船端状态机，急停零阻挡响应 | 1.5–2 天 |
| **Phase 5：公网联调与验收** | 对接 Orin 实船 + 5G FRP `8765`（及可选 Nginx `wss://`）完成无桨台架全矩阵验证、7S 电源监测校准核对与弱网抖动压测 | 下方第 4 节验收清单全部 PASS，旧 UDP 与外置 WeAct 电流计代码彻底清除 | 1.5–2 天 |

---

## 4. 联调与验收测试清单

联调前先按 [m5_bench_test_guide.md](m5_bench_test_guide.md) 搭建无桨台架，并与仓库客户端 [gcs_ws_mission.py](../scripts/gcs_ws_mission.py) 交叉核对数据。

### 4.1 连接、鉴权、公网 FRP 与去旧链路核验
- [ ] 错误令牌连接收到 `401 Unauthorized`，上位机弹窗报错且**不**高频死循环重连；
- [ ] 正确令牌经局域网及公网 FRP（`8765`）握手成功（`101`），诊断面板显示 RTT 与约 `5 Hz` 遥测速率；
- [ ] 模拟断网 10 秒后恢复，上位机自动重连并在 1 秒内显示最新船位，**不出现**旧位置积压“快进回放”；
- [ ] 确认上位机进程不再监听或发送任何旧 MAVLink UDP 端口（`14550` 等），且已彻底移除旧外置 WeAct 电流计串口/模块依赖。

### 4.2 遥测显示、7S 电源监测与异常降级测试
- [ ] `fcu.mode`、`armed`、`connected` 与实体飞控一致；遥控器切 `GUIDED ↔ HOLD ↔ MANUAL` 时 0.5 s 内刷新；
- [ ] `position.lat/lon`、`attitude.heading_deg`（搬动船体朝向北/东/南/西分别对应 `0°/90°/180°/270°`）、`velocity.surge_mps`、`gnss.fix_type/satellites/hdop` 与船端 `/usv/telemetry` 完全一致；
- [ ] **7S 电池与整船电流核验**：`battery.voltage_v`、`current_a`（及派生功率 W）、`remaining_pct`、`cells=7`、`low_v=25.2`、`critical_v=24.5` 与飞控电流板实测/万用表/钳表读数一致；飞控未报百分比时前端正常展示船端电压估算百分比；
- [ ] 当 `position.source` 切换为 `local_projected` 或任意遥测字段为 `null` 时，界面优雅显示 `--` / 来源标签，无崩溃或 `NaN`；
- [ ] 注入 7S 低电（`24.4 V`）、临界低电（`23.0 V`）、围栏越界或切模式，顶部安全横幅正确显示对应中文告警，电池卡片随 `low_v`/`critical_v` 变黄/变红。

### 4.3 多模式规划、限速与控制闭环测试
- [ ] 分别下发并验证 `normal`、`hold`（含 `station_keep`/`drift`/`hold_s=0`）、`heading_hold`、`orbit`（`cw`/`ccw`）、`rtl_home`、`rtl_point`、`backtrack_rtl` 及 `repeat_count + cycle/ping_pong`；
- [ ] 速度留空（`null`）、`1.5 m/s`（`accepted`）、`3.5 m/s`（`accepted_with_warnings` 弹窗提示钳位至 `2.8 m/s`）、`-1.0 m/s`（`rejected` 并精准定位航点行字段）全部符合预期；
- [ ] `home_available == false` 时 `rtl_home` 按钮自动置灰；
- [ ] `start`（`auto_start: false`）、`pause`、`resume`、`skip`、`rtl_home`、`rtl_point`、`backtrack_rtl`、`abort`、`estop`、`clear_estop` 10 项指令全通；`estop` 锁定时新任务被拒，解除后恢复；
- [ ] 飞控被遥控切离 `GUIDED` 触发自动 `PAUSED` 后，上位机弹出显著提示，人工确认并点击 `resume` 前不会恢复航行。

---

## 5. 风险与应对措施

| 风险项 | 潜在影响 | 应对措施 |
| --- | --- | --- |
| **公网明文 `ws://` 传输** | Token 与航点经公网 FRP 传输存在嗅探/劫持风险 | 生产环境在云端服务器前置 Nginx 终止 TLS，上位机统一使用 `wss://<域名>/ws/mission` 并校验证书；严禁空令牌暴露公网 `8765` |
| **5G 弱网高丢包 / 链路假死** | 指令 ACK 超时或遥测停顿 | 船端已做控制优先 + 遥测单槽覆盖；上位机配置 `5 s` ACK 超时提示、支持同 `mission_id + seq` 幂等重发，并用双层心跳主动重建假死连接 |
| **7S 电压/电流标定偏差** | 电池误报低电或整船电流读数不准 | 上水前按 [m5_bench_test_guide.md](m5_bench_test_guide.md) 2.2 节用万用表与电流钳表校准飞控 `BATT_VOLT_MULT` / `BATT_AMP_PERVLT`（`BATT_MONITOR=4`），且上位机严格以船端 `low_v`/`critical_v` 渲染告警 |
| **高频遥测引发前端卡顿** | 5 Hz 全量重绘复杂海图或表格导致 UI 掉帧 | 船标动态层与底图/航点静态层分离；仪表盘/表格按 2–5 Hz 节流渲染，历史轨迹使用定长环形缓冲 |
| **坐标系/航向符号混淆** | 船标旋转反向或 `heading_hold` 设错朝向 | 全上位机统一采用**地理真北顺时针 `0..360°`**（与船端 `heading_deg` 输入/输出严格一致），单元测试覆盖 0°/90°/180°/270° 四个基准方向 |
