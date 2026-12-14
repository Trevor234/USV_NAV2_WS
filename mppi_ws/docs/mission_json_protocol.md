# USV JSON 航点任务与模式协议（v1）

> 本文为上游独立系统的协议参考。使用 lidar_project 时，请先看[本地启动说明](../../start.md)。默认只监听本机，默认控制器为 MPPI，速度上限 0.8 m/s（可选 MPC 为 1.0 m/s），绕行半径至少 7 m，禁止原地旋转。含 `heading_hold` 的示例会被拒绝。本地仍保留可选的 MAVLink 转发。

本文档定义上位机与船端 `usv_mission_adapter` 之间通过 **5G WebSocket**（以及 ROS 服务 `~/submit_json`）交换的任务、指令、回执、状态与遥测 JSON 协议。

## 1. 传输与安全约定

- **传输协议**：WebSocket（文本帧 UTF-8 JSON，单条消息上限 `65536` 字节）。
- **鉴权方式**：部署环境通过环境变量（默认 `USV_MISSION_WS_TOKEN`）向船端注入共享令牌；严禁将令牌写入仓库文件。启用令牌后，上位机握手时须提供 `Authorization: Bearer <token>` 请求头（或 `?token=<token>` 查询参数）。
- **安全边界**：船端飞控仍严格保持 `auto_arm=false`、`auto_mode_switch=false`、`failsafe_mode="report"`。所有返航均在 ROS 侧由 Nav2 规划执行，不切换飞控 RTL 模式。

## 2. 上行消息

所有上行消息为 JSON 对象，必须包含 `type` 与 `version: 1`。

### 2.1 上传任务（`type: "mission"`）

```json
{
  "type": "mission",
  "version": 1,
  "mission_id": "20261207-001",
  "seq": 12,
  "auto_start": true,
  "default_speed_mps": null,
  "default_hold_type": "station_keep",
  "default_hold_radius_m": 2.5,
  "default_nav_profile": "standard",
  "repeat_count": 1,
  "loop_mode": "none",
  "on_complete": "rtl_home",
  "rtl_target": {"lat": 30.889900, "lon": 121.892850},
  "waypoints": [
    {
      "id": 1,
      "lat": 30.890100,
      "lon": 121.893100,
      "speed_mps": 1.2,
      "mode": "normal",
      "nav_profile": "standard"
    },
    {
      "id": 2,
      "lat": 30.890500,
      "lon": 121.893400,
      "speed_mps": 0.5,
      "mode": "hold",
      "hold_s": 30.0,
      "hold_type": "station_keep",
      "hold_radius_m": 2.5,
      "nav_profile": "cautious"
    },
    {
      "id": 3,
      "lat": 30.890700,
      "lon": 121.893200,
      "mode": "heading_hold",
      "heading_deg": 90.0,
      "hold_s": 15.0
    },
    {
      "id": 4,
      "lat": 30.890900,
      "lon": 121.893500,
      "speed_mps": 0.6,
      "mode": "orbit",
      "orbit_radius_m": 6.0,
      "orbit_dir": "cw",
      "orbit_laps": 2
    },
    {
      "id": 5,
      "lat": 30.890800,
      "lon": 121.893000,
      "mode": "rtl_point",
      "rtl_target": {"lat": 30.889900, "lon": 121.892850},
      "rtl_speed_mps": 0.8
    }
  ]
}
```

#### 顶层字段

| 字段 | 类型 | 必填 | 默认值 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | — | 固定 `"mission"` |
| `version` | int | 是 | — | 固定 `1` |
| `mission_id` | string | 是 | — | 非空字符串，长度 ≤ 64 |
| `seq` | uint64 | 是 | — | 序号；相同 `mission_id + seq` 幂等返回 ACK 不重启任务 |
| `auto_start` | bool | 否 | `true` | `true` 立即执行；`false` 进入 `READY` 等待 `start` 指令 |
| `default_speed_mps` | number/null | 否 | `null` | `null`/省略表示保持默认限速（MPPI 0.60 / 限制 0.80 m/s）；给定时作为各点缺省限速 |
| `default_hold_type` | string | 否 | `"station_keep"` | `"station_keep"`（超半径 Nav2 回位）或 `"drift"`（静止漂移） |
| `default_hold_radius_m` | number | 否 | `2.5` | 默认回位触发半径，范围 `[0.5, 50.0]` m |
| `default_nav_profile` | string | 否 | `"standard"` | `"standard"`（MPPI + HybridAStar）或 `"cautious"`（RPP + GridAStar2D） |
| `repeat_count` | int | 否 | `1` | 执行次数；`0` 表示无限循环，`1..1000` 表示指定次数 |
| `loop_mode` | string | 否 | `"none"` | `"none"` / `"cycle"`（首尾闭环）/ `"ping_pong"`（折返巡逻）；`repeat_count != 1` 且省略时默认 `"cycle"` |
| `on_complete` | string | 否 | `"idle"` | 完成后动作：`"idle"` / `"hold"` / `"rtl_home"` / `"rtl_point"` / `"backtrack_rtl"` |
| `rtl_target` | object | 条件 | — | `{"lat": double, "lon": double}`；`on_complete == "rtl_point"` 时必填 |
| `waypoints` | array | 是 | — | 1 到 200 个航点对象；整包原子校验，任一错误均拒收且不影响正在执行的任务 |

#### 航点字段

| 字段 | 类型 | 必填 | 默认值 | 说明 |
| --- | --- | --- | --- | --- |
| `id` | int | 否 | 1-based 序号 | 上位机航点编号 |
| `lat`, `lon` | number | 是 | — | WGS84 经纬度，有限值，不可为 `(0, 0)`；投影后须在地理围栏内 |
| `speed_mps` | number/null | 否 | 继承顶层 | 驶向该点的最高限速（m/s）。未指定时按系统默认；指定时允许超过 `0.80 m/s`，三层速度链同步放行；低于 `v_min (0.20)` 或高于安全上限（默认 `2.80`，≤ `safety.max_speed_mps = 3.0`）自动钳位并在 ACK 告警；`<= 0` 或非有限值整包拒收 |
| `mode` | string | 否 | `"normal"` | 见第 3 节；省略 `mode` 但 `hold_s > 0` 时自动视为 `"hold"` |
| `nav_profile` | string | 否 | 继承顶层 | `"standard"` 或 `"cautious"`；`cautious` 保持保守 RPP 控制器限速 |
| `hold_s` | number | 否 | `0.0` | 到达后停留时长（s），范围 `[0, 3600]`；`hold`/`heading_hold` 下 `0` 表示无限期等待 `resume`；`normal` 下必须为 `0` |
| `hold_type` | string | 否 | 继承顶层 | `"station_keep"` 或 `"drift"` |
| `hold_radius_m` | number | 否 | 继承顶层 | 越界回位半径（m），默认 `2.5` |
| `heading_deg` | number | 条件 | — | `mode == "heading_hold"` 时必填；地理真北顺时针航向角（度，北=0，东=90，南=180，西=270） |
| `orbit_radius_m` | number | 条件 | — | `mode == "orbit"` 时必填，范围 `[4.0, 100.0]` m（圆周整体须在围栏内） |
| `orbit_dir` | string | 否 | `"cw"` | `"cw"`（顺时针）或 `"ccw"`（逆时针） |
| `orbit_laps` | int | 否 | `0` | 盘旋圈数；与 `orbit_s` 均为 `0` 时无限盘旋直至指令退出 |
| `orbit_s` | number | 否 | `0.0` | 盘旋时长（s），范围 `[0, 3600]` |
| `rtl_target` | object | 条件 | 继承顶层 | `mode == "rtl_point"` 时必填（可继承顶层 `rtl_target`） |
| `rtl_speed_mps` | number/null | 否 | 继承点限速 | 返航段限速（m/s），校验/钳位规则同 `speed_mps` |

### 2.2 运行时指令（`type: "command"`）

```json
{
  "type": "command",
  "version": 1,
  "seq": 13,
  "mission_id": "20261207-001",
  "command": "rtl_point",
  "rtl_target": {"lat": 30.889900, "lon": 121.892850},
  "speed_mps": 0.8
}
```

| `command` | 说明 |
| --- | --- |
| `start` | 启动处于 `READY` 状态的任务 |
| `pause` | 取消当前 Nav2 目标、保留进度，原地进入暂停停留 |
| `resume` | 从当前位置继续执行未完成任务（在 `PAUSED` 或无限期 `HOLDING` 时有效） |
| `skip` | 跳过当前航点，或提前结束当前停留/盘旋进入下一点 |
| `rtl_home` | 立即取消当前航段，通过 Nav2 返回飞控记录的 `home_position` |
| `rtl_point` | 立即取消当前航段，通过 Nav2 返回本指令中的 `rtl_target`（必填） |
| `backtrack_rtl` | 立即取消当前航段，沿已记录轨迹逆序原路返回 `home_position` |
| `abort` | 取消 Nav2 目标、恢复默认限速、清空任务进入 `IDLE` |
| `estop` | 软件急停：取消目标、归零限速并锁定状态，拒绝后续任务直到 `clear_estop` |
| `clear_estop` | 解除软件急停锁定，返回 `IDLE` |

### 2.3 应用层心跳（`type: "ping"`）

```json
{"type": "ping", "version": 1, "seq": 14}
```

船端回复 `{"type": "pong", "version": 1, "seq": 14}`。

## 3. 模式语义摘要

1. **`normal`**：连续通过航点，打包为 `NavigateThroughPoses` 航段，段内按剩余点数切换下一点限速与 `nav_profile`。
2. **`hold`**：航段在此终止。到达后停留 `hold_s`；`station_keep` 模式下距目标超过 `hold_radius_m`（默认 `2.5 m`）触发 Nav2 `NavigateToPose`（配 `hold_goal_checker`, `1.0 m`）回位。
3. **`rtl_home`**：到达该点后（或任务完成/实时指令触发），使用 `/mavros/home_position/home` 自主规划返航；若飞控尚未上报有效 home 则拒收并报错 `home_position_unavailable`。
4. **`rtl_point`**：使用指定 `rtl_target` 自主规划返航。
5. **`heading_hold`**：到达后调用 Nav2 `Spin` 原地转向至 `heading_deg`（真北顺时针换算为 ENU yaw），对准后进入 `hold_s` 停留。
6. **巡逻循环（`repeat_count` + `loop_mode`）**：支持闭环（`cycle`）与折返（`ping_pong`）重复执行航点序列。
7. **`nav_profile`**：通过 `/controller_selector` 与 `/planner_selector` 在 `standard`（MPPI + HybridAStar）与 `cautious`（RPP + GridAStar2D）间切换。
8. **`orbit`**：绕圆心生成 12 点闭环切向航点段持续低速盘旋；达到 `orbit_laps` 或 `orbit_s` 后进入下一点。
9. **`backtrack_rtl`**：按航行中记录的历史安全点逆序通过 Nav2 原路返回 home（适配 120 m 滚动全局代价地图）。

## 4. 下行消息

### 4.1 指令/任务回执（`type: "ack"`）

```json
{
  "type": "ack",
  "version": 1,
  "seq": 12,
  "mission_id": "20261207-001",
  "result": "accepted_with_warnings",
  "warnings": [
    {"index": 0, "field": "speed_mps", "requested": 3.5, "applied": 2.8, "reason": "clamped_to_max"}
  ],
  "errors": []
}
```

`result` 取值为 `"accepted"`、`"accepted_with_warnings"`、`"rejected"`。

### 4.2 状态广播（`type: "status"`）

1 Hz 定时发送，状态变更时立即发送；同时发布到 ROS 话题 `/usv/mission_adapter/status` 与 `/usv/mission/status`。

```json
{
  "type": "status",
  "version": 1,
  "state": "NAVIGATING",
  "source": "json",
  "mission_id": "20261207-001",
  "revision": 3,
  "waypoint_count": 5,
  "current_index": 1,
  "current_waypoint_id": 2,
  "current_mode": "hold",
  "nav_profile": "cautious",
  "hold_remaining_s": 0.0,
  "hold_distance_m": 0.0,
  "orbit_lap": 0,
  "loop_iteration": 1,
  "speed_limit_mps": 0.5,
  "home_available": true,
  "estop_active": false,
  "fcu_bridge_state": "ACTIVE",
  "error": "",
  "goal_revision": 3,
  "goals_sent": 1,
  "goals_accepted": 1,
  "goals_canceled": 0,
  "clears_sent": 0
}
```

### 4.3 实时遥测广播（`type: "telemetry"`）

默认以 5 Hz（`telemetry_rate_hz` 可配 `0.5..20.0 Hz`）广播给所有在线客户端，同时发布到 ROS 话题 `/usv/telemetry`。采用单槽最新帧覆盖发送，弱网下不挤丢 `ack`/`status`。字段详情见 [gcs_integration_api.md](gcs_integration_api.md#33-实时遥测广播type-telemetry)。

```json
{
  "type": "telemetry",
  "version": 1,
  "seq": 1024,
  "stamp_ms": 1765248601250,
  "fcu": {"connected": true, "armed": true, "mode": "GUIDED", "guided": true, "manual_input": false, "system_status": 4, "age_s": 0.12},
  "position": {"lat": 30.8899123, "lon": 121.8929456, "alt_m": 2.45, "east_m": 13.92, "north_m": 6.93, "source": "gnss", "age_s": 0.05},
  "gnss": {"fix_type": 6, "satellites": 18, "hdop": 0.65, "age_s": 0.18},
  "attitude": {"heading_deg": 84.3, "yaw_rad": 0.0995, "roll_deg": 1.2, "pitch_deg": -0.5, "age_s": 0.05},
  "velocity": {"ground_speed_mps": 0.78, "surge_mps": 0.77, "sway_mps": -0.04, "yaw_rate_radps": 0.03, "course_deg": 87.3, "age_s": 0.05},
  "battery": {"voltage_v": 26.82, "current_a": -12.4, "remaining_pct": 74.0, "cells": 7, "low_v": 25.2, "critical_v": 24.5, "age_s": 0.21},
  "home": {"available": true, "lat": 30.8898500, "lon": 121.8928000, "distance_m": 15.55},
  "safety": {"bridge_state": "ACTIVE", "reasons": [], "estop_active": false, "geofence_radius_m": 200.0}
}
```
