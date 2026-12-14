# USV 上位机（GCS）5G WebSocket 路径规划、任务控制与遥测开发文档（API v1）

> 本文为上游独立系统的协议参考。使用 lidar_project 时，请先看[本地启动说明](../../start.md)。默认只监听本机，默认控制器为 MPPI，速度上限 0.8 m/s（可选 MPC 为 1.0 m/s），绕行半径至少 7 m，禁止原地旋转。含 `heading_hold` 的示例会被拒绝。本地仍保留可选的 MAVLink 转发。

本文档面向**上位机开发工程师**（Web/Electron、Qt/C++、Python），汇总上位机对接所需的全部信息：5G WebSocket 连接与鉴权、JSON 协议字段与校验规则、全部任务/航点模式、实时控制指令、实时船艇与飞控遥测（`telemetry`）、状态机与 UI 按钮映射、错误码清单、多语言代码示例及 ROS 2 联调接口。



---

## 1. 通信架构与连接规范

### 1.1 连接端点

| 项目 | 约定值 | 说明 |
| --- | --- | --- |
| 协议 | WebSocket（RFC 6455，UTF-8 文本帧） | 原生分帧，无需粘包/拆包处理 |
| 默认监听地址 | `ws://<船端5G_IP>:8765/ws/mission` | 端口与路径可通过启动参数 `ws_port`、`ws_path` 调整 |
| 公网加密（推荐） | `wss://<域名>/ws/mission` | 船端监听明文 `ws://`，公网 5G 建议经 Nginx/FRP/云网关终止 TLS |
| 单条消息上限 | `65536` 字节（64 KiB） | 超限直接拒收 |
| 最大并发客户端 | `8` | 满载时新连接返回 HTTP `503` |
| 单客户端下行缓冲 | 控制/状态队列 `64` 条 + 遥测单槽最新覆盖 | 弱网阻塞时遥测自动覆盖旧帧，永不挤丢 `ack`/`pong`/`status` |
| 协议层心跳 | WebSocket Ping/Pong + 应用层 `ping`/`pong` | 船端自动响应 RFC 6455 Ping 帧，并支持 JSON `type: "ping"` |

### 1.2 鉴权方式

船端在部署环境中通过环境变量 `USV_MISSION_WS_TOKEN` 注入共享令牌（**严禁写入代码仓库或配置文件**）。当船端设置了令牌时，上位机在 WebSocket 握手阶段任选以下一种方式传递令牌：

1. **HTTP 请求头（Qt / C++ / Python / 后端代理推荐）**
   ```http
   Authorization: Bearer <token>
   ```
2. **URL 查询参数（浏览器原生 `new WebSocket()` 推荐）**
   ```text
   ws://<船端5G_IP>:8765/ws/mission?token=<token>
   ```

### 1.3 握手阶段 HTTP 错误码

| HTTP 状态码 | 含义 | 处理建议 |
| --- | --- | --- |
| `101 Switching Protocols` | 握手成功 | 进入收发循环 |
| `400 Bad Request` | 非 WebSocket 升级请求 | 检查客户端是否为标准 WS 协议 |
| `401 Unauthorized` | 令牌缺失或错误 | 检查令牌配置，**不要高频死循环重连** |
| `404 Not Found` | 路径错误 | 确认为 `/ws/mission` |
| `503 Service Unavailable` | 超过最大并发连接数（8） | 释放冗余连接后重试 |

---

## 2. 上行 API（上位机 → 船端）

所有上行消息均为 JSON 对象，必须包含 `type` 与 `version: 1`。共有 3 类消息：

- `type: "mission"`：一次性下发整条多模式航点任务（原子校验、原子替换）
- `type: "command"`：发送运行时控制指令（启动、暂停、恢复、跳过、返航、急停等）
- `type: "ping"`：应用层心跳探测

---

### 2.1 下发航点任务（`type: "mission"`）

#### 完整字段定义（顶层）

| 字段 | 类型 | 必填 | 默认值 | 取值范围 / 约束 | 说明 |
| --- | --- | --- | --- | --- | --- |
| `type` | `string` | 是 | — | 固定 `"mission"` | 消息类型 |
| `version` | `int` | 是 | — | 固定 `1` | 协议版本号 |
| `mission_id` | `string` | 是 | — | 非空，长度 `1..64` | 任务唯一标识（如 `"20261207-001"`） |
| `seq` | `uint64` | 是 | — | 非负整数，建议单调递增 | 请求序号；与 ACK 中的 `seq` 一一对应。**相同 `mission_id + seq` 重发视为幂等，船端只回 ACK 不重启任务** |
| `auto_start` | `bool` | 否 | `true` | `true` / `false` | `true` 上传后立即执行；`false` 停在 `READY` 状态等待 `start` 指令 |
| `default_speed_mps` | `number \| null` | 否 | `null` | `null` 或正有限数 | 全局缺省限速（m/s）。`null`/省略表示沿用船端默认限速（MPPI 0.60 / 限制 0.80 m/s） |
| `default_hold_type` | `string` | 否 | `"station_keep"` | `"station_keep"` / `"drift"` | 全局缺省停留方式 |
| `default_hold_radius_m` | `number` | 否 | `2.5` | `[0.5, 50.0]` | 全局缺省定点回位触发半径（m） |
| `default_nav_profile` | `string` | 否 | `"standard"` | `"standard"` / `"cautious"` | 全局缺省导航档位 |
| `repeat_count` | `int` | 否 | `1` | `[0, 1000]` | 巡逻循环次数：`1`=单次，`N`=执行 N 次，`0`=无限循环 |
| `loop_mode` | `string` | 否 | `"none"` | `"none"` / `"cycle"` / `"ping_pong"` | 循环方式：`cycle` 首尾闭环，`ping_pong` 折返往复。当 `repeat_count != 1` 且省略本字段时自动取 `"cycle"`；若显式填 `"none"` 会拒收 |
| `on_complete` | `string` | 否 | `"idle"` | `"idle"` / `"hold"` / `"rtl_home"` / `"rtl_point"` / `"backtrack_rtl"` | 全部航点与循环完成后的终态动作 |
| `rtl_target` | `object \| null` | 条件 | `null` | `{"lat": number, "lon": number}` | 顶层指定返航点；`on_complete == "rtl_point"` 时必填；航点 `mode == "rtl_point"` 未单独指定时自动继承 |
| `waypoints` | `array` | 是 | — | 长度 `1..200` | 航点数组（不可为空；清空任务请发 `command: "abort"`） |

#### 航点对象定义（`waypoints[i]`）

| 字段 | 类型 | 必填 | 默认值 | 取值范围 / 约束 | 说明 |
| --- | --- | --- | --- | --- | --- |
| `id` | `int64` | 否 | `i + 1` | 任意整数 | 上位机航点编号，原样反映在 `status.current_waypoint_id` |
| `lat` | `number` | 是 | — | `[-90, 90]` 有限数 | WGS84 纬度（度），不可与 `lon` 同为 `0` |
| `lon` | `number` | 是 | — | `[-180, 180]` 有限数 | WGS84 经度（度），投影到船端 `map` ENU 后须在地理围栏（默认 `200 m`）内 |
| `speed_mps` | `number \| null` | 否 | 继承 `default_speed_mps` | `null` 或 `> 0` 有限数 | **驶向该点的最高限速（m/s）**，规则见 2.2 节 |
| `mode` | `string` | 否 | `"normal"` | 见 2.3 节 7 种模式 | 到达该点后的行为模式。注：省略 `mode` 但 `hold_s > 0` 时自动按 `"hold"` 处理 |
| `nav_profile` | `string` | 否 | 继承 `default_nav_profile` | `"standard"` / `"cautious"` | 驶向该点时的控制器与规划器档位 |
| `hold_s` | `number` | 否 | `0.0` | `[0, 3600]` | 到达后停留时长（秒）。`hold`/`heading_hold` 下 `0` 表示**无限期停留**直到发 `resume` 或 `skip`；显式 `mode: "normal"` 时必须为 `0` |
| `hold_type` | `string` | 否 | 继承 `default_hold_type` | `"station_keep"` / `"drift"` | `station_keep` 漂出半径自动开回原位；`drift` 静止漂移（省电/静音采集） |
| `hold_radius_m` | `number` | 否 | 继承 `default_hold_radius_m` | `[0.5, 50.0]` | 超半径回位触发阈值（默认 `2.5 m`，回位目标容差 `1.0 m` 防振荡） |
| `heading_deg` | `number` | 条件 | — | 有限数（自动归一化到 `[0, 360)`） | `mode == "heading_hold"` 时**必填**；**地理真北顺时针航向角**（北=`0°`、东=`90°`、南=`180°`、西=`270°`） |
| `orbit_radius_m` | `number` | 条件 | — | `[4.0, 100.0]` | `mode == "orbit"` 时**必填**；圆心距围栏中心 + 半径不得超过地理围栏 |
| `orbit_dir` | `string` | 否 | `"cw"` | `"cw"` / `"ccw"` | 盘旋方向：`cw` 顺时针，`ccw` 逆时针 |
| `orbit_laps` | `int` | 否 | `0` | `[0, 1000]` | 盘旋圈数；与 `orbit_s` 均为 `0` 时无限盘旋直至指令退出 |
| `orbit_s` | `number` | 否 | `0.0` | `[0, 3600]` | 盘旋时长（秒）；与 `orbit_laps` 同时设置时先满足者结束 |
| `rtl_target` | `object` | 条件 | 继承顶层 `rtl_target` | `{"lat": number, "lon": number}` | `mode == "rtl_point"` 时必填（若顶层已提供则可省略） |
| `rtl_speed_mps` | `number \| null` | 否 | 继承点 `speed_mps` | 同 `speed_mps` | 返航段限速（m/s） |

---

### 2.2 限速规则（重要）

船端默认保持原有安全巡航参数（MPPI 期望 `0.60 m/s`、限制 `0.80 m/s`），但以下发限速为准，支持超过 `0.80 m/s`：

| 上位机下发值 | 船端实际生效行为 | ACK 反馈 |
| --- | --- | --- |
| 省略或 `null` | 不覆写限速，按系统默认（MPPI `0.60 m/s`，上限 `0.80 m/s`） | `accepted` |
| `[0.20, 2.80]`（含 `> 0.80`） | MPPI、速度平滑器、FCU 桥接**三层同步放行至该值**（仅 `standard` 档；`cautious` 档 RPP 保持保守上限 `0.60 m/s`） | `accepted` |
| `> 2.80` | 自动压到安全天花板 **`2.80 m/s`**（保护 `SafetyMonitor` 的 `3.0 m/s` 超速故障门限） | `accepted_with_warnings`（`clamped_to_max`） |
| `(0, 0.20)` | 自动压到最小可控速度 **`0.20 m/s`** | `accepted_with_warnings`（`clamped_to_min`） |
| `<= 0`、非数字、NaN/Inf | **整包拒收**，不影响当前正在执行的任务 | `rejected` |

---

### 2.3 全部 7 种航点模式 + 导航/巡逻选项

| 模式 / 选项 | 适用场景 | 船端执行逻辑 |
| --- | --- | --- |
| `normal` | 常规巡航、连续航线 | 不停船连续通过，多点合并为 `NavigateThroughPoses` 顺滑过弯，段内按剩余点数实时切下一点限速 |
| `hold` | 水质采样、定点观测、待命 | 航段在此终止。到达后停留 `hold_s`（`0`=无限期）；`station_keep` 漂出 `hold_radius_m`（默认 `2.5 m`）触发 Nav2 `NavigateToPose`（1.0 m 容差）回位；`drift` 原地漂移 |
| `heading_hold` | 靠泊对准、定向拍照/激光扫描、顶风顶流驻留 | 到达后调用 Nav2 `Spin` 原地转向至 `heading_deg`（容差 `0.15 rad ≈ 8.6°`），再进入停留；漂移回位后若航向偏移会自动重新对准 |
| `orbit` | 水面目标 360° 环视、强风流下稳定待机 | 绕目标点生成 12 点切向圆周航段循环行驶，达到 `orbit_laps` 或 `orbit_s` 后前往下一点 |
| `rtl_home` | 默认返航 | 到达该点后放弃后续点，读取飞控 `/mavros/home_position/home` 由 Nav2 自主避障返航（**不切飞控 RTL 模式**）；若 `status.home_available == false` 上传即拒收 |
| `rtl_point` | 指定返航（如备用码头/回收点） | 到达该点后由 Nav2 自主避障前往 `rtl_target` |
| `backtrack_rtl` | 窄河道、多浮标/礁石区安全返航 | 将航行中每 `5 m` 记录的历史安全轨迹逆序拼接，沿原路通过 Nav2 返回 `home`（适配 120 m 滚动全局代价地图） |
| `nav_profile` | 宽阔水域 vs 近岸/窄道 | `standard`=`FollowPath`(MPPI)+`HybridAStar`；`cautious`=`FollowPathSafe`(RPP 0.6 m/s)+`GridAStar2D` |
| `repeat_count` + `loop_mode` | 固定水域巡逻 | `cycle` 闭环循环，`ping_pong` 折返往复（端点不重复触发） |

---

### 2.4 实时控制指令（`type: "command"`）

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

| `command` | 附加字段 | 行为说明 |
| --- | --- | --- |
| `start` | 无 | 启动 `auto_start: false` 上传后处于 `READY` 状态的任务 |
| `pause` | 无 | 取消当前 Nav2 目标、保留航点与停留剩余时间，切入 `PAUSED`（桥接保持 `STANDBY + mission_hold`） |
| `resume` | 无 | 从当前位置继续 `PAUSED` 的任务；或在无限期 `HOLDING`（`hold_s=0`）时放行去下一点 |
| `skip` | 无 | 跳过当前航点，或提前结束当前停留/盘旋，直接前往下一点 |
| `rtl_home` | `speed_mps`（可选） | 立即中断当前任务并自主避障返回飞控 `home` 点 |
| `rtl_point` | `rtl_target`（**必填**），`speed_mps`（可选） | 立即中断当前任务并自主避障前往指定坐标 |
| `backtrack_rtl` | `speed_mps`（可选） | 立即中断当前任务并沿历史轨迹逆序原路返回 `home` 点 |
| `abort` | 无 | 取消 Nav2 目标、恢复默认限速、清空任务，进入 `CLEARED` |
| `estop` | 无 | **软件急停**：立即清空所有 Nav2 目标并锁定为 `ESTOP`，拒收一切新任务与指令直至 `clear_estop` |
| `clear_estop` | 无 | 解除软件急停锁定，返回 `WAITING_MISSION` |

> 安全提示：当船端操作员通过遥控器将飞控切离 `GUIDED`/`MANUAL`、上锁，或触发地理围栏/临界低电/超速故障时，任务适配器会自动将正在执行的任务转为 `PAUSED`；故障排除并切回模式后，需上位机显式下发 `resume` 才会继续航行，不会意外自动窜船。

---

### 2.5 应用层心跳（`type: "ping"`）

上行：
```json
{"type": "ping", "version": 1, "seq": 100}
```
下行：
```json
{"type": "pong", "version": 1, "seq": 100}
```

---

## 3. 下行 API（船端 → 上位机）

### 3.1 回执消息（`type: "ack"`）

每收到一条 `mission` 或 `command`，船端单播回复给发送该消息的客户端：

```json
{
  "type": "ack",
  "version": 1,
  "seq": 12,
  "mission_id": "20261207-001",
  "result": "accepted_with_warnings",
  "warnings": [
    {
      "index": 0,
      "field": "speed_mps",
      "requested": 3.5,
      "applied": 2.8,
      "reason": "clamped_to_max"
    }
  ],
  "errors": []
}
```

| 字段 | 说明 |
| --- | --- |
| `result` | `"accepted"`（完全通过）、`"accepted_with_warnings"`（通过但有字段被钳位，上位机应弹提示）、`"rejected"`（整包拒收，当前任务不受影响） |
| `warnings[].index` / `errors[].index` | `-1` 表示顶层字段错误；`>= 0` 表示对应 `waypoints[index]` 的 0-based 下标 |
| `field` | 出错/告警的字段名（如 `"speed_mps"`、`"rtl_target"`、`"orbit_radius_m"`、`"home"`、`"estop"`） |
| `reason` | 机器可读或英文说明（见第 5 节） |

---

### 3.2 实时状态广播（`type: "status"`）

船端以 **1 Hz 定时广播**给所有在线客户端，且在状态、航点下标或版本号变化时**立即推送**：

```json
{
  "type": "status",
  "version": 1,
  "state": "HOLDING",
  "source": "json",
  "mission_id": "20261207-001",
  "revision": 3,
  "waypoint_count": 5,
  "current_index": 1,
  "current_waypoint_id": 2,
  "current_mode": "hold",
  "nav_profile": "cautious",
  "hold_remaining_s": 18.4,
  "hold_distance_m": 0.62,
  "orbit_lap": 0,
  "loop_iteration": 1,
  "speed_limit_mps": null,
  "home_available": true,
  "estop_active": false,
  "fcu_bridge_state": "STANDBY",
  "error": "",
  "goal_revision": 3,
  "goals_sent": 2,
  "goals_accepted": 2,
  "goals_canceled": 0,
  "clears_sent": 0
}
```

#### 状态枚举（`state`）与上位机 UI 按钮联动建议

| `state` | 含义 | 上位机建议展示 | 允许的按钮 |
| --- | --- | --- | --- |
| `WAITING_MISSION` | 空闲，等待上传任务 | 待机（无任务） | 上传任务、实时返航、急停 |
| `WAITING_ORIGIN` | 任务已收，等待飞控 GPS 原点 | 等待定位原点 | 中止、急停 |
| `WAITING_NAV2` | 等待 Nav2 动作服务就绪 | 等待导航栈 | 中止、急停 |
| `READY` | 已就绪（`auto_start: false`） | 已加载，待启动 | **启动(`start`)**、中止、急停 |
| `SENDING` / `CANCELING` | 正在与 Nav2 交互切换目标 | 切换中 | 急停 |
| `NAVIGATING` | 正常沿航段导航 | 航行中 | 暂停、跳过、三种返航、热替换任务、中止、急停 |
| `SPINNING` | `heading_hold` 原地转向对准航向 | 转向对准中 | 暂停、跳过、返航、中止、急停 |
| `HOLDING` | 到达后停留计时/待命 | 停留中（显示 `hold_remaining_s` 与 `hold_distance_m`） | 暂停、**恢复(`resume`，`hold_s=0` 时放行)**、跳过、返航、中止、急停 |
| `HOLD_RETURNING` | 漂出 `hold_radius_m` 正在回位 | 越界回位中 | 暂停、跳过、返航、中止、急停 |
| `ORBITING` | 绕点盘旋中（显示 `orbit_lap`） | 盘旋中 | 暂停、跳过、返航、中止、急停 |
| `RETURNING` | 正在返航（`rtl_home`/`rtl_point`/`backtrack_rtl`） | 返航中 | 暂停、中止、急停 |
| `PAUSED` | 任务已暂停（保留进度） | 已暂停 | **恢复(`resume`)**、跳过、返航、中止、急停 |
| `SUCCEEDED` | 任务或返航顺利完成 | 已完成 | 上传新任务、实时返航、急停 |
| `CLEARED` | 任务已清空/中止 | 已清空 | 上传新任务、实时返航、急停 |
| `REJECTED` | Nav2 暂拒目标（自动重试中） | 重试中 | 中止、急停 |
| `FAILED` | 任务异常终止（看 `error` 字段） | 失败告警 | 上传新任务、中止、急停 |
| `ESTOP` | 软件急停锁定 | **红底急停锁定** | 仅允许 **解除急停(`clear_estop`)** |

> UI 额外联动建议：
> - 当 `home_available == false` 时，将“默认返航(`rtl_home`)”置灰并提示“等待飞控上报 Home 点”；
> - 当 `fcu_bridge_state == "FAILSAFE"` 时，在顶部弹出醒目安全告警横幅（详细原因可直接读取 `telemetry.safety.reasons` 或本地 `/usv/fcu_bridge/status`）。

---

### 3.3 实时遥测广播（`type: "telemetry"`）

船端默认以 **5 Hz**（可通过 `telemetry_rate_hz` 在 `0.5..20.0 Hz` 配置，`0.0` 关闭）向所有已鉴权客户端广播综合遥测，取代原有的 MAVROS UDP 通道。在 5G 弱网下采用“控制队列优先 + 单槽最新遥测覆盖”策略，保证遥测不会挤掉 `ack`/`status`，且网络恢复后立即推送最新船位。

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

#### 遥测字段说明（所有缺失、超时或传感器未提供的数值均为 `null`）

| 分组 | 字段 | 单位 / 约定 | 说明 |
| --- | --- | --- | --- |
| 顶层 | `seq` / `stamp_ms` | 递增序号 / Unix ms | 船端广播序号与系统时间戳（用于上位机绘图与丢包检测） |
| `fcu` | `connected` / `armed` / `mode` / `guided` / `manual_input` / `system_status` / `age_s` | `bool` / `string` / `s` | 来自 `/mavros/state`；`mode` 如 `"GUIDED"`、`"MANUAL"`、`"HOLD"`；未收到状态时 `age_s` 为 `null` |
| `position` | `lat` / `lon` / `alt_m` / `east_m` / `north_m` / `source` / `age_s` | WGS84 度 / m / ENU m | 优先取 `/mavros/global_position/global`（`source: "gnss"`）；GNSS 缺失或超时（默认 `3.0 s`）时自动由 `gp_origin` + `map` ENU 反投影回退（`source: "local_projected"`）；均不可用时 `source: "none"` |
| `gnss` | `fix_type` / `satellites` / `hdop` / `age_s` | 枚举 / 颗 / 无量纲 | 来自 `/mavros/gpsstatus/gps1/raw`；`fix_type`: `0`=无GPS、`1`=无定位、`2`=2D、`3`=3D、`4`=DGPS、`5`=RTK Float、`6`=RTK Fixed |
| `attitude` | `heading_deg` / `yaw_rad` / `roll_deg` / `pitch_deg` / `age_s` | 度 / rad | 来自 `/odom`（`map` ENU）。`heading_deg ∈ [0, 360)` 为**地理真北顺时针航向**（北=0°、东=90°、南=180°、西=270°），与上行 `heading_hold` 定义严格一致 |
| `velocity` | `ground_speed_mps` / `surge_mps` / `sway_mps` / `yaw_rate_radps` / `course_deg` / `age_s` | m/s / rad/s / 度 | 来自 `/odom`（`child_frame_id=base_link` FLU）：`surge_mps` 为艇体前向速度，`sway_mps` 为左向侧移速度，`yaw_rate_radps` 为左转为正角速度；`course_deg` 在对地速度 `> 0.05 m/s` 时给出真北顺时针航迹角，低速时为 `null` |
| `battery` | `voltage_v` / `current_a` / `remaining_pct` / `cells` / `low_v` / `critical_v` / `age_s` | V / A / % / 节 | 7S LiPo 电池（取消外置 WeAct 电流计，由飞控电流板经 `/mavros/battery` 统一监测整船电压与整船电流；自动过滤 MAVLink `65.535 V` 无效占位值；飞控未报百分比时按 7S `24.5–29.0 V` 线性估算；下发 `low_v=25.2`/`critical_v=24.5` 供 UI 直接着色） |
| `home` | `available` / `lat` / `lon` / `distance_m` | `bool` / WGS84 / m | 来自 `/mavros/home_position/home` 与桥接距离（便于上位机绘制 Home 图标与围栏半径） |
| `safety` | `bridge_state` / `reasons` / `estop_active` / `geofence_radius_m` | 枚举 / 数组 / m | 汇总 `/usv/fcu_bridge/status` 告警原因（如 `low_battery`、`critical_battery`、`geofence_breach`、`fcu_mode_mismatch`、`odom_timeout`）、软件急停状态与地理围栏半径 |

> 上位机断流检测建议：检查各分组的 `age_s`（例如 `fcu.age_s > 3.0` 或 `position.age_s > 1.5`）及整体 WebSocket 心跳超时，触发灰显或离线告警。

---

## 4. 典型任务 JSON 模板

### 4.1 最小常规任务（全用默认速度）
```json
{
  "type": "mission",
  "version": 1,
  "mission_id": "basic-001",
  "seq": 1,
  "waypoints": [
    {"lat": 30.89010, "lon": 121.89300},
    {"lat": 30.89030, "lon": 121.89320}
  ]
}
```

### 4.2 综合多模式任务（高速段 + 谨慎定点停留 + 定艏向 + 盘旋 + 原路返航）
```json
{
  "type": "mission",
  "version": 1,
  "mission_id": "survey-20261207-01",
  "seq": 2,
  "auto_start": true,
  "default_speed_mps": null,
  "default_hold_type": "station_keep",
  "default_hold_radius_m": 2.5,
  "on_complete": "idle",
  "waypoints": [
    {"id": 1, "lat": 30.89005, "lon": 121.89295, "speed_mps": 1.5, "mode": "normal", "nav_profile": "standard"},
    {"id": 2, "lat": 30.89020, "lon": 121.89310, "speed_mps": 0.5, "mode": "hold", "hold_s": 30, "hold_type": "station_keep", "hold_radius_m": 2.5, "nav_profile": "cautious"},
    {"id": 3, "lat": 30.89030, "lon": 121.89320, "mode": "heading_hold", "heading_deg": 90.0, "hold_s": 15},
    {"id": 4, "lat": 30.89040, "lon": 121.89330, "speed_mps": 0.6, "mode": "orbit", "orbit_radius_m": 6.0, "orbit_dir": "cw", "orbit_laps": 2},
    {"id": 5, "lat": 30.89035, "lon": 121.89310, "speed_mps": 0.8, "mode": "backtrack_rtl"}
  ]
}
```

### 4.3 折返巡逻 + 完成后指定返航点
```json
{
  "type": "mission",
  "version": 1,
  "mission_id": "patrol-001",
  "seq": 3,
  "repeat_count": 3,
  "loop_mode": "ping_pong",
  "on_complete": "rtl_point",
  "rtl_target": {"lat": 30.88990, "lon": 121.89285},
  "waypoints": [
    {"id": 1, "lat": 30.89000, "lon": 121.89290, "speed_mps": 0.8},
    {"id": 2, "lat": 30.89020, "lon": 121.89310, "speed_mps": 0.8},
    {"id": 3, "lat": 30.89040, "lon": 121.89330, "speed_mps": 0.8}
  ]
}
```

---

## 5. 常见告警与错误原因速查

| 类型 | `field` | `reason` | 原因与处理 |
| --- | --- | --- | --- |
| Warning | `speed_mps` / `default_speed_mps` / `rtl_speed_mps` | `clamped_to_max` | 超过安全上限 `2.80 m/s`，已压至 `2.80 m/s` 执行 |
| Warning | 同上 | `clamped_to_min` | 低于最小可控速 `0.20 m/s`，已抬至 `0.20 m/s` 执行 |
| Error | `payload` | `exceeds max_payload_bytes` / `invalid JSON object` | 单包超过 64 KiB 或 JSON 语法非法 |
| Error | `version` | `must be integer 1` | 协议版本不匹配 |
| Error | `waypoints` | `must not be empty; use abort command to clear` | 清空任务请发 `command: "abort"` |
| Error | `point` / `orbit_radius_m` / `rtl_target` | `exceeds geofence radius (...)` | 航点/盘旋外缘/返航点超出 200 m 地理围栏 |
| Error | `heading_deg` | `required for heading_hold mode` | `heading_hold` 未填真北航向角 |
| Error | `orbit_radius_m` | `required for orbit mode` / `out of allowed orbit radius range` | `orbit` 半径必填且须在 `[4.0, 100.0]` m |
| Error | `rtl_target` | `required for rtl_point mode` | `rtl_point` 未给出返航目标点 |
| Error | `home` | `home_position_unavailable` | 飞控尚未上报 Home 点，无法执行 `rtl_home` |
| Error | `estop` | `estop_active; send clear_estop first` | 处于软件急停锁定态，须先发 `clear_estop` |

---

## 6. 多语言上位机接入示例

### 6.1 Web / Electron（JavaScript / TypeScript）

```javascript
class UsvMissionClient {
  constructor(host, token, onStatus, onTelemetry) {
    this.url = `ws://${host}:8765/ws/mission?token=${encodeURIComponent(token)}`;
    this.onStatus = onStatus;
    this.onTelemetry = onTelemetry;
    this.seq = 1;
    this.pendingAcks = new Map();
    this.connect();
  }

  connect() {
    this.ws = new WebSocket(this.url);
    this.ws.onmessage = (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.type === 'ack' || msg.type === 'pong') {
        const resolver = this.pendingAcks.get(msg.seq);
        if (resolver) {
          this.pendingAcks.delete(msg.seq);
          resolver(msg);
        }
      } else if (msg.type === 'status' && this.onStatus) {
        this.onStatus(msg);
      } else if (msg.type === 'telemetry' && this.onTelemetry) {
        this.onTelemetry(msg);
      }
    };
    this.ws.onclose = () => setTimeout(() => this.connect(), 2000);
  }

  sendWithAck(payload, timeoutMs = 5000) {
    const seq = payload.seq ?? this.seq++;
    const body = { version: 1, seq, ...payload };
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this.pendingAcks.delete(seq);
        reject(new Error(`ACK timeout seq=${seq}`));
      }, timeoutMs);
      this.pendingAcks.set(seq, (ack) => {
        clearTimeout(timer);
        resolve(ack);
      });
      this.ws.send(JSON.stringify(body));
    });
  }

  uploadMission(mission) {
    return this.sendWithAck({ type: 'mission', ...mission });
  }

  sendCommand(command, extra = {}) {
    return this.sendWithAck({ type: 'command', command, ...extra });
  }
}
```

### 6.2 Qt / C++（`QWebSocket`）

```cpp
QNetworkRequest req(QUrl("ws://<船端5G_IP>:8765/ws/mission"));
req.setRawHeader("Authorization", QByteArray("Bearer ") + token.toUtf8());
ws->open(req);

// 发送任务或指令（UTF-8 JSON 文本帧）
ws->sendTextMessage(QString::fromUtf8(QJsonDocument(obj).toJson(QJsonDocument::Compact)));
```

### 6.3 Python（直接复用仓库自带零依赖客户端）

仓库已内置 [scripts/gcs_ws_mission.py](file:///home/trevor/usv_nav2_ws/scripts/gcs_ws_mission.py)，支持命令行测试与作为模块导入 `SimpleWsClient`：

```bash
export USV_MISSION_WS_TOKEN="<部署环境共享令牌>"

# 仅监听 5 Hz 实时遥测流
/usr/bin/python3 scripts/gcs_ws_mission.py \
  --url ws://<船端5G_IP>:8765/ws/mission --watch --watch-filter telemetry

# 下发任务并实时监听状态与遥测
/usr/bin/python3 scripts/gcs_ws_mission.py \
  --url ws://<船端5G_IP>:8765/ws/mission \
  --mission-file my_mission.json --watch

# 发送实时指令（暂停 / 恢复 / 默认返航 / 指定返航 / 急停）
/usr/bin/python3 scripts/gcs_ws_mission.py --url ws://<船端5G_IP>:8765/ws/mission --command pause
/usr/bin/python3 scripts/gcs_ws_mission.py --url ws://<船端5G_IP>:8765/ws/mission --command resume
/usr/bin/python3 scripts/gcs_ws_mission.py --url ws://<船端5G_IP>:8765/ws/mission --command rtl_home
/usr/bin/python3 scripts/gcs_ws_mission.py --url ws://<船端5G_IP>:8765/ws/mission \
  --command rtl_point --rtl-lat 30.88990 --rtl-lon 121.89285 --speed 0.8
/usr/bin/python3 scripts/gcs_ws_mission.py --url ws://<船端5G_IP>:8765/ws/mission --command estop
```

---

## 7. ROS 2 本地调试与船端启动参数参考

如需在船端本机或同网段 ROS 2 中调试，除 WebSocket 外还暴露以下标准 ROS 2 接口：

| 类型 | 名称 | 消息 / 服务类型 | 说明 |
| --- | --- | --- | --- |
| Service | `/mission_adapter/submit_json` | `usv_mission_adapter/srv/SubmitMissionJson` | 同步提交 JSON（请求 `json_payload`，返回 `accepted` + `ack_json`） |
| Topic | `/usv/mission/status` | `usv_mission_adapter/msg/MissionStatus` | 结构化任务状态（`TRANSIENT_LOCAL`） |
| Topic | `/usv/mission_adapter/status` | `std_msgs/msg/String` | 与 WebSocket `status` 完全一致的 JSON 字符串 |
| Topic | `/usv/telemetry` | `std_msgs/msg/String` | 与 WebSocket `telemetry` 完全一致的 JSON 字符串（默认 5 Hz） |
| Topic | `/usv/mission/waypoints_local` | `nav_msgs/msg/Path` | 投影后的 `map` ENU 局部航点路径（RViz 可视化用） |
| Topic | `/usv/fcu_bridge/status` | `std_msgs/msg/String` | 飞控桥接安全状态（`ACTIVE`/`STANDBY`/`FAILSAFE` 与 `reasons`） |

船端启动示例（参见 [real_orin.launch.py](file:///home/trevor/usv_nav2_ws/src/usv_nav2_bringup/launch/real_orin.launch.py) 与 [mission_params.yaml](file:///home/trevor/usv_nav2_ws/src/usv_nav2_bringup/config/mission_params.yaml)）：

```bash
export USV_MISSION_WS_TOKEN="<部署环境共享令牌>"
ros2 launch usv_nav2_bringup real_orin.launch.py \
  mission_source:=both \
  enable_ws_gateway:=true \
  ws_bind_address:=0.0.0.0 \
  ws_port:=8765 \
  enable_telemetry:=true \
  telemetry_rate_hz:=5.0
```

> 兼容说明：`mission_source:=both` 同时支持 5G WebSocket JSON 与旧数传 Mission Planner MAVLink 航点；若现场只允许 5G JSON 下发，可改为 `mission_source:=json`。
