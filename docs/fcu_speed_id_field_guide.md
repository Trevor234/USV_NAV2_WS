# 实船飞控速度环与控制器动力学参数辨识试验指导

本文档用于指导下次下水试验时，按 **先标定飞控内环、再辨识闭环动力学、最后回填 MPPI 参数** 的顺序，系统化完成 ArduRover 4.7.3 速度环参数整定及 USV 运动模型参数（`tau_u`、`delay_u`、`tau_r`、`delay_r`、侧滑系数 $k_\beta$）的实测辨识。

- **基准飞控备份**：[fcu_params_AET-H743-AIR-PRO_4.7.3_7s25v2_20261210_163751.param](../backups/fcu_params_AET-H743-AIR-PRO_4.7.3_7s25v2_20261210_163751.param)（历史备份只读留档，勿覆盖）
- **本次飞控增量补丁**：[fcu_params_speed_loop_patch_20261221.param](../backups/fcu_params_speed_loop_patch_20261221.param)

---

## 1. 下水前必检与参数写入

### 1.1 机械、动力与安全红线（开始前必签）

- [ ] **双桨物理清障与空载核对**：2026-12-21 大湖试验 `15:33:08` 出现左桨（`SERVO1` / `ESC0`）严重缠绕，下水前必须彻底清理双侧螺旋桨、导流罩及轴系，确认无水草/渔线/擦碰；浅水试推确认 `1650 µs` 同油门下左右 ESC 电流对称（$|I_L - I_R| < 1.5\text{ A}$）。
- [ ] **电池与接头检查**：记录满电静置电压（建议 7S ≥ 27.5 V），检查动力 XT 接头与电源电流板接线无松动。
- [ ] **水面水平校准（强烈建议顺带完成）**：2026-12-21 实测静止俯仰角恒为 `-8° ~ -10°`，影响后续 LiDAR `base_stabilized` 水面滤波；船浮于静水配平状态时在 Mission Planner 执行一次 **Accel Level Calibration**（或核实 `AHRS_TRIM_Y`）。
- [ ] **飞控全量备份**：修改任何参数前，先在 Mission Planner 中 `Save to File` 备份当前飞控全量参数（命名含当日时间戳）。
- [ ] **安全契约红线**：始终保持 `auto_arm=false`、`auto_mode_switch=false`、`failsafe_mode="report"`；遥控器随时可切回 `HOLD` / `MANUAL` 接管；试验水域保证前方至少 **60–80 m** 无障碍直线航道。

### 1.2 导入飞控速度环补丁（仅修改以下 7 项）

在 Mission Planner（`Config → Full Parameter List → Compare Params` 加载 [fcu_params_speed_loop_patch_20261221.param](../backups/fcu_params_speed_loop_patch_20261221.param)）中核对并写入：

| 参数 | 原值 | 补丁初值 | 调参范围 | 作用与依据 |
| :-- | :-- | :-- | :-- | :-- |
| `CRUISE_SPEED` | `10` | **`1.5`** | `1.5` | 实船中高速巡航前馈基准（m/s）；配合 `SPEED_MAX=0` 推算最大速度 `1.5/0.43=3.49 m/s`，**不会限制** `1.6–2.0 m/s` 的 GUIDED 指令 |
| `CRUISE_THROTTLE` | `35` | **`43`** | `42`–`45` | 2026-12-21 实测 `1.49 m/s` 稳态油门 `43.1%–43.3%`（27.1 V）、低电大湖 `46.8%`（26.3 V）；斜率 `28.7%/(m/s)`，将前馈精度由 12% 提升至 >90% |
| `ATC_SPEED_FF` | `0` | **`0`** | 保持 `0` | ArduRover 中 `throttle_base = v_des * (CRUISE_THROTTLE / CRUISE_SPEED)` 已提供前馈，`ATC_SPEED_FF` 须保持 `0` 避免双重叠加 |
| `ATC_SPEED_P` | `0.15` | **`0.25`** | `0.20`–`0.35` | 提高动态跟踪带宽，缩短加速/减速过渡时间 |
| `ATC_SPEED_I` | `0.15` | **`0.15`** | `0.15`–`0.20` | 前馈到位后仅补 3%–8% 风流与压降稳态残差，初值先保持 `0.15` 便于单变量 A/B 对比 |
| `ATC_SPEED_IMAX` | `0.8` | **`0.5`** | `0.4`–`0.6` | 防止缠绕或顶岸时积分饱和（windup）导致解脱后突然窜船 |
| `WP_SPEED` | `8` | **`1.5`** | `1.5`–`2.0` | 安全兜底：防止误切 `AUTO`/`RTL` 时以 8 m/s 狂飙 |

> [!NOTE]
> `CRUISE_SPEED` 改为 `1.5` 后，若遥控器切入 `CRUISE` 或 `STEERING` 模式，满杆对应目标航速变为 `1.5 m/s`（比原 `10 m/s` 更安全）；`MANUAL` 仍为纯手动油门，`GUIDED` 仍可按上位机指令跑到 `2.0+ m/s`。

### 1.3 启动全栈并确认录包

启动实船栈与自动录包（默认已启用 `trial_profile:=lake_trials`、`/mavros/estimator_status` 桥接与 `PropulsionHealthMonitor`）：

```bash
cd /home/trevor/usv_nav2_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
# 确认 rosbag 录包开启（包含 /odom, /mavros/setpoint_velocity/cmd_vel, /mavros/rc/out,
# /mavros/esc_telemetry/telemetry, /mavros/battery, /mavros/estimator_status, /mppi/status）
```

开始试验前，确认 `/mavros/gpsstatus/gps1/raw` 达到 **RTK Fixed (`fix_type=6`)**、`/usv/fcu_bridge/status` 正常且 `propulsion.state == "normal"`。

---

## 2. 实船分阶段参数辨识试验协议（总计约 25–30 分钟）

> **统一原则**：所有直线辨识必须 **顺风/逆风（或往返）双向各跑 1 次**，上岸拟合时取双向平均以消除风流偏置；每组试验之间在 `HOLD` 下停稳 5 s 作为清晰分段标记。

### 实验 A：稳态油门–航速静特性标定（标定 `CRUISE_THROTTLE` 与 `MOT_THST_EXPO`）

**目的**：校验 `CRUISE_THROTTLE = 43` 在当日载重、水温与电池电压下的真实稳态油门曲线，确认是否需要微调 `CRUISE_THROTTLE` 或引入 `MOT_THST_EXPO`。

1. **航线与模式**：开阔水域找 60 m 直线，切入 `GUIDED`（或下发无弯道直线航线，通过 `speed_limit_override` 依次设置目标速度；也可用命令行在确认安全时由任务/测试脚本下发定速直线段）。
2. **测试档位**（每档双向往返各保持 **稳态至少 10 s**）：
   - `A1`：`0.60 m/s`（低速基准，检查是否因前馈偏高出现速度超调或油门抖动）
   - `A2`：`1.00 m/s`（中低速过渡）
   - `A3`：`1.50 m/s`（`CRUISE_SPEED` 标定点）
   - `A4`：`1.90 m/s`（大湖高速巡航上限）
3. **现场观察与即时微调**：
   - 若 `A3 (1.50 m/s)` 双向平均稳态 PWM 换算油门 `(0.5*(ch1+ch3)-1500)/5` 与 `43%` 偏差超过 `±3%`，现场将 `CRUISE_THROTTLE` 修正为实测双向平均值（整数）再进入实验 B。
   - 同步观察 `A1 (0.60 m/s)`：若刚起速时冲高超过 `0.75 m/s` 后回落明显，记录现象，留待实验 B 末评估 `MOT_THST_EXPO = 0.15~0.20`。

---

### 实验 B：纵向速度阶跃与斜坡响应辨识（整定 `ATC_SPEED_P/I` + 辨识 `tau_u` / `delay_u`）

**目的**：直接激励速度环动态，整定 `ATC_SPEED_P` / `ATC_SPEED_I`，并获取回填到 `usv_vehicle_params.yaml` 的新 `tau_u` 与纯延时 `delay_u`。

1. **工况设置**：为避免上游 `velocity_smoother` 把阶跃抹得太缓，建议跑两组激励：
   - **B-Ramp（常规导航斜坡）**：保持当前 `ax_max_cmd = 0.35, ax_min_cmd = -0.45`，在 80 m 直线航段上依次切换目标速度：`0.5 → 1.5 → 0.5 → 1.9 → 0.5 m/s`，每档保持 **10 s**，往返各 1 轮。
   - **B-Step（快速阶跃，用于精确辨识飞控内环 $\tau_u$）**：在确认前方 80 m 完全无障碍、遥控器手指搭在 `HOLD` 开关的前提下，直接向 `/mavros/setpoint_velocity/cmd_vel`（或放宽限速的直线测试脚本）施加 **方波阶跃**（`wz = 0`）：
     - `0.5 m/s (8 s) → 1.5 m/s (10 s) → 0.5 m/s (10 s) → 1.5 m/s (10 s) → 0.0 m/s (停船)`
     - 反向航向重复 1 次。
2. **飞控 PID 逐级试探顺序（一次只改一个参数，每组跑 1 次 B-Step）**：
   - **组合 B1（补丁默认）**：`ATC_SPEED_P = 0.25`, `ATC_SPEED_I = 0.15`, `ATC_SPEED_IMAX = 0.5`
   - **组合 B2（若 B1 上升仍偏慢、无超调）**：`ATC_SPEED_P = 0.30`, `ATC_SPEED_I = 0.15`
   - **组合 B3（若 B2 稳态误差收敛慢于 2 s）**：`ATC_SPEED_P = 0.30`（或 `0.25`）, `ATC_SPEED_I = 0.20`
   - **异常回退规则**：若任意组合出现速度阶跃超调 **> 15%**、持续来回拉锯（油门 PWM 周期性波动 `> ±40 µs`），立即退回上一组稳定参数；若仅因水面碎浪引起油门高频抖动，可将 `ATC_SPEED_FLTE` 从 `10 Hz` 降至 `5 Hz`。
3. **可选加测 `MOT_THST_EXPO`**：若 B1–B3 在 `1.5–1.9 m/s` 表现极佳，但在 `0.6 m/s` 明显偏冲，保持最优 P/I 不变，试设 `MOT_THST_EXPO = 0.20` 复跑 1 次 A1+A3+B-Step 对比（无明显收益则保持 `0`）。

---

### 实验 C：艏摇速率阶跃与稳态转弯侧滑辨识（复核 `tau_r` + 标定侧滑系数 $k_\beta$）

**目的**：在正常双桨无缠绕状态下，精确标定：
1. 艏摇速率闭环时间常数 `tau_r` 与纯延时 `delay_r`（验证是否稳定在 `0.15–0.25 s`）；
2. 不同航速下的船体离心侧滑系数 $k_\beta = -v_y / (u \cdot r)$，用于后续 MPPI 侧滑模型。

1. **C1：定速定角速度稳态圆周（侧滑标定）**（每档左右转各持续 **15 s**，绕完整 1–2 圈以抵消风流）：
   - `u = 1.0 m/s, wz = +0.30 rad/s`（左转 15 s）→ `wz = -0.30 rad/s`（右转 15 s）
   - `u = 1.5 m/s, wz = +0.30 rad/s`（左转 15 s）→ `wz = -0.30 rad/s`（右转 15 s）
   - `u = 1.5 m/s, wz = +0.42 rad/s`（左转 15 s）→ `wz = -0.42 rad/s`（右转 15 s）
2. **C2：直航转向方波（`tau_r` / `delay_r` 辨识）**：
   - `u = 1.2 m/s` 下施加交替转向指令：`wz = 0 (5 s) → +0.35 (5 s) → -0.35 (5 s) → +0.35 (5 s) → 0 (5 s)`。
3. **注**：实验 C 原则上**不改动**飞控 `ATC_STR_RAT_*`（2026-12-21 已实测 $R^2 = 0.996$，内环已极佳），仅在左桨彻底清障后做干净基线复测。

---

### 实验 D：验证回归航线与安全参数

1. 在小湖或大湖标准测试航线（如 `small-r1-S1..S4`）分别以 **`0.7 m/s`、`1.5 m/s`、`1.9 m/s`** 各跑 1 轮，便于与 2026-12-21 基线直接做横向 A/B 对比。
2. **定点 `Spin` + 防上翘小幅倒车专项验收（浅水开阔区，2–3 分钟）**：
   - **D1 倒车响应与 `ATC_BRAKE` 核查**：进入 `HOLDING` 静止 ≥ 3 s（确认 `/usv/fcu_bridge/status.reverse_guard.pitch_baseline_deg` 稳定锁定在静水基线附近），轻推船离开锚点 1.2–1.5 m 并使锚点位于船艉正后方 → 确认 `mission_adapter` 切入 `hold_sub_mode = "reverse_approach"`（不触发 `NavigateToPose` 掉头圈），以 `-0.15 ~ -0.20 m/s` 平稳退回停船圆内；重点观察切零瞬间 `rc/out` 正向刹车脉冲与 `pitch` 峰值无明显二次上翘。
   - **D2 船艏上翘保护与降级切态**：在低速倒车过程中，人工轻抬船艏 `> 4°`（或快速抬升触发前瞻 `> 4.5°`）→ 确认 `fcu_bridge` 在 `≤ 0.15 s` 内切断倒车并上报 `reverse_attitude_limit`（冷却 5 s），`mission_adapter` 先在 `settling` 等待船体自然回平（`attitude_settled = true`），再自动切换 `spin_to_align` + `forward_approach` 回位。
   - **D3 常规导航防误倒车拦截**：在常规 `NAVIGATING` 期间强行向 `/cmd_vel_nav` 注入负速度，确认被 `stamped_velocity_smoother` 与 `fcu_bridge` 双重截零并记录 `reverse_not_permitted`，绝不驱动双桨反转。
3. 试验结束上岸前，导出最新飞控全量参数保存至 `backups/fcu_params_AET-H743-AIR-PRO_4.7.3_<日期>_<时间>.param` 留档。

---

## 3. 上岸后离线拟合与验收判据

### 3.1 必须核对的 rosbag 话题完整性

确认本次录包包含以下话题且无长时间断流：
- `/odom`（20 Hz，提供 `vx`、`vy`、`wz`）
- `/mavros/setpoint_velocity/cmd_vel`（20 Hz，提供 `vx_cmd`、`wz_cmd`）
- `/mavros/rc/out`（≥ 10 Hz，提供 `ch1`/`ch3` PWM）
- `/mavros/esc_telemetry/telemetry`（≥ 4 Hz，确认全程双桨健康无缠绕）
- `/mavros/battery`（确认不同油门档位压降）
- `/mavros/estimator_status`（确认新桥接的 EKF 状态已稳定落盘）
- `/mppi/status` 与 `/usv/fcu_bridge/status`

### 3.2 参数提取与验收目标

按一阶滞后 + 纯延时模型 $y_{k+1} = y_k + \frac{\Delta t}{\tau}(g\cdot u_{k-d} - y_k)$ 拟合实验 B、C 数据，并与 2026-12-21 基线对比：

| 指标 | 2026-12-21 基线 | 本次标定目标 | 后续动作 |
| :-- | :-- | :-- | :-- |
| `1.5 m/s` 稳态油门 vs `CRUISE_THROTTLE` | `43.3%` vs `35%@10 m/s` | 双向均值误差 **≤ ±2%** | 锁定飞控 `CRUISE_THROTTLE` |
| 纵向等效响应 $\tau_u + d_u$ | `1.95–2.25 s` | **`< 0.80 s`**（力争 `0.5–0.6 s`） | 将实测 $\tau_u$ 回填至 `usv_vehicle_params.yaml` `kinematic_limits.tau_u` |
| 纵向速度阶跃超调 | 加速滞后 `-0.245 m/s` | 超调 **`< 10%`**，斜坡误差 **`< 0.10 m/s`** | 锁定 `ATC_SPEED_P` / `I` / `IMAX` |
| 纵向巡航增益 $g_u$（健康段） | `0.957–0.976` | **`0.98–1.02`**，$R^2 \ge 0.96$ | — |
| 艏摇等效响应 $\tau_r + d_r$ | `0.20–0.25 s`（$R^2=0.996$） | 保持 **`0.15–0.25 s`**，$R^2 \ge 0.99$ | 将实测 $\tau_r$（约 `0.20–0.25 s`）回填至 `kinematic_limits.tau_r` |
| 转向侧滑回归 $v_y = -k_\beta u r$ | 小湖 `0.447` / 大湖 `0.292` | 确认双桨健康下稳定 $k_\beta$（预计 `0.30–0.40 s`） | 用于 MPPI `lag_diffdrive` 侧滑前馈与 COG 对齐 |
| 推进器对称性（全程） | 大湖 `15:33` 突发缠绕 | `propulsion.state == "normal"` 占比 **100%** | 确认辨识数据未受水草/卡滞污染 |
