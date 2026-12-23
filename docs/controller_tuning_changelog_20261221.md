# 2026-12-21 控制链、飞控与 MPPI 参数修改及影响说明

本文档系统汇总基于 **2026-12-21 小湖（`133641`）与大湖（`150941`）水试分析** 所做的全部控制器、Nav2 控制链与飞控内环参数改动，明确记录每项改动的 **原值 → 新值、物理/算法作用机制、对闭环控制的具体影响、预期水试结果** 以及 **下次下水需重点核对的观测指标与潜在边界现象**。

- 飞控增量补丁：[backups/fcu_params_speed_loop_patch_20261221.param](../backups/fcu_params_speed_loop_patch_20261221.param)
- 实船辨识试验指导：[docs/fcu_speed_id_field_guide.md](fcu_speed_id_field_guide.md)

---

## 一、ArduRover 4.7.3 飞控速度内环参数（增量补丁，下水前导入）

文件：[backups/fcu_params_speed_loop_patch_20261221.param](../backups/fcu_params_speed_loop_patch_20261221.param)（不覆盖 12 月 10 日历史全量备份）

| 参数 | 原值 | 新值 | 作用机制与影响 | 预期水试结果 | 需关注的边界现象 |
| :-- | :-- | :-- | :-- | :-- | :-- |
| `CRUISE_SPEED` | `10` m/s | **`1.5`** m/s | 与 `CRUISE_THROTTLE` 共同决定 ArduRover 速度前馈斜率 `throttle_base = v_des * (CRUISE_THROTTLE / CRUISE_SPEED)`；同时在 `SPEED_MAX=0` 时推算极速 `1.5/0.43=3.49 m/s`（不会钳制 `1.6–2.0 m/s` GUIDED 指令） | 飞控前馈由实需的 ~12% 提升至 >90%，**消除依赖慢积分爬坡造成的 ~2 s 纵向迟钝** | 手动切入 `CRUISE` / `STEERING` 模式时满杆目标速变为 `1.5 m/s`（比原 10 m/s 更安全）；`MANUAL` 与 `GUIDED` 不受影响 |
| `CRUISE_THROTTLE` | `35` % | **`43`** % | 对齐 2026-12-21 实测 `1.49 m/s` 稳态直线油门 `43.1%–43.3%`（斜率 `28.7%/(m/s)`）；低速 `0.63 m/s` 仅高 +4.4%、低电大湖 `1.48 m/s` 仅低 -3.8% | 纵向等效响应 $\tau_u + d_u$ 预计从 `1.95–2.25 s` 压低至 **`< 0.80 s`**（力争 `0.5–0.6 s`）；加速斜坡滞后由 `-0.245 m/s` 降至 `< 0.10 m/s` | 满电 `29.0 V` 在 `0.6 m/s` 起步时前馈略偏高（约 +7%），前 1 s 可能有轻微冲高（约 +0.15 m/s）后被 P/I 拉平 |
| `ATC_SPEED_FF` | `0` | **`0`** | 保持为 0，避免与 `CRUISE_THROTTLE / CRUISE_SPEED` 基准前馈双重叠加 | 防止前馈翻倍引发大幅速度超调 | — |
| `ATC_SPEED_P` | `0.15` | **`0.25`**（现场可试至 `0.30`） | 提升速度误差比例反馈带宽（每 1 m/s 误差输出 +25% 油门） | 显著加快加减速响应与抗风浪扰动恢复速度，降低 `vx_rmse` | 若水面碎浪较大且试至 `0.30` 出现油门高频抖动，可将 `ATC_SPEED_FLTE` 从 `10` 降至 `5 Hz` 或退回 `0.25` |
| `ATC_SPEED_I` | `0.15` | **`0.15`**（现场可试至 `0.20`） | 前馈到位后积分仅负责消除 3%–8% 稳态风流与电池压降残差，初值维持 `0.15` 便于单变量验证 | 稳态巡航增益 $g_u$ 从 `0.957–0.976` 提升至 **`0.98–1.02`**，且避免积分过冲 | 若顶风稳态误差收敛慢于 2 s，可试升至 `0.20` |
| `ATC_SPEED_IMAX` | `0.8` | **`0.5`** | 限制积分项最大占空比为 50% 油门 | 发生桨叶缠绕或靠岸顶阻时大幅减轻积分饱和（windup），解脱后不易猛窜 | 强顶风 + 极低电压工况下仍保有 `43% + 50% = 93%` 可用油门余量 |
| `WP_SPEED` | `8` m/s | **`1.5`** m/s | 限制 ArduRover 原生 `AUTO`/`RTL` 模式巡航速度 | 安全兜底：防止误切 `AUTO` 或飞控 `RTL` 时以 8 m/s 飙船 | `GUIDED` 模式不受此项限制 |

---

## 二、实船动力学真值、Nav2 控制链与大小湖 Profile 参数

涉及文件：[usv_vehicle_params.yaml](../src/usv_nav2_bringup/config/usv_vehicle_params.yaml)、[nav2_params_base.yaml](../src/usv_nav2_bringup/config/nav2_params_base.yaml)、[nav2_params_real_safe.yaml](../src/usv_nav2_bringup/config/nav2_params_real_safe.yaml)、[nav2_params_lake_trials.yaml](../src/usv_nav2_bringup/config/nav2_params_lake_trials.yaml)、[nav2_params_large_lake.yaml](../src/usv_nav2_bringup/config/nav2_params_large_lake.yaml)、[nav2_stack.launch.py](../src/usv_nav2_bringup/launch/nav2_stack.launch.py)、[real_usv.launch.py](../src/usv_nav2_bringup/launch/real_usv.launch.py)、[usv_nav_to_pose.xml](../src/usv_nav2_bringup/behavior_trees/usv_nav_to_pose.xml)、[field_large_lake_test.sh](../scripts/field_large_lake_test.sh)

| 参数 / 配置 | 原值 | 新值 | 作用机制与影响 | 预期水试结果 | 需关注的边界现象 |
| :-- | :-- | :-- | :-- | :-- | :-- |
| `kinematic_limits.tau_r`（`usv_vehicle_params.yaml`） | `1.78` s | **`0.40`** s（方案 A） | 2026-12-21 实测艏摇闭环仅 `0.15–0.25 s` + 纯延时 `0.15–0.20 s`；旧 `1.78 s` 导致 MPPI 误判转向极慢而在弯道提前收角速度、出弯遗留 `+20.9°` 超调。方案 A 保守取 `0.40 s`（提速 4.5×）同时为未建模纯延时留相位裕度 | 弯道转向更果断（能有效利用 `wz_max=0.45`）、显著压低弯道外漂和出弯航向超调 | 下水重点观察直航段是否存在 1.5–2.5 Hz 微幅摇摆；若完全平稳，可后续评估再降至 `0.30 s`；若有微摆则适度微升 `rate_weight` 或回调至 `0.50 s` |
| `FollowPath.ax_max` / `ax_min`（`real_safe` / `lake_trials` / `large_lake`） | 覆写为 `+0.35 / -0.45` | **删除覆写**（恢复映射值 **`+1.3 / -1.3`** m/s²） | 将艇体物理加速度能力（`ax_max/ax_min`）与工况指令变化率（`ax_max_cmd/ax_min_cmd`）解耦，消除双重截断 | 内部状态预测更真实反映大速差/紧急减速时的物理响应 | 实际指令柔顺度仍由 `ax_max_cmd / ax_min_cmd` 严格约束，不会产生突兀加速 |
| `FollowPath.ax_max_cmd` / `ax_min_cmd` / `az_max_cmd` + 白名单 | `0.35 / -0.45 / 1.25`（实船未覆写 `az_max_cmd`） | **`0.35 / -0.45 / 0.70`**（`nav2_stack.launch.py` 补齐白名单） | 消除此前 MPPI 按 `1.25 rad/s²` 规划但下游 smoother 按 `0.70 rad/s²` 削波（实测 P99 `0.96 → 0.71`）的开环预测失配 | MPPI 规划的角速度轨迹与实际下发完全一致，减小转向相位误差 | — |
| `velocity_smoother.max_accel` / `max_decel` | `[0.35, 0, 0.70]` / `[-0.45, 0, -0.70]` | **`[0.45, 0, 0.85]` / `[-0.55, 0, -0.85]`**（内紧外松 +20%） | 给外层 `OPEN_LOOP` 平滑器留 ~20% 护栏裕度 | MPPI 正常运行时实现**零削波透传**；切 `FollowPathSafe`、`Spin` 或指令异常跳变时仍可靠限幅兜底 | 已通过 pytest 强制断言 `FollowPath.*_cmd <= velocity_smoother.max_*`，防后续配置回归 |
| `velocity_smoother.smoothing_frequency` | `30.0` Hz（截断 `33 ms`） | **`50.0`** Hz（精确 `20 ms`） | 缩短平滑节点异步定时等待周期 | `MPPI → cmd_vel` 平均链路传输延迟再压缩约 **7–10 ms** | `/cmd_vel` 录包消息数增加约 67%，带宽与存储增量极小 |
| `trial_profile:=large_lake`（新增 `nav2_params_large_lake.yaml`） | 大小湖共用 `3.0 / 4.5 m` | 小湖 `lake_trials` 维持 `3.0 / 4.5 m`；大湖 `large_lake` 升级为 **`3.8 / 5.0 m`**（比值 `1.32 ≤ 1.35`） | 大湖开阔航线降低规划源头急弯曲率，同时保持平滑/规划半径比 `≤ 1.35` 避免 `ConstrainedSmoother` 不可行 | 大湖 `1.8–2.0 m/s` 高速段曲线更平顺、减少弯前触发降速的频次，同时不回退 `Solution is not usable` | 窄航道或靠岸起步若遇 `3.8 m` 半径过宽导致规划失败，可在 `field_large_lake_test.sh` 传 `--trial-profile lake_trials` 一键切回 `3.0 / 4.5 m` |
| `usv_nav_to_pose.xml` 行为树平滑器 | 仅 `ConstrainedSmoother`（无回退） | **`ConstrainedSmoother → SimpleSmoother`** `<Fallback>` | 与 `usv_nav_through_poses.xml` 对齐，平滑失败毫秒级降级 | 消除 `NavigateToPose`（RTL/单点回位）平滑失败后触发清图与 2 s 等待恢复，避免大偏差状态累积 | 退化到 `SimpleSmoother` 时弯角可能偏急，由下方 MPPI 曲率限速自动兜底降速 |

---

## 三、MPPI CUDA 核心算法新增参数与机制变更

涉及文件：[mppi_types.hpp](../src/usv_mppi_cuda/include/usv_mppi_cuda/mppi_types.hpp)、[mppi_math.hpp](../src/usv_mppi_cuda/include/usv_mppi_cuda/mppi_math.hpp)、[mppi_solver_cpu.cpp](../src/usv_mppi_cuda/src/mppi_solver_cpu.cpp)、[mppi_controller.cpp](../src/usv_mppi_cuda/src/mppi_controller.cpp)

### 3.1 弧长进近防死锁与终点航向自动解耦

| 参数 / 机制 | 原值 | 新值 | 作用机制与影响 | 预期水试结果 | 需关注的边界现象 |
| :-- | :-- | :-- | :-- | :-- | :-- |
| `total_remaining_s` 与 $d_{\text{eff}}=\max(d,\text{rem\_s})$ | 仅用终点欧氏距离 $d$ | 累加全局路径剩余弧长，并用 $d_{\text{eff}}$ 统一驱动 `near`、`approachSpeed` 与 `progress_step` | 船在 22.5 m Dubins 掉头环起点（$d=1.0\text{ m}$ 但 $\text{rem\_s}=22.5\text{ m}$）时不再误触发终点减速与 `goal_weight` 惩罚；长直线中段也不因局部裁剪误减速 | **彻底根治 2026-12-21 `14:08:42` 持续 70 s 的 `HOLD_RETURNING` 死锁与连锁 `cmd_timeout`** | 冲过终点时（$\text{rem\_s}=0, d=1.5$）由 $\max(d,\text{rem\_s})=1.5$ 正确收敛 |
| `min_approach_speed` | 无（趋近 `0`） | **`0.25`** m/s | 进近区（$d_{\text{eff}} \in [0.5, 3.5]\text{ m}$）保持不低于 `0.25 m/s`（外层仍受外部低速限速钳制） | 稳定越过飞控停船死区 `ATC_STOP_SPEED=0.10 m/s` 与 `SimpleProgressChecker`（0.4 m / 20 s），不再进点前龟速中止 | — |
| `approach_stop_distance` | 无 | **`0.50`** m | 在远小于 `hold_goal_checker (1.0 m)` 的极近核（$d_{\text{eff}}<0.5\text{ m}$）内将底速线性收零 | 防止 4 s 推演尾段鼓励船保持 0.25 m/s 冲过保持点，减轻大风点 `HOLD ↔ HOLD_RETURNING` 反复拉锯 | 实际航行到达 `1.0 m` 容差圆即判到达，不会触发停船死区 |
| `ignore_goal_angle`（自动读取 `GoalChecker`） | 始终开启 `goal_angle_weight=2.0` | 当 `goal_checker` 航向容差 $\ge 2.8\text{ rad}$（如 `hold_goal_checker: 3.14159`）自动关闭终点航向项 | 定点保持回位时不再为了凑终点朝向而抗拒转向入圆 | `HOLD_RETURNING` 更快、更直截了当回到保持圆内 | 常规任务 `general_goal_checker`（`yaw_goal_tolerance: 0.9`）仍保持终点航向对齐 |

### 3.2 连续运动学曲率制动包络与速度自适应前瞻/裁剪

| 参数 / 机制 | 原值 | 新值 | 作用机制与影响 | 预期水试结果 | 需关注的边界现象 |
| :-- | :-- | :-- | :-- | :-- | :-- |
| `curvature_speed_limit_enabled` | 关闭（无曲率限速） | **`true`** | CPU 侧对局部路径用 ±3 点（~1.5 m）弦长中心差分算平滑曲率 $\kappa_i$（免疫 5° 离散锯齿），并用连续制动包络 $u_{\text{env}}(i)=\sqrt{u_{\text{pt}}(i)^2+2 a_{\text{curv}}\max(0,s_i-t_{\text{react}}u_{\text{ref}})}$ 求标量速度天花板，**外层与外部限速取 `min`** | 高速（`1.6–2.0 m/s`）进入 `S1`（`R=4.3 m`）急弯前自动连续平缓减速至 **`~1.25–1.35 m/s`**，弯道最大横偏预计从 **`1.81 m`（RMS `0.71 m`）压降至 `< 0.6 m`（RMS `< 0.30 m`）**，出弯恢复全速 | 短路径（`<7` 点或 `<2.0 m`）自动关闭交给终点进近；反应项使用平滑 `previous_u_cmd` 消除碎浪抖动；`/mppi/status` 新增 `curvature_speed_cap` 便于回放审计 |
| `lat_accel_max` / `curvature_wz_margin` / `min_curvature_speed` | 无 | **`0.38`** m/s² / **`0.80`** / **`0.50`** m/s | 双重约束弯道稳态速度（离心加速度 + 留 20% 纠偏角速度裕度），下限 `0.50 m/s` 防偶发折角刹停（且绝不抬高更低的外部限速） | 平衡过弯效率与不外漂；遇到 `SimpleSmoother` 偶发急折角仅安全短暂减速不卡停 | 若实测觉得过弯偏保守，可将 `lat_accel_max` 逐步放宽至 `0.42–0.45` |
| `curvature_decel_mps2` / `curvature_react_time_s` | 无 | **`0.30`** m/s² / **`0.75`** s | 按指令减速度 `0.45` 打 ~7 折预留 30% 顺风与执行裕度；反应时间 `0.75 s` 覆盖链路与飞控滞后 | 即使顺风滑行或飞控响应偏慢，也能在入弯前稳妥降到目标速，避免“刹晚冲弯” | 飞控速度环标定完成后若发现入弯刹车略早，可将 `curvature_react_time_s` 微调至 `0.55–0.65 s` |
| `lookahead_time` / `min_lookahead` / `max_lookahead` | 固定 `lookahead = 1.6 m` | **`1.8` s / `1.6` m / `4.0` m** | 引导轨迹前瞻距离随速度缩放：$L_{\text{eff}}=\operatorname{clamp}(1.8\cdot u_{\text{ref}}, 1.6, 4.0)$（`0.65 m/s → 1.6 m`，`1.5 m/s → 2.7 m`，`1.95 m/s → 3.5 m`） | 解决 `1.95 m/s` 时固定 `1.6 m` 仅剩 `0.82 s` 前瞻导致的弯道引导激进与出弯 `+20.9°` 超调 | 低速 `0.6–0.8 m/s` 与原配置完全一致 |
| 动态裁剪长度 `effective_prune` | 固定 `8.0 / 10.0 m` | **`max(prune_distance_, 6.0 * max(u, ceiling))`** | `2.0 m/s` 自动扩至 `12.0 m`、`3.0 m/s` 扩至 `18.0 m`（均远小于 `max_path_points=128` @ 0.25 m = 31.5 m） | 确保高速时 4 s 推演轨迹与曲率制动包络始终能提前“看见”远方弯道 | 不增加采样点间距，保持 0.25 m 分辨率 |

### 3.3 无记忆代数离心侧滑与航迹角（COG）对齐

| 参数 / 机制 | 原值 | 新值 | 作用机制与影响 | 预期水试结果 | 需关注的边界现象 |
| :-- | :-- | :-- | :-- | :-- | :-- |
| `sideslip_coeff`（$k_\beta$） | `0.0`（硬编码 `v=0`） | **`0.35`** s（纯代数无记忆，**不启用**在线风流观测器） | 在 `lag_diffdrive` 状态推进中纳入实测标定的离心侧滑 $v_{\text{slip}} = -k_\beta \max(0, u)\, r$（小湖 `0.447`、大湖 `0.292` 中间值），且在 $u\in[0.3, 0.6]$ 线性过渡将 `path_angle` 改为对齐合速度航迹角 $\chi=\psi+\operatorname{atan2}(v_{\text{slip}}, u)$ | MPPI 提前预判弯道外侧横漂并主动向弯心多给提前量，显著压缩中高速弯道外漂；无记忆代数结构完全免疫 GNSS 跳变与 180° 掉头反号 | 设为 `0.0` 即可一键切回纯差速对照；未含稳态侧风积分项，强恒定侧风直道仍可能残留少量稳态偏置（可待下次干净数据评估是否需要独立风流项） |

### 3.4 Pseudo-Huber 防 Softmax 权值坍缩与 `ess` 诊断

| 参数 / 机制 | 原值 | 新值 | 作用机制与影响 | 预期水试结果 | 需关注的边界现象 |
| :-- | :-- | :-- | :-- | :-- | :-- |
| `path_align_huber_delta`（$\delta$） | 无（无界 $d_\perp^2$） | **`1.0`** m | 替换 `path_align` 为 $2\delta^2(\sqrt{1+d_\perp^2/\delta^2}-1)$：近路径（$d \le 0.5\text{ m}$）几乎等价 $d^2$（仅软 ~5%），远路径（$d \gg 1\text{ m}$）梯度封顶在 $2\delta$ | 彻底缓解 `d=15–25 m` 大偏差回切时的代价爆炸（`cost=6000 → ~200`）与 Softmax 坍缩，显著抑制直线回切蛇行 | 设为 `0.0` 可切回原二次损失对照 |
| `/mppi/status` 新增 `ess` 与 `curvature_speed_cap` | 无 | CPU 侧计算 $\text{ESS}=(\sum w_k)^2/\sum w_k^2$（不改 CUDA kernel，零额外显存/D2H 拷贝） | 实时量化 4096 条采样轨迹中真正参与加权的有效样本数，并记录每拍曲率限速值 | 下次水试录包可直接绘出 `ess` 曲线定位任意工况的采样退化，并验证曲率限速介入时机与幅度 | 正常巡航预期 `ess` 远高于单样本坍缩阈值；若 20 m 极端偏离实测 `ess < 30` 可再考虑非碰撞样本自适应温度 |

---

## 四、下次下水重点复盘对照指标

试验完成后，直接对比 2026-12-21 基线与新录包中的以下 7 项核心指标：

1. **飞控纵向响应**：`setpoint_vel → odom_vx` 等效滞后 $\tau_u + d_u$（目标 `1.95–2.25 s → < 0.80 s`）、加速斜坡误差（`-0.245 → < 0.10 m/s`）、阶跃超调 `< 10%`。
2. **飞控艏摇与 `tau_r=0.40 s` 稳定性**：直航段 `wz` 是否有 1.5–2.5 Hz 摇摆；弯道 `|r_cmd|` 利用率与出弯航向超调（`S1` 目标 `23° → < 10°`）。
3. **高速弯道跟踪精度**：`small-r1-S1` 在 `1.5 / 1.9 m/s` 的 `CTE_rms`（目标 `0.71 → < 0.30 m`）与最大外漂（`1.81 → < 0.60 m`），同时核对 `/mppi/status.curvature_speed_cap` 降速曲线是否顺滑无点刹。
4. **`HOLD_RETURNING` 近距掉头**：人工把船推离保持点 1.2 m 并背对保持点，确认不再卡死，流畅掉头入圆且无 `progress_checker` 中止 / `cmd_timeout`。
5. **大偏差回切与 Softmax 健康度**：核对 `/mppi/status.ess` 分布（P5 / 中位数）及大偏差回切段 `wz` 是否平滑无正负蛇行。
6. **规划平滑与大湖 profile**：确认 `field_large_lake_test.sh` 启动日志打印 `nav2_params_large_lake.yaml`、`R=3.8/5.0 m`、`smoother=50 Hz`、`ConstrainedSmoother` 失败次数大幅下降。
7. **推进健康基线**：确认 `/usv/fcu_bridge/status.propulsion.state` 全程保持 `"normal"`，确保对比数据未受水草/缠绕干扰。

---

## 五、2026-12-22 追加：定点保持 `Spin` + 限速限转防上翘倒车与 BT 防旧路径根治

针对 `14:08:42–14:09:28` 回位卡顿 68.2 s 毫秒级事件还原暴露的 5 项底层隐患及本船重心靠后倒车易船艏上翘的物理特性，追加以下全链路改造：

| 模块 | 参数 / 机制变更 | 作用机制与影响 | 预期结果 |
| :-- | :-- | :-- | :-- |
| **唯一参数源** (`usv_vehicle_params.yaml`) | 新增 `hold_reverse` 段（`max_reverse_speed_mps: 0.20`, `min_reverse_speed_mps: 0.15`, `soft_derate_speed_mps: 0.10`, `max_reverse_accel_mps2: 0.12`, `max_reverse_rpm: 1500`, `min_reverse_pwm: 1360`, 上翘软限 `2.0°/3.0°`、硬停 `3.5°/4.5°@0.25s前瞻`, 冷却 `5.0s`, 回平 `1.5°/3°/s@1.0s`），常规 `u_min=0.0` 保持不变 | 按实船 FLU 符号（`pitch < 0` 上翘、`angular.y < 0` 加速上翘）以船艏上翘为主控模态，严控倒车动力与姿态红线 | 常规导航 100% 禁止倒车；定点仅作温和短距微调，避免压艉兜水与切零二次抬头 |
| **安全桥接层** (`usv_fcu_bridge`) | 新增零分配 `HoldReverseGuard`（双钥匙许可 `/usv/mission/hold_reverse_permit` + 水面平稳态基线锁定与解锁重置 + 一级软限速/二级硬急停 + 20 Hz PWM / 4 Hz 新帧计数 ESC 双通道保护 + `mavros_rc_thrust` 同步截零 + `/usv/fcu_bridge/status.reverse_guard`） | 无许可或姿态/转速超限即刻切零并锁存 5 s 冷却与 `trip_seq`，不引发整船 `FAILSAFE`，输出 `attitude_settled` 供上游等待回平 | 岸上 `+6.75°` 搬运不污染基线；单帧 4 Hz ESC 毛刺不误杀；上翘提前 250 ms 柔和收速或急停 |
| **平滑器与防撞链** (`usv_nav2_bringup`) | `stamped_velocity_smoother` 接入双钥匙门控与**许可失效瞬时负速归零**；`collision_monitor` 升级为 4 组方向感知 `VelocityPolygon`（`Slowdown`/`ReverseLimit`/`Stop`/`ReverseStop`，前向 `Stop` 保持 `min_points=2`，倒车 `ReverseStop`/`ReverseLimit` 分别 `min_points=3/4`，覆盖 `linear_max=3.5 m/s`，保持既有 `stop_polygon`/`slowdown_polygon` 话题名）；`hold_goal_checker: 0.70 m`、`spin: 0.40/0.12/0.60` | 倒车完整流经防撞链且不因尾部静态停区锁死靠岸出航；前向薄障碍物灵敏度不降级；许可撤销零拖尾；`ReverseLimit`（`limit=0.12`, `min_points=4`）防孤立水花误停与跌破 `ATC_STOP_SPEED` | 未来开启 LiDAR 后船尾避障自动生效且不锁死前向脱困 |
| **BT 与 MPPI 兜底** (`usv_nav_to_pose.xml`, `mppi_math.hpp`) | 缓存复用新增 `GetPoseFromPath(index=-1)` + `ArePosesNear(0.5m)` 目标一致性校验；`ComputePathToPose → {path}` + 3 级 `<Fallback>`（`ConstrainedSmoother` → `SimpleSmoother` → `AlwaysSuccess`）；`Wait` 缩至 `0.30 s`；MPPI 过末端时 `path_angle` 转向终点方位 | 100% 消除 Recovery 后 45 s 复用上一目标旧 `{path}` 的架构 Bug，平滑失败直接沿已检碰撞原始路径执行 | 超过 6 m 升级 `Nav2Fallback` 或常规单点任务彻底杜绝旧路径死循环 |
| **定点轻量子状态直控** (`usv_mission_adapter`) | 近距（无雷达 `≤6.0 m` / 有雷达 `≤3.5 m`）不再发 `NavigateToPose` 掉头圈，改由 20 Hz 闭环执行 `SpinToAlign` / `Settling` / `ReverseApproach`（≤3.5 m 轻柔保向阻尼 + CPA 停退 + 逆流 4 s 停滞切换） / `ForwardApproach`；向内迟滞 `stop_r = min(0.70, 0.55 * trigger_r)`；全保持态统一检查 `hold_s` 到期；`/odom` 断流 `>0.4 s` 归零；订阅 `/collision_monitor_state` 遇障脱困 | 14:08:42 同类场景直接原地后退 0.5 m（~4 s）完成回位；若遇上翘或强逆流则经 `Settling` 回平后自动切 `Spin + 前进`；保持时间到期不再拖死 68 s | 彻底消灭定点掉头圈、边界零迟滞抖动、`heading_hold` 死循环与假 `cmd_timeout` |
