# NMPC 巡航禁倒车、定点停留/Spin 接通与 Nav2 深度融合修改计划（v2 深度复核版）

> **适用分支 / 工作树**：`/home/trevor/usv_nav2_scheme_a_wt`（分支 `feat/scheme-a-controller`，基线提交 `fdcf1e3`）  
> **角色分工**：Gemini Advisor（设计契约、逐行 diff 审查、独立构建/测试/Gazebo 门禁与原子提交） + Codex CLI Executor（`auto-deepseek-v4-1-flash-1214`, `model_reasoning_effort=low`, `approval_policy=never`，每批 ≤ 6 文件）  
> **硬边界**：绝不修改 `/home/trevor/usv_nav2_ws`、`/home/trevor/scheme_a`、`/ssd/USV`、`/home/trevor/MPC`；不修改任何 Nav2 BT XML 拓扑；不破坏 `mavros_guided_vel` 与 `vrx_thrust` 既有行为；手写 C++ 维持 `-Wall -Wextra -Wpedantic` **0 警告**；端侧零运行时 JSON / OpenSSL / PyTorch / 仿真依赖。

---

## 1. 深度代码复核发现的 8 项关键边界（相比初版已全部收口）

在逐行复核 `acados_dynamic_backend.cpp`、`usv_model_dynamic.cpp`、`nmpc_core.cpp`、`reference_trajectory.cpp`、`ppo_weight_policy.cpp`、`nmpc_controller.cpp`、`direct_thrust_gate.hpp`、`fcu_bridge_node.cpp`、`hold_reverse_guard.cpp`、`safety_monitor.cpp`、`thrust_controller.cpp`、`mppi_controller.cpp`、`mppi_solver_cpu.cpp`、`param_builder.py` 与全套单测后，定位到以下 **8 个必须预先在计划里锁死的工程陷阱**：

1. **`HPIPM` 边界微负残差（`-1e-8 N`）与可行性证明**：内点法 QP 求解器在 `lbu = 0.0` 贴边激活时可能输出 `-1e-9 .. -1e-7 N`。必须在 `NmpcCore::step()` 中将 `T_left, T_right` 显式钳制到 `[cfg_.T_min, cfg_.T_max]`（消除 `-0.0`），并在 `AcadosDynamicBackend::accept_candidate()` 中将 `anchor` 同样钳制到 `[t_min, t_max]`。由此常值解 `u_k = anchor ∈ [0, 25]` 恒满足箱式约束与速率约束，**数学保证 QP 可行域永不为空**；且 `usv_model_dynamic.cpp` 与 `acados` 生成代价/约束均天然兼容 `T_min = 0.0`，**零代码重生成**。
2. **`build_frozen_reference_cached()` 内部仍有 15 m 纯欧氏距离重搜**：原 `nmpc_core.cpp` 即便用 `PathProjectionTracker` 算出 `prog_cand`，`build_frozen_reference_cached()` 仍会在 `[prog_cand - 5, prog_cand + 60]`（向前 `15 m`）内按纯 `dx² + dy²` 重找最近点，在“8 字/交叉”航线上仍会串段。**修正**：在 `NmpcCore::step()` 内对 `PathProjectionTracker` 的**候选副本** `tracker_cand` 做一次航向加权投影（保持失败/碰撞时的原子回滚不变式！），并将精确 `(use_exact_projection=true, projected_index, projected_fraction)` 传入 `ReferenceOptions`，令 `build_frozen_reference_cached()` 直接消费该分支投影。
3. **`dynamic_speed_scale` 必须保持时空一致性**：若只在采样后单独缩放 `ref(3, k)` 与 `ref(5, k)`，位置参考 `ref(0..1, k)` 仍按全速前移，`Q_lag = 30.0`（终端 `Qf = 8×`）会把船重新拉回高速。**修正**：将 `speed_scale ∈ [0.05, 1.0]` 纳入 `ReferenceOptions`，在 `build_frozen_reference_cached()` 中按 `tk = t0 + k * (dt * speed_scale)` 与 `lead_eff = lead * speed_scale` 采样并同步缩放 `v, r`；后续 `shape_and_unwrap_reference()` 计算的 `r_kin` 以及 `acados` 代价内的 `drag_ff(ref(3, k))` 全部自动时空一致，且**零堆分配**。
4. **`HybridAStar` 5° 离散化引起的曲率毛刺 + `wz_max` 投影口径**：
   - `HybridAStar` 航向分辨率为 72 份（`5°`），直接用 `0.25 m` 相邻差分会出现高达 `0.35 m⁻¹` 的假曲率尖峰。采用 `usv_mppi_cuda` 已验证的 **`±3` 点（`1.5 m` 弦跨）中心差分**（`count >= 7 && total_arc >= 2.0 m`）计算曲率限速；
   - `usv_vehicle_params.yaml` 的 `cruise_safe_limits.r_max` 为 `0.18`，而实际全链允许角速度为 `velocity_smoother.max_velocity[2]`（`base.yaml = 0.50`、`real_safe/lake_trials = 0.45`）。因此对 `nmpc_controller` 投影 `wz_max = min(kinematics['r_max'], smoother['max_velocity'][2])`、`accel_max = min(kinematics['du_max'], smoother['max_accel'][0])`，而 `curvature_decel_mps2` 默认取 `cruise_safe_limits.decel_max = 0.25 m/s²`（匹配 `T_min = 0.0 N` 下的水阻自然减速度）。
5. **`GoalChecker` 末端停船渐变必须严格落在 `xy_goal_tolerance` 之内**：`general_goal_checker` 容差 `2.0 m`、`hold_goal_checker` 容差 `0.7 m`。若直接以 `xy_goal_tolerance` 作为归零起点，顶风时船可能在容差圈外停滞。**修正**：采用 `effective_stop_dist = std::min(approach_stop_distance_, 0.5 * xy_goal_tolerance)`（默认 `approach_stop_distance_ = 0.50 m`，即通用 `0.50 m` / 停留 `0.35 m`）；在圈外始终保持 `≥ min_approach_speed (0.25 m/s)` 确保可靠入圈，入圈后再平滑收速至 `0.0`（时间积分分母加 `max(0.05, ...)` 防奇异），且仅在 `effective_stop_dist` 变化 `> 1e-3 m` 时才重建参考缓存。
6. **`usv_fcu_bridge` 双源仲裁 4 项安全边界**：
   - 彻底拆分 `direct_thrust_time_ / direct_thrust_valid_`（`/usv/mppi_thrust`）与 `vel_gate_time_ / vel_gate_`（`/cmd_vel`）；
   - **防静默掩盖坏包**：若 `/usv/mppi_thrust` 新鲜（`age < direct_fallback_delay_s`）但载荷非法（`!direct_thrust_valid_`），**禁止回退**，必须保持 `DirectActive` 向 `SafetyMonitor` 上报 `CommandInvalid → FAILSAFE`；仅当 `/usv/mppi_thrust` 缺失或静默 `≥ 0.25 s` 时才允许切入 `InverseFallback`；
   - **零速保活不误报超时**：当 `source == Stopped` 且 `/cmd_vel` 新鲜有效为 `(0, 0)`（例如 `collision_monitor` STOP 或航段间隙）时，给 `SafetyMonitor` 喂入 `vel_age` + `command_valid = true` 保持 `ACTIVE`，同时下发 `0, 0` + `immediate_stop = true` 瞬切 `1500 µs`；
   - **`HoldReverseGuard` 与 `VrxThrust` 防积分饱和**：在 `onTick()` 二次限幅 `velocity_demand_.u` 时必须保留原 `vel_gate_time_.source_ns` 喂给 `thrust_controller_->setCommand()`（绝不用 `now()` 伪造刷新过期指令！）；仅当 `source == DirectActive` 时置位 `direct_reverse_thrust_active`；在 `direct_thrust_` 模式下将回退用 `VrxThrust` 的内部 `max_reverse` 直接设为 `min(rc_config.max_reverse, max(hold_reverse_max_thrust_n_, spin_max_thrust_n_))`（`8.0 N`）杜绝内部斜率状态饱和，再由 `capFallbackThrust()` 严格按工况限幅（停留倒车 `≤ 6.0 N`、`Spin ≤ 8.0 N`、前向 `≥ 0.0 N`）。
7. **膨胀层预警首帧即时响应 + 开阔水面零惩罚**：按 `base.yaml`（`inflation_radius = 2.5, cost_scaling_factor = 2.0, half_beam = 0.31`），安全 `1.45 m` 绕浮标处 `cost ≈ 26 ≪ 128`（**0% 无谓降速**），接近至 `~0.65 m`（`0.34 m` 船舷净距）时 `cost` 跨过 `128` 触发平滑降速至最低 `0.45×`。在 `computeVelocityCommands()` 中结合“当前姿态足印代价（首帧即生效）”与 `collision_cb` 单遍 `evaluateTrajectoryCostmap(x_pred)` 返回的预测轨最高代价，经非对称低通滤波（快降 `0.5` / 缓升 `0.2`）计算 `inflation_speed_scale_`；致命区（`≥ 253`）仍 50 ms 立即硬急停。
8. **单测契约显式同步**：
   - `test_param_builder.py:242` 对 `base.yaml` 中 `nmpc_controller` 键集合做了**精确相等断言**，Phase 1 与 Phase 3b 必须同步更新；
   - `gateDirectThrust(..., bool allow_unpermitted_reverse = false)` 设为**默认安全（严禁无许可负推）**，Phase 2 同步将 `test_direct_thrust_gate.cpp` 中 2 处旧制动用例显式传 `true`，并新增默认严格禁倒车及双源回退全套单测。

---

## 2. 分阶段执行计划（Executor：Codex CLI `auto-deepseek-v4-1-flash-1214`，每批 ≤ 6 文件）

### Phase 1：NMPC 巡航禁倒车（`T_min = 0.0 N`）与边界钳制（6 文件）

- **改动清单**：
  1. `src/usv_nmpc_controller/src/acados_dynamic_backend.cpp`：
     - 放宽构造校验 `!(t_min < 0.0)` → `!(t_min <= 0.0)`，报错文案改为 `T_min <= 0 < T_max and dT_max > 0`；
     - `accept_candidate()` 中将 `d.anchor` 逐元素钳制到 `[d.t_min, d.t_max]`（归一化 `-0.0` → `0.0`）。
  2. `src/usv_nmpc_controller/src/nmpc_core.cpp`：
     - 从 `solve_res.u(0,0)/(1,0)` 提取 `t_left, t_right` 后显式 `std::clamp(..., cfg_.T_min, cfg_.T_max)` 并将 `|t| < 1e-12 && cfg_.T_min == 0.0` 归零，消除 HPIPM `-1e-8 N` 数值尘埃。
  3. `src/usv_nmpc_controller/src/nmpc_controller.cpp`：
     - 新增参数 `cruise_max_reverse_thrust`（默认 `0.0 N`，校验有限且 `>= 0.0`），设置 `c.T_min = -std::clamp(cruise_max_reverse_thrust, 0.0, std::abs(t_max_reverse))`；保留 `T_max_reverse` 来自 `usv_vehicle_params.yaml` 作为物理上限校验。
  4. `src/usv_nav2_bringup/config/nav2/base.yaml` & `src/usv_nav2_bringup/usv_nav2_bringup/param_builder.py`：
     - `base.yaml` `nmpc_controller` 新增 `cruise_max_reverse_thrust: 0.0`；
     - `param_builder.py` MC-1 白名单追加 `cruise_max_reverse_thrust`。
  5. `src/usv_nmpc_controller/test/test_nmpc_core.cpp` & `src/usv_nav2_bringup/test/test_param_builder.py`：
     - 新增 `NoReverseCruiseZeroTMinTracksCurvedPath`（20 Hz × 100 步曲线闭环，验证 `T_left >= 0.0, T_right >= 0.0` 严格无负值且无求解失败）；
     - 更新 `test_param_builder.py` 精确键集合并验证 `cruise_max_reverse_thrust` 默认 `0.0` 与 overlay 覆盖行为。
  *(注：共 7 个文件，按严格 ≤ 6 文件规则拆为 `1a` C++ 4 文件 + `1b` bringup/yaml/py 3 文件，或 `1a` core/backend/controller/test_core 4 文件 + `1b` base.yaml/param_builder/test_param_builder 3 文件。)*
- **Advisor Gate 1**：逐行 diff 审查；Clean Release 编译 `usv_nmpc_controller` + `usv_nav2_bringup` **0 警告**；全量单测 PASS；`bench_nmpc` 20 Hz 通过；原子提交。

---

### Phase 2：`usv_fcu_bridge` 直驱模式接通定点停留倒车（`≤ 6.0 N`）与 `Spin`（`≤ 8.0 N`）逆动力学回退（5 文件）

- **改动清单**：
  1. `src/usv_fcu_bridge/include/usv_fcu_bridge/direct_thrust_gate.hpp`：
     - 新增 `enum class DirectThrustSource { DirectActive, InverseFallback, Stopped };` 与 `const char * toString(DirectThrustSource)`；
     - 新增 `selectDirectThrustSource(bool direct_valid, double direct_age_s, double fallback_delay_s, const VelocityGateState & vel_gate, double vel_age_s, double cmd_timeout_s)`：
       - 若 `std::isfinite(direct_age_s) && direct_age_s >= 0.0 && direct_age_s < fallback_delay_s` → `DirectActive`（含坏包拦截，绝不回退掩盖）；
       - 否则若 `velocityGateFresh(vel_gate, vel_age_s, cmd_timeout_s)` → `InverseFallback`；
       - 否则 → `Stopped`；
     - 新增 `capFallbackThrust(const Thrust & raw, double u_cmd, double r_cmd, const HoldReverseReport & rev, double hold_reverse_max_thrust_n, double spin_max_thrust_n)`：
       - `rev.attitude_tripped || rev.rpm_tripped` → 双桨 `max(0.0, ...)`；
       - `u_cmd < -1e-4` → 若 `rev.permitted` 则双桨钳制 `[ -hold_reverse_max_thrust_n, +∞ )`（默认 `-6.0 N`），否则双桨 `max(0.0, ...)`；
       - `|u_cmd| <= 1e-4 && |r_cmd| > 1e-5`（原地 `Spin`）→ 双桨钳制 `[-spin_max_thrust_n, +spin_max_thrust_n]`（默认 `±8.0 N`）；
       - 其余常规前向 → 双桨 `max(0.0, ...)`；
     - 更新 `gateDirectThrust(..., double slowdown_scale = 1.0, bool allow_unpermitted_reverse = false)`：默认 `false` 时，只要 `!reverse_report.permitted`，即强制 `out.left = max(0.0, out.left), out.right = max(0.0, out.right)`；`true` 时保留旧制动分支兼容。
  2. `src/usv_fcu_bridge/src/fcu_bridge_node.cpp`：
     - 新增参数与范围校验：`direct_fallback_delay_s`（默认 `0.25 s`，需 `(0, cmd_timeout_s)`）、`hold_reverse_max_thrust_n`（默认 `6.0 N`）、`spin_max_thrust_n`（默认 `8.0 N`）、`direct_allow_unpermitted_reverse`（默认 `false`）；
     - `mode == "mavros_rc_thrust"` 下始终实例化 `inverse_` 与 `thrust_controller_`；当 `direct_thrust_` 时将回退用 `VrxThrust` 的 `max_reverse` 设为 `min(rc_config.max_reverse, max(hold_reverse_max_thrust_n_, spin_max_thrust_n_))` 防内部饱和；
     - 独立保存 `direct_thrust_time_ / direct_thrust_valid_` 与 `vel_gate_time_ / vel_gate_`；`onCommand()` 在 `direct_thrust_` 模式下同时更新 `vel_gate_`、`velocity_demand_` 与 `thrust_controller_->setCommand(...)`（经 `velocity_->output()` 限幅）；
     - `onTick()` 中先选定 `active_thrust_source_ = selectDirectThrustSource(...)`，再按源驱动 `inputs_.cmd_age_s` / `inputs_.command_valid`（满足上述 6 种边界）与 `HoldReverseGuard`（保留原 `vel_gate_time_.source_ns`、仅 `DirectActive` 置位 `direct_reverse_thrust_active`）；
     - `publishOutput()` 按 `DirectActive` / `InverseFallback` / `Stopped` 分派：切入 `DirectActive` / `Stopped` 时 `inverse_->reset()`，跳闸时 `rc_->clampNonNegative()` + `inverse_->reset()`，`Stopped` 或 `slowdown_scale <= 0.0` 时 `immediate_stop = true`；
     - `/usv/fcu_bridge/status` JSON 增加 `"thrust_source"` 字段。
  3. `src/usv_nav2_bringup/usv_nav2_bringup/param_builder.py` & `src/usv_nav2_bringup/test/test_param_builder.py`：
     - `build_fcu_bridge_params()` 若 `hold_reverse` 含 `max_reverse_thrust_n` / `spin_max_thrust_n` 则投影为 `hold_reverse_max_thrust_n` / `spin_max_thrust_n`（否则使用安全默认值 `6.0 / 8.0`），并补齐单测。
  4. `src/usv_fcu_bridge/test/test_direct_thrust_gate.cpp`：
     - 更新 2 处旧制动用例显式传 `allow_unpermitted_reverse = true`，新增 6 项单测覆盖默认严格禁倒车、`selectDirectThrustSource`（含新鲜坏包绝不回退与 `0.25 s` 静默切回退）、`capFallbackThrust`（停留 `-6 N` / `Spin ±8 N` / 前向 `>= 0 N` / 跳闸归非负）。
- **Advisor Gate 2**：逐行 diff 审查；Clean Release 编译 `usv_fcu_bridge` + `usv_nav2_bringup` **0 警告**；`usv_fcu_bridge` 全套单测（`mavros_guided_vel` / `vrx_thrust` / `direct_thrust_gate` / `hold_reverse_guard` / `safety_monitor`）100% PASS；原子提交。

---

### Phase 3：Nav2 路径规划与局部代价地图深度融合（拆为 Step 3a 5 文件 + Step 3b 6 文件）

- **Step 3a（`usv_nmpc_controller` 核心 5 文件）**：
  1. 新增 `src/usv_nmpc_controller/include/usv_nmpc_controller/path_projection.hpp`：自包含移植 MPPI 同款 `PathProjectionTracker`（命名空间 `usv_nmpc_controller`，零依赖 `usv_mppi_cuda`）；
  2. `src/usv_nmpc_controller/include/usv_nmpc_controller/reference_trajectory.hpp` & `src/reference_trajectory.cpp`：
     - `ReferenceOptions` 新增 `bool use_exact_projection = false; int projected_index = 0; double projected_fraction = 0.0; double speed_scale = 1.0;`（严格校验 `speed_scale ∈ (0, 1]`）；
     - `build_frozen_reference_cached()` 在 `use_exact_projection == true` 时直接使用 `(projected_index, projected_fraction)` 跳过纯欧氏重搜；按 `dt * speed_scale` 与 `lead * speed_scale` 时空一致采样，同步缩放 `ref(3, k)` 与 `ref(5, k)`；
  3. `src/usv_nmpc_controller/include/usv_nmpc_controller/nmpc_core.hpp` & `src/nmpc_core.cpp`：
     - `NmpcCore` 持有 `PathProjectionTracker projection_tracker_` 与 `ProjectionConfig projection_cfg_`；
     - `NmpcCore::step(...)` 增加默认参数 `double dynamic_speed_scale = 1.0`；
     - 在**候选副本** `tracker_cand` 上执行 `syncPlan` + `project`（`prog_cand = seg_idx + (frac >= 0.5 ? 1 : 0)`），将精确投影与 `speed_scale` 传给 `build_frozen_reference_cached()`；仅在求解与碰撞检测通过后提交 `projection_tracker_ = tracker_cand`；`reset()` / `reset_path_progress()` 重置 `projection_tracker_`。

- **Step 3b（插件、Bringup 与单测 6 文件）**：
  1. `src/usv_nmpc_controller/src/nmpc_controller.cpp`：
     - 新增参数（附完整有限性与边界校验）：`wz_max`（默认 `0.50`）、`accel_max`（默认 `0.45`）、`approach_stop_distance`（默认 `0.50`）、`curvature_speed_limit_enabled`（默认 `true`）、`lat_accel_max`（默认 `0.38`）、`curvature_wz_margin`（默认 `0.80`）、`min_curvature_speed`（默认 `0.35`）、`curvature_decel_mps2`（默认 `0.25`）、`inflation_slowdown_cost`（默认 `128`）、`min_inflation_speed_scale`（默认 `0.45`）；
     - `rebuildReferenceLocked()`：
       - 按 `effective_stop_dist_` 做末端平滑归零渐变（仅影响圈内，圈外维持 `≥ min_approach_speed`）；
       - 用 MPPI 同款 `kSpan = 3`（`±3` 点、`1.5 m` 弦跨）中心差分算平滑曲率 `kappa_smooth[i]` 并执行曲率限速；
       - 执行**后向减速扫描**（`curvature_decel_mps2`）与**前向加速扫描**（`accel_max`），再计算 `yaw_rates`、`times`（分母下限 `0.05 m/s`）、`accelerations`；
     - `computeVelocityCommands()`：
       - 读取 `goal_checker->getTolerances(pose_tol, vel_tol)` 更新 `effective_stop_dist_ = min(approach_stop_distance_, 0.5 * xy_tol)`（变化 `> 1e-3` 才标脏）；
       - 单遍 `evaluateTrajectoryCostmap()` 升级替换 `trajectoryCollides()`，返回 `{bool lethal, uint8_t max_cost}`；结合当前姿态足印代价与预测轨 `max_cost`，经非对称低通滤波更新 `inflation_speed_scale_` 并传入 `core_->step(..., inflation_speed_scale_)`；
       - `/nmpc/status` JSON 增补 `max_cost` 与 `inflation_speed_scale`。
  2. `src/usv_nav2_bringup/config/nav2/base.yaml` & `src/usv_nav2_bringup/usv_nav2_bringup/param_builder.py` & `src/usv_nav2_bringup/test/test_param_builder.py`：
     - `base.yaml` 补齐 `approach_stop_distance`, `curvature_speed_limit_enabled`, `lat_accel_max`, `curvature_wz_margin`, `min_curvature_speed`, `curvature_decel_mps2`, `inflation_slowdown_cost`, `min_inflation_speed_scale`；
     - `param_builder.py` 投影 `wz_max`、`accel_max`、`curvature_decel_mps2` 并将策略参数纳入 MC-1 overlay 白名单；同步更新 `test_param_builder.py`。
  3. `src/usv_nmpc_controller/test/test_nmpc_core.cpp` & `src/usv_nmpc_controller/test/test_nmpc_plugin.cpp`：
     - 新增 4 项单测：
       - `PathProjectionPreservesBranchOnCrossingPath`（“8 字/交叉”路径不串段 + 碰撞回滚不污染 tracker 状态）；
       - `DynamicSpeedScaleScalesPositionAndVelocityConsistently`（验证时空一致缩放）；
       - `CurvatureSpeedProfileDeceleratesBeforeTightTurn`（急弯前平滑降速且 `T_min = 0.0 N` 全程非负不超调）；
       - `InflationZoneTriggersPreventiveSlowdownAndGoalCheckerTaper`（`cost = 200` 膨胀区不抛异常且 `inflation_speed_scale < 1.0`，升至 `254` 仍 50 ms 急停；附 `GoalChecker` 容差联动断言）。
- **Advisor Gate 3**：逐行 diff 审查；Clean Release 编译 **0 警告**；`usv_nmpc_controller` + `usv_nav2_bringup` 单测 100% PASS；`ldd` 干净；`bench_nmpc` 通过；原子提交。

---

### Phase 4：全工作空间 13 包回归 + Headless Gazebo 20 Hz 专项验收

1. 全工作空间 13 包 Release 构建（`--packages-ignore usv_sim_bringup` → `--packages-select usv_sim_bringup`）+ `colcon test --return-code-on-test-failure`（预期 **760+ tests, 0 errors, 0 failures**）。
2. 升级无头 Gazebo 验证脚本（`scratch/run_nmpc_gazebo_gate.py`）并实跑 **P (`ppo_enabled=false`) vs L (`ppo_enabled=true`)** 浮标绕障闭环：
   - 硬断言 `min(T_left) >= 0.0 N` 且 `min(T_right) >= 0.0 N`（全程 0 次负推力）；
   - 硬断言真 20 Hz（`solve_to_nav_ratio ≈ 1.00`、`max_thrust_step_delta ≤ 4.2 N`）；
   - 对比 `cte_mean` / `cte_max` / `clearance` / `solve_ms` / `inflation_speed_scale`；
3. **Phase 5（可选离线 PPO 重训闸门）**：依据 Phase 4 Gazebo P vs L 实测数据向用户给出明确结论——若旧 PPO 在 `T_min = 0.0 N` 下表现稳健优于/持平 P 则直接交付；否则按需触发隔离离线重训并导出新 [ppo_policy_weights.hpp](file:///home/trevor/usv_nav2_scheme_a_wt/src/usv_nmpc_controller/include/usv_nmpc_controller/generated/ppo_policy_weights.hpp)。

---

## 3. 待确认默认值

1. `cruise_max_reverse_thrust: 0.0`（常规巡航严格 `0 N` 禁倒车）
2. `hold_reverse_max_thrust_n: 6.0`、`spin_max_thrust_n: 8.0`（回退模式停留倒车与 Spin 推力硬上限）
3. 先完成 Phase 1–4 并用 Gazebo 实测现有冻结 PPO 权重，再决定是否启动 Phase 5 离线重训。
