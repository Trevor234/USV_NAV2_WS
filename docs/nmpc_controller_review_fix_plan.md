# `usv_nmpc_controller` & `usv_fcu_bridge` 代码复审修复计划（P1 #1–#4 + P2 #1/#3）

> **适用分支 / 工作树**：`/home/trevor/usv_nav2_scheme_a_wt`（分支 `feat/scheme-a-controller`，基线提交 `a35019d`）  
> **角色分工**：Gemini Advisor（方案约束、逐行 diff 审查、独立构建/测试/Gazebo 门禁与原子提交） + Codex CLI Executor（`auto-deepseek-v4-1-flash-1214`, `model_reasoning_effort=low`, `approval_policy=never`，每次按 ≤ 6 文件小批次修改）  
> **硬边界**：绝不修改 `/home/trevor/usv_nav2_ws`、`/home/trevor/scheme_a`、`/ssd/USV`、`/home/trevor/MPC`；不主动 push 远端；不破坏 `mavros_guided_vel` 与 `vrx_thrust` 既有行为；所有手写 C++ 维持 `-Wall -Wextra -Wpedantic` **0 警告**；不引入运行时 JSON/OpenSSL/仿真依赖。

---

## 1. 修复项总览与优先级顺序

| 编号 | 级别 | 目标包 / 文件 | 核心问题与修复方案 |
| --- | :---: | --- | --- |
| **F1 (P1-#1)** | **P1** | `usv_fcu_bridge`: `safety_monitor.{hpp,cpp}`, `fcu_bridge_node.cpp`, `test_direct_thrust_gate.cpp` | ① `publishOutput` 将 `immediate_stop` 扩展为 `!direct_gate_ok || slowdown_scale <= 0.0`（`/cmd_vel`↔`/cmd_vel_smoothed` 时戳失配 fail-safe 时单周期直跳 `1500 µs`）；② `RcThrust` 新增 `clampNonNegative()`，在 `direct_thrust_ && (attitude_tripped || rpm_tripped)` 时先清零 `last_` 负分量再输出，彻底消除倒车跳闸后 ~312 ms 的惯性倒车拖尾。 |
| **F2 (P1-#2)** | **P1** | `usv_fcu_bridge`: `hold_reverse_guard.cpp`, `test_hold_reverse_guard.cpp` | 在 `!baseline_valid && input.direct_reverse_thrust_active` 时不再提前跳过硬保护，继续执行**不依赖基线**的三项硬跳闸（绝对俯仰 `< -15°` / `> 12°`、绝对横滚 `> 10°`、RC PWM `< 1360 µs`、ESC RPM `> 1500 rpm`），未跳闸仍返回 `BaselineInvalid` 且不授予 `permitted`；非直驱模式保持 100% 原行为。 |
| **F3 (P1-#3)** | **P1** | `usv_nmpc_controller`: `nmpc_core.{hpp,cpp}`, `nmpc_controller.cpp`, `test_nmpc_core.cpp`, `test_nmpc_plugin.cpp` | 保留 `NmpcCore::step()` 内部原子回滚语义，新增 `NmpcCore::notify_zero_thrust_applied() noexcept`：清零 `prev_anchor_`、重置 `backend_` 热启动与在途 0.20 s 推力积分窗口，但保留已估计的 `trust_gate_`/`active_eso_`/`policy_`；`NmpcController` 在碰撞拦截或求解失败实发 `(0, 0)` 后立即调用该方法并推进 `last_tick_time_ = now`，确保障碍清除恢复首帧从物理 `0 N` 平滑斜坡启动（`≤ 4.0 N`）且不污染 ESO。 |
| **F4 (P1-#4)** | **P1** | `usv_nmpc_controller`: `acados_dynamic_backend.{hpp,cpp}`, `nmpc_core.{hpp,cpp}`, `test_nmpc_core.cpp` | ① 0.20 s 观测窗口阈值放宽为 `kEstimatorUpdateDt - 0.5 * kNmpcCtrlDt`（`0.175 s`），避免 20 Hz 轻微抖动（如 4×`0.048 s`）滑落至第 5 帧；② `gp_prev` 按 `win_elapsed / kNmpcDt` 线性缩放与 ESO 真实积分时长对齐；③ `window_ready` 时将窗口均值 `u_avg_02s` 传入 `PolicyInput::prev_thrust`；④ `AcadosDynamicBackend::solve()` 增加 `bool ignore_warm_start = false`，`heading_jump` 分支改为**零副作用**冷启动求解 + 本地新 `PpoWeightPolicy` 候选评估，仅在求解与碰撞检测双通过后提交。 |
| **F5 (P2-#1)** | **P2** | `usv_nmpc_controller`: `nmpc_controller.cpp`, `test_nmpc_plugin.cpp` | `computeVelocityCommands()` 中当 `transform_updated == true`（`map -> odom` 定位跳变）触发 `rebuildReferenceLocked()` 成功后，同步调用 `core_->reset_path_progress()`，防止 `> 1.0 m` 重定位跳变导致 `prog_idx_` 卡滞。 |
| **F6 (P2-#3)** | **P2** | `usv_nmpc_controller`: `CMakeLists.txt`, `nmpc_constants.hpp`, `world_frame_eso.hpp`, `gp_trust_gate.hpp`, `nmpc_core.{hpp,cpp}`, `nmpc_controller.cpp`, `bench_nmpc.cpp`, `test_nmpc_core.cpp` | ① `CMakeLists.txt` 为 `test_nmpc_plugin` 补齐 `add_dependencies(test_nmpc_plugin usv_nmpc_controller)`；② 删除未使用的 `kFrozenLeadS`、`kBoxFrozenLeadS`、`compensate_delay_prediction`、`filter_velocity_for_mpc`；③ 修正 `gp_trust_gate.hpp` 报错文案 `dob_enabled → eso_enabled`；④ 构造函数按配置初始化 `active_beta_gp_`；⑤ 移除 `NmpcCore::step()` 已废弃的 `ref_input` 冗余参数与 `NmpcController::ref_input_` 冗余成员。 |

> **注（P2-#2 暂不修改）**：`direct_thrust_` 模式下 `behavior_server`（`Spin`）与 `/usv/mppi_thrust` 的既有架构边界沿袭自原 MPPI `mppi_thrust` 链路，不在本次计划中改动；若后续实船需要在直驱模式启用 `Spin` 恢复，再单独规划逆动力学 fallback。

---

## 2. 分阶段执行与门禁计划

### Phase A：`usv_fcu_bridge` 实船安全加固（F1 + F2）

1. **允许修改文件（6 个）**：
   - `src/usv_fcu_bridge/include/usv_fcu_bridge/safety_monitor.hpp`
   - `src/usv_fcu_bridge/src/safety_monitor.cpp`
   - `src/usv_fcu_bridge/src/hold_reverse_guard.cpp`
   - `src/usv_fcu_bridge/src/fcu_bridge_node.cpp`
   - `src/usv_fcu_bridge/test/test_direct_thrust_gate.cpp`
   - `src/usv_fcu_bridge/test/test_hold_reverse_guard.cpp`
2. **新增单元测试**：
   - `RcThrustClampNonNegativeCutsReverseImmediatelyOnTrip`：验证从 `(-25, -25)` 与 `(+10, -25)` 跳闸后当帧立即切断负推力（`1500 µs` / 正向差速不受损），无 312 ms 拖尾；
   - `SlowdownFailSafeZeroTriggersImmediateStop`：验证 `slowdown_scale == 0.0` 时 `immediate_stop` 单周期直跳 `1500 µs`；
   - `DirectReverseBrakingWithoutBaselineTripsAbsAttitudePwmAndRpm`：验证未建立基线时 `direct_reverse_thrust_active = true` 可正常触发绝对俯仰/横滚、RC PWM 与 ESC RPM 三项硬跳闸，且非直驱模式行为 100% 不变。
3. **Advisor Gate A**：
   - 逐行审查 `git diff src/usv_fcu_bridge/`；
   - Clean Release 重编 `usv_fcu_bridge` **0 警告**；
   - `colcon test --packages-select usv_fcu_bridge --return-code-on-test-failure` 全部通过（预计 65+/65+ PASS）；
   - 原子提交 `fix(usv_fcu_bridge): cut reverse lag on trip/failsafe and guard pre-baseline direct braking`。

---

### Phase B：`usv_nmpc_controller` 核心与插件修复（F3 + F4 + F5 + F6）

为保持 Codex 单次调用 ≤ 6 个文件以保证高吞吐与低出错率，拆为两小步执行、统一过 Gate B 后原子提交：

- **Step B-1（核心 6 文件：F3 + F4 + F6 核心）**：
  - `src/usv_nmpc_controller/include/usv_nmpc_controller/{nmpc_constants.hpp,world_frame_eso.hpp,gp_trust_gate.hpp,acados_dynamic_backend.hpp,nmpc_core.hpp}`
  - `src/usv_nmpc_controller/src/{acados_dynamic_backend.cpp,nmpc_core.cpp}`（注：7 个小文件，可拆为 B-1a 头文件+backend 5 文件、B-1b `nmpc_core`+`nmpc_controller`+`bench_nmpc`+`CMakeLists.txt`）
  - 实际拆法（每批 ≤ 5 文件）：
    - **Step B-1**：`nmpc_constants.hpp`, `world_frame_eso.hpp`, `gp_trust_gate.hpp`, `acados_dynamic_backend.{hpp,cpp}`（5 文件）
    - **Step B-2**：`nmpc_core.{hpp,cpp}`, `nmpc_controller.cpp`, `bench_nmpc.cpp`, `CMakeLists.txt`（5 文件）
    - **Step B-3**：`test_nmpc_core.cpp`, `test_nmpc_plugin.cpp` + 构建测试闭环（2 文件）
- **新增单元测试**：
  - `test_nmpc_core.cpp`：
    1. `NotifyZeroThrustResetsAnchorAndWindowPreservingEso`：验证实发零推力通知后恢复首帧推力 `|T| <= dT_max * 0.05 + 1e-3`，且不破坏既有 ESO/TrustGate 估计；
    2. `WindowJitterTriggersOn4thTickAndScalesGp`：验证 `4 × 0.048 s = 0.192 s` 在第 4 帧准时触发窗口更新而非滑落至第 5 帧，且不同 `dt` 抖动下无异常；
    3. `HeadingJumpCollisionRollbackIsSideEffectFreeAndCommitResetsPolicy`：验证 `heading_jump` 遇碰撞拦截时 `core` 热启动与 `policy_` 状态均零副作用（与 shadow 误差 `≤ 1e-12`），而正常提交时 PPO 历史干净重置。
  - `test_nmpc_plugin.cpp`：
    1. 扩展 `ObstacleCollisionZeroThrustAndThrow`：障碍清除 100 ms 后恢复首帧 `computeVelocityCommands()` 成功且 `|T_left|, |T_right| <= 80 * 0.05 + 1e-2`（平滑从 0 N 起步）；
    2. 新增 `TransformJumpResetsPathProgress`：在 `map -> odom` TF 发生 `2.0 m` 跳变后验证插件成功重建参考并正常推进控制输出。
- **Advisor Gate B**：
  - 逐行审查 `git diff src/usv_nmpc_controller/`；
  - Clean Release 重编（`rm -rf build/usv_nmpc_controller install/usv_nmpc_controller`）**0 警告**；
  - `colcon test --packages-select usv_nmpc_controller --return-code-on-test-failure` 全部通过（预计 21+/21+ PASS）；
  - `ldd` 检查 0 `not found` / 0 OpenSSL；
  - `ros2 run usv_nmpc_controller bench_nmpc --iters 200` 20 Hz 基准通过。
  - 原子提交 `fix(usv_nmpc_controller): sync zero-thrust anchor, jitter-safe 0.2s window, rollback-safe heading jump & cleanup`。

---

### Phase C：全工作空间回归与 Headless Gazebo 20 Hz P vs L 验收

1. 全工作空间 13 包 Release 构建（先 `--packages-ignore usv_sim_bringup`，再 `--packages-select usv_sim_bringup`）+ `colcon test --return-code-on-test-failure`（预计 **740+ tests, 0 errors, 0 failures**）。
2. 重跑无头 Gazebo 20 Hz P (`ppo_enabled=false`) vs L (`ppo_enabled=true`) 浮标场闭环对比，核验：
   - 均 `SUCCEEDED`；
   - `solve_to_nav_ratio ≈ 1.00`（真 20 Hz）；
   - `max_thrust_step_delta_N ≤ 4.2 N`、`gp_hash_matched_all == true`、`max_stamp_skew_ms < 100 ms`；
   - `cte_mean` / `cte_max` / `clearance` / `solve_ms` P95 无退化。
3. 核验 `git status` 干净、`/home/trevor/usv_nav2_ws` 零改动，输出完整修复前后对比与验收报告。
