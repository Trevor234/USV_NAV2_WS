# USV NMPC 控制器代码审查修复、特征化重命名与 20 Hz 闭环改造计划

> **文档路径**：`docs/nmpc_controller_refactor_plan.md`  
> **目标工作树**：`/home/trevor/usv_nav2_scheme_a_wt`（分支 `feat/scheme-a-controller`）  
> **协同角色**：Gemini Advisor（设计审定、契约守门、Gate 验收） + Codex CLI Executor（`auto-deepseek-v4-1-flash-1214`）  
> **变更范围**：
> 1. 清除全部过程命名（`scheme_a` / `p1` / `v10_3` / `route_b` / `route1` / `d12`），统一改为特征名称；
> 2. 将 NMPC 控制循环彻底改造为与 Nav2 一致的 **20 Hz 实时闭环求解**（同步修复 `acados` 变化率约束单位 bug）；
> 3. 按顺序修复代码审查发现的全部 **P0（#1、#2、#3 + 补充 P0-0 速率约束单位）+ P1（#4、#5、#6、#7）+ P2（#8、#9）**；
> 4. 全工作空间单测 + 无头 Gazebo 20 Hz 闭环 P（`ppo_enabled=false`）vs L（`ppo_enabled=true`）对比验收。

---

## 1. 特征化重命名规范（清除全部过程字段）

> 保持既有外部 ROS 接口不变：包名 `usv_nmpc_controller`、Nav2 插件名 `nmpc_controller`、导出类 `usv_nmpc_controller::NmpcController`、话题 `/usv/mppi_thrust` / `/nmpc/status` / `/nmpc/predicted_trajectory`、以及 `third_party/acados_generated/dynamic/` 第三方生成文件。

### 1.1 文件重命名映射表

| 原路径（含过程字段） | 新路径（特征名称） | 说明 |
| --- | --- | --- |
| `src/usv_nmpc_controller/include/usv_nmpc_controller/nmpc_v10_constants.hpp` | `src/usv_nmpc_controller/include/usv_nmpc_controller/nmpc_constants.hpp` | NMPC / ESO / TrustGate / PPO 固化常量 |
| `src/usv_nmpc_controller/include/usv_nmpc_controller/p1_input_core.hpp` | `src/usv_nmpc_controller/include/usv_nmpc_controller/reference_trajectory.hpp` | 冻结参考轨迹构建与单调进度缓存 |
| `src/usv_nmpc_controller/src/p1_input_core.cpp` | `src/usv_nmpc_controller/src/reference_trajectory.cpp` | 冻结参考轨迹实现 |
| `src/usv_nmpc_controller/include/usv_nmpc_controller/p1_world_dob.hpp` | `src/usv_nmpc_controller/include/usv_nmpc_controller/world_frame_eso.hpp` | 世界坐标系扩展状态观测器（WF-ESO） |
| `src/usv_nmpc_controller/include/usv_nmpc_controller/p1_gp_trust_gate.hpp` | `src/usv_nmpc_controller/include/usv_nmpc_controller/gp_trust_gate.hpp` | 双假设 GP 置信门控仲裁器 |
| `src/usv_nmpc_controller/include/usv_nmpc_controller/ppo_v10_3_policy.hpp` | `src/usv_nmpc_controller/include/usv_nmpc_controller/ppo_weight_policy.hpp` | $\mathbb{Z}_2$ 等变 PPO 代价权重调制策略 |
| `src/usv_nmpc_controller/src/ppo_v10_3_policy.cpp` | `src/usv_nmpc_controller/src/ppo_weight_policy.cpp` | PPO 策略与解析航向先验实现 |
| `src/usv_nmpc_controller/include/usv_nmpc_controller/generated/gp_m64_weights.hpp` | `src/usv_nmpc_controller/include/usv_nmpc_controller/generated/gp_residual_weights.hpp` | 稀疏 GP 残差均值权重表 |
| `src/usv_nmpc_controller/include/usv_nmpc_controller/generated/ppo_v10_3_weights.hpp` | `src/usv_nmpc_controller/include/usv_nmpc_controller/generated/ppo_policy_weights.hpp` | PPO 网络权重表 |
| `src/usv_nmpc_controller/scripts/export_v10_3_headers.py` | `src/usv_nmpc_controller/scripts/export_weight_headers.py` | 离线权重头文件导出脚本 |
| `docs/scheme_a_nav2_migration_plan.md` | `docs/nmpc_nav2_migration_plan.md` | 迁移总纲与契约文档 |
| `docs/route1_execution_plan.md` | `docs/nmpc_controller_execution_plan.md` | 控制器实施规范文档 |

### 1.2 核心符号与命名空间特征化清理

- **命名空间统一**：`usv_nmpc_controller` 作为全包唯一业务命名空间（将原 `usv_mpc` 命名空间下的 `HydroParams`、`USVDynamicModel`、`ReferenceInput`、`ReferenceCache`、`normalize_angle` 等统一收口至 `usv_nmpc_controller`，消除双命名空间割裂）；
- **类与类型名**：
  - `PpoV103Policy` / `PpoPolicy` → `PpoWeightPolicy`
  - `ObsV5` → `PolicyObservation`
  - `WorldFrameDob` / `WorldFrameDobConfig` → `WorldFrameEso` / `WorldFrameEsoConfig`
- **常量与内部函数名**：
  - `kBoxD12KCrab` / `kBoxD12KKappa` / `kBoxD12PsiMaxRad` / `kBoxD12LeadS` → `kHeadingPriorKCrab` / `kHeadingPriorKKappa` / `kHeadingPriorPsiMaxRad` / `kReferenceLeadS`
  - `kPpoObsV5Dim` / `kPpoHistoryWindowV5Ticks` → `kPpoObsDim` / `kPpoDelayWindowTicks`
  - `compute_v5_delay_8` → `compute_delay_features`
  - `decode_route_b_weights` → `decode_cost_weights`
  - `build_obs_v5` / `reflect_obs_v5` → `build_observation` / `reflect_observation`
  - 重复定义的 `kPiValue` / `kTwoPi` 统一归入 `nmpc_constants.hpp`（`kPi` / `kTwoPi`）。

---

## 2. 控制循环彻底改为 20 Hz 的数学与工程设计

### 2.1 为什么采用「20 Hz 真闭环实时求解 + 预测步长 `0.20 s`（4.0 s 时域）」架构

对现存 `acados` 生成代码、GP 权重与 PPO 权重的实测核查结论：
1. **实测算力完全充裕**：单次 `acados` SQP-RTI 求解在开发机仅 `~0.10–0.20 ms`（Orin 上 `< 2 ms`），以 **20 Hz（50 ms 周期）每拍实时求解**CPU 占用极低；
2. **为何保持预测离散步长 `dt_pred = 0.20 s, N = 20`（不把 OCP 重生成为 `dt = 0.05 s, N = 80`）**：
   - `acados` 内嵌 RK4 与代价缩放 `cost_scaling = 0.2` 对应 `N × dt_pred = 4.0 s` 预测时域（USV 惯性大，4.0 s 前瞻是弯道与避障稳定的物理前提）；若改为 `dt = 0.05 s` 维持 4.0 s 时域需 `N = 80`，不仅需重生成全部 OCP，更会导致 **GP（按 `0.2 s` 一步残差训练）与预训练 80-D PPO（按 `0.2 s` 历史步长训练）双双失效、必须从零重采数据并重训全部模型**；
   - 而采用 **20 Hz 真滚动时域求解（`dt_ctrl = 0.05 s`，`dt_pred = 0.20 s`）** 既让控制器在 Nav2 20 Hz 每一拍都拿到最新位姿/速度/参考/障碍并实时求解输出推力，又 100% 保持 GP 与 PPO 的物理量纲与训练分布一致！

### 2.2 20 Hz 闭环必须同步落地的 5 项数学对齐

1. **彻底移除 5 Hz 分频与 3 拍推力保持**：
   - 删除 `nmpc_controller.cpp` 中的 `elapsed >= 0.195` 节拍门控与推力缓存保持逻辑；
   - `controller_server` 每次 20 Hz 调用 `computeVelocityCommands()` 都**实时调用 `core_->step(state6, ref_input_, ref_cache_, dt_ctrl, effective_cruise)`**，立即执行 20 步有向足迹 `local_costmap` 碰撞快检（突发障碍响应延迟从 `200 ms` 降至 `50 ms`），立即发布当拍最新推力 `/usv/mppi_thrust` 与同时间戳 `TwistStamped`；
   - 仅当 `dt_ctrl <= 0.0 || dt_ctrl > 0.6`（时钟回跳或长时间中断）时调用 `core_->reset()`；
   - 返回的 `TwistStamped` 速度按 `alpha = clamp(dt_ctrl / kNmpcPredDt, 0.0, 1.0)`（20 Hz 下 `0.25`）在 `X_pred.col(0)` 与 `X_pred.col(1)` 之间插值，严格对应 `t + 0.05 s` 预测速度。
2. **修复隐藏 P0 Bug（P0-0）：`acados` 变化率约束 `lh/uh` 单位错误 + 20 Hz 分级速率限幅**：
   - 经核查 `usv_dyn_nmpc_constr_h_0_fun.c`：`h = u - u_prev` 单位为 **N/step**（非 N/s）；原 `acados_dynamic_backend.cpp` 误将 `dT_max = 80.0 N/s` 直接写入 `lh/uh`，实际等价于 `400 N/s` 无约束；
   - 修复为分级限幅：
     - **`stage 0`（执行拍）**：`lh_0 / uh_0 = ±(dT_max * dt_ctrl)`（20 Hz 下 `80 × 0.05 = ±4.0 N/拍`），严格匹配物理推进器与 `fcu_bridge` 的 `80 N/s` 速率契约；
     - **`stage 1..19`（预测步）**：`lh_k / uh_k = ±(dT_max * kNmpcPredDt)`（`80 × 0.20 = ±16.0 N/步`）。
3. **20 Hz Warm-Start 分数步插值移位**：
   - 20 Hz 相邻两拍仅前进 `dt_ctrl = 0.05 s`（预测步长 `0.20 s` 的 `1/4`），不可再直接整列左移 `1` 格；
   - `accept_candidate(solve_res, dt_ctrl)` 按 `alpha = clamp(dt_ctrl / kNmpcPredDt, 0.0, 1.0)` 执行线性插值移位：
     - `warm_x.col(k) = (1 - alpha) * sol.x.col(k) + alpha * sol.x.col(k + 1)`（`k = 0..19`，末列保持 `sol.x.col(20)`）；
     - `warm_u.col(k) = (1 - alpha) * sol.u.col(k) + alpha * sol.u.col(k + 1)`（`k = 0..18`，末列保持 `sol.u.col(19)`）；
     - 当 `dt_ctrl == 0.20`（如离线 5 Hz 单测）时 `alpha = 1.0`，自动退化为精确整格移位，前后完全兼容！
4. **WF-ESO / TrustGate 与 PPO 的 0.20 s 等效积分窗口更新（零重训、零分布漂移）**：
   - 在 `NmpcCore` 内部按实际推进时间累积 `estimator_elapsed_s_` 与区间积分平均推力 `u_accum_ / accum_dt_`（首拍记录起始状态 `window_start_state_`）：
     - 每满 `kEstimatorUpdateDt = 0.20 s`（20 Hz 下精确每 4 拍，允许 `>= 0.195 s` 容差，或在 5 Hz 步长 `dt_ctrl = 0.20 s` 下每拍触发）：用 `(window_start_state_, u_avg_02s, current_state, actual_window_dt)` 更新一次 `DualHypothesisGpTrustGate` 与 `PpoWeightPolicy` 并刷新 `backend_.update_cost_weights(...)`；
     - 在每个 20 Hz 拍中，`acados` 实时使用**当前最新 `x0`、当前最新参考、当前最新 `prev_anchor`、当前最新 ESO/GP 残差（沿当前 `warm_x/warm_u` 的 `psi_k` 实时投影）与最新 PPO 代价权重**完成求解；
     - 优势：WF-ESO 离散极点 `0.85`、GP `0.20 s` 一步残差、PPO 80-D 观测均值/方差与 `max_delta_action = 0.45 / 0.2 s` 全部**100% 物理保真**，同时内环控制与避障实现 **100% 真 20 Hz**。
5. **插件测试与 Gazebo 验收口径升级**：
   - `test_nmpc_plugin.cpp`：原「20 拍精确 5 次求解」断言升级为「**20 Hz 连续 20 拍精确执行 20 次 `acados` 求解（`solve_count == 20`）**，且每拍推力变化满足 `|ΔT| ≤ dT_max * 0.05 + tol`，每拍返回 `TwistStamped` 与 `/usv/mppi_thrust` 同帧 `base_link`、同时间戳」；同时验证在保持节拍不存在的情况下，任意 20 Hz 拍突发障碍都能在 **当拍（50 ms 内）** 立即发零推力并抛 `NoValidControl`。

---

## 3. 审查问题全量修复清单（P0 + P1 + P2）

| 编号 | 级别 | 目标文件 | 修复内容 |
| :---: | :---: | --- | --- |
| **P0-0** | 🔴 严重 | `acados_dynamic_backend.{hpp,cpp}` | `lh/uh` 改为 `±dT_max * dt`（`stage 0` 用 `dt_ctrl`，`stage 1..19` 用 `kNmpcPredDt`），修复原先 `±80 N/step`（400 N/s）未限幅的 bug |
| **P0-1** | 🔴 严重 | `ppo_weight_policy.{hpp,cpp}`、`nmpc_core.{hpp,cpp}`、`test_nmpc_core.cpp` | ① 删除 `nmpc_core.cpp` 重复的 `record_tick()`；② 改为候选状态提交（`prepare_ppo_candidate` + `commit_candidate`，求解失败或碰撞拦截不污染 `history_` / `weight_state_`）；③ 环形缓冲容量扩至 `kPpoDelayWindowTicks + 3 = 11`，`compute_delay_features()` 严格取最新最多 8 个有效回归点；④ 补加多拍连续 `build_observation` 与原版逐维等价性单测（`≤ 1e-12`） |
| **P0-2** | 🔴 严重 | `fcu_bridge_node.cpp`、`direct_thrust_gate.hpp`、`safety_monitor.{hpp,cpp}`、`test_direct_thrust_gate.cpp` | ① `!vel_gate_fresh`（`collision_monitor` `STOP` / 零速 / 超时 / 帧非法）时绕过 `dT_max` 缓降，调用 `rc_->reset()` **当拍瞬时输出中位 `1500 µs`（或释放接管）**；② 增加 `/usv/mppi_thrust` 与 `/cmd_vel` 时间戳对齐校验（`≤ 200 ms`）；③ 订阅 `/cmd_vel_smoothed` 复刻 `sim_mppi_thrust.py` 的 `Slowdown` 比例缩放系数 `scale ∈ [0, 1]` |
| **P0-3** | 🔴 严重 | `fcu_bridge_node.cpp`、`hold_reverse_guard.{hpp,cpp}`、`direct_thrust_gate.hpp`、`test_direct_thrust_gate.cpp` | ① `onCommand()` 在 `direct_thrust_` 同步记录 `vel_gate_linear_x_`；② 高速航行（`u > 0.10 m/s`）且无倒车许可但任一桨请求反推（`T_L < -1e-3 \|\| T_R < -1e-3`）时，保持 `HoldReverseGuard` 姿态/PWM/ESC-RPM 监控激活，杜绝高速强刹尾沉/抬艏漏报 |
| **P1-4** | 🟠 重要 | `nmpc_core.cpp`、`gp_trust_gate.hpp` | ① H1 GP 输入改用 `trust_gate_.h1_filtered_or_prev_velocity(prev_state)`；② `eso_enabled=false && gp_enabled=true` 时令 `beta_gp = 1.0`（不再锁死 `0.5`）；③ 冷启动 `!warm_start` 时用 `USVDynamicModel` 沿锚点前向滚动 20 步计算 `stage_residuals` |
| **P1-5** | 🟠 重要 | `reference_trajectory.{hpp,cpp}`、`nmpc_core.cpp`、`nmpc_controller.cpp` | ① `ReferenceCache` 缓存 `times`，`build_frozen_reference` 直接复用缓存并输出定长 `Eigen::Matrix<double, 6, 21>`，彻底消除 20 Hz 热路径 `std::vector`/`MatrixXd` 堆分配；② 移除 `setPlan()` 顶部的 `publication_mutex_` 阻塞；③ `half_beam_` 缺省值改为 `0.31`（对齐实船 `0.62 m` 船宽）；④ `same_goal` 在统一 `local_frame_` 下比较；⑤ 20 Hz 全拍实时碰撞检查 |
| **P1-6** | 🟠 重要 | `ppo_weight_policy.cpp`、`acados_dynamic_backend.cpp` | ① 解析先验 P（`step_analytic_prior`）的 `lead_s` 统一为 `kReferenceLeadS = 0.20`（消除 P vs L `0.06 s` 混杂项）；② 移除 `acados_dynamic_backend.cpp` 中多余的二次 `wrap_to_pi` 航向解缠 |
| **P1-7** | 🟠 重要 | `param_builder.py`、`test_param_builder.py` | `nmpc_controller` 的 overlay 改为严格白名单（仅允许覆盖 7 个场景参数 + `cruise_speed` / `max_override_speed`），严禁 overlay 覆写 `vehicle` / `hydrodynamics` / `thruster`（MC-1），补加防覆写单测 |
| **P2-8** | 🟡 清理 | `ppo_weight_policy.{hpp,cpp}`、`nmpc_core.cpp` | 精简 `PolicyInput` 为单一权威字段，删除冗余别名字段、未用死字段与零值回退解析函数 |
| **P2-9** | 🟡 清理 | `acados_dynamic_backend.cpp`、`CMakeLists.txt`、`retrain_gp_nav2_hydro.py`、`nmpc_constants.hpp` | ① 常量 `lbu/ubu` 移至 `Impl` 构造期一次设置，头文件改由 CMake `PRIVATE` include dir 引入（去 `../third_party/...`）；② `CMakeLists.txt` 清理重复的 `acados/hpipm/blasfeo` 链接项；③ `retrain_gp_nav2_hydro.py` 移除硬编码本机 scratch 绝对路径，改为 `/tmp/usv_nmpc_gp_retrain`；④ 统一 `kPi`/`kTwoPi` 到 `nmpc_constants.hpp` |

---

## 4. 分阶段执行计划（Advisor + Codex CLI）

每个阶段均由 **Codex CLI (`auto-deepseek-v4-1-flash-1214`)** 在白名单文件内实施，经 **Gemini Advisor Gate** 独立复查并原子提交后，进入下一阶段。

### Phase 1：特征化重命名 + P2（#8、#9）清理
- **文件边界**：`src/usv_nmpc_controller/**`、`docs/**`（`git mv` 重命名两份规划文档并更新交叉引用）。
- **任务**：
  1. 执行 §1.1 全部文件重命名与 §1.2 符号/命名空间统一，确保 `git ls-files src/usv_nmpc_controller docs/` 下零 `scheme_a` / `p1_` / `v10_3` / `route1` 过程命名；
  2. 更新 `export_weight_headers.py` 输出路径与头文件保护宏，重新运行确认生成内容与现有权重逐字节数值一致；
  3. 同步完成 P2-8（`PolicyInput` 精简）与 P2-9（`CMakeLists.txt`、`retrain_gp_nav2_hydro.py`、`nmpc_constants.hpp`、`acados_dynamic_backend.cpp` include 路径）。
- **Advisor Gate 1**：`colcon build --packages-select usv_nmpc_controller` `-Wall -Wextra -Wpedantic` **0 警告**，`colcon test --packages-select usv_nmpc_controller` 全部通过，`grep` 核验源码文件名与公开符号无残留过程字段。

### Phase 2：20 Hz 真闭环改造 + P0-0 / P0-1 + P1-4 / P1-5 / P1-6
- **文件边界**：仅 `src/usv_nmpc_controller/**`。
- **任务**：
  1. **P0-0 + 20 Hz 后端**：`acados_dynamic_backend.{hpp,cpp}` 将 `lbu/ubu` 与 `stage 1..19` 的 `lh/uh = ±dT_max * kNmpcPredDt` 移至构造期，每拍仅按 `dt_ctrl` 设置 `stage 0` 的 `lh/uh = ±dT_max * dt_ctrl`；`accept_candidate(res, dt_ctrl)` 改为按 `alpha = clamp(dt_ctrl / kNmpcPredDt, 0, 1)` 分数步插值移位；移除多余二次航向解缠（P1-6）；
  2. **P0-1 + P1-6 策略层**：`ppo_weight_policy.{hpp,cpp}` 扩容环形缓冲至 11 槽、修复双写并改为候选提交接口（`evaluate_ppo_candidate` + `commit_candidate`）、统一 `step_analytic_prior` 的 `lead_s = 0.20`；
  3. **P1-4 + P1-5 核心引擎与零分配参考**：`reference_trajectory.{hpp,cpp}` 在 `ReferenceCache` 增加 `times` 并提供定长 `Eigen::Matrix<double, 6, 21>` 零堆分配 `build_frozen_reference`；`nmpc_core.{hpp,cpp}` 实现 20 Hz 每拍求解 + `0.20 s` 区间平均推力驱动的 ESO/TrustGate/PPO 更新、H1 滤波速度接线、`eso=false && gp=true` 设 `beta_gp=1.0`、冷启动 RK4 20 步残差滚动；
  4. **P1-5 + 20 Hz 插件**：`nmpc_controller.cpp` 移除 5 Hz 分频与推力保持缓存，改为真 20 Hz 每拍求解 + 20 步碰撞快检 + `0.05 s` 速度插值；移除 `setPlan()` 的 `publication_mutex_`；修正 `half_beam_ = 0.31` 与统一坐标系 `same_goal` 判断；
  5. **单元测试全面升级**：`test_nmpc_core.cpp` 新增多拍 80-D `obs-v5` 逐维等价性、候选回滚（求解失败不污染历史）、`dT_max * dt_ctrl` 20 Hz 速率约束、20 Hz 100 拍（5 s）P/L 闭环测试；`test_nmpc_plugin.cpp` 升级为 20 Hz 20 拍精确 20 次求解与任意拍突发障碍 50 ms 拦截测试。
- **Advisor Gate 2**：洁净重建 **0 警告**，`test_nmpc_core` & `test_nmpc_plugin` 全绿，`env -u LD_LIBRARY_PATH ldd` 0 `not found` / 0 `OpenSSL`，`bench_nmpc --iters 200` 验证 20 Hz 求解延迟与跟踪精度。

### Phase 3：P0-2 / P0-3（`usv_fcu_bridge` 安全加固）+ P1-7（`param_builder.py` MC-1 白名单）
- **文件边界**：`src/usv_fcu_bridge/**`、`src/usv_nav2_bringup/usv_nav2_bringup/param_builder.py`、`src/usv_nav2_bringup/test/test_param_builder.py`。
- **任务**：
  1. **P0-2**：`fcu_bridge_node.cpp` / `direct_thrust_gate.hpp` / `safety_monitor.{hpp,cpp}` 实现 `!vel_gate_fresh` 时立即重置 `RcThrust::last_` 输出中位 `1500 µs`（绕过 `dT_max` 缓降）、`/usv/mppi_thrust` 与 `/cmd_vel` `≤ 200 ms` 时戳一致性检查、订阅 `/cmd_vel_smoothed` 实现 `Slowdown` 比例降速 `scale`；
  2. **P0-3**：`fcu_bridge_node.cpp` / `hold_reverse_guard.{hpp,cpp}` 补齐高速航行下无许可单桨/双桨反推的姿态/PWM/ESC-RPM 实时保护；
  3. **P1-7**：`param_builder.py` 改为 `nmpc_controller` overlay 严格白名单（防覆写水动力/推力），并在 `test_param_builder.py` 增加 MC-1 防覆写断言；
  4. 扩充 `test_direct_thrust_gate.cpp` 与 `test_hold_reverse_guard.cpp`，覆盖瞬时急停、时戳漂移、`Slowdown` 缩放、高速反推姿态跳闸，且保证 `mavros_guided_vel` 与 `vrx_thrust` 零回归。
- **Advisor Gate 3**：`usv_fcu_bridge` 与 `usv_nav2_bringup` 洁净编译 **0 警告**，全部单测 100% 通过。

### Phase 4：全工作空间回归 + 无头 Gazebo 20 Hz P vs L 闭环对比验证
- **验证命令**：
  ```bash
  cd /home/trevor/usv_nav2_scheme_a_wt
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-ignore usv_sim_bringup \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
  colcon build --packages-select usv_sim_bringup \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
  source install/local_setup.bash
  colcon test --return-code-on-test-failure
  colcon test-result --verbose
  ```
- **无头 Gazebo 20 Hz 闭环 P vs L 对比验收**：
  - 分别以 `controller_id:=nmpc_controller ppo_enabled:=false`（P）与 `ppo_enabled:=true`（L）运行浮标场航点闭环；
  - 核验指标：
    1. `controller_server` 稳定 `20.0 Hz`，`/nmpc/status` 求解次数与 `/cmd_vel_nav` 拍数 1:1 匹配（真 20 Hz 求解，而非 1:4）；
    2. `solve_ms` P95 `< 2.0 ms`、`policy_ms` P95 `< 0.2 ms`、`controller_server` CPU 占用健康；
    3. `/usv/mppi_thrust` 与 `/cmd_vel_nav` 时间戳偏移 `< 10 ms`、`frame_id == "base_link"`、推力变化满足 `dT_max`；
    4. `gp_hash_matched == true`、`collision_blocked == 0`、无报错无回滚污染；
    5. 输出修复前后 P vs L 的 `cte_mean`、`cte_max`、浮标净距与求解耗时对比表。
- **Advisor Gate 4**：全工作空间 13 包 `colcon test` 0 失败、Gazebo P & L 双通过、只读源树零改动、工作树洁净。
