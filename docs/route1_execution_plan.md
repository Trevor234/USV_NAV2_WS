# 路线一执行计划：方案 A（GP + ESO + 动力学 NMPC + PPO）迁入 Nav2 控制器（Advisor + Codex CLI）

> **文档角色**：路线一可逐阶段落地的工程执行规范 · **更新日期**：2026-12-25  
> **上游总纲与契约**：[scheme_a_nav2_migration_plan.md](scheme_a_nav2_migration_plan.md)（严格遵守 `MC-1 ~ MC-6`）  
> **协同角色**：**Gemini Advisor**（架构审定、契约守门、`git diff` 与 Gate 审查） + **Codex CLI Executor**（`auto-deepseek-v4-1-flash-1214`）  
> **唯一开发工作树**：`/home/trevor/usv_nav2_scheme_a_wt`（分支 `feat/scheme-a-controller`）  
> **只读参考源码树**：`/home/trevor/scheme_a/worktrees/usv_scheme_a_v10_routeb_wt`（与 `/ssd/USV/usv_rl/artifacts/gp/pooled/gp_snapshot.json`）

---

## 1. 范围锁定、命名规范与协同工作流

本计划将方案 A（默认基于 **`v10.3 Route B`**，同时向下兼容 `v9_fix` 策略快照 JSON）的 **GP + 双假设 WF-ESO + acados 3-DOF SQP-RTI NMPC + $\mathbb{Z}_2$ 等变 PPO** 完整迁入 `usv_nav2_ws`，注册为标准 Nav2 控制器插件 **`nmpc_controller`**（包 `usv_nmpc_controller`，类 `usv_nmpc_controller::NmpcController`）。

### 1.1 强制遵守的简化与标准 Nav2 边界

1. **只增 1 个端侧包（`src/usv_nmpc_controller`）**：仅新建 `src/usv_nmpc_controller`（`ament_cmake`、C++17、`-Wall -Wextra -Wpedantic`），将精简后的 `acados_generated/dynamic/` 编译为该包**私有静态库**，不再单拆 `usv_acados` 包；活跃端侧包由 11 个变为 12 个，零 Gazebo/VRX/上游 `nav2_bringup` 依赖。
2. **零改动 Nav2 拓扑与行为树**：完整保留 `bt_navigator → planner_server → smoother_server → controller_server → stamped_velocity_smoother → collision_monitor → fcu_bridge`，不修改行为树 XML，不引入双进程 `regulator`/`p1_solver_worker`、自定义消息包 `usv_research_interfaces` 或 WeAct 电源节点。
3. **Nav2 参数绝对优先（MC-1 / MC-2）**：全部船体、19 项水动力、推力与巡航参数只从 `usv_nav2_bringup/config/usv_vehicle_params.yaml` 经 `param_builder.py` 注入；启动时用运行时水动力计算 `canonical_nominal_hydro_sha256`，若与 GP 快照内 `nominal_model_hash` 不一致，**坚持采用 Nav2 参数并自动将 GP 降级为 `zero_fallback` + 打印 `WARN`**。
4. **复用现有推力话题与最小安全修补**：复用既有 `/usv/mppi_thrust`（`geometry_msgs/msg/Vector3Stamped`，`frame_id="base_link"`，`x=T_L, y=T_R`）直通话题，使 `usv_sim_bringup/scripts/sim_mppi_thrust.py` 无需重写即可直接跑 Gazebo 闭环；在 `usv_fcu_bridge/src/fcu_bridge_node.cpp` 做约 25 行最小安全门控，补齐推力直通模式下的 `collision_monitor` 急停与 `HoldReverseGuard` 防倒车保护。

### 1.2 协同工作流（Gemini Advisor + Codex CLI Executor）

每个 Milestone 严格按以下 4 步闭环推进，**禁止跨阶段盲改、禁止跳过 Advisor Gate**：

1. **Advisor 下发边界化指令**：Gemini Advisor 依据本计划对应 Milestone，明确允许改动的文件边界、接口签名、MC-1~MC-6 红线与验收命令，组装提示词交给 Executor。
2. **Codex CLI Executor 执行实施**：使用指定模型 `auto-deepseek-v4-1-flash-1214` 在 worktree 根目录非交互运行：
   ```bash
   codex exec -m auto-deepseek-v4-1-flash-1214 \
     -C /home/trevor/usv_nav2_scheme_a_wt \
     -s danger-full-access \
     "<本 Milestone 精确任务说明与文件边界>"
   ```
   > 注：本机 Ubuntu 24.04 AppArmor 限制非特权 userns，因此采用 `-s danger-full-access`，由 Advisor 通过分阶段文件白名单与事后 `git diff` / 只读源树核验严格兜底。
3. **本地构建与自动化验证**：在 `/home/trevor/usv_nav2_scheme_a_wt` 执行对应 Milestone 的 `colcon build` / `colcon test` / `ldd` / 基准与仿真验收命令，保存完整输出。
4. **Gemini Advisor Gate 审查与提交**：
   - 核对 `git diff` 与 `git status`（确认仅触碰本阶段白名单文件，`/home/trevor/usv_nav2_ws` 与 `/home/trevor/scheme_a` 零改动）；
   - 核对契约合规性（`MC-1 ~ MC-6`、`AGENTS.md`、`-Wall -Wextra -Wpedantic` 零警告、无仿真依赖、无硬编码旧路径/凭据）；
   - Gate PASS 后，由 Advisor 在 `feat/scheme-a-controller` 创建原子 commit，再进入下一 Milestone；若 FAIL 则打回明确缺陷清单交 Codex CLI 修复复审。

### 1.3 冻结模型资产清单（已核验 SHA-256）

从只读源树拷贝至 `src/usv_nmpc_controller/models/` 并由 `CMakeLists.txt` 安装到 `share/usv_nmpc_controller/models/`：

| 本地目标文件 | 源路径 | SHA-256（启动强校验） | 说明 |
| --- | --- | --- | --- |
| `models/gp_snapshot.json` | `/ssd/USV/usv_rl/artifacts/gp/pooled/gp_snapshot.json` | `0458ff42752f45838b2c5c1f866533027d450a13ee7da087ea26378ea8f7578e` | `gp-snapshot-v1`，64 诱导点/通道，`nominal_model_hash=d35a427ae62e643940e04d055e6a1e9f21dbb6d8dace0fe13cd5ffbf366da84c`（与当前 `usv_vehicle_params.yaml` 19 项水动力一致） |
| `models/route_b_policy_v10_3_s101.json` | `/home/trevor/scheme_a/worktrees/usv_scheme_a_v10_routeb_wt/build/rl_models_v10_routeb/route_b_pure_4d_v10_3_tier2_s101/best_pareto/route_b_policy.json` | `a6ee02135779e33705fc0248497a1c2fa5ed14832315ad4e3a04197a25dc20da` | `p1-horizon-policy-v4`、`ppo-obs-v5`（80-D）、`tanh`、`route_b_pure_4d` 权重调制策略 |

> 注：若后续湖试需跑 `v9_fix` 对照臂（`d12_2a_horizon_policy.json`），直接通过参数 `ppo_policy_file` / `ppo_policy_sha256` 指定外部路径即可，`HorizonPolicySnapshot` 原生兼容 v3/v4/v5，无需改代码。

---

## 2. 单包目录结构与源码映射 (`src/usv_nmpc_controller`)

```text
src/usv_nmpc_controller/
├── CMakeLists.txt
├── package.xml
├── usv_nmpc_controller.xml               # pluginlib 导出 usv_nmpc_controller::NmpcController
├── third_party/
│   └── acados_generated/
│       └── dynamic/                      # 仅拷贝 dynamic 生成码（C/H + usv_dyn_ocp.json，不含 kinematic）
├── models/
│   ├── gp_snapshot.json
│   ├── route_b_policy_v10_3_s101.json
│   └── manifest.json                     # 记录源文件、SHA-256、nominal_model_hash
├── include/usv_nmpc_controller/
│   ├── acados_dynamic_backend.hpp        # 仅保留 Dynamic 模型（剥离 Kinematic 分支）
│   ├── model_constants.hpp               # 31 维 p_global 偏移常量（不硬编码推力上下界断言）
│   ├── usv_model_dynamic.hpp             # Fossen 3-DOF RK4（与 usv_vehicle_params 一致）
│   ├── p1_input_core.hpp                 # ReferenceInput / ReferenceOptions / build_frozen_reference
│   ├── utils.hpp                         # normalize_angle / quaternion_to_yaw
│   ├── gp_predictor.hpp                  # Titsias Sparse ARD-RBF GP 推理
│   ├── p1_gp_snapshot.hpp                # canonical_nominal_hydro_sha256 + evaluate_gp_horizon + build_gp_rollout_guess
│   ├── p1_world_dob.hpp                  # WorldFrameDob (WF-ESO)
│   ├── p1_gp_trust_gate.hpp              # DualHypothesisGpTrustGate
│   ├── p1_horizon_policy.hpp             # HorizonPolicySnapshot (v3/v4/v5) + WeightModulationState + ObsV4HistoryBuffer
│   └── nmpc_core.hpp                     # ROS-free 确定性 1-tick 核心引擎
├── src/
│   ├── acados_dynamic_backend.cpp        # 合并精简版 model_api + acados_backend（仅 Dynamic）
│   ├── usv_model_dynamic.cpp
│   ├── p1_input_core.cpp
│   ├── utils.cpp
│   ├── gp_predictor.cpp
│   ├── p1_gp_snapshot.cpp
│   ├── p1_horizon_policy.cpp
│   ├── nmpc_core.cpp                     # 串联 ESO/TrustGate -> GP -> PPO -> Reference -> acados
│   ├── nmpc_controller.cpp               # 标准 nav2_core::Controller 插件（仿 mppi_controller.cpp 结构）
│   └── bench_nmpc.cpp                    # 轻量化板端/开发机微基准可执行文件（对标 bench_mppi_cuda）
└── test/
    ├── test_nmpc_core.cpp                # 纯 C++ 核验：acados 隔离、MC-2 哈希冲突降级、离线数值一致性、Z2 对称性
    └── test_nmpc_plugin.cpp              # pluginlib 加载、生命周期、5Hz/20Hz 分频、Costmap 碰撞快检
```

### 2.1 `NmpcCore` 极简接口设计（ROS-free）

```cpp
namespace usv_nmpc_controller {

struct NmpcConfig {
  // 全部由 param_builder.py 从 usv_vehicle_params.yaml 映射（MC-1）
  usv_mpc::HydroParams hydro{};
  double T_min = -25.0, T_max = 25.0, dT_max = 80.0;
  double cruise_speed = 0.8;
  // NMPC 标称代价与步长（N=20, dt=0.2 固化于生成码）
  std::array<double, 6> Q_diag{20.0, 20.0, 50.0, 8.0, 1.0, 8.0};
  std::array<double, 2> R_diag{0.05, 0.05};
  std::array<double, 2> Rd_diag{0.2, 0.2};
  double Qf_scale = 8.0;
  double drag_ff_gain = 0.0;
  // 模块独立开关（MC-4：支持纯标称 / 仅 ESO / P 解析先验 / L 学习策略一键切换）
  bool eso_enabled = true;
  bool gp_enabled = false;
  bool ppo_enabled = false;
  std::string gp_snapshot_file;
  std::string gp_snapshot_sha256;
  std::string ppo_policy_file;
  std::string ppo_policy_sha256;
  p1_dob::WorldFrameDobConfig dob_cfg{};
  p1_gp_trust::GpTrustGateConfig gate_cfg{};
  // 参考与投影
  int reference_start_offset = 1;
  double base_lead_s = 0.20;
};

struct NmpcStepOutput {
  bool valid = false;
  double T_left = 0.0, T_right = 0.0;
  usv_mpc::Vector6d next_state_02s{};           // X_pred.col(1) (t + 0.2 s)
  Eigen::Matrix<double, 6, 21> X_pred{};        // 用于 Costmap 碰撞快检与预测轨迹发布
  double solve_ms = 0.0, policy_ms = 0.0;
  double beta_gp = 0.0;
  bool gp_hash_degraded = false;                // MC-2 冲突自动降级标记
  double q_ct = 0.0, q_psi = 0.0, rd = 0.0, rho_eso = 1.0;
  std::string error;
};

}  // namespace usv_nmpc_controller
```

关键运行时行为规范：
1. **构造期 MC-2 冲突自检**：根据传入 `config.hydro` 调用 `canonical_nominal_hydro_sha256(hydro, 0.2, 4)`；若 `gp_enabled == true` 且加载 `gp_snapshot_file` 时其 `nominal_model_hash` 不匹配，捕获哈希不一致错误，**不覆盖 `config.hydro`**，置 `gp_hash_degraded = true` 并回退为 `GpResidualModel::zero_fallback()`，返回告警文案由 ROS 插件打印 `RCLCPP_WARN`。
2. **每 5 Hz 拍（`dt = 0.2 s`）执行顺序**（严格对齐 `regulator.cpp` 与 `run_ros2_route_b_sil.py`）：
   - ① 若有上一拍状态与执行锚点 `anchor = [T_L_prev, T_R_prev]`：更新 `DualHypothesisGpTrustGate`（双分支 WF-ESO）或单分支 `WorldFrameDob`；
   - ② 计算 `prog_idx = advance_progress(...)`，若 `ppo_enabled && policy_`：构造 80-D `obs-v5`（或 72-D `obs-v4` / 56-D `obs-v3`）→ 推理 `HorizonShapingAction` → 若 `has_cost_weights` 则通过 `update_p_global` 更新 `p_global[19..29]`（严格锁定 `p_global[0..18]` 水动力不变！）；
   - ③ `build_frozen_reference(...)` + `shape_and_unwrap_reference(...)` 生成 `6×21` 参考与 `21` 维路径切向 `chi_path`；
   - ④ `build_gp_rollout_guess(...)` + `evaluate_gp_horizon(...)` 生成 `3×21` 融合残差（`beta_gp * GP + rho_eso^k * ESO`）；
   - ⑤ `AcadosDynamicBackend::set_anchor(anchor)` → `solve(state6, ref, stage_res, q_pi=0, lambda_pi=0, chi_path)` → 校验解有限性 → `accept_candidate()` → 更新 `ObsV4HistoryBuffer` 与 `WeightModulationState`。
3. **航向大跳变保护**：若 `|normalize_angle(psi - ref(2,0))| > 0.75 * pi`，自动重置热启动与 WF-ESO（与 `regulator.cpp:1029` 一致）。

---

## 3. Nav2 插件与最小集成改造清单

### 3.1 `nmpc_controller` 插件行为规范（仿 `mppi_controller.cpp`）

- **插件注册与导出**：
  - Nav2 `controller_plugins` 插件名（`controller_id`）：**`nmpc_controller`**；
  - C++ 实现文件：`src/usv_nmpc_controller/src/nmpc_controller.cpp`，导出类 `usv_nmpc_controller::NmpcController`（继承 `nav2_core::Controller`）。
- **20 Hz 调用 / 5 Hz 求解分频**：
  - `controller_server` 保持 `20.0 Hz` 不变；
  - 插件维护 `last_solve_time_` 与 `cached_out_`：当 `!has_cache_ || elapsed >= 0.195 s` 时调用 `core_->step(...)`；
  - 若 `elapsed > 0.6 s`（暂停恢复），先调用 `core_->reset()` 再求解；
  - 中间 3 拍（`0.05 / 0.10 / 0.15 s`）：直接保持 `cached_out_.T_left / T_right` 发布至 `/usv/mppi_thrust`（**必须填写当前 `clock_->now()` 时间戳，与返回 `TwistStamped` 同时间戳，满足 `sim_mppi_thrust.py` `< 100 ms` 对齐校验！**）；返回值 `TwistStamped` 的 `linear.x / linear.y / angular.z` 由 `X_pred.col(0)` 与 `X_pred.col(1)` 按 `alpha = clamp(elapsed / 0.2, 0.0, 1.0)` 线性插值得到（保持 `header.frame_id = "base_link"`）。
- **`setPlan()` 路径适配**：
  - 复用 `mppi_controller.cpp` 的 `PathTransform` 缓存机制将 `map` 帧 `plan_` 转换到 `local_frame_`（`odom`）；
  - 按 `0.25 m` 弧长重采样，计算每点切向航向与目标速度 `min(cruise_speed_, speed_limit_)`（末端 `approach_distance` 内线性减速至 `min_approach_speed`，避免冲过终点），填充 `usv_mpc::ReferenceInput` 与 `ReferenceCache`；
  - 若新路径终点与旧路径终点距离 `< 0.5 m`（Nav2 周期重规划同一目标），仅更新路径缓存、**保留** ESO 与 PPO 历史状态；否则调用 `core_->reset()`。
- **预测轨迹 `local_costmap` 碰撞快检**：
  - 拷贝 `costmap_->getCostmap()`，检查 `X_pred` 第 `k = 1..20` 步的有向矩形足迹代价（直接复用与 `mppi_math.hpp::footprintCost` 同逻辑的 30 行辅助函数）；若任一步 `cost >= 253`（致命障碍），立即发布零推力到 `/usv/mppi_thrust` 并抛出 `nav2_core::NoValidControl`，交由 Nav2 标准恢复处理。
- **异步遥测（5 ms wall timer，不阻塞控制热路径）**：
  - 发布 `/nmpc/predicted_trajectory`（`nav_msgs/msg/Path`，`odom` 帧）；
  - 发布 `/nmpc/status`（`std_msgs/msg/String` JSON：含 `solve_ms, policy_ms, beta_gp, gp_hash_degraded, q_ct, q_psi, rd, rho_eso, T_left, T_right, collision_blocked`）。

### 3.2 `usv_fcu_bridge` 最小安全门控修补（`src/usv_fcu_bridge/src/fcu_bridge_node.cpp`）

仅修改 `direct_thrust_` 相关 ~25–30 行，**不改变 `mavros_guided_vel` 与 `vrx_thrust` 任何行为，不新增话题**：
1. **取消 `if (direct_thrust_) ... else { cmd_sub_ = ... }` 的互斥分支**：在 `direct_thrust_ == true` 时，**同时**订阅 `/usv/mppi_thrust` 与 `/cmd_vel`；
2. **`onCommand()`**：记录 `vel_gate_time_`、`vel_gate_valid_`、`vel_gate_moving_ = (|linear.x| > 1e-5 || |angular.z| > 1e-5)`；
3. **`publishOutput()`（`direct_thrust_` 分支）**：
   - 若 `!report.active()`、`/cmd_vel` 失效/超时（`>= cmd_timeout_s`）或 `!vel_gate_moving_`（`collision_monitor` 触发 `Stop` 或 Nav2 停船）→ **强制 `thrust = {0.0, 0.0}`**；
   - **防倒车/防抬艏门控**：若 `hold_reverse_guard_` 未许可倒车（`!hold_reverse_report_.permitted`）：
     - 若触发了船艏上翘/RPM 急停（`attitude_tripped || rpm_tripped`）→ 双桨禁止反推：`left = max(0.0, left), right = max(0.0, right)`；
     - 常规导航无许可倒车时，禁止净倒推（若 `left + right < 0.0` 且 `inputs_.u <= 0.10`，等比例截断至 `left + right >= 0.0`，保留正常前向差速转向力矩）。
4. `RcThrust` 维持既有 `1000–2000 µs` 强契约与 `dT_max` 变化率限幅不变。

### 3.3 `usv_nav2_bringup` 与 `usv_sim_bringup` 最小改动点

| 文件 | 最小改动内容 |
| --- | --- |
| `src/usv_nav2_bringup/config/nav2/base.yaml` | `controller_plugins` 追加 `nmpc_controller`；添加 `nmpc_controller` 默认配置块（`plugin: usv_nmpc_controller::NmpcController`，`eso_enabled: true`，`gp_enabled: false`，`ppo_enabled: false`） |
| `src/usv_nav2_bringup/usv_nav2_bringup/param_builder.py` | 新增对 `nmpc_controller` 的参数投影：从 `usv_vehicle_params.yaml` 写入 `vehicle` + 19 项 `hydrodynamics` + `thruster` + `cruise_safe_limits` + `half_length/half_beam` + `legacy_nmpc` 默认代价权重（MC-1） |
| `src/usv_nav2_bringup/usv_nav2_bringup/contracts.py` | 放行 `controller_id in ('FollowPath', 'nmpc_controller')` 搭配 `output_mode == 'mavros_rc_thrust'` + `thrust_input_mode == 'mppi_thrust'` |
| `src/usv_nav2_bringup/launch/{nav2_stack,real_orin,real_usv}.launch.py` | `controller_id` 合法 `choices` 追加 `'nmpc_controller'`；`real_orin.launch.py` 中当 `controller == 'nmpc_controller'` 且 `output_mode == 'mavros_rc_thrust'` 时校验 `thrust_input_mode == 'mppi_thrust'` |
| `src/usv_sim_bringup/launch/sim_nav2.launch.py` | `controller_id` `choices` 追加 `'nmpc_controller'`；`if model == 'fossen_3dof' or controller == 'nmpc_controller':` 启动现有 `sim_mppi_thrust.py` |
| `src/usv_nav2_bringup/config/rosbag_record.yaml` | `control_chain` 追加 `^/nmpc/.*`（`/usv/mppi_thrust` 已在白名单中） |
| `src/usv_nav2_bringup/test/test_vehicle_params.py` & `test_param_builder.py` | `EDGE_PACKAGE_DIRS` 追加 `"usv_nmpc_controller": ("usv_nmpc_controller", "ament_cmake")`；新增参数投影与无仿真依赖测试 |
| `scripts/orin_preflight.sh` & `scripts/deploy/deploy_orin.sh` | 预检 `${ACADOS_SOURCE_DIR:-$HOME/acados}/lib/libacados.so`（ARM64 ELF）；发布脚本追加 `ros2 run usv_nmpc_controller bench_nmpc --iters 5` 冒烟校验 |

---

## 4. 分阶段执行里程碑与 Advisor Gate

所有实施由 **Codex CLI (`auto-deepseek-v4-1-flash-1214`)** 在 `/home/trevor/usv_nav2_scheme_a_wt` 执行，每阶段必须通过 **Gemini Advisor Gate** 审查后方可提交并进入下一阶段。

### Milestone R1-M0：单包 `usv_nmpc_controller` 骨架、`acados` 内嵌与 `NmpcCore` 离线等价性验证
- **允许改动文件边界**：仅新增 `src/usv_nmpc_controller/**`（不碰任何其他包）。
- **Executor 任务**：
  1. 新建 `src/usv_nmpc_controller` 目录、`package.xml`、`CMakeLists.txt`（支持 `ACADOS_SOURCE_DIR` 探测与 `INSTALL_RPATH` 固化）、`usv_nmpc_controller.xml`；
  2. 拷贝 `acados_generated/dynamic/` 最小 C/H 集合与 `models/{gp_snapshot.json, route_b_policy_v10_3_s101.json, manifest.json}`；
  3. 移植并精简动态求解器与 GP/WF-ESO/TrustGate/PPO 源码，编写 `nmpc_core.{hpp,cpp}`、`bench_nmpc.cpp` 与 `test_nmpc_core.cpp`。
- **验证命令**：
  ```bash
  cd /home/trevor/usv_nav2_scheme_a_wt
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select usv_nmpc_controller \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
  source install/local_setup.bash
  colcon test --packages-select usv_nmpc_controller --return-code-on-test-failure
  colcon test-result --verbose
  env -u LD_LIBRARY_PATH ldd install/usv_nmpc_controller/lib/usv_nmpc_controller/bench_nmpc
  ros2 run usv_nmpc_controller bench_nmpc --iters 100
  ```
- **Advisor Gate R1-M0**：
  - `-Wall -Wextra -Wpedantic` 下手写 C++ 0 警告；清空 `LD_LIBRARY_PATH` 下 `ldd` 零 `not found`；
  - `test_nmpc_core` 全绿：包含 ① acados 多实例隔离；② 给定与 `scheme_a` 相同初态/参考/锚点，P（解析先验）与 L（v10.3 Route B）推力输出与原 `scheme_a` 误差 `≤ 1e-11 N`；③ **MC-2 冲突测试**：篡改一项水动力参数（如 `Xu *= 1.1`），验证求解器使用新 `Xu` 且 GP 自动置 `gp_hash_degraded=true` 并回退零残差不崩溃；④ $\mathbb{Z}_2$ 左右舷镜像对称误差 `≤ 1e-12`。

---

### Milestone R1-M1：标准 `nav2_core::Controller` 插件 `nmpc_controller` 实现
- **允许改动文件边界**：仅 `src/usv_nmpc_controller/**`。
- **Executor 任务**：
  1. 参照 `src/usv_mppi_cuda/src/mppi_controller.cpp` 实现 `src/usv_nmpc_controller/src/nmpc_controller.cpp`（类 `usv_nmpc_controller::NmpcController`）；
  2. 完成 20 Hz/5 Hz 节拍分频、TF 缓存（`map → odom`）、`setPlan()` 0.25 m 等弧长重采样与 `setSpeedLimit()` 映射、`local_costmap` 20 步足迹碰撞快检、异步遥测（`/nmpc/status`、`/nmpc/predicted_trajectory`、`/usv/mppi_thrust`）；
  3. 编写 `test/test_nmpc_plugin.cpp`。
- **验证命令**：
  ```bash
  cd /home/trevor/usv_nav2_scheme_a_wt
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select usv_nmpc_controller \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
  source install/local_setup.bash
  colcon test --packages-select usv_nmpc_controller --return-code-on-test-failure
  colcon test-result --verbose
  ```
- **Advisor Gate R1-M1**：
  - `pluginlib::ClassLoader<nav2_core::Controller>` 成功加载 `usv_nmpc_controller::NmpcController`；
  - 完整生命周期 `configure → activate → setPlan → computeVelocityCommands (20 拍) → deactivate → cleanup` 全绿；
  - 20 Hz 连续调用 20 拍时，acados 实际求解次数精确为 5 次，每拍输出 `TwistStamped` 均为 `frame_id == "base_link"` 且数值有限；
  - 在预测路径上放置 `cost=254` 障碍物时，插件立即发布零推力并抛出 `nav2_core::NoValidControl`。

---

### Milestone R1-M2：Nav2 Bringup 接入、契约测试与 Gazebo 仿真闭环验证
- **允许改动文件边界**：`src/usv_nav2_bringup/**`（按 §3.3 列表）与 `src/usv_sim_bringup/launch/sim_nav2.launch.py`。
- **Executor 任务**：
  1. 按 §3.3 更新 `base.yaml`、`param_builder.py`、`contracts.py`、`nav2_stack.launch.py`、`real_orin.launch.py`、`real_usv.launch.py`、`rosbag_record.yaml`、`sim_nav2.launch.py`；
  2. 更新 `test_vehicle_params.py`（12 端侧包白名单）与 `test_param_builder.py`（断言 `nmpc_controller` 精确接收 `usv_vehicle_params.yaml` 全部水动力与推力参数）。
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
  # Gazebo 无头闭环对比（nmpc_controller vs FollowPath fossen_3dof）
  ros2 launch usv_sim_bringup sim_nav2.launch.py headless:=true controller_id:=nmpc_controller
  ```
- **Advisor Gate R1-M2**：
  - 全量 `colcon test`（含端侧 12 包无仿真依赖测试、参数投影测试、stamped 契约测试）0 失败；
  - Gazebo 无头闭环跑通航点任务（分别验证 `ppo_enabled=false` 解析先验 P 与 `ppo_enabled=true` 策略 L），`/usv/mppi_thrust` 与 `/cmd_vel_nav` 时间戳对齐 `< 100 ms`，`/nmpc/status` 求解零失败，不破坏原有 `FollowPath` MPPI 回归。

---

### Milestone R1-M3：`usv_fcu_bridge` 推力安全门控与 SITL 故障注入验证
- **允许改动文件边界**：仅 `src/usv_fcu_bridge/src/fcu_bridge_node.cpp` 与 `src/usv_fcu_bridge/test/**`。
- **Executor 任务**：
  1. 按 §3.2 最小修改 `src/usv_fcu_bridge/src/fcu_bridge_node.cpp`（`direct_thrust_` 同步订阅 `/cmd_vel` 做急停门控 + `HoldReverseGuard` 负推力钳位）；
  2. 在 `src/usv_fcu_bridge/test/` 新增直通推力安全门控单测（涵盖：`/cmd_vel` 被置零即截零推力、`/cmd_vel` 超时即截零、无许可净反推钳位、船艏上翘急停双桨禁止反推、`MANUAL` 模式契约校验）。
- **验证命令**：
  ```bash
  cd /home/trevor/usv_nav2_scheme_a_wt
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select usv_fcu_bridge \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
  source install/local_setup.bash
  colcon test --packages-select usv_fcu_bridge --return-code-on-test-failure
  colcon test-result --verbose
  ```
- **Advisor Gate R1-M3**：
  - `usv_fcu_bridge` 全部单测通过，且原有 `mavros_guided_vel` 与 `vrx_thrust` 用例零回归；
  - ArduRover SITL（`output_mode:=mavros_rc_thrust thrust_input_mode:=mppi_thrust controller_id:=nmpc_controller`）故障注入测试通过：FCU 非 `MANUAL`、障碍 `STOP`、里程计超时、指令超时均输出中位 `1500 µs`（释放通道）。

---

### Milestone R1-M4：Jetson Orin Nano Super（ARM64）编译与部署验证
- **允许改动文件边界**：`scripts/orin_preflight.sh` 与 `scripts/deploy/deploy_orin.sh`（及必要的板端文档更新）。
- **Executor / 板端任务**：
  1. 在 Orin 本机确认 aarch64 版 `acados`（`libacados.so`、`libhpipm.so`、`libblasfeo.so`）安装于 `$HOME/acados`（或 `/opt/acados`）；
  2. 更新 `scripts/orin_preflight.sh` 与 `scripts/deploy/deploy_orin.sh`（增加 `acados` 预检与 `bench_nmpc` 冒烟校验）；
  3. 在 Orin 执行端侧构建、单测、ELF `aarch64` / `ldd` 检查与 30 分钟混合稳态压测（MPPI + 水滤波 + NMPC）。
- **验证命令（Orin 本机）**：
  ```bash
  source /opt/ros/jazzy/setup.bash
  scripts/orin_preflight.sh
  scripts/deploy/deploy_orin.sh
  source /home/trevor/usv_nav2_current/install/local_setup.bash
  ros2 run usv_nmpc_controller bench_nmpc --iters 2000
  ```
- **Advisor Gate R1-M4**：
  - `deploy_orin.sh` 全部 ELF 架构为 `ARM aarch64` 且 `ldd` 零 `not found`；
  - Orin 上 `bench_nmpc` 求解 P95 `< 5.0 ms`、P99 `< 10.0 ms`，PPO P99 `< 1.0 ms`；
  - `colcon test --packages-ignore usv_sim_bringup` 全绿，不影响 `FollowPath` M4 基准门禁。

---

### Milestone R1-M5：实船推进器标定、无桨台架与湖试对比（上水前强门禁）
- **前置硬条件（未完成严禁带桨进入 `MANUAL` 闭环）**：
  1. **推进器 PWM（`1000–2000 µs`）–推力–7S 电压标定**：更新 `usv_vehicle_params.yaml` 中的 `thruster` 与 `rc_override`（`steering_gain`、`throttle_gain`、`T_max_forward/reverse`），确认实测符号与中位 `1500 µs` 一致；
  2. **无桨台架检查**：核对 `output_mode:=mavros_rc_thrust thrust_input_mode:=mppi_thrust controller_id:=nmpc_controller` 下，切离 `MANUAL`、遮挡雷达触发 `collision_monitor`、抬起船艏触发 `HoldReverseGuard` 均瞬间回归中位 `1500 µs`；
  3. **湖试配对执行**：按 `docs/lake_trials/field_trials/01_实船对比实验大纲.md` 依次执行：
     - 影子录包校验（无输出，对比 P vs L 耗时与数值一致）→
     - P（`ppo_enabled:=false`）vs L（`ppo_enabled:=true`）R1/R2/R3 配对试验 →
     - `nmpc_controller` vs `FollowPath`（CUDA MPPI）同航线对照。

---

## 5. 风险清单与兜底对策

| 风险 | 触发场景 | 兜底对策 |
| --- | --- | --- |
| Nav2 后续更新水动力导致 GP 失配 | 下次辨识修改了 `usv_vehicle_params.yaml` 中的 `Xu/Xuu/Nr` | **MC-2 自动拦截**：启动时 `nominal_model_hash` 不匹配即自动将 GP 切 `zero_fallback` + `WARN`，保证不崩、不用旧参数，WF-ESO 兜底 |
| Orin `deploy_orin.sh` 清空 `LD_LIBRARY_PATH` 导致 `libacados.so` 加载失败 | 板端发布期 `ldd` 检查或 systemd 启动服务 | 在 `CMakeLists.txt` 显式设置 `INSTALL_RPATH "${ACADOS_LIB_DIR}"` 与 `LINKER:-rpath-link,${ACADOS_LIB_DIR}`，并在 `R1-M0` 本地模拟 `env -u LD_LIBRARY_PATH ldd` 提前验证 |
| 5 Hz NMPC 遇突发近障反应慢于 20 Hz | 航道突发动态障碍 | `local_costmap` 20 步预测碰撞快检 + 下游 50 Hz `collision_monitor` 同步截零推力；复杂障碍水域直接使用标准 `controller_id:=FollowPath`（CUDA MPPI） |
| 实船未标定 `25 N` 推力映射导致 ESO 新息与 GP 门控误判 | 直接用估算增益下水跑 `MANUAL` | `R1-M5` 明确列为上水硬门禁；水试先跑无物理输出的影子回放与 `gp_enabled=false` 纯 ESO 基线，确认正常再开 GP 与 PPO |
