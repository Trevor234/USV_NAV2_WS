# 路线一执行计划：方案 A `v10.3 Route B`（GP + ESO + 动力学 NMPC + PPO）迁入 Nav2（Advisor + Codex CLI）

> **文档角色**：路线一可逐阶段落地的工程执行规范（**仅保留 `v10.3 Route B`、编译期全固化零运行时 JSON、基于 Nav2 水动力重训 GP**）  
> **更新日期**：2026-12-25 · **上游总纲与契约**：[nmpc_nav2_migration_plan.md](nmpc_nav2_migration_plan.md)（严格遵守 `MC-1 ~ MC-6`）  
> **协同角色**：**Gemini Advisor**（架构审定、契约守门、`git diff` 与 Gate 审查） + **Codex CLI Executor**（`auto-deepseek-v4-1-flash-1214`）  
> **唯一开发工作树**：`/home/trevor/usv_nav2_scheme_a_wt`（分支 `feat/scheme-a-controller`）  
> **只读参考源码树**：`/home/trevor/scheme_a/worktrees/usv_scheme_a_v10_routeb_wt`

---

## 1. 范围锁定、参数固化分层与协同工作流

本计划只移植 **`v10.3 Route B`**（`obs-v5` 80-D + `tanh` + `route_b_pure_4d` 有界正定代价权重调制），**彻底剔除 `v9`/`v9_fix`、`obs-v3`/`obs-v4`、`hybrid_6d`、GP 方差矩阵 `L_m_inv/L_B_inv` 及全部运行时 JSON 文件加载与 `OpenSSL` 依赖**，以标准 Nav2 控制器插件 **`nmpc_controller`**（单包 `src/usv_nmpc_controller`，类 `usv_nmpc_controller::NmpcController`）接入 `usv_nav2_ws`。

### 1.1 强制遵守的简化与标准 Nav2 边界

1. **只增 1 个端侧包（`src/usv_nmpc_controller`）**：`ament_cmake`、C++17、`-Wall -Wextra -Wpedantic`，将精简后的 `acados_generated/dynamic/` 编译为私有静态库内嵌（不再拆 `usv_acados` 包）；端侧活跃包 11 → 12，零 Gazebo/VRX/上游 `nav2_bringup` 依赖，**零 `OpenSSL` 依赖**。
2. **零改动 Nav2 拓扑与行为树**：完整保留 `bt_navigator → planner_server → smoother_server → controller_server → stamped_velocity_smoother → collision_monitor → fcu_bridge`，不修改行为树 XML，不搬入双进程 `regulator`/`p1_solver_worker`、自定义消息包 `usv_research_interfaces` 或 WeAct 电源节点。
3. **Nav2 水动力绝对优先（MC-1）+ 重训 GP 消除冲突（选项 A）**：
   - 实测核对显示：`v10.3` 原仿真合同（`contract_controlled_sim_energy_v2.json`）采用对称化交叉项 `Yr_dot = Nv_dot = -0.1817725`（哈希 `d35a427a...`），而 `usv_nav2_ws` `usv_vehicle_params.yaml` 采用实船原始辨识非对称项 **`Yr_dot = 0.0, Nv_dot = -0.363545`**（哈希 `88830a20fda2d4dc014a261188d67689b874448f962ba9616acb23373e3e2e95`）；其余 17 项完全一致。
   - **执行方案**：NMPC 与 WF-ESO **无条件采用 Nav2 真值水动力**；在 `R1-M0` 基于 Nav2 真值水动力重新计算残差标签并重训 `M=64` Sparse GP（使出厂即零哈希冲突）；运行时默认 `gp_enabled: true`（选项 A），由 `DualHypothesisGpTrustGate` 在线仲裁 $\beta_{\text{GP}} \in [0, 1]$（若未来 Nav2 水动力再次调整，坚持采用 Nav2 参数，日志打印 `WARN` 并在 `/nmpc/status` 标记 `gp_hash_matched=false`，仍由 TrustGate 自动抑制/降权，并可 `gp_enabled:=false` 随时硬关）。
4. **全定长矩阵零热路径分配**：仅保留 `v10.3 Route B` 后，GP（3×64 均值）与 PPO（80→64→64→4 `tanh` + $O(80)$ 解析反射）全部使用定长 `Eigen::Matrix` / `std::array`，控制热路径零动态堆分配，直接满足 `AGENTS.md`。
5. **复用 `/usv/mppi_thrust` 与最小安全修补**：复用既有 `/usv/mppi_thrust`（`Vector3Stamped`, `frame_id="base_link"`）使 `sim_mppi_thrust.py` 开箱即跑 Gazebo 推力闭环；在 `usv_fcu_bridge/src/fcu_bridge_node.cpp` 补约 25 行安全门控（同步监听 `/cmd_vel` 急停 + `HoldReverseGuard` 防倒车保护）。

### 1.2 三层参数收口规范（消灭大量 JSON 传参）

| 层级 | 来源与承载方式 | 包含参数 | 原则 |
| --- | --- | --- | --- |
| **第 1 层：船体物理与边界**（运行时自动注入） | `usv_vehicle_params.yaml` → `param_builder.py`（**MC-1 唯一真源**） | `mass, Iz, xg, d_thruster`, 19 项 `hydrodynamics`（含 `Yr_dot=0.0, Nv_dot=-0.363545`）, `T_max_forward, T_max_reverse, dT_max`, `half_length, half_beam`, `cruise_speed` | 禁止在 C++ 硬编码覆写；修改实船真值文件即全栈同步生效 |
| **第 2 层：算法常量与冻结权重**（编译期 C++ 固化，**0 运行时 JSON**） | `nmpc_constants.hpp` + 离线脚本生成的 `generated/gp_residual_weights.hpp`（~9.5 KB）与 `generated/ppo_policy_weights.hpp`（~78 KB） | ① `v10.3` NMPC 标称代价：`Q_base={30,85,60,25,1,8}`, `R={0.08,0.20}`, `Rd_base={0.75,0.75}`, `Qf_scale=8.0`, `drag_ff_gain=1.0`, `N=20, dt=0.2`, `frozen_lead_s=0.26`, `derived_from_psi`；<br>② WF-ESO（`pole=0.85, max_force=8.0, max_moment=2.0, max_innov=15/4`）+ TrustGate（`alpha_max=0.08, d0=0.2, s_score=0.12, alpha_beta=0.35, beta_init=0.5, sigma=(0.02,0.02,0.01)`）；<br>③ PPO 安全盒：`Q_ct∈[320,680], Q_psi∈[13.5,28.0], Rd∈[0.95,1.95], rho_eso∈[0.92,0.96], init=(580,15,1.5,0.945), max_delta=0.45, ratio≤44` + 解析先验（`k_crab=0.05, k_kappa=0.50, psi_max=0.25, d12_lead_s=0.20`）；<br>④ GP 均值权重（3×64 诱导点，**剔除不用的 `L_m_inv`/`L_B_inv`**，仅 1,167 doubles）与 PPO MLP 权重（9,604 doubles + `obs_mean/var[80]` + $O(80)$ 解析反射函数） | 彻底取消 9 份合同 JSON、613 KB GP JSON、375 KB PPO JSON 的运行时读盘解析与 `OpenSSL` 校验；保留离线工具 `scripts/export_weight_headers.py`，未来重训 GP/PPO 后一键重新生成头文件编译 |
| **第 3 层：运行期场景开关**（`base.yaml` 仅留 7 个参数） | Nav2 `base.yaml` / `profiles/*.yaml` | `eso_enabled (true)`、`gp_enabled (true)`、`ppo_enabled (true)`、`approach_distance (3.5)`、`min_approach_speed (0.25)`、`transform_tolerance (0.25)`、`enable_costmap_collision_check (true)` | `ppo_enabled:=false` 一键切回解析先验 `P`，方便湖试 P vs L 对比 |

### 1.3 协同工作流（Gemini Advisor + Codex CLI Executor）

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
   - 核对契约合规性（`MC-1 ~ MC-6`、`AGENTS.md`、`-Wall -Wextra -Wpedantic` 零警告、无仿真依赖、无运行时 JSON 读取、无 `OpenSSL` 依赖）；
   - Gate PASS 后，由 Advisor 在 `feat/scheme-a-controller` 创建原子 commit，再进入下一 Milestone；若 FAIL 则打回明确缺陷清单交 Codex CLI 修复复审。

---

## 2. 单包目录结构与核心接口 (`src/usv_nmpc_controller`)

```text
src/usv_nmpc_controller/
├── CMakeLists.txt
├── package.xml                           # 极简依赖：Eigen3 + Nav2 + acados（零 OpenSSL、零 JSON 读盘）
├── usv_nmpc_controller.xml               # pluginlib 导出 usv_nmpc_controller::NmpcController
├── scripts/
│   ├── retrain_gp_nav2_hydro.py          # 离线脚本：按 Nav2 真值水动力重算残差并调用 train_residual_gp 重训 M=64 GP
│   └── export_weight_headers.py          # 离线脚本：将 GP/PPO JSON 导出为 generated/*.hpp（零方差矩阵、零稠密反射阵）
├── third_party/
│   └── acados_generated/
│       └── dynamic/                      # 仅拷贝 dynamic 生成码（C/H + usv_dyn_ocp.json，不含 kinematic）
├── include/usv_nmpc_controller/
│   ├── generated/
│   │   ├── gp_residual_weights.hpp       # ~9.5 KB：基于 Nav2 水动力重训的 3x64 均值 GP 常量表 + 源 SHA-256 注释
│   │   └── ppo_policy_weights.hpp        # ~78 KB：v10.3 s101 (80->64->64->4 tanh) 权重 + obs_mean/var[80]
│   ├── nmpc_constants.hpp                # 全部编译期固化常量（NMPC 标称权重、WF-ESO、TrustGate、PPO 安全盒）
│   ├── acados_dynamic_backend.hpp        # 仅保留 Dynamic 模型（剥离 Kinematic 分支）
│   ├── usv_model_dynamic.hpp             # Fossen 3-DOF RK4（纯头文件/极简实现）
│   ├── reference_trajectory.hpp          # ReferenceInput / ReferenceOptions / build_frozen_reference
│   ├── utils.hpp                         # normalize_angle / quaternion_to_yaw
│   ├── gp_mean_predictor.hpp             # 极简无方差 3x64 Sparse ARD-RBF GP 均值推理（O(M)、零堆分配、Z2 对称化）
│   ├── world_frame_eso.hpp               # WorldFrameEso (WF-ESO)
│   ├── gp_trust_gate.hpp                 # DualHypothesisGpTrustGate
│   ├── ppo_weight_policy.hpp             # 极简定长 80-D obs-v5 + O(80) Z2 反射 + tanh MLP + 斜率护栏（~350 行）
│   └── nmpc_core.hpp                     # ROS-free 确定性 1-tick 核心引擎
├── src/
│   ├── acados_dynamic_backend.cpp        # 合并精简版 model_api + acados_backend（仅 Dynamic）
│   ├── usv_model_dynamic.cpp
│   ├── reference_trajectory.cpp
│   ├── ppo_weight_policy.cpp
│   ├── nmpc_core.cpp                     # 串联 WF-ESO/TrustGate -> GP -> PPO -> Reference -> acados
│   ├── nmpc_controller.cpp               # 标准 nav2_core::Controller 插件（仿 mppi_controller.cpp 结构）
│   └── bench_nmpc.cpp                    # 轻量化板端/开发机微基准可执行文件（对标 bench_mppi_cuda）
└── test/
    ├── test_nmpc_core.cpp                # acados 隔离、固化权重离线等价性、Z2 对称性、MC-1/2 水动力优先级单测
    └── test_nmpc_plugin.cpp              # pluginlib 加载、生命周期、5Hz/20Hz 分频、Costmap 碰撞快检
```

### 2.1 `NmpcCore` 极简接口设计（ROS-free，零文件路径参数）

```cpp
namespace usv_nmpc_controller {

struct NmpcConfig {
  // 全部由 param_builder.py 从 usv_vehicle_params.yaml 运行时注入（MC-1）
  usv_mpc::HydroParams hydro{};
  double T_min = -25.0, T_max = 25.0, dT_max = 80.0;
  double cruise_speed = 0.8;
  // 仅保留 3 个核心模块开关（其余代价/ESO/Gate/PPO 安全盒全部编译期固化于 nmpc_constants.hpp）
  bool eso_enabled = true;
  bool gp_enabled = true;   // 选项 A：默认开启，经 Nav2 水动力重训对齐 + TrustGate 在线仲裁
  bool ppo_enabled = true;  // false 时退化为解析先验 P（d12_2a 基准）
};

struct NmpcStepOutput {
  bool valid = false;
  double T_left = 0.0, T_right = 0.0;
  usv_mpc::Vector6d next_state_02s{};           // X_pred.col(1) (t + 0.2 s)
  Eigen::Matrix<double, 6, 21> X_pred{};        // 用于 Costmap 碰撞快检与预测轨迹发布
  double solve_ms = 0.0, policy_ms = 0.0;
  double beta_gp = 0.0;
  bool gp_hash_matched = true;                  // 核对运行时水动力与固化 GP 训练水动力是否一致
  double q_ct = 0.0, q_psi = 0.0, rd = 0.0, rho_eso = 1.0;
  std::string error;
};

}  // namespace usv_nmpc_controller
```

关键运行时行为规范：
1. **水动力一致性检查（MC-1 / 选项 A）**：构造时校验 `config.hydro` 与 `gp_residual_weights.hpp` 中记录的 19 项训练水动力常量逐项比对（无需 OpenSSL！）；**无论是否一致，求解器与 WF-ESO 均无条件使用 `config.hydro`**；若存在偏差，置 `gp_hash_matched = false` 并在 ROS 插件打印 `RCLCPP_WARN` 提示重新运行 `retrain_gp_nav2_hydro.py`，运行期由 `DualHypothesisGpTrustGate` 自动调节 $\beta_{\text{GP}} \in [0, 1]$ 仲裁。
2. **每 5 Hz 拍（`dt = 0.2 s`）执行顺序**（严格对齐 `v10.3 Route B`）：
   - ① 若有上一拍状态与锚点 `anchor = [T_L_prev, T_R_prev]`：更新 `DualHypothesisGpTrustGate`（双分支 WF-ESO，或 `gp_enabled=false` 时仅更新无 GP 分支）；
   - ② 计算单调投影 `prog_idx`：
     - 若 `ppo_enabled`：定长构造 80-D `obs-v5` → `O(80)` 镜像反射均值 MLP（`tanh` 激活 + `tanh` 压缩）→ 单拍斜率护栏 + `Q_ct/Q_psi ≤ 44` 互锁 → 通过 `update_p_global` 更新 `p_global[19..29]`（严格锁定 `p_global[0..18]` Nav2 水动力不变！）；
     - 若 `!ppo_enabled`：保持解析先验 `P` 标称代价（`Q_ct=85, Q_psi=60, Rd=0.75, rho_eso=0.98`）与解析蟹行/曲率艏向补偿；
   - ③ `build_frozen_reference(...)` + `shape_and_unwrap_reference(...)`（`derived_from_psi`）生成 `6×21` 参考与 `21` 维路径切向 `chi_path`；
   - ④ 沿 20 步滚动猜测计算融合速度残差 `3×21`（`beta_gp * GP_mean + rho_eso^k * ESO`）；
   - ⑤ `AcadosDynamicBackend::set_anchor(anchor)` → `solve(...)` → 校验有限性 → `accept_candidate()` → 原子更新 8 拍定长环形历史缓冲与 `WeightModulationState`。
3. **航向大跳变保护**：若 `|normalize_angle(psi - ref(2,0))| > 0.75 * pi`，自动重置热启动与 WF-ESO。

---

## 3. Nav2 插件与最小集成改造清单

### 3.1 `nmpc_controller` 插件行为规范（仿 `mppi_controller.cpp`）

- **插件注册与导出**：
  - Nav2 `controller_plugins` 插件名（`controller_id`）：**`nmpc_controller`**；
  - C++ 实现文件：`src/usv_nmpc_controller/src/nmpc_controller.cpp`，导出类 `usv_nmpc_controller::NmpcController`（继承 `nav2_core::Controller`）。
- **20 Hz 调用 / 5 Hz 求解分频**：
  - `controller_server` 保持 `20.0 Hz` 不变；
  - 插件维护 `last_solve_time_` 与 `cached_out_`：当 `!has_cache_ || elapsed >= 0.195 s` 时调用 `core_->step(...)`；若 `elapsed > 0.6 s` 先 `core_->reset()`；
  - 中间 3 拍（`0.05 / 0.10 / 0.15 s`）：保持 `cached_out_.T_left / T_right` 发布至 `/usv/mppi_thrust`（**填写与返回 `TwistStamped` 相同的 `clock_->now()` 时间戳，满足 `sim_mppi_thrust.py` `< 100 ms` 对齐校验**）；返回 `TwistStamped`（`header.frame_id = "base_link"`）由 `X_pred.col(0)` 与 `X_pred.col(1)` 按 `alpha = clamp(elapsed / 0.2, 0.0, 1.0)` 线性插值。
- **`setPlan()` 路径适配**：
  - 复用 `mppi_controller.cpp` 的 `PathTransform` 缓存机制将 `map` 帧 `plan_` 转换到 `odom` 帧；
  - 按 `0.25 m` 等弧长重采样，计算每点切向航向与目标速度 `min(cruise_speed_, speed_limit_)`（末端 `approach_distance` 内线性减速至 `min_approach_speed`）；
  - 新旧路径终点距离 `< 0.5 m`（周期重规划同一目标）时保留 ESO 与 PPO 历史状态；否则调用 `core_->reset()`。
- **预测轨迹 `local_costmap` 碰撞快检**：
  - 若 `enable_costmap_collision_check == true`，检查 `X_pred` 第 `k = 1..20` 步的有向矩形足迹代价；任一步 `cost >= 253` 时立即发零推力并抛出 `nav2_core::NoValidControl`。
- **异步遥测（5 ms wall timer，不阻塞控制热路径）**：
  - 发布 `/nmpc/predicted_trajectory`（`nav_msgs/msg/Path`，`odom` 帧）；
  - 发布 `/nmpc/status`（`std_msgs/msg/String` JSON：含 `solve_ms, policy_ms, beta_gp, gp_hash_matched, q_ct, q_psi, rd, rho_eso, T_left, T_right, collision_blocked`）。

### 3.2 `usv_fcu_bridge` 最小安全门控修补（`src/usv_fcu_bridge/src/fcu_bridge_node.cpp`）

仅修改 `direct_thrust_` 相关 ~25–30 行，**不改变 `mavros_guided_vel` 与 `vrx_thrust` 任何行为，不新增话题**：
1. 在 `direct_thrust_ == true` 时**同时**订阅 `/usv/mppi_thrust` 与 `/cmd_vel`；
2. `onCommand()` 记录 `vel_gate_time_`、`vel_gate_valid_`、`vel_gate_moving_ = (|linear.x| > 1e-5 || |angular.z| > 1e-5)`；
3. `publishOutput()`（`direct_thrust_` 分支）：
   - `!report.active()`、`/cmd_vel` 失效/超时或 `!vel_gate_moving_`（`collision_monitor` 急停或停船）→ **强制 `thrust = {0.0, 0.0}`**；
   - `hold_reverse_guard_` 未许可倒车时：触发上翘/RPM 急停则双桨禁止反推（`max(0.0, T)`）；常规无许可则禁止净倒推（`T_L + T_R < 0` 且 `u <= 0.10` 时钳位至 `T_L + T_R >= 0`，保留前向差速转向）。
4. `RcThrust` 保持 `1000–2000 µs` 契约与 `dT_max` 变化率限幅不变。

### 3.3 `usv_nav2_bringup` 与 `usv_sim_bringup` 最小改动点

| 文件 | 最小改动内容 |
| --- | --- |
| `src/usv_nav2_bringup/config/nav2/base.yaml` | `controller_plugins` 追加 `nmpc_controller`；添加仅含 7 个极简参数的 `nmpc_controller` 配置块（`plugin: usv_nmpc_controller::NmpcController`，`eso_enabled: true`, `gp_enabled: true`, `ppo_enabled: true`） |
| `src/usv_nav2_bringup/usv_nav2_bringup/param_builder.py` | 新增 `nmpc_controller` 参数投影：从 `usv_vehicle_params.yaml` 写入 `vehicle` + 19 项 `hydrodynamics` + `thruster` + `cruise_safe_limits` + `half_length/half_beam`（MC-1） |
| `src/usv_nav2_bringup/usv_nav2_bringup/contracts.py` | 放行 `controller_id in ('FollowPath', 'nmpc_controller')` 搭配 `output_mode == 'mavros_rc_thrust'` + `thrust_input_mode == 'mppi_thrust'` |
| `src/usv_nav2_bringup/launch/{nav2_stack,real_orin,real_usv}.launch.py` | `controller_id` 合法 `choices` 追加 `'nmpc_controller'` |
| `src/usv_sim_bringup/launch/sim_nav2.launch.py` | `controller_id` `choices` 追加 `'nmpc_controller'`；`if model == 'fossen_3dof' or controller == 'nmpc_controller':` 启动现有 `sim_mppi_thrust.py` |
| `src/usv_nav2_bringup/config/rosbag_record.yaml` | `control_chain` 追加 `^/nmpc/.*` |
| `src/usv_nav2_bringup/test/test_vehicle_params.py` & `test_param_builder.py` | `EDGE_PACKAGE_DIRS` 追加 `"usv_nmpc_controller": ("usv_nmpc_controller", "ament_cmake")`；新增参数投影与无仿真依赖测试 |
| `scripts/orin_preflight.sh` & `scripts/deploy/deploy_orin.sh` | 预检 `${ACADOS_SOURCE_DIR:-$HOME/acados}/lib/libacados.so`（ARM64 ELF）；发布脚本追加 `ros2 run usv_nmpc_controller bench_nmpc --iters 5` 冒烟校验 |

---

## 4. 分阶段执行里程碑与 Advisor Gate

所有实施由 **Codex CLI (`auto-deepseek-v4-1-flash-1214`)** 在 `/home/trevor/usv_nav2_scheme_a_wt` 执行，每阶段必须通过 **Gemini Advisor Gate** 审查后方可提交并进入下一阶段。

### Milestone R1-M0：按 Nav2 水动力重训 GP、固化 C++ 权重头与 `NmpcCore` 离线验证
- **允许改动文件边界**：仅新增 `src/usv_nmpc_controller/**`（不碰其他包，不改只读源树 `/home/trevor/scheme_a` 与 `/ssd/USV`）。
- **Executor 任务**：
  1. **重训 Nav2 对齐版 GP**：编写 `scripts/retrain_gp_nav2_hydro.py`，复用 `/ssd/USV/usv_rl/.venv/bin/python` 与 `scheme_a` 的 `collect_residual_dataset.py` + `train_residual_gp.py --symmetrize-z2 --force-m 64`，将标称水动力替换为 `usv_vehicle_params.yaml` 真值（`Yr_dot=0.0, Nv_dot=-0.363545`，目标哈希 `88830a20fda2d4dc014a261188d67689b874448f962ba9616acb23373e3e2e95`），在临时 scratch 目录产出重训后的 `gp_snapshot_nav2.json` 并记录校准集 RMSE/MAE/Coverage95；
  2. **离线导出编译期常量头**：编写 `scripts/export_weight_headers.py`，从重训后的 `gp_snapshot_nav2.json`（只取均值参数，零方差阵）与冻结的 `v10.3 Route B` `route_b_policy.json`（SHA-256 `a6ee0213...`）生成 `include/usv_nmpc_controller/generated/{gp_residual_weights.hpp, ppo_policy_weights.hpp}`；
  3. **构建精简单包**：搭建 `package.xml`、`CMakeLists.txt`（零 OpenSSL、固化 `INSTALL_RPATH`）、`usv_nmpc_controller.xml`、内嵌 `acados_generated/dynamic/`、`nmpc_constants.hpp`、`acados_dynamic_backend`、定长 `gp_mean_predictor` + `ppo_weight_policy`、`nmpc_core`、`bench_nmpc` 与 `test_nmpc_core.cpp`。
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
  - `-Wall -Wextra -Wpedantic` 下手写 C++ 0 警告；清空 `LD_LIBRARY_PATH` 下 `ldd` 零 `not found` 且**不链接 `libcrypto`/`libssl`**；
  - 重训后的 GP 在校准集上 RMSE 与原对称化 GP 相当或更优，且 `gp_residual_weights.hpp` 记录的 19 项水动力与 `usv_vehicle_params.yaml` 逐项相等；
  - `test_nmpc_core` 全绿：① acados 多实例隔离；② 固化 PPO（定长 $O(80)$ 反射）输出与原 `route_b_policy.json` 推理误差 `≤ 1e-12`；③ 固化 GP 均值输出与重训快照误差 `≤ 1e-12`；④ $\mathbb{Z}_2$ 左右舷镜像对称误差 `≤ 1e-12`；⑤ **MC-1 水动力优先测试**：传入修改后的 `Xu` 时，求解器立即使用新 `Xu` 且置 `gp_hash_matched=false`、TrustGate 正常仲裁不崩溃。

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
  - 20 Hz 连续调用 20 拍时，acados 实际求解次数精确为 5 次，每拍返回 `TwistStamped` 均为 `frame_id == "base_link"` 且有限；
  - 预测轨迹触碰 `cost=254` 障碍时立即发零推力并抛 `nav2_core::NoValidControl`。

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
  ros2 launch usv_sim_bringup sim_nav2.launch.py headless:=true controller_id:=nmpc_controller
  ```
- **Advisor Gate R1-M2**：
  - 全量 `colcon test`（含端侧 12 包无仿真依赖测试、参数投影测试、stamped 契约测试）0 失败；
  - Gazebo 无头闭环跑通航点任务（验证 `ppo_enabled=false` 解析先验 P 与 `ppo_enabled=true` `v10.3` 策略 L），`/usv/mppi_thrust` 与 `/cmd_vel_nav` 时间戳对齐 `< 100 ms`，`/nmpc/status` 中 `gp_hash_matched=true` 且求解零失败。

---

### Milestone R1-M3：`usv_fcu_bridge` 推力安全门控与 SITL 故障注入验证
- **允许改动文件边界**：仅 `src/usv_fcu_bridge/src/fcu_bridge_node.cpp` 与 `src/usv_fcu_bridge/test/**`。
- **Executor 任务**：
  1. 按 §3.2 最小修改 `src/usv_fcu_bridge/src/fcu_bridge_node.cpp`（`direct_thrust_` 同步订阅 `/cmd_vel` 急停门控 + `HoldReverseGuard` 负推力钳位）；
  2. 在 `src/usv_fcu_bridge/test/` 新增直通推力安全门控单测。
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
  - `usv_fcu_bridge` 全部单测通过，原有 `mavros_guided_vel` 与 `vrx_thrust` 用例零回归；
  - ArduRover SITL 故障注入测试通过：FCU 非 `MANUAL`、障碍 `STOP`、里程计超时、指令超时均输出中位 `1500 µs`。

---

### Milestone R1-M4：Jetson Orin Nano Super（ARM64）编译与部署验证
- **允许改动文件边界**：`scripts/orin_preflight.sh` 与 `scripts/deploy/deploy_orin.sh`。
- **Executor / 板端任务**：
  1. 在 Orin 本机确认 aarch64 版 `acados` 安装于 `$HOME/acados`（或 `/opt/acados`）；
  2. 更新 `scripts/orin_preflight.sh` 与 `scripts/deploy/deploy_orin.sh`（增加 `acados` 预检与 `bench_nmpc` 冒烟校验）；
  3. 在 Orin 执行原子发布、ELF/ldd 检查与 30 分钟压测。
- **Advisor Gate R1-M4**：
  - `deploy_orin.sh` 全部 ELF 为 `ARM aarch64` 且 `ldd` 零 `not found`；
  - Orin 上 `bench_nmpc` 求解 P95 `< 5.0 ms`、P99 `< 10.0 ms`，PPO P99 `< 0.5 ms`（$O(80)$ 反射后更快）。

---

### Milestone R1-M5：实船推进器标定、实船 GP 迭代与湖试对比
- **前置硬条件（未完成严禁带桨进入 `MANUAL` 闭环）**：
  1. **推进器 PWM（`1000–2000 µs`）–推力–7S 电压标定**：更新 `usv_vehicle_params.yaml` 中的 `thruster` 与 `rc_override`；
  2. **无桨台架检查**：核对切离 `MANUAL`、遮挡雷达触发 `collision_monitor`、抬起船艏触发 `HoldReverseGuard` 均瞬间回归中位 `1500 µs`；
  3. **实船数据迭代 GP（可选但推荐）**：利用湖试辨识航次录包，再跑一次 `retrain_gp_nav2_hydro.py` + `export_weight_headers.py` 刷新 `gp_residual_weights.hpp`，即完成从仿真 GP 到实船 GP 的零架构改动升级；
  4. **湖试配对执行**：影子录包校验 → `ppo_enabled:=false` (P) vs `ppo_enabled:=true` (L) 配对 → `nmpc_controller` vs `FollowPath`（CUDA MPPI）同航线对照。

---

## 5. 风险清单与兜底对策

| 风险 | 触发场景 | 兜底对策 |
| --- | --- | --- |
| 实船后续再次更新水动力参数 | 辨识后修改 `usv_vehicle_params.yaml` 中的 `Xu/Xuu/Nr` | **MC-1 + 选项 A**：NMPC 与 ESO 立即生效新水动力，`gp_hash_matched=false` 打印 `WARN` 提示重跑 `retrain_gp_nav2_hydro.py` + `export_weight_headers.py`，运行期由 TrustGate $\beta_{\text{GP}}$ 自动仲裁（且可 `gp_enabled:=false` 硬关） |
| 重训 GP 影响 `v10.3` 预训练 PPO 适配度 | Nav2 非对称交叉项（9%）与原训练环境有细微差异 | PPO 的 80-D `obs-v5` 是在**全船体域随机化 + 硬件非理想应力**下训练的，对 9% 惯量交叉项差异高度鲁棒；且在 `R1-M0` 与 `R1-M2` 均会做 P vs L 闭环实测对比验证正向收益 |
| Orin `deploy_orin.sh` 清空 `LD_LIBRARY_PATH` | 板端发布期 `ldd` 检查或 systemd 启动 | `CMakeLists.txt` 显式固化 `INSTALL_RPATH "${ACADOS_LIB_DIR}"` 并在 `R1-M0` 用 `env -u LD_LIBRARY_PATH ldd` 提前验收 |
| 实船未标定 `25 N` 推力映射 | 直接用估算增益跑 `MANUAL` | `R1-M5` 设为上水强门禁，先标定与影子回放再带桨闭环 |
