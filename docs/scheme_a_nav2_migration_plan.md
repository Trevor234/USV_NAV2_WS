# 方案 A（GP + ESO + NMPC + PPO）迁移至 USV Nav2 框架：迁移契约与三路线极简实施计划

> **文档状态**：v2（纳入迁移契约、Nav2 源码核查与架构极简化收敛） · **更新日期**：2026-12-25  
> **开发 Worktree**：`/home/trevor/usv_nav2_scheme_a_wt`（分支 `feat/scheme-a-controller`，基于 `usv_nav2_ws` `main@0a00623`）  
> **参考源码树（只读）**：`/home/trevor/scheme_a`（`v10.3 Route B` / `v9_fix`）

---

## 1. 迁移契约（Migration Contract · 强制约束）

以下 6 条契约适用于路线 1、路线 2 与路线 3 的全部设计与编码阶段，违反任一条款不得合入：

### MC-1 · 参数唯一真源：Nav2 绝对优先
- `src/usv_nav2_bringup/config/usv_vehicle_params.yaml` 是全船所有物理与运行参数的**唯一真源**（含 19 项水动力、`vehicle`、`thruster`、`rc_override`、`kinematic_limits`、`cruise_safe_limits`、`footprint`、`safety`、`mavros_contract`、`propulsion_monitor`、`hold_reverse`）。
- **冲突裁决铁律**：当 `scheme_a` 的任何参数（`usv_params_B.yaml`、`mpc_params_A/B.yaml`、`model_constants.hpp`、`regenerate_acados_codegen.py` 默认值、GP/PPO 快照元信息）与 `usv_vehicle_params.yaml` 存在任何不一致时，**无条件以 `usv_nav2_ws` 当前配置为准**。严禁将 `scheme_a` 旧参数反向覆盖至 `usv_nav2_ws`，严禁控制器私自加载第二份船体参数文件。

### MC-2 · 水动力/约束变更时的联动降级规则
- 当前核查：19 项水动力参数两边一致；差异项（船体 `1.21×0.62 m`、`tau_r=0.40 s`、PWM `1000–2000 µs`、电源 `/mavros/battery` 7S）一律按 Nav2 真值执行。
- 未来若 `usv_vehicle_params.yaml` 更新了水动力系数：
  1. `acados` 动力学模型的 19 项水动力均由运行时 `p_global[0..18]` 下发，**无需重新 codegen**；
  2. 若由 `usv_vehicle_params.yaml` 计算出的 `nominal_model_hash` 与冻结 GP 快照记录的 `nominal_model_hash` 不一致，**严禁回退使用旧水动力参数**——控制器必须坚持使用 Nav2 水动力参数，同时**自动将 GP 安全降级为 `zero_fallback`**（输出明确 `WARN` 提示重新采集/重训 GP，由标称模型 + ESO 兜底）；
  3. 放开 `scheme_a` 旧 `model_constants.hpp` 中对 `±25 N / 80 N/s` 的死板相等断言，改为从 `param_builder.py` 读取 `usv_vehicle_params.yaml` 约束并通过 `lbu/ubu/lh/uh` 运行时下发（仅校验物理合法性：`T_min < 0 < T_max, dT_max > 0`）。

### MC-3 · 严格保持 Nav2 标准结构，不随意更改
- **链路拓扑零改动**：完整保留 Nav2 标准结构：
  `bt_navigator → planner_server → smoother_server → controller_server → stamped_velocity_smoother → collision_monitor → fcu_bridge`。
- **禁止增加非标准架构元素**：
  - 不引入 `scheme_a` 的双进程 `regulator` / `p1_solver_worker`、自定义消息包 `usv_research_interfaces`、事务 generation、证据账本 Sink、WeAct 电源节点或 `usv_safety`；
  - 不修改标准行为树（`usv_nav_to_pose.xml` / `usv_nav_through_poses.xml`）塞入自定义自动切控状态机；
  - 不使用历史遗留的 `usv_navigation/path_to_mpc_bridge.py` 外部话题桥。
- **标准插件接入**：所有控制器必须作为标准 C++ `nav2_core::Controller` 插件（`pluginlib` 导出）注册到 `controller_server`，严格遵循标准生命周期（`configure / activate / deactivate / cleanup / setPlan / setSpeedLimit / computeVelocityCommands`），通过标准 launch 参数 `controller_id` 切换。

### MC-4 · 架构极简化原则（能简化尽量简化）
- **最小包增量**：
  - 路线 2：**0 个新包**（直接在现有 `src/usv_mppi_cuda` 源码基础上增量扩展）；
  - 路线 1 / 路线 3：**最多 1 个新包**（路线 1 为 `src/usv_nmpc_controller`），将精简后的 `acados_generated/` C 源码作为该包私有静态库直接内嵌（复用 `usv_perception` 内嵌 `unitree_lidar_sdk` 的模式），**不再拆分为 `usv_acados` + 控制器两个包**。
- **模块独立可开关**：新增的 `eso_enabled`、`gp_enabled`、`ppo_enabled` 均默认 `false`，全关时退化为纯标称控制器且与基线行为一致，方便逐项调试与消融对照。
- **不造新话题/新抽象层**：复用现有标准话题与诊断风格（JSON `/status` + `nav_msgs/Path` 预测轨迹）。

### MC-5 · 端侧隔离与安全底线不变
- 遵循 `AGENTS.md`：端侧零 Gazebo/VRX/上游 `nav2_bringup` 传递依赖，支持 Orin Nano Super（`sm_87`）执行 `colcon build --packages-ignore usv_sim_bringup`；
- 全速度链保持 `enable_stamped_cmd_vel: true`、`header.frame_id == "base_link"`；PWM 契约 `1000–2000 µs`；`auto_arm=false`、`auto_mode_switch=false`、`failsafe_mode="report"`；
- 任何执行模式均不可绕过 `collision_monitor` 急停与 `HoldReverseGuard` 防倒车保护。

### MC-6 · 自动化契约测试守卫
- 通过 `src/usv_nav2_bringup/test/test_vehicle_params.py` 与控制器单元 gtest 强校验：参数全部来源于 `param_builder.py`、与 `usv_vehicle_params.yaml` 一致、零仿真依赖、水动力哈希冲突时 GP 确定性降级为 `zero_fallback`。

---

## 2. Nav2 中 MPC / NMPC 现有源码核查结论

动手前已对 **ROS 2 Jazzy Nav2 1.3.14 官方包**、**Jazzy APT 社区包** 与 **`usv_nav2_ws` 本工作空间** 做了源码与插件级核查：

| 来源 | 现有控制器 / 包 | 是否梯度型 MPC/NMPC | 与本项目的关系与改造结论 |
| --- | --- | --- | --- |
| **Nav2 1.3.14 官方核心**（`/opt/ros/jazzy`） | `nav2_mppi_controller`、`nav2_regulated_pure_pursuit_controller`、`dwb_core`、`nav2_graceful_controller`、`nav2_rotation_shim_controller` | **无**（官方唯一预测控制器为采样型 MPPI） | **Nav2 官方核心没有 NMPC/MPC 源码**。`nav2_mppi_controller` 仅支持 CPU 与陆地车型，本项目已有更强的 USV 专用 CUDA 版 `usv_mppi_cuda` |
| **本工作空间已有源码**（`usv_nav2_ws/src`） | `src/usv_mppi_cuda`（标准 `nav2_core::Controller` 插件，约 620 行，含 `lag_diffdrive` / `fossen_3dof` + CUDA/CPU 双后端） | 采样型 MPPI | **路线 2 直接在 `usv_mppi_cuda` 源码基础上修改（0 新包）**；同时 `mppi_controller.cpp` 本身就是路线 1/3 复用标准 Nav2 生命周期、TF 缓存、路径投影的最佳模板 |
| **本工作空间历史残留** | `src/usv_navigation/usv_navigation/path_to_mpc_bridge.py` | 否（仅话题桥） | 把 `/plan` 转给外部独立节点的旧脚本，不符合 Nav2 标准结构，**不沿用** |
| **Jazzy APT 社区包** | `ros-jazzy-prox-mpc-controller` + `ros-jazzy-prox-mpc-core`（[simone-contorno/prox_mpc](https://github.com/simone-contorno/prox_mpc)，v2.0.0，Eigen + ProxQP SQP-NMPC，标准 `nav2_core::Controller` 插件，支持自定义 `prox_mpc::Model` 与 Costmap 障碍约束） | **是（NMPC）** | **路线 1 不建议基于它改**：其底层是 ProxQP，与方案 A 已验证的 `acados` SQP-RTI 求解器及训练好的 PPO 不兼容；**路线 3 可选参考**：若想彻底放弃 `acados` 外部编译并直接复用现成 Costmap 约束提取，可基于 `prox_mpc` 写 USV `Model` 插件（见 §5.2 备选 3B），但会引入 `proxsuite`/`prox_mpc_msgs` 新依赖 |

**核心结论**：
- **MPPI（路线 2）**：**有现成自有源码**（`src/usv_mppi_cuda`），直接在其基础上增量修改，最简单、最贴合标准 Nav2。
- **NMPC / MPC（路线 1、路线 3）**：Nav2 官方无源码；最简做法是**以 `mppi_controller.cpp` 的标准 `nav2_core::Controller` 插件结构为壳，直接装入方案 A 已验证的 `acados` 纯 C++ 求解内核**（路线 3 另保留社区 `ros-jazzy-prox-mpc-controller` 作为免 `acados` 备选）。

---

## 3. 路线 1 极简计划：保留 3-DOF 动力学 NMPC（完整迁移方案 A）

> **详细逐阶段执行规范**：见 [route1_execution_plan.md](route1_execution_plan.md)（含精确文件树、已校验 SHA-256 模型清单、`NmpcCore` 接口、Gemini Advisor + Codex CLI `auto-deepseek-v4-1-flash-1214` 协同工作流、最小安全门控与 `R1-M0 ~ R1-M5` 验收门禁）。

### 3.1 架构与极简边界

```text
Nav2 controller_server (20 Hz, 标准不变)
 └── nmpc_controller (新建单包 src/usv_nmpc_controller, nav2_core::Controller)
      ├── 每 4 拍 (5 Hz, dt=0.2s) 同步调用 NmpcCore:
      │    GpResidualModel -> DualHypothesisGpTrustGate (WF-ESO)
      │    -> HorizonPolicySnapshot (Z2-PPO) -> AcadosDynamicBackend (内嵌 dynamic 生成码)
      ├── 返回标准 TwistStamped (base_link) 走 velocity_smoother -> collision_monitor
      └── 发布 /usv/mppi_thrust (复用现有侧信道名，承载 [T_L, T_R])
           └── fcu_bridge (mavros_rc_thrust, MANUAL)
                └── [最小安全修补] 监听 /cmd_vel 急停零速 + HoldReverseGuard 负推力门控
```

- **包增量**：仅 **1 个新包** `src/usv_nmpc_controller`（插件名 `nmpc_controller`，将精简后的 `acados_generated/dynamic/` 编为私有静态库，不再单拆 `usv_acados` 包）。
- **源码复用清单（只抽纯算法，零进程外壳）**：
  - 从 `scheme_a` `v10.3 Route B` 抽取：`acados_generated/dynamic/*`、`acados_backend.{hpp,cpp}`、`model_api.{hpp,cpp}`、`usv_model_dynamic.{hpp,cpp}`、`p1_input_core.{hpp,cpp}`、`gp_predictor.{hpp,cpp}`、`p1_world_dob.hpp`、`p1_gp_trust_gate.hpp`、`p1_horizon_policy.{hpp,cpp}`；
  - 彻底丢弃：`regulator.cpp`、`solver_worker.cpp`、`p1_model_transaction`、`p1_engine_session`、`usv_research_interfaces`、`usv_safety`、WeAct 电源节点；
  - Nav2 插件壳直接参照 `usv_mppi_cuda/src/mppi_controller.cpp`（复用 TF 缓存、生命周期管理、异步 5 ms 遥测定时器）。
- **契约对齐要点**：
  1. **水动力与约束全部从 `usv_vehicle_params.yaml` 注入**（MC-1/MC-2），启动时校验 `nominal_model_hash`，若不匹配自动将 GP 切为 `zero_fallback` 并打印警告；
  2. **20 Hz / 5 Hz 极简节拍解耦**：插件内每 4 拍（`0.2 s`）求解并推进一次 ESO/PPO 滑窗，中间 3 拍直接保持首步推力并按预测状态返回 `TwistStamped`；
  3. **`setPlan()` 路径适配**：在 `odom` 帧等弧长重采样（`0.25 m`），按 `setSpeedLimit()` 生成简单速度剖面构建 `ReferenceCache`；
  4. **最小侵入安全修补（仅动 `fcu_bridge_node.cpp` 约 20–30 行）**：当 `direct_thrust_ == true` 时同时订阅 `/cmd_vel`——一旦 `collision_monitor` 把 `/cmd_vel` 置零或超时，同步把推力截零；并由现有 `HoldReverseGuard` 拦截无许可的负推力。**不新增话题、不动 BT、不改 `collision_monitor`**；
  5. **局部避障**：开阔水域用全局 `HybridAStar` + `collision_monitor` 急停，插件内顺带复用 `local_costmap` 检查预测轨迹碰撞（遇障抛 `NoValidControl` 交由 Nav2 标准恢复处理），**不写自定义切控状态机**。

### 3.2 优缺点与里程碑（约 2–3 周）

- **优势**：GP / 双假设 WF-ESO / PPO / `acados` **复用率 ~90%、无需重训**，直接支撑现有 *Ocean Engineering* 论文实船验证与与 MPPI 同船对比；Orin 单拍仅 `~2–4 ms`。
- **硬伤**：无原生 Costmap 避障；需在 Orin 预编 `acados` 动态库（并在 `deploy_orin.sh` 固化 `RPATH`）；实船 `MANUAL` RC 覆写前必须补做推进器 PWM（`1000–2000 µs`）–推力–电压标定。

| 阶段 | 内容 | 验收门禁 | 预计周期 |
| --- | --- | --- | --- |
| **R1-M0** | 创建单包 `src/usv_nmpc_controller`，内嵌 `acados` 动态码 + 抽取 `NmpcCore`，更新 `test_vehicle_params.py` 白名单 | x86 编译 0 警告；与 `scheme_a` 离线克隆推力误差 `≤ 1e-11 N`；水动力冲突自动降级 GP 单测通过 | 4–5 天 |
| **R1-M1** | 实现标准 `nav2_core::Controller` 插件 + 5 Hz 分频 + `setPlan` 适配 + `param_builder.py` 注册 | `usv_sim_bringup`（`vrx_thrust`）闭环跑通直线与弯道，参数 100% 来自 `usv_vehicle_params.yaml` | 4–5 天 |
| **R1-M2** | `fcu_bridge` 推力模式最小安全门控（联动 `/cmd_vel` 急停 + `HoldReverseGuard`）+ SITL 故障注入 | 障碍急停、模式非 `MANUAL`、船艏上翘 100% 截零 | 2–3 天 |
| **R1-M3** | Orin ARM64 编译与 `deploy_orin.sh` 适配 + 推进器标定 + 湖试 P/L 与 MPPI 对比 | Orin 求解 P95 `< 5 ms`，零超时；按 `01_实船对比实验大纲.md` 执行配对 | 4–6 天 |

---

## 4. 路线 2 极简计划：基于 `usv_mppi_cuda` 源码增量扩展（GP + ESO + CUDA MPPI + PPO）

### 4.1 架构与极简边界（最契合全部迁移契约！）

```text
Nav2 标准链路完全零改动：
planner -> smoother -> controller_server (20 Hz)
                        └── FollowPath (直接修改现有 src/usv_mppi_cuda)
                             ├── CPU 预处理 (<0.8 ms, 默认全关可独立开启):
                             │    [开关1] WorldDriftEso (世界系平面漂移观测器)
                             │    [开关2] GpResidualModel (沿上拍最优轨迹冻结 40 步残差)
                             │    [开关3] PpoWeightModulator (5Hz 轻量化等变权重/温度调制)
                             └── GPU/CPU Rollout (K=4096, T=40, <2.5 ms, 原生 Costmap 避障)
                       -> stamped_velocity_smoother -> collision_monitor -> fcu_bridge (GUIDED)
```

- **包增量**：**0 个新包**；**0 外部求解器依赖**（无 `acados`/`CasADi`/`ProxQP`）；**0 改动** `fcu_bridge`、`velocity_smoother`、`collision_monitor`、`behavior_trees`、`deploy_orin.sh` 依赖链！
- **源码改造位置（全部集中在 `src/usv_mppi_cuda` 内）**：
  - 新增 3 个零 ROS 依赖头文件：`world_drift_eso.hpp`、`gp_residual.hpp`（直接移植方案 A `gp_predictor`）、`ppo_modulator.hpp`（直接移植方案 A `p1_horizon_policy` 的 Eigen MLP 推理）；
  - 扩展 `mppi_types.hpp` 的 `Problem`：增加定长字段 `float drift_world[2]`、`float eso_rho`、`float stage_gp_res[max_time_steps][3]`（零堆分配、零 `cudaMalloc`）；
  - 扩展 `mppi_math.hpp` 的 `integratePose()` / `advance()`：在已有 `lag_diffdrive`（含实测 `k_beta=0.35`、`tau_r=0.40 s`）上叠加 $\rho_{\text{ESO}}^t (\hat w_x, \hat w_y)$ 世界系漂移与冻结 GP 残差 `stage_gp_res[t]`；
  - 同步更新 `mppi_controller.cpp`、`mppi_kernels.cu` 与 `param_builder.py`。
- **主推模式（2A：`lag_diffdrive` + `GUIDED`）的核心防冲突设计**：
  1. **ESO 只估飞控不管的通道**：ArduRover `GUIDED` 内环 PID（`ATC_SPEED_I` / `ATC_STR_RAT_I`）已闭环纵荡与艏摇，但**完全不控制横向水流/侧风漂移**。外层 ESO 在 `odom` 帧仅观测世界系水平漂移速度 $\hat w = (\hat w_x, \hat w_y)$：
     $$\hat p_{k+1|k} = \hat p_k + \Delta t\big(R(\psi_k)[u_k, -k_\beta \max(0, u_k) r_k]^\top + \hat w_k\big),$$
     与飞控内环积分器**完全正交，绝不双积分抢控**，且 180° 掉头天然方向正确；
  2. **40 步轨迹冻结 GP**：CPU 每拍仅沿上一拍最优轨迹求值 40 次 Sparse GP（`<0.3 ms`），一次性 H2D 上传供 GPU 4096 条采样轨迹共享，保持 Orin 总耗时 `< 2.5 ms`；
  3. **PPO 安全锁定避障**：在 5 Hz 节拍下仅在安全盒内调制 `(path_align_weight, path_angle_weight, rate_weight, temperature, rho_eso)`，**硬锁定 `costmap_weight` 下界与 `collision_cost` 不被削弱**。
- *（可选对照 2B：`usv_mppi_cuda` 已有 `fossen_3dof` 模式，若需推力级对照也可复用上述 GP/ESO 接口，但实船主力优先 2A `GUIDED`。）*

### 4.2 优缺点与渐进里程碑（仅 ESO 1 周可用；全套约 3–4 周）

- **优势**：**架构最简、原生 2D Costmap 局部避障、100% 保持 Nav2 标准结构与 `GUIDED` 实船安全链、可单步上线见效**（仅开启 ESO 即可解决 12-21 水试遗留的强侧风稳态偏置）。
- **代价**：GP（输入变为 `(u, v, r, u_cmd, r_cmd)`）与 PPO 需基于新闭环重训；受采样方差限制，开阔水域跟踪精度通常为亚分米~分米级（高于论文 NMPC 的 20–30 mm），且属新算法而非原 Scheme A 论文原味复现。

| 阶段 | 内容 | 验收门禁 | 预计周期 |
| --- | --- | --- | --- |
| **R2-M0** | 扩展 `usv_mppi_cuda` 数据结构与 CUDA/CPU `advance()` 接口（开关默认 `false`） | CPU vs CUDA 一致性 `≤ 1e-4`；DHAT 零堆分配；开关全关与原版结果逐位一致 | 2–3 天 |
| **R2-M1** | 接入 `WorldDriftEso`（2A `GUIDED`）并补充 `/mppi/status` 遥测与单测 | 仿真恒定侧流 `0.3–0.6 m/s` 稳态横偏降幅 `≥ 60%`，180° 掉头无反号；Orin P95 `< 2.2 ms`（**此步即可下水实测**） | 3–4 天 |
| **R2-M2** | 用实船/仿真 `GUIDED` 录包训练 5 维闭环 GP 并接入 40 步冻结推理 + 双假设信任门控 | OOD/反号失配自动回退测试全绿；CPU+GPU P95 `< 3.0 ms` | 5–6 天 |
| **R2-M3** | 基于 `mppi_solver_cpu` 封装离线训练环境，标定安全盒并训练等变 PPO，导出 JSON 快照 | 滞后/噪声/浮标避障基准优于固定权重 MPPI，碰撞率 `0%`，Orin 30 分钟 M4 压测 PASS | 8–10 天 |

---

## 5. 路线 3 极简计划：运动学 MPC + 飞控 `GUIDED` 闭环

### 5.1 定位与为什么不能直接用旧 `usv_kin_mpc`

路线 3 旨在结合 `GUIDED` 飞控闭环稳健性与梯度型 MPC 的无采样抖动跟踪。但方案 A 中现有的 `usv_kin_mpc`（`regenerate_acados_codegen.py`）过于简陋：**无离心侧滑 $v = -k_\beta u r$、无 GP/ESO 残差口（`np=3`）、无路径切向解耦、用慢速 `SQP` 而非 `SQP_RTI`、`tau_r=1.78 s` 严重过时**，无法直接拿来用。

### 5.2 两种极简实现路径（二选一）

- **子方案 3A（推荐，统一 `acados` 方案）**：
  - 仅新增 **1 个标准插件包 `src/usv_kin_mpc_controller`**（复用 `mppi_controller.cpp` 插件壳 + 内嵌新生成的 `acados` `kinematic_v2` 私有静态库）；
  - 新 OCP 规格：`nx=7`（`[x,y,psi,u,r,u_prev,r_prev]`）、`nu=2`（`[u_cmd,r_cmd]`）、`np=10`（参考 + 世界系漂移/速度残差 + 切向 `chi_path`）、`np_global=12`（`tau_u, tau_r, k_beta` 全部由 `usv_vehicle_params.yaml` 运行时注入 + 正定权重在线调制）、`SQP_RTI`、`dt=0.1 s, N=30`（10 Hz，Orin 预计 `< 1.8 ms`）；
  - 接入与路线 2A 相同的**世界系漂移 ESO**（防与飞控 `ATC_SPEED_I` 双积分冲突），重训 `GUIDED` 闭环 GP 与 PPO；
  - 输出标准 `TwistStamped`，**零改动 `fcu_bridge` / `velocity_smoother` / `collision_monitor` / BT**；但无原生栅格避障（靠 `HybridAStar` + `collision_monitor` 急停）。
- **子方案 3B（免 `acados`，基于 Jazzy 社区 `ros-jazzy-prox-mpc-controller` 源码修改）**：
  - `apt` 直接安装 `ros-jazzy-prox-mpc-core` / `ros-jazzy-prox-mpc-controller`，编写一个实现 `prox_mpc::Model` 的 USV 运动学+侧滑插件，可顺带获得 Costmap 障碍约束提取；
  - 缺点：脱离 `scheme_a` `acados` 体系、新增 `proxsuite`/`prox_mpc_msgs` 第三方依赖、仍需自行外挂 ESO/GP/PPO 并重训，且需在 Orin ARM64 上实测 ProxQP 求解耗时与稳定性。

### 5.3 优缺点与里程碑（约 4–5 周）

- **优势**：100% 遵守 Nav2 标准 `GUIDED` 链路、安全稳健、无采样抖动，开阔水域精度高于 MPPI。
- **劣势**：**改造与重训总成本最高**（重写 OCP codegen + 重写 ESO + 重训 GP + 重训 PPO），3A 仍缺原生 Costmap 避障，性价比低于路线 2A（除非有明确的“`GUIDED` + 厘米级无抖动开阔测线”刚需）。

| 阶段 | 内容 | 验收门禁 | 预计周期 |
| --- | --- | --- | --- |
| **R3-M0** | 完成 `fcu_speed_id_field_guide.md` 实船实验 A/B/C，锁定实测 `tau_u, tau_r, k_beta` 并更新 `usv_vehicle_params.yaml` | 飞控速度环 `tau_u + delay_u < 0.80 s`，`R² ≥ 0.96` | 前置（1 场水试） |
| **R3-M1** | 生成 `kinematic_v2` `SQP_RTI` 求解器并封装为单包标准 `nav2_core::Controller` 插件（内嵌生成码） | 离散 RK4 误差 `≤ 1e-10`；Orin 单拍 `< 2 ms`；参数 100% 源自 `usv_vehicle_params.yaml` | 5–6 天 |
| **R3-M2** | 接入世界系漂移 ESO，跑通标准 Nav2 `GUIDED` 仿真与 SITL 闭环 | 强侧流下无双积分振荡，精度优于 `lag_diffdrive` MPPI | 4–5 天 |
| **R3-M3** | 采集 `GUIDED` 闭环数据重训 5 维 GP，并搭建闭环训练环境重训等变 PPO | 滞后/侧流/噪声域随机化基准优于固定权重 MPC；Orin M4 压测通过 | 12–16 天 |

---

## 6. 三路线极简对比与选型建议

| 维度 | 路线 1：保留动力学 NMPC | 路线 2：扩展 `usv_mppi_cuda` (`GUIDED`) | 路线 3：升级运动学 MPC (`GUIDED`) |
| --- | --- | --- | --- |
| **Nav2 源码基础** | 无官方 NMPC 源码；复用 `mppi_controller.cpp` 插件壳 + 方案 A `acados` | **直接改现有 `src/usv_mppi_cuda` 源码** | 3A 同路线 1（需重写 OCP）；3B 可基于社区 `prox_mpc` |
| **新增 ROS 包数** | 1 个（内嵌 `acados` 生成码） | **0 个** | 1 个 |
| **是否改动 Nav2 标准结构** | 仅 `fcu_bridge` 最小 20 行推力安全门控；BT/smoother/costmap 零改动 | **零改动** | **零改动** |
| **水动力冲突合规性** | 运行时全取 Nav2 真值；哈希不匹配自动降级 GP | 天然 100% 取 Nav2 真值 | 天然 100% 取 Nav2 真值 |
| **需要重训 GP / PPO？** | **否（~90% 直接复用）** | 是（ESO 无需训练可 1 周先上线） | 是（OCP + GP + PPO 全重做） |
| **原生 Costmap 避障** | 无（靠全局规划 + `collision_monitor` 急停） | **有（原生 CUDA 扫掠足迹避障）** | 3A 无 / 3B 有（待 Orin 验证） |
| **外部求解器依赖** | `acados` (x86 + Orin) | **无** | `acados` (3A) 或 `proxsuite` (3B) |
| **实船部署风险** | 高（需先标定 `MANUAL` 推力-PWM-电压） | **最低（复用已验 `GUIDED` 全链）** | 低（复用已验 `GUIDED` 全链） |
| **预计工期** | 2–3 周（不含推进器标定） | **1 周上线 ESO / 3–4 周全套** | 4–5 周 |

### 选型决策一句话指南
- **要尽快发/补测现有 *Ocean Engineering* 论文实船数据** → 选 **路线 1**（1 个独立标准插件包 `usv_nmpc_controller`，插件名 `nmpc_controller`，不重训、不改 Nav2 拓扑，仅给 `fcu_bridge` 补最小安全门控）。
- **要最简单、最稳、带完整避障、直接提升现有实船能力** → 选 **路线 2（2A）**（0 新包、直接改 `usv_mppi_cuda` 源码、1 周先把世界系漂移 ESO 推下水见效）。
- **除非有明确刚需“不用推力 `MANUAL`、又要无采样抖动的开阔水域厘米级跟踪”**，否则不建议首发选路线 3。
- **Nav2 原生支持多插件并存**：路线 1（`nmpc_controller`）与路线 2（`FollowPath`）互不冲突，可按优先级分期落地。

---

## 7. 启动 M0 前决策签核表

| 决策项 | 可选项 | 状态 |
| --- | --- | --- |
| **1. 首发主路线** | `路线 1（1 个新包 src/usv_nmpc_controller，插件 nmpc_controller）` / `路线 2` / `路线 3A` / `路线 3B` | **已确定：路线 1** |
| **2. 执行协同模式** | `Gemini Advisor + Codex CLI (auto-deepseek-v4-1-flash-1214)` | **已确定** |
| **3. 路线 1 源模型** | `v10.3 Route B（代价权重调制，默认）` / `兼容 v9_fix（参考整形 4800）` | 默认 `v10.3 Route B`（向下兼容 `v9_fix`） |
| **4. 首轮闭环验收环境** | `x86 Gazebo (usv_sim_bringup)` / `ArduRover SITL` / `Orin 实船湖试` | 按 `R1-M0 → M5` 依次推进 |
| **5. 远端分支推送** | 仅保留本地提交 / 推送 `main` 与 `feat/scheme-a-controller` 到 GitHub | 待确认 |
