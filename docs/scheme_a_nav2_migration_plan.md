# 方案 A（GP + ESO + NMPC + PPO）迁移至 USV Nav2 框架：三路线架构分析与实施计划

> **文档状态**：草案待选型签核 · **创建日期**：2026-12-24  
> **目标工作树**：`/home/trevor/usv_nav2_scheme_a_wt`（分支 `feat/scheme-a-controller`，基于 `usv_nav2_ws` `main@0a00623`）  
> **参考源码树（只读）**：`/home/trevor/scheme_a`（重点对齐 `worktrees/usv_scheme_a_v10_routeb_wt` 与 `worktrees/usv_scheme_a_v9_fix_wt`）

---

## 1. 背景、工作区边界与治理红线

### 1.1 工作空间与 Git Worktree 布局

经评估，迁移工作**不整仓复制新建 GitHub 仓库**，而是基于 `usv_nav2_ws` 通过独立分支 + `git worktree` 开展开发，兼顾“底层感知/定位/安全/部署零分叉”、“同船同版本 A/B 切换对比”以及“不污染主线实船构建产物”三项要求：

| 目录 | 分支 / 角色 | 写权限与边界 |
| --- | --- | --- |
| `/home/trevor/usv_nav2_ws` | `main`（实船稳定主线，已提交 `0a00623`） | 保持实船交付稳定；本迁移不直接改动此目录 |
| `/home/trevor/usv_nav2_scheme_a_wt` | `feat/scheme-a-controller`（本次迁移专用 worktree） | **唯一开发与构建目录**；拥有独立 `build/`、`install/`、`log/` |
| `/home/trevor/scheme_a` | 科研源码真源（`v9` / `v9_fix` / `v10.3 Route B`） | **严格只读**，仅做代码抽取、参数核对与离线模型快照拷贝 |

> 若未来需要将迁移后的控制器随论文独立开源，建议将新增控制器包（如 `usv_scheme_a_controller`）拆分为独立仓库，通过 `vcs` / `git submodule` / `colcon` overlay 挂载至 `usv_nav2_ws`，避免整仓复制 `usv_nav2_ws` 11 个端侧包导致维护分裂。

### 1.2 必须遵守的 `usv_nav2_ws` 端侧红线（见 `AGENTS.md`）

无论最终选择路线 1、路线 2 还是路线 3，均必须满足以下硬约束：

1. **端侧零仿真依赖**：所有活跃端侧包（含新增控制器包）在 `package.xml`、`CMakeLists.txt` 及传递依赖中严禁引入 `usv_sim_bringup`、`gz`、Gazebo、VRX 或上游 `nav2_bringup`，必须支持 `colcon build --packages-ignore usv_sim_bringup` 在 Jetson Orin Nano Super（Ubuntu 24.04、JetPack 7.2.2、CUDA 13.2 `sm_87`、ROS 2 Jazzy、Nav2 1.3.14）原生构建。
2. **统一速度与 TF 契约**：Nav2 速度链全节点启用 `enable_stamped_cmd_vel: true`，输出 `geometry_msgs/msg/TwistStamped` 且 `header.frame_id == "base_link"`、时间戳新鲜、数值有限；`odom` 里程计输入为 `(odom, base_link)`，机体速度不二次旋转。
3. **实船飞控与 PWM 红线**：`auto_arm=false`、`auto_mode_switch=false`、`failsafe_mode="report"`；`mavros_guided_vel ↔ ["GUIDED"]`、`mavros_rc_thrust ↔ ["MANUAL"]`；PWM 统一契约 `1000–2000 µs`（中位 `1500 µs`）。
4. **唯一参数真值源**：船体几何、19 项水动力、推进器、运动学限值与安全阈值统一从 `src/usv_nav2_bringup/config/usv_vehicle_params.yaml` 经 `param_builder.py` 映射，禁止在节点代码里硬编码第二套船体参数。
5. **实船电源与安全收口**：统一使用 `usv_fcu_bridge` 安全监控（`/mavros/battery` 7S `25.2 V / 24.5 V`、`PropulsionHealthMonitor`、`HoldReverseGuard`、电子围栏 250 m），**严禁搬入** `scheme_a` 的旧 Pi5 WeAct 电源节点、`usv_safety` 节点或 `regulator`/`p1_solver_worker` 双进程外壳。

---

## 2. 双项目基线与源码级真值核对

### 2.1 关键运行指标基线（实测值）

| 栈 / 模块 | 平台与配置 | 控制周期 | 核心耗时（实测） | 关键特性与短板 |
| --- | --- | --- | --- | --- |
| `usv_mppi_cuda` (`lag_diffdrive`) | Orin Nano Super `sm_87`, `K=4096, T=40` | 20 Hz (`0.05 s`) | P50 `1.26 ms` / P95 `1.52 ms` / P99 `2.03 ms` | 原生 2D Costmap 扫掠足迹避障、曲率制动包络、离心侧滑 `k_beta=0.35`、Pseudo-Huber；已通过 12-21 湖试；**无在线风流/扰动观测器与残差学习** |
| `usv_mppi_cuda` (`fossen_3dof`) | Orin Nano Super `sm_87`, `K=4096, T=40` | 20 Hz (`0.05 s`) | P50 `1.61 ms` / P95 `1.89 ms` / P99 `2.09 ms` | M2 仿真闭环已通过；侧信道 `/usv/mppi_thrust` 输出双推力；**实船未主用，且直通模式旁路安全链** |
| `scheme_a` `v10.3 Route B` | Orin ARM64 (CPU, ROS 2 Jazzy SIL) | 5 Hz (`0.20 s`) | acados RTI P95 `1.35–2.67 ms`；PPO P99 `0.10–0.86 ms`；端到端 P95 `4.9–10.0 ms` | 纯 C++/Eigen 零 PyTorch 依赖；双假设 WF-ESO 具 ISS 证明；正定权重盒保证零误差平衡点与 $\mathbb{Z}_2$ 等变性；**完全无 Costmap 避障、依赖外部 `acados` 动态库、依赖未标定双推力映射** |

### 2.2 `scheme_a` 三个工作树版本差异

| Worktree | 分支 | PPO 动作语义 | 观测维度 | 特点与迁移注意点 |
| --- | --- | --- | --- | --- |
| `usv_scheme_a_wt` | `feat/oe-paper-v9-horizon-ppo` | 时域参考整形（`delta_psi, delta_n, delta_lead, delta_beta_gp`） | 56-D (`obs-v3`) | 早期 v8/v9 基线，已由 `v9_fix` 替代 |
| `usv_scheme_a_v9_fix_wt` | `feat/v9-ppo-pipeline-fix` | 时域参考整形（审计修复版 + 走廊铰链罚 4800 检查点） | 56-D (`obs-v3`) | `docs/lake_trials/field_trials/01_实船对比实验大纲.md` 中的 L 策略指向此代检查点 |
| `usv_scheme_a_v10_routeb_wt` | `feat/v10-3-routeb-tier2-obsv5` | **有界正定代价权重调制** `(Q_ct, Q_psi, Rd, rho_eso)` + `tanh` 压缩 | 72-D (`obs-v4`) / 80-D (`obs-v5`) | **最新主力版**：`HorizonPolicySnapshot` 同时兼容 v3/v4/v5 与参考整形/权重调制两模式；Orin ARM64 30/30 单测 + 影子回放 + SIL 全通过 |

### 2.3 参数与接口冲突逐项核对

| 参数 / 契约项 | `usv_nav2_ws` 当前值 | `scheme_a` 当前值 | 冲突等级 | 处置原则 |
| --- | --- | --- | --- | --- |
| 19 项 Fossen 水动力参数 (`mass=14.2, Iz=2.13, xg=0.12, d_thruster=0.25, Xu=-2.272063, Xuu=-11.571784, Nr=-3.105, Nrr=-0.71` 等) | `usv_vehicle_params.yaml` | `usv_params_B.yaml` | **一致（无冲突）** | 直接复用 `usv_vehicle_params.yaml` 单一真源 |
| 船体外形包络 | `1.21 × 0.62 m`（2026-11-16 实测） | `1.20 × 0.60 m`（旧值） | 低 | 统一以 `usv_nav2_ws` 实测值为准 |
| 运动学艏摇滞后 `tau_r` | `0.40 s`（12-21 水试标定；实测 `0.15–0.25 s` + 纯延时） | `1.78 s`（旧 `mpc_params_A.yaml`） | **高（路线 2/3）** | 路线 2/3 必须采用实测 `tau_r=0.40 s`（及下次水试回填值） |
| 运动学纵荡滞后 `tau_u` | `0.80 s`（待 12-21 飞控速度环补丁水试回填） | `0.80 s` | 中（路线 2/3） | 下次水试完成实验 B 后统一更新 `usv_vehicle_params.yaml` |
| RC 覆写 PWM 契约 | `1000–2000 µs`（中位 1500，`validateRcPwmContract` 强校验） | `1100–1900 µs`（`mpc_params_B.yaml`） | **高（路线 1/2B）** | 统一收口 `1000–2000 µs`，并在实船标定前重新折算 `steering_gain` / `throttle_gain` |
| 推力幅值与速率边界 | `±25 N`, `80 N/s`（注明未做系柱拉力标定） | `±25 N`, `80 N/s`（`model_constants.hpp` 强校验） | **高（路线 1/2B）** | 实船闭环前必须完成推进器 PWM–推力–7S 电压标定，否则污染 `anchor` 与 GP/ESO |
| 控制循环频率 | `controller_server = 20 Hz`, `velocity_smoother = 50 Hz` (`timeout=0.2 s`) | `dt = 0.2 s`（**5 Hz**，烘焙在 acados 与 PPO 滑窗） | **高（路线 1/3）** | 严禁降低 `controller_server` 频率；插件内做 5 Hz 分频求解 + 20 Hz 保持/插值输出 |
| 坐标系 | `pose` 在 `odom` 帧，`plan` 在 `map` 帧，指令在 `base_link` | 规划/观测全在 `map` 帧 | 中 | 观测器与控制器内部统一变换到连续无跳变的 `odom` 帧 |
| `fcu_bridge` 直通安全链 | `direct_thrust_=true` 时不订阅 `/cmd_vel` | `regulator.cpp` 禁止物理输出 | **致命（路线 1/2B）** | 上船前必须打通推力侧信道与 `collision_monitor` / `HoldReverseGuard` 联合门控 |

---

## 3. 三条技术路线总体架构对照

```mermaid
flowchart LR
    subgraph NAV2["Nav2 上游（三路线共用）"]
        P["HybridAStar + ConstrainedSmoother\n(map 帧 nav_msgs/Path)"]
        CM["local_costmap (odom 帧)\n+ /perception/scan"]
    end

    subgraph R1["路线 1：保留 3-DOF 动力学 NMPC（完整迁 Scheme A）"]
        R1A["FollowPathSchemeA 插件\n5Hz 求解 / 20Hz 保持"]
        R1B["Sparse GP + 双假设 WF-ESO\n+ Z2-PPO 权重调制 + acados dyn_nmpc"]
        R1C["/usv/direct_thrust [TL,TR]\n+ 安全闸门联合 collision_monitor & HoldReverseGuard"]
        R1D["FCU MANUAL\n/mavros/rc/override"]
        R1A --> R1B --> R1C --> R1D
    end

    subgraph R2["路线 2：MPPI 替换 NMPC（融入 usv_mppi_cuda）"]
        R2A["usv_mppi_cuda 插件 (20Hz)\n原生 Costmap 避障"]
        R2B["CPU: 漂移ESO + 40步冻结GP + 轻量PPO\nGPU: K=4096 CUDA Rollout (<2.5ms)"]
        R2C["/cmd_vel_nav -> smoother -> collision_monitor"]
        R2D["FCU GUIDED (2A推荐)\n/mavros/setpoint_velocity/cmd_vel"]
        R2A --> R2B --> R2C --> R2D
    end

    subgraph R3["路线 3：升级运动学 MPC + 飞控 GUIDED 闭环"]
        R3A["FollowPathKinMPC 插件\n5~10Hz 求解 / 20Hz 输出"]
        R3B["闭环速度GP + 世界系漂移ESO\n+ 重训PPO + 新建带侧滑运动学 acados RTI"]
        R3C["/cmd_vel_nav -> smoother -> collision_monitor"]
        R3D["FCU GUIDED\n/mavros/setpoint_velocity/cmd_vel"]
        R3A --> R3B --> R3C --> R3D
    end

    P --> R1A
    P --> R2A
    CM --> R2A
    P --> R3A
    CM -. "仅 collision_monitor 急停\n或障碍区切回 FollowPath" .-> R1C
    CM -. "collision_monitor 减速/急停\n或障碍区切回 FollowPath" .-> R3C
```

---

## 4. 路线 1 详细设计与实施计划：保留 3-DOF 动力学 NMPC

### 4.1 核心理念与定位

将 `scheme_a`（`v10.3 Route B` 为主，兼顾 `v9_fix` 快照）的**纯算法内核**完整封装为 Nav2 标准 `nav2_core::Controller` 插件 `usv_scheme_a_controller::SchemeAController`（注册为 `FollowPathSchemeA`），**不改动其数学公式与预训练模型**，与现有 `FollowPath`（CUDA MPPI）在 `controller_server` 中并存。

- **最适合的场景**：优先实现 *Ocean Engineering* 论文在 Nav2 全栈及实船的闭环验证（P vs L 配对实验、以及与 `usv_mppi_cuda` 的同平台对比），最大化复用现有 GP/ESO/PPO 与理论证明，**零重训成本**。

### 4.2 源码抽取与包结构设计

新建 2 个端侧 `ament_cmake` 包（支持 CMake 开关或独立包隔离，零仿真依赖）：

1. **`src/usv_acados`**（从 `scheme_a/worktrees/usv_scheme_a_v10_routeb_wt/research/scheme_a/src/usv_acados` 移植）：
   - 保留 `acados_generated/dynamic/`（3-DOF 动力学 SQP-RTI 生成码，`nx=8, nu=2, np=13, np_global=31, N=20, dt=0.2`）、`acados_backend.{hpp,cpp}`、`model_api.{hpp,cpp}`、`fusion_capi.{h,cpp}` 及 `test_instance_isolation` / `test_model_lifecycle` 单测；
   - 去除对旧 `usv_mpc_ws` 路径的硬编码；将 `ACADOS_SOURCE_DIR` 支持环境变量与系统安装路径自动探测（`/opt/acados` 或 `$HOME/acados`），通过 `INSTALL_RPATH` 解决 `deploy_orin.sh` 清空 `LD_LIBRARY_PATH` 后的运行时链接问题。
2. **`src/usv_scheme_a_controller`**（新建 Nav2 控制器插件包）：
   - **抽取纯算法内核（无 ROS 节点/进程耦合）**：
     - `usv_nmpc` 精选：`model_constants.hpp`、`usv_model_dynamic.{hpp,cpp}`、`p1_input_core.{hpp,cpp}`、`utils.{hpp,cpp}`（剥离 CasADi/IPOPT 后端和旧 `mpc_node`）；
     - `usv_research_safety_cpp` 精选：`gp_predictor.{hpp,cpp}`、`p1_world_dob.hpp`、`p1_gp_trust_gate.hpp`、`p1_horizon_policy.{hpp,cpp}`、`p1_smooth_gate.hpp`；
     - **彻底舍弃**：`regulator.cpp`、`solver_worker.cpp`、`p1_model_transaction`、`p1_engine_session`、`p1_worker_liveness`、`p1_clock_window`、`p1_shipboard_commissioning`、`usv_research_interfaces`（全部由 Nav2 生命周期 + `usv_fcu_bridge` 替代）。
   - **新增 Nav2 胶水层**：
     - `scheme_a_core.{hpp,cpp}`：单线程确定性 1-tick 核心引擎（`updateObserver → predictGp → evaluatePpo → shapeReference → solveAcados`），**完全 ROS-free**，便于单元测试与与 `scheme_a` Python 克隆逐字节交叉审计（误差 `< 1e-11 N`）；
     - `scheme_a_controller.cpp`：`nav2_core::Controller` 生命周期插件（pluginlib 导出 `usv_scheme_a_controller::SchemeAController`），管理 TF 缓存、路径转换、频率分频、异步遥测发布（`/scheme_a/status`、`/scheme_a/predicted_trajectory`、`/usv/direct_thrust`）；
     - `models/`：冻结的 GP JSON 快照与 PPO 策略快照（附 `manifest.json` 记录 SHA-256，启动时强制校验，支持通过参数 `policy_mode:=analytic_prior|v10_route_b|v9_ref_shaping` 一键切换 P/L 对照臂！）。

### 4.3 五大关键工程难题与具体解法

#### 难题 1：20 Hz Nav2 周期 vs 5 Hz (`dt=0.2 s`) NMPC 固化步长
- **机制设计**：`controller_server` 维持 `20.0 Hz` 不变。插件内维护 `last_solve_stamp_` 与 `cached_solution_`（含 `U_pred[2×20]` 与 `X_pred[6×21]`）：
  - 当距上次求解 `elapsed >= 0.20 s - 0.005 s`（或刚 `activate()` / 收到新目标）时，执行一次完整 5 Hz 求解（耗时 ~2–4 ms），更新 `DualHypothesisGpTrustGate`、`ObsV4/V5HistoryBuffer`、`WeightModulationState` 与 `AcadosBackend`；
  - 在中间的 3 拍（`0.05, 0.10, 0.15 s`），不触发求解、不推进 PPO 滑窗（**严格保护 4 拍=0.8 s / 8 拍=1.6 s 的物理时间跨度**），保持首步推力 `U_pred.col(0)` 输出到 `/usv/direct_thrust`，同时基于 `X_pred` 的线性插值（或当前速度向前 0.05 s 积分）填充 `TwistStamped` 返回给 Nav2，确保 `velocity_smoother`（`velocity_timeout=0.2 s`）永不超时。
  - 若 `elapsed > 0.5 s`（如任务中断恢复），执行 `reset_warmstart()` + 观测器软重置，防止大间隔微分爆表。

#### 难题 2：Nav2 动态 `nav_msgs/Path` 适配与重规划衔接
- `setPlan()` 中将 `map` 帧路径转换到 `odom` 帧（复用 `usv_mppi_cuda` 的缓存 TF 刷新机制，不阻塞控制热路径）；
- 对非均匀路径执行等弧长重采样（步距 `0.25 m`），按弦长中心差分计算曲率 $\kappa_i$，结合 `setSpeedLimit()`、曲率限速包络（`lat_accel_max`）和末端进近减速生成速度剖面 $v_{\text{ref}}(s)$，再构建 `p1_horizon::ReferenceCache`；
- **重规划防跳变**：对比新旧路径的起点/几何重合度，若是局部小幅重规划（终点偏差 `< 0.5 m` 且当前位置距新路径 `< 1.5 m`），仅在新路径上按窗口重新搜索 `prog_idx`，**保留** `DualHypothesisGpTrustGate`、`ObsV4HistoryBuffer` 和 `WeightModulationState` 状态；只有新任务或大跳变（`> 3.0 m`）时才重置。

#### 难题 3：【P0 必须修复】关闭 `usv_fcu_bridge` 推力侧信道安全旁路
当前 [fcu_bridge_node.cpp](file:///home/trevor/usv_nav2_ws/src/usv_fcu_bridge/src/fcu_bridge_node.cpp#L253-L267) 在 `direct_thrust_=true` 时不订阅 `/cmd_vel`，会绕过 `collision_monitor` 与 `HoldReverseGuard`。必须重构 `usv_fcu_bridge`：
1. 将 `thrust_input_mode` 扩展支持 `direct_thrust`（向后兼容 `mppi_thrust`），话题统一为 `/usv/direct_thrust`（`Vector3Stamped`, `frame_id="base_link"`, `x=T_L, y=T_R, z=0`）；
2. **双路联合门控**：在 `direct_thrust_` 模式下，`fcu_bridge_node` 仍同步订阅 `/collision_monitor_state`（`nav2_msgs/msg/CollisionMonitorState`）与 `/cmd_vel`：
   - 当 `collision_monitor` 处于 `STOP` 或 `/cmd_vel` 被置零/过期时，**立即强制将推力截零**；
   - 当 `collision_monitor` 处于 `SLOWDOWN` 时，按减速比例缩放正向共模推力上限；
   - 将 `HoldReverseGuard` 接入推力通路：无双钥匙许可或触发船艏上翘/反推 RPM 红线时，对 `T_L + T_R < 0`（总反推）及单桨反推 PWM 实施硬钳位（`>= 1500 µs` 或 `>= min_reverse_pwm`），防止常规导航意外倒车抬艏。
3. **真实执行锚点回传**：`fcu_bridge_node` 发布 `/usv/fcu_bridge/applied_thrust`（经限幅、速率约束和 PWM 量化/电压修正反算后的等效 `[T_L, T_R]`），供 `FollowPathSchemeA` 作为下一拍的精确 `anchor` 输入（消除控制端与执行端的 `anchor` 失配）。

#### 难题 4：局部避障策略与控制器协同
由于 `acados` 动态 OCP 不直接读取 2D Costmap，提供两级避障方案：
- **基础版（开阔水域/湖试默认）**：依赖 `HybridAStar` 全局避障路径 + `collision_monitor` 速度多边形近距减速/急停，并在 `computeVelocityCommands()` 末尾对 NMPC 的 20 步预测轨迹做 `local_costmap` 碰撞快检（复用 `usv_mppi_cuda` 的 `footprintCost` 逻辑）；一旦预测轨迹触碰障碍（`cost >= 253`），立刻抛出 `NoValidControl` 触发 Nav2 BT 恢复或急停；
- **进阶版（复杂水域推荐）**：在 Nav2 BT 中接入自动控制器切换（当局部代价图障碍物进入警戒半径或 `FollowPathSchemeA` 报预测碰撞时，自动将 `ControllerSelector` 切至 `FollowPath` CUDA MPPI 绕障，脱困后切回 `FollowPathSchemeA`）。

#### 难题 5：实船推进器标定与 Orin 部署闭环
- **标定前置**：上实船前必须补做推进器静态/水面标定（PWM `1000–2000 µs` ↔ 实测推力 N、死区、7S 电压 `25–29 V` 补偿系数），取代目前 `T_max=25 N` 估算值和 `steering_gain=0.4 / throttle_gain=0.75` 的线性猜测；
- **Orin 部署**：在 Orin 上将 `acados` 编译安装到 `/opt/acados`（aarch64 + `HPIPM`/`BLASFEO`），修改 `scripts/deploy/deploy_orin.sh` 校验 `/opt/acados/lib/libacados.so` 存在，并在 `usv_acados` CMake 中固化 `INSTALL_RPATH`，同时把 `src/usv_scheme_a_controller/models/` 随 release 一并打包。
- **热路径内存**：初版允许 `scheme_a` 现有 `Eigen::VectorXd`（实测 5 Hz 下无抖动），M4 验收前按需将 `6×21`、`80×1` 等核心矩阵替换为定长 `Eigen::Matrix<double, 6, 21>` 以满足 `AGENTS.md` 零堆分配规范。

### 4.4 路线 1 里程碑与工期估算（合计约 2.5–3.5 周）

| 阶段 | 核心交付 | 验收门禁 | 预计周期 |
| --- | --- | --- | --- |
| **R1-M0** | 治理契约与 `usv_acados` 移植（通过 x86 编译与 5/5 单测） | `colcon build/test` 0 错 0 警告；无仿真依赖；`test_vehicle_params.py` 同步更新 | 2–3 天 |
| **R1-M1** | `scheme_a_core` 纯算法库抽取（GP + 双假设 WF-ESO + PPO v10/v9 + acados） | 与 `scheme_a` Python/C++ 离线克隆逐帧交叉比对：动作误差 `≤ 1e-12`，推力误差 `≤ 1e-11 N` | 3–4 天 |
| **R1-M2** | `SchemeAController` Nav2 插件 + 5 Hz/20 Hz 节拍解耦 + `setPlan` 重采样与碰撞快检 | 插件可通过 `controller_server` 加载；x86 `usv_sim_bringup`（`vrx_thrust`）开阔与弯道航线全闭环跑通 | 4–5 天 |
| **R1-M3** | `usv_fcu_bridge` 推力安全闸门整改 + `/usv/fcu_bridge/applied_thrust` 回传 + SITL 故障注入 | 注入障碍 `STOP`、船艏上翘、FCU 断连、模式非 `MANUAL` 均 100% 毫秒级截零推力 | 3–4 天 |
| **R1-M4** | Orin ARM64 原生编译 + `deploy_orin.sh` 适配 + 30 分钟热稳态压测 | Orin 求解 P95 `< 5 ms`，端到端 P95 `< 12 ms`，零超时，影子回放与 x86 零漂移 | 2–3 天 |
| **R1-M5** | 推进器 PWM–推力–电压标定 + 无桨台架 + 实船 P/L 与 MPPI 对比湖试 | 先通过阶段 A/B/C 辨识，再执行 R1/R2/R3 配对试验（遵循 `01_实船对比实验大纲.md`） | 3–5 天（依赖水域条件） |

---

## 5. 路线 2 详细设计与实施计划：以 `usv_mppi_cuda` 替换 NMPC

### 5.1 核心理念与两条子分支

放弃 `acados` 外部求解器，将方案 A 最具普适价值的三项机制（**在线扰动观测 ESO + 非线性残差预测 GP + 等变强化学习自适应调权 PPO**）直接注入已通过 Orin 压测与 12-21 湖试的 [usv_mppi_cuda](file:///home/trevor/usv_nav2_ws/src/usv_mppi_cuda/src/mppi_controller.cpp) 架构中。

- **路线 2A（强烈推荐的工程主力）**：基于 `lag_diffdrive` + ArduRover **`GUIDED`** 速度/偏航率闭环。100% 继承现有 `usv_nav2_ws` 安全链、12-21 飞控速度环补丁、曲率限速、防上翘倒车保护与原生 2D Costmap 避障。
- **路线 2B（动力学对照变体）**：基于 `fossen_3dof` + `MANUAL` 推力输出。可直接复用方案 A 现有 GP 快照和原版 `WorldFrameDob`，但同样面临路线 1 的推力标定与安全闸门问题，且仍需重训 PPO。下文重点详述 **路线 2A**（并在关键处标注 2B 差异）。

### 5.2 核心数学建模（重点解决 `GUIDED` 双积分冲突与 GPU 实时性）

#### 5.2.1 面向 `GUIDED` 飞控闭环的世界系漂移 ESO（核心防冲突设计）
ArduRover `GUIDED` 内环已包含纵向速度 PID（`ATC_SPEED_P/I`）和偏航率 PID（`ATC_STR_RAT_P/I`），**已经会通过积分器抑制稳态纵荡与艏摇扰动**；但飞控**完全不知道也不控制横向漂移（侧风/水流）**！若外层直接套用 Fossen 推力 ESO 强积分 $(u, r)$，会与飞控积分器产生“双积分抢控”和相位滞后。

因此，路线 2A 的 ESO 应采用**解耦世界系漂移观测器（World-Frame Drift ESO）**：
- **位置漂移通道（核心主收益，与飞控完全正交零冲突）**：
  在 `odom` 帧中，名义无风流运动学速度为 $\dot p_{\text{nom}} = R(\psi)[u,\; v_{\text{slip}}(u, r)]^\top$，其中离心侧滑沿用 12-21 标定项 $v_{\text{slip}} = -k_\beta \max(0, u)\,r$。观测器跟踪世界系合成水流/侧风漂移速度 $\hat w = (\hat w_x, \hat w_y)^\top$：
  $$\begin{aligned}
  \hat p_{k+1|k} &= \hat p_k + \Delta t \big(R(\psi_k)[u_k, v_{\text{slip},k}]^\top + \hat w_k\big), \\
  e_{p,k+1} &= p_{k+1} - \hat p_{k+1|k}, \\
  \hat p_{k+1} &= \hat p_{k+1|k} + (1 - p_w^2)\, e_{p,k+1}, \\
  \hat w_{k+1} &= \operatorname{clip}_{\|\cdot\|\le w_{\max}}\!\left(\hat w_k + \frac{(1 - p_w)^2}{\Delta t}\, e_{p,k+1}\right),
  \end{aligned}$$
  极点 $p_w \in [0.85, 0.95]$（@ 20 Hz 对应收敛时间常数 `~0.5–1.5 s`），饱和上限 $w_{\max} \approx 1.0\text{ m/s}$。
- **纵荡/艏摇残余滞后通道（可选低带宽弱观测）**：仅在飞控稳态误差持续超限或瞬态大扰动时估计低带宽残差加速度 $(\hat d_u, \hat d_r)$，极点设得比飞控速度环慢 2–3 倍（防共振），并设死区屏蔽小幅碎浪噪声；
- **注入 MPPI Rollout**：在 [mppi_math.hpp](file:///home/trevor/usv_nav2_ws/src/usv_mppi_cuda/include/usv_mppi_cuda/mppi_math.hpp#L95-L120) 的 `integratePose()` 中直接叠加带衰减的世界系漂移项：
  $$x_{t+1} = x_t + \Delta t \big(c\cdot u - s\cdot v_{\text{mid}} + \rho_{\text{ESO}}^t \hat w_x\big),\qquad y_{t+1} = y_t + \Delta t \big(s\cdot u + c\cdot v_{\text{mid}} + \rho_{\text{ESO}}^t \hat w_y\big).$$
  - **即时效果**：MPPI 4096 条采样轨迹会自动预测未来 4 s 的侧风/水流横漂，提前打蟹行提前量顶流航行，**无需任何推力标定，且对 180° 掉头天然方向正确（世界系常向量！）**。

#### 5.2.2 沿名义轨迹冻结的 Sparse GP 残差（GPU 性能破局点）
- **性能陷阱**：`usv_mppi_cuda` 每拍执行 `K=4096 × T=40 = 163,840` 次 `advance()`，若在 CUDA kernel 内每步调 Sparse GP（$M \approx 64\sim 128$ 诱导点），计算量暴涨数十倍，破坏 Orin `p95 < 8 ms` 门禁。
- **工程解法（与 Scheme A SQP-RTI 等价）**：
  1. 复用方案 A 的纯 C++ `GpResidualModel`（`gp_predictor.{hpp,cpp}`）和双假设信任门控 `DualHypothesisGpTrustGate`（切换为运动学/漂移模型新息版本）；
  2. CPU 侧每拍仅沿上一拍最优控制序列的 `T=40` 个名义状态 $(u_t^{\text{nom}}, v_t^{\text{nom}}, r_t^{\text{nom}}, u_{\text{cmd},t}^{\text{nom}}, r_{\text{cmd},t}^{\text{nom}})$ 求值 40 次 GP（5 维输入，预测体坐标系残差 $(\Delta u_t^{\text{gp}}, \Delta v_t^{\text{gp}}, \Delta r_t^{\text{gp}})$），并乘信任门控 $\beta_{\text{GP}} \in [0,1]$，耗时 `< 0.3 ms`；
  3. 写入 `Problem` 内固定长度数组 `Residual3 stage_gp_res[max_time_steps]`（已预分配，零动态 `malloc`/`cudaMalloc`），随 `Problem` 一次异步 H2D 传给 CUDA kernel；
  4. `advance()` 第 `t` 步只需做 3 次浮点加法即可融合 GP 残差！预计 Orin 上 `K=4096, T=40` 总耗时仅从 `1.5 ms` 微增至 **`1.8–2.2 ms`**。

#### 5.2.3 轻量级等变 PPO 在线调制 MPPI 权重与温度
- 复用 `p1_horizon_policy.{hpp,cpp}` 的纯 C++ Eigen MLP 推理框架与 $SE(2)$ 不变 + $\mathbb{Z}_2$ 偶对称结构；
- 在 CPU 侧每 4 拍（5 Hz，与物理动力学时间尺度匹配）推理一次（Orin 耗时 `< 0.5 ms`），在认证斜率受限安全盒内在线调制 5 维 MPPI 超参数：
  $$\theta_k^{\text{MPPI}} = \big(w_{\text{align}},\; w_{\text{angle}},\; w_{\text{rate}},\; \lambda_{\text{temp}},\; \rho_{\text{ESO}}\big) \in \mathcal{B}_{\text{safe}}^{\text{MPPI}},$$
  其中**严格锁定** `costmap_weight` 下界与 `collision_cost = 1e6` 不可被 PPO 调低，确保在线学习永不削弱避障安全优先级！
- **特别注意**：由于优化器从确定性 SQP-RTI 换成了随机采样 MPPI，**必须重训 PPO**（建议将 `mppi_solver_cpu` 封装轻量 C ABI，复用 `scheme_a` 成熟的 `route_b_weight_ppo.py` 训练管线 + 硬件域随机化在离线 CPU 集群训练，收敛后再导出 JSON 快照给 C++ 运行）。

### 5.3 路线 2 的渐进式架构优势（按步独立上线）

路线 2 最大的工程优势在于**三大组件完全解耦、每步做完即可独立下水收割收益**：
1. **第 1 步只上世界系漂移 ESO**（1 周内完工，无需采新数据/重训模型）：立刻补齐现有 `usv_mppi_cuda` 强恒定侧风/水流下直道残留稳态偏置的短板（见 `controller_tuning_changelog_20261221.md` §3.3 遗留项）；
2. **第 2 步叠加双假设门控 + 冻结轨迹 GP 残差**：用实船 12-21 及后续实验 A/B/C 录包训练 5 维闭环速度 GP，进一步压缩急弯非线性侧滑与掉速残差，且门控自动退化保证零负收益；
3. **第 3 步叠加等变 PPO 参数调制**：结合采样有效样本数 `ess`、横偏、抖振与曲率前瞻自适应调节权重与温度 $\lambda$，提升极端弯道与风浪下的平滑度与抗退化能力。

### 5.4 路线 2 里程碑与工期估算（全套约 3–4.5 周；仅 ESO 可 1 周交付）

| 阶段 | 核心交付 | 验收门禁 | 预计周期 |
| --- | --- | --- | --- |
| **R2-M0** | 扩展 `mppi_types.hpp` / `mppi_math.hpp` / `mppi_kernels.cu` 支持世界系漂移 ESO 与 `stage_gp_res[T]`（零热路径分配） | CPU vs CUDA 数值一致性 `≤ 1e-4`；DHAT 控制热路径堆分配 `0 bytes`；关闭开关时与旧版逐位一致 | 3–4 天 |
| **R2-M1** | 实现 `WorldDriftEso`（2A）与双假设门控接口，接入 `MppiController` 与 `/mppi/status` 诊断字段 | Gazebo/VRX 恒定侧流（`0.3–0.6 m/s`）与 180° 掉头仿真：直道稳态横偏降幅 `≥ 60%`，无掉头反号、无振荡；Orin P95 `< 2.5 ms` | 4–5 天 |
| **R2-M2** | 基于实船/仿真录包构建 `z=(u,v,r,u_cmd,r_cmd)` 数据集，训练稀疏 ARD-RBF GP 并接入 CPU 40 步冻结推理 | GP OOD 门控与 $\beta_{\text{GP}}$ 反号失配回退单测全绿；留出集多步开环预测误差下降；CPU+GPU 总耗时 P95 `< 3.0 ms` | 5–7 天 |
| **R2-M3** | 封装 `mppi_solver_cpu` 训练 C ABI，标定 MPPI 安全盒 $\mathcal{B}_{\text{safe}}^{\text{MPPI}}$，训练并导出等变 PPO JSON 快照 | 多种子离线基准（理想 + 滞后 + 噪声 + 浮标避障）显著优于固定权重 MPPI，且碰撞率 `0%`、`ess` 退化率下降 | 7–10 天 |
| **R2-M4** | Orin 30 分钟热稳态压测 + 实船湖试（与基线 `usv_mppi_cuda` 开关一键 A/B 对照） | Orin 四项 M4 门禁全 PASS；实船弯道与侧风 CTE 显著优于 12-21 基线 | 3–5 天 |

---

## 6. 路线 3 详细设计与实施计划：升级版运动学 MPC + 飞控 `GUIDED` 闭环

### 6.1 核心理念与对旧 `usv_kin_mpc` 的缺陷诊断

路线 3 试图结合**路线 1 的梯度型高精度（无采样抖动）**与**路线 2A 的 `GUIDED` 飞控闭环稳健性**。但不能直接复用 `scheme_a` 里现有的 `usv_kin_mpc`，因为现有生成码（[regenerate_acados_codegen.py](file:///home/trevor/scheme_a/worktrees/usv_scheme_a_v10_routeb_wt/research/scheme_a/src/usv_acados/scripts/regenerate_acados_codegen.py#L276-L420)）存在 5 项硬伤：

1. **无侧滑建模**：原 ODE 假定 $v \equiv 0$，而 12-21 实船已证明高速弯道离心侧滑 $v = -k_\beta u r$ 显著（$k_\beta \approx 0.35\text{ s}$），不建模会导致严重弯道外漂；
2. **无残差注入端口**：`np = 3`（仅 `[x_ref, y_ref, psi_ref]`），无法注入 GP 与 ESO 的逐阶段残差；
3. **无路径切向解耦**：使用世界系 `(Qx·ex², Qy·ey²)`，无法分离纵向滞后 $e_{\text{lag}}$ 与横向误差 $e_{\text{ct}}$，且无法在蟹行时解耦路径切向与目标艏向；
4. **无控制增量代价权重 $R_d$ 与在线调权接口**：仅有硬变化率约束，没有 PPO 可调制的平滑阻尼 $R_d$；
5. **求解器配置过重且参数陈旧**：使用完整 `SQP` + `MERIT_BACKTRACKING`（50 迭代）而非 `SQP_RTI`，且默认 `tau_r = 1.78 s`（实船已标定为 `0.40 s`）。

### 6.2 升级版运动学 OCP 与算法重构规范

必须重写 `regenerate_acados_codegen.py` 中的 `kinematic_v2` OCP 并重新 codegen：

- **增广状态**（`nx = 7`）：$x_{\text{aug}} = [x, y, \psi, u, r, u_{\text{cmd,prev}}, r_{\text{cmd,prev}}]^\top$；
- **控制输入**（`nu = 2`）：$u_{\text{ctrl}} = [u_{\text{cmd}}, r_{\text{cmd}}]^\top$，幅值约束 $[u_{\min}, u_{\max}] \times [-r_{\max}, r_{\max}]$，变化率约束 $|\Delta u_{\text{cmd}}| \le a_{x,\max}\Delta t,\; |\Delta r_{\text{cmd}}| \le \alpha_{z,\max}\Delta t$（内紧外松，严格满足 `velocity_smoother` 包络）；
- **离散动力学（RK4 4 子步 + 侧滑 + 漂移/GP 残差）**：
  $$\begin{aligned}
  v_{\text{slip}} &= -k_\beta \max(0, u)\,r, \\
  \dot x &= u\cos\psi - v_{\text{slip}}\sin\psi + d_{x,k}, \\
  \dot y &= u\sin\psi + v_{\text{slip}}\cos\psi + d_{y,k}, \\
  \dot\psi &= r,\qquad \dot u = \frac{u_{\text{cmd}} - u}{\tau_u} + d_{u,k},\qquad \dot r = \frac{r_{\text{cmd}} - r}{\tau_r} + d_{r,k},
  \end{aligned}$$
  其中 $(d_{x,k}, d_{y,k}, d_{u,k}, d_{r,k})$ 由世界系漂移 ESO（按 $\rho_{\text{ESO}}^k$ 衰减）与双假设门控 GP 残差融合提供；
- **阶段参数**（`np = 10`）：`[x_ref, y_ref, psi_ref, u_ref, r_ref, d_x, d_y, d_u, d_r, chi_path]`；
- **全局参数**（`np_global = 12`）：`[tau_u, tau_r, k_beta, Q_lag, Q_ct, Q_psi, Q_u, R_u, R_r, Rd_u, Rd_r, Qf_scale]`，运行时暴露有界正定权重 C ABI 在线更新 `(Q_ct, Q_psi, Rd_u, Rd_r)`（强制 `Rd_u > 0, Rd_r > 0`，保持 $\mathbb{Z}_2$ 偶对称）；
- **求解器与步长**：改用 `SQP_RTI` + `GAUSS_NEWTON` + `FULL_CONDENSING_HPIPM`；步长推荐 `dt = 0.1 s, N = 30`（10 Hz, 3.0 s 时域，比 5 Hz 更贴合 `tau_r = 0.25–0.40 s` 的快偏航动态，Orin 上 `nx=7` 单次 RTI 预计仅 `~1.0–1.8 ms`）；
- **GP 与 PPO 重构**：
  - GP 重新在 `GUIDED` 闭环数据上训练（输入 `z = (u, v, r, u_cmd, r_cmd)`，预测闭环速度与侧滑残差）；
  - ESO 采用与路线 2A 相同的**解耦世界系漂移 ESO**，避免与飞控 `ATC_SPEED_I` / `ATC_STR_RAT_I` 双积分打架；
  - PPO 在新的运动学 RTI-MPC 闭环环境中重新标定安全盒并重新训练。
- **Nav2 链路与避障**：输出标准 `TwistStamped` 经 `stamped_velocity_smoother` → `collision_monitor` → `fcu_bridge (mavros_guided_vel)`，**零安全链改造**；局部避障仍需依赖 `HybridAStar` + `collision_monitor` 急停，或障碍区自动切至 `FollowPath` MPPI。

### 6.3 路线 3 里程碑与工期估算（合计约 4–5.5 周）

| 阶段 | 核心交付 | 验收门禁 | 预计周期 |
| --- | --- | --- | --- |
| **R3-M0** | 实船完成 `fcu_speed_id_field_guide.md` 实验 A/B/C，锁定实测 `tau_u, delay_u, tau_r, k_beta` | 飞控速度环 `tau_u + delay_u < 0.80 s`，`R² ≥ 0.96` | 前置（1 场水试） |
| **R3-M1** | 编写 `kinematic_v2` OCP codegen 脚本、生成 `usv_acados` 新求解器与有界权重 C ABI | NumPy RK4 离散误差 `≤ 1e-10`；Orin 单拍 RTI `< 2 ms`；零约束残差超限 | 4–5 天 |
| **R3-M2** | 实现解耦世界系漂移 ESO + 双假设门控 + 运动学 MPC Nav2 插件（纯先验无 PPO 基线） | SITL 与 Gazebo 跑通 `GUIDED` 全链路；侧流下跟踪优于纯 `lag_diffdrive` MPPI | 5–6 天 |
| **R3-M3** | 采集实船/SITL 闭环数据集，训练运动学 5 维 Sparse GP 并接入插件 | 留出航段 1–4 s 开环预测误差显著低于标称运动学+侧滑模型 | 5–7 天 |
| **R3-M4** | 离线标定运动学权重安全盒、搭建闭环训练环境并训练等变 PPO，导出 C++ 快照 | 硬件域随机化（不同 `tau_u/tau_r`、纯延时、强侧流）下全指标优于固定权重 MPC | 8–12 天 |
| **R3-M5** | Orin 打包部署 + 热稳态压测 + 实船湖试（与 `FollowPath` MPPI 同船 `GUIDED` 对照） | 同 `GUIDED` 接口下直接对比 MPPI vs 运动学 GP-ESO-MPC-PPO | 3–5 天 |

---

## 7. 三路线横向定量对比与推荐决策策略

| 评估维度 | 路线 1：保留动力学 NMPC | 路线 2A：融入 `usv_mppi_cuda` (`GUIDED`) | 路线 3：升级运动学 MPC (`GUIDED`) |
| --- | --- | --- | --- |
| **执行模式与飞控依赖** | `MANUAL` + `/mavros/rc/override`（双推力） | `GUIDED` + `/mavros/setpoint_velocity/cmd_vel` | `GUIDED` + `/mavros/setpoint_velocity/cmd_vel` |
| **现有 Scheme A 资产复用率** | **~90%**（GP/ESO/PPO/acados 全部直接复用） | ~35%（复用 GP 推理、ESO 思想、PPO 架构；**需重训 GP/PPO**） | ~25%（复用 acados 框架与 PPO 架构；**需重编 OCP + 重训 GP/PPO**） |
| **需要重新训练模型？** | **否**（直接加载冻结快照） | 是（ESO 无需训练可先上线；GP/PPO 需重训） | 是（OCP 重写 + GP/PPO 全重训） |
| **外部库维护成本** | 高（需维护 x86 + Orin ARM64 `acados`/`hpipm`/`blasfeo`） | **极低（零外部求解器依赖，纯 C++/CUDA）** | 高（需维护 `acados` 且需自己维护新 codegen） |
| **Nav2 局部 Costmap 避障** | **无原生避障**（需靠急停或切 MPPI） | **原生支持（扫掠足迹 + 膨胀层 + 曲率限速）** | **无原生避障**（需靠急停或切 MPPI） |
| **Nav2 安全链/倒车兼容** | 需重构 `fcu_bridge` 补齐推力安全闸门 | **100% 原生兼容，零旁路** | **100% 原生兼容，零旁路** |
| **实船部署安全风险** | **高**（依赖未标定推力-PWM-电压映射，无飞控内环兜底） | **低**（飞控内环兜底 + 遥控随时切 `HOLD`） | **低**（飞控内环兜底 + 遥控随时切 `HOLD`） |
| **开阔水域跟踪精度上限** | **最高**（梯度优化，20–30 mm 级） | 中高（采样方差，10–30 cm 级，适合有障综合导航） | 高（厘米~亚分米级，无采样抖动） |
| **可渐进交付能力** | 低（必须全链与标定齐备才能下水） | **极高**（M1 仅上漂移 ESO 即可 1 周内下水见效） | 中（M2 先上无 PPO 的漂移 ESO+MPC 即可下水） |
| **端到端预计工期** | 2.5–3.5 周（不含推进器台架排期） | **全套 3–4.5 周（仅 ESO 1 周）** | 4–5.5 周 |
| **学术价值匹配度** | 直接闭环现有 *Ocean Engineering* 论文实船章节 | 极佳的新论文方向（GP-ESO-MPPI 带避障抗扰控制） | 偏向工程实用/商用飞控双环解耦抗漂移论文 |

### 推荐落地路径（双轨非互斥架构）

得益于 Nav2 `controller_server` 原生支持多插件共存（`controller_plugins`），最务实的策略取决于你的核心时间窗口：

1. **学术发表优先（论文需要补实船数据）** → **优先执行路线 1**，挂载为 `FollowPathSchemeA`，专门用于开阔湖面执行 `01_实船对比实验大纲.md` 的 P/L 与 MPPI 对比试验；常规作业与有障水域继续使用 `FollowPath`（CUDA MPPI）。
2. **实船工程与全自主避障优先** → **优先执行路线 2A**，1 周内先把**世界系漂移 ESO** 合入 `usv_mppi_cuda` 解决强侧风/水流稳态偏置，再按实船数据节奏推进冻结轨迹 GP 与轻量 PPO；**不推荐一上来就走路线 3**（其重构+重训成本最高，却依然解决不了局部 Costmap 避障，性价比低于路线 2A，仅当明确要求“`GUIDED` + 厘米级无抖动开阔测线”时才立项）。

---

## 8. 跨路线共性治理与回归清单

任何一条路线进入实施阶段，均需同步修改/通过以下 `usv_nav2_ws` 治理锚点：

- [ ] `src/usv_nav2_bringup/test/test_vehicle_params.py`：若新增端侧包（路线 1/3 的 `usv_acados`、`usv_scheme_a_controller`），更新 `EDGE_PACKAGE_DIRS` 白名单并确保 `test_edge_package_has_no_simulation_dependencies` 全绿；
- [ ] `src/usv_nav2_bringup/usv_nav2_bringup/param_builder.py`：新增对应控制器插件参数投影逻辑，保持 `usv_vehicle_params.yaml` 为唯一船体参数真源；
- [ ] `src/usv_nav2_bringup/launch/nav2_stack.launch.py` 与 `real_usv.launch.py`：在 `controller_id` 合法选项列表中注册新控制器插件名；
- [ ] `src/usv_nav2_bringup/config/nav2/base.yaml` 与 `profiles/*.yaml`：补充插件默认参数与湖试配置覆盖，确保 `enable_stamped_cmd_vel: true` 契约不被破坏；
- [ ] `src/usv_fcu_bridge`（仅路线 1 / 2B）：完成推力直通模式与 `collision_monitor` / `HoldReverseGuard` 联合门控及对应 gtest（`test_safety_monitor`、`test_hold_reverse_guard`、`test_thrust_controller`）；
- [ ] `scripts/deploy/deploy_orin.sh` 与 `scripts/orin_preflight.sh`：若引入 `acados` 与 JSON 模型快照，补齐板端依赖预检、快照 SHA-256 校验与 ELF `ldd` 检查；
- [ ] 全量回归：`colcon build --packages-ignore usv_sim_bringup`、`colcon build`、`colcon test --return-code-on-test-failure`、`colcon test-result --verbose`。

---

## 9. 决策签核表（启动 M0 前请确认）

在进入代码实施前，请勾选以下 5 项决策并回填本表：

| 决策项 | 可选项 | 待定选择 |
| --- | --- | --- |
| **1. 主实施路线** | `路线 1（保留动力学 NMPC）` / `路线 2A（MPPI + GUIDED）` / `路线 2B（MPPI + Fossen）` / `路线 3（升级运动学 MPC + GUIDED）` / `双轨（先 1 后 2A 或先 2A 后 1）` | 待确认 |
| **2. Scheme A 源版本**（路线 1 适用） | `v10.3 Route B（默认推荐，代价权重调制）` / `同时兼容 v9_fix（参考整形 4800 检查点）` | 待确认 |
| **3. 实船执行链策略** | `全船统一 GUIDED` / `启用 MANUAL + RC 覆写并补做推力-PWM-电压标定` | 待确认 |
| **4. 局部避障策略** | `仅开阔水域 + collision_monitor 急停` / `障碍区 BT 自动切 FollowPath MPPI` / `控制器原生 Costmap 避障（仅路线 2）` | 待确认 |
| **5. 首个闭环验收环境** | `x86 Gazebo (usv_sim_bringup)` / `ArduRover SITL` / `Orin 实船无 LiDAR 湖试` | 待确认 |
