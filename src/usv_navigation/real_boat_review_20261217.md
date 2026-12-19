# 实船导航与避障代码审查记录

2026-12-17 · Jetson Orin Nano · ROS 2 Jazzy · 一键启动的 MAVROS、L1、Nav2 和 CUDA MPPI 组合

> 这是 12 月 17 日的历史记录。建图来源、避障点云及实时改航线行为已更新，见[12 月 18 日回归记录](real_boat_review_20261218.md)。

本次由三个 AI 审阅助手分别检查坐标与时间、任务与规划、控制接口，再交叉复核和回归测试。使用本机隔离 ROS 域、合成输入及回环通信，未接入实船飞控或推进器。结论适用于这套软件配置，不能作为实船适航或避碰认证。

## 一条航线如何执行

```text
飞控任务 WaypointList → /target/geopath → /goal_poses
  → 取未完成的有序航点及 25 m 范围内的临时目标
  → Nav2 ComputePathThroughPoses，Smac Hybrid A*，前进型 Dubins
  → /plan → 路径校验 → /path/reference → FollowPath → CUDA MPPI
  → 速度平滑 → 独立碰撞监测 → 定位和任务检查 → 飞控桥 → MAVROS 速度指令
```

[实船操作和状态说明](../../start.md) 第 4 节给出了任务选择、重传和查看状态的命令。默认来源为 RViz，读取飞控任务需显式选择 `--goal-source mission`。默认跳过第 0 项 Home，提取任务命令 16、82 的位置和朝向。此处按航点顺序规划，不执行飞控原任务中的变速、等待等全部指令，也不将 A* 结果写回任务表。

[实船参数合并](usv_navigation/boat_addons.py) 会将基础配置的 REEDS_SHEPP 覆盖为 DUBIN，以匹配飞控桥只接受前进速度的限制。最小转弯半径配置为 7 m。系统大约每秒重新求一次局部路径。检查下列关联可以追溯一条任务到哪一步。

1. [飞控列表解析](usv_navigation/mavros_adapter.py) 在 `/gps/status` 发布 `mission_revision` 和 `mission_id_ns`。完整前缀保留时追加航点，ID 不变。替换会换 ID。重复读取不递增。间隔轮询可能错过两次读取之间发生且已恢复的编辑。
2. [规划器](usv_navigation/geodetic_goal_planner.py) 的 `route_stamp_ns` 对应上述 ID。`PLANNED` 和 `plan_seq` 表示规划结果已发布。数值递增不保证路径形状改变。检查 `next_waypoint` 确认当前进度，从 0 开始。临时目标不会计作真正航点。
3. [MPPI 路径交接](usv_navigation/rolling_mppi.py) 用 `plan_stamp_ns` 对应 `/path/reference` 的时间戳。`/usv/plan_execution` 的 `TRACKING` 仅在收到当前动作 ID 的反馈后发布。检查事件时刻、飞控桥状态和实测里程计以确认实际运动。
4. [实船参数](config/geodetic_io_real.yaml) 要求近期有效的执行状态才能推进航点。中间点容差为 1 m。末点还要求距离不超过 0.5 m、航向误差不超过 0.35 rad、速度不超过 0.2 m/s。整条任务以 `SUCCEEDED` 为准。

## 已修复或核实的缺陷

| 原有现象或风险 | 本次处理 | 验证位置 |
| --- | --- | --- |
| 固定目标随俯仰在高度带中进出，船体回波可能越过矩形边界 | 先在实体船系排除自身，再按 L1 采样时间转到水平船系。Point-LIO 机体系帧保留相对于帧末的点时间 | [倾斜及转向测试](test/test_real_boat_mount.py) |
| 帧头姿态无法覆盖帧内起伏 | 独立碰撞过滤器从同一姿态 TF 按点补偿横滚、俯仰，避免额外依赖世界定位 | [独立过滤器](../../mppi_ws/src/usv_perception/src/water_cloud_filter_node.cpp) |
| 离开出发点后，近船动态障碍可能因距地图原点太远而被删除 | 在同一船位的参考时刻计算预测点距离和逆变换，拒绝重复及过期测量 | [动态跟踪测试](test/test_dynamic_obstacle_tracker.py) |
| 过滤器接收的高度范围与代价图层二次过滤不一致 | 将图层及数据源的高度上下限统一到 −0.10 至 4.00 m，全局实时标记上限由 25 m 扩至 35 m | [真实 Nav2 栅格和规划测试](test/test_nav2_mpc_pipeline.py) |
| 无定位时航点距离校验可能被绕过，错误航点可能被跳过 | 等待有效定位，拒绝无效整表，替换或清空时撤销旧路径。实船入口按来源选择规划器订阅 | [航点转换](usv_navigation/target_waypoints_to_goals.py)及[规划测试](test/test_mpc_integration.py) |
| 规划服务器离线、地图过期或迟到的动作结果可能留下旧路径 | 检查请求代次与结果时效，清空失效路径，拒绝单点及零长度规划，暂时阻塞保留任务再试 | [规划器](usv_navigation/geodetic_goal_planner.py) |
| 快速重规划、取消与异步反馈可能交错 | 排队时只保留最新路径，复用 Nav2 动作抢占，取消后拒绝迟到响应。检查两路扫描、姿态及里程计采样年龄 | [异步回归测试](test/test_rolling_mppi_actions.py) |

## 点云与水平面的关系

```text
camera_init   飞控局部 ENU
└── base_link   平面位置与艏向，Z 固定为零
    ├── base_stabilized   与 base_link 重合，供碰撞扫描使用
    └── base_hull   绕共同原点横滚、俯仰
        └── L1、相机、船底等安装外参
```

[飞控中继](usv_navigation/fcu_localization.py) 和[安装 TF](../my_mapping_launcher/launch/real_boat_system.launch.py) 共同提供姿态。[规划点云](../usv_cloud_filter/src/obstacle_filter.cpp) 使用 `base_link(参考时刻) ← camera_init ← base_hull(采样时刻) ← 传感器`，使一帧落到同一水平参考时刻。独立碰撞扫描仅使用倾斜和固定安装变换，帧内转艏和水平移动仍可留下残差。两条链都不估算波浪升沉，缺少逐点时间时退回帧时刻。

合成测试覆盖 80 ms 内从 +8° 到 −8° 横滚、−5° 到 +5° 俯仰、4° 转艏和 6 cm 平移。两个规划输入的三个固定目标在对齐采样时刻的坐标误差均小于 0.1 mm。独立碰撞测试在无世界定位时覆盖 ±10° 俯仰。这里的误差只验证已知矩阵和时间戳下的计算，不包含实船传感器误差、异步采样或外参偏差。

## 仍需处理的风险

- **水线与姿态基准**。现有高度零点在船底以上约 0.86667 m。按当前下限，水平静止时低于船底以上约 0.767 m 的回波可能全部被剔除。需实测吃水和目标露出水面的高度。不要把岸墙的识别结果直接外推到小浮标、绳索或低矮障碍。
- **时钟和外参**。核对飞控确实给出船中心位置及船轴姿态。飞控桥对未来的里程计时间戳比上游更严格，时差可能触发失效保护。检查姿态和里程计频率、点时间字段、TF 迟到及丢帧。5 ms 是插值间距，不能提高飞控实际采样频率。
- **远岸**。滚动全局图宽 100 m，局部图宽 60 m，实时点标记上限分别为 35 m 和 25 m。实测合成回波在 30.2 m、32.2 m 的纵向位置可标记，在 40.2 m 的位置仍为未知。全局允许搜索未知区。启动阶段冻结的背景供动态跟踪使用，并非全域地图。应使用已配准岸线或禁航区约束完整航线，保留局部重规划。在此之前按可通行水域布置中间航点，避免临时目标落岸而持续阻塞。
- **预测点清除**。[代价地图](config/nav2_params_real.yaml) 中动态预测和实时回波共享障碍图层，二者都启用射线清除。预测点不能证明沿途为空水域。预计上线前应以实录数据测试交叉目标遮挡，并考虑把预测点分到具有独立过期机制的图层。
- **重启和航点**。任务身份及取消记录在内存中。单独重启规划器会丢失进度，有可能再次执行保留的 `/goal_poses`。整套重新启动也会重新读取飞控任务。完全相同的重传无法可靠表达重跑意图。若需要跨重启续航，应增加独立任务 ID、持久化进度与显式恢复操作。
- **围栏与运动**。地理输入的 5 km 上限独立于[飞控桥 200 m 围栏](../../mppi_ws/src/usv_fcu_bridge/include/usv_fcu_bridge/safety_monitor.hpp)。围栏检查实际位置，规划器不会自动沿圆形内侧选路。保持现有围栏。测试中的船体静止，速度归零只说明软件输出，未验证真实停车距离、最小转弯半径、风流漂移、动力与电池保护阈值。

## 本次测试结果

| 范围 | 结果 |
| --- | --- |
| 导航包 `usv_navigation` | 248 项通过，0 跳过，包括两条实际 CUDA 联调路径 |
| `usv_fcu_bridge`、`usv_mppi_cuda`、`usv_perception` | 分别通过 14、12、17 个 GoogleTest 用例，未重复统计 CTest 包装项 |
| 录包话题与配置 | 51 项通过，缺少可选 `usv_sim_bringup`，5 项仿真入口检查跳过 |
| Point-LIO 与云过滤器 | 构建通过，包检查无失败。ament 跳过 cppcheck 2.13.0 的自动检查，另行对两个过滤器执行警告及可移植性检查，未报告此类问题。额外的性能检查提示 11 处参数可使用构造器初始化列表 |
| 启动命令预览 | `--goal-source mission --record light --dry-run` 确认已启用任务下载和 MPPI，关闭航迹回写 |

## 验证方式

使用 [启动说明](../../start.md) 构建后，在不连接实船的终端中执行。测试选择本机其他隔离域运行合成节点。

```bash
source real_boat_env.sh
export ROS_DOMAIN_ID=181 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base log/real_boat_integration test --base-paths src \
  --packages-select usv_navigation --build-base build/real_boat_integration \
  --install-base install/real_boat_integration --executor sequential
colcon test-result --test-result-base build/real_boat_integration/usv_navigation --verbose
```

[CUDA 集成测试](test/test_mppi_pipeline.py) 的 reference 用例检查切换路径、临近障碍停车、清障、取消和恢复。mission 用例从模拟 MAVROS 任务表开始，实际走航点投影、Nav2、路径桥和 CUDA MPPI，校验反馈时间戳以及重复、追加、替换和清空行为。没有启动真实硬件驱动或向实船发送控制命令。
