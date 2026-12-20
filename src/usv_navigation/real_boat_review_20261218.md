# 实船三维建图、调平避障与航线重规划复查

> 12 月 19 日已增加独立的 WGS84 岸线和禁航区图层。下文记录 12 月 18 日的测试条件。启用方法及限制见[实船启动说明](../../start.md#可选的静态岸线与禁航区)。

2026-12-18，Jetson Orin Nano，ROS 2 Jazzy。对应 [MAVROS 实船入口](../my_mapping_launcher/launch/real_boat_system.launch.py) 和 [操作说明](../../start.md)。所有输入均由本机隔离 ROS 域提供，未接入飞控、雷达、推进器或实船水面数据。

## 三条数据流

| 用途 | 位姿与输入 | 输出 |
| --- | --- | --- |
| 三维建图 | [建图节点](../my_mapping_launcher/src/boat_mapper.cpp) 将合格的 Point-LIO 位姿与配准点云一起对齐到飞控 ENU。配准不可靠时，按采样时刻用飞控 XYZ、姿态和安装外参变换原始扫描 | 同戳的 `/usv/mapping/pose`、`/usv/mapping/cloud`，以及抽稀轨迹和累计地图 |
| 实时避障 | [点云过滤器](../usv_cloud_filter/src/obstacle_filter.cpp) 用实体船体坐标去掉自身回波，再用飞控 IMU 和平面里程计将每个点变换到帧头的水平船系。独立碰撞监测使用飞控倾角 | 导航使用 `/usv/raw_obstacle_cloud` 和动态预测。碰撞监测使用 `/perception/scan` |
| 航线执行 | [任务接收](usv_navigation/mavros_adapter.py) 比较全部有效航点。[规划器](usv_navigation/geodetic_goal_planner.py) 根据剩余任务和滚动代价地图请求 Nav2 Smac Hybrid A* | [路径桥](usv_navigation/path_to_mpc_bridge.py) 输出 `/path/reference` 给 [MPPI](usv_navigation/rolling_mppi.py) |

建图和导航共用飞控 ENU 参考系。建图保留 Z，导航将船体位置投影到 Z 为零的平面。避障仍保留各点相对高度。建图节点不会改变导航 TF，也不会把回退数据插入 Point-LIO 的内部地图。实船导航保留原有飞控、RTK、双天线定向与地理转换检查。

## 复查结果

| 场景 | 观察到的行为 |
| --- | --- |
| 原生 Point-LIO 与建图节点 | 向两个节点提供静止六面房间的合成扫描，每帧 2400 点。18 帧均有输出，7 帧采用配准结果，11 帧使用飞控，包含初始化、一次短暂回退和回切。配准的 7 帧中，LIO 里程计、配准点云、统一位姿和统一点云时间戳相同。 |
| [移动、转向、升沉与固定地标](test/test_boat_mapper.py) | 模拟退化时仍收到配准结果、重建局部原点、位姿偏离和重复扫描。前 8 帧共 3 帧使用 LIO、5 帧使用飞控，导出的 PCD 仅保留 3 个预设地标。无 RTK 时三维建图仍有输出，导航里程计保持关闭。 |
| [帧内调平](test/test_real_boat_mount.py) | 80 ms 内横滚从 +8° 到 −8°，俯仰从 −5° 到 +5°，伴随转向和平移。只发原始扫描和飞控位姿时，五路输出点坐标和时间戳均符合预期。缺少姿态变换时丢帧。 |
| [航线更新](test/test_mpc_integration.py) | 追加沿用进度，修改中间点、删除或重排会重置。明确清空后重传相同表可重新执行。无效编辑先停止，修回原表保留进度和取消状态。旧规划结果不能覆盖新任务。 |
| [Nav2 与 CUDA MPPI 联调](test/test_mppi_pipeline.py) | 不发布 LIO 跟踪状态。给定静止船位，依次测试直行、尾部追加右侧航点、改为左侧航线和清空。跟踪反馈与规划时间戳匹配。依次切断障碍点云、IMU、扫描和里程计，速度出口均持续为零，恢复并重新规划后重新跟踪。 |
| [路径时序](test/test_live_path_guard.py) 与 [动作切换](test/test_rolling_mppi_actions.py) | 丢弃迟到或重放的旧规划。带有效时间戳的取消与替换按源时间处理，同一时刻取消优先。直接取消与输入超时仍立即停跟。 |

## 构建与测试

- 实船工作区的 `my_mapping_launcher`、`usv_navigation` 和 `usv_cloud_filter` 已构建。任务来源为 `mission`、录制级别为 `light` 的启动命令已通过 `--dry-run` 检查。
- `colcon test-result` 显示 `usv_navigation` 299 项全部通过。`usv_cloud_filter` 共 17 项，16 项通过，1 项跳过。
- `my_mapping_launcher` 共 79 项，13 项通过，1 项跳过，65 项失败。失败均来自原有脚本的 `flake8` 和 `pep257`。对照改动前的脚本，两个检查工具的输出分别完全一致。新增 C++ 建图节点和点云过滤器另行运行 `cppcheck --enable=warning,portability --std=c++17`，未报告问题。
- 录制配置测试通过 51 项，缺少可选的 `usv_sim_bringup` 跳过 5 项。`light` 包含建图来源和位姿，`full` 另含原始扫描、统一点云、地图与轨迹。

## 现场还要确认什么

1. **实测外参和时钟。** 复核飞控局部位姿参考点、船头方向、L1 的安装位置与航向。用固定岸标检查不同横滚、俯仰、转向下的重复观测，分别统计水平位置和高度的离散程度。避障仍未补偿整体升沉。
2. **定位和点云质量。** 飞控可能已融合 RTK，也可能漂移或重置原点。建图的 0.8 m 和 5° 是切换阈值。缺乏真实回波时，飞控坐标无法补出障碍。出现 `fcu_pose_jump_restart_mapping` 时旧图保留，核实坐标后重新建图。Point-LIO 锁定 `LOST` 后需要重新初始化该算法。
3. **任务生效。** 依次核对 `/gps/status` 的任务变更、`/usv/goal_status` 的 `PLANNED` 和 `/usv/plan_execution` 中同一 `plan_stamp_ns` 的 `TRACKING`。动作反馈只能证明软件已切换，实际移动还需核对飞控里程计。两次轮询间丢失的中间编辑无法推断。
4. **岸线覆盖。** 当前规划仍按约 25 m 的局部目标滚动推进。累计三维图可能含运动物体，未接入静态岸线层。远处未观测的岸线仍会影响选路。长距离任务应使用已核实的水上中间航点。
