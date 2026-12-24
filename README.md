# USV Nav2 工作空间

本工作空间为小型无人艇建立独立的 ROS 2 Jazzy / Nav2 1.3.14 运行与开发环境。导航接口统一使用 `TwistStamped`，实船参数与航行约束集中在 `usv_nav2_bringup/config/usv_vehicle_params.yaml`。十一个端侧包可在 Jetson Orin Nano Super 上独立构建与运行，仿真资产集中在开发机专用包 `usv_sim_bringup`。坐标变换、飞控接口和构建约束见 [AGENTS.md](AGENTS.md)。

| 包 | 职责 |
| --- | --- |
| `usv_description` | 船体 URDF、传感器安装坐标与描述启动资源 |
| `usv_localization` | GNSS/IMU 状态估计、`odom_tf_bridge_node` 里程计与定位 TF |
| `usv_perception` | 3D LiDAR 水面滤波、障碍感知与 `/perception/scan`，支持 CPU/CUDA |
| `usv_cloud_filter` | 水面点云预处理（高度带裁剪、体素降采样、半径离群点剔除）与 `obstacle_filter` |
| `point_lio` | Point-LIO 激光惯性里程计与建图（源码目录 `src/point_lio_ros2`） |
| `usv_mppi_cuda` | Nav2 Controller 插件（`FollowPath`、`FollowPathCPU`、`FollowPathSafe`），CPU/CUDA 双后端与 `lag_diffdrive` / `fossen_3dof` 模型 |
| `usv_fcu_bridge` | Stamped 速度命令桥接、`stamped_velocity_smoother`、推进器与 RC 推力输出、`HoldReverseGuard`、推进器健康与飞控安全监控、NTRIP RTCM 注入 |
| `usv_mission_adapter` | 5G WebSocket JSON 多模式任务与实时遥测推送（已移除 MAVROS UDP 通道）、MAVROS 兼容航点与 Nav2 Action 适配（上位机对接见 [gcs_integration_api.md](docs/gcs_integration_api.md)，协议见 [mission_json_protocol.md](docs/mission_json_protocol.md)，台架测试见 [m5_bench_test_guide.md](docs/m5_bench_test_guide.md)） |
| `usv_navigation` | Nav2 行为树、岸线地图、动态障碍跟踪与导航配置资源 |
| `my_mapping_launcher` | Point-LIO、水面滤波与 `real_boat_system` 建图启动资源 |
| `usv_nav2_bringup` | 实船参数、Nav2 速度契约、启动与行为树资源、契约测试（零 C++ 配置/启动包） |
| `usv_sim_bringup` | 开发机仿真世界、模型、SITL 与仿真启动资源，单向依赖端侧包 |

经 `COLCON_IGNORE` 归档的可选包：`lidar_camera_fusion`、`orbbec_reconstruction`、`visual_loop_closure`、`usv_monitor`。

MPPI 控制器、CUDA 核函数、推进器健康监控、`HoldReverseGuard`、驻停直控与实船启动均已实现。模型验证见 [m2_mppi_validation.md](docs/m2_mppi_validation.md)，Orin 基准见 [m4_orin_benchmark.md](docs/m4_orin_benchmark.md)，飞控速度接口见 [fcu_speed_id_field_guide.md](docs/fcu_speed_id_field_guide.md)，调参记录见 [controller_tuning_changelog_20261221.md](docs/controller_tuning_changelog_20261221.md)。[`velocity_contract.yaml`](src/usv_nav2_bringup/config/nav2/velocity_contract.yaml) 是 Jazzy 的 ROS 参数片段，由 `nav2_stack.launch.py` 合并；bringup 配置按 `config/nav2/`（含 `profiles/`）、`config/hardware/`、`config/rviz/` 组织。

## 开发机

在 Ubuntu 24.04 安装 ROS 2 Jazzy、colcon、CMake 和 C++ 工具链，使用 Nav2 1.3.14 的组件。已初始化 rosdep 的环境可先按 `package.xml` 安装依赖。上游 `nav2_bringup` 的依赖清单包含 Gazebo，因此此工作空间直接声明所需的 Nav2 组件。

```bash
cd /home/trevor/usv_nav2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

```bash
source /opt/ros/jazzy/setup.bash && colcon build --packages-ignore usv_sim_bringup
source /opt/ros/jazzy/setup.bash && colcon build && colcon test && colcon test-result --verbose
```

若 CMake 从用户目录选中其他版本的 Python 且 ament 无法导入 `catkin_pkg`，用 Ubuntu 24.04 系统解释器重新配置一次。此选项保存在各包的构建缓存中。

```bash
colcon build --cmake-clean-cache --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

两处 CUDA 探测默认使用 `AUTO` 和目标架构 `75;87`。编译器可用时启用 CUDA 语言，探测失败时继续 CPU 构建。可单独选择这两个包并显式关闭 CUDA。

```bash
colcon build --packages-select usv_perception usv_mppi_cuda --cmake-args -DUSE_CUDA=OFF
```

## Jetson Orin Nano Super 原生构建

目标系统为 Ubuntu 24.04、JetPack 7.2.2、CUDA 13.2（`sm_87`）、ROS 2 Jazzy 和 Nav2 1.3.14。首次安装与发布流程见 [orin_deployment.md](docs/orin_deployment.md)。在本工作空间的 Orin checkout 根目录执行下列命令。确认当前 shell 已找到 JetPack 的 CUDA 编译器，然后只安装十一个端侧包的依赖。

```bash
source /opt/ros/jazzy/setup.bash
nvcc --version
rosdep install --from-paths \
  src/usv_description src/usv_localization src/usv_perception src/usv_cloud_filter \
  src/point_lio_ros2 src/usv_mppi_cuda src/usv_fcu_bridge src/usv_mission_adapter \
  src/usv_navigation src/my_mapping_launcher src/usv_nav2_bringup \
  --ignore-src --rosdistro jazzy -y

colcon build --packages-select usv_perception usv_mppi_cuda \
  --cmake-args -DUSE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 &&
colcon build --packages-ignore usv_sim_bringup &&
colcon test --packages-ignore usv_sim_bringup &&
colcon test-result --verbose
```

第一条构建命令仅向 CUDA 包传递选项，其配置会保存在各自的 CMake 缓存中。需要从 `OFF` 恢复自动探测时，对这两个包重新传入 `-DUSE_CUDA=AUTO`。JetPack 版本和编译架构见 [NVIDIA JetPack 7.2.2](https://developer.nvidia.com/embedded/jetpack/downloads) 和 [CUDA 13.2 编译器文档](https://docs.nvidia.com/cuda/archive/13.2.2/cuda-compiler-driver-nvcc/index.html)。

## 实船与仿真启动

```bash
# Orin 实船（默认无 LiDAR，按需开启外设与录包）
ros2 launch usv_nav2_bringup real_usv.launch.py \
  trial_profile:=lake_trials output_mode:=mavros_guided_vel enable_lidar:=true enable_rosbag:=true

# 开发机仿真
ros2 launch usv_sim_bringup sim_nav2.launch.py controller_id:=FollowPath
```

`real_usv.launch.py` 支持 `trial_profile:=real_safe|lake_trials|large_lake`、`output_mode:=mavros_guided_vel|mavros_rc_thrust`、`enable_lidar`、`enable_rviz`、`enable_ntrip`、`enable_rosbag` 及 `rosbag_prefix`。湖试执行步骤见 [FIELD_RUNBOOK_NAV2.md](docs/lake_trials/FIELD_RUNBOOK_NAV2.md)，SITL 安全验证见 [m3_sitl_safety.md](docs/m3_sitl_safety.md)。

## 部署与现场脚本

`scripts/deploy/deploy_orin.sh` 与 `rollback_orin.sh` 负责 Orin 原子发布与回退，`scripts/orin_preflight.sh` 检查主机、CUDA、ROS 与设备；`scripts/field_startup_check.sh`、`field_trial_runner.py`、`generate_lake_trial_missions.py`、`gcs_ws_mission.py` 用于现场检查、湖试执行与上位机遥测联调。

## 参数变更

参数文件的注释记录了五份旧配置的来源以及物理单位。测试使用固定的审查基线，能在独立 checkout 校验数值、阻尼、开环稳定性、实船包络、飞控配置和静态依赖隔离。推进器与 RC 覆写 PWM 统一契约为 1000–2000 µs、中位 1500 µs。巡航速度上限为 0.8 m/s，安全层限速为 3.0 m/s，辨识运动学上限为 3.3 m/s，电子围栏半径 250 m。
