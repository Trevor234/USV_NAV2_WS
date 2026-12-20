# USV Nav2 工作空间约束

## 工作空间与依赖边界

- 所有源码、配置和文档修改限定在 `/home/trevor/usv_nav2_ws`，临时构建产物按任务要求处理。旧工作空间 `/home/trevor/USV` 严禁修改，只允许只读核对其中的 YAML 配置和 `vrx_model.py` / `vrx_model.yaml`。
- 严禁访问或修改板端既有的 `/home/trevor/usv_mpc_ws_scheme_a`。端侧目标为 Jetson Orin Nano Super、Ubuntu 24.04、JetPack 7.2.2、CUDA 13.2（`sm_87`）和 ROS 2 Jazzy。
- 严禁把 SSH 密码、NTRIP 凭据和其他私密信息写入仓库文件。凭据由部署环境单独提供。
- `usv_sim_bringup` 只可向端侧包建立依赖。所有十一个活跃端侧包（`usv_description`、`usv_localization`、`usv_perception`、`usv_cloud_filter`、`point_lio`、`usv_mppi_cuda`、`usv_fcu_bridge`、`usv_mission_adapter`、`usv_navigation`、`my_mapping_launcher`、`usv_nav2_bringup`；以及经 `COLCON_IGNORE` 归档的可选包）的构建、测试、运行及传递依赖均禁止引入 `usv_sim_bringup`、`gz`、VRX、Gazebo 及其桥接包。端侧必须能执行 `colcon build --packages-ignore usv_sim_bringup`。Nav2 组件按包选择，Jazzy 上游 `nav2_bringup` 会传递引入 Gazebo。
- 全栈使用 Ubuntu 24.04、ROS 2 Jazzy 和 Nav2 1.3.x，Milestone 0 基线为 Nav2 1.3.14。C++ 包使用 `ament_cmake` 和 C++17，启用 `-Wall -Wextra -Wpedantic`。
- `usv_mppi_cuda` 和 `usv_perception` 支持 `-DUSE_CUDA=AUTO|ON|OFF`。默认 `AUTO` 探测编译器并允许 CPU 构建，`ON` 要求 CUDA，`OFF` 跳过探测。默认 `CMAKE_CUDA_ARCHITECTURES="75;87"`，Orin 原生构建可显式指定 `87`。在控制循环热路径严禁调用 `malloc` 或 `cudaMalloc`，工作区缓冲在控制循环启动前分配。

## TF、里程计与速度接口

```text
map (ENU)
└── odom
    └── base_link (FLU)
        ├── base_stabilized
        ├── base_hull (identity to base_link)
        ├── boat_bottom (z = -0.86667 m)
        ├── imu_link
        ├── gnss_link
        └── lidar_link
            └── lidar_imu_link
```

- `map` 使用 ENU，`base_link` 使用 FLU（x 前、y 左、z 上），`Z=0` 对齐 Unitree L1 IMU 高度（`boat_bottom` 在 `z = -0.86667 m`）。`base_link` 的平面原点在船体几何包络中心。实测船体包络为 `1.21 × 0.62 m`（x ±0.605 m、y ±0.31 m，外接半径 0.680 m），质心在 `(+0.12, 0, 0) m`。
- `base_stabilized` 消除横摇和纵摇并保留航向，用于按点云时间戳将 3D LiDAR 点云转换到水平坐标系后进行水面滤波与避障。`base_hull` 与 `base_link` 为恒等静态变换，供船体自身掩膜与建图外参统一引用。传感器坐标系以 `base_link`（或 `lidar_link`）为父级，外参来自实测标定（`lidar_link` 在 `[0.0, -0.10, -0.00667] m`、yaw `+45°`）。
- `nav_msgs/msg/Odometry` 的 pose 使用 `header.frame_id`，twist 使用 `child_frame_id`。当 `child_frame_id=base_link` 时，`twist.twist.linear.x` 已是艇体纵向速度，严禁按 yaw 二次旋转。
- Nav2 速度链的各发布端和订阅端都启用 `enable_stamped_cmd_vel: true`。速度统一为 `geometry_msgs/msg/TwistStamped`，`header.frame_id=base_link`。发布端负责填写消息头，中间节点保持该帧约定，桥接端校验时间戳和帧。启用 stamped 类型的开关仅选择消息类型，集成时仍须核对各节点生成的消息头。
- 若启用原生 Nav2 1.3.14 的 `docking_server`，接入速度链前须在发布端补齐进出坞命令和零速度命令的 `header.frame_id=base_link`。该版本在这些路径上只填写时间戳。[Nav2 1.3.14 DockingServer 源码](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_docking/opennav_docking/src/docking_server.cpp)

## 实船飞控接口

- 启动时必须严格校验 `output_mode=mavros_guided_vel` 对应 `allowed_fcu_modes==["GUIDED"]`，`output_mode=mavros_rc_thrust` 对应 `allowed_fcu_modes==["MANUAL"]`。发现未知输出模式、配置不匹配、FCU 状态缺失或陈旧、当前模式不匹配时禁止下发控制命令。
- 实船强制 `auto_arm=false`、`auto_mode_switch=false`、`failsafe_mode="report"`。故障处理由操作员根据报告执行。
- 推进器与 RC 覆写 PWM 范围统一契约为 `1000–2000 µs`、中位 `1500 µs`。`usv_vehicle_params.yaml` 的 `thruster`、`rc_override` 与 `mavros_contract` 须保持一致，bringup 启动及 `RcThrust` 构造时通过 `validateRcPwmContract` 严格校验，不匹配时禁止下发控制命令。
- MAVROS 必须配置 `plugin_denylist: ["sys_time"]`，用于规避 MicoAir743 的 `SYSTEM_TIME` 越界导致 MAVROS abort。仓库中的凭据规则同样适用于 MAVROS 和 GNSS 配置。

## 实船参数与验证

- `src/usv_nav2_bringup/config/usv_vehicle_params.yaml` 是实船参数唯一运行时来源。各节点参数从此文件映射，辨识值、单位、符号和来源随配置保留。旧 MPC 调谐值用于追溯。
- 质量矩阵采用原始辨识交叉项。旧仿真的对称化仅适用于仿真投影。用质量矩阵对称部分检验实二次型正定，用原始矩阵检验静止点速度子系统的开环特征值。
- 修改参数或依赖后依次验证端侧构建、全量构建、`colcon test` 和 `colcon test-result --verbose`。Milestone 0 由 Advisor 审查通过后再提交。
