# USV Nav2 工作空间

本机实船启动、串口检查和 Qt 监控站操作见[无人船启动指南](无人船启动指南.md)。

本项目是小型无人艇的 ROS 2 Jazzy / Nav2 工作空间。导航接口使用 `TwistStamped`，实船参数与航行约束集中在 `usv_nav2_bringup/config/usv_vehicle_params.yaml`。十一个端侧包可在 Jetson Orin 上独立构建，仿真资产集中在开发机专用包。坐标、飞控和构建约束见 [AGENTS.md](AGENTS.md)。

| 包 | 职责 |
| --- | --- |
| `usv_description` | 船体 URDF、传感器安装坐标与描述启动资源 |
| `usv_localization` | 飞控里程计、定位 TF 和可选的岸线地理坐标转换 |
| `usv_perception` | Unitree L1 驱动、自船屏蔽、逐点姿态补偿和水面滤波 |
| `usv_cloud_filter` | 为动态目标跟踪提供障碍点云 |
| `point_lio` | 激光雷达惯性里程计和跟踪质量检查 |
| `my_mapping_launcher` | Point-LIO 建图、飞控里程计回退和地图保存 |
| `usv_navigation` | 动态障碍跟踪、预测地图、岸线地图和水线高度计算 |
| `usv_mppi_cuda` | Nav2 MPPI 控制器及 CPU/CUDA 后端 |
| `usv_nav2_bringup` | 实船参数、Nav2 速度接口配置、启动与行为树资源、契约测试 |
| `usv_fcu_bridge` | Stamped 速度命令、MAVROS 输出模式与飞控状态接口 |
| `usv_mission_adapter` | 5G WebSocket JSON 多模式任务与实时遥测推送（已移除原有 MAVROS UDP 通道）、MAVROS 兼容航点与 Nav2 Action 适配（上位机对接见 [gcs_integration_api.md](docs/gcs_integration_api.md)，台架测试见 [m5_bench_test_guide.md](docs/m5_bench_test_guide.md)） |
| `usv_sim_bringup` | 开发机仿真世界、模型和启动资源，单向依赖端侧 bringup |

实船用 `./启动实船.sh` 启动 `usv_nav2_bringup/launch/real_orin.launch.py`。独立建图预览用 `./view_point_lio.sh`。两者共用 [雷达安装外参](src/usv_description/config/lidar_mount.yaml) 和 [自船屏蔽框](src/usv_nav2_bringup/config/lidar_hull_mask.yaml)。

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

目标系统为 Ubuntu 24.04、JetPack 7.2.2、CUDA 13.2（`sm_87`）、ROS 2 Jazzy 和 Nav2 1.3.14。在本工作空间的 Orin checkout 根目录执行下列命令。确认当前 shell 已找到 JetPack 的 CUDA 编译器，然后只安装十一个端侧包的依赖。

```bash
source /opt/ros/jazzy/setup.bash
nvcc --version
rosdep install --from-paths \
  src/usv_description src/usv_localization src/usv_perception src/usv_mppi_cuda \
  src/point_lio_ros2 src/my_mapping_launcher src/usv_navigation src/usv_cloud_filter \
  src/usv_nav2_bringup src/usv_fcu_bridge src/usv_mission_adapter \
  --ignore-src --rosdistro jazzy -y

colcon build --packages-select usv_perception usv_mppi_cuda \
  --cmake-args -DUSE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 &&
colcon build --packages-ignore usv_sim_bringup &&
colcon test --packages-ignore usv_sim_bringup &&
colcon test-result --verbose
```

第一条构建命令仅向 CUDA 包传递选项，其配置会保存在各自的 CMake 缓存中。需要从 `OFF` 恢复自动探测时，对这两个包重新传入 `-DUSE_CUDA=AUTO`。JetPack 版本和编译架构见 [NVIDIA JetPack 7.2.2](https://developer.nvidia.com/embedded/jetpack/downloads) 和 [CUDA 13.2 编译器文档](https://docs.nvidia.com/cuda/archive/13.2.2/cuda-compiler-driver-nvcc/index.html)。

## 参数变更

参数文件的注释记录了五份旧配置的来源以及物理单位。测试使用固定的审查基线，能在独立 checkout 校验数值、阻尼、开环稳定性、实船包络、飞控配置和静态依赖隔离。旧配置里的辨识 PWM 为 1000–2000 µs，实船软件 RC 覆写范围为 1100–1900 µs。巡航速度上限为 0.8 m/s，安全层限速为 3.0 m/s，辨识运动学上限为 3.3 m/s。
