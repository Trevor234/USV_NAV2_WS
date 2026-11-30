# Unitree L1 雷达迁移与实施计划（Gemini Advisor + Codex CLI）

## 1. 目标与已确认决策

本计划用于将 `/home/trevor/usv_nav2_ws/lidar_project` 中的实体 **Unitree LiDAR L1** 雷达驱动与实船安装标定迁移至 `usv_nav2_ws`，替换实船链路中缺失/虚拟的雷达输入，同时保持仿真（Gazebo VRX/Buoy Field）与端侧 7 包契约完全兼容。

已与用户确认的 4 项关键决策：
1. **工作空间隔离（不构建 `lidar_project`）**：通过 `lidar_project/COLCON_IGNORE` 与 `.gitignore` 将 `lidar_project/` 及 `lidar_project.tar` 彻底隔离在 `colcon` 构建与 Git 索引之外。
2. **迁移范围**：仅迁移 Unitree L1 实体雷达驱动 + 实船安装外参 + 适配 L1 稀疏扫描的水面滤波配置 + `real_orin.launch.py` 集成。定位继续采用 MAVROS EKF3 + `usv_localization/odom_tf_bridge_node`（提供 `map -> odom -> base_link -> base_stabilized`），水面滤波继续采用 CUDA/CPU `usv_perception/water_cloud_filter_node`；不迁移 `point_lio_ros2`、`usv_cloud_filter`、`lidar_timestamp_adapter`、`river_reflection_lab` 及非雷达包。
3. **包结构（方案 A）**：将 Unitree L1 SDK（v1.0.16）与原生 ROS 2 Jazzy C++17 驱动直接集成到 `src/usv_perception`，**零 PCL 依赖**（直接打包 `sensor_msgs::msg::PointCloud2` 预分配缓冲），严格保持 `AGENTS.md` 与 `test_vehicle_params.py` 规定的 7 个端侧 `ament_cmake` 包契约，且不引入 GPL/PCL/仿真依赖。
4. **默认开关与实船外参**：
   - `src/usv_nav2_bringup/launch/real_orin.launch.py` 中 `enable_lidar` 默认设为 **`true`**（默认 `lidar_source:=unitree_l1`）。
   - `src/usv_nav2_bringup/launch/sitl_nav2.launch.py` 显式声明并透传 `enable_lidar` 默认 **`false`**（`lidar_source` 默认 `external`），保护无实体雷达的 M3 SITL 安全测试（`run_m3_sitl_safety.py`）。
   - 实船安装外参以 `lidar_project/src/my_mapping_launcher/config/sensor_mounting_real.yaml` 为准：
     - 船底参考系 `boat_bottom` 下：`xyz=[0.0, -0.10, 0.86] m`，`rpy_deg=[0.0, 0.0, 45.0]`（yaw = `+0.7853981634 rad`）。
     - 折算到 `usv_nav2_ws` 的水线 `base_link`（`usv_vehicle_params.yaml` 中 `draft=0.10 m`，即 `boat_bottom` 在 `z=-0.10 m`）：**`lidar_xyz="0.0 -0.10 0.76"`**、**`lidar_rpy="0.0 0.0 0.7853981634"`**。
     - L1 内部标定 `lidar_in_imu=[0.007698, 0.014655, -0.00667] m`、`rpy=[0, 0, 0]`，即 `lidar_imu_link` 相对 `lidar_link` 为 **`[-0.007698, -0.014655, 0.00667]`**。
   - `src/usv_sim_bringup/launch/sim_nav2.launch.py` 显式向 `description.launch.py` 传入仿真外参 `lidar_xyz:='0.15 0.0 0.45'`、`lidar_rpy:='0.0 0.0 0.0'`，与 `models/usv/model.sdf` 保持一致。

---

## 2. 关键工程陷阱与对策

| 陷阱 | 风险 | 对策 |
| --- | --- | --- |
| 1. `lidar_project/` 位于工作空间根下 | `colcon` 扫描到重名包和 `vrx`，且 3.5 GB `lidar_project.tar` 易误入 Git | 在 `lidar_project/COLCON_IGNORE` 标记忽略，并在 `.gitignore` 忽略 `lidar_project/` 与 `lidar_project.tar` |
| 2. `base_link` Z=0 基准差异 | `lidar_project` 以 L1 IMU 高度为 `z=0`，而 `usv_nav2_ws` 以水线为 `z=0`（`draft=0.10 m`） | 严格换算 `0.86 - 0.10 = 0.76 m`，并在 URDF 增加 `boat_bottom` 参考关节核对 `boat_bottom -> lidar_link = (0, -0.10, 0.86)` |
| 3. 修改默认 `lidar_mount.yaml` 影响仿真 | `sim_nav2.launch.py` 原先未传 `lidar_xyz`/`lidar_rpy`，会导致仿真传感器与 URDF 错位 | 在 `sim_nav2.launch.py` 中显式覆盖 `lidar_xyz:='0.15 0.0 0.45'` 与 `lidar_rpy:='0.0 0.0 0.0'` |
| 4. L1 非重复稀疏扫描与 `inf_is_valid` | L1（`cloud_scan_num=18`，约 2160 点/帧）比仿真 16 线稀疏，720 bins + `inf_is_valid: true` 易误清除中远距障碍 | 为 L1 提供专用参数文件 `lidar_unitree_l1.yaml`（`scan_bins: 360`、`voxel_size: 0.30`、`min_points_per_voxel: 2`、`max_range: 30.0`） |
| 5. 依赖与包数契约 | `unitree_lidar_ros2` 依赖 PCL 且 `test_vehicle_params.py` 锁定 7 个端侧包 | 采用方案 A，零 PCL 重写打包器并入 `usv_perception`，保持 `-Wall -Wextra -Wpedantic` 零警告及 7 包契约 |

---

## 3. 协同工作流（Gemini Advisor + Codex CLI）

每个 Milestone 均按以下闭环执行，禁止跨阶段盲改：
1. **Codex CLI 实施**：`codex exec -C /home/trevor/usv_nav2_ws -s danger-full-access` 按对应 Milestone 规范修改代码与单测（注：本机 Ubuntu 24.04 `kernel.apparmor_restrict_unprivileged_userns=1` 限制 `bwrap` 创建 userns `uid_map`，因此使用 `-s danger-full-access` 并配合分阶段文件边界约束与 Advisor Gate `git diff` 审计）。
2. **本地构建与验证**：在工作空间执行对应 Milestone 的 `colcon build` / `colcon test` / `ldd` / `pytest` 验证。
3. **Gemini Advisor Gate 审查**：核对 `git diff`、约束合规性（`AGENTS.md`、无仿真依赖、无热路径动态分配、无凭据泄露）与实测输出，PASS 后才可推进下一 Milestone。

---

## 4. 分阶段实施规范

### Milestone L0：工作空间隔离与基线冻结
- **改动文件**：
  - 新建 `/home/trevor/usv_nav2_ws/lidar_project/COLCON_IGNORE`（本地隔离，不入 Git）。
  - 修改 `/home/trevor/usv_nav2_ws/.gitignore`：追加 `lidar_project/` 与 `lidar_project.tar`。
- **验证命令**：
  ```bash
  git status --short
  source /opt/ros/jazzy/setup.bash
  colcon list --packages-ignore usv_sim_bringup
  colcon test --packages-ignore usv_sim_bringup --return-code-on-test-failure
  colcon test-result --verbose
  ```
- **Advisor Gate L0**：`colcon list --packages-ignore usv_sim_bringup` 精确列出 7 个端侧包；`git status` 不出现 `lidar_project/` 或 `lidar_project.tar`；已有测试全绿。

---

### Milestone L1：Unitree L1 SDK 精简引入与零 PCL 驱动实现（`src/usv_perception`）

#### 4.1 第三方 SDK 精简引入
目标目录：`src/usv_perception/third_party/unitree_lidar_sdk/`
- `include/unitree_lidar_sdk.h`（仅 `#include "unitree_lidar_sdk_config.h"` 与标准库，无 PCL/MAVLink 头文件）
- `include/unitree_lidar_sdk_config.h`
- `lib/aarch64/libunitree_lidar_sdk.a`
- `lib/x86_64/libunitree_lidar_sdk.a`
- `NOTICE.md`（注明 Unitree Robotics Co., Ltd. SDK v1.0.16 版权声明与来源）

#### 4.2 核心驱动库 `unitree_lidar_core`
新增文件：
- `src/usv_perception/include/usv_perception/unitree_lidar_driver.hpp`
- `src/usv_perception/src/unitree_lidar_driver.cpp`

接口设计：
1. `struct UnitreeDriverConfig`：
   - `transport`：`std::string{"serial"}`（允许 `"serial"` / `"udp"`）
   - `port`：`std::string{"/dev/ttyUSB0"}`
   - `baudrate`：`int{2000000}`
   - `lidar_ip`：`std::string{"192.168.1.62"}`、`lidar_port`：`int{6101}`
   - `local_ip`：`std::string{"192.168.1.2"}`、`local_port`：`int{6201}`
   - `initialize_working_mode`：`bool{true}`
   - `cloud_scan_num`：`int{18}`
   - `rotate_yaw_bias`：`double{0.0}`
   - `range_scale`：`double{0.001}`、`range_bias`：`double{0.0}`、`range_min`：`double{0.0}`、`range_max`：`double{50.0}`
   - `cloud_frame`：`std::string{"lidar_link"}`、`cloud_topic`：`std::string{"/lidar/points"}`
   - `publish_imu`：`bool{true}`、`imu_frame`：`std::string{"lidar_imu_link"}`、`imu_topic`：`std::string{"/lidar/imu"}`
   - `stamp_source`：`std::string{"sdk"}`（允许 `"sdk"` / `"ros"`）
   - `max_stamp_skew_s`：`double{1.0}`
   - `status_topic`：`std::string{"/usv/lidar_status"}`
2. `void validateUnitreeDriverConfig(const UnitreeDriverConfig & config)`：
   - 校验 `transport` 合法性；串口模式 `port` 非空且 `baudrate > 0`；UDP 模式 IP 非空、端口 `[1, 65535]`。
   - 校验 `cloud_scan_num > 0`、`range_scale > 0`、`std::isfinite`、`0.0 <= range_min < range_max`、`max_stamp_skew_s >= 0.0`。
   - 校验 `cloud_frame`/`cloud_topic`/`status_topic` 非空；`publish_imu` 时 `imu_frame`/`imu_topic` 非空；`stamp_source` 合法。非法时抛 `std::invalid_argument`。
3. `struct StampResolution { bool used_fallback{false}; double skew_s{0.0}; };`
   `builtin_interfaces::msg::Time resolveUnitreeStamp(double sdk_stamp_s, const builtin_interfaces::msg::Time & ros_now, const std::string & stamp_source, double max_skew_s, StampResolution * resolution = nullptr)`：
   - 若 `stamp_source == "ros"`，直接返回 `ros_now`（`used_fallback=false`）。
   - 若 `sdk_stamp_s` 非有限、`< 0` 或 `== 0`，置 `used_fallback=true` 并返回 `ros_now`。
   - 按 `llround(sdk_stamp_s * 1e9)` 安全拆分 `sec` / `nanosec`（保证 `0 <= nanosec < 1000000000`）。
   - 计算 `skew_s = (sdk_sec - now_sec) + (sdk_nsec - now_nsec) * 1e-9`；若 `max_skew_s > 0.0 && std::abs(skew_s) > max_skew_s`，置 `used_fallback=true` 并降级为 `ros_now`。
4. `void packUnitreeCloud(const unitree_lidar_sdk::PointCloudUnitree & in, const std::string & frame_id, const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::PointCloud2 & out)`：
   - 零 PCL 依赖，直接填充 `PointCloud2`：`height = 1`、`width = static_cast<uint32_t>(in.points.size())`、`is_dense = false`、`is_bigendian = false`。
   - 固定 6 个字段（`point_step = 24`，4 字节对齐）：
     `x` (FLOAT32, 0), `y` (FLOAT32, 4), `z` (FLOAT32, 8), `intensity` (FLOAT32, 12), `time` (FLOAT32, 16), `ring` (UINT16, 20)。
   - 仅当字段定义未初始化时构建 `out.fields`；`out.data.resize(width * 24)` 复用已有 `capacity`，控制循环热路径不触发额外堆分配。
5. `bool packUnitreeImu(const unitree_lidar_sdk::IMUUnitree & in, const std::string & frame_id, const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::Imu & out)`：
   - 检查四元数、角速度、线加速度全部有限且四元数模长有效，填充标准 `sensor_msgs::msg::Imu`。
6. `class LidarReaderInterface` + `std::unique_ptr<LidarReaderInterface> makeUnitreeLidarReader()`：
   - 虚接口封装 `initialize` / `initializeUDP` / `closeUDP` / `setLidarWorkingMode` / `runParse` / `getCloud` / `getIMU` / `getDirtyPercentage` / `getTimeDelay` / `getVersionOfFirmware` / `getVersionOfSDK`。
   - 真实实现析构时如启用过 UDP 则调用 `closeUDP()` 并安全释放 reader。

#### 4.3 ROS 2 节点 `unitree_lidar_node`
新增文件：`src/usv_perception/src/unitree_lidar_node.cpp`
- 声明并校验全部 `UnitreeDriverConfig` 参数。
- 根据 `transport` 初始化串口或 UDP；失败时抛出明确异常退出。
- `initialize_working_mode == true` 时依次下发 `STANDBY -> 1s -> NORMAL -> 1s`（以短步 sleep 轮询 `rclcpp::ok()` 支持快速 SIGINT）。
- 发布器 QoS：点云 `rclcpp::QoS(rclcpp::KeepLast(10)).reliable()`、IMU `rclcpp::QoS(rclcpp::KeepLast(200)).reliable()`、状态 `/usv/lidar_status` `rclcpp::QoS(10)`。
- 预分配复用 `PointCloud2` 与 `Imu` 消息对象；主循环持续调用 `runParse()`（满足 SDK `>= 1500 Hz`），每 5 ms 调用 `executor.spin_some()`，每秒发布一次 JSON 状态：
  `{"transport", "port", "cloud_rate_hz", "imu_rate_hz", "last_points", "dirty_percentage", "time_delay_us", "last_stamp_skew_s", "stamp_fallback_count", "firmware_version", "sdk_version"}`。

#### 4.4 CMake 与单测
- 修改 `src/usv_perception/CMakeLists.txt`：
  - 新增 `option(ENABLE_UNITREE_LIDAR "Build Unitree L1 LiDAR driver" ON)`。
  - 按 `${CMAKE_SYSTEM_PROCESSOR}` 匹配 `aarch64` 或 `x86_64` 的 `IMPORTED` 静态库 `unitree_lidar_sdk`。
  - 第三方头目录使用 `SYSTEM PRIVATE`，保持 `-Wall -Wextra -Wpedantic` 零警告。
  - 安装 `unitree_lidar_node` 到 `lib/${PROJECT_NAME}`，新增 GTest `test_unitree_lidar`。
- 新增 `src/usv_perception/test/test_unitree_lidar.cpp`：
  - 覆盖 `validateUnitreeDriverConfig` 全部合法/非法分支。
  - 覆盖 `resolveUnitreeStamp`（进位、NaN/负值/零值、超限偏差回退、`ros` 模式）。
  - 覆盖 `packUnitreeCloud`（空云/非空云、字段偏移与步长、缓冲区复用不扩容、数据逐字段读取比对）与 `packUnitreeImu`。
  - 覆盖 Mock `LidarReaderInterface` 的 `STANDBY -> NORMAL` 状态切换流程。
  - 覆盖**端到端滤波联调**：用 `packUnitreeCloud` 生成带实船外参 `(0, -0.10, 0.76)` 与 `+45°` yaw 的 L1 模拟点云（含水面点、船体自遮挡点、障碍点），按 `water_cloud_filter_node` 同等字节解析变换到 `base_stabilized` 后送入 CPU 与 CUDA `WaterCloudFilterBackend`，验证水面与船体被剔除、障碍点与 `LaserScan` 一致。
- **验证命令**：
  ```bash
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select usv_perception --cmake-args -DUSE_CUDA=AUTO
  colcon test --packages-select usv_perception --return-code-on-test-failure
  colcon test-result --verbose
  file install/usv_perception/lib/usv_perception/unitree_lidar_node
  ldd install/usv_perception/lib/usv_perception/unitree_lidar_node
  ```
- **Advisor Gate L1**：零 PCL 依赖、零编译警告、无热路径动态分配、`test_unitree_lidar` 与 `test_water_cloud_filter` 全通过、`ldd` 无缺失库。

---

### Milestone L2：实船外参标定、仿真隔离与 L1 滤波配置
- **改动文件**：
  1. `src/usv_description/config/lidar_mount.yaml`：
     - `lidar_xyz: "0.0 -0.10 0.76"`（来自 `sensor_mounting_real.yaml` 船底 `[0.0, -0.10, 0.86]` 减去 `draft=0.10 m`）
     - `lidar_rpy: "0.0 0.0 0.7853981634"`（+45° yaw）
     - `lidar_imu_in_lidar_xyz: "-0.007698 -0.014655 0.00667"`
     - `lidar_imu_in_lidar_rpy: "0.0 0.0 0.0"`
  2. `src/usv_description/urdf/usv.urdf.xacro` 与 `src/usv_description/launch/description.launch.py`：
     - 更新默认 `lidar_xyz` / `lidar_rpy` 为实船值，透传 `lidar_imu_in_lidar_xyz` / `lidar_imu_in_lidar_rpy`。
     - 增加 `boat_bottom` 参考关节（`base_link` 下 `xyz="0 0 ${-hull.draft}"`）和 `lidar_imu_link`（`lidar_link` 下 `$(arg lidar_imu_in_lidar_xyz)` / `$(arg lidar_imu_in_lidar_rpy)`）。
  3. `src/usv_sim_bringup/launch/sim_nav2.launch.py`：
     - 调用 `usv_description/description.launch.py` 时显式传入 `'lidar_xyz': '0.15 0.0 0.45'`、`'lidar_rpy': '0.0 0.0 0.0'`，与 `models/usv/model.sdf` 对齐。
  4. 新增 `src/usv_nav2_bringup/config/lidar_unitree_l1.yaml`：
     - `unitree_lidar_node` 参数（串口 `/dev/ttyUSB0`、2000000 baud、`cloud_scan_num: 18`、`cloud_frame: "lidar_link"`、`cloud_topic: "/lidar/points"`、`publish_imu: true`、`imu_frame: "lidar_imu_link"`、`imu_topic: "/lidar/imu"`、`stamp_source: "sdk"`、`max_stamp_skew_s: 1.0`）。
     - `water_cloud_filter_node` 参数（`input_topic: "/lidar/points"`、`min_range: 0.35`、`max_range: 30.0`、`hull_min_x: -0.70`、`hull_max_x: 0.70`、`hull_min_y: -0.45`、`hull_max_y: 0.45`、`z_min: 0.15`、`z_max: 3.0`、`voxel_size: 0.30`、`min_points_per_voxel: 2`、`scan_bins: 360`、`tf_tolerance: 0.15`、`allow_latest_tf: false`）。
- **验证命令**：
  ```bash
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select usv_description usv_nav2_bringup usv_sim_bringup
  source install/local_setup.bash
  xacro src/usv_description/urdf/usv.urdf.xacro > /tmp/usv_real.urdf
  ```
- **Advisor Gate L2**：核对 `boat_bottom -> lidar_link` 等于 `[0.0, -0.10, 0.86]`、yaw `+45°`，仿真外参隔离完整，L1 滤波参数合理且无重复键。

---

### Milestone L3：`real_orin.launch.py` / `sitl_nav2.launch.py` 集成与契约测试
- **改动文件**：
  1. `src/usv_nav2_bringup/launch/real_orin.launch.py`：
     - `enable_lidar` 默认值改为 `'true'`。
     - 新增 launch 参数：`lidar_source`（`unitree_l1`|`external`，默认 `unitree_l1`）、`lidar_transport`（`serial`|`udp`，默认 `serial`）、`lidar_port`（默认 `''`）、`initialize_lidar_working_mode`（`true`|`false`，默认 `true`）、`lidar_params_file`（默认 `config/lidar_unitree_l1.yaml`）、`perception_backend`（`auto`|`cuda`|`cpu`，默认 `auto`）、`lidar_xyz`（默认 `''`）、`lidar_rpy`（默认 `''`）。
     - 将非空 `lidar_xyz`/`lidar_rpy` 透传给 `usv_description/description.launch.py`。
     - 当 `enable_lidar == 'true'` 时：若 `lidar_source == 'unitree_l1'` 启动 `usv_perception/unitree_lidar_node`（加载 `lidar_params_file` 并叠加参数覆盖）；并启动 `usv_perception/water_cloud_filter_node`（加载 `lidar_params_file` 与 `backend`）。
  2. `src/usv_nav2_bringup/launch/sitl_nav2.launch.py`：
     - 显式声明 `enable_lidar`（默认 `'false'`）和 `lidar_source`（默认 `'external'`）并传入 `real_orin.launch.py`。
  3. 新增 `src/usv_nav2_bringup/test/test_lidar_integration.py` 并在 `src/usv_nav2_bringup/CMakeLists.txt` 注册 pytest：
     - 验证 `real_orin.launch.py` 默认开启 `enable_lidar=true`（含 `unitree_lidar_node`、`water_cloud_filter_node`、`collision_monitor`）。
     - 验证 `enable_lidar:=false` 与 `lidar_source:=external` 行为。
     - 验证 `sitl_nav2.launch.py` 默认 `enable_lidar=false`。
     - 验证 `lidar_mount.yaml` 实船外参与 `boat_bottom -> lidar_link` 换算及 `sim_nav2.launch.py` 仿真覆盖。
     - 验证 `lidar_unitree_l1.yaml` 键唯一性及 `/lidar/points`、`lidar_link` 契约一致。
- **验证命令**：
  ```bash
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-ignore usv_sim_bringup
  colcon build
  colcon test --packages-ignore usv_sim_bringup --return-code-on-test-failure
  colcon test-result --verbose
  source install/local_setup.bash
  ros2 launch usv_nav2_bringup real_orin.launch.py --show-args
  ```
- **Advisor Gate L3**：`test_vehicle_params.py` 与 `test_lidar_integration.py` 全通过，端侧与全量构建全绿，无仿真依赖渗漏。

---

### Milestone L4：Orin 运维、udev、文档与实机台架验收
- **改动文件**：
  - 新增 `scripts/deploy/99-usv-lidar.rules`（`/dev/usv-lidar` 串口绑定模板）。
  - 修改 `scripts/orin_preflight.sh`（增加 `/dev/usv-lidar` 存在性与读写检查）。
  - 修改 `docs/orin_deployment.md`（同步 `enable_lidar=true` 默认值、udev 配置、无雷达台架临时覆盖 `enable_lidar:=false` 说明、接雷达台架验证流程）。
- **验证命令**：
  1. 无硬件软件门禁：Release CUDA (`sm_87`) 构建与全量端侧测试 + `bench_mppi_cuda.sh --duration-sec 5 --backend cuda`。
  2. 接上 Unitree L1 台架实测：`ros2 launch usv_nav2_bringup real_orin.launch.py lidar_port:=/dev/ttyUSB0 mppi_backend:=cuda`，检查 `/lidar/points`（~10 Hz、`lidar_link`）、`/perception/obstacles_cloud`、`/perception/scan`、`/usv/lidar_status`、`base_stabilized` TF 与近处障碍碰撞监控响应。
- **Advisor Gate L4**：最终 diff、无凭据/无多余文件检查、台架验证证据完整，准予提交。

---

## 5. Codex CLI 分阶段执行命令模板

> 前提：先确认 `codex login status` 为已登录，或已设置 `OPENAI_API_KEY`。

```bash
# Milestone L1
codex exec -C /home/trevor/usv_nav2_ws -s danger-full-access \
  "阅读 AGENTS.md 与 docs/lidar_migration_plan.md 第 4 节 Milestone L1。严格按计划执行 Milestone L1（仅修改/新增 L1 列出的文件），不要修改 lidar_project，不要执行构建之外的无关变更。完成后运行 Milestone L1 验证命令并汇报结果。"

# Milestone L2
codex exec -C /home/trevor/usv_nav2_ws -s danger-full-access \
  "阅读 AGENTS.md 与 docs/lidar_migration_plan.md 第 4 节 Milestone L2。严格按计划执行 Milestone L2，完成后运行 Milestone L2 验证命令并汇报结果。"

# Milestone L3
codex exec -C /home/trevor/usv_nav2_ws -s danger-full-access \
  "阅读 AGENTS.md 与 docs/lidar_migration_plan.md 第 4 节 Milestone L3。严格按计划执行 Milestone L3，完成后运行 Milestone L3 验证命令并汇报结果。"

# Milestone L4
codex exec -C /home/trevor/usv_nav2_ws -s danger-full-access \
  "阅读 AGENTS.md 与 docs/lidar_migration_plan.md 第 4 节 Milestone L4。严格按计划执行 Milestone L4，完成后运行无硬件门禁验证命令并汇报结果。"
```

---

## 6. Re-plan 触发条件
1. `colcon list --packages-ignore usv_sim_bringup` 仍扫描到 `lidar_project` 下的包或数量不为 7。
2. `codex exec` 因认证或沙箱受限无法执行构建/CUDA 编译。
3. `libunitree_lidar_sdk.a` 在 Ubuntu 24.04 + GCC 13 下出现未定义符号或 C++ ABI 链接错误。
4. 实机台架测得 `sdk_stamp` 与 ROS 时钟偏差持续大于 `tf_tolerance`（`0.15 s`），或 L1 稀疏点云导致 `inf_is_valid: true` 误清除中远距障碍，需评估短时帧累积缓冲（2–3 帧）。
5. 任何修改导致 `test_vehicle_params.py` 失败或引入 PCL / Gazebo / 仿真依赖。
