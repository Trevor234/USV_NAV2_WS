# Milestone 4 · Jetson Orin Nano Super 部署与运维

板端操作使用 Orin 本机终端。源码工作树位于 ~/usv_nav2_ws，由 trevor 构建。更换版本前在维护窗口解除飞控武装、隔离推进器，并停止现有 usv-nav2 服务。保留每次 preflight、发布日志、压测 JSON 和 M5 检查记录。

## 1. 安装 JetPack 和 ROS 依赖

首次安装按 NVIDIA Orin Nano 指南检查 QSPI/UEFI，使用 JetPack 7.2.1 ISO 安装并确认 Super 配置，再在 Jetson Linux r39.2 的官方软件源内升级至 7.2.2。7.2.2 对应 Jetson Linux 39.2.2、Ubuntu 24.04 和 CUDA 13.2.2。以下两组命令跨一次重启。 [Orin Nano 安装指南](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/quick_start.html) · [JetPack 7.2.2 发布页](https://developer.nvidia.com/embedded/jetpack/downloads) · [NVIDIA APT 索引](https://repo.download.nvidia.com/jetson/)

~~~bash
sudo apt update
sudo apt dist-upgrade
sudo reboot
~~~

~~~bash
sudo apt install nvidia-jetpack=7.2.2-b56
dpkg-query -W nvidia-l4t-core nvidia-jetpack
uname -m
/usr/local/cuda/bin/nvcc --version
/usr/local/cuda/bin/nvcc --list-gpu-code | grep -x sm_87
~~~

未配置 ROS 源时执行这一段。已配置的板机从下一段开始。 [ROS 2 Jazzy 安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [ROS 官方仓库密钥包](https://github.com/ros-infrastructure/ros-apt-source/releases)

~~~bash
(
  set -eo pipefail
  sudo apt update
  sudo apt install curl software-properties-common
  sudo add-apt-repository universe
  ros_apt_version=$(curl -fsSL -o /dev/null -w '%{url_effective}' \
    https://github.com/ros-infrastructure/ros-apt-source/releases/latest)
  ros_apt_version=${ros_apt_version##*/}
  ros_apt_deb=$(mktemp --suffix=.deb)
  trap 'rm -f -- "$ros_apt_deb"' EXIT
  curl -fsSL -o "$ros_apt_deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_version}/ros2-apt-source_${ros_apt_version}.noble_all.deb"
  sudo dpkg -i "$ros_apt_deb"
)
~~~

只安装十一个端侧包所需的 Nav2 组件及其依赖，从 APT 索引选择精确的 1.3.14 Debian 版本。找不到任一版本时，切到保留该版本的可信 ROS APT 镜像或快照后重试。APT 模拟安装会阻断 Gazebo、VRX 和 nav2_bringup。上游 nav2_bringup 会传递引入 Gazebo。 [ROS Jazzy 1.3.14 同步记录](https://discourse.openrobotics.org/t/new-packages-for-jazzy-jalisco-2026-11-16/59841) · [Nav2 1.3.14 上游依赖](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_bringup/package.xml)

~~~bash
(
  set -eo pipefail
  sudo apt update
  nav2=(behavior-tree behaviors bt-navigator collision-monitor common constrained-smoother
        controller core costmap-2d lifecycle-manager mppi-controller msgs planner
        regulated-pure-pursuit-controller smac-planner smoother util velocity-smoother
        voxel-grid waypoint-follower)
  packages=(build-essential cmake git file binutils python3-colcon-common-extensions
            python3-numpy python3-yaml nlohmann-json3-dev libboost-dev geographiclib-tools
            ros-jazzy-ros-base ros-jazzy-ament-cmake-gtest ros-jazzy-ament-cmake-pytest
            ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-mavros-msgs ros-jazzy-robot-state-publisher ros-jazzy-xacro)
  for component in "${nav2[@]}"; do
    package=ros-jazzy-nav2-"$component"
    version=$(apt-cache madison "$package" | awk '$3 ~ /^1\.3\.14-/ && !found++ {print $3}')
    [[ -n $version ]] || { printf '缺少仓库版本 %s 1.3.14\n' "$package" >&2; exit 1; }
    packages+=("$package=$version")
  done
  apt_plan=$(LC_ALL=C apt-get -s install --no-install-recommends "${packages[@]}")
  printf '%s\n' "$apt_plan"
  if grep -Eq '^Inst (ros-jazzy-nav2-bringup([: ]|$)|(lib)?(gz-|gazebo|ignition-)|ros-jazzy-(gz-|ros-gz|gazebo|vrx))' <<< "$apt_plan"; then
    printf 'APT 计划引入仿真包，停止安装。\n' >&2
    exit 1
  fi
  sudo apt-get install --no-install-recommends "${packages[@]}"
)
~~~

MAVROS 需要 GeographicLib EGM96-5。安装后验证数据文件存在。M3 SITL 和 M4 本地测试使用 MAVROS 2.14.0。上面的命令从 Jazzy 源安装 MAVROS，若版本变化，在 M5 台架复核 UAS 节点参数、拒载插件和飞控通信。更新系统依赖后重新构建候选发布并记录 APT 版本。 [MAVROS 安装说明](https://github.com/mavlink/mavros/blob/ros2/docs/installation.md)

~~~bash
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
test -r /usr/share/GeographicLib/geoids/egm96-5.pgm ||
  test -r /usr/local/share/GeographicLib/geoids/egm96-5.pgm
cd ~/usv_nav2_ws
mkdir -p log/m4
scripts/orin_preflight.sh | tee log/m4/preflight.txt
~~~

## 2. 原生构建与发布

在 Orin 源码工作树构建和调试时使用以下命令。make 并行度设为 2，减少 8 GiB 机型编译时的内存压力。核对实际列出的十一个包，确认本机 CUDA 运行正常。

~~~bash
cd ~/usv_nav2_ws
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon list --packages-ignore usv_sim_bringup
colcon build --executor sequential --packages-ignore usv_sim_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 \
  -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc -DPython3_EXECUTABLE=/usr/bin/python3
colcon test --packages-ignore usv_sim_bringup --return-code-on-test-failure
colcon test-result --verbose
source install/local_setup.bash
mppi="$(ros2 pkg prefix usv_mppi_cuda)/lib/usv_mppi_cuda/bench_mppi_cuda"
water="$(ros2 pkg prefix usv_perception)/lib/usv_perception/bench_water_filter"
file "$mppi" "$water"
ldd "$mppi"
ldd "$water"
~~~

ELF 应显示 ARM aarch64，ldd 每项应能解析。正式发布时，脚本从 Git 工作树复制索引中已跟踪的端侧 src 文件及压测脚本，因此已跟踪文件的本地修改会进入候选版本。新源码须已列入索引。发布脚本在 /home/trevor/usv_nav2_releases/<release_id> 原生构建、运行单测、验证安装树内全部 ELF，并做短 CUDA 探测。全部通过后原子替换 /home/trevor/usv_nav2_current，保留历史目录和 deploy.log。首次部署没有前序版本可回滚。

~~~bash
cd ~/usv_nav2_ws
scripts/deploy/deploy_orin.sh
scripts/deploy/rollback_orin.sh --list
readlink -f /home/trevor/usv_nav2_current
~~~

## 3. 30 分钟热稳态验收

在候选发布目录运行。记录 nvpmodel、风扇、机箱散热、环境温度和桌面负载。脚本持续交替运行两个 MPPI 模型与点云滤波，测量期从批量初扫和点云对照完成后开始。达到时长后在分段边界结束，极短测试会执行完三个负载的第一轮。

~~~bash
cd /home/trevor/usv_nav2_current
scripts/bench_mppi_cuda.sh --duration-sec 1800 --backend cuda \
  --report-out docs/m4_orin_benchmark.md
~~~

| 门禁 | 通过条件 |
| --- | --- |
| MPPI | 两种模型初扫及稳态每段的 K=4096、T=40 均 p95 < 8.0 ms、p99 < 15.0 ms |
| 点云 | 100000 点 CUDA 滤波的初测和每个稳态段 p95 < 2.0 ms，另保留 CPU 对照 |
| 热节流 | CUDA 稳态至少 1800 秒。SoC 温度低于 99 °C 与对应 sysfs passive/hot trip 中较低的温度。首末各 20% 时窗中，有载 GPU 频率中位数降幅 ≤ 10%，各模型分段 p95、p99 中位数涨幅 ≤ 20% |
| 内存 | 整机 MemUsed 采样峰值 < 3.5 GiB。报告同时列出总量、基线、峰值增量和压测子进程峰值 RSS |

有载频率按 tegrastats 的 GR3D 利用率 ≥ 50% 选样。首末窗口各需至少 3 条有载频率样本，每项延迟指标和 CPU、GPU、SoC 温度也各需至少 3 条。tegrastats 每秒记录原始 CPU/GPU、EMC/GPU 频率、温度及 RAM。系统同步记录 /proc/meminfo 与 thermal sysfs。缺少 tegrastats 时仍生成报告，热门禁缺频率证据时为 INCONCLUSIVE。MemUsed 采用 MemTotal 减 MemAvailable，包含桌面和其他进程。共享 GPU 内存可能未计入进程 RSS。 [NVIDIA Orin 热规范](https://docs.nvidia.com/jetson/archives/r39.2.2/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html#thermal-specifications) · [Tegrastats 字段说明](https://docs.nvidia.com/jetson/archives/r39.2.2/DeveloperGuide/AT/JetsonLinuxDevelopmentTools/TegrastatsUtility.html)

JetPack 7.2.2 上以非 root 用户运行 `tegrastats` 时，若 `GR3D_FREQ` 省略 `@MHz`，脚本会自动从 `/sys/class/devfreq/*gpu*/cur_freq` 同步采集 GPU 频率（MHz）。

默认 JSON 目录为 log/m4_bench/<UTC 时间戳>，可用 --json-dir 指向一个空目录。--skip-sweep 适合调试，初扫缺失会影响门禁。CUDA 模式退出码 0 表示四项门禁通过，2 表示失败或证据不足，1 表示测量错误。CPU 冒烟成功生成报告即返回 0，仍会列出实际延迟与内存门禁。工作树内采用以下本地验证方式。

~~~bash
bash scripts/bench_mppi_cuda.sh --duration-sec 5 --backend cpu --report-out log/m4_smoke/report.md
~~~

## 4. 安装串口规则、启动和回滚

使用默认 UART 时校对 ttyTHS1。使用 USB 转串口时，先通过 udevadm 获取实际 VID/PID 和唯一序列号，编辑规则模板只启用匹配这块 FCU 的一行。重登后确认 dialout 组已生效，并重插设备或重新触发所选 tty。串口速率使用 MAVROS 配置的 /dev/usv-fcu:921600，须与飞控端一致。

~~~bash
cd ~/usv_nav2_ws
udevadm info --attribute-walk --name=/dev/ttyTHS1
sudo usermod -aG dialout trevor
sudo install -m 0644 scripts/deploy/99-usv-fcu.rules /etc/udev/rules.d/99-usv-fcu.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=tty --sysname-match=ttyTHS1
udevadm settle
stat -Lc '%A %G %n' /dev/usv-fcu
id -nG
~~~

FCU 使用 USB 时，把上述查询和触发命令里的 `ttyTHS1` 改为实际设备名。连接 Unitree L1 后，按下列命令查找雷达 USB 转串口适配器的属性。`/dev/ttyUSB0` 是示例查询路径，按实际枚举结果替换。安装模板后在板端编辑规则，用同一 USB 父设备的 `idVendor`、`idProduct` 和 `serial` 替换占位值，只取消匹配雷达适配器的一行的注释。FCU 也使用 USB 时，核对两份规则分别匹配各自的适配器，防止串口重新编号后互换。

~~~bash
udevadm info --attribute-walk --name=/dev/ttyUSB0
sudo install -m 0644 scripts/deploy/99-usv-lidar.rules /etc/udev/rules.d/99-usv-lidar.rules
sudoedit /etc/udev/rules.d/99-usv-lidar.rules
sudo udevadm control --reload-rules
# 重插雷达 USB 转串口适配器后继续
udevadm settle
ls -l /dev/usv-lidar /dev/usv-fcu
stat -Lc '%a %G %n' /dev/usv-lidar
test -r /dev/usv-lidar && test -w /dev/usv-lidar
~~~

确认 `/dev/usv-lidar` 指向雷达对应的 tty，目标设备权限为 `660 dialout`，当前部署用户可读写，且 `/dev/usv-fcu` 指向飞控对应的 tty。

通过 M4 压测后安装服务。可选的 `/etc/default/usv-nav2` 适合配置 `ROS_DOMAIN_ID` 等环境变量。私密配置由部署环境提供。

~~~bash
sudo install -m 0644 scripts/deploy/usv-nav2.service /etc/systemd/system/usv-nav2.service
sudo systemctl daemon-reload
~~~

使用 `/dev/usv-lidar` 时，执行 `sudo systemctl edit usv-nav2.service`，添加以下 override。先用空的 `ExecStart=` 清除原命令，再保留原启动参数并追加 `lidar_port:=/dev/usv-lidar`。使用已确认归属雷达的默认串口 `/dev/ttyUSB0` 时，可沿用服务的原始启动命令。

~~~ini
[Service]
ExecStart=
ExecStart=/bin/bash -ec 'cd -P .; source /opt/ros/jazzy/setup.bash; source ./install/local_setup.bash; exec ros2 launch usv_nav2_bringup real_orin.launch.py mppi_backend:=cuda lidar_port:=/dev/usv-lidar'
~~~

启动服务进行 M5 台架检查，已运行的服务用 `restart` 应用覆盖。台架验证完成后再启用开机启动。

~~~bash
sudo systemctl start usv-nav2.service
systemctl status usv-nav2.service
journalctl -u usv-nav2.service -b -n 100 --no-pager
# 台架验证完成后
sudo systemctl enable usv-nav2.service
~~~

后续发布和回滚前先停服务。回滚命令默认选择当前发布时记录的上一已核验版本，也支持通过参数选择 --list 中的指定 ID。服务重新启动时才读取新软链目标。系统包、udev 规则和外置环境文件需要独立管理。

~~~bash
cd ~/usv_nav2_ws
sudo systemctl stop usv-nav2.service
scripts/deploy/rollback_orin.sh --list
scripts/deploy/rollback_orin.sh
readlink -f /home/trevor/usv_nav2_current
sudo systemctl start usv-nav2.service
journalctl -u usv-nav2.service -b -n 100 --no-pager
~~~

## 5. M5 台架与首航检查

完整的可勾选 M5 台架测试 SOP（含 5G WebSocket 鉴权、全模式与三层限速验证矩阵、安全故障注入与签核表）见 [m5_bench_test_guide.md](m5_bench_test_guide.md)。以下为核心检查摘要：

- [ ] 台架先保持飞控未武装、断开推进器供电或拆桨，安排操作员持有遥控接管与物理急停。确认 MAVROS /mavros UAS 的 plugin_denylist 为 ["sys_time"]，启动无 SYSTEM_TIME 崩溃。
- [ ] 确认模式契约为 mavros_guided_vel 配 GUIDED，或 mavros_rc_thrust 配 MANUAL。核对 auto_arm=false、auto_mode_switch=false、failsafe_mode=report。台架断开 FCU、切换至不允许的模式或停止指令，观察桥接报告并验证无控制下发。
- [ ] 检查 MAVLink 对应实例的 SRx_POSITION ≥ 10、SRx_EXTRA1 ≥ 20、SRx_EXTRA2 ≥ 10 Hz。新固件参数名为 MAVn_POSITION、MAVn_EXTRA1、MAVn_EXTRA2。实例按启用 MAVLink 的端口顺序编号，依据飞控实际流速复核这些设置。EXTRA2 对应 VFR_HUD。 [ArduPilot 端口与速率](https://ardupilot.org/rover/docs/common-telemetry-port-setup.html) · [参数改名映射](https://docs.ardupilot.org/rover/docs/common-param-name-changes.html) · [MAVLink 流定义](https://ardupilot.org/rover/docs/common-mavlink-configuration.html)
- [ ] 核对心跳、里程计、电池和 GNSS/IMU 更新，检查 map → odom → base_link、艇体速度轴向以及传感器外参。有效速度链为 TwistStamped，frame_id=base_link，时间戳新鲜，艇体纵向速度取 linear.x。
- [ ] 在正常载荷、静水配平时量取船体中心处的吃水。实船避障单独读取 `usv_vehicle_params.yaml` 的 `waterline`。当前 `height_above_bottom_m=0.10` 为标称值，`calibrated=false` 表示待实测。更新实测值与确认状态后重新构建，复核启动日志中的水线和调平系高度范围。初始保留静水面以上 0.05 至 4.00 m 的回波。用已知高度的低矮目标核对点云、扫描和全局、局部代价地图，并检查水花误报。
- [ ] `real_orin.launch.py` 默认 `enable_lidar=true`、`lidar_source=unitree_l1`，`usv-nav2.service` 沿用这两个默认值。无雷达台架测试可在手动启动命令或 systemd override 的 `ExecStart` 中追加 `enable_lidar:=false`，恢复接雷达的台架配置时移除此参数。
- [ ] 接上 Unitree L1 后，确认 `/lidar/points` 和 `/lidar/points_masked` 帧率一致、帧为 `lidar_link`，`/usv/lidar_status` 报告实际串口并持续收到点云。确认 `base_link` → `lidar_link` 与实测外参及生效的 `lidar_mount.yaml` 或启动覆盖值相符。检查点云时间戳对应的 `base_stabilized` → `lidar_link` 变换和避障滤波输出，两路避障输出的帧均为 `base_stabilized`。在保持飞控未武装、推进器隔离的台架上，核对 `lidar_hull_mask.yaml` 屏蔽自船回波，并确认舷外近处障碍仍可触发碰撞监控减速或停止。
- [ ] 首航前确认载荷、供电、散热、定位质量、地理围栏、回收条件和遥控接管。先在安全水域以低速验证前进、转向和停止响应，再逐步执行单段航点任务。出现通信、定位、温度或围栏异常时由操作员接管并记录事件。

台架可在加载当前发布环境后执行以下只读取数命令。使用与服务一致的 ROS_DOMAIN_ID。

~~~bash
cd /home/trevor/usv_nav2_current
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 param get /mavros plugin_denylist
ros2 topic echo --once /mavros/state
ros2 topic echo --once /usv/fcu_bridge/status
ros2 topic hz /mavros/local_position/odom
ros2 topic hz /mavros/imu/data
ros2 run tf2_ros tf2_echo map base_link
ros2 topic info -v /cmd_vel
~~~

接上 Unitree L1 后可按第 4 节启动服务。若改用手动启动，先停止服务，在已加载当前发布环境的终端运行以下命令。使用默认串口时将 `lidar_port` 改为 `/dev/ttyUSB0`。

~~~bash
ros2 launch usv_nav2_bringup real_orin.launch.py lidar_port:=/dev/usv-lidar mppi_backend:=cuda
~~~

在另一个加载了相同发布环境和 `ROS_DOMAIN_ID` 的终端执行以下只读取数命令。持续输出的命令可分别运行，取得样本后用 `Ctrl-C` 停止。

~~~bash
ros2 topic hz /lidar/points
ros2 topic hz /lidar/points_masked
ros2 topic echo /lidar/points --once --field header --qos-profile sensor_data
ros2 topic hz /perception/obstacles_cloud
ros2 topic echo /perception/obstacles_cloud --once --field header --qos-profile sensor_data
ros2 topic hz /perception/scan
ros2 topic echo /perception/scan --once --field header --qos-profile sensor_data
ros2 topic echo /usv/lidar_status --once
ros2 run tf2_ros tf2_echo base_stabilized lidar_link
ros2 run tf2_ros tf2_echo boat_bottom lidar_link
~~~

持续收到与输入点云时间戳一致的滤波输出，可确认滤波节点能按点云时间取到变换。验证碰撞监控时，在台架已提供测试速度指令的情况下，用两个终端分别读取以下话题，对照障碍进入减速区和停止区前后的输入与输出速度。

~~~bash
ros2 topic echo /cmd_vel_smoothed
ros2 topic echo /cmd_vel
~~~

## 6. rosbag2 全栈录制与回放

`real_orin`、`real_usv`、`sitl_nav2` 和 `sim_nav2` 默认关闭录制。启动时传 `enable_rosbag:=true` 开启，也可在同一 ROS 域独立运行录制器。实船一键启动示例启用 LiDAR 和默认的 `full` 档录制。

~~~bash
ros2 launch usv_nav2_bringup real_usv.launch.py enable_lidar:=true enable_rosbag:=true
ros2 launch usv_nav2_bringup real_orin.launch.py mppi_backend:=cuda enable_rosbag:=true rosbag_profile:=light
ros2 launch usv_nav2_bringup rosbag_record.launch.py rosbag_profile:=full
~~~

| 档位 | 录制范围 |
| --- | --- |
| `full` | 飞控、定位与 TF、原始雷达、感知、控制、Nav2 规划与代价地图、任务遥测、诊断与仿真 |
| `light` | 在 `full` 的基础上排除 `/lidar/points`、全局与局部代价地图的 `costmap` 和 `costmap_updates`，保留滤波点云、扫描、雷达 IMU 和状态 |
| `all` | 所有已发现且有发布者的非隐藏话题 |

三个档位都排除 `/parameter_events` 和 `/events/write_split`。默认以 MCAP `zstd_fast` 写入 `~/usv_nav2_bags/<前缀>_<日期时间>`，每段达到 1024 MiB 或 300 秒时切分。可用 `rosbag_dir` 指定独立目录，用 `rosbag_name` 指定会话名。同名会话自动追加数字后缀。启动时可用空间低于 2 GiB 或目录创建失败，launch 日志会告警并跳过录制，导航继续启动。

通过 `sudo systemctl edit usv-nav2.service` 添加下列覆盖，再在台架上重启服务。若已有 `lidar_port` 等启动参数，将其保留在同一条 `ExecStart` 中。录制目录默认位于服务用户的家目录，切换发布版本时仍可读取。

~~~ini
[Service]
ExecStart=
ExecStart=/bin/bash -ec 'cd -P .; source /opt/ros/jazzy/setup.bash; source ./install/local_setup.bash; exec ros2 launch usv_nav2_bringup real_orin.launch.py mppi_backend:=cuda enable_rosbag:=true rosbag_profile:=light'
~~~

在已加载 Jazzy 环境并使用与录制器相同 `ROS_DOMAIN_ID` 的终端中调用以下服务。

~~~bash
ros2 service call /usv_bag_recorder/pause rosbag2_interfaces/srv/Pause '{}'
ros2 service call /usv_bag_recorder/resume rosbag2_interfaces/srv/Resume '{}'
ros2 service call /usv_bag_recorder/split_bagfile rosbag2_interfaces/srv/SplitBagfile '{}'
~~~

正常停止 launch 或 systemd 服务后再读取完整会话。录制内容包含飞控与控制话题，回放应在与实船控制栈隔离的 ROS 域中进行。将示例目录替换为启动日志中的会话路径。

~~~bash
bag=~/usv_nav2_bags/real_orin_20261210_120000
ros2 bag info "$bag"
ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 bag play "$bag" --clock
~~~

## 7. 飞控 RTK 差分（NTRIP）接入

RTK 接收机接入飞控（ArduRover 4.7.3）时，Orin 端由 `usv_fcu_bridge/ntrip_rtcm_node` 连接 NTRIP Caster（支持 NTRIP 1.0/2.0 与 HTTP chunked），校验 RTCM3 CRC-24Q 后按 MAVLink 720 字节上限切片发布到 `/mavros/gps_rtk/send_rtcm`，同时从 `/mavros/gpsstatus/gps1/raw`（兜底 `/mavros/global_position/global`）周期生成 `$GPGGA` 回传 VRS 基站。

1. **凭据隔离配置**（二选一，严禁写入 Git 仓库）：
   - **方式 A（推荐，写入板端 `/etc/default/usv-nav2`，权限 `640`）**：
     ~~~bash
     USV_NTRIP_HOST=<caster_host>
     USV_NTRIP_PORT=<caster_port>
     USV_NTRIP_MOUNTPOINT=<mountpoint>
     USV_NTRIP_USERNAME=<username>
     USV_NTRIP_PASSWORD=<password>
     ~~~
   - **方式 B（板端外部 YAML 文件）**：复制 [ntrip_params.yaml.example](../src/usv_nav2_bringup/config/ntrip_params.yaml.example) 到 `/etc/usv_nav2/ntrip_params.yaml`（权限 `640`），填写站点信息（账号密码仍推荐留空由环境变量注入）。

2. **飞控侧参数确认**（ArduRover）：
   - `GPS1_TYPE` 按实际 RTK 模块设置（例如 u-blox 设为 `2`、NMEA/UM982 按接线协议设置），确保飞控串口可接收 RTCM 注入；
   - `GPS_INJECT_TO = 127`（默认广播给所有支持 RTK 的 GPS，或指定为 `0` 注入 GPS1）；
   - `SRx_EXT_STAT` / `MAVn_EXT_STAT` ≥ 2 Hz，确保 `/mavros/gpsstatus/gps1/raw` 正常上报定位用于生成 `$GPGGA`。

3. **启动与验收**：
   ~~~bash
   # 方式 A：使用 /etc/default/usv-nav2 或当前 shell 环境变量
   ros2 launch usv_nav2_bringup real_usv.launch.py enable_ntrip:=true

   # 方式 B：指定外部 YAML 文件（可选 ntrip_version:=1 或 2）
   ros2 launch usv_nav2_bringup real_usv.launch.py enable_ntrip:=true ntrip_params_file:=/etc/usv_nav2/ntrip_params.yaml

   # 验收：确认连接状态、RTCM 帧计数、飞控 RTK 收敛（fix_type: 5=Float, 6=Fixed）
   ros2 topic echo --once /usv/ntrip_status
   ros2 topic hz /mavros/gps_rtk/send_rtcm
   ros2 topic echo --once /mavros/gpsstatus/gps1/raw --qos-profile sensor_data
   ~~~
