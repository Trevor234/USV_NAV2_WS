# 实船测试一键启动

入口：`/home/jetson/lidar_project/start_real_boat.sh`。
使用现有实船参数文件 `nav2_params_real.yaml`、`cloud_filter_params_real.yaml`、
`ekf_real.yaml` 和 MPC 方案 B 参数。台架的 5 cm 切片、1 m 膨胀和虚拟定位不会加载。

## 接线与首次准备

- 飞控接 Jetson UART1 `/dev/ttyTHS1`，波特率 `921600`。
- Unitree L1 接 USB 串口，稳定设备名 `/dev/unilidar-l1`；先供电并保持雷达旋转。
- 双天线 RTK 接飞控；飞控经 MAVLink 输出 `GPS_RAW_INT` 定位及有效 `yaw`。
  当前 MAVROS 适配器读取 GPS1。若 RTK 直接接 Jetson，或航向仅由 `GPS2_RAW`
  输出，本入口需先调整相应驱动/数据源，不能直接认为接线后即可使用。
- 差分数据由已有基站或地面站提供；需 Jetson 的 NTRIP 客户端时加 `--ntrip`，
  使用已有账号配置，不在命令行写密码。

首次或修改代码后构建：

```bash
cd /home/jetson/lidar_project
./build_real_boat.sh
./start_real_boat.sh check
```

`check` 只检查安装包、串口存在性、权限和占用，不打开串口。
`./start_real_boat.sh --dry-run` 打印将运行的命令，不连接硬件。

## 一键启动

先保持飞控未解锁、雷达固定，执行：

```bash
cd /home/jetson/lidar_project
./start_real_boat.sh
```

脚本自动加载 ROS 2 和实船工作空间，固定使用 **ROS_DOMAIN_ID=0**，不继承台架域。
依次启动 MAVROS、雷达、Point-LIO、RTK 适配、融合定位、Nav2 和 RViz。
收到新鲜的 RTK 固定解（`fix_type=6`）、双天线航向、点云、IMU、GPS 里程计，
且 TF 和规划器就绪、雷达初始化至少 20 秒后，才启动 MPC 与已有安全监控节点。
全部输入持续正常后显示 `READY`，进程留在后台运行。

默认等待最长 180 秒。缺少数据时终端列出具体项目；超时或关键进程退出会关闭本次
启动的进程。串口被其他程序占用时直接报出 PID，不会擅自关闭其他程序。

启动不会自动解锁或切换飞控模式。确认姿态、位置、障碍物和路径符合现场后，
由操作员通过遥控器/地面站选择 MPC 所需的 GUIDED 模式并解锁。
实际控制链路为 Nav2 路径 → MPC → `/mavros/rc/override` → 飞控。

## 目标与可选参数

默认使用 RViz 顶部 **2D Goal Pose**：在空闲位置按住鼠标、拖出朝向并松开。
绿色为 `/path/reference`，蓝色为 `/mpc/predicted_trajectory`。
尚未选择目标或飞控未解锁时，MPC 显示等待属于正常现象。

读取地面站已写入飞控的任务航点：

```bash
./start_real_boat.sh start --goal-source mission
```

该选项只读取飞控任务作为 Nav2 的输入，不把避障路径重新上传到飞控任务表。
选用任务航点后，避免同时在 RViz 提交另一条目标。

其他例子：

```bash
./start_real_boat.sh start --headless
./start_real_boat.sh start --ntrip --startup-timeout 300
./start_real_boat.sh start --lidar-port /dev/serial/by-id/实际雷达设备名
./start_real_boat.sh start --fcu-port /dev/ttyTHS1 --baud 921600
```

RTK 天线偏移默认沿用现有 `[0, 0, 0]` 配置，**这不是已完成的外参标定**。
请按天线相对 `base_link`（L1 IMU 原点）的实测位置传入 `--gps-offset X Y Z`，
单位米，X 前、Y 左、Z 上；双天线安装方向修正用 `--heading-offset-deg`。
这些启动覆盖值不回写实船 YAML。每次重新启动需传入相同的实测值。

## 状态、日志、取消与停止

```bash
./start_real_boat.sh status
./start_real_boat.sh logs
./start_real_boat.sh ros2 topic echo /gps/status --once
./start_real_boat.sh ros2 topic echo /mpc/status --once
./start_real_boat.sh ros2 topic pub --once /cancel_navigation std_msgs/msg/Empty '{}'
./start_real_boat.sh stop
```

完整日志保存在 `.usv_logs/real_boat/<启动时间>/`；`state.json` 记录当前进程和输入状态。
重复运行启动命令只显示当前状态。需要重新初始化时使用 `restart` 并附带本轮启动参数。
启动检查期间按 Ctrl+C 会取消本次启动；显示 READY 后关闭终端不会停止后台进程。

`stop` 取消路径，先结束 MPC，再结束传感器和 MAVROS；MPC 退出会释放 RC 覆盖。
水上结束试验时先通过遥控器切 HOLD/解除解锁，软件停止命令不替代飞控急停。

若需要同时清理手动启动的 ROS 节点、旧台架进程、RViz 和所有终端，使用
`./stop_all.sh`；保留终端则使用 `./stop_all.sh --keep-terminals`。
清理范围、服务恢复与结果检查见 [一键清理说明](STOP_ALL.md)。

`READY` 表示输入和软件链路就绪，不等于标定、制动距离或实船避障已验证。
运行中输入异常会显示 `DEGRADED`；已有安全监控配置的 `failsafe_mode` 为 `report`，
本脚本不改变该策略，也不自动切换模式。首次水上测试仍需现场确认遥控接管和飞控失联保护。
