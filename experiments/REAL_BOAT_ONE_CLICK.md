# 实船测试一键启动

入口：`/home/jetson/lidar_project/start_real_boat.sh`。
默认使用飞控定位、Nav2 和 MPPI。实船入口不加载 Jetson 的 `ekf_real.yaml` 或台架虚拟定位。
完整技术路线和核对方法见 [实船启动说明](../start.md)。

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
启动 MAVROS、雷达、Point-LIO、飞控定位中继、Nav2 和 RViz。
启动器检查飞控局部里程计、姿态、经纬度、GPS1 固定解（`fix_type=6`）和双天线航向，
同时检查点云、Point-LIO 跟踪状态、TF、规划器和控制链路。
全部输入持续正常后显示 `READY`，进程留在后台运行。

默认等待最长 180 秒。缺少数据时终端列出具体项目；超时或关键进程退出会关闭本次
启动的进程。串口被其他程序占用时直接报出 PID，不会擅自关闭其他程序。

启动不会自动解锁或切换飞控模式。确认姿态、位置、障碍物和路径符合现场后，
由操作员通过遥控器或地面站选择 GUIDED 模式并解锁。
默认控制链路为 Nav2 路径 → MPPI → 速度平滑与碰撞监测 → 飞控桥 → `/mavros/setpoint_velocity/cmd_vel`。

## 目标与可选参数

默认使用 RViz 顶部 **2D Goal Pose**：在空闲位置按住鼠标、拖出朝向并松开。
绿色为 `/path/reference`，紫色为 `/mppi/optimal_trajectory`。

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

飞控应已将位置与速度补偿到船中心并校正船头方向。
`--gps-offset X Y Z` 只标记天线 TF，`--heading-offset-deg` 只调整 GPS1 诊断航向。
两项均不改变飞控导航里程计。

## 状态、日志、取消与停止

```bash
./start_real_boat.sh status
./start_real_boat.sh logs
./start_real_boat.sh ros2 topic echo /gps/status --once
./start_real_boat.sh ros2 topic echo /usv/fcu_bridge/status --once
./start_real_boat.sh ros2 topic pub --once /cancel_navigation std_msgs/msg/Empty '{}'
./start_real_boat.sh stop
```

完整日志保存在 `.usv_logs/real_boat/<启动时间>/`；`state.json` 记录当前进程和输入状态。
重复运行启动命令只显示当前状态。需要重新初始化时使用 `restart` 并附带本轮启动参数。
启动检查期间按 Ctrl+C 会取消本次启动；显示 READY 后关闭终端不会停止后台进程。

`stop` 取消路径并结束本次启动的控制、导航、传感器和 MAVROS 进程。
水上结束试验时先通过遥控器切 HOLD/解除解锁，软件停止命令不替代飞控急停。

若需要同时清理手动启动的 ROS 节点、旧台架进程、RViz 和所有终端，使用
`./stop_all.sh`；保留终端则使用 `./stop_all.sh --keep-terminals`。
清理范围、服务恢复与结果检查见 [一键清理说明](STOP_ALL.md)。

`READY` 表示输入和软件链路就绪，不等于标定、制动距离或实船避障已验证。
运行中输入异常会显示 `DEGRADED`；已有安全监控配置的 `failsafe_mode` 为 `report`，
本脚本不改变该策略，也不自动切换模式。首次水上测试仍需现场确认遥控接管和飞控失联保护。
