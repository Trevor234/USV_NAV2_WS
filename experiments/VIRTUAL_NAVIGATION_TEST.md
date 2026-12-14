# 无飞控完整导航测试

从仓库根目录运行：

```bash
./test_navigation.sh
```

需要 ROS 2 Jazzy、Nav2、robot_localization，以及已经编译的
`USV_MCP/usv_mpc_ws/install/nav2_integration` 中的 MPC。
脚本直接加载本仓库的 Python 导航代码，无需重新构建雷达或相机包。
不需要连接飞控、RTK、雷达、相机，也不需要 Gazebo。

## 场景与实际运行的节点

- 虚拟起点：本地坐标 `(0, 0)`，朝向东。
- 虚拟定位基准：纬度 `30°`、经度 `123°`，仅用于测试坐标转换。
- 虚拟目标：本地坐标 `(20, 0)` 米，最终朝向东。
- 虚拟障碍：`x=[9,11]`、`y=[-1,1]` 米的方形障碍。
- 使用仓库中配置的船体轮廓；完整障碍点云由虚拟场景提供。

这里假设障碍几何已知，验证规划与控制；没有模拟真实雷达的识别误差和完整可见性限制。

运行链路：

```text
虚拟 GNSS / 目标经纬度
  → target_waypoints_to_goals
  → geodetic_goal_planner
  → 实际 Nav2 SmacPlannerHybrid
  → path_to_mpc_bridge（路径及配对速度剖面）
  → 实际 C++ 动力学 MPC（acados）
  → /bench/control/rc_override
  → RC 线性混控反算及 Fossen 模型
  → 虚拟船位、速度、IMU、TF
```

`navsat_transform_node` 实际运行，建立 UTM 与本地坐标系的转换。
`geodetic_path_publisher` 同时生成规划路径的经纬度版本。

## 运行选项

```bash
# 查看参数
./test_navigation.sh --help

# 同时打开实时 RViz；默认无图形界面也可运行
./test_navigation.sh --rviz

# 延长总超时，单位为秒
./test_navigation.sh --timeout 240

# 指定一个尚不存在的输出目录
./test_navigation.sh --output /tmp/my_virtual_navigation_test

# 显式对照另一种 MPC 前视点数，仅影响本次测试
./test_navigation.sh --reference-offset 1
```

默认加载 MPC 仓库 YAML 中的参数，不自动整定生产控制器。
`--reference-offset` 会作为测试覆盖项写进报告，可用于与默认参数做对照；
测试参数不修改生产 YAML。

运行期间在另一终端查看 MPC 状态：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=211
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /mpc/status
```

## 如何判断结果

脚本实际检查绕障路径、速度剖面、MPC 同步、成功求解次数、预测轨迹、
非零控制输出、船体碰撞，以及最终到达和停止状态。
目标距离必须不超过 `0.5 m`，船速不超过 `0.2 m/s`，且导航节点报告任务成功。
只有全部检查满足才输出 `PASS`；存在话题或求解器返回成功，不等于整条链路通过。

结果默认保存在 `.usv_logs/virtual_test_日期_时间/`：

- `report.json`：检查结果、失败原因、参数覆盖、计数及最终状态。
- `trajectory.png`：首次参考路径、实际模拟轨迹、障碍和目标。
- `trajectory.csv`：位置、航向、体坐标速度、角速度和左右等效推力。
- `planner.log`、`mpc.log`、`navsat.log`、`lifecycle.log`：子进程日志。
- `nav2.yaml`、`inputs.yaml`：本次测试的参数快照。

退出码：`0` 为通过，`1` 为测试失败，`2` 为启动参数或依赖问题，
`130` 为按 Ctrl+C 中断。结束或中断后自动停止本次启动的进程。

## 测试范围

全部测试使用独立的 `ROS_DOMAIN_ID=211` 和本机发现范围。
脚本不启动 MAVROS、串口驱动或飞控指令服务，控制输出只连接虚拟模型。
正常 ROS 域里的其他进程不受影响；锁文件阻止同一脚本并行运行。

虚拟动力学与 MPC 使用相同的 Fossen 方程和船体参数，因此本测试能检查软件连接、
坐标、路径和控制行为，但不能独立证明真实水动力学、推进器混控、传感器定位或水上性能。
真实点云桌面测试的 `START_OCCUPIED` 结果不被这个虚拟场景覆盖。
