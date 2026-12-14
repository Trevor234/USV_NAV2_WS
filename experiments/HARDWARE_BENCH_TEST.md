# 真实飞控与雷达台架导航测试教程

适用目录：`/home/jetson/lidar_project`。飞控通过 UART1 接入，波特率为 **921600**；
Unitree L1 通过 USB 串口接入。推进器保持断电或断开，RTK 可以不连接。

## 1. 测试内容与边界

| 数据或组件 | 本次来源 |
|---|---|
| 飞控心跳、模式、IMU、RC 等遥测 | 真实飞控，经 MAVROS 接收 |
| 原始点云、雷达 IMU | 真实 L1 雷达 |
| 本地位姿与速度 | Point-LIO 与融合定位 |
| GNSS 位置、绝对航向 | 根据 Point-LIO 生成的虚拟数据 |
| 导航目标 | 手动设置的虚拟目标点 |
| MPC 就绪状态 | `/bench/fcu_state` 发布的模拟已解锁、GUIDED 状态 |
| MPC 控制输出 | `/bench/control/rc_override`，仅作为台架计算结果 |

实际运行的导航链路为：

```text
真实雷达 → Point-LIO → 融合里程计 /odometry/filtered
                     ↓
             虚拟 GNSS、航向、目标
                     ↓
目标坐标转换 → Nav2 规划 → 路径与速度剖面 → MPC → 测试控制话题
```

真实飞控状态查看 `/mavros/state`，台架 MPC 使用 `/bench/fcu_state`。
因此，MPC 显示 `ACTIVE` 不代表真实飞控已解锁或正在执行控制。
虚拟 GNSS 不是独立测量，不能用于验证定位精度；这套模式用于台架计算与接口验证。

## 2. 准备与终端环境

需要打开 **3 个终端**。每个终端先执行：

```bash
cd /home/jetson/lidar_project
source ./bench_env.sh
```

确认环境：

```bash
echo "$ROS_DOMAIN_ID"
```

应输出 `194`。所有硬件台架检查命令都使用这个 ROS 域。
脚本依赖现有 `install/bench_navigation` 和 MPC 的 `install/nav2_integration` 构建结果。

台架使用独立参数：`src/usv_navigation/config/nav2_params_bench.yaml` 和
`src/usv_navigation/config/cloud_filter_params_bench.yaml`。
调整实验高度、屏蔽范围和地图参数时只修改这两个文件；不要修改 `*_real.yaml`。
实船启动入口默认仍读取原来的实船配置。实验配置改动需重启台架链路才会加载。

下文的 ROS 命令使用 `./bench_ros2.sh`，它会自动加载台架环境。
例如 `./bench_ros2.sh topic echo /bench/input_status --once`，无需依赖当前终端的域设置。
如果直接使用 `ros2 ...`，则必须先在该终端执行 `source ./bench_env.sh`。

注意：`bench_navigation.sh` 内部加载的环境不会传回调用它的终端。
即使刚运行过启动脚本，各终端里的 ROS 命令仍需先 `source ./bench_env.sh`。
没有加载时通常会使用默认域 0，导致 RViz 报 frame 不存在，或看不到飞控话题。

开始前固定雷达，保持其供电、旋转与连接稳定。初始化和静止检查期间不要移动雷达。

## 3. 终端 1：启动 MAVROS，连接飞控

```bash
cd /home/jetson/lidar_project
source ./bench_env.sh
./bench_ros2.sh launch usv_bringup mavros.launch.py \
  fcu_url:=/dev/ttyTHS1:921600 \
  gcs_url:="''"
```

保留命令中的引号。`gcs_url` 设为空用于关闭本次地面站转发。
此终端保持运行，正常应出现 `Got HEARTBEAT, connected`。

如果串口已被占用，先确认占用者，避免启动第二个 MAVROS：

```bash
fuser -v /dev/ttyTHS1
```

## 4. 终端 2：启动真实雷达与导航链路

先检查设备：

```bash
ls -l /dev/unilidar-l1
```

当前别名应指向雷达串口，例如 `/dev/ttyUSB0`。随后启动：

```bash
cd /home/jetson/lidar_project
source ./bench_env.sh
./bench_navigation.sh start
./bench_navigation.sh status
```

该脚本在后台启动雷达、Point-LIO、融合定位、Nav2、路径桥、虚拟输入和 MPC。
默认不会发布目标。保持雷达固定，等待约 **20～30 秒**完成初始化，再检查静止定位是否稳定。

打开 RViz：

```bash
cd /home/jetson/lidar_project
./view_hardware.sh
```

该查看脚本会自动加载域 194 的环境，再打开 RViz。等价的手动命令为：

```bash
cd /home/jetson/lidar_project
source ./bench_env.sh
rviz2 -d src/usv_navigation/config/hardware_bench.rviz
```

此终端保持 RViz 运行。显示内容如下：

| 显示项 | 含义 |
|---|---|
| 青色点 `Nav obstacles (self-masked)` | 自船屏蔽后的实际导航障碍点云，默认开启 |
| `Global 2D costmap` | 全局 2D 代价地图，默认开启并绘制在路径后方 |
| 黄色点 `L1 raw scan (unmasked)` | 原始扫描，默认关闭，可勾选进行对照 |
| 彩色点 `Point-LIO cloud (unmasked, 2 s)` | 最近 2 秒的配准点云，默认关闭，可勾选查看 |
| `Fused boat pose` 与轮廓 | 融合位置与配置的船体范围 |
| 绿色 `Nav2 reference` | 成功规划并交给 MPC 的参考路径 |
| 蓝色 `MPC prediction` | MPC 求解得到的预测轨迹 |

尚未发布目标时，没有绿色、蓝色路径是正常现象。

### 自船屏蔽参数

本次沿用项目已保存的船体范围：雷达前方 `0.80 m`、后方 `0.41 m`、
左右各 `0.31 m`，安装高度记录为 `0.30 m`。对应现有配置中的 `base_link` 参数为：

| 参数 | 保存值 |
|---|---:|
| `self_mask_mode` | `rectangle` |
| `self_x_min` | `-0.417698` |
| `self_x_max` | `0.792302` |
| `self_y_min` | `-0.324655` |
| `self_y_max` | `0.295345` |

实验配置文件为 `src/usv_navigation/config/cloud_filter_params_bench.yaml`。
滤波节点先把点云转换到 `base_link`，再按该范围去除自船回波。
该屏蔽用于导航滤波输出，不会删除 `/unilidar/cloud` 原始数据，也不改变 Point-LIO 输入。
若后续安装 TF 或测量基准变化，需要重新核对范围，不能直接把这些值套到雷达原始坐标系。

### 实验高度切片：雷达原点上方 5 cm 以下

本实验向全局、局部 2D costmap 投射 `unilidar_lidar` 中 `z <= 0.05 m` 的
实测点，并保留自船屏蔽与现有 35 m 测距范围。原点以下的地面点也会进入地图。
前级滤波实际在 `base_link` 中执行；当前静态 TF 无旋转、Z 平移为 `-0.00667 m`，
因此实验参数为 `raw_z_min: -35.0`、`raw_z_max: 0.04333`。
修改雷达安装 TF 后，需要重新换算该上限。

Nav2 在 `camera_init` 中的二次高度门限设为宽范围，避免姿态变化改变已选定的切片。
本次 costmap 只使用 `/usv/raw_obstacle_cloud`；动态预测点采用人为设置的高度，
不作为本次实测高度切片的投射来源。原始点云、Point-LIO 输入保持完整。
上述配置仅保存在 `*_bench.yaml`，不会改变 `*_real.yaml`。

### 实验膨胀半径

全局、局部 costmap 的 `inflation_layer.inflation_radius` 均为 `1.0 m`，
替代先前实验的 `3.0 m`。当前轮廓为约 `1.21 × 0.62 m`，加上现有边距后，
相对 `base_link` 的外接半径约 `0.87 m`；`1.0 m` 覆盖该半径，供 Smac
使用代价场加速完整船体碰撞检查。该参数表示障碍膨胀代价的覆盖半径，不是船体外
额外增加 1 m 净空，也不是经过实船验证的航行安全距离。

减小膨胀半径只缩小代价区域，不会清除历史障碍栅格。
当前仍由 `ObstacleLayer` 按射线清除旧标记，`observation_persistence: 0.0`
不表示每帧重建整张地图。

## 5. 终端 3：检查输入与初始化结果

### 5.1 飞控通信

```bash
./bench_ros2.sh topic echo /mavros/state --once
```

台架通常应看到 `connected: true`、`armed: false`、`mode: HOLD`。
`connected` 为真才表示 MAVROS 已识别有效飞控消息。

检查飞控 IMU：

```bash
./bench_ros2.sh topic hz /mavros/imu/data
```

观察几秒后按 `Ctrl+C` 结束频率检查。此前在 921600 下测得约 40 Hz，实际以当前结果为准。
这里按 `Ctrl+C` 仅停止检查命令，不会停止其他终端里的节点。

### 5.2 雷达点云与 IMU

分别执行，每条观察几秒后按 `Ctrl+C`：

```bash
./bench_ros2.sh topic hz /unilidar/cloud
```

```bash
./bench_ros2.sh topic hz /unilidar/imu
```

两者都应持续收到数据。仅看到串口设备或话题名称，不代表已有有效数据。

### 5.3 静止定位

重复执行几次，检查固定雷达的坐标是否基本稳定：

```bash
./bench_ros2.sh topic echo /odometry/filtered \
  --field pose.pose.position --once
```

也可以检查原始 Point-LIO 位置：

```bash
./bench_ros2.sh topic echo /aft_mapped_to_init \
  --field pose.pose.position --once
```

若雷达未移动，坐标或高度却持续快速变化，先停止发送目标，重新检查初始化、IMU 和点云。
不能用虚拟 GNSS 掩盖真实里程计异常。

### 5.4 虚拟定位与 Nav2

```bash
./bench_ros2.sh topic echo /bench/input_status --once
./bench_ros2.sh lifecycle get /planner_server
```

应看到 `synthetic: true`、`source_fresh: true`，以及规划器为 `active`。
`goal_enabled` 初始为 `false`。

## 6. 发布一个测试目标

### 6.1 在 RViz 中选择目标

默认配置已加入 `rviz_default_plugins/SetGoal` 工具（2D Goal Pose），直接发布
`geometry_msgs/PoseStamped` 到 `/goal_pose`。当前已经打开的 RViz 可以点击工具栏的
`+`，添加该工具，并在 `Tool Properties` 中将 Topic 设为 `/goal_pose`，无需重启导航节点。
这里使用的是发布目标话题的 SetGoal 工具，避免另走 NavigateToPose 的控制链路。
真实系统的 launch 已将 BT Navigator 自带的目标订阅移到 `/nav2/ui_goal_pose`，
使 `/goal_pose` 只进入路径规划到 MPC 的链路。若节点是在这次配置修改前启动的，
需要先停止并重启台架链路使话题映射生效；RViz 工具可以在当前窗口手动添加。

先停止虚拟目标发布，避免目标来源互相覆盖：

```bash
./bench_ros2.sh param set /bench_inputs goal_enabled false
```

若此前已经发布过经纬度虚拟目标并被目标转换节点缓存，最清晰的做法是先完整停止、
重新启动台架链路，再直接使用 RViz 目标；重启后不要再次启用虚拟目标。

操作方法：

1. 保持 RViz 的 Fixed Frame 为 `camera_init`。
2. 点击 `2D Goal Pose` 工具，在可通行位置按下鼠标左键。
3. 拖动箭头指定到达朝向，然后松开鼠标。
4. 查看绿色参考路径和蓝色 MPC 预测轨迹，以及 `/usv/goal_status`、`/mpc/status`。

数据链路：`/goal_pose → geodetic_goal_planner → Nav2 → /plan → path_to_mpc_bridge`
`→ /path/reference + /path/reference_profile → MPC`。
规划成功后自动发送整条参考路径和配对速度剖面，不需要手动逐点发送。
起点或目标被占用时仍会拒绝规划。当前台架输出保持为 `/bench/control/rc_override`，
不等于向真实飞控上传 MAVLink 任务航点。

完成显示设置后使用 `File → Save Config` 保存 RViz 配置。

### 6.2 使用参数生成虚拟经纬度目标

本方式用于验证经纬度目标转换链路；使用时不要同时通过 RViz 发布另一条目标。

先在 RViz 中确认目标区域及船体附近没有障碍。
下面示例设置：**相对本次启动原点，沿 camera_init 的 X 正方向 2 米，Y 为 0 米**。
这不是始终位于当前船头前方 2 米。

```bash
./bench_ros2.sh param set /bench_inputs goal_x 2.0
./bench_ros2.sh param set /bench_inputs goal_y 0.0
./bench_ros2.sh param set /bench_inputs goal_enabled true
```

节点将本地目标换算成虚拟经纬度目标，经过目标转换、Nav2 和路径桥交给 MPC。
每次重启 Point-LIO，本地启动原点都会重新建立，不能直接沿用上一轮的空间位置解释。

## 7. 检查规划与 MPC 输出

检查导航状态：

```bash
./bench_ros2.sh topic echo /usv/goal_status
```

出现 `PLANNED` 表示已生成路径。按 `Ctrl+C` 后检查 MPC：

```bash
./bench_ros2.sh topic echo /mpc/status
```

正常求解时重点查看：`state: ACTIVE`、`success: true`、`profile_synced: true`。
再检查测试控制量：

```bash
./bench_ros2.sh topic echo /bench/control/rc_override --once
```

RViz 应出现绿色参考路径，成功求解后出现蓝色预测轨迹。
雷达固定、船体未运动时，MPC 可以持续计算，但不应期待系统自行报告实际到达目标。

## 8. 常见问题

| 现象 | 排查方向 |
|---|---|
| `connected: false` 或没有飞控消息 | 检查 921600、供电、TX/RX 交叉与共地，以及串口占用 |
| 没有 `/unilidar/cloud` 数据 | 检查雷达供电、旋转、USB 串口和驱动日志 |
| `no_odom` | 检查 Point-LIO、融合定位及其时间戳 |
| `source_fresh: false` | 虚拟输入未收到新鲜的 Point-LIO 里程计 |
| `no_path` | 尚未发送目标，或 Nav2 规划未成功 |
| `START_OCCUPIED` | 船体起点被障碍占用；桌沿、支架、近场物体也可能触发 |
| `GOAL_OCCUPIED` | 目标落入障碍区域，重新选择目标 |
| RViz 无显示 | 确认同为 ROS 域 194，固定坐标系为 camera_init，并检查实际话题数据 |
| `Radio failsafe` 或电池电压异常 | 属于真实飞控遥测或配置告警，需独立核对，不能由虚拟输入证明已解决 |

遇到起点占用时，应检查真实点云、摆放环境与船体轮廓；不要通过删除障碍或缩小船体强行规划。

如果 RViz 显示 frame 不存在，先在原 RViz 终端按 `Ctrl+C` 关闭，再运行
`./view_hardware.sh`。无需为了这个错误随意添加静态 TF 或修改固定坐标系。

查看后台日志：

```bash
tail -f "$(cat .usv_logs/bench_navigation.latest)"
```

日志文件实际保存在 `.usv_logs/bench_navigation_日期_时间.log`。
MAVROS 和 RViz 的输出分别显示在终端 1、终端 2。

## 9. 取消任务与关闭全部测试节点

终端 3 执行：

```bash
./bench_ros2.sh param set /bench_inputs goal_enabled false
./bench_ros2.sh topic pub --once /cancel_navigation std_msgs/msg/Empty '{}'
./bench_navigation.sh stop
```

`goal_enabled=false` 只停止发布目标；`/cancel_navigation` 才负责取消已接受的任务。
随后分别在 **终端 1 的 MAVROS** 和 **终端 2 的 RViz** 中按 `Ctrl+C`。
`bench_navigation.sh stop` 不负责关闭这两个手动启动的前台进程。

确认状态和串口已释放：

```bash
./bench_navigation.sh status
fuser -v /dev/ttyTHS1 /dev/ttyUSB0
```

应显示台架未运行，串口检查没有占用进程输出。若仍在关闭中，等待退出后再重新启动。
取消后要重试同一目标，建议完整停止并按本教程重新启动，避免复用已取消任务的缓存标识。

## 10. 与完全虚拟测试的区别

不连接任何硬件的软件闭环回归测试使用：

```bash
./test_navigation.sh --rviz
```

该命令使用 **ROS 域 211**，提供虚拟船、已知障碍和模拟运动，自动生成通过/失败报告。
其结果不能代替本教程的真实传感器检查。详细说明见
[无飞控完整导航测试](VIRTUAL_NAVIGATION_TEST.md)。
