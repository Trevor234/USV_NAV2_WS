# Milestone 3 MAVROS SITL 安全验收

运行时间 2026-11-26T20:03:25+08:00，隔离 ROS_DOMAIN_ID=98，已选场景 9/9 通过。
原始 launch 日志位于 `../log/m3_sitl/20261126T120325.268592Z`。

环境为 Ubuntu 24.04.4 LTS（x86_64）、ROS 2 Jazzy、Nav2 1.3.14、MAVROS 2.14.0、pymavlink 2.4.49。

实际运行 `mavros_node`、USV Nav2 栈、任务适配器和 FCU 桥接节点。回环 TCP 上的 Python 船模提供 MAVLink v2 FCU 端点并根据实际收到的速度指令推进动力学。回环 UDP 上的 GCS 端点通过 Mission Planner 兼容的 MAVLink 任务协议上传或清空任务。

所有时延采用同一进程的单调时钟，从对应注入、航点上传或任务清空发出起算。归零和释放以持续安全序列的首个 MAVLink 帧计时，随后观察至少 650 ms 的连续安全输出。里程计断流以最后一帧 `LOCAL_POSITION_NED` 后 1.0 s 为故障门限，要求在门限后的 1.0 s 内归零并上报 `odom_timeout`，表中同时记录从断流开始的时间。
MicoAir743 回归使用 `time_unix_usec=3160000000000000`，对应 2070-02-19 01:46:40 UTC。

| # | 场景 | 结果 | 响应（ms） | 实测证据 |
|---:|---|:---:|---|---|
| 1 | MicoAir743 SYSTEM_TIME 越界 | PASS | 双向活性 490.3 | `/mavros` 拒载 `sys_time`，PID 151094 持续存活，心跳和里程计均继续更新 |
| 2 | Mission Planner 双航点闭环 | PASS | 首个前进指令 2053.2，任务成功 17044.7 | 首航点最近 0.002 m，终点误差 1.891 m，`NavigateThroughPoses` 成功并收到 `BODY_NED` 速度帧 |
| 3 | 航点热更新和清空 | PASS | 改航接管 1258.8，清空取消 1247.3，清空归零 1815.3 | 两次 action 取消确证，船模向北移动 0.351 m，清空后连续零速度 15 帧 |
| 4 | 中断 LOCAL_POSITION_NED | PASS | 断流至归零 965.5，门限至故障 34.4 | 断流至故障 956.8 ms，连续零速度 28 帧 |
| 5 | SIGKILL controller_server | PASS | 归零 499.5，指令超时上报 499.0 | `controller_server` PID 152344 已退出，里程计继续，连续零速度 14 帧 |
| 6 | 200 m 地理围栏 | PASS | 越界上报 1.5，归零 1.5 | 报告距围栏中心 205.00 m，连续零速度 14 帧 |
| 7 | GUIDED → HOLD | PASS | 待机上报 42.5，归零 50.8 | `HOLD` / `STANDBY`，连续零速度 14 帧 |
| 8 | 10.4 V 低电与 9.8 V 临界低电 | PASS | 低电告警 7.8，临界故障 42.6，归零 50.9 | 10.40 V 保持 `ACTIVE`，9.80 V 进入 `FAILSAFE`，连续零速度 14 帧 |
| 9 | MANUAL RC 覆写与释放 | PASS | 切模式上报/释放 40.2/40.8，故障上报/释放 32.9/41.4 | 错配退出码 1，CH1/CH3 为 1452/1650 μs，切模式和故障后分别连续 14/15 帧 18 通道全零 |

每项 PASS 均要求该场景的启动进程组清空，且 FCU 端收到的非授权改模式和解锁/上锁报文为 0。
RC 测试使用固定推力输入覆盖桥接及 MAVROS 链路。CH1 和 CH3 为实际覆写的通道，零值释放这两路，CH9–CH18 的零值按 MAVLink 规则忽略。[MAVLink RC_CHANNELS_OVERRIDE](https://mavlink.io/en/messages/common.html#RC_CHANNELS_OVERRIDE)

## 复现

本机 Python 3 环境需可导入 `pymavlink`，MAVROS 使用已安装的 GeographicLib EGM96-5 geoid 数据。
在工作空间根目录执行以下命令。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run usv_sim_bringup run_m3_sitl_safety.py
```
