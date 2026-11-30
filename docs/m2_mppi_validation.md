# Milestone 2 USV MPPI 与水面点云验证

Gazebo Sim 8.11.0，ROS 2 Jazzy，Nav2 controller 1.3.14-1noble.20261109.090518，主机 CPU 为 Intel(R) Core(TM) i7-10700 CPU @ 2.90GHz。
无头运行 usv_buoy_field.sdf，各组从原点起航，以 (18,0)、(36,0)、(54,0) m 为连续任务，目标航向为 0 rad。规划器为 HybridAStar，平滑器为 ConstrainedSmoother。位置和航向容差沿用 M1 的 2.0 m 和 0.9 rad。

| 控制器 / 模型 | 求解后端 | 目标 x (m) | 到达 | 终点误差 (m) | 最小浮标净距 (m) | CTE 均值 / 最大 (m) | 仿真 / 墙钟 (s) | 仿真 / 墙钟周期 (Hz) | CPU (%) |
|---|---|---:|:---:|---:|---:|---:|---:|---:|---:|
| FollowPath / lag_diffdrive | cuda | 18 | 通过 | 1.964 | 1.406 | 0.349 / 0.728 | 26.04 / 26.02 | 20.00 / 20.00 | 10.03 |
| FollowPath / lag_diffdrive | cuda | 36 | 通过 | 1.965 | 0.974 | 0.288 / 0.813 | 28.26 / 28.27 | 20.00 / 20.00 | 9.76 |
| FollowPath / lag_diffdrive | cuda | 54 | 通过 | 1.969 | 1.486 | 0.239 / 0.598 | 28.62 / 28.62 | 20.00 / 20.00 | 10.17 |
| FollowPath / fossen_3dof | cuda | 18 | 通过 | 1.977 | 1.449 | 0.249 / 0.479 | 26.84 / 26.82 | 20.00 / 20.00 | 10.03 |
| FollowPath / fossen_3dof | cuda | 36 | 通过 | 1.968 | 1.242 | 0.250 / 0.498 | 29.38 / 29.37 | 20.00 / 20.00 | 10.04 |
| FollowPath / fossen_3dof | cuda | 54 | 通过 | 1.984 | 1.900 | 0.276 / 0.483 | 29.22 / 29.22 | 20.00 / 20.00 | 10.10 |
| FollowPathCPU | cpu | 18 | 通过 | 1.977 | 1.330 | 0.304 / 0.598 | 28.58 / 28.57 | 20.00 / 20.00 | 22.02 |
| FollowPathCPU | cpu | 36 | 通过 | 1.965 | 0.806 | 0.246 / 0.584 | 31.28 / 31.27 | 20.00 / 20.00 | 21.87 |
| FollowPathCPU | cpu | 54 | 通过 | 1.971 | 1.184 | 0.221 / 0.547 | 30.86 / 30.87 | 20.00 / 20.00 | 22.38 |
| FollowPathSafe | cpu | 18 | 通过 | 1.989 | 1.429 | 0.263 / 0.575 | 28.54 / 28.52 | 20.00 / 20.00 | 8.38 |
| FollowPathSafe | cpu | 36 | 通过 | 1.961 | 2.069 | 0.404 / 0.777 | 31.18 / 31.17 | 20.00 / 20.00 | 8.44 |
| FollowPathSafe | cpu | 54 | 通过 | 1.989 | 1.246 | 0.373 / 0.732 | 30.72 / 30.72 | 20.00 / 20.00 | 8.24 |
| FollowPathCPU（M1） | CPU | 18 | 通过 | 1.974 | 1.331 | 0.304 / 0.598 | 28.58 / 28.57 | 20.00 / 20.00 | 22.82 |
| FollowPathCPU（M1） | CPU | 36 | 通过 | 1.967 | 2.016 | 0.507 / 0.766 | 31.22 / 31.22 | 20.00 / 20.00 | 22.52 |
| FollowPathCPU（M1） | CPU | 54 | 通过 | 1.976 | 2.192 | 0.556 / 0.977 | 31.22 / 31.22 | 20.00 / 20.00 | 22.90 |
| FollowPathSafe（M1） | CPU | 18 | 通过 | 1.983 | 1.428 | 0.263 / 0.575 | 30.60 / 30.58 | 20.00 / 20.00 | 6.87 |
| FollowPathSafe（M1） | CPU | 36 | 通过 | 1.976 | 1.748 | 0.378 / 0.780 | 30.92 / 30.92 | 20.00 / 20.00 | 6.92 |
| FollowPathSafe（M1） | CPU | 54 | 通过 | 1.962 | 1.924 | 0.390 / 0.721 | 30.78 / 30.77 | 20.00 / 20.00 | 6.69 |

M1 行取自 [M1 CPU 仿真基线](m1_cpu_baseline.md)。

## 求解耗时和推力通路

| 模型 | 目标 x (m) | 采样批量 × 步数 | 求解 / 轨迹样本 | 均值 / p50 / p95 / p99 (ms) | 峰值纵速 (m/s) | p95 指令步差 Δu / Δr | MPPI / 仿真桥推力范围 (N) |
|---|---:|---:|---:|---:|---:|---:|---:|
| lag_diffdrive | 18 | 4096 × 40 | 519 / 519 | 0.809 / 0.865 / 0.900 / 0.911 | 0.720 | 0.016 / 0.003 | — |
| lag_diffdrive | 36 | 4096 × 40 | 564 / 564 | 0.798 / 0.848 / 0.869 / 0.880 | 0.729 | 0.005 / 0.003 | — |
| lag_diffdrive | 54 | 4096 × 40 | 571 / 571 | 0.807 / 0.859 / 0.885 / 0.896 | 0.699 | 0.005 / 0.003 | — |
| fossen_3dof | 18 | 4096 × 40 | 535 / 535 | 0.916 / 0.972 / 0.998 / 1.011 | 0.702 | 0.005 / 0.003 | 0.54至11.11 / 0.00至11.11 |
| fossen_3dof | 36 | 4096 × 40 | 586 / 586 | 0.916 / 0.972 / 1.003 / 1.014 | 0.725 | 0.005 / 0.008 | -1.38至7.46 / -1.38至7.46 |
| fossen_3dof | 54 | 4096 × 40 | 583 / 583 | 0.919 / 0.970 / 1.010 / 1.023 | 0.739 | 0.005 / 0.004 | 0.07至7.54 / 0.00至7.54 |

## 验收记录

- lag_diffdrive 通过 3/3 段，LiDAR 后端为 cuda，传感器检查为 [16, 634, 100, 23]（垂直线数、水面抽样回波、保留点数、有限扫描分箱数）。进程组清理通过。
- fossen_3dof 通过 3/3 段，LiDAR 后端为 cuda，传感器检查为 [16, 634, 100, 23]（垂直线数、水面抽样回波、保留点数、有限扫描分箱数）。进程组清理通过。
  目标 x=18 m 收到 535 条 MPPI 推力，左右执行话题样本数 [1075, 1075]，帧、范围及非零出力检查通过。
  目标 x=36 m 收到 586 条 MPPI 推力，左右执行话题样本数 [1175, 1175]，帧、范围及非零出力检查通过。
  目标 x=54 m 收到 583 条 MPPI 推力，左右执行话题样本数 [1170, 1170]，帧、范围及非零出力检查通过。
- FollowPathCPU 通过 3/3 段，LiDAR 后端为 cuda，传感器检查为 [16, 634, 100, 23]（垂直线数、水面抽样回波、保留点数、有限扫描分箱数）。进程组清理通过。
- FollowPathSafe 通过 3/3 段，LiDAR 后端为 cuda，传感器检查为 [16, 634, 100, 23]（垂直线数、水面抽样回波、保留点数、有限扫描分箱数）。进程组清理通过。

## 仿真结论

- lag_diffdrive 三段累计 82.92 s，最小船体净距 0.974 m，各段求解 p95 均在 0.900 ms 以内。
- fossen_3dof 三段累计 85.44 s，最小船体净距 1.242 m，各段求解 p95 均在 1.010 ms 以内。

浮标净距按里程计的船体有向矩形到浮标外缘测量。CTE 取船体中心到当前平滑路径的最短距离。控制周期取 /cmd_vel_nav，CPU 为 controller_server 进程 CPU 时间除以任务墙钟时间。求解耗时取 /mppi/status，涵盖求解器和 CUDA 传输同步。步差为相邻控制指令变化的绝对值，排除任务末尾的零速指令。

推力仿真将 /usv/mppi_thrust 接入 Gazebo 左右推进器。仿真节点依据 Nav2 停车、碰撞监控和消息新鲜度限制推力。实际水面扰动与板端热状态未在本试验中覆盖。

## 构建、单测和独立基准

```text
CPU AUTO · 端侧构建
Summary: 7 packages finished [9.89s]
CPU AUTO · 全量构建
Summary: 8 packages finished [0.47s]
CPU AUTO · colcon test-result --verbose
Summary: 48 tests, 0 errors, 0 failures, 5 skipped
CUDA ON · 端侧构建
Summary: 7 packages finished [8.25s]
CUDA ON · 全量构建
Summary: 8 packages finished [0.40s]
CUDA ON · colcon test-result --verbose
Summary: 48 tests, 0 errors, 0 failures, 0 skipped
```

| 项目 | 后端 | 模型 / 规模 | 均值 / p50 / p95 / p99 (ms) |
|---|---|---:|---:|
| mppi-cpu-fossen_3dof | cpu | fossen_3dof / 1024 × 40 | 7.781 / 7.807 / 7.946 / 7.948 |
| mppi-cpu-fossen_3dof | cpu | fossen_3dof / 2048 × 40 | 15.784 / 15.681 / 16.505 / 16.828 |
| mppi-cpu-fossen_3dof | cpu | fossen_3dof / 4096 × 40 | 31.657 / 31.388 / 34.618 / 35.732 |
| mppi-cpu-fossen_3dof | cpu | fossen_3dof / 8192 × 40 | 63.464 / 62.961 / 68.632 / 70.982 |
| mppi-cpu-lag_diffdrive | cpu | lag_diffdrive / 1024 × 40 | 4.146 / 4.110 / 4.272 / 4.661 |
| mppi-cpu-lag_diffdrive | cpu | lag_diffdrive / 2048 × 40 | 8.752 / 8.512 / 10.141 / 10.755 |
| mppi-cpu-lag_diffdrive | cpu | lag_diffdrive / 4096 × 40 | 16.765 / 16.659 / 17.198 / 17.353 |
| mppi-cpu-lag_diffdrive | cpu | lag_diffdrive / 8192 × 40 | 33.749 / 33.288 / 37.035 / 38.012 |
| mppi-cuda-fossen_3dof | cuda | fossen_3dof / 1024 × 40 | 0.627 / 0.627 / 0.640 / 0.650 |
| mppi-cuda-fossen_3dof | cuda | fossen_3dof / 2048 × 40 | 0.714 / 0.713 / 0.723 / 0.726 |
| mppi-cuda-fossen_3dof | cuda | fossen_3dof / 4096 × 40 | 0.904 / 0.905 / 0.909 / 0.910 |
| mppi-cuda-fossen_3dof | cuda | fossen_3dof / 8192 × 40 | 1.303 / 1.302 / 1.313 / 1.324 |
| mppi-cuda-lag_diffdrive | cuda | lag_diffdrive / 1024 × 40 | 0.418 / 0.415 / 0.426 / 0.428 |
| mppi-cuda-lag_diffdrive | cuda | lag_diffdrive / 2048 × 40 | 0.509 / 0.508 / 0.519 / 0.532 |
| mppi-cuda-lag_diffdrive | cuda | lag_diffdrive / 4096 × 40 | 0.698 / 0.696 / 0.706 / 0.727 |
| mppi-cuda-lag_diffdrive | cuda | lag_diffdrive / 8192 × 40 | 1.083 / 1.082 / 1.094 / 1.109 |
| water-cpu | cpu | 100000 点 | 7.085 / 7.055 / 7.304 / 7.708 |
| water-cuda | cuda | 100000 点 | 0.513 / 0.511 / 0.525 / 0.541 |

## 复现

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 run usv_sim_bringup run_m2_validation.py --controller all
```

## 数值、控制热路径与端侧隔离

- 在 x86-64 主机上用 nvcc 13.2.86、GCC 13.3 和 C++17 构建 CUDA 两包，生成 sm_75 与 sm_87。CUDA 单测及闭环运行使用 RTX 2060 SUPER（sm_75）。CUDA 工具链只解包到工作区构建目录。[NVIDIA Ubuntu 24.04 CUDA 软件包索引](https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/)
- 两个模型分别用同一固定噪声张量和同一 Philox 种子做 CPU/GPU 对照。每个用例比较逐样本总成本及碰撞计数、全部名义控制、预测状态和首步速度，误差门槛为 1e-4。GPU 点云用例对照 100003 个输入点的保留顺序、坐标及 720 个扫描分箱，扫描距离误差门槛为 1e-4。CPU 构建中的 5 个跳过项对应这 4 个 MPPI 对照和 1 个点云对照。
- Fossen 模型保留辨识质量矩阵的原始非对称交叉项，推进器各 +4 N 的稳态纵速接近 0.739 m/s，左 −2 N、右 +2 N 的转艏符号为正。速度模式使用机体纵速和角速度。推力模式用实际 0.05 s 控制周期积分首步返回速度，预测轨迹仍以 0.1 s 步进覆盖 4.0 s。[Fossen 三自由度船舶模型](https://www.fossen.biz/publications/2006%20Breivik%20et%20al%20MCMC.pdf)
- DHAT 对 CPU 插件生命周期用例检测到控制及求解调用栈的堆分配为 0 次、0 字节。TF 查询由 setPlan() 和独立定时器刷新，控制回调读取满足时间容差的缓存。原始记录位于 log/m2-plugin-heap-final.json。
- 检查了 7 个端侧包的 ROS 构建、运行和测试依赖闭包，未发现 usv_sim_bringup、nav2_bringup、Gazebo、VRX 或桥接依赖。推力直连节点由仿真包安装。
- 浮标场每段均检查直驶扫掠会触及障碍。终点误差在动作成功时取样，使用与 M1 相同的 2.0 m 位置容差。峰值纵速和相邻指令步差用于观察巡航与平滑性。

## Orin Nano Super 待验

- 在 aarch64 端用 JetPack 7.2.2、CUDA 13.2、GCC 13.3 原生构建 USE_CUDA=ON、CMAKE_CUDA_ARCHITECTURES=87，执行端侧测试及 MPPI、点云一致性用例。
- 在同一功耗模式完成两种模型的 30 分钟试跑，记录 1024、2048、4096、8192 批量的 p95/p99、20 Hz 控制周期、周期超时次数及温度。
- 在板端实测 100000 点含 H2D、体素统计、点集压缩、扫描和 D2H 的 <2 ms 门禁。本机测量从整帧已水平化的点数组开始，ROS 点云解析、TF 水平化及消息发布在滤波基准计时之外。
