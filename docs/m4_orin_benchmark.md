# Milestone 4 Orin 基准报告

- UTC 开始时间 2026-11-26T13:08:29.038960+00:00
- 主机架构 aarch64，请求后端 cuda，实测 cuda
- 稳态计划 1800 秒，实际 1800.21 秒
- Orin 验收结论 **通过**
- 原始数据与 summary.json 位于 /home/trevor/usv_nav2_ws/log/m4_bench/20261126T130829.038960Z

| 门禁 | 判定 | 依据 |
| --- | --- | --- |
| MPPI p95 < 8 ms 且 p99 < 15 ms | PASS | 716 条 K=4096 结果全部低于延迟门限 |
| CUDA 100000 点滤波 p95 < 2 ms | PASS | 358 条 CUDA 滤波结果 p95 < 2.0 ms |
| 热节流 | PASS | 采样温度低于节流阈值，末段有载频率及延迟满足变化上限 |
| 整机 MemUsed < 3.5 GiB | PASS | 整机 MemUsed 采样峰值 < 3.5 GiB |

## 初扫和点云对照

| 负载 | 后端 | K / 点数 | p50 ms | p95 ms | p99 ms |
| --- | --- | ---: | ---: | ---: | ---: |
| lag_diffdrive | cuda | 1024 | 0.680 | 0.709 | 0.727 |
| lag_diffdrive | cuda | 2048 | 0.890 | 0.941 | 1.071 |
| lag_diffdrive | cuda | 4096 | 1.283 | 1.445 | 1.538 |
| lag_diffdrive | cuda | 8192 | 2.263 | 2.435 | 2.459 |
| fossen_3dof | cuda | 1024 | 1.000 | 1.042 | 1.114 |
| fossen_3dof | cuda | 2048 | 1.230 | 1.417 | 1.485 |
| fossen_3dof | cuda | 4096 | 1.622 | 1.811 | 1.833 |
| fossen_3dof | cuda | 8192 | 2.600 | 2.642 | 2.651 |
| water_filter | cuda | 100000 | 1.471 | 1.658 | 1.676 |
| water_filter | cpu | 100000 | 14.477 | 15.066 | 15.672 |

## 稳态分段

连续交替运行两种 MPPI 模型和点云过滤。各段分位数保存在原始 JSON 与汇总中。下表的最大值取自各段分位数。

| 负载 | 分段数 | p50 中位数 ms | 最大 p95 ms | 最大 p99 ms |
| --- | ---: | ---: | ---: | ---: |
| lag_diffdrive | 357 | 1.264 | 1.519 | 2.029 |
| fossen_3dof | 357 | 1.605 | 1.887 | 2.090 |
| water_filter | 357 | 1.465 | 1.710 | 2.163 |

## 温度、频率和整机内存

- SoC 传感器最高温度 60.5 °C。
- 有载 GPU 首段、末段频率中位数分别为 1020.0 和 1020.0 MHz。
- tegrastats 采集 1795 行，/proc/meminfo 采集 1803 条有效记录。
- 最接近节流阈值的传感器 thermal_zone1/gpu-thermal，峰值 60.5 °C，阈值 70.0 °C。
- lag_diffdrive 末段 p95、p99 中位数变化 -6.8%、-1.3%。
- fossen_3dof 末段 p95、p99 中位数变化 -4.2%、-0.5%。

| 指标 | GiB |
| --- | ---: |
| 系统可见物理内存 | 7.306 |
| 压测前整机 MemUsed | 2.681 |
| 稳态开始前整机 MemUsed | 2.689 |
| 整机 MemUsed 峰值 | 2.805 |
| 整机 MemUsed 峰值增量 | 0.124 |
| 压测子进程峰值 RSS | 0.132 |

整机 MemUsed 取 MemTotal − MemAvailable，含桌面和其他服务。RSS 为单个压测子进程的最大值，Jetson 共享 GPU 内存可能仅体现在整机采样中。
