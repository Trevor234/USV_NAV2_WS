# USV Nav2 湖试现场操作手册（Nav2 + CUDA MPPI）

> 适用范围：`trial_profile:=lake_trials`，15 条湖试航线（`B1_fwd`–`B8`、`S1`–`S4`）。
> 安全合同：`output_mode=mavros_guided_vel` 只允许 FCU `GUIDED`；`output_mode=mavros_rc_thrust` 只允许 FCU `MANUAL`。实船强制 `auto_arm=false`、`auto_mode_switch=false`、`failsafe_mode=report`。PWM 契约 `1000–2000 µs`、中位 `1500 µs`。任何模式/配置不匹配禁止下发控制命令；故障由操作员按报告处置，人工安全优先。

## 1. 码头预检

1. **端侧环境与工具链**：运行 `bash scripts/orin_preflight.sh`，核对 Orin 主机、CUDA（`sm_87`）、ROS 2 Jazzy/Nav2 1.3.x、MAVROS、设备 `/dev/usv-fcu` 与热/电源状态。
2. **RTK 与 EKF Origin**：确认 RTK 固定解、观测时延与时钟同步；按当前下水点核对 `/mavros/global_position/gp_origin` 与 EKF 原点，必要时重新上电/重置 EKF 原点（航线按 `EARTH_RADIUS_M=6378137.0` 投影）。
3. **7S 电池**：确认 `low_battery_v=25.2 V`（告警）与 `critical_battery_v=24.5 V`（临界保护）阈值已生效，记录起飞前电压与电池 ID。
4. **RC 手动接管演练**：确认遥控器可随时切回手动控制、推进器与 RC 覆写方向/极性正确、`failsafe_mode=report` 行为符合预案。开机前在地面/系泊状态完成一次接管与回收演练。
5. **安全合同与航线核对**：核对 `usv_vehicle_params.yaml` 中 `output_mode`/`allowed_fcu_modes`、`geofence_radius=250.0 m`、`auto_arm=false`、`failsafe_mode=report`、PWM 契约；核对当次航线、方向、速度与 `reference_enu/*_ref01m.csv` 哈希。

## 2. 启动命令

默认 `GUIDED` 速度模式（推荐）：

```bash
ros2 launch usv_nav2_bringup real_usv.launch.py \
  trial_profile:=lake_trials \
  output_mode:=mavros_guided_vel \
  enable_rosbag:=true \
  rosbag_prefix:=lake_<ROUTE_ID>
```

可选 `MANUAL` RC 推力模式：

```bash
ros2 launch usv_nav2_bringup real_usv.launch.py \
  trial_profile:=lake_trials \
  output_mode:=mavros_rc_thrust \
  thrust_input_mode:=inverse_dynamics \
  enable_rosbag:=true
```

- 可选雷达：追加 `enable_lidar:=true`（默认为关闭，无雷达可跑）。
- 录包使用 `rosbag_profile:=full`（默认 `mcap` + `zstd_fast`），默认目录 `~/usv_nav2_bags`；可用 `rosbag_dir:=...`、`rosbag_prefix:=lake_<ROUTE_ID>` 按航次命名。
- **NTRIP 凭据**：仅通过部署环境变量或外部私有文件提供，严禁写入仓库/配置文件。参考 `config/hardware/ntrip_params.yaml.example` 模板在部署环境生成私有配置。

## 3. 15 条航线表与任务下发

| 航线 ID | 水域 | 描述 | 长度 (m) | 默认速度 (m/s) |
|---|---|---|---|---|
| `B1_fwd` | 大湖 | R1 直线 30 m（双端 8.5 m 稳态段） | 47.00 | 0.70 |
| `B1_rev` | 大湖 | R1 直线 30 m（反向） | 47.00 | 0.70 |
| `B2_fwd` | 大湖 | R2 连续双弯 S 形 41.13 m（R=8 m） | 58.13 | 0.70 |
| `B2_rev` | 大湖 | R2 连续双弯 S 形（反向） | 58.13 | 0.70 |
| `B3_fwd` | 大湖 | R3 调头发卡 55.65 m（R=6 m 180°） | 72.64 | 0.70 |
| `B3_rev` | 大湖 | R3 调头发卡（反向） | 72.64 | 0.70 |
| `B4` | 大湖 | 80 m 长直道 | 80.00 | 0.80 |
| `B5` | 大湖 | 270° 定常真圆 R=12 m | 68.54 | 0.80 |
| `B6` | 大湖 | 3 道 ×35 m 梳状测线（R=6 m） | 142.69 | 0.80 |
| `B7` | 大湖 | 4 弯连续蛇形 S（R=8 m） | 70.45 | 0.80 |
| `B8` | 大湖 | 双环 8 字（R=10 m） | 129.15 | 0.80 |
| `S1` | 小湖 | 35 m 调试直道 | 35.00 | 0.70 |
| `S2` | 小湖 | 270° 定常圆弧 R=8.5 m | 48.55 | 0.70 |
| `S3` | 小湖 | 紧凑 S 弯 R=6 m | 38.84 | 0.70 |
| `S4` | 小湖 | 紧凑发卡 U 弯 R=5 m | 49.70 | 0.70 |

所有 JSON 均为 mission v1，`auto_start=false`、`on_complete=hold`（`station_keep`，`default_hold_radius_m=2.5 m`）。

查看与下发（5G WebSocket）：

```bash
python3 scripts/gcs_ws_mission.py --list-routes
python3 scripts/gcs_ws_mission.py --url ws://<ORIN_IP>:8765/ws/mission --route B8
python3 scripts/gcs_ws_mission.py --url ws://<ORIN_IP>:8765/ws/mission --command start --watch
```

`--route B8` 下发后因 `auto_start=false` 进入 **READY**，确认现场安全后再发送 `start`。

**本机无 5G 时**：通过本机 ROS 2 服务下发 JSON（航线文件内容作为 `json_payload`）：

```bash
ros2 service call /mission_adapter/submit_json \
  usv_mission_adapter/srv/SubmitMissionJson \
  "{json_payload: '<json_mission_content>'}"
```

服务返回 `accepted` 与 `ack_json`；确认接受后再调用 `start`。

## 4. 终点保持与应急处置

- 任务完成后按 `on_complete: "hold"` 在原位执行 **2.5 m 站泊保持**（`station_keep`），等待人工接管或发送后续命令。
- **RC 接管**：任何时候切回遥控器手动模式，接管优先级最高；操作员负责回收。
- 运行命令（5G WS 或本机等效方式）：

```bash
python3 scripts/gcs_ws_mission.py --url ws://<ORIN_IP>:8765/ws/mission --command pause
python3 scripts/gcs_ws_mission.py --url ws://<ORIN_IP>:8765/ws/mission --command rtl_home
python3 scripts/gcs_ws_mission.py --url ws://<ORIN_IP>:8765/ws/mission --command abort
python3 scripts/gcs_ws_mission.py --url ws://<ORIN_IP>:8765/ws/mission --command estop
```

- 出现人员/船只闯入、定位/通信/动力异常、能见度变差或接近批准边界时，立即 RC 接管或 `estop`，按预案回收。叫停口令为“停止试验”。未经现场负责人复核不得恢复。

## 5. 试后 MCAP 归档与误差评估

1. **录包归档**：确认 `~/usv_nav2_bags` 下对应 `lake_<ROUTE_ID>` 的 MCAP 文件完整（默认 `full` 配置、`mcap` + `zstd_fast`），记录起止 UTC、文件大小与 SHA256，至少双副本异地保存。
2. **评估输入**：将录包中的位姿/轨迹与对应 `docs/lake_trials/source_assets/reference_enu/*_ref01m.csv`（0.1 m 步进，含 `in_score_window` 标志）按时间戳对齐；只对 `in_score_window==1` 评分窗统计。
3. **评估要点**：
   - 横向误差 CTE：统一在 `map` ENU 下计算艇位到参考轨迹的垂距，报告均值、RMSE、最大/分位数。
   - 航向误差：比较艇体航向与参考轨迹切线航向，注意 `base_link` FLU 与 ENU 约定；剔除静止/保持段与异常跳变。
   - 记录速度偏差、入窗/出窗 UTC、固定解率、时钟残差、RC 接管与人工事件时刻。
   - 以冻结的匿名质控脚本和版本先锁定再解盲，结果回填到 `09_预试后冻结条件.csv` 及其预填版。
