# Point-LIO ROS 2 · Unitree L1 实船建图

本工作空间在 ROS 2 Jazzy 上使用 `point_lio` 处理 Unitree L1 的点云和 IMU。
[实船建图入口](../my_mapping_launcher/launch/mapping.launch.py)同时启动 Point-LIO 和
`boat_mapper`。后者在飞控局部坐标系下合并地图，并在跟踪质量不足时切换到飞控位姿。

## 查看点云

在已构建的工作空间根目录运行 [L1 预览脚本](../../view_point_lio.sh)。
预览会启动雷达驱动、自船屏蔽、Point-LIO 和 RViz。使用已打开雷达的实船入口时，
直接查看实船脚本开启的 Point-LIO 窗口，避免两个驱动同时占用雷达。

```bash
./view_point_lio.sh
```

已有数据源或回放时，可单独启动 [L1 建图节点](launch/mapping_unilidar_l1.launch.py)。
下列命令假设已有屏蔽后的点云和同步的 IMU 数据。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch point_lio mapping_unilidar_l1.launch.py \
  lid_topic:=/lidar/points_masked imu_topic:=/lidar/imu \
  tracking_guard_enabled:=true rviz:=false
```

单独启动时，`lid_topic` 默认是原始点云 `/lidar/points`。手动打开 RViz 时将
Fixed Frame 设为 `lio_init`，查看 `/cloud_registered`、`/path` 和
`/aft_mapped_to_init`。实船使用的 `boat_mapper` 也按 `lio_init` 接收配准点云。

## 配置和数据约定

- [L1 参数](config/unilidar_l1.yaml)中，点云的 `time` 字段以秒为单位，表示各点相对消息时间戳的偏移。
  保持点云和 IMU 时钟同步，并核对 `satu_acc`、`satu_gyro` 与 `acc_norm`。
- `mapping.extrinsic_T` 和 `mapping.extrinsic_R` 描述雷达相对于内置 IMU 的位姿。
  雷达相对于船体的安装位姿由 [lidar_mount.yaml](../usv_description/config/lidar_mount.yaml) 管理。
- [跟踪保护参数](config/tracking_guard.yaml)用于判断配准质量和数据超时。
  实船建图和预览都会启用保护，状态发布到 `/point_lio/tracking_status`。
- 实船默认关闭 Point-LIO 内部全量 PCD 缓存。使用 `boat_mapper` 的
  `/usv/mapping/save` 服务保存飞控局部坐标系下的地图。

## 上游来源与致谢

感谢 [Dongjiao He（贺东娇）](https://github.com/Joanna-HE) 和
[Wei Xu（徐威）](https://github.com/XW-HKU) 提供
[HKU-MARS Point-LIO](https://github.com/hku-mars/Point-LIO)，以及
[Daniel Florea](https://github.com/dfloreaa) 对
[ROS 2 移植和 Unitree 雷达支持](https://github.com/dfloreaa/point_lio_ros2)的贡献。

- [Point-LIO 论文](https://onlinelibrary.wiley.com/doi/epdf/10.1002/aisy.202200459)
- [Unitree point_lio_unilidar](https://github.com/unitreerobotics/point_lio_unilidar)
- [Unitree L1 SDK](https://github.com/unitreerobotics/unilidar_sdk)
- [LiDAR-IMU 初始化工具](https://github.com/hku-mars/LiDAR_IMU_Init)
- [Point-LIO 许可证文件](LICENSE)和 [IKFoM 许可证文件](include/IKFoM/LICENSE)
