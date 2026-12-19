# 河道倒影匹配 ROS 实验部署说明

本实验包用于 Astra Pro RGB 图像中的实物与倒影候选匹配，并配套 Unitree L1 和 IMU 的数据采集流程。第一阶段目标是打通录制、离线分析和 ROS 图像订阅，确认镜像特征匹配是否能在自己的河道图像中形成可靠对应。

当前提供离线图片入口、ROS 1 节点和 ROS 2 节点。节点只订阅图像，输出匹配可视化与统计；雷达、IMU 通过现有驱动独立运行并同步录包。水面参数估计、雷达图像外参标定、三维反射投影和完整岸线检测属于后续实验。

## 1 实验原理与结果含义

参考 Meier 等 2021 年论文第 2.3 至 2.5 节及第 4.4.2 节，先用 SIFT 建立镜像外观候选，再用消失点几何检查候选的一致性。

本包的最小实现依次执行：

1. 对原图提取 SIFT。
2. 对上下翻转图独立提取 SIFT 和描述子。
3. 用最近邻距离比值比较原图与镜像描述子。
4. 将镜像图坐标转换回原图，删除近乎重合和重复点对。
5. 对点对连线运行齐次消失点 RANSAC，包含消失点在无穷远的情况。

这是供实验起步使用的单目基线。镜像图独立检测特征的实现，与论文对原始特征映射并重新计算镜像描述子的做法存在差异，也没有完整复现 Loy 与 Eklundh 算法。论文的左右目联合匹配、三维中点平面拟合、0.1 米与 4 像素剔除、联合水面优化尚未实现。

绿色连线表示通过当前几何筛选的候选，黄色表示保留的外观候选但未通过几何筛选。绿色不表示已经确认是真实倒影。普通场景中的重复纹理和其他对称结构也可能通过筛选。

CSV 使用 a 与 b 标签，不自动断定哪一个是实物或倒影。两点按图像纵坐标排列只是为了去重与显示。图像岸线、反射对称轴和实物倒影的中点是不同的量。

## 2 文件与运行环境

```text
river_reflection_lab/
  README.md
  requirements.txt
  config/default.yaml
  river_reflection/core.py
  scripts/check_environment.py
  scripts/make_demo.py
  scripts/run_image.py
  scripts/reflection_ros1.py
  scripts/reflection_ros2.py
  scripts/self_test.py
  templates/session_notes.txt
  templates/manual_pairs.csv
  templates/shoreline.csv
```

使用已有的 Ubuntu 与 ROS 驱动环境。脚本可以直接由 Python 启动，现阶段无需放入 catkin 或 colcon 的 src 目录，也不提供 rosrun 或 ros2 run 安装入口。

Astra Pro 是结构光相机。第一阶段使用其 RGB 输出，不把设备深度图当成原文双目深度的替代。原始 RGB、相机参数、深度与 IR 中能同时取得的流可以保留，后续再检验室外深度有效性。

### 2.1 保留已有 ROS 环境

先在终端执行你当前已经能够成功运行驱动时使用的 source 命令，再检查：

```bash
printf 'ROS_VERSION=%s ROS_DISTRO=%s\n' "$ROS_VERSION" "$ROS_DISTRO"
python3 --version
which python3
```

ROS_VERSION 为 1 时使用 ROS 1 入口，为 2 时使用 ROS 2 入口。同一个终端使用同一套 ROS 环境。

推荐直接复用已经能读取 Astra Pro、L1 和外置 IMU 的驱动。厂商驱动链接在文末，启动文件和话题以本机安装版本为准。L1 官方 ROS 1 示例使用 unitree_lidar_ros 的 run.launch；其默认点云和 IMU 话题在未加命名空间时通常解析为 /unilidar/cloud 和 /unilidar/imu。Astra 的 RGB 话题需要在本机发现，不能只根据产品名推定。

### 2.2 创建实验 Python 环境

先把整个文件夹复制到例如 ~/river_reflection_lab，然后执行：

```bash
cd ~/river_reflection_lab
sudo apt update
sudo apt install python3-venv python3-pip libgl1 libglib2.0-0
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python scripts/check_environment.py
```

这些依赖针对 Ubuntu 20.04、22.04、24.04 的系统 Python 3.8 至 3.12。使用 --system-site-packages 是为了读取已安装的 ROS Python 包。只在虚拟环境内安装 pip 依赖，保留系统 ROS 依赖。

部署版本使用 OpenCV 4.8.1.78 与 NumPy 1.x，降低与现有 cv_bridge 二进制依赖冲突的概率。检查脚本会实际进行 cv_bridge 图像往返转换。SIFT_create、cv_bridge 和相应 rospy 或 rclpy 均通过后，再运行实时节点。

如果缺少 cv_bridge，先 source ROS，再按发行版安装：

```bash
sudo apt install "ros-${ROS_DISTRO}-cv-bridge" "ros-${ROS_DISTRO}-sensor-msgs" "ros-${ROS_DISTRO}-std-msgs"
```

### 2.3 先运行离线自检

```bash
python scripts/self_test.py
python scripts/make_demo.py --output data/synthetic_mirror.png
python scripts/run_image.py --image data/synthetic_mirror.png --output-dir results/synthetic
```

打开 results/synthetic/matches.png，并检查 result.json 和 candidates.csv。合成图只检查坐标映射和程序逻辑，其结果不能作为真实水面性能证据。

## 3 发现实际话题

先启动现有 Astra、L1 和 IMU 驱动。在对应 ROS 分支查看话题和消息类型。

ROS 1：

```bash
rostopic list
rostopic list -v
```

ROS 2：

```bash
ros2 topic list -t
```

填写下面的记录后再启动算法：

| 内容 | 消息类型 | 实际话题 |
| --- | --- | --- |
| RGB 图像 | sensor_msgs/Image 或 sensor_msgs/msg/Image | 本机填写 |
| RGB 相机参数 | CameraInfo | 本机填写 |
| L1 点云 | PointCloud2 | 本机填写 |
| L1 内置 IMU | Imu | 本机填写 |
| 外置 9 轴 IMU | 原始 Imu 及厂商附加消息 | 本机填写 |
| 磁场与气压 | 若驱动提供 | 本机填写 |
| 坐标关系 | /tf 和 /tf_static | 保存实际发布内容 |

实时脚本只接收原始 Image 消息，不直接订阅 CompressedImage。原始图像与校正图像需区分。初步外观验证可用原始 RGB；严格几何筛选需要检查畸变影响，后续使用校正图像时还要使用对应内参，并在同一图像坐标中标注。

下面命令中的 RGB_TOPIC 是 Bash 变量。运行前填写本机发现的完整话题名。

```bash
read -r -p '请输入实际 RGB Image 话题名: ' RGB_TOPIC
test -n "$RGB_TOPIC"
```

ROS 1 检查：

```bash
rostopic type "$RGB_TOPIC"
rostopic hz "$RGB_TOPIC"
```

ROS 2 检查：

```bash
ros2 topic info "$RGB_TOPIC" -v
ros2 topic hz "$RGB_TOPIC"
```

hz 命令持续运行，观察后按 Ctrl+C。检查消息 header 的时间戳、frame_id，以及 CameraInfo 的分辨率和内参。录在同一个 bag 不等于已经同步；需要确认设备时钟与主机时钟的对应关系和延迟。

## 4 运行单目镜像匹配

在算法终端 source 已有 ROS 环境和实验虚拟环境，进入本目录，并重新设置 RGB_TOPIC 变量。也可以在 config/default.yaml 中填写 ros.image_topic，然后省略 --topic。

### 4.1 ROS 1

保持已有驱动和 ROS master 运行：

```bash
python scripts/reflection_ros1.py --topic "$RGB_TOPIC" --save-first data/first_rgb.png
```

另一个已 source ROS 的终端查看：

```bash
rostopic echo /river_reflection/statistics
rosrun rqt_image_view rqt_image_view
```

在图像查看器中选择 /river_reflection/debug_image。若尚未安装图像查看器，可按当前发行版安装 ros-${ROS_DISTRO}-rqt-image-view。

### 4.2 ROS 2

```bash
python scripts/reflection_ros2.py --topic "$RGB_TOPIC" --save-first data/first_rgb.png
```

另一个已 source ROS 的终端查看：

```bash
ros2 topic echo /river_reflection/statistics
ros2 run rqt_image_view rqt_image_view
```

ROS 2 图像订阅采用 sensor-data QoS，支持常见 best-effort 传感器发布端。若数据不进入回调，使用 ros2 topic info -v 检查话题类型与 QoS。

### 4.3 导出一帧的全部候选

实时节点默认每秒最多尝试处理 2 帧，不写逐帧 CSV，以免采集时产生大量文件。--save-first 保存首张成功解码的 RGB 图像；实时图像与统计可通过 bag 保存。

对首帧生成完整离线输出：

```bash
python scripts/run_image.py --image data/first_rgb.png --output-dir results/first_rgb
```

| 输出 | 内容 |
| --- | --- |
| matches.png | 绿色几何内点、黄色其他候选；默认最多画 120 对 |
| candidates.csv | 所有保留候选的 a/b 像素坐标、描述子距离、比值、角度误差、几何内点标记 |
| result.json | 图像尺寸、特征数量、候选数量、内点数量、齐次消失点、处理时间和参数 |

CSV 与输出图均使用输入图像的像素坐标。代码没有自动裁剪或缩放图像。绘图条数限制不影响 CSV 数量。

### 4.4 参数起点

| 参数 | 初值 | 含义 |
| --- | --- | --- |
| contrast_threshold | 0.004 | SIFT 对比度阈值，参考原文 |
| ratio_threshold | 0.8 | 最近邻距离比值上限 |
| min_pair_distance_px | 20 | 本基线的工程过滤值，剔除近乎自身对应 |
| angle_threshold_deg | 1.0 | 消失点角度误差阈值，参考原文 |
| min_inliers | 8 | 本基线报告几何模型的最低内点数 |
| max_candidates | 600 | 进入几何筛选的候选数量上限 |
| process_hz | 2.0 | 实时回调处理频率上限 |

min_inliers=8 是本实验设置。论文中经验性的约 30 组正确双目对称匹配用于稳定估计水面，与这里的单目内点数量不能等同。运行速度由实际 CPU、图像和特征数量决定，process_hz 不构成实时性能保证。

## 5 录制和回放

先完整录制 30 秒确认流程，按 Ctrl+C 正常结束。每次使用新的文件或目录名称。首次全部话题录制后，正式采集可缩小到图像、CameraInfo、点云、IMU、磁场、气压、tf 与必要辅助信息，保留原始数据。

ROS 1：

```bash
mkdir -p data/bags
rosbag record -O data/bags/check_01.bag -a
```

结束后检查与回放：

```bash
rosbag info data/bags/check_01.bag
rosbag play data/bags/check_01.bag
```

ROS 2：

```bash
mkdir -p data/bags
ros2 bag record -o data/bags/check_01 -a
```

结束后检查与回放：

```bash
ros2 bag info data/bags/check_01
ros2 bag play data/bags/check_01
```

回放时保持对应话题的实时驱动停止发布，避免同名话题混入两路数据。算法节点可以保持运行，按录制的图像话题订阅。当前节点的限频使用主机单调时钟，因此快放时会跳过更多图像，逐帧评价应另外导出固定样本离线处理。

## 6 第一批采集任务

### 6.1 标定与静置数据

| 数据 | 第一轮采集安排 | 检查目标 |
| --- | --- | --- |
| 相机内参 | 约 20 至 30 张尺寸已知标定板图像，覆盖中心、边缘和不同倾角 | 重投影与畸变 |
| 相机雷达外参 | 约 10 至 15 组大平板位置与非平行姿态，两者共同可见 | 三维点投影正确 |
| 相机 IMU | 固定标定板，平稳移动整组设备，使各轴有旋转和平移 | 空间和时间关系 |
| IMU 静置 | 3 至 5 分钟连续记录 | 初步零偏与稳定性；不代替长期噪声标定 |

标定方法应与目标和采集格式配套。第一批数据回来后先验证点云和图像的对齐，再检查倒影预测。

### 6.2 水边静态数据

先把设备固定在岸边支架上，测量相机光心离水面的垂直距离，确保 RGB 同时看见目标与倒影，雷达能测到同一目标。推荐先观察墙面、护岸、粗杆或人工大平板。

| 片段 | 条件 | 建议时长 |
| --- | --- | --- |
| R01 | 平静水面、清晰倒影、设备静止 | 60 秒 |
| R02 | 增加目标距离，仍能取得有效点云 | 60 秒 |
| R03 | 改变设备俯仰后重新固定 | 60 秒 |
| R04 | 改变设备高度并重新实测 | 60 秒 |
| R05 | 轻微波纹，倒影局部失真 | 60 秒 |
| R06 | 树木、芦苇或局部遮挡 | 60 秒 |

先完成 R01 至 R03 即可开始原型验证。每段填写 templates/session_notes.txt，拍摄安装照片与场景全景，记录光照、波纹、目标距离属于估计还是实测、设备是否重新安装。

### 6.3 少量人工标注

从不同片段先选约 10 帧，每帧选择 5 至 10 组清晰实物倒影对应，并标注一段可见岸线。使用 templates/manual_pairs.csv 和 shoreline.csv。候选不清楚、遮挡或无法判断的位置标为未知，不凑数量。

当前 candidates.csv 是程序候选输出，manual_pairs.csv 是独立人工参考，两者分开保存。候选 a/b 不能自动转换为人工 source/reflection 标签。

## 7 后续三维实验的接口

通过单目候选检查后，再加入 L1 实物三维点、IMU 与实测高度。约定水面在相机坐标中为 n^T X + H = 0，n 是向上的单位法向量，H 是相机光心到参考水面的正距离。

给定实物三维点 Ps，其镜像为 Pr = Ps - 2(n^T Ps + H)n。把 Pr 投影到 RGB 图像，检查实际倒影是否出现在预测位置附近。需要处理图像雷达关联、可见性、标定误差和时间偏差。

该三维模块尚未包含在当前节点中。先使用人工明确对应和稳定大平板验证几何关系，再自动化。固定高度是否足够，应通过高度和姿态扰动实验判断。气压高度不直接等于离水高度。

## 8 验收与故障定位

第一阶段验收包括：离线自检通过、真实 RGB 可保存、图像节点能输出、三路原始数据录包完整、话题时间与坐标关系有记录、能人工检查候选的正确性。

| 现象 | 优先检查 |
| --- | --- |
| 找不到 rospy 或 rclpy | 是否 source 对应 ROS；是否误用了 Conda Python；虚拟环境是否继承系统包 |
| cv_bridge 或 NumPy ABI 报错 | 运行 check_environment.py；检查 numpy 是否为 1.x；避免混装多个 OpenCV wheel |
| 没有 SIFT_create | 当前 Python 是否加载了旧系统 OpenCV；查看 cv2.__version__ 和模块位置 |
| 只有深度彩色图 | 输入是否是实际 RGB Image 话题 |
| 有发布端但无图像回调 | 话题名、Image 类型、ROS 2 QoS、节点所在 ROS domain 或 master |
| 候选为零 | 清晰纹理与倒影是否存在、曝光和模糊、比值阈值；零候选不是程序必然出错 |
| 候选多但内点少 | 外观误匹配、非镜面水面、畸变或角度阈值 |
| 很多绿线但语义不正确 | RANSAC 只检验连线一致性；需人工参考和后续真实三维几何验证 |
| 消失点第三坐标接近零 | 允许无穷远消失点，不能直接除以该坐标 |
| CPU 较忙或延迟增大 | 降低 nfeatures、max_candidates、process_hz；先保证原始录包完整 |

需要保存每次配置、数据片段与统计。采集图像频率、算法限频、实际单帧耗时是不同的指标。

## 9 参考来源

1. Meier K, Chung S J, Hutchinson S. River segmentation for autonomous surface vehicle localization and river boundary mapping. Journal of Field Robotics, 2021, 38:192-211. DOI: https://doi.org/10.1002/rob.21989 。原文 PDF 第 5 至 7 页、第 17 页。
2. Orbbec ROS Astra 官方驱动：https://github.com/orbbec/ros_astra_camera 。产品与驱动版本的支持范围需按实际设备确认。
3. Unitree L1 SDK：https://github.com/unitreerobotics/unilidar_sdk 。ROS 1 示例：https://github.com/unitreerobotics/unilidar_sdk/tree/main/unitree_lidar_ros/src/unitree_lidar_ros 。
4. OpenCV SIFT：https://docs.opencv.org/4.x/da/df5/tutorial_py_sift_intro.html 。
5. Kalibr 相机 IMU 标定：https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration 。
6. ROS 2 bag：https://index.ros.org/r/rosbag2/ 。
