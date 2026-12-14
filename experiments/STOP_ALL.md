# 一键清理进程和终端

在项目目录执行：

```bash
cd /home/jetson/lidar_project
./stop_all.sh
```

该命令会结束当前用户的 ROS 进程、导航/台架/仿真程序、传感器驱动、MPC、
RViz、录包和相关子进程，然后关闭当前用户的所有终端窗口及其中的任务。
**执行命令的终端、其他终端中的编辑器、Codex 会话、SSH shell 和 tmux/screen
会话也在关闭范围内。** 请先保存终端内的工作。桌面、系统服务和独立运行的
非 ROS 应用不在清理范围内。

水上测试时，先通过遥控器切 HOLD/解除解锁，再执行清理。脚本退出 MPC 时会尝试
正常释放 RC 覆盖；强制结束进程不等于飞控急停，不会替你向飞控发送解锁或模式请求。

## 查看、保留终端和验证

```bash
./stop_all.sh --dry-run                 # 预览目标，不发送信号、不停止服务
./stop_all.sh --keep-terminals          # 清理 ROS/项目任务，保留终端
./stop_all.sh --device /dev/ttyUSB1      # 额外检查并释放指定 RTK 串口
```

默认检查 `/dev/ttyTHS1`、`/dev/unilidar-l1`，并读取上一次实船启动记录中的自定义串口。
设备占用检查通过进程文件描述符完成，不打开设备、不写串口。ROS 进程清理不受
ROS_DOMAIN_ID 限制，覆盖实船域、台架域和虚拟测试域；也覆盖本机其他 ROS 工作空间。

关闭终端后，重新打开一个终端查看结果：

```bash
cd /home/jetson/lidar_project
./stop_all.sh --status
./stop_all.sh --check --keep-terminals
```

`--check --keep-terminals` 返回 0 表示没有检测到残留 ROS/项目进程或可见的指定设备
占用，非零会列出 PID。复查时保留终端，避免把刚打开的查看结果用的终端也计入。

## 清理顺序和结果

1. 先通知实船启动器和 MPC 正常退出，让控制程序在 MAVROS 仍运行时释放 RC 覆盖。
2. 停止管理目标进程的用户服务，避免 `Restart=always` 把节点重新拉起。
3. 向 ROS 和项目进程发送 SIGINT，最多等待 15 秒；剩余进程依次收到 SIGTERM、SIGKILL。
4. 关闭终端，复查遗留子进程、自动重启的节点以及串口占用，记录最终结果。

当前机器的 `usv-rosbridge.service` 和 `c1-app-slam.service` 属于清理范围。
只停止服务，不删除服务文件、不禁用开机启动。如需恢复对应功能，可分别执行：

```bash
systemctl --user start usv-rosbridge.service
systemctl --user start c1-app-slam.service
```

不依赖 ROS 环境或 colcon 构建即可运行。清理任务在独立的临时用户服务中执行，
关闭启动它的终端后仍可继续。运行期间不要再启动新的 ROS 任务。

日志：`.usv_logs/stop_all/<时间>_<PID>.log`。
最终报告：`.usv_logs/stop_all/latest.json`，`phase: CLEAN` 才表示本轮检查通过。
若仍有进程、服务未退出或检查出错，报告为 `FAILED` 并列出原因，不会打印虚假的清理成功。

脚本仅向当前用户拥有的进程发信号，不使用 `sudo`。其他用户的 ROS 进程、不可见的
设备占用，或内核中无法立即退出的进程，可能需要管理员处理；`SIGKILL` 也无法保证
立即结束内核不可中断等待中的进程。脚本不会为了清理而删除 rosbag、日志或共享内存文件。
