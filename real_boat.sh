#!/usr/bin/env bash
# Keep one supervised entry point for normal boat startup.
set -e
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
if [[ "$*" != *":="* ]]; then
    exec "$SCRIPT_DIR/start_real_boat.sh" "$@"
fi
# Preserve direct ROS launch overrides for earlier diagnostic workflows.
echo '使用旧版 ROS launch 参数，未经过一键启动器的设备与控制检查。' >&2
source /opt/ros/jazzy/setup.bash
source "$SCRIPT_DIR/install/setup.bash"
source "$SCRIPT_DIR/USV_MCP/usv_mpc_ws/install/nav2_integration/setup.bash"
source "$SCRIPT_DIR/install/real_boat_integration/setup.bash"
exec ros2 launch my_mapping_launcher real_boat_system.launch.py "$@"
