#!/usr/bin/env bash
# View the hardware bench's ROS domain 194, regardless of the calling terminal.
set -e
HARDWARE_VIEW_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HARDWARE_VIEW_ROOT/bench_env.sh"
exec rviz2 -d "$HARDWARE_VIEW_ROOT/src/usv_navigation/config/hardware_bench.rviz" "$@"
