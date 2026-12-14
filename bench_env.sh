#!/usr/bin/env bash
# Source this file in terminals inspecting the isolated bench run.
BENCH_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
for bench_dep in point_lio usv_cloud_filter my_gps_driver; do
    source "$BENCH_PROJECT_DIR/install/$bench_dep/share/$bench_dep/local_setup.bash"
done
source "$BENCH_PROJECT_DIR/USV_MCP/usv_mpc_ws/install/nav2_integration/local_setup.bash"
source "$BENCH_PROJECT_DIR/install/bench_navigation/local_setup.bash"
export ROS_DOMAIN_ID=194
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset bench_dep
