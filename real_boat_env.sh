#!/usr/bin/env bash
# Source explicitly selected real-boat packages, without the bench overlay.
USV_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash || return 1
# Only expose the add-ons. Never overlay another usv_localization or usv_perception.
for usv_dep in usv_mppi_cuda usv_fcu_bridge usv_mission_adapter usv_nav2_bringup; do
    usv_setup="$USV_PROJECT_ROOT/mppi_ws/install/$usv_dep/share/$usv_dep/local_setup.bash"
    if [[ -f "$usv_setup" ]]; then
        source "$usv_setup" || return 1
    fi
done
for usv_dep in point_lio usv_cloud_filter my_gps_driver; do
    usv_setup="$USV_PROJECT_ROOT/install/$usv_dep/share/$usv_dep/local_setup.bash"
    if [[ ! -f "$usv_setup" ]]; then
        echo "Missing dependency setup: $usv_setup" >&2
        return 1
    fi
    source "$usv_setup" || return 1
done
for usv_prefix in USV_MCP/usv_mpc_ws/install/nav2_integration install/real_boat_integration; do
    usv_setup="$USV_PROJECT_ROOT/$usv_prefix/local_setup.bash"
    if [[ ! -f "$usv_setup" ]]; then
        echo "Missing real-boat build: $usv_setup; run ./build_real_boat.sh" >&2
        return 1
    fi
    source "$usv_setup" || return 1
done
# Do not inherit domain 194/211 from a bench terminal.
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export USV_PROJECT_ROOT
unset usv_dep usv_prefix usv_setup
