#!/usr/bin/env bash
# Source the single ROS 2 overlay used by Trevor234/USV_NAV2_WS.
USV_NAV2_ROOT="$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")"
export USV_NAV2_ROOT
if [[ ! -r "$USV_NAV2_ROOT/install/local_setup.bash" ]]; then
    echo "未构建 $USV_NAV2_ROOT，请先运行 $USV_NAV2_ROOT/build_real_boat.sh" >&2
    return 1
fi
unset USV_STATION_PROFILE USV_PROJECT_ROOT AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
unset COLCON_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH
export PATH="/usr/bin:/bin:/usr/local/cuda/bin:$PATH"
source /opt/ros/jazzy/setup.bash || return 1
source "$USV_NAV2_ROOT/install/local_setup.bash" || return 1
export ROS_DOMAIN_ID="${USV_NAV2_DOMAIN:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
