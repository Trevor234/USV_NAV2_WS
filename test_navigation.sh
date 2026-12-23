#!/usr/bin/env bash
# Upstream package tests use localhost, simulated inputs and non-boat ROS domains.
set -eo pipefail
export USV_NAV2_DOMAIN=192
cd -- "$(dirname -- "$(realpath -- "$0")")"
source ./real_boat_env.sh
export OPENBLAS_NUM_THREADS=1
result=0
colcon test --packages-ignore usv_sim_bringup --executor sequential \
    --return-code-on-test-failure "$@" || result=$?
colcon test-result --verbose || result=$?
exit "$result"
