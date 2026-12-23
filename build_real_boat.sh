#!/usr/bin/env bash
# Same Jetson build as scripts/deploy/deploy_orin.sh, without deploying a service.
set -eo pipefail
case "${1:-}" in
    "") ;;
    --addons|--addons-only|--local-only)
        echo "已改用单一 USV_NAV2_WS，编译全部端侧包。" >&2 ;;
    *) echo "用法  ./build_real_boat.sh" >&2; exit 2 ;;
esac
cd -- "$(dirname -- "$(realpath -- "$0")")"
unset USV_STATION_PROFILE USV_PROJECT_ROOT AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
unset COLCON_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH
export PATH="/usr/bin:/bin:/usr/local/cuda/bin:$PATH"
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 OPENBLAS_NUM_THREADS=1
exec colcon build --executor sequential --packages-ignore usv_sim_bringup \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 \
    -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc -DPython3_EXECUTABLE=/usr/bin/python3 \
    -DBUILD_TESTING=ON
