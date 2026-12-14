#!/usr/bin/env bash
# Build the boat's Nav2/MPPI pipeline and the legacy MPC option.
set -e
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
case "${1:-}" in
    ""|--addons|--addons-only)
        (
            cd mppi_ws
            unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
            export PATH="/usr/bin:/bin:$PATH"
            source /opt/ros/jazzy/setup.bash
            cuda=(-DUSE_CUDA=OFF)
            if [[ -x /usr/local/cuda/bin/nvcc ]]; then
                cuda=(-DUSE_CUDA=ON -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc
                      "-DCMAKE_CUDA_ARCHITECTURES=${USV_CUDA_ARCH:-87}")
            fi
            CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon build --base-paths src \
                --symlink-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release \
                -DPython3_EXECUTABLE=/usr/bin/python3 "${cuda[@]}"
        )
        if [[ "$1" == --addons-only ]]; then exit 0; fi
        ;;
    --local-only) ;;
    *) echo "Usage: $0 [--addons|--addons-only|--local-only]" >&2; exit 2 ;;
esac
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon --log-base log/real_boat_lio build \
    --base-paths src --packages-select point_lio usv_cloud_filter my_gps_driver \
    --symlink-install --executor sequential --parallel-workers 1 \
    --cmake-args -DBUILD_TESTING=ON
for build_dep in point_lio usv_cloud_filter my_gps_driver; do
    source "$SCRIPT_DIR/install/$build_dep/share/$build_dep/local_setup.bash"
done
colcon --log-base log/mpc_nav2 build \
    --base-paths USV_MCP/usv_mpc_ws/src \
    --build-base USV_MCP/usv_mpc_ws/build/nav2_integration \
    --install-base USV_MCP/usv_mpc_ws/install/nav2_integration \
    --symlink-install --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
source USV_MCP/usv_mpc_ws/install/nav2_integration/local_setup.bash
colcon --log-base log/real_boat_integration build \
    --base-paths src \
    --packages-select unitree_lidar_ros2 usv_navigation usv_localization my_mapping_launcher \
    --build-base build/real_boat_integration \
    --install-base install/real_boat_integration \
    --symlink-install --executor sequential
