#!/usr/bin/env bash
set -eo pipefail
export LC_ALL=C

if [[ $# == 1 && ( $1 == --help || $1 == -h ) ]]; then
    printf 'Usage: %s [release_id]\n' "$0"
    exit 0
fi
if (( $# > 1 )); then printf 'Usage: %s [release_id]\n' "$0" >&2; exit 2; fi

assets=$(cd -- "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")" && pwd -P)
workspace=$(cd -- "$assets/../.." && pwd -P)
# shellcheck source=scripts/deploy/release_common.sh
source "$assets/release_common.sh"

[[ $(id -un) == trevor ]] || die '请以 trevor 用户运行部署。'
[[ $(uname -m) == aarch64 ]] || die '请在 Orin 的 aarch64 本机运行。'
# shellcheck disable=SC1091
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 24.04 ]] || die '需要 Ubuntu 24.04。'
[[ -r /opt/ros/jazzy/setup.bash ]] || die '未安装 ROS 2 Jazzy。'
[[ $(git -C "$workspace" rev-parse --show-toplevel) == "$workspace" ]] ||
    die '请从 USV 源码 Git 工作树运行。'

nvcc=/usr/local/cuda/bin/nvcc
if [[ ! -x $nvcc ]]; then nvcc=$(command -v nvcc) || die '找不到 nvcc。'; fi
cuda_version=$("$nvcc" --version)
[[ $cuda_version == *'release 13.2,'* ]] || die '需要 CUDA 13.2。'
acados_dir=
for candidate in "${ACADOS_SOURCE_DIR:-}" /opt/acados "${HOME:+$HOME/acados}"; do
    [[ -n $candidate ]] || continue
    if [[ -f $candidate/include/acados_c/ocp_nlp_interface.h &&
        -f $candidate/lib/libacados.so ]]; then
        acados_dir=$candidate
        break
    fi
done
[[ -n $acados_dir ]] ||
    die '未找到 acados（已检查 ACADOS_SOURCE_DIR、/opt/acados、$HOME/acados）。'
acados_elf=$(file -b -- "$acados_dir/lib/libacados.so")
[[ $acados_elf == *'ARM aarch64'* ]] ||
    die "acados 非 ARM aarch64 ELF：$acados_dir/lib/libacados.so"
revision=$(git -C "$workspace" rev-parse --short=12 HEAD)
release_id=${1:-$(date -u +%Y%m%dT%H%M%SZ)-$revision}
valid_release_id "$release_id" || die 'release_id 只能包含字母、数字、点、下划线及连字符，且须以字母或数字开头。'

mkdir -p -- "$release_root"
lock_releases
previous=$(current_release)
release=$release_root/$release_id
mkdir -- "$release" || die "无法创建新发布目录：$release"
printf '构建发布 %s\n' "$release"

# Snapshot tracked source paths from the working tree. Build at the final absolute
# path so generated colcon/CMake metadata continues to refer to the correct release.
git -C "$workspace" ls-files -z --cached -- src ':(exclude)src/usv_sim_bringup' |
    tar -C "$workspace" --null --no-recursion -T - -cf - |
    tar -C "$release" -xf -
mkdir -p -- "$release/scripts" "$release/docs"
cp -- "$workspace/scripts/bench_mppi_cuda.sh" "$workspace/scripts/bench_orin.py" \
    "$workspace/scripts/orin_preflight.sh" "$workspace/scripts/gcs_ws_mission.py" \
    "$workspace/scripts/field_startup_check.sh" "$workspace/scripts/field_small_lake_test.sh" \
    "$workspace/scripts/field_large_lake_test.sh" "$workspace/scripts/field_trial_runner.py" \
    "$release/scripts/"
printf '%s\n' "$revision" > "$release/.source-head"

(
    cd -- "$release"
    unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_VERSION \
        ROS_PYTHON_VERSION PYTHONPATH LD_LIBRARY_PATH
    export PATH="/usr/bin:/bin:$PATH"
    export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
    export ACADOS_SOURCE_DIR="$acados_dir"
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    colcon build --executor sequential --packages-ignore usv_sim_bringup \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 \
        -DCMAKE_CUDA_COMPILER="$nvcc" -DPython3_EXECUTABLE=/usr/bin/python3
    # shellcheck disable=SC1091
    source ./install/local_setup.bash
    colcon test --packages-ignore usv_sim_bringup --return-code-on-test-failure
    colcon test-result --verbose
    find install -type f -print0 > log/installed-files.list0
    elf_count=0
    while IFS= read -r -d '' installed; do
        description=$(file -b -- "$installed")
        [[ $description == ELF* ]] || continue
        printf '%s: %s\n' "$installed" "$description"
        [[ $description == *'ARM aarch64'* ]] || die "ELF 架构不符：$installed"
        if ! linked=$(ldd "$installed" 2>&1) || [[ $linked == *'not found'* ]]; then
            die "动态链接核验失败：$installed"$'\n'"$linked"
        fi
        printf '%s\n' "$linked"
        elf_count=$((elf_count + 1))
    done < log/installed-files.list0
    (( elf_count > 0 )) || die '安装空间没有可核验的 ELF。'

    ros2 run usv_mppi_cuda bench_mppi_cuda --backend cuda --model lag_diffdrive \
        --batch-sizes 1024 --time-steps 40 --iters 1 --warmup 0
    ros2 run usv_perception bench_water_filter --backend cuda --points 1000 --iters 1
    ros2 run usv_nmpc_controller bench_nmpc --iters 5
    ros2 launch usv_nav2_bringup real_orin.launch.py --show-args
) |& tee "$release/deploy.log"

printf '%s\n' "$previous" > "$release/.previous-release"
date -u +%FT%TZ > "$release/.verified"
activate_release "$release_id"
printf '已原子切换 %s -> %s\n' "$current_link" "$release"
