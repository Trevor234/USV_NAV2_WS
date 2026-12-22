#!/usr/bin/env bash
# 大湖路径一键循环测试脚本（无雷达默认 + 残留进程防护 + Nav2 自动激活护航 + 进程组零残留退出）：
# 1. 加载环境，检查并可选清理残留 ROS 节点，一键启动 real_usv.launch.py（默认开启 NTRIP 与 large_lake 录包）
# 2. 启动 30 秒（半分钟）后检查定位遥测与 Nav2 激活状态（若停在 inactive 自动唤醒），随后顺序注入大湖路径（B1_fwd -> ... -> B8）
# 3. 一条路径完成后自动切换下一条；全部完成后原地控位等待 60 秒（1 分钟）开始下一轮循环
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd -P)"

ATTACH_ONLY=false
CLEAN_STALE=false
SKIP_NAV2_CHECK=false
REQUIRE_RTK_FIXED=false
WAIT_FCU_READY=false

FCU_URL="/dev/usv-fcu:921600"
OUTPUT_MODE="mavros_guided_vel"
THRUST_INPUT_MODE="inverse_dynamics"
ENABLE_LIDAR="false"
LIDAR_PORT="/dev/ttyUSB0"
ENABLE_NTRIP="true"
NTRIP_FILE=""
NTRIP_VERSION=""
ENABLE_RVIZ="false"
ENABLE_ROSBAG="true"
ROSBAG_PROFILE="full"
TRIAL_PROFILE="large_lake"
MPPI_BACKEND="cuda"
PERCEPTION_BACKEND="cuda"
WS_PORT="8765"

ROUTES=""
WARMUP_S="30"
WAIT_ORIGIN_S="25"
ROUTE_GAP_S="5"
LOOP_PAUSE_S="60"
ROUTE_TIMEOUT_S="0"
ON_COMPLETE="hold"
SPEED=""
MAX_LOOPS="0"
STOP_ON_FAILURE=false

STALE_PATTERN="mavros_node|odom_tf_bridge_node|fcu_bridge_node|mission_adapter_node|ntrip_rtcm_node|controller_server|planner_server|smoother_server|behavior_server|stamped_velocity_smoother|bt_navigator|waypoint_follower|lifecycle_manager|real_usv\.launch\.py|real_orin\.launch\.py"

usage() {
    cat <<'EOF'
用法: field_large_lake_test.sh [选项]

大湖路径一键循环测试脚本（默认无雷达、自动开启录包、防残留双实例、自动检测并唤醒 Nav2）：
  - 一键启动 real_usv.launch.py（含 NTRIP 与 large_lake 录包）
  - 启动 30 秒后核对定位与 Nav2 active 状态，顺序执行大湖全部 11 条路径:
    B1_fwd -> B1_rev -> B2_fwd -> B2_rev -> B3_fwd -> B3_rev -> B4 -> B5 -> B6 -> B7 -> B8
  - 一条路径完成后自动进入下一条，整轮结束后原地控位等待 60 秒进入下一轮循环

常用现场选项:
  --clean-stale                启动前自动清理后台残留的旧 ROS 2 / MAVROS / Nav2 节点
  --attach                     复用已运行的 ROS 栈，不重新执行 ros2 launch
  --enable-ntrip true|false    是否启用 NTRIP RTK 差分（默认: true；CORS 账号过期时可设为 false）
  --ntrip-file PATH            仓库外 NTRIP 参数 YAML（默认自动探测 /etc/usv_nav2 或 ~/.config/usv_nav2）
  --ntrip-version 1|2          覆盖 NTRIP 协议版本
  --enable-rviz true|false     是否同步打开 RViz2 可视化（默认: false）
  --require-rtk-fixed          起航前等待 RTK 固定解 (fix_type=6) 再注入首条路径
  --wait-fcu-ready             等待操作员在遥控器切 GUIDED/MANUAL 并解锁后再注入首条路径
  --skip-nav2-check            跳过 Nav2 lifecycle_manager 激活检查与自动唤醒

任务与运行选项:
  --routes LIST                自定义路径序列（逗号分隔，例如 B1_fwd,B4,B5；默认全部 11 条大湖路径）
  --warmup SEC                 启动后等待多少秒再注入首条路径（默认: 30）
  --route-gap SEC              相邻两条路径之间的缓冲秒数（默认: 5）
  --loop-pause SEC             整轮完成后等待多少秒开始下一轮循环（默认: 60）
  --route-timeout SEC          单条路径超时秒数（0 表示按路径长度自动估算，默认: 0）
  --max-loops N                最大循环轮次（0 表示无限循环直至 Ctrl-C，默认: 0）
  --on-complete hold|idle      单条路径终点动作（默认: hold 原地控位防漂移）
  --speed MPS                  覆写所有路径默认巡航速度（m/s）
  --stop-on-failure            任意一条路径失败时立刻停止循环（默认记录告警并继续下一条）
  --no-rosbag                  关闭自动 rosbag2 录制（默认开启，前缀 large_lake）
  --rosbag-profile PROFILE     录包档位: full | light | all（默认: full）
  --trial-profile PROFILE      Nav2 试验参数档位: large_lake | lake_trials | real_safe（默认: large_lake；窄航道/靠岸可切 lake_trials）
  --fcu-url URL                飞控串口 URL（默认: /dev/usv-fcu:921600）
  --output-mode MODE           飞控输出模式: mavros_guided_vel | mavros_rc_thrust
  --thrust-input-mode MODE     推力输入模式: inverse_dynamics | mppi_thrust
  --enable-lidar true|false    是否启用 Unitree L1 激光雷达（默认: false）
  --lidar-port DEV             激光雷达串口设备（默认: /dev/ttyUSB0）
  --mppi-backend BACKEND       MPPI 后端: cuda | auto | cpu（默认: cuda）
  --ws-port PORT               WebSocket 任务网关端口（默认: 8765）
  -h, --help                   显示本帮助信息
EOF
}

while (($# > 0)); do
    case "$1" in
        --attach) ATTACH_ONLY=true; shift ;;
        --clean-stale) CLEAN_STALE=true; shift ;;
        --skip-nav2-check) SKIP_NAV2_CHECK=true; shift ;;
        --require-rtk-fixed) REQUIRE_RTK_FIXED=true; shift ;;
        --wait-fcu-ready) WAIT_FCU_READY=true; shift ;;
        --routes) ROUTES="$2"; shift 2 ;;
        --warmup) WARMUP_S="$2"; shift 2 ;;
        --route-gap) ROUTE_GAP_S="$2"; shift 2 ;;
        --loop-pause) LOOP_PAUSE_S="$2"; shift 2 ;;
        --route-timeout) ROUTE_TIMEOUT_S="$2"; shift 2 ;;
        --max-loops) MAX_LOOPS="$2"; shift 2 ;;
        --on-complete) ON_COMPLETE="$2"; shift 2 ;;
        --speed) SPEED="$2"; shift 2 ;;
        --stop-on-failure) STOP_ON_FAILURE=true; shift ;;
        --no-rosbag) ENABLE_ROSBAG="false"; shift ;;
        --rosbag-profile) ROSBAG_PROFILE="$2"; shift 2 ;;
        --trial-profile) TRIAL_PROFILE="$2"; shift 2 ;;
        --fcu-url) FCU_URL="$2"; shift 2 ;;
        --output-mode) OUTPUT_MODE="$2"; shift 2 ;;
        --thrust-input-mode) THRUST_INPUT_MODE="$2"; shift 2 ;;
        --enable-lidar) ENABLE_LIDAR="$2"; shift 2 ;;
        --lidar-port) LIDAR_PORT="$2"; shift 2 ;;
        --enable-ntrip) ENABLE_NTRIP="$2"; shift 2 ;;
        --ntrip-file) NTRIP_FILE="$2"; shift 2 ;;
        --ntrip-version) NTRIP_VERSION="$2"; shift 2 ;;
        --enable-rviz) ENABLE_RVIZ="$2"; shift 2 ;;
        --mppi-backend) MPPI_BACKEND="$2"; shift 2 ;;
        --ws-port) WS_PORT="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
done

find_stale_pids() {
    ps -eo pid=,cmd= | grep -E "${STALE_PATTERN}" | grep -v grep | awk -v self="$$" '$1 != self {print $1}' || true
}

check_or_clean_stale_nodes() {
    local stale_pids
    stale_pids="$(find_stale_pids)"
    if [[ -z "${stale_pids}" ]]; then
        return 0
    fi
    if [[ "${CLEAN_STALE}" == "false" ]]; then
        echo "[FAIL] 检测到后台仍有残留的实船 ROS 2 / MAVROS / Nav2 进程（避免双实例抢串口与 /odom 冲突）：" >&2
        ps -fp "$(echo "${stale_pids}" | tr '\n' ',' | sed 's/,$//')" >&2 || true
        echo "[HINT] 请加 --clean-stale 自动清理后再启动，或加 --attach 复用现有 ROS 栈。" >&2
        exit 1
    fi
    echo "[CLEAN] 正在清理残留进程: $(echo "${stale_pids}" | tr '\n' ' ')"
    # shellcheck disable=SC2086
    kill -INT ${stale_pids} 2>/dev/null || true
    sleep 2
    stale_pids="$(find_stale_pids)"
    if [[ -n "${stale_pids}" ]]; then
        # shellcheck disable=SC2086
        kill -TERM ${stale_pids} 2>/dev/null || true
        sleep 1
    fi
    stale_pids="$(find_stale_pids)"
    if [[ -n "${stale_pids}" ]]; then
        # shellcheck disable=SC2086
        kill -KILL ${stale_pids} 2>/dev/null || true
        sleep 0.5
    fi
    echo "[CLEAN] 残留进程已清理干净。"
}

if [[ -r /etc/default/usv-nav2 ]]; then
    echo "[ENV] 加载 /etc/default/usv-nav2"
    set -a
    # shellcheck disable=SC1091
    source /etc/default/usv-nav2
    set +a
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [[ -f "${REPO_ROOT}/install/local_setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${REPO_ROOT}/install/local_setup.bash"
fi
set -u

if [[ "${ENABLE_NTRIP}" == "true" && -z "${NTRIP_FILE}" ]]; then
    if [[ -r /etc/usv_nav2/ntrip_params.yaml ]]; then
        NTRIP_FILE="/etc/usv_nav2/ntrip_params.yaml"
    elif [[ -r "${HOME}/.config/usv_nav2/ntrip_params.yaml" ]]; then
        NTRIP_FILE="${HOME}/.config/usv_nav2/ntrip_params.yaml"
    elif [[ -z "${USV_NTRIP_HOST:-}" ]]; then
        echo "[WARN] 已启用 NTRIP，但未找到外置 ntrip_params.yaml 且 USV_NTRIP_HOST 未设置（如无需差分可传 --enable-ntrip false）" >&2
    fi
fi

EXPECTED_FCU_MODE="GUIDED"
if [[ "${OUTPUT_MODE}" == "mavros_rc_thrust" ]]; then
    EXPECTED_FCU_MODE="MANUAL"
fi

LAUNCH_PID=""
RUNNER_PID=""
LOG_DIR="${REPO_ROOT}/log/field_trials"
mkdir -p "${LOG_DIR}"
LAUNCH_LOG="${LOG_DIR}/large_lake_$(date +%Y%m%d_%H%M%S).log"

cleanup() {
    trap - EXIT INT TERM
    if [[ -n "${RUNNER_PID}" ]] && kill -0 "${RUNNER_PID}" 2>/dev/null; then
        kill -INT "${RUNNER_PID}" 2>/dev/null || true
        wait "${RUNNER_PID}" 2>/dev/null || true
    fi
    if [[ -n "${LAUNCH_PID}" ]]; then
        if kill -0 "${LAUNCH_PID}" 2>/dev/null || kill -0 -- "-${LAUNCH_PID}" 2>/dev/null; then
            echo "[SHUTDOWN] 正在优雅停止实船 ROS 2 进程组与录包节点 (PGID=${LAUNCH_PID})..."
            kill -INT -- "-${LAUNCH_PID}" 2>/dev/null || kill -INT "${LAUNCH_PID}" 2>/dev/null || true
            for _ in $(seq 1 30); do
                if ! kill -0 -- "-${LAUNCH_PID}" 2>/dev/null; then
                    break
                fi
                sleep 0.5
            done
            if kill -0 -- "-${LAUNCH_PID}" 2>/dev/null; then
                kill -TERM -- "-${LAUNCH_PID}" 2>/dev/null || true
                sleep 1
            fi
            if kill -0 -- "-${LAUNCH_PID}" 2>/dev/null; then
                kill -KILL -- "-${LAUNCH_PID}" 2>/dev/null || true
            fi
        fi
        wait "${LAUNCH_PID}" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

if [[ "${ATTACH_ONLY}" == "false" ]]; then
    check_or_clean_stale_nodes
    launch_args=(
        "fcu_url:=${FCU_URL}"
        "output_mode:=${OUTPUT_MODE}"
        "thrust_input_mode:=${THRUST_INPUT_MODE}"
        "enable_lidar:=${ENABLE_LIDAR}"
        "lidar_port:=${LIDAR_PORT}"
        "enable_ntrip:=${ENABLE_NTRIP}"
        "enable_rviz:=${ENABLE_RVIZ}"
        "enable_rosbag:=${ENABLE_ROSBAG}"
        "rosbag_prefix:=large_lake"
        "rosbag_profile:=${ROSBAG_PROFILE}"
        "trial_profile:=${TRIAL_PROFILE}"
        "mppi_backend:=${MPPI_BACKEND}"
        "perception_backend:=${PERCEPTION_BACKEND}"
        "ws_port:=${WS_PORT}"
    )
    if [[ -n "${NTRIP_FILE}" ]]; then
        launch_args+=("ntrip_params_file:=${NTRIP_FILE}")
    fi
    if [[ -n "${NTRIP_VERSION}" ]]; then
        launch_args+=("ntrip_version:=${NTRIP_VERSION}")
    fi

    echo "[START] [大湖测试] 正在启动 real_usv.launch.py（档位=${TRIAL_PROFILE}, 雷达=${ENABLE_LIDAR}, NTRIP=${ENABLE_NTRIP}, RViz=${ENABLE_RVIZ}, 录包=${ENABLE_ROSBAG}, 日志=${LAUNCH_LOG}）..."
    echo "[HINT] 请确认飞控已在遥控端切至 ${EXPECTED_FCU_MODE} 模式并完成安全解锁。"
    setsid ros2 launch usv_nav2_bringup real_usv.launch.py "${launch_args[@]}" >"${LAUNCH_LOG}" 2>&1 &
    LAUNCH_PID=$!

    sleep 2
    if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
        echo "[FAIL] real_usv.launch.py 启动失败！最近 40 行日志:" >&2
        tail -n 40 "${LAUNCH_LOG}" >&2 || true
        exit 1
    fi
fi

runner_args=(
    "--lake" "large"
    "--url" "ws://127.0.0.1:${WS_PORT}/ws/mission"
    "--warmup-s" "${WARMUP_S}"
    "--wait-origin-s" "${WAIT_ORIGIN_S}"
    "--route-gap-s" "${ROUTE_GAP_S}"
    "--loop-pause-s" "${LOOP_PAUSE_S}"
    "--route-timeout-s" "${ROUTE_TIMEOUT_S}"
    "--on-complete" "${ON_COMPLETE}"
    "--max-loops" "${MAX_LOOPS}"
    "--expected-fcu-mode" "${EXPECTED_FCU_MODE}"
)
if [[ -n "${ROUTES}" ]]; then
    runner_args+=("--routes" "${ROUTES}")
fi
if [[ -n "${SPEED}" ]]; then
    runner_args+=("--speed" "${SPEED}")
fi
if [[ "${STOP_ON_FAILURE}" == "true" ]]; then
    runner_args+=("--stop-on-failure")
fi
if [[ "${REQUIRE_RTK_FIXED}" == "true" ]]; then
    runner_args+=("--require-rtk-fixed")
fi
if [[ "${WAIT_FCU_READY}" == "true" ]]; then
    runner_args+=("--wait-fcu-ready")
fi
if [[ "${ATTACH_ONLY}" == "false" && "${SKIP_NAV2_CHECK}" == "false" ]]; then
    runner_args+=("--ensure-nav2-active")
fi

python3 "${SCRIPT_DIR}/field_trial_runner.py" run "${runner_args[@]}" &
RUNNER_PID=$!

while kill -0 "${RUNNER_PID}" 2>/dev/null; do
    if [[ -n "${LAUNCH_PID}" ]] && ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
        echo "[FAIL] 实船 ROS 2 栈意外退出！中止大湖路径测试，最近 40 行日志:" >&2
        tail -n 40 "${LAUNCH_LOG}" >&2 || true
        kill -INT "${RUNNER_PID}" 2>/dev/null || true
        wait "${RUNNER_PID}" 2>/dev/null || true
        exit 1
    fi
    sleep 1
done

set +e
wait "${RUNNER_PID}"
RC=$?
set -e
RUNNER_PID=""
exit "${RC}"
