#!/usr/bin/env bash
# 实船一键启动与全面检查脚本：
# 1. 加载部署环境变量与 ROS 2 / 工作空间环境
# 2. 启动 real_usv.launch.py（或 --attach 连接已运行的 ROS 栈）
# 3. 检查串口权限、ROS 节点、安全参数契约、飞控连接、电池、GPS 原点、NTRIP/RTK 定位、TF/里程计与 WebSocket 网关
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd -P)"

# 默认配置（可通过命令行参数覆写）
ATTACH_ONLY=false
KEEP_RUNNING=false
FCU_URL="/dev/usv-fcu:921600"
OUTPUT_MODE="mavros_guided_vel"
THRUST_INPUT_MODE="inverse_dynamics"
ENABLE_LIDAR="false"
LIDAR_PORT="/dev/ttyUSB0"
ENABLE_NTRIP="true"
NTRIP_FILE=""
NTRIP_VERSION=""
ENABLE_ROSBAG="false"
MPPI_BACKEND="cuda"
PERCEPTION_BACKEND="cuda"
WS_PORT="8765"
STARTUP_WAIT_S="15"
SAMPLE_SECONDS="6"
REQUIRE_RTK_FIXED=false

usage() {
    cat <<'EOF'
用法: field_startup_check.sh [选项]

实船一键启动与全面体检脚本：加载环境变量 -> 拉起 ROS 实船栈 -> 检查飞控/参数/RTK/TF/遥测。

选项:
  --attach                     不启动新 ROS 栈，直接检查当前已运行的实船节点
  --keep-running               检查结束后保持实船 ROS 节点运行（按 Ctrl-C 优雅关闭）
  --fcu-url URL                飞控串口 URL（默认: /dev/usv-fcu:921600）
  --output-mode MODE           飞控输出模式: mavros_guided_vel | mavros_rc_thrust（默认: mavros_guided_vel）
  --thrust-input-mode MODE     推力输入模式: inverse_dynamics | mppi_thrust（默认: inverse_dynamics）
  --enable-lidar true|false    是否启用 Unitree L1 激光雷达（默认: false）
  --lidar-port DEV             激光雷达串口设备（默认: /dev/ttyUSB0）
  --enable-ntrip true|false    是否启用 NTRIP RTK 差分注入（默认: true）
  --ntrip-file PATH            仓库外 NTRIP 参数 YAML（默认自动探测 /etc/usv_nav2 或 ~/.config/usv_nav2）
  --ntrip-version 1|2          覆盖 NTRIP 协议版本
  --enable-rosbag true|false   启动检查期间是否同时录包（默认: false）
  --mppi-backend BACKEND       MPPI 后端: cuda | auto | cpu（默认: cuda）
  --ws-port PORT               WebSocket 任务网关端口（默认: 8765）
  --startup-wait SEC           启动后等待节点就绪的秒数（默认: 15）
  --sample-seconds SEC         实时话题采样时长秒数（默认: 6）
  --require-rtk-fixed          将非 RTK Fixed 降级为 WARN（默认 4/5/6 均提示详情）
  -h, --help                   显示本帮助信息
EOF
}

while (($# > 0)); do
    case "$1" in
        --attach) ATTACH_ONLY=true; shift ;;
        --keep-running) KEEP_RUNNING=true; shift ;;
        --fcu-url) FCU_URL="$2"; shift 2 ;;
        --output-mode) OUTPUT_MODE="$2"; shift 2 ;;
        --thrust-input-mode) THRUST_INPUT_MODE="$2"; shift 2 ;;
        --enable-lidar) ENABLE_LIDAR="$2"; shift 2 ;;
        --lidar-port) LIDAR_PORT="$2"; shift 2 ;;
        --enable-ntrip) ENABLE_NTRIP="$2"; shift 2 ;;
        --ntrip-file) NTRIP_FILE="$2"; shift 2 ;;
        --ntrip-version) NTRIP_VERSION="$2"; shift 2 ;;
        --enable-rosbag) ENABLE_ROSBAG="$2"; shift 2 ;;
        --mppi-backend) MPPI_BACKEND="$2"; shift 2 ;;
        --ws-port) WS_PORT="$2"; shift 2 ;;
        --startup-wait) STARTUP_WAIT_S="$2"; shift 2 ;;
        --sample-seconds) SAMPLE_SECONDS="$2"; shift 2 ;;
        --require-rtk-fixed) REQUIRE_RTK_FIXED=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
done

# 1. 加载部署环境变量（安全凭据仅来自部署环境文件，严禁写死在脚本内）
if [[ -r /etc/default/usv-nav2 ]]; then
    echo "[ENV] 加载 /etc/default/usv-nav2"
    set -a
    # shellcheck disable=SC1091
    source /etc/default/usv-nav2
    set +a
fi

# 加载 ROS 2 Jazzy 与当前工作空间环境（临时关闭 -u 避免 setup 脚本未定义变量报错）
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [[ -f "${REPO_ROOT}/install/local_setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${REPO_ROOT}/install/local_setup.bash"
fi
set -u

# 自动探测仓库外 NTRIP 配置文件
if [[ "${ENABLE_NTRIP}" == "true" && -z "${NTRIP_FILE}" ]]; then
    if [[ -r /etc/usv_nav2/ntrip_params.yaml ]]; then
        NTRIP_FILE="/etc/usv_nav2/ntrip_params.yaml"
    elif [[ -r "${HOME}/.config/usv_nav2/ntrip_params.yaml" ]]; then
        NTRIP_FILE="${HOME}/.config/usv_nav2/ntrip_params.yaml"
    fi
fi

echo "[ENV] REPO_ROOT=${REPO_ROOT}"
echo "[ENV] ROS_DISTRO=${ROS_DISTRO:-unset} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
echo "[ENV] FCU_URL=${FCU_URL} OUTPUT_MODE=${OUTPUT_MODE} ENABLE_LIDAR=${ENABLE_LIDAR} ENABLE_NTRIP=${ENABLE_NTRIP}"
if [[ "${ENABLE_NTRIP}" == "true" ]]; then
    echo "[ENV] NTRIP_FILE=${NTRIP_FILE:-<使用环境变量 USV_NTRIP_*>}"
fi

LAUNCH_PID=""
LOG_DIR="${REPO_ROOT}/log/field_trials"
mkdir -p "${LOG_DIR}"
LAUNCH_LOG="${LOG_DIR}/startup_check_$(date +%Y%m%d_%H%M%S).log"

cleanup() {
    if [[ -n "${LAUNCH_PID}" ]]; then
        if kill -0 "${LAUNCH_PID}" 2>/dev/null || kill -0 -- "-${LAUNCH_PID}" 2>/dev/null; then
            echo "[SHUTDOWN] 正在优雅停止实船 ROS 2 进程组 (PGID=${LAUNCH_PID})..."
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

# 2. 启动实船 ROS 2 栈（除非指定 --attach）
if [[ "${ATTACH_ONLY}" == "false" ]]; then
    launch_args=(
        "fcu_url:=${FCU_URL}"
        "output_mode:=${OUTPUT_MODE}"
        "thrust_input_mode:=${THRUST_INPUT_MODE}"
        "enable_lidar:=${ENABLE_LIDAR}"
        "lidar_port:=${LIDAR_PORT}"
        "enable_ntrip:=${ENABLE_NTRIP}"
        "enable_rosbag:=${ENABLE_ROSBAG}"
        "rosbag_prefix:=preflight"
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

    echo "[START] 正在启动 usv_nav2_bringup/real_usv.launch.py（日志: ${LAUNCH_LOG}）..."
    setsid ros2 launch usv_nav2_bringup real_usv.launch.py "${launch_args[@]}" >"${LAUNCH_LOG}" 2>&1 &
    LAUNCH_PID=$!

    echo "[WAIT] 等待 ${STARTUP_WAIT_S} s 让 MAVROS、Nav2、MPPI、NTRIP 完成启动..."
    for ((i = 1; i <= STARTUP_WAIT_S; i++)); do
        if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
            echo "[FAIL] real_usv.launch.py 启动后提前退出！最近 40 行日志:" >&2
            tail -n 40 "${LAUNCH_LOG}" >&2 || true
            exit 1
        fi
        sleep 1
    done
fi

# 3. 执行全面检查
check_args=(
    "--fcu-url" "${FCU_URL}"
    "--lidar-port" "${LIDAR_PORT}"
    "--ws-port" "${WS_PORT}"
    "--sample-seconds" "${SAMPLE_SECONDS}"
)
if [[ "${ATTACH_ONLY}" == "true" ]]; then
    check_args+=("--ready-timeout" "0")
fi
if [[ "${ENABLE_LIDAR}" == "true" ]]; then
    check_args+=("--enable-lidar")
fi
if [[ "${ENABLE_NTRIP}" == "true" ]]; then
    check_args+=("--enable-ntrip")
fi
if [[ "${REQUIRE_RTK_FIXED}" == "true" ]]; then
    check_args+=("--require-rtk-fixed")
fi

set +e
python3 "${SCRIPT_DIR}/field_trial_runner.py" check "${check_args[@]}"
CHECK_RC=$?
set -e

if [[ "${ATTACH_ONLY}" == "false" ]]; then
    echo "[LOG] 完整启动日志保存在: ${LAUNCH_LOG}"
fi

if [[ "${KEEP_RUNNING}" == "true" && "${ATTACH_ONLY}" == "false" ]]; then
    if ((CHECK_RC != 0)); then
        echo "[WARN] 体检存在 FAIL 项 (rc=${CHECK_RC})，但因指定 --keep-running，ROS 栈将继续运行（按 Ctrl-C 退出）。"
    else
        echo "[READY] 实船 ROS 栈保持运行中，按 Ctrl-C 可优雅关闭。"
    fi
    wait "${LAUNCH_PID}" || true
fi

exit "${CHECK_RC}"
