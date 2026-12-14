#!/usr/bin/env bash
# Real LiDAR bench test. Synthetic navigation data never reaches FC UART.
set -eo pipefail
BENCH_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bench_pid_file="$BENCH_PROJECT_DIR/.usv_logs/bench_navigation.pid"
bench_log_file="$BENCH_PROJECT_DIR/.usv_logs/bench_navigation.latest"
bench_pid=""
if [[ -f "$bench_pid_file" ]]; then
    read -r bench_pid < "$bench_pid_file"
fi
bench_running() {
    [[ "$bench_pid" =~ ^[0-9]+$ ]] || return 1
    kill -0 "$bench_pid" 2>/dev/null || return 1
    [[ "$(ps -p "$bench_pid" -o args=)" == *"bench_navigation.launch.py"* ]]
}
case "${1:-status}" in
    start|start-fixed)
        if bench_running; then
            echo "Bench navigation already running: PID $bench_pid"
            exit 0
        fi
        if [[ ! -e /dev/unilidar-l1 ]]; then
            echo "LiDAR missing: /dev/unilidar-l1" >&2
            exit 1
        fi
        if fuser /dev/unilidar-l1 >/dev/null 2>&1; then
            echo "LiDAR is already in use; stop its existing driver first." >&2
            exit 1
        fi
        source "$BENCH_PROJECT_DIR/bench_env.sh"
        mkdir -p "$BENCH_PROJECT_DIR/.usv_logs"
        bench_log="$BENCH_PROJECT_DIR/.usv_logs/bench_navigation_$(date +%Y%m%d_%H%M%S).log"
        bench_launch=bench_navigation.launch.py
        if [[ "$1" == start-fixed ]]; then
            bench_launch=fixed_origin_bench_navigation.launch.py
        fi
        setsid ros2 launch my_mapping_launcher "$bench_launch" \
            > "$bench_log" 2>&1 < /dev/null &
        bench_pid=$!
        printf '%s\n' "$bench_pid" > "$bench_pid_file"
        printf '%s\n' "$bench_log" > "$bench_log_file"
        echo "Bench navigation started: PID $bench_pid, ROS_DOMAIN_ID=194"
        echo "Log: $bench_log"
        ;;
    stop)
        if bench_running; then
            kill -INT -- "-$bench_pid"
            echo "Stop requested for bench process group $bench_pid"
        else
            echo "Bench navigation is not running"
        fi
        ;;
    status)
        if bench_running; then
            echo "Bench navigation running: PID $bench_pid, ROS_DOMAIN_ID=194"
        else
            echo "Bench navigation is not running"
        fi
        if [[ -f "$bench_log_file" ]]; then
            echo "Log: $(cat "$bench_log_file")"
        fi
        ;;
    *)
        echo "Usage: $0 {start|start-fixed|stop|status}" >&2
        exit 2
        ;;
esac
