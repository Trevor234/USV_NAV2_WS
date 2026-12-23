#!/usr/bin/env bash
# The current WebSocket mission profile. Keep the generic launcher defaults intact.
set -eo pipefail
launcher="$(dirname -- "$(realpath -- "$0")")/start_real_boat.sh"
case "${1:-}" in
    start|restart|check) action="$1"; shift ;;
    --help|-h)
        echo '用法  启动实船.sh [start|check|status|logs|stop|restart] [选项]'
        echo '默认接收 JSON 航点，开启建图、动态预测及双 RViz 窗口。'
        echo '使用 --headless 关闭可视化，使用 --dry-run 离线检查。'
        exec "$launcher" --help ;;
    stop|status|logs|ros2) exec "$launcher" "$@" ;;
    *) action=start ;;
esac
exec "$launcher" "$action" --goal-source json --mapping --dynamic-tracker --rviz "$@"
