#!/usr/bin/env bash
# One-command real-boat test startup. Default command: start.
set -eo pipefail
USV_START_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$USV_START_ROOT/real_boat_env.sh"
if [[ "${1:-}" == "ros2" ]]; then
    shift
    exec ros2 "$@"
fi
exec python3 "$USV_START_ROOT/src/usv_navigation/usv_navigation/real_boat_runner.py" "$@"
