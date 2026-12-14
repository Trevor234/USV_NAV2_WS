#!/usr/bin/env bash
# Stop ROS/project processes and terminal sessions without needing a ROS setup.
set -eo pipefail
USV_STOP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec /usr/bin/python3 "$USV_STOP_ROOT/src/usv_navigation/usv_navigation/stop_all.py" "$@"
