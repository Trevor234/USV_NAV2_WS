#!/usr/bin/env bash
# Run a ROS CLI command in the hardware bench environment, domain 194.
set -e
BENCH_CLI_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$BENCH_CLI_ROOT/bench_env.sh"
if [[ $# -eq 0 ]]; then
    echo "Usage: $0 <ROS command>, for example: topic echo /bench/input_status --once" >&2
    exit 2
fi
exec ros2 "$@"
