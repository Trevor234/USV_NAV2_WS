#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")/.." && pwd -P)
case ${1:-} in
    -h|--help) exec /usr/bin/python3 "$root/scripts/bench_orin.py" "$root" "$@" ;;
esac

if [[ ! -r /opt/ros/jazzy/setup.bash || ! -r $root/install/local_setup.bash ]]; then
    printf '需要 ROS Jazzy 和工作空间 install/local_setup.bash。请先构建工作空间。\n' >&2
    exit 1
fi
# ROS/colcon setup hooks can read unset variables.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$root/install/local_setup.bash"
exec /usr/bin/python3 "$root/scripts/bench_orin.py" "$root" "$@"
