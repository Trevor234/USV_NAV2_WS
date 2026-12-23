#!/bin/bash
# Offline calibration uses only NumPy, SciPy and PyYAML. ROS is needed for capture.
set -eo pipefail
root="$(dirname -- "$(realpath -- "$0")")"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
for arg in "$@"; do
    if [[ "$arg" == --listen || "$arg" == --start-driver ]]; then
        export USV_NAV2_DOMAIN="${USV_NAV2_DOMAIN:-${ROS_DOMAIN_ID:-0}}"
        source "$root/real_boat_env.sh"
        break
    fi
done
exec /usr/bin/python3 -B "$root/scripts/tools/calibrate_lidar.py" "$@"
