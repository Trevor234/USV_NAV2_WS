#!/usr/bin/env bash
# Production L1/Point-LIO preview only: no navigation or flight controller.
set -eo pipefail
USV_LIO_VIEW_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$USV_LIO_VIEW_ROOT/real_boat_env.sh"
export ROS_DOMAIN_ID=209
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec /usr/bin/python3 "$USV_LIO_VIEW_ROOT/experiments/view_point_lio_live.py" "$@"
