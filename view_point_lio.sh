#!/usr/bin/env bash
# Preview only the L1 and Point-LIO, without Nav2 or the flight controller.
set -eo pipefail
cd -- "$(dirname -- "$(realpath -- "$0")")"
source ./real_boat_env.sh
export ROS_DOMAIN_ID=209 PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 "$USV_NAV2_ROOT/scripts/view_point_lio_live.py" "$@"
