#!/usr/bin/env bash
# Water-reflection data collection lives in its independent ROS workspace.
set -eo pipefail
exec /home/jetson/water_detect/scripts/collect_on_water.sh "$@"
