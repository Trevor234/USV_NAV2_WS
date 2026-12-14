#!/usr/bin/env bash
# Hardware-free Nav2 -> MPC closed-loop test; never starts MAVROS or a serial driver.
set -eo pipefail
NAV_TEST_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
nav_mpc_setup="$NAV_TEST_ROOT/USV_MCP/usv_mpc_ws/install/nav2_integration/local_setup.bash"
if [[ ! -f "$nav_mpc_setup" ]]; then
    echo "MPC build missing. Build USV_MCP/usv_mpc_ws before running this test." >&2
    exit 2
fi
source "$nav_mpc_setup"
export PYTHONPATH="$NAV_TEST_ROOT/src/usv_navigation:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$HOME/acados/lib:$HOME/.local/lib/python3.12/site-packages/casadi:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID=211
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p "$NAV_TEST_ROOT/.usv_logs"
exec 9> "$NAV_TEST_ROOT/.usv_logs/virtual_navigation.lock"
if ! flock -n 9; then
    echo "Another virtual navigation test is running. Stop it before retrying." >&2
    exit 2
fi
exec /usr/bin/python3 "$NAV_TEST_ROOT/experiments/test_navigation_virtual.py" "$@"
