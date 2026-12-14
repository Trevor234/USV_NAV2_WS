#!/usr/bin/env bash
# USB receiver and NTRIP commissioning on this Jetson.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
config="${XDG_CONFIG_HOME:-$HOME/.config}/usv-rtk982/ntrip.yaml"
case "${1:-receiver}" in
    configure) exec /usr/bin/python3 "$root/deploy/configure_rtk982.py" "$config" ;;
    receiver|ntrip|status) ;;
    *) echo '用法: ./rtk982.sh {receiver|configure|ntrip|status}' >&2; exit 2 ;;
esac
source /opt/ros/jazzy/setup.bash
source "$root/install/my_gps_driver/share/my_gps_driver/local_setup.bash"
export ROS_DOMAIN_ID="${RTK982_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
case "${1:-receiver}" in
    receiver) exec ros2 run my_gps_driver rtk982_usb --ros-args -r __ns:=/rtk982 -r __node:=receiver ;;
    status) exec ros2 topic echo /rtk982/status std_msgs/msg/String --field data ;;
    ntrip)
        if [[ ! -s "$config" ]]; then
            /usr/bin/python3 "$root/deploy/configure_rtk982.py" "$config"
        fi
        export NTRIP_CLIENT_DEBUG=false
        exec ros2 run ntrip_client ntrip_ros.py --ros-args -r __ns:=/rtk982 \
            --params-file "$config" -r nmea:=gga -r fix:=unused_fix
        ;;
esac
