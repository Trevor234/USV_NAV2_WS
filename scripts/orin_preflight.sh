#!/usr/bin/env bash
set -o pipefail
shopt -s nullglob
export LC_ALL=C

section() { printf '\n[%s]\n' "$1"; }

show_file() {
    printf '%s\n' "$1"
    if [[ -r $1 ]]; then
        cat -- "$1"
    else
        printf '  unavailable\n'
    fi
}

version() {
    if command -v "$1" >/dev/null; then
        "$1" --version | sed -n '1p'
    else
        printf '%s unavailable\n' "$1"
    fi
}

section Host
printf 'Hostname: %s\nArchitecture: %s\nKernel: %s\n' \
    "$(hostname)" "$(uname -m)" "$(uname -sr)"
show_file /etc/os-release
show_file /etc/nv_tegra_release
if [[ -r /proc/device-tree/model ]]; then
    printf 'Model: '
    tr -d '\000' </proc/device-tree/model
    printf '\n'
else
    printf 'Device tree model unavailable\n'
fi

section 'Power and thermal'
if command -v nvpmodel >/dev/null; then
    nvpmodel -q </dev/null || printf 'WARN: cannot read nvpmodel\n'
else
    printf 'nvpmodel unavailable\n'
fi
zones=(/sys/class/thermal/thermal_zone*)
for zone in "${zones[@]}"; do
    if [[ -r $zone/type && -r $zone/temp ]] && IFS= read -r temperature <"$zone/temp"; then
        printf '%s (%s): %s m°C\n' "${zone##*/}" "$(<"$zone/type")" "$temperature"
    fi
done
if (( ${#zones[@]} == 0 )); then printf 'No thermal zones found\n'; fi

section Toolchain
if [[ -x /usr/local/cuda/bin/nvcc ]]; then
    /usr/local/cuda/bin/nvcc --version
elif command -v nvcc >/dev/null; then
    command -v nvcc
    nvcc --version
else
    printf 'nvcc unavailable\n'
fi
version g++
version cmake

section acados
acados_dir=
for candidate in "${ACADOS_SOURCE_DIR:-}" /opt/acados "${HOME:+$HOME/acados}"; do
    [[ -n $candidate ]] || continue
    if [[ -f $candidate/include/acados_c/ocp_nlp_interface.h &&
        -f $candidate/lib/libacados.so ]]; then
        acados_dir=$candidate
        break
    fi
done
if [[ -n $acados_dir ]]; then
    printf 'ACADOS_SOURCE_DIR: %s\n' "$acados_dir"
    acados_elf=$(file -b -- "$acados_dir/lib/libacados.so")
    printf 'libacados.so: %s\n' "$acados_elf"
    if [[ $(uname -m) == aarch64 && $acados_elf != *'ARM aarch64'* ]]; then
        printf 'WARN: libacados.so is not ARM aarch64 on aarch64 host\n'
    fi
else
    printf 'WARN: acados not found (checked ACADOS_SOURCE_DIR, /opt/acados, $HOME/acados)\n'
fi

section 'ROS and simulation packages'
printf 'Active ROS_DISTRO: %s\n' "${ROS_DISTRO:-unset}"
setups=(/opt/ros/*/setup.bash)
for setup in "${setups[@]}"; do
    distro=${setup%/setup.bash}
    printf 'Installed ROS environment: %s\n' "${distro##*/}"
done
if (( ${#setups[@]} == 0 )); then printf 'No ROS environment found in /opt/ros\n'; fi
if packages=$(dpkg-query -W -f='${db:Status-Status}\t${Package}\t${Version}\n'); then
    printf '%s\n' "$packages" | awk -F '\t' '
        $1 == "installed" && ($2 ~ /^ros-[^-]+-mavros($|-)/ || $2 ~ /^ros-jazzy-nav2-/) {
            print $2, $3
            found = 1
        }
        END {if (!found) print "No installed MAVROS or Jazzy Nav2 components found"}'
    printf '%s\n' "$packages" | awk -F '\t' '
        $1 == "installed" && $2 ~ /^(ros-jazzy-nav2-bringup$|gz-sim|libgz-sim|gazebo|libgazebo|ros-jazzy-(ros-gz|gz-|gazebo|vrx))/ {
            print "WARN: simulation package installed:", $2, $3
            found = 1
        }
        END {if (!found) print "No Gazebo/VRX/nav2_bringup packages found"}'
else
    printf 'WARN: dpkg package inventory unavailable\n'
fi

section 'Serial and dialout'
if getent group dialout >/dev/null; then
    if id -Gn | tr ' ' '\n' | awk '$0 == "dialout" {found=1} END {exit !found}'; then
        printf 'Current session is in dialout\n'
    else
        printf 'WARN: current session is outside dialout\n'
    fi
else
    printf 'WARN: dialout group unavailable\n'
fi
devices=(/dev/ttyTHS* /dev/ttyUSB* /dev/ttyACM* /dev/serial/by-id/*)
if [[ -e /dev/usv-fcu || -L /dev/usv-fcu ]]; then devices+=(/dev/usv-fcu); fi
if [[ -e /dev/usv-lidar || -L /dev/usv-lidar ]]; then devices+=(/dev/usv-lidar); fi
if (( ${#devices[@]} == 0 )); then printf 'No matching serial devices found\n'; fi
for device in "${devices[@]}"; do
    ls -ld -- "$device"
    if [[ -L $device ]]; then ls -ldL -- "$device" 2>/dev/null || :; fi
    read_access=no
    write_access=no
    if [[ -r $device ]]; then read_access=yes; fi
    if [[ -w $device ]]; then write_access=yes; fi
    printf '  current session: read=%s write=%s\n' "$read_access" "$write_access"
done

section 'Memory and filesystems'
free -h
df -h / /home

section 'Existing workspace directory metadata'
legacy=/home/trevor/usv_mpc_ws_scheme_a
if [[ -L $legacy ]]; then
    stat --format='Existing workspace is a symlink, link mtime: %y' -- "$legacy"
elif [[ -d $legacy ]]; then
    stat -L --format='Root directory mtime: %y' -- "$legacy"
    if newest=$(find -H "$legacy" -xdev -type d -printf '%T@\n' | sort -nr | sed -n '1p') &&
        [[ -n $newest ]]; then
        printf 'Latest directory mtime: %s\n' "$(date -d "@$newest" --iso-8601=ns)"
    else
        printf 'WARN: directory mtime inventory incomplete\n'
    fi
else
    printf 'Existing workspace directory absent or inaccessible\n'
fi
