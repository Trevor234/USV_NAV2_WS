#!/usr/bin/env bash
set -eo pipefail
root="$(dirname -- "$(realpath -- "$0")")"
cd -- "$root"
export PYTHONDONTWRITEBYTECODE=1
case "${1:-}" in
    --help|-h|logs|status|stop) ;;
    *) source "$root/real_boat_env.sh" ;;
esac
if [[ "${1:-}" == ros2 ]]; then
    shift
    exec ros2 "$@"
fi
exec /usr/bin/python3 "$root/scripts/deploy/orin_entry.py" "$@"
