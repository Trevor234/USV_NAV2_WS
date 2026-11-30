#!/usr/bin/env bash
set -eo pipefail

usage() { printf 'Usage: %s [--list | release_id]\n' "$0"; }
if [[ $# == 1 && ( $1 == --help || $1 == -h ) ]]; then usage; exit 0; fi
if (( $# > 1 )); then usage >&2; exit 2; fi

assets=$(cd -- "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")" && pwd -P)
# shellcheck source=scripts/deploy/release_common.sh
source "$assets/release_common.sh"

if [[ ${1:-} == --list ]]; then
    if [[ ! -e $release_root && ! -L $release_root ]]; then
        printf '暂无发布目录。\n'
        exit 0
    fi
    [[ -d $release_root && ! -L $release_root ]] || die "发布目录无效：$release_root"
    current=$(current_release)
    shopt -s nullglob
    for directory in "$release_root"/*/; do
        id=$(basename -- "$directory")
        state=未核验
        if verified_release "$id"; then state=已核验; fi
        if [[ $id == "$current" ]]; then state=当前; fi
        printf '%s\t%s\n' "$id" "$state"
    done
    exit 0
fi

lock_releases
current=$(current_release)
if (( $# )); then
    target=$1
else
    [[ -n $current && -r $release_root/$current/.previous-release ]] ||
        die '当前版本没有可回滚的前序记录。'
    IFS= read -r target < "$release_root/$current/.previous-release"
    [[ -n $target ]] || die '当前版本没有前序版本。'
fi
[[ $target != "$current" ]] || die "已在运行所选发布目录：$target"
activate_release "$target"
printf '已原子切换 %s -> %s/%s\n' "$current_link" "$release_root" "$target"
