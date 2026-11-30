# shellcheck shell=bash
# Shared by the deployment and rollback entry points.
release_root=/home/trevor/usv_nav2_releases
current_link=/home/trevor/usv_nav2_current

die() { printf '错误：%s\n' "$*" >&2; exit 1; }

valid_release_id() {
    [[ $1 =~ ^[a-zA-Z0-9][a-zA-Z0-9._-]*$ ]]
}

verified_release() {
    valid_release_id "$1" &&
        [[ -d $release_root/$1 && ! -L $release_root/$1 &&
           -f $release_root/$1/.verified && ! -L $release_root/$1/.verified &&
           -r $release_root/$1/install/local_setup.bash ]]
}

lock_releases() {
    [[ -d $release_root && ! -L $release_root ]] || die "发布目录无效：$release_root"
    exec 9<"$release_root"
    flock -x 9
}

current_release() {
    local target id
    if [[ -L $current_link ]]; then
        target=$(realpath -e -- "$current_link") || die "当前软链无法解析：$current_link"
        id=$(basename -- "$target")
        if [[ $target != "$release_root/$id" ]] || ! verified_release "$id"; then
            die "当前软链未指向已核验的发布目录：$current_link"
        fi
        printf '%s\n' "$id"
    elif [[ -e $current_link ]]; then
        die "当前路径必须是软链：$current_link"
    fi
}

activate_release() (
    local id=$1 temporary
    verified_release "$id" || die "发布未通过核验：$id"
    temporary=$(mktemp -d -- "$(dirname -- "$current_link")/.usv-nav2-link.XXXXXX")
    trap 'rm -f -- "$temporary/current"; rmdir -- "$temporary"' EXIT
    ln -s -- "$release_root/$id" "$temporary/current"
    # Both directory entries are in the same filesystem; rename replaces only the symlink.
    mv -Tf -- "$temporary/current" "$current_link"
)
