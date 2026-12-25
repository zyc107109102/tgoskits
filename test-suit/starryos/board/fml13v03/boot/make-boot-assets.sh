#!/usr/bin/env bash
# Export the boot assets used for manual FML13V03 U-Boot booting.
#
# Usage:
#   test-suit/starryos/board/fml13v03/boot/make-boot-assets.sh [OUT_DIR]
#
# With no OUT_DIR, a fresh temporary directory is created and printed.
# Existing files in OUT_DIR are never overwritten. The init script and applet
# list come from host-initramfs.toml; the DTB is the complete repository tree.
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../../.." && pwd)
case_dir="$repo_root/test-suit/starryos/board/fml13v03/boot"
full_dtb="$repo_root/os/StarryOS/configs/board/fml13v03.dtb"
rootfs=${STARRY_ROOTFS:-"$repo_root/target/axbuild/rootfs/rootfs-riscv64-alpine.img"}

if [ "$#" -gt 1 ]; then
    echo "usage: $0 [OUT_DIR]" >&2
    exit 2
fi

created_out=0
if [ "$#" -eq 1 ]; then
    out_dir=$1
    if [[ "$out_dir" != /* ]]; then
        out_dir="$PWD/$out_dir"
    fi
    if [ -e "$out_dir" ] && [ ! -d "$out_dir" ]; then
        echo "output path is not a directory: $out_dir" >&2
        exit 1
    fi
    if [ ! -d "$out_dir" ]; then
        mkdir -p "$out_dir"
        created_out=1
    fi
else
    out_dir=$(mktemp -d "${TMPDIR:-/tmp}/fml13v03-starry-assets.XXXXXX")
    created_out=1
fi

staging=$(mktemp -d "$out_dir/.staging.XXXXXX")
published_assets=()
asset_exists() {
    local path=$1
    [ -e "$path" ] || [ -L "$path" ]
}
cleanup() {
    local status=$?
    local asset
    if [ "$status" -ne 0 ] && [ "${#published_assets[@]}" -gt 0 ]; then
        for asset in "${published_assets[@]}"; do
            # Only withdraw the link published by this run. A concurrent export
            # may have replaced it with a different inode; it must be kept.
            if [ "$out_dir/$asset" -ef "$staging/$asset" ]; then
                rm -f -- "$out_dir/$asset"
            fi
        done
    fi
    if ! rm -rf -- "$staging"; then
        echo "warning: failed to remove staging directory $staging" >&2
    fi
    if [ "$status" -ne 0 ] && [ "$created_out" -eq 1 ]; then
        rmdir "$out_dir" 2>/dev/null || true
    fi
    exit "$status"
}
trap cleanup EXIT

for asset in fml13v03.dtb initramfs.cpio.gz; do
    if asset_exists "$out_dir/$asset"; then
        echo "refusing to overwrite existing boot asset: $out_dir/$asset" >&2
        exit 1
    fi
done

if [ ! -f "$rootfs" ]; then
    echo "shared StarryOS riscv64 rootfs not found: $rootfs" >&2
    echo "prepare it first: cargo xtask starry rootfs --arch riscv64" >&2
    exit 1
fi
if [ ! -f "$full_dtb" ]; then
    echo "board device tree not found: $full_dtb" >&2
    exit 1
fi

manifest_spec=$(python3 -I - "$case_dir/host-initramfs.toml" <<'PY'
import sys
import tomllib
from pathlib import Path

with open(sys.argv[1], "rb") as handle:
    data = tomllib.load(handle)
busybox = data["busybox"]
init = busybox["init"]
if (
    not isinstance(init, str)
    or not init
    or Path(init).is_absolute()
    or any(part in ("", ".", "..") for part in Path(init).parts)
):
    raise SystemExit("busybox.init must be a normalized relative path")
applets = busybox["applets"]
if (
    not isinstance(applets, list)
    or not applets
    or not all(isinstance(applet, str) and applet for applet in applets)
):
    raise SystemExit("busybox.applets must be a non-empty string list")
print(init)
print(",".join(applets))
PY
)
{ IFS= read -r init_rel; IFS= read -r applets; } <<< "$manifest_spec"
init_path="$case_dir/$init_rel"
if [ ! -f "$init_path" ]; then
    echo "init script not found: $init_path" >&2
    exit 1
fi

# The boot DTB is the complete board tree. Keeping every /memory and
# /reserved-memory node lets someboot derive its RAM map and reservations from
# firmware data instead of a trimmed copy. CPU-local storage is RAM-backed and
# needs no separate alias window on RISC-V.
cp "$full_dtb" "$staging/fml13v03.dtb"

# Resolve a relative STARRY_ROOTFS and OUT_DIR before switching to the workspace.
if [[ "$rootfs" != /* ]]; then
    rootfs="$PWD/$rootfs"
fi
cd "$repo_root"
cargo xtask image busybox-initramfs \
    --rootfs "$rootfs" --arch riscv64 --init "$init_path" \
    --output "$staging/initramfs.cpio.gz" \
    --applets "$applets"

publish_asset() {
    local asset=$1
    if asset_exists "$out_dir/$asset"; then
        echo "refusing to overwrite existing boot asset: $out_dir/$asset" >&2
        return 1
    fi
    # Staging lives on the same filesystem as OUT_DIR, so a hard link publishes
    # the complete file atomically and fails if any file, dangling symlink or
    # directory already occupies the destination.
    if ! ln -T -- "$staging/$asset" "$out_dir/$asset"; then
        echo "failed to publish $out_dir/$asset without overwriting" >&2
        return 1
    fi
    published_assets+=("$asset")
}
publish_asset fml13v03.dtb
publish_asset initramfs.cpio.gz
echo "dtb: $out_dir/fml13v03.dtb"
sha256sum "$out_dir/fml13v03.dtb"
echo "initramfs: $out_dir/initramfs.cpio.gz"
sha256sum "$out_dir/initramfs.cpio.gz"
