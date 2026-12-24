#!/usr/bin/env bash
# Build the boot assets used by the FML13V03 StarryOS boot test.
#
# Produces:
#   target/axbuild/fml13v03-starry/initramfs.cpio.gz
#   target/axbuild/fml13v03-starry/fml13v03.dtb
#
# The initramfs is a busybox memory root, because the board's NVMe and eMMC
# controllers have no StarryOS driver yet. Busybox and the musl loader come
# from the managed Alpine rootfs used by the StarryOS QEMU tests. Both assets
# are regenerated on every run: the board and U-Boot runners append kernel
# symbol maps to the configured initramfs in place.
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../../.." && pwd)
case_dir="$repo_root/test-suit/starryos/board/fml13v03/boot"
full_dtb="$repo_root/os/StarryOS/configs/board/fml13v03.dtb"
framebuffer_overlay="$case_dir/fml13v03-framebuffer-overlay.dts"
rootfs=${STARRY_ROOTFS:-"$repo_root/target/axbuild/rootfs/rootfs-riscv64-alpine.img"}
out_dir="$repo_root/target/axbuild/fml13v03-starry"
initramfs="$out_dir/initramfs.cpio.gz"
boot_dtb="$out_dir/fml13v03.dtb"
overlay_dtb="$out_dir/fml13v03-framebuffer-overlay.dtb"

if [ ! -f "$rootfs" ]; then
    (cd "$repo_root" && cargo xtask starry rootfs --arch riscv64)
fi
if [ ! -f "$rootfs" ]; then
    echo "managed StarryOS riscv64 rootfs not found: $rootfs" >&2
    exit 1
fi
if [ ! -f "$full_dtb" ]; then
    echo "board device tree not found: $full_dtb" >&2
    exit 1
fi
if [ ! -f "$framebuffer_overlay" ]; then
    echo "framebuffer overlay not found: $framebuffer_overlay" >&2
    exit 1
fi
command -v dtc >/dev/null || {
    echo "dtc is required to build the FML13V03 framebuffer DTB" >&2
    exit 1
}
command -v fdtoverlay >/dev/null || {
    echo "fdtoverlay is required to build the FML13V03 framebuffer DTB" >&2
    exit 1
}

mkdir -p "$out_dir"

# The boot DTB is the complete board tree. Keep every /memory and
# /reserved-memory node, then apply the framebuffer overlay: it reserves the
# scanout U-Boot leaves at 0xff000000 and describes it as a standard
# simple-framebuffer under /chosen. someboot derives the allocator map from
# this result.
dtc -@ -I dts -O dtb -o "$overlay_dtb" "$framebuffer_overlay"
fdtoverlay -i "$full_dtb" -o "$boot_dtb" "$overlay_dtb"

# Resolve a relative STARRY_ROOTFS before switching to the workspace.
if [[ "$rootfs" != /* ]]; then
    rootfs="$PWD/$rootfs"
fi
cd "$repo_root"
cargo xtask image busybox-initramfs \
    --rootfs "$rootfs" --arch riscv64 --init "$case_dir/init" \
    --output "$initramfs" \
    --applets sh,mount,echo,cat,ls,ps,sleep,uname,dmesg,grep,poweroff,reboot,mkdir
echo "initramfs: $initramfs"
sha256sum "$initramfs"
echo "dtb: $boot_dtb"
sha256sum "$boot_dtb"
