#!/usr/bin/env bash
set -euo pipefail

module_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
kernel_release="$(uname -r)"
module_release="$(modinfo -F vermagic "$module_dir/xsens_mt.ko")"
if [[ "${module_release%% *}" != "$kernel_release" ]]; then
    echo "内核版本已变化，请先重新编译驱动。" >&2
    exit 1
fi
if [[ "$EUID" -ne 0 ]]; then
    echo "请执行：sudo bash $module_dir/install.sh" >&2
    exit 1
fi

install -D -m 0644 "$module_dir/xsens_mt.ko" "/lib/modules/$kernel_release/extra/xsens_mt.ko"
depmod -a "$kernel_release"
modprobe xsens_mt
udevadm settle
echo "驱动已安装并加载；设备匹配信息可使其在后续插入时自动加载。"
echo "Xsens 串口："
found=0
for tty_path in /sys/class/tty/ttyUSB*; do
    [[ -e "$tty_path" ]] || continue
    driver_path="$(readlink -f "$tty_path/device/driver")"
    if [[ "${driver_path##*/}" == xsens_mt ]]; then
        ls -l "/dev/${tty_path##*/}"
        found=1
    fi
done
if [[ "$found" -eq 0 ]]; then
    echo "驱动已加载，但未发现 Xsens 串口。请重新插拔 IMU 后执行："
    echo "ls -l /dev/serial/by-id/"
    echo "sudo dmesg | tail -40"
else
    ls -l /dev/serial/by-id/ 2>/dev/null || true
fi
