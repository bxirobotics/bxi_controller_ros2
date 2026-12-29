#!/usr/bin/env bash
set -euo pipefail

script_name="${BASH_SOURCE[0]##*/}"
printf '[进入脚本] %s\n' "$script_name" >&2
trap '
    script_status=$?
    printf "[离开脚本] %s (退出码=%s)\n" "$script_name" "$script_status" >&2
    exit "$script_status"
' EXIT

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
(($# == 0)) || { echo "usage: deploy_device_links.sh (no arguments)" >&2; exit 2; }
[[ "$(uname -s)" == Linux ]] || { echo 'device links require Linux' >&2; exit 1; }
for command_name in sudo install udevadm flock systemctl timeout; do
    command -v "$command_name" >/dev/null || { echo "missing $command_name" >&2; exit 1; }
done
for name in bxi-battle-dragon-link udev/70-bxi-remote.rules; do
    [[ -f "$script_dir/$name" ]] || { echo "missing $script_dir/$name" >&2; exit 1; }
done

sudo install -d -m 0755 /usr/local/lib/bxi/udev /etc/bxi/udev/rules.d
sudo install -m 0755 "$script_dir/bxi-battle-dragon-link" /usr/local/lib/bxi/udev/bxi-battle-dragon-link
sudo rm -f /usr/local/bin/bxi-battle-dragon-link
sudo install -m 0644 "$script_dir/udev/70-bxi-remote.rules" /etc/bxi/udev/rules.d/70-bxi-remote.rules

# 若硬件底座包已安装，一并同步 IMU/BMS 规则与服务（单一真源位于 bxi_ros2_pkg）
hw_udev_dir="/opt/bxi/bxi_ros2_pkg/deploy/udev"
if [[ -d "$hw_udev_dir" ]]; then
    for helper in bxi-imu-link bxi-bat-link bxi-udev-sync.sh; do
        [[ -f "$hw_udev_dir/$helper" ]] && sudo install -m 0755 "$hw_udev_dir/$helper" "/usr/local/lib/bxi/udev/$helper"
    done
    sudo rm -f /usr/local/bin/bxi-imu-link
    for rule in 70-bxi-imu.rules 70-bxi-bat.rules; do
        [[ -f "$hw_udev_dir/$rule" ]] && sudo install -m 0644 "$hw_udev_dir/$rule" "/etc/bxi/udev/rules.d/$rule"
    done
    if [[ -f /opt/bxi/bxi_ros2_pkg/deploy/systemd/bxi-imu-link.service ]]; then
        sudo install -m 0644 /opt/bxi/bxi_ros2_pkg/deploy/systemd/bxi-imu-link.service /etc/systemd/system/
    fi
fi

if [[ -e /etc/udev/rules.d/bxi-dev.rules || -L /etc/udev/rules.d/bxi-dev.rules ]]; then
    backup="$(sudo mktemp -d /var/backups/bxi-udev.XXXXXX)"
    sudo mv -- /etc/udev/rules.d/bxi-dev.rules "$backup/"
    echo "previous device rules retained at $backup/bxi-dev.rules"
fi

depth_camera_udev="$script_dir/../src/bxi_depth_camera/tools/install_udev_rules.sh"
if [[ -f "$depth_camera_udev" ]]; then
    bash "$depth_camera_udev"
fi

if [[ -x /usr/local/lib/bxi/udev/bxi-udev-sync.sh ]]; then
    sudo /usr/local/lib/bxi/udev/bxi-udev-sync.sh --force
else
    for src in /etc/bxi/udev/rules.d/*.rules; do
        [[ -f "$src" ]] || continue
        sudo ln -sfn "$src" "/etc/udev/rules.d/$(basename "$src")"
    done
    sudo udevadm control --reload-rules
    sudo timeout 20s udevadm trigger --subsystem-match=tty --subsystem-match=input --subsystem-match=usb --action=change
    sudo timeout 20s udevadm settle
fi

sudo /usr/local/lib/bxi/udev/bxi-battle-dragon-link scan || true
sudo systemctl daemon-reload
if [[ -f /etc/systemd/system/bxi-imu-link.service ]]; then
    sudo systemctl enable bxi-imu-link.service
    sudo systemctl restart bxi-imu-link.service
fi
