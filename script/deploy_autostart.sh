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
(($# == 0)) || { echo "usage: deploy_autostart.sh (no arguments)" >&2; exit 2; }
services=(bxi-rl-controller.service ros_elf_launch.service)
mode="${BXI_AUTOSTART_MODE:-deploy}"
[[ "$mode" =~ ^(deploy|prepare|start)$ ]] || { echo 'mode must be deploy, prepare or start' >&2; exit 1; }

if [[ "$mode" != start ]]; then
    for service in "${services[@]}"; do
        config="$script_dir/$service"
        [[ -f "$config" ]] || { echo "missing service file: $config" >&2; exit 1; }
        SYSTEMD_UNIT_PATH=/usr/lib/systemd/system:/lib/systemd/system systemd-analyze --generators=no verify "$config"
    done
    sudo -v
    backup="$(sudo mktemp -d /var/backups/ros-elf-launch.XXXXXX)"
    unit_dirs=(/etc/systemd/system /run/systemd/system /usr/local/lib/systemd/system /usr/lib/systemd/system /lib/systemd/system)
    for service in "${services[@]}"; do
        config="$script_dir/$service"
        for unit_dir in "${unit_dirs[@]}"; do
            for old_config in "$unit_dir/$service" "$unit_dir/$service.d" "$unit_dir/$service.wants" "$unit_dir/$service.requires"; do
                if [[ -e "$old_config" || -L "$old_config" ]]; then
                    sudo mkdir -p "$backup$unit_dir"
                    sudo cp -a -- "$old_config" "$backup$unit_dir/"
                fi
            done
        done
        if systemctl is-active --quiet "$service" || systemctl cat "$service" &>/dev/null; then
            if ! sudo timeout 30s systemctl stop "$service"; then
                echo "service stop failed ($service); sending SIGKILL" >&2
                sudo systemctl kill -s SIGKILL "$service" || true
                sudo systemctl reset-failed "$service" || true
                if systemctl is-active --quiet "$service"; then
                    echo "service remains active after SIGKILL: $service" >&2
                    exit 1
                fi
            fi
            sudo systemctl disable "$service"
        fi
        for unit_dir in "${unit_dirs[@]}"; do
            sudo rm -rf -- "$unit_dir/$service" "$unit_dir/$service.d" "$unit_dir/$service.wants" "$unit_dir/$service.requires"
        done
        sudo install -m 0644 "$config" "/etc/systemd/system/$service"
    done
    echo "previous service configuration retained at $backup"
    sudo systemctl daemon-reload
fi
[[ "$mode" != prepare ]] || exit 0
root=/opt/bxi/bxi_rl_controller_ros2_example
test -x "$root/lib/bxi_example_py_elf3/bxi_rl_manager"
test -x "$root/script/bxi_rl_controller_start.sh"
test -x "$root/script/ros_elf_launch_start.sh"
sudo systemctl daemon-reload
for service in "${services[@]}"; do
    systemctl cat "$service" >/dev/null
    sudo systemctl enable "$service"
    systemctl is-enabled --quiet "$service"
    load_state="$(systemctl show --property=LoadState --value "$service")"
    [[ "$load_state" == loaded ]] || { echo "service failed to load ($service): $load_state" >&2; exit 1; }
    sudo systemctl reset-failed "$service"
    if ! sudo systemctl restart "$service" ||
        ! timeout 30s bash -c 'until systemctl is-active --quiet "$1"; do sleep 1; done' _ "$service" ||
        ! bash -c 'sleep 3; systemctl is-active --quiet "$1"' _ "$service"; then
        sudo systemctl status "$service" --no-pager || true
        sudo journalctl -u "$service" -n 80 --no-pager || true
        exit 1
    fi
done
