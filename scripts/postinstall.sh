#!/usr/bin/env bash
# bxi_rl_controller_ros2_example 标准 OTA 后置安装钩子（委托根目录 deploy_environment.sh）
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP="/var/lib/bxi_ota/bxi_rl_controller_ros2_example.postinstall.version"
PENDING_MARKER="/var/lib/bxi_ota/postinstall.pending.bxi_rl_controller_ros2_example"

if [ ! -x "${ROOT}/deploy_environment.sh" ]; then
    echo "[Sys] bxi_rl_controller_ros2_example 缺少 deploy_environment.sh" >&2
    exit 1
fi

if [ "$#" -gt 0 ]; then
    bash "${ROOT}/deploy_environment.sh" "$@"
else
    bash "${ROOT}/deploy_environment.sh" --python /usr/bin/python3
fi

unit=bxi-rl-controller.service
launch_unit=ros_elf_launch.service
test -x "${ROOT}/lib/bxi_rl_framework/bxi_rl_manager"
test -x "${ROOT}/script/bxi_rl_controller_start.sh"
test -x "${ROOT}/script/ros_elf_launch_start.sh"
if command -v systemctl >/dev/null 2>&1; then
    launch_should_enable=0
    if [ -f "${ROOT}/script/$launch_unit" ]; then
        if [ ! -e "/etc/systemd/system/$launch_unit" ] || systemctl is-enabled --quiet "$launch_unit" 2>/dev/null; then
            launch_should_enable=1
        fi
        install -m 0644 "${ROOT}/script/$launch_unit" "/etc/systemd/system/$launch_unit"
    fi
    install -m 0644 "${ROOT}/script/$unit" "/etc/systemd/system/$unit"
    systemctl daemon-reload
    systemctl enable "$unit"
    systemctl is-enabled --quiet "$unit"
    if [ "${launch_should_enable}" -eq 1 ]; then
        systemctl enable "$launch_unit"
        systemctl is-enabled --quiet "$launch_unit"
    fi
fi

sync
if [ -r "${ROOT}/.version" ]; then
    install -d -m 0755 "$(dirname "${STAMP}")"
    tr -d '[:space:]' < "${ROOT}/.version" > "${STAMP}"
    printf '\n' >> "${STAMP}"
fi
rm -f "${PENDING_MARKER}"
sync
echo "[Sys] bxi_rl_controller_ros2_example postinstall 执行完成 root=${ROOT}"
