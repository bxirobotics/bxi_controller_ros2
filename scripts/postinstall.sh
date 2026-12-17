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

sync
if [ -r "${ROOT}/.version" ]; then
    install -d -m 0755 "$(dirname "${STAMP}")"
    tr -d '[:space:]' < "${ROOT}/.version" > "${STAMP}"
    printf '\n' >> "${STAMP}"
fi
rm -f "${PENDING_MARKER}"
sync
echo "[Sys] bxi_rl_controller_ros2_example postinstall 执行完成 root=${ROOT}"
