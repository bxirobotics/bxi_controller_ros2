#!/usr/bin/env bash
# bxi_rl_controller_ros2_example OTA 升级后健康检查脚本
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f "${ROOT}/setup.bash" ]; then
    echo "[Sys] bxi_rl_controller_ros2_example 健康检查失败: 缺少 setup.bash" >&2
    exit 1
fi
unit=bxi-rl-controller.service
test -x "${ROOT}/lib/bxi_rl_framework/bxi_rl_manager"
test -x "${ROOT}/script/bxi_rl_controller_start.sh"
cmp "${ROOT}/script/$unit" "/etc/systemd/system/$unit"
systemctl is-enabled --quiet "$unit"
if [ -x "${ROOT}/deploy_environment.sh" ]; then
    bash "${ROOT}/deploy_environment.sh" --python /usr/bin/python3 --check
fi

echo "[Sys] bxi_rl_controller_ros2_example 安装完整性检查通过"
