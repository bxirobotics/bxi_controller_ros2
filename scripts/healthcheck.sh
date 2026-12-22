#!/usr/bin/env bash
# bxi_rl_controller_ros2_example OTA 静态产物与环境检查（ELF ldd 由安装器统一校验）
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [ ! -f "${ROOT}/setup.bash" ]; then
    echo "[Sys] bxi_rl_controller_ros2_example 健康检查失败: 缺少 setup.bash" >&2
    exit 1
fi
unit=bxi-rl-controller.service
launch_unit=ros_elf_launch.service
camera_unit=bxi-camera.service
test -x "${ROOT}/lib/bxi_rl_framework/bxi_rl_manager"
test -x "${ROOT}/script/bxi_rl_controller_start.sh"
test -x "${ROOT}/script/ros_elf_launch_start.sh"
if command -v systemctl >/dev/null 2>&1; then
    cmp "${ROOT}/script/$unit" "/etc/systemd/system/$unit"
    systemctl is-enabled --quiet "$unit"
    if [ -f "${ROOT}/script/$launch_unit" ] && [ -f "/etc/systemd/system/$launch_unit" ]; then
        cmp "${ROOT}/script/$launch_unit" "/etc/systemd/system/$launch_unit"
    fi
    if [ -f "${ROOT}/script/$camera_unit" ] && [ -f "/etc/systemd/system/$camera_unit" ]; then
        cmp "${ROOT}/script/$camera_unit" "/etc/systemd/system/$camera_unit"
    fi
fi
if [ -x "${ROOT}/deploy_environment.sh" ]; then
    bash "${ROOT}/deploy_environment.sh" --python /usr/bin/python3 --check
fi
if [ -z "${BXI_UNIFIED_INSTALLER:-}" ]; then
    ( set +u; [ -f /opt/ros/humble/setup.bash ] && . /opt/ros/humble/setup.bash; [ -f /opt/bxi/bxi_ros2_pkg/setup.bash ] && . /opt/bxi/bxi_ros2_pkg/setup.bash; . "${ROOT}/setup.bash"; set -u
      for bin in "${ROOT}/lib/remote_controller/remote_controller" "${ROOT}/lib/bxi_depth_camera/cameras" "${ROOT}/lib/libbxi_fast_io.so" "${ROOT}/lib/libbxi_depth_camera_core.so"; do
          [ -e "$bin" ] || continue
          if ! out="$(LC_ALL=C ldd "$bin" 2>&1)"; then
              echo "[Sys] bxi_rl_controller_ros2_example 动态库校验失败: $bin" >&2
              printf '%s\n' "$out" >&2
              exit 1
          fi
          if grep -q 'not found' <<<"$out"; then
              echo "[Sys] bxi_rl_controller_ros2_example 存在未解析动态库: $bin" >&2
              grep 'not found' <<<"$out" >&2 || true
              exit 1
          fi
      done )
fi
echo "[Sys] bxi_rl_controller_ros2_example 安装完整性检查通过"
