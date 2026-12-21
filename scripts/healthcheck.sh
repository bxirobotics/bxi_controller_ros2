#!/usr/bin/env bash
# bxi_rl_controller_ros2_example OTA 升级后健康检查脚本
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f "${ROOT}/setup.bash" ]; then
    echo "[Sys] bxi_rl_controller_ros2_example 健康检查失败: 缺少 setup.bash" >&2
    exit 1
fi
unit=bxi-rl-controller.service
launch_unit=ros_elf_launch.service
test -x "${ROOT}/lib/bxi_rl_framework/bxi_rl_manager"
test -x "${ROOT}/script/bxi_rl_controller_start.sh"
test -x "${ROOT}/script/ros_elf_launch_start.sh"
if command -v systemctl >/dev/null 2>&1; then
    cmp "${ROOT}/script/$unit" "/etc/systemd/system/$unit"
    systemctl is-enabled --quiet "$unit"
    if [ -f "${ROOT}/script/$launch_unit" ] && [ -f "/etc/systemd/system/$launch_unit" ]; then
        cmp "${ROOT}/script/$launch_unit" "/etc/systemd/system/$launch_unit"
    fi
fi
if [ -x "${ROOT}/deploy_environment.sh" ]; then
    bash "${ROOT}/deploy_environment.sh" --python /usr/bin/python3 --check
fi

# 动态库完整性检查（拦截缺失 librealsense2 / OpenCV / ROS 运行库的破损升级）
(
    set +u
    [ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
    [ -f /opt/bxi/bxi_ros2_pkg/setup.bash ] && source /opt/bxi/bxi_ros2_pkg/setup.bash
    source "${ROOT}/setup.bash"
    set -u

    check_Targets=(
        "${ROOT}/lib/remote_controller/remote_controller"
        "${ROOT}/lib/bxi_depth_camera/cameras"
        "${ROOT}/lib/libbxi_fast_io.so"
        "${ROOT}/lib/libbxi_depth_camera_core.so"
    )
    shopt -s nullglob
    for py_ext in "${ROOT}"/lib/python3*/site-packages/bxi_rt_native*.so "${ROOT}"/local/lib/python3*/dist-packages/bxi_rt_native*.so; do
        check_Targets+=("$py_ext")
    done
    shopt -u nullglob

    for bin in "${check_Targets[@]}"; do
        [ -e "$bin" ] || continue
        if ! deps="$(LC_ALL=C ldd "$bin" 2>&1)"; then
            printf '[Sys] bxi_rl_controller_ros2_example ldd 检查失败: %s\n%s\n' "$bin" "$deps" >&2
            exit 1
        fi
        if grep -q 'not found' <<<"$deps"; then
            echo "[Sys] bxi_rl_controller_ros2_example 存在未解析动态库: $bin" >&2
            grep 'not found' <<<"$deps" >&2
            exit 1
        fi
    done
)

echo "[Sys] bxi_rl_controller_ros2_example 安装完整性检查通过"
