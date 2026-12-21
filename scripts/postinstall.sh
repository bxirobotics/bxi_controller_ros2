#!/usr/bin/env bash
# bxi_rl_controller_ros2_example 标准 OTA 后置安装钩子（委托根目录 deploy_environment.sh）
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP="/var/lib/bxi_ota/bxi_rl_controller_ros2_example.postinstall.version"
PENDING_MARKER="/var/lib/bxi_ota/postinstall.pending.bxi_rl_controller_ros2_example"
LOCK_TIMEOUT_SEC="${BXI_APT_LOCK_TIMEOUT_SEC:-600}"
APT_OPTS=(
    -o "DPkg::Lock::Timeout=${LOCK_TIMEOUT_SEC}"
    -o "Acquire::Retries=3"
    -o "Acquire::http::Timeout=30"
    -o "Acquire::https::Timeout=30"
    -o "Acquire::Languages=none"
    -o "Acquire::ForceIPv4=true"
)

package_is_installed() {
    [ "$(dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null)" = "installed" ]
}

if [ "$(id -u)" -eq 0 ] && command -v dpkg-query >/dev/null 2>&1; then
    APT_PACKAGES=(
        python3-pip
        libopencv-core4.5d
        libopencv-imgproc4.5d
        libopencv-imgcodecs4.5d
        libopencv-calib3d4.5d
        libgl1
        libglib2.0-0
        libgomp1
        libusb-1.0-0
        libyaml-cpp0.7
    )
    # 若包内未内置 librealsense2.so，则必须安装系统/ROS V4L2 后端运行库。
    if ! compgen -G "${ROOT}/lib/librealsense2.so*" >/dev/null 2>&1; then
        APT_PACKAGES+=(ros-humble-librealsense2)
    fi

    missing=()
    for pkg in "${APT_PACKAGES[@]}"; do
        if ! package_is_installed "$pkg"; then
            missing+=("$pkg")
        fi
    done

    if [ "${#missing[@]}" -gt 0 ]; then
        if command -v systemctl >/dev/null 2>&1; then
            for bg_unit in apt-daily.service apt-daily-upgrade.service; do
                if systemctl is-active --quiet "$bg_unit" 2>/dev/null; then
                    echo "[Sys] 请求停止占用锁的系统后台自动更新 unit=${bg_unit}"
                    systemctl stop "$bg_unit" 2>/dev/null || true
                fi
            done
        fi
        export DEBIAN_FRONTEND=noninteractive
        if [ -n "$(dpkg --audit 2>/dev/null)" ]; then
            dpkg --configure -a || true
        fi
        echo "[Sys] 安装缺失的系统运行依赖: ${missing[*]}"
        apt-get "${APT_OPTS[@]}" update \
            || echo "[Sys] WARN: apt-get update 失败，尝试用本地索引安装依赖" >&2
        apt-get "${APT_OPTS[@]}" install -y --no-install-recommends "${missing[@]}"
    fi

    # 幂等同步深度相机 Orbbec / RealSense udev 规则（仅当规则缺失或变更时刷新）。
    VENDOR_DIR="${ROOT}/share/bxi_depth_camera/vendor"
    if [ -d /etc/udev/rules.d ] && [ -d "${VENDOR_DIR}" ]; then
        udev_changed=0
        for rule_rel in \
            "orbbec_sdk_v2/99-obsensor-libusb.rules" \
            "realsense2/60-librealsense2-udev-rules.rules" \
            "realsense2/60-librealsense2-mipi-udev-rules.rules"; do
            rule_src="${VENDOR_DIR}/${rule_rel}"
            [ -f "${rule_src}" ] || continue
            rule_dst="/etc/udev/rules.d/$(basename "${rule_src}")"
            if [ ! -f "${rule_dst}" ] || ! cmp -s "${rule_src}" "${rule_dst}"; then
                install -m 0644 "${rule_src}" "${rule_dst}"
                udev_changed=1
            fi
        done
        if [ "${udev_changed}" -eq 1 ] && command -v udevadm >/dev/null 2>&1 && [ -S /run/udev/control ]; then
            udevadm control --reload-rules || true
        fi
    fi
fi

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
camera_unit=bxi-camera.service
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
    if [ -f "${ROOT}/script/$camera_unit" ] && [ -f "/etc/systemd/system/$camera_unit" ]; then
        install -m 0644 "${ROOT}/script/$camera_unit" "/etc/systemd/system/$camera_unit"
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
