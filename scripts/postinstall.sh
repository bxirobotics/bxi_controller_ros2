#!/usr/bin/env bash
# bxi_controller_ros2 标准 OTA 后置安装钩子（委托根目录 deploy_environment.sh）
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

for _h in "${BXI_OTA_HOOK_LIB:-}" /usr/lib/bxi/ota_hook.sh /opt/bxi/bxi_rc_ros2/scripts/ota_hook.sh; do
    [ -n "$_h" ] && [ -r "$_h" ] && { . "$_h"; break; }
done
if ! command -v bxi_apt_ensure >/dev/null 2>&1; then
    bxi_apt_ensure() {
        command -v dpkg-query >/dev/null 2>&1 && command -v apt-get >/dev/null 2>&1 || return 0
        local m=() p u; for p in "$@"; do [ "$(dpkg-query -W -f='${db:Status-Status}' "$p" 2>/dev/null)" = installed ] || m+=("$p"); done
        [ "${#m[@]}" -eq 0 ] && return 0
        for u in apt-daily.service apt-daily-upgrade.service; do systemctl stop "$u" 2>/dev/null || true; done
        [ -n "$(dpkg --audit 2>/dev/null)" ] && { dpkg --configure -a || true; }
        DEBIAN_FRONTEND=noninteractive apt-get -o "DPkg::Lock::Timeout=${BXI_APT_LOCK_TIMEOUT_SEC:-600}" -o "Acquire::Retries=3" -o "Acquire::Languages=none" update || true
        DEBIAN_FRONTEND=noninteractive apt-get -o "DPkg::Lock::Timeout=${BXI_APT_LOCK_TIMEOUT_SEC:-600}" -o "Acquire::Retries=3" -o "Acquire::Languages=none" install -y --no-install-recommends "${m[@]}"
    }
    bxi_finalize_postinstall() {
        local s="${BXI_OTA_STATE_DIR:-/var/lib/bxi_ota}"
        sync; [ -r "$2/.version" ] && { install -d -m 0755 "$s" 2>/dev/null && tr -d '[:space:]' < "$2/.version" > "$s/$1.postinstall.version" && printf '\n' >> "$s/$1.postinstall.version"; } || true
        rm -f "$s/postinstall.pending.$1" 2>/dev/null || true; sync
    }
fi

if [ "$(id -u)" -eq 0 ]; then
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
    if ! compgen -G "${ROOT}/lib/librealsense2.so*" >/dev/null 2>&1; then
        APT_PACKAGES+=(ros-humble-librealsense2)
    fi
    bxi_apt_ensure "${APT_PACKAGES[@]}"
    # 现网机器已装旧版 ros-humble-librealsense2（如 2.58）而新版产物链接更高 SONAME（如 2.59）时，
    # bxi_apt_ensure 会因包已安装而跳过；扫描包内深度相机产物，仅当 ldd 检测到 librealsense2.so 缺失时按需升级该包。
    if ! compgen -G "${ROOT}/lib/librealsense2.so*" >/dev/null 2>&1 \
        && command -v ldd >/dev/null 2>&1; then
        _rs_missing=0
        for _rs_bin in "${ROOT}/lib/bxi_depth_camera"/* "${ROOT}/lib"/libbxi_depth_camera*.so*; do
            [ -f "${_rs_bin}" ] && [ ! -L "${_rs_bin}" ] || continue
            _rs_ldd="$(LD_LIBRARY_PATH="${ROOT}/lib:/opt/ros/humble/lib:${LD_LIBRARY_PATH:-}" LC_ALL=C ldd "${_rs_bin}" 2>&1 || true)"
            if grep -qE 'librealsense2\.so[^ ]* => not found' <<<"${_rs_ldd}"; then
                _rs_missing=1
                break
            fi
        done
        if [ "${_rs_missing}" -eq 1 ]; then
            echo "[Sys] 检测到本机 ros-humble-librealsense2 ABI 过旧，按需升级至最新候选版本"
            if command -v bxi_apt_install_list >/dev/null 2>&1; then
                bxi_apt_install_list ros-humble-librealsense2
            else
                DEBIAN_FRONTEND=noninteractive apt-get -o "DPkg::Lock::Timeout=${BXI_APT_LOCK_TIMEOUT_SEC:-600}" -o "Acquire::Retries=3" -o "Acquire::Languages=none" update || true
                DEBIAN_FRONTEND=noninteractive apt-get -o "DPkg::Lock::Timeout=${BXI_APT_LOCK_TIMEOUT_SEC:-600}" -o "Acquire::Retries=3" -o "Acquire::Languages=none" install -y --no-install-recommends ros-humble-librealsense2
            fi
        fi
    fi

    VENDOR_DIR="${ROOT}/share/bxi_depth_camera/vendor"
    if [ -d /etc/udev/rules.d ]; then
        udev_changed=0
        # 清理可能与 70-bxi-imu.rules / 70-bxi-bat.rules 冲突的遗留 bxi-dev.rules
        if compgen -G '/etc/udev/rules.d/*bxi-dev.rules' >/dev/null 2>&1; then
            rm -f /etc/udev/rules.d/*bxi-dev.rules
            udev_changed=1
        fi
        # 幂等同步 BXI 设备热拔插 udev 规则与链接 helper（单一真源）
        for helper_name in bxi-imu-link bxi-battle-dragon-link; do
            helper_src="${ROOT}/script/${helper_name}"
            [ -f "${helper_src}" ] || continue
            install -D -m 0755 "${helper_src}" "/usr/local/bin/${helper_name}"
        done
        for rule_name in 70-bxi-imu.rules 70-bxi-bat.rules 70-bxi-remote.rules; do
            rule_src="${ROOT}/script/udev/${rule_name}"
            [ -f "${rule_src}" ] || continue
            rule_dst="/etc/udev/rules.d/${rule_name}"
            if [ ! -f "${rule_dst}" ] || ! cmp -s "${rule_src}" "${rule_dst}"; then
                install -m 0644 "${rule_src}" "${rule_dst}"
                udev_changed=1
            fi
        done
        if [ -d "${VENDOR_DIR}" ]; then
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
        fi
        if [ "${udev_changed}" -eq 1 ] && command -v udevadm >/dev/null 2>&1 && [ -S /run/udev/control ]; then
            udevadm control --reload-rules || true
        fi
    fi
fi

if [ ! -x "${ROOT}/deploy_environment.sh" ]; then
    echo "[Sys] bxi_controller_ros2 缺少 deploy_environment.sh" >&2
    exit 1
fi
if [ "$#" -gt 0 ]; then
    bash "${ROOT}/deploy_environment.sh" "$@"
else
    bash "${ROOT}/deploy_environment.sh" --python /usr/bin/python3
fi

is_dual_board_master() {
    [ -f /etc/bxi/dual_board ] && return 0
    local peers_file="${BXI_CLUSTER_PEERS_FILE:-/var/lib/bxi/cluster_peers.json}"
    [ -r "$peers_file" ] || return 1
    /usr/bin/python3 - "$peers_file" <<'PY' 2>/dev/null
import json, sys
try:
    peers = (json.load(open(sys.argv[1], 'r', encoding='utf-8')) or {}).get('peers')
    sys.exit(0 if isinstance(peers, dict) and len(peers) > 0 else 1)
except Exception:
    sys.exit(1)
PY
}

unit=bxi-rl-manager.service
launch_unit=bxi-input-controller.service
camera_unit=bxi-camera.service
imu_link_unit=bxi-imu-link.service
test -x "${ROOT}/lib/bxi_rl_framework/bxi_rl_manager"
test -x "${ROOT}/script/bxi_rl_manager_start.sh"
test -x "${ROOT}/script/bxi_input_controller_start.sh"
if command -v systemctl >/dev/null 2>&1; then
    launch_should_enable=0
    camera_should_enable=0
    imu_link_should_enable=0
    if [ -f "${ROOT}/script/$imu_link_unit" ]; then
        install -m 0644 "${ROOT}/script/$imu_link_unit" "/etc/systemd/system/$imu_link_unit"
        imu_link_should_enable=1
    fi
    if [ -f "${ROOT}/script/$launch_unit" ]; then
        if [ ! -e "/etc/systemd/system/$launch_unit" ] || systemctl is-enabled --quiet "$launch_unit" 2>/dev/null; then
            launch_should_enable=1
        fi
        install -m 0644 "${ROOT}/script/$launch_unit" "/etc/systemd/system/$launch_unit"
    fi
    if [ -f "${ROOT}/script/$camera_unit" ]; then
        if is_dual_board_master; then
            if [ -f "/etc/systemd/system/$camera_unit" ]; then
                install -m 0644 "${ROOT}/script/$camera_unit" "/etc/systemd/system/$camera_unit"
                systemctl disable --now "$camera_unit" >/dev/null 2>&1 || true
            fi
        else
            install -m 0644 "${ROOT}/script/$camera_unit" "/etc/systemd/system/$camera_unit"
            camera_should_enable=1
        fi
    fi
    install -m 0644 "${ROOT}/script/$unit" "/etc/systemd/system/$unit"
    systemctl daemon-reload
    systemctl enable "$unit"
    systemctl is-enabled --quiet "$unit"
    if [ "${imu_link_should_enable}" -eq 1 ]; then
        systemctl enable "$imu_link_unit"
        systemctl is-enabled --quiet "$imu_link_unit"
    fi
    if [ "${launch_should_enable}" -eq 1 ]; then
        systemctl enable "$launch_unit"
        systemctl is-enabled --quiet "$launch_unit"
    fi
    if [ "${camera_should_enable}" -eq 1 ]; then
        systemctl enable "$camera_unit"
        systemctl is-enabled --quiet "$camera_unit"
    fi
fi

RL_MANAGER_CONF="${BXI_RL_MANAGER_CONF:-${BXI_DATA_DIR:-/var/lib/bxi}/bxi_rl_manager.conf}"
if [ ! -f "$RL_MANAGER_CONF" ]; then
    install -d -m 0755 "$(dirname "$RL_MANAGER_CONF")"
    printf 'launch=example_demo_hw.launch.py\n' > "$RL_MANAGER_CONF"
    chmod 0644 "$RL_MANAGER_CONF"
fi

rm -f "${BXI_RL_OVERRIDE_FILE:-/run/bxi/rl_override.json}" 2>/dev/null || true
bxi_finalize_postinstall "bxi_controller_ros2" "${ROOT}"
echo "[Sys] bxi_controller_ros2 postinstall 执行完成 root=${ROOT}"
