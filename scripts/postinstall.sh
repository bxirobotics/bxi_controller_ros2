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

is_standalone_compute_board() {
    if [ -f /etc/bxi/network.conf ] && grep -Eq '^[[:space:]]*BXI_NODE_ROLE[[:space:]]*=[[:space:]]*["'\'']?compute["'\'']?[[:space:]]*$' /etc/bxi/network.conf 2>/dev/null; then
        [ ! -d /opt/bxi/bxi_ros2_pkg ] && [ ! -f /etc/systemd/system/bxi-hardware.service ] && return 0
    fi
    [ -f /etc/systemd/system/bxi-board-agent.service ] \
        && [ ! -d /opt/bxi/bxi_ros2_pkg ] \
        && [ ! -f /etc/systemd/system/bxi-hardware.service ]
}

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

sync_bxi_udev_rules() {
    local force_flag="$1"
    shift
    local sync_bin="/usr/local/lib/bxi/udev/bxi-udev-sync.sh"
    if [ -x "${sync_bin}" ]; then
        local args=()
        [ "${force_flag}" -eq 1 ] && args+=(--force)
        local sub
        for sub in "$@"; do
            args+=(--subsystem "${sub}")
        done
        "${sync_bin}" "${args[@]}"
        return 0
    fi
    # 算力板等未安装 bxi_ros2_pkg 的场景：本地幂等软链同步并触发精准子系统重载
    local bxi_dir="/etc/bxi/udev/rules.d"
    local sys_dir="/etc/udev/rules.d"
    [ -d "${sys_dir}" ] || return 0
    local changed="${force_flag}"
    if compgen -G "${sys_dir}/*bxi-dev.rules" >/dev/null 2>&1; then
        rm -f "${sys_dir}"/*bxi-dev.rules
        changed=1
    fi
    local link target src dst
    for link in "${sys_dir}"/*.rules; do
        [ -L "${link}" ] || continue
        target="$(readlink "${link}" 2>/dev/null || true)"
        case "${target}" in
            "${bxi_dir}"/*)
                if [ ! -f "${target}" ]; then
                    rm -f "${link}"
                    changed=1
                fi
                ;;
        esac
    done
    for src in "${bxi_dir}"/*.rules; do
        [ -f "${src}" ] || continue
        dst="${sys_dir}/$(basename "${src}")"
        if [ -L "${dst}" ] && [ "$(readlink "${dst}" 2>/dev/null || true)" = "${src}" ]; then
            continue
        fi
        ln -sfn "${src}" "${dst}"
        changed=1
    done
    if [ "${changed}" -eq 1 ] && command -v udevadm >/dev/null 2>&1 && [ -S /run/udev/control ]; then
        udevadm control --reload-rules
        local sub
        for sub in "$@"; do
            if [ -d "/sys/class/${sub}" ] || [ -d "/sys/bus/${sub}" ]; then
                udevadm trigger --subsystem-match="${sub}" --action=change 2>/dev/null || true
            fi
        done
        if command -v timeout >/dev/null 2>&1; then
            timeout 10s udevadm settle 2>/dev/null || true
        else
            udevadm settle --timeout=10 2>/dev/null || true
        fi
    fi
}

if [ "$(id -u)" -eq 0 ]; then
    VENDOR_DIR="${ROOT}/share/bxi_depth_camera/vendor"
    required_files=()
    if ! is_standalone_compute_board; then
        required_files+=(script/bxi-battle-dragon-link script/udev/70-bxi-remote.rules script/bxi-input-controller.service)
    fi
    camera_rules=()
    if ! is_dual_board_master; then
        camera_rules+=(orbbec_sdk_v2/99-obsensor-libusb.rules realsense2/60-librealsense2-udev-rules.rules)
        if [ "$(uname -m)" = x86_64 ]; then
            camera_rules+=(realsense2/60-librealsense2-mipi-udev-rules.rules)
        fi
        for rule in "${camera_rules[@]}"; do
            required_files+=("share/bxi_depth_camera/vendor/${rule}")
        done
    fi
    for required in "${required_files[@]}"; do
        if [ ! -s "${ROOT}/${required}" ]; then
            echo "[Sys] 缺少运控设备文件 ${required}" >&2
            exit 1
        fi
    done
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

    install -d -m 0755 /etc/udev/rules.d
    UDEV_LIB_DIR="/usr/local/lib/bxi/udev"
    BXI_UDEV_RULES_DIR="/etc/bxi/udev/rules.d"
    install -d -m 0755 "${UDEV_LIB_DIR}" "${BXI_UDEV_RULES_DIR}"
    udev_changed=0
    trigger_subsystems=()

    # 1) 手柄规则与 helper：仅在主控板或单机安装（算力板不接手柄，清理新旧目录残留）
    if is_standalone_compute_board; then
        for stale_rule in 70-bxi-remote.rules 70-bxi-imu.rules 70-bxi-bat.rules; do
            if [ -e "${BXI_UDEV_RULES_DIR}/${stale_rule}" ] || [ -L "${BXI_UDEV_RULES_DIR}/${stale_rule}" ]; then
                rm -f "${BXI_UDEV_RULES_DIR}/${stale_rule}"
                udev_changed=1
            fi
            if [ -e "/etc/udev/rules.d/${stale_rule}" ] || [ -L "/etc/udev/rules.d/${stale_rule}" ]; then
                rm -f "/etc/udev/rules.d/${stale_rule}"
                udev_changed=1
            fi
        done
        rm -f "${UDEV_LIB_DIR}/bxi-battle-dragon-link" /usr/local/bin/bxi-imu-link
    else
        helper_src="${ROOT}/script/bxi-battle-dragon-link"
        helper_dst="${UDEV_LIB_DIR}/bxi-battle-dragon-link"
        if [ ! -x "${helper_dst}" ] || ! cmp -s "${helper_src}" "${helper_dst}"; then
            install -m 0755 "${helper_src}" "${helper_dst}"
            udev_changed=1
        fi
        rule_src="${ROOT}/script/udev/70-bxi-remote.rules"
        rule_dst="${BXI_UDEV_RULES_DIR}/70-bxi-remote.rules"
        if ! cmp -s "${rule_src}" "${rule_dst}"; then
            install -m 0644 "${rule_src}" "${rule_dst}"
            udev_changed=1
        fi
        trigger_subsystems+=(input)
    fi

    # 2) 深度相机厂商规则：单机与算力板安装；双机主控不接深度相机，同步清理新旧目录多余副本
    if is_dual_board_master; then
        for cam_rule in \
            99-obsensor-libusb.rules \
            60-librealsense2-udev-rules.rules \
            60-librealsense2-mipi-udev-rules.rules; do
            if [ -e "${BXI_UDEV_RULES_DIR}/${cam_rule}" ] || [ -L "${BXI_UDEV_RULES_DIR}/${cam_rule}" ]; then
                rm -f "${BXI_UDEV_RULES_DIR}/${cam_rule}"
                udev_changed=1
            fi
            if [ -e "/etc/udev/rules.d/${cam_rule}" ] || [ -L "/etc/udev/rules.d/${cam_rule}" ]; then
                rm -f "/etc/udev/rules.d/${cam_rule}"
                udev_changed=1
            fi
        done
    else
        for rule_rel in "${camera_rules[@]}"; do
            rule_src="${VENDOR_DIR}/${rule_rel}"
            rule_dst="${BXI_UDEV_RULES_DIR}/$(basename "${rule_src}")"
            if [ ! -f "${rule_dst}" ] || ! cmp -s "${rule_src}" "${rule_dst}"; then
                install -m 0644 "${rule_src}" "${rule_dst}"
                udev_changed=1
            fi
        done
        trigger_subsystems+=(usb video4linux hidraw iio)
    fi

    if [ "${#trigger_subsystems[@]}" -gt 0 ]; then
        sync_bxi_udev_rules "${udev_changed}" "${trigger_subsystems[@]}"
    else
        sync_bxi_udev_rules "${udev_changed}"
    fi
    for rule_rel in "${camera_rules[@]}"; do
        cmp "${VENDOR_DIR}/${rule_rel}" "/etc/udev/rules.d/${rule_rel##*/}"
    done
    rm -f /usr/local/bin/bxi-battle-dragon-link
    if ! is_standalone_compute_board; then
        cmp "${ROOT}/script/udev/70-bxi-remote.rules" /etc/udev/rules.d/70-bxi-remote.rules
        "${UDEV_LIB_DIR}/bxi-battle-dragon-link" scan || true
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

unit=bxi-rl-manager.service
launch_unit=bxi-input-controller.service
camera_unit=bxi-camera.service
test -x "${ROOT}/lib/bxi_rl_framework/bxi_rl_manager"
test -x "${ROOT}/script/bxi_rl_manager_start.sh"
test -x "${ROOT}/script/bxi_input_controller_start.sh"
if command -v systemctl >/dev/null 2>&1; then
    if is_standalone_compute_board; then
        # 算力板仅部署深度相机服务，幂等清理历史通用镜像残留的主控运控/手柄/串口单元
        for stale_unit in "$unit" "$launch_unit" bxi-imu-link.service; do
            if [ -e "/etc/systemd/system/$stale_unit" ] || systemctl is-enabled --quiet "$stale_unit" 2>/dev/null || systemctl is-active --quiet "$stale_unit" 2>/dev/null; then
                systemctl disable --now "$stale_unit" >/dev/null 2>&1 || true
                rm -f "/etc/systemd/system/$stale_unit"
            fi
        done
        if [ -f "${ROOT}/script/$camera_unit" ]; then
            install -m 0644 "${ROOT}/script/$camera_unit" "/etc/systemd/system/$camera_unit"
        fi
        systemctl daemon-reload
        systemctl reset-failed >/dev/null 2>&1 || true
        if [ -f "/etc/systemd/system/$camera_unit" ]; then
            systemctl enable "$camera_unit"
            systemctl is-enabled --quiet "$camera_unit"
        fi
    else
        launch_should_enable=0
        camera_should_enable=0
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
        if [ "${launch_should_enable}" -eq 1 ]; then
            systemctl enable "$launch_unit"
            systemctl is-enabled --quiet "$launch_unit"
        fi
        if [ "${camera_should_enable}" -eq 1 ]; then
            systemctl enable "$camera_unit"
            systemctl is-enabled --quiet "$camera_unit"
        fi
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
