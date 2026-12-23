#!/usr/bin/env bash
# 一键切换至 ELF3 工厂模式（修改 /var/lib/bxi/rl_controller.conf，不覆盖 bxi_ws 与 systemd unit）
set -euo pipefail

OPT_ROOT="${BXI_OPT_ROOT:-/opt/bxi}"
CONF_FILE="${BXI_RL_CONTROLLER_CONF:-/var/lib/bxi/rl_controller.conf}"
PACKAGE_NAME="bxi_example_py_elf3"
TARGET_LAUNCH="example_factory_hw.launch.py"
LAUNCH_PATH="${OPT_ROOT}/bxi_rl_controller_ros2_example/share/${PACKAGE_NAME}/launch/${TARGET_LAUNCH}"

if [[ ! -f "$LAUNCH_PATH" ]]; then
    echo "[Sys] 错误：未找到工厂模式启动文件: $LAUNCH_PATH" >&2
    echo "[Sys] 请先在源码目录执行 ./build.sh --install 或完成 OTA 升级后再切换。" >&2
    exit 1
fi

run_priv() {
    if [[ "$(id -u)" -eq 0 ]]; then
        "$@"
    else
        sudo "$@"
    fi
}

stop_active_rl_if_needed() {
    if ! systemctl is-active --quiet bxi-rl-controller.service 2>/dev/null; then
        return 0
    fi
    local out="" rc=0
    out="$(
        set +u
        if [[ -r /etc/bxi/dds.env ]]; then
            set -a
            # shellcheck disable=SC1091
            source /etc/bxi/dds.env
            set +a
        fi
        [[ -r /opt/ros/humble/setup.bash ]] && source /opt/ros/humble/setup.bash
        command -v ros2 >/dev/null 2>&1 || exit 0
        timeout 25s ros2 service call /rl/runtime/set_active std_srvs/srv/SetBool "{data: false}" 2>&1
    )" || rc=$?
    if [[ "$rc" -ne 0 ]] || { [[ -n "$out" ]] && ! grep -q "SetBool_Response(success=True," <<<"$out"; }; then
        echo "[Sys] 错误：无法优雅停止运行中的运控（rc=${rc}），拒绝切换模式：${out}" >&2
        return 1
    fi
}

echo "[Sys] 正在切换至【工厂模式】($TARGET_LAUNCH)..."
stop_active_rl_if_needed

conf_dir="$(dirname "$CONF_FILE")"
run_priv install -d -m 0755 "$conf_dir"
tmp_conf="${CONF_FILE}.tmp.$$"
cat <<EOF | run_priv tee "$tmp_conf" >/dev/null
# Managed by switch_test_pro.sh (Factory Mode)
branch=production
package=${PACKAGE_NAME}
launch=${TARGET_LAUNCH}
EOF
run_priv chmod 0644 "$tmp_conf"
run_priv mv -f "$tmp_conf" "$CONF_FILE"

echo "[Sys] 已切换至【工厂模式】($CONF_FILE -> launch=${TARGET_LAUNCH})"
echo "[Sys] 说明：未改动 /home/bxi/bxi_ws 与 ros_elf_launch.service，按手柄 Start 键或 App 启动即可进入工厂模式。"
echo "[Sys] 工厂模式按键：LB+RB+Y 进悬挂测试 | A 全关节行程 | Y 扫频振动 | X 悬挂跑动 | B 自动顺序测试 | LB+RB+B 退出"
echo "[Sys] 地面评测按键：LB+RB+X 自动前后行走 | LT+RT+A CXK 跟踪 | LT+RT+X SONIC06 | LT+RT+Y SONIC11"
