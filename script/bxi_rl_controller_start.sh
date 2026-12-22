#!/usr/bin/env bash
set -euo pipefail

if [ -r /etc/bxi/log_helper.sh ]; then
    # shellcheck disable=SC1091
    source /etc/bxi/log_helper.sh
    bxi_setup_log control bxi_rl_manager rl
else
    LOG_DATE="$(date +%Y-%m-%d)"
    LOG_TIME="$(date +%H-%M-%S)"
    LOG_DIR="/var/log/bxi_log/${LOG_DATE}/control"
    ROS_DIR="/var/log/bxi_log/${LOG_DATE}/ros"
    if mkdir -p "$LOG_DIR" "$ROS_DIR" 2>/dev/null && [ -w "$LOG_DIR" ]; then
        ln -sfn "$LOG_DATE" /var/log/bxi_log/current 2>/dev/null || true
        export ROS_LOG_DIR="$ROS_DIR"
        if [ -z "${RCUTILS_CONSOLE_OUTPUT_FORMAT:-}" ]; then
            export RCUTILS_CONSOLE_OUTPUT_FORMAT='{date_time_with_ms} [{severity}] [{name}] {message}'
        fi
        export RCUTILS_COLORIZED_OUTPUT="${RCUTILS_COLORIZED_OUTPUT:-0}"
        LOG_FILE="${LOG_DIR}/bxi_rl_manager_${LOG_TIME}_rl.log"
        touch "$LOG_FILE" 2>/dev/null && chmod 0644 "$LOG_FILE" 2>/dev/null || true
        exec > >(tee -a "$LOG_FILE") 2>&1
    fi
fi

printf '%s [INFO] [Sys] 启动常驻 RL 生命周期管理服务 node=bxi_rl_manager\n' "$(date '+%Y-%m-%d %H:%M:%S.%3N')"

OPT_ROOT="${BXI_OPT_ROOT:-/opt/bxi}"
set +u
source /opt/ros/humble/setup.bash
source "${OPT_ROOT}/bxi_ros2_pkg/setup.bash"
source "${OPT_ROOT}/bxi_rl_controller_ros2_example/setup.bash"
if [ -r /etc/bxi/rt_pinning.env ]; then
    set -a
    # shellcheck disable=SC1091
    source /etc/bxi/rt_pinning.env
    set +a
fi
set -u

exec "${OPT_ROOT}/bxi_rl_controller_ros2_example/lib/bxi_rl_framework/bxi_rl_manager"
