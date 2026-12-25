#!/usr/bin/env bash
set -euo pipefail

if [ -r /etc/bxi/log_helper.sh ]; then
    # shellcheck disable=SC1091
    source /etc/bxi/log_helper.sh
    bxi_setup_log control bxi_input_controller input-controller
else
    LOG_ROOT="${BXI_LOG_ROOT:-/var/log/bxi_log}"
    LOG_DATE="$(date +%Y-%m-%d)"
    LOG_TIME="$(date +%H-%M-%S)"
    LOG_DIR="${LOG_ROOT}/${LOG_DATE}/control"
    ROS_DIR="${LOG_ROOT}/${LOG_DATE}/ros"
    if mkdir -p "$LOG_DIR" "$ROS_DIR" 2>/dev/null && [ -w "$LOG_DIR" ]; then
        ln -sfn "$LOG_DATE" "${LOG_ROOT}/current" 2>/dev/null || true
        export ROS_LOG_DIR="$ROS_DIR"
        if [ -z "${RCUTILS_CONSOLE_OUTPUT_FORMAT:-}" ]; then
            export RCUTILS_CONSOLE_OUTPUT_FORMAT='{date_time_with_ms} [{severity}] [{name}] {message}'
        fi
        export RCUTILS_COLORIZED_OUTPUT="${RCUTILS_COLORIZED_OUTPUT:-0}"
        LOG_FILE="${LOG_DIR}/input-controller_${LOG_TIME}.log"
        if touch "$LOG_FILE" 2>/dev/null; then
            chmod 0644 "$LOG_FILE" 2>/dev/null || true
            export BXI_LOG_FILE="$LOG_FILE"
            exec > >(tee -a "$LOG_FILE") 2>&1
        else
            printf '%s [WARN] [Sys] 无法创建日志文件，降级仅输出到控制台 path=%s\n' "$(date '+%Y-%m-%d %H:%M:%S.%3N')" "$LOG_FILE" >&2
        fi
    else
        printf '%s [WARN] [Sys] 日志目录创建失败或不可写，降级仅输出到控制台 log_dir=%s ros_dir=%s\n' "$(date '+%Y-%m-%d %H:%M:%S.%3N')" "$LOG_DIR" "$ROS_DIR" >&2
    fi
fi

printf '%s [INFO] [Sys] 启动输入控制服务 launch=remote_controller.launch.py\n' "$(date '+%Y-%m-%d %H:%M:%S.%3N')"

set +u
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
source /opt/bxi/bxi_controller_ros2/setup.bash
if [ -r /etc/bxi/rt_pinning.env ]; then
    set -a
    # shellcheck disable=SC1091
    source /etc/bxi/rt_pinning.env
    set +a
fi
set -u

exec ros2 launch remote_controller remote_controller.launch.py
