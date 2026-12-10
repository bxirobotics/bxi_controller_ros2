#!/usr/bin/env bash
set -euo pipefail

if [ -r /etc/bxi/log_helper.sh ]; then
    # shellcheck disable=SC1091
    source /etc/bxi/log_helper.sh
    bxi_setup_log control remote_controller remote
else
    LOG_DATE="$(date +%Y-%m-%d)"
    LOG_TIME="$(date +%H-%M-%S)"
    LOG_DIR="/var/log/bxi_log/${LOG_DATE}/control"
    ROS_DIR="/var/log/bxi_log/${LOG_DATE}/ros"
    if mkdir -p "$LOG_DIR" "$ROS_DIR" 2>/dev/null && [ -w "$LOG_DIR" ]; then
        ln -sfn "$LOG_DATE" /var/log/bxi_log/current 2>/dev/null || true
        export ROS_LOG_DIR="$ROS_DIR"
        LOG_FILE="${LOG_DIR}/remote_controller_${LOG_TIME}_remote.log"
        touch "$LOG_FILE" 2>/dev/null && chmod 0644 "$LOG_FILE" 2>/dev/null || true
        exec > >(tee -a "$LOG_FILE") 2>&1
    fi
fi

set +u
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
source /opt/bxi/bxi_rl_controller_ros2_example/setup.bash
set -u

exec ros2 launch remote_controller remote_controller.launch.py
