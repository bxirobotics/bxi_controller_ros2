#!/usr/bin/env bash
# Stop only the RL controller worker processes. Resident systemd services
# (hardware_elf3, bxi_imu, bxi_bms, bxi-voice, bxi-rl-controller) stay running continuously.
set -u

control_pattern='[b]xi_example_py_elf3_demo|[b]xi_example_py_elf3_mjlab'

log_info() { printf '%s [INFO] [Sys] %s\n' "$(date '+%Y-%m-%d %H:%M:%S.%3N')" "$*"; }
log_error() { printf '%s [ERROR] [Sys] %s\n' "$(date '+%Y-%m-%d %H:%M:%S.%3N')" "$*" >&2; }

if [ "${BXI_STOP_SKIP_SERVICE:-0}" != "1" ] && command -v ros2 >/dev/null 2>&1; then
  log_info "尝试通过常驻 RL 服务优雅停止 service=/rl/runtime/set_active"
  if result="$(timeout 25s ros2 service call /rl/runtime/set_active std_srvs/srv/SetBool "{data: false}")"; then
    if [[ "$result" != *"SetBool_Response(success=True,"* ]]; then
      log_error '管理器未确认停机成功'
      exit 1
    fi
    pgrep -f "$control_pattern" >/dev/null
    if [[ $? == 1 ]]; then
      log_info 'RL 控制器已通过常驻服务优雅停止，常驻服务保持运行'
      exit 0
    fi
  fi
fi

wait_group() {
  local pattern="$1" attempts="$2" i status
  for ((i=0; i<attempts; i++)); do
    pgrep -f "$pattern" >/dev/null
    status=$?
    [ "$status" -eq 1 ] && return 0
    [ "$status" -eq 0 ] || return 2
    sleep 0.1
  done
  pgrep -f "$pattern" >/dev/null
  [ "$?" -eq 1 ]
}

stop_group() {
  local name="$1" pattern="$2"
  log_info "正在停止 RL 控制器 target=$name"
  pkill -SIGINT -f "$pattern" || true
  wait_group "$pattern" 20 && return 0
  pkill -SIGTERM -f "$pattern" || true
  wait_group "$pattern" 10 && return 0
  pkill -SIGKILL -f "$pattern" || true
  wait_group "$pattern" 10
}

if ! stop_group 'rl_controller' "$control_pattern"; then
  log_error 'RL 控制器停止失败，进程仍残留 target=rl_controller'
  exit 1
fi
log_info 'RL 控制器已停止，常驻硬件/IMU/BMS/语音服务保持运行'
exit 0
