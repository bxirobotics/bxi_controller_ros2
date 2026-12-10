#!/usr/bin/env bash
# Stop only the RL controller processes. Resident systemd services
# (hardware_elf3, bxi_imu, bxi_bms, bxi-voice) stay running continuously.
set -u

control_pattern='[r]os2 launch bxi_example_py_elf3 |[b]xi_example_py_elf3_demo|[b]xi_example_py_elf3_mjlab'

log() { printf '[%(%Y-%m-%dT%H:%M:%S%z)T] [robot stop] %s\n' -1 "$*"; }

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
  log "stopping $name"
  pkill -SIGINT -f "$pattern" || true
  wait_group "$pattern" 20 && return 0
  pkill -SIGTERM -f "$pattern" || true
  wait_group "$pattern" 10 && return 0
  pkill -SIGKILL -f "$pattern" || true
  wait_group "$pattern" 10
}

if ! stop_group 'RL controller' "$control_pattern"; then
  log 'ERROR: RL controller still present; stop failed'
  exit 1
fi
log 'RL controller stopped (resident hardware/IMU/BMS services untouched)'
exit 0
