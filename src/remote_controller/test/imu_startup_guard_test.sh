#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "$0")" && pwd)
guard_script="$script_dir/../scripts/start_imu_if_owned.sh"
fixture=$(mktemp -d)
trap 'rm -rf -- "$fixture"' EXIT
export IMU_GUARD_FIXTURE="$fixture"
export HARDWARE_NODE=/hardware_elf3
export PATH="$fixture/bin:$PATH"
mkdir -p "$fixture/bin" "$fixture/share/bxi_imu/modules" \
  "$fixture/lib/bxi_imu" "$fixture/lib/remote_controller"
ln -s /bin/false "$fixture/lib/bxi_imu/imu_node"

cat > "$fixture/bin/ros2" <<'MOCK'
#!/usr/bin/env bash
printf '%s\n' "$*" >> "$IMU_GUARD_FIXTURE/calls"
case "$*" in
  'pkg prefix bxi_imu'|'pkg prefix remote_controller')
    printf '%s\n' "$IMU_GUARD_FIXTURE"
    ;;
  'node list --no-daemon')
    printf '%s\n' /hardware_elf3
    # A timed-out CLI can print a matching name before it hangs.
    if [[ $IMU_GUARD_DISCOVERY == hang ]]; then
      trap '' TERM
      exec sleep 60
    fi
    ;;
  *) exit 2 ;;
esac
MOCK
cat > "$fixture/lib/remote_controller/imu_publisher_guard" <<'MOCK'
#!/usr/bin/env bash
printf '%s\n' publisher-guard >> "$IMU_GUARD_FIXTURE/calls"
exit 10
MOCK
chmod +x "$fixture/bin/ros2" "$fixture/lib/remote_controller/imu_publisher_guard"

IMU_GUARD_DISCOVERY=ready timeout 15s bash "$guard_script" "$fixture/ready.log" 2>&1 | cat
expected=$(printf '%s\n' 'pkg prefix bxi_imu' 'pkg prefix remote_controller' 'node list --no-daemon' publisher-guard)
test "$(cat "$fixture/calls")" = "$expected"

: > "$fixture/calls"
status=0
IMU_GUARD_DISCOVERY=hang timeout 15s bash "$guard_script" "$fixture/hang.log" 2>&1 | cat || status=$?
test "$status" -eq 1
grep -Fq '/hardware_elf3 did not appear within 10s' "$fixture/hang.log"
if grep -Eq '^(publisher-guard|param get|launch)' "$fixture/calls"; then
  exit 1
fi
