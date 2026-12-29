#!/usr/bin/env bash
# 按主机架构（x86_64 vs aarch64/RK3588）配置全核高性能模式、清理省电/中断漂移守护，
# 并生成 /etc/bxi/rt_pinning.env 实时核心绑定配置。
set -euo pipefail

DRY_RUN=false
APPLY_GRUB=false
ARCH_OVERRIDE=""
NPROC_OVERRIDE=""

usage() {
    cat <<'EOF'
Usage: deploy_rt_performance.sh [OPTIONS]

Configure architecture-specific real-time CPU pinning (/etc/bxi/rt_pinning.env),
lock all CPU cores to the performance governor (cleaning up legacy partial
cpu-performance.service and disabling powersave/irqbalance daemons), and install
RT scheduling limits.

Options:
  --arch <x86_64|aarch64>  Override detected architecture (for testing)
  --nproc <N>              Override detected CPU count (for testing)
  --dry-run                Print generated config without modifying the system
  --apply-grub             Also update x86_64 GRUB isolcpus=2-5,8 (requires reboot)
  -h, --help               Show this help message
EOF
}

while (($# > 0)); do
    case "$1" in
        --arch)
            ARCH_OVERRIDE="${2:?--arch requires a value}"
            shift 2
            ;;
        --nproc)
            NPROC_OVERRIDE="${2:?--nproc requires a value}"
            shift 2
            ;;
        --dry-run)
            DRY_RUN=true
            shift
            ;;
        --apply-grub)
            APPLY_GRUB=true
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "error: unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

ARCH="${ARCH_OVERRIDE:-$(uname -m)}"
NCPU="${NPROC_OVERRIDE:-$(nproc 2>/dev/null || echo 1)}"

generate_rt_pinning_env() {
    case "$ARCH" in
        x86_64|amd64)
            if (( NCPU >= 12 )); then
                cat <<'ENV'
# BXI ELF3 (x86_64 >=12-core, e.g. i7-1360P 16-thread) Hard-RT Pinning Config
# P-Core 1: CPU 2 (RL 50Hz FIFO/90; SMT sibling CPU 3 idle)
# P-Core 2: CPU 4 (hardware_elf3 1kHz FIFO/85 + mlock; SMT sibling CPU 5 idle)
# E-Core 4: CPU 8 (hardware_elf3 PCIe CAN-FD RX busy-poll exclusive, no SMT)
# E-Core 5: CPU 9 (bxi_imu FIFO/80 + bxi_elf3_fast_io C++ 0-GIL bridge)
BXI_RL_CONTROL_CPU=2
BXI_HW_CONTROL_CPU=4
BXI_HW_CONTROL_RT_PRIO=85
BXI_HW_MLOCK=1
BXI_PCI_RX_CPU=8
BXI_FAST_IO=1
BXI_FAST_IO_CPU=9
BXI_IMU_CPU=9
BXI_IMU_RT_PRIO=80
ENV
            else
                cat <<'ENV'
# BXI ELF3 (x86_64 <12-core fallback) RT Config
BXI_HW_CONTROL_RT_PRIO=85
BXI_HW_MLOCK=1
BXI_FAST_IO=1
BXI_IMU_RT_PRIO=80
ENV
            fi
            ;;
        aarch64|arm64)
            if (( NCPU >= 8 )); then
                cat <<'ENV'
# BXI ELF3 (ARM64 8-core RK3588: 4x A55 CPU 0-3 + 4x A76 CPU 4-7) Hard-RT Pinning Config
# Cluster 0 (A55): CPU 0-1 IRQ/gateway/misc, CPU 2 PCIe RX exclusive, CPU 3 bxi-imu FIFO/80 + fast_io
# Cluster 1 (A76): CPU 4-5 RL 50Hz & inference pool (FIFO/90)
# Cluster 2 (A76): CPU 6 reserved idle, CPU 7 hardware_elf3 1kHz loop (FIFO/85 + mlock)
BXI_RL_CONTROL_CPU=4,5
BXI_HW_CONTROL_CPU=7
BXI_HW_CONTROL_RT_PRIO=85
BXI_HW_MLOCK=1
BXI_PCI_RX_CPU=2
BXI_FAST_IO=1
BXI_FAST_IO_CPU=3
BXI_IMU_CPU=3
BXI_IMU_RT_PRIO=80
ENV
            else
                cat <<'ENV'
# BXI ELF3 (ARM64 <8-core fallback) RT Config
BXI_HW_CONTROL_RT_PRIO=85
BXI_HW_MLOCK=1
BXI_FAST_IO=1
BXI_IMU_RT_PRIO=80
ENV
            fi
            ;;
        *)
            cat <<'ENV'
# BXI ELF3 (generic architecture fallback) RT Config
BXI_HW_CONTROL_RT_PRIO=85
BXI_HW_MLOCK=1
BXI_FAST_IO=1
ENV
            ;;
    esac
}

generate_cpu_perf_script() {
    case "$ARCH" in
        x86_64|amd64)
            cat <<'SCRIPT'
#!/usr/bin/env bash
set -e
# Lock all CPU cores to performance governor & disable powersave EPP
for gov in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
    [ -w "$gov" ] && echo performance > "$gov" 2>/dev/null || true
done
for epp in /sys/devices/system/cpu/cpu*/cpufreq/energy_performance_preference; do
    [ -w "$epp" ] && echo performance > "$epp" 2>/dev/null || true
done
# Intel P-State: keep turbo enabled and minimum perf high to avoid frequency dips
[ -w /sys/devices/system/cpu/intel_pstate/no_turbo ] && echo 0 > /sys/devices/system/cpu/intel_pstate/no_turbo 2>/dev/null || true
[ -w /sys/devices/system/cpu/intel_pstate/min_perf_pct ] && echo 85 > /sys/devices/system/cpu/intel_pstate/min_perf_pct 2>/dev/null || true
[ -w /sys/devices/system/cpu/intel_pstate/max_perf_pct ] && echo 100 > /sys/devices/system/cpu/intel_pstate/max_perf_pct 2>/dev/null || true

# Move any movable IRQs (e.g. iwlwifi MSI-X queues) off isolated CPUs 2-5,8
if [ "$(nproc)" -ge 12 ]; then
    for d in /proc/irq/[0-9]*; do
        eff=$(cat "$d/effective_affinity_list" 2>/dev/null || true)
        case "$eff" in
            2|3|4|5|8) echo 0-1,10-15 > "$d/smp_affinity_list" 2>/dev/null || true ;;
        esac
    done
fi
exit 0
SCRIPT
            ;;
        aarch64|arm64)
            cat <<'SCRIPT'
#!/usr/bin/env bash
set -e
# Lock all ARM64/RK3588 CPU policies to performance governor at max frequency
for p in /sys/devices/system/cpu/cpufreq/policy*; do
    [ -w "$p/scaling_governor" ] && echo performance > "$p/scaling_governor" 2>/dev/null || true
    if [ -r "$p/scaling_max_freq" ] && [ -w "$p/scaling_min_freq" ]; then
        max_f=$(cat "$p/scaling_max_freq" 2>/dev/null || true)
        [ -n "$max_f" ] && echo "$max_f" > "$p/scaling_min_freq" 2>/dev/null || true
    fi
done
# Pin eth0 IRQ to CPU 1 on 8-core RK3588 so CPU 2 stays physically exclusive for PCIe RX
if [ "$(nproc)" -ge 8 ]; then
    for irq in $(awk '/eth0/{gsub(":","",$1); print $1}' /proc/interrupts 2>/dev/null || true); do
        [ -w "/proc/irq/$irq/smp_affinity_list" ] && echo 1 > "/proc/irq/$irq/smp_affinity_list" 2>/dev/null || true
    done
fi
exit 0
SCRIPT
            ;;
        *)
            cat <<'SCRIPT'
#!/usr/bin/env bash
set -e
for gov in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
    [ -w "$gov" ] && echo performance > "$gov" 2>/dev/null || true
done
exit 0
SCRIPT
            ;;
    esac
}

generate_cpu_perf_unit() {
    cat <<'UNIT'
[Unit]
Description=BXI All-Core CPU Performance Governor & RT IRQ Hygiene (no powersave)
# Headless systems can wait indefinitely for Plymouth in multi-user.target.
After=basic.target
JobTimeoutSec=60s

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/bxi-cpu-performance.sh
TimeoutStartSec=20s
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
UNIT
}

if [[ "$DRY_RUN" == true ]]; then
    echo "=== [dry-run] arch=$ARCH ncpu=$NCPU ==="
    echo "--- /etc/bxi/rt_pinning.env ---"
    generate_rt_pinning_env
    echo "--- /usr/local/sbin/bxi-cpu-performance.sh ---"
    generate_cpu_perf_script
    echo "--- /etc/systemd/system/cpu-performance.service ---"
    generate_cpu_perf_unit
    exit 0
fi

SUDO=()
if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
    SUDO=(sudo)
fi

# The deployment entry points use sudo -S and replace the command's stdin.
config_stage=$(mktemp -d)
trap 'rm -rf -- "$config_stage"' EXIT

printf '[Sys] 配置分架构实时绑核与全核高性能模式 arch=%s ncpu=%s\n' "$ARCH" "$NCPU"

# 1. Clean up powersave & IRQ-drifting daemons
for svc in power-profiles-daemon irqbalance ondemand; do
    if systemctl list-unit-files "${svc}.service" 2>/dev/null | grep -q "^${svc}.service"; then
        if [[ "$svc" == "power-profiles-daemon" ]] && command -v powerprofilesctl >/dev/null 2>&1; then
            "${SUDO[@]}" powerprofilesctl set performance 2>/dev/null || true
        fi
        "${SUDO[@]}" systemctl stop "${svc}.service" 2>/dev/null || true
        "${SUDO[@]}" systemctl disable "${svc}.service" 2>/dev/null || true
        "${SUDO[@]}" systemctl mask "${svc}.service" 2>/dev/null || true
    fi
done

# 2. Write /etc/bxi/rt_pinning.env & interactive shell profile hook
"${SUDO[@]}" mkdir -p /etc/bxi
generate_rt_pinning_env > "$config_stage/rt_pinning.env"
"${SUDO[@]}" install -m 0644 "$config_stage/rt_pinning.env" /etc/bxi/rt_pinning.env

cat > "$config_stage/bxi_rt_pinning.sh" <<'PROF'
if [ -r /etc/bxi/rt_pinning.env ]; then
    set -a
    . /etc/bxi/rt_pinning.env
    set +a
fi
PROF
"${SUDO[@]}" install -m 0644 "$config_stage/bxi_rt_pinning.sh" /etc/profile.d/bxi_rt_pinning.sh

# 3. Install /usr/local/sbin/bxi-cpu-performance.sh & replace legacy partial cpu-performance.service
generate_cpu_perf_script > "$config_stage/bxi-cpu-performance.sh"
"${SUDO[@]}" install -m 0755 "$config_stage/bxi-cpu-performance.sh" /usr/local/sbin/bxi-cpu-performance.sh

generate_cpu_perf_unit > "$config_stage/cpu-performance.service"
"${SUDO[@]}" install -m 0644 "$config_stage/cpu-performance.service" /etc/systemd/system/cpu-performance.service

# 4. Install RT scheduling limits
cat > "$config_stage/99-bxi-rt.conf" <<'LIMITS'
root soft rtprio 99
root hard rtprio 99
root soft memlock unlimited
root hard memlock unlimited
bxi  soft rtprio 99
bxi  hard rtprio 99
bxi  soft memlock unlimited
bxi  hard memlock unlimited
LIMITS
"${SUDO[@]}" install -m 0644 "$config_stage/99-bxi-rt.conf" /etc/security/limits.d/99-bxi-rt.conf

"${SUDO[@]}" systemctl daemon-reload
"${SUDO[@]}" systemctl enable cpu-performance.service
echo '[Sys] 正在启动 cpu-performance.service（含排队限时 60 秒）'
# Keep a client-side deadline in case systemd itself stops responding.
"${SUDO[@]}" timeout -k 5s 65s systemctl restart cpu-performance.service || {
    status=$?
    printf '[Sys] cpu-performance.service 启动失败或超时（退出码=%s）\n' "$status" >&2
    timeout -k 1s 5s systemctl list-jobs --before --no-pager >&2 || true
    timeout -k 1s 5s systemctl status cpu-performance.service --no-pager >&2 || true
    exit "$status"
}

# 5. Optional x86_64 GRUB core isolation (kept opt-in so remote deploys stay reboot-safe)
if [[ "$APPLY_GRUB" == true && ( "$ARCH" == x86_64 || "$ARCH" == amd64 ) && "$NCPU" -ge 12 && -f /etc/default/grub ]]; then
    if [[ ! -f /etc/default/grub.bak_bxi_rt ]]; then
        "${SUDO[@]}" cp -a /etc/default/grub /etc/default/grub.bak_bxi_rt
    fi
    NEW_CMDLINE='quiet splash isolcpus=domain,managed_irq,2-5,8 nohz_full=2-5,8 rcu_nocbs=2-5,8 irqaffinity=0-1,10-15 processor.max_cstate=2 intel_idle.max_cstate=2 video=HDMI-A-1:1920x1080@60e'
    "${SUDO[@]}" sed -i "s|^GRUB_CMDLINE_LINUX_DEFAULT=.*|GRUB_CMDLINE_LINUX_DEFAULT=\"${NEW_CMDLINE}\"|" /etc/default/grub
    "${SUDO[@]}" update-grub
    printf '[Sys] 已更新 x86_64 GRUB 隔离核参数 (isolcpus=2-5,8)，重启后生效\n'
fi

printf '[Sys] 分架构实时性能配置完成 arch=%s ncpu=%s\n' "$ARCH" "$NCPU"
