#!/usr/bin/env bash
set -Ee -o pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
cd "$SCRIPT_DIR"

RKNN_TOOLKIT_VERSION="2.3.2"
PYTHON_EXECUTABLE="${PYTHON_EXECUTABLE:-python3}"

INSTALL_TO_OPT=0
INSTALL_TARGET="/opt/bxi/bxi_rl_controller_ros2_example"
INSTALL_VERSION="local-dev"
RESTART_SERVICES=1

usage() {
    cat <<'EOF'
用法: ./build.sh [选项]

默认仅在当前源码目录编译到 ./install（支持增量编译，不改动 /opt/bxi）。

选项:
  --install           编译完成后原子安装到 /opt/bxi/bxi_rl_controller_ros2_example，
                      写入 .version (默认 local-dev)，同步 systemd unit 并重启服务生效
  --version <tag>     配合 --install 指定写入 .version 的版本标识（默认: local-dev）
  --target <dir>      配合 --install 指定安装目标目录（默认: /opt/bxi/bxi_rl_controller_ros2_example）
  --no-restart        配合 --install 安装后不自动重启 bxi-rl-controller / ros_elf_launch 服务
  -h, --help          显示此帮助信息
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --install)
            INSTALL_TO_OPT=1
            shift
            ;;
        --version)
            [[ $# -ge 2 ]] || { echo "error: --version requires a value" >&2; exit 2; }
            INSTALL_VERSION="$2"
            shift 2
            ;;
        --target)
            [[ $# -ge 2 ]] || { echo "error: --target requires a path" >&2; exit 2; }
            INSTALL_TARGET="$2"
            shift 2
            ;;
        --no-restart)
            RESTART_SERVICES=0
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

if [[ ! "$INSTALL_VERSION" =~ ^[A-Za-z0-9._+-]+$ ]]; then
    echo "error: invalid --version value: $INSTALL_VERSION" >&2
    exit 2
fi

is_rk3588_arm() {
    [[ "$(uname -m)" == "aarch64" ]] || return 1
    local path compatible
    for path in \
        /proc/device-tree/compatible \
        /sys/firmware/devicetree/base/compatible \
        /proc/device-tree/model \
        /sys/firmware/devicetree/base/model; do
        [[ -r "$path" ]] || continue
        compatible="$(tr '\0' '\n' < "$path" 2>/dev/null || true)"
        if grep -qi 'rk3588' <<<"$compatible"; then
            return 0
        fi
    done
    grep -qi 'rk3588' /proc/cpuinfo 2>/dev/null
}

rknn_toolkit_ready() {
    "$PYTHON_EXECUTABLE" - <<'PY'
import importlib.metadata
import platform
import sys

if platform.machine() != "aarch64" or sys.version_info[:2] != (3, 10):
    raise SystemExit(1)
try:
    version = importlib.metadata.version("rknn-toolkit2")
except importlib.metadata.PackageNotFoundError:
    raise SystemExit(1)
if version != "2.3.2":
    raise SystemExit(1)
try:
    from rknn.api import RKNN  # noqa: F401
except Exception:
    raise SystemExit(1)
PY
}

ensure_rknn_models() {
    is_rk3588_arm || return 0

    local model_root="$SCRIPT_DIR/src/bxi_example_py_elf3/mods"
    local model missing=0
    local models=()
    while IFS= read -r -d '' model; do
        models+=("$model")
        if [[ ! -s "${model%.onnx}.rknn" || \
            ! -s "${model%.onnx}.rknn.build.json" ]]; then
            missing=1
        fi
    done < <(find "$model_root" -type f -name '*.onnx' -print0 | sort -z)

    ((${#models[@]} > 0)) || return 0
    ((missing == 0)) && {
        echo "RKNN artifacts are current (${#models[@]} models)."
        return 0
    }

    echo "RK3588 detected; checking RKNN Toolkit ${RKNN_TOOLKIT_VERSION}."
    if ! rknn_toolkit_ready; then
        echo "RKNN Toolkit ${RKNN_TOOLKIT_VERSION} is missing; installing it."
        "$PYTHON_EXECUTABLE" -m pip install --upgrade \
            "rknn-toolkit2==${RKNN_TOOLKIT_VERSION}"
    fi
    rknn_toolkit_ready || {
        echo "error: RKNN Toolkit ${RKNN_TOOLKIT_VERSION} is unavailable for Python 3.10/aarch64" >&2
        return 1
    }

    # A missing artifact triggers one consistent rebuild of the model set.
    "$PYTHON_EXECUTABLE" tools/build_rknn_release.py \
        --mods "$model_root" --force-rebuild
}

is_system_target() {
    [[ "$INSTALL_TARGET" == "/opt/bxi/bxi_rl_controller_ros2_example" ]]
}

USE_SUDO=0
run_priv() {
    if [[ "$USE_SUDO" -eq 1 ]]; then
        sudo "$@"
    else
        "$@"
    fi
}

check_install_safety() {
    is_system_target || return 0

    if pgrep -f 'bxi_example_py_elf3_(demo|mjlab)|bxi_example_py_car2' >/dev/null 2>&1; then
        echo "error: 检测到运控程序正在运行，请先通过手柄 Back 键或 App 停止机器人后再执行 --install。" >&2
        exit 1
    fi

    local lock_file="${BXI_OTA_ACTIVE_LOCK_FILE:-/run/bxi/ota_active.lock}"
    if [[ -e "$lock_file" ]] && command -v flock >/dev/null 2>&1; then
        exec 9<"$lock_file" 2>/dev/null || true
        if ! flock -s -n 9 2>/dev/null; then
            echo "error: 当前正在执行 OTA 升级（锁被占用: $lock_file），请稍后再试。" >&2
            exit 1
        fi
    fi
}

rewrite_colcon_prefix() {
    local staging="$1"
    local old_prefix="$2"
    local new_prefix="$3"
    run_priv "$PYTHON_EXECUTABLE" - "$staging" "$old_prefix" "$new_prefix" <<'PY'
from pathlib import Path
import sys

staging = Path(sys.argv[1])
old_prefix = sys.argv[2]
new_prefix = sys.argv[3]
if old_prefix == new_prefix:
    raise SystemExit(0)

for name in (
    "setup.bash", "setup.sh", "setup.zsh", "setup.ps1",
    "local_setup.bash", "local_setup.sh", "local_setup.zsh", "local_setup.ps1",
):
    path = staging / name
    if not path.is_file():
        continue
    text = path.read_text(encoding="utf-8")
    updated = text.replace(old_prefix, new_prefix)
    if updated != text:
        path.write_text(updated, encoding="utf-8")
PY
}

install_to_target() {
    local target_parent
    target_parent="$(dirname "$INSTALL_TARGET")"
    local target_name
    target_name="$(basename "$INSTALL_TARGET")"

    if [[ "$(id -u)" -ne 0 ]]; then
        if is_system_target || [[ ! -w "$target_parent" ]] || { [[ -e "$INSTALL_TARGET" ]] && [[ ! -w "$INSTALL_TARGET" ]]; }; then
            USE_SUDO=1
            sudo -v
        fi
    fi

    check_install_safety

    [[ -f "$SCRIPT_DIR/install/setup.bash" ]] || {
        echo "error: 编译产物缺失 ($SCRIPT_DIR/install/setup.bash)" >&2
        exit 1
    }

    run_priv mkdir -p "$target_parent"
    local staging_dir="${target_parent}/.${target_name}.staging.$$"
    local backup_dir="${target_parent}/.${target_name}.prev.$$"
    local switched=0

    cleanup_install() {
        local rc=$?
        if [[ "$rc" -ne 0 && "$switched" -eq 0 && -d "$backup_dir" && ! -e "$INSTALL_TARGET" ]]; then
            run_priv mv -- "$backup_dir" "$INSTALL_TARGET" || true
        fi
        run_priv rm -rf -- "$staging_dir" || true
        return "$rc"
    }
    trap cleanup_install EXIT

    echo "[Sys] 正在准备运行时目录: $staging_dir"
    run_priv rm -rf -- "$staging_dir" "$backup_dir"
    run_priv mkdir -p "$staging_dir"
    run_priv cp -a --no-preserve=ownership "$SCRIPT_DIR/install/." "$staging_dir/"
    rewrite_colcon_prefix "$staging_dir" "$SCRIPT_DIR/install" "$INSTALL_TARGET"

    run_priv bash "$SCRIPT_DIR/script/stage_runtime.sh" "$staging_dir"
    run_priv install -m 0755 "$SCRIPT_DIR/deploy_environment.sh" "$staging_dir/deploy_environment.sh"
    run_priv install -m 0644 "$SCRIPT_DIR/requirement.txt" "$staging_dir/requirement.txt"
    run_priv install -d "$staging_dir/scripts"
    run_priv install -m 0755 "$SCRIPT_DIR/scripts/postinstall.sh" "$staging_dir/scripts/postinstall.sh"
    run_priv install -m 0755 "$SCRIPT_DIR/scripts/healthcheck.sh" "$staging_dir/scripts/healthcheck.sh"

    printf '%s\n' "$INSTALL_VERSION" | run_priv tee "$staging_dir/.version" >/dev/null
    run_priv chmod 0444 "$staging_dir/.version"

    if run_priv test -e "$INSTALL_TARGET" || run_priv test -L "$INSTALL_TARGET"; then
        run_priv mv -- "$INSTALL_TARGET" "$backup_dir"
    fi
    run_priv mv -- "$staging_dir" "$INSTALL_TARGET"
    switched=1
    run_priv rm -rf -- "$backup_dir"
    trap - EXIT

    if is_system_target; then
        local ota_state_dir="${BXI_OTA_STATE_DIR:-/var/lib/bxi_ota}"
        run_priv install -d -m 0755 "$ota_state_dir"
        printf '%s\n' "$INSTALL_VERSION" | run_priv tee "$ota_state_dir/bxi_rl_controller_ros2_example.postinstall.version" >/dev/null
        run_priv rm -f "$ota_state_dir/postinstall.pending.bxi_rl_controller_ros2_example"

        if command -v systemctl >/dev/null 2>&1; then
            local units=(bxi-rl-controller.service ros_elf_launch.service)
            local u
            for u in "${units[@]}"; do
                [[ -f "$INSTALL_TARGET/script/$u" ]] || continue
                run_priv install -m 0644 "$INSTALL_TARGET/script/$u" "/etc/systemd/system/$u"
            done
            run_priv systemctl daemon-reload
            if [[ "$RESTART_SERVICES" -eq 1 ]]; then
                for u in "${units[@]}"; do
                    if systemctl is-enabled --quiet "$u" 2>/dev/null || systemctl is-active --quiet "$u" 2>/dev/null; then
                        echo "[Sys] 重启服务生效: $u"
                        run_priv systemctl restart "$u"
                        if ! timeout 15s bash -c 'until systemctl is-active --quiet "$1"; do sleep 0.5; done' _ "$u"; then
                            echo "error: 服务重启失败: $u" >&2
                            run_priv systemctl status "$u" --no-pager || true
                            exit 1
                        fi
                    fi
                done
            fi
        fi
    fi

    echo "[Sys] 已完成构建并安装到 $INSTALL_TARGET (version=$INSTALL_VERSION)"
}

if [[ "$INSTALL_TO_OPT" -eq 1 ]]; then
    check_install_safety
fi

set +u
if [[ -f /opt/ros/humble/setup.bash ]] && { ! command -v colcon >/dev/null 2>&1 || [[ ":${AMENT_PREFIX_PATH:-}:" != *":/opt/ros/humble:"* ]]; }; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
if [[ -f /opt/bxi/bxi_ros2_pkg/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/bxi/bxi_ros2_pkg/setup.bash
fi
set -u

ensure_rknn_models

BUILD_TYPE=Release
CMAKE_ARGS=(
    "-DCMAKE_BUILD_TYPE=$BUILD_TYPE"
    "-DCMAKE_EXPORT_COMPILE_COMMANDS=On"
)
if command -v ccache >/dev/null 2>&1; then
    CMAKE_ARGS+=(
        "-DCMAKE_C_COMPILER_LAUNCHER=ccache"
        "-DCMAKE_CXX_COMPILER_LAUNCHER=ccache"
    )
fi

colcon build \
    --merge-install \
    --cmake-args "${CMAKE_ARGS[@]}" \
    -Wall -Wextra -Wpedantic

if [[ "$(id -u)" -eq 0 && -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
    chown -R "${SUDO_USER}:${SUDO_USER}" "$SCRIPT_DIR/build" "$SCRIPT_DIR/install" "$SCRIPT_DIR/log" 2>/dev/null || true
fi

if [[ "$INSTALL_TO_OPT" -eq 1 ]]; then
    install_to_target
fi
