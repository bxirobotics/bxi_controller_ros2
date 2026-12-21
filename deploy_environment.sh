#!/usr/bin/env bash

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REQUIREMENTS_FILE="${SCRIPT_DIR}/requirement.txt"
PYTHON_EXECUTABLE="${PYTHON_EXECUTABLE:-/usr/bin/python3}"
CHECK_ONLY=false
INSTALL_RKNN=false
RKNN_DIR="${SCRIPT_DIR}/runtime/rknn"

usage() {
    cat <<'EOF'
Usage: deploy_environment.sh [OPTIONS]

Install the project's base Python dependencies from requirement.txt located
next to this script. The script can be invoked from any working directory.

Options:
  --python PATH  Python interpreter to use (default: /usr/bin/python3;
                 can also be set with PYTHON_EXECUTABLE)
  --check        Do not install; only validate Python/pip and run pip check
  -h, --help     Show this help message
EOF
}

while (($# > 0)); do
    case "$1" in
        --python)
            if (($# < 2)); then
                echo "error: --python requires an interpreter path" >&2
                usage >&2
                exit 2
            fi
            PYTHON_EXECUTABLE="$2"
            shift 2
            ;;
        --check)
            CHECK_ONLY=true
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

if [[ ! -r "$REQUIREMENTS_FILE" ]]; then
    echo "error: requirements file not found or unreadable: $REQUIREMENTS_FILE" >&2
    exit 1
fi

if [[ "$PYTHON_EXECUTABLE" == */* ]]; then
    if [[ ! -x "$PYTHON_EXECUTABLE" ]]; then
        echo "error: Python interpreter is not executable: $PYTHON_EXECUTABLE" >&2
        exit 1
    fi
else
    RESOLVED_PYTHON="$(command -v -- "$PYTHON_EXECUTABLE" || true)"
    if [[ -z "$RESOLVED_PYTHON" ]]; then
        echo "error: Python interpreter was not found: $PYTHON_EXECUTABLE" >&2
        exit 1
    fi
    PYTHON_EXECUTABLE="$RESOLVED_PYTHON"
fi

if ! "$PYTHON_EXECUTABLE" -c \
    'import sys; raise SystemExit(0 if sys.version_info[:2] == (3, 10) else 1)'; then
    PYTHON_VERSION="$($PYTHON_EXECUTABLE -c \
        'import sys; print(".".join(map(str, sys.version_info[:3])))' 2>/dev/null || echo unknown)"
    echo "error: Python 3.10 is required, but $PYTHON_EXECUTABLE is $PYTHON_VERSION" >&2
    exit 1
fi

if ! "$PYTHON_EXECUTABLE" -m pip --version >/dev/null 2>&1; then
    echo "error: pip is unavailable for $PYTHON_EXECUTABLE" >&2
    echo "Install python3-pip, then run this script again." >&2
    exit 1
fi

if [[ "$(uname -m)" == aarch64 && -d "$RKNN_DIR" ]]; then
    INSTALL_RKNN=true
fi

if [[ "$INSTALL_RKNN" == true ]]; then
    . /etc/os-release
    if [[ "$(uname -m)" != aarch64 || "$ID" != ubuntu || "$VERSION_ID" != 22.04 ]]; then
        echo "error: this RKNN package requires aarch64 Ubuntu 22.04" >&2
        exit 1
    fi
    shopt -s nullglob
    RKNN_WHEELS=("${RKNN_DIR}"/rknn_toolkit_lite2-*.whl)
    if ((${#RKNN_WHEELS[@]} != 1)) || [[ ! -r "${RKNN_DIR}/librknnrt.so" ]]; then
        echo "error: bundled RKNN runtime is missing from this ARM64 package" >&2
        exit 1
    fi
    if [[ "$CHECK_ONLY" == false && "$EUID" != 0 ]]; then
        echo "error: RKNN setup writes /usr/lib/librknnrt.so; run with sudo -H" >&2
        exit 1
    fi
fi

check_environment() {
    if ! "$PYTHON_EXECUTABLE" -m pip check; then
        echo "warning: pip found conflicts in the interpreter's full environment." >&2
        echo "The conflicts may come from Ubuntu/ROS packages outside requirement.txt." >&2
    fi
    if [[ "$INSTALL_RKNN" == true ]]; then
        "$PYTHON_EXECUTABLE" -c \
            'from rknnlite.api import RKNNLite; import ctypes; ctypes.CDLL("/usr/lib/librknnrt.so")'
    fi
}

requirements_installed_status() {
    # 返回 0 表示 requirement.txt 中全部包均满足精确版本；
    # 返回 10 表示全部包已安装（版本有差异，离线时可降级放行避免回滚）；
    # 返回 1 表示存在缺失包，必须联网安装。
    "$PYTHON_EXECUTABLE" - "$REQUIREMENTS_FILE" <<'PY'
import importlib.metadata as md
import re
import sys
from pathlib import Path

req_path = Path(sys.argv[1])
exact_ok = True
missing = []
mismatched = []

for raw_line in req_path.read_text(encoding='utf-8').splitlines():
    line = raw_line.split('#', 1)[0].strip()
    if not line or line.startswith('-'):
        continue
    m = re.match(r'^([A-Za-z0-9_.-]+)\s*(?:==\s*([^\s;]+))?', line)
    if not m:
        continue
    pkg_name, want_ver = m.group(1), m.group(2)
    try:
        inst_ver = md.version(pkg_name)
    except md.PackageNotFoundError:
        missing.append(pkg_name)
        exact_ok = False
        continue
    if want_ver and inst_ver != want_ver:
        mismatched.append(f'{pkg_name}({inst_ver}!={want_ver})')
        exact_ok = False

if missing:
    print(f'[Sys] 缺少 Python 依赖包: {", ".join(missing)}', file=sys.stderr)
    sys.exit(1)
if not exact_ok:
    print(f'[Sys] Python 依赖已安装但版本存在差异: {", ".join(mismatched)}', file=sys.stderr)
    sys.exit(10)
sys.exit(0)
PY
}

echo "Python:       $PYTHON_EXECUTABLE"
echo "Requirements: $REQUIREMENTS_FILE"

if [[ "$CHECK_ONLY" == true ]]; then
    echo "Check-only mode: dependency installation skipped."
    check_environment
    exit 0
fi

req_rc=0
requirements_installed_status || req_rc=$?
if [[ "$req_rc" -eq 0 ]]; then
    echo "[Sys] requirement.txt 全部 Python 依赖版本已满足，跳过在线 pip install"
else
    if ! "$PYTHON_EXECUTABLE" -m pip install --upgrade \
            --timeout "${PIP_DEFAULT_TIMEOUT:-60}" \
            --retries "${PIP_RETRIES:-3}" \
            -r "$REQUIREMENTS_FILE" \
            --index-url "${PIP_INDEX_URL:-https://mirrors.aliyun.com/pypi/simple/}"; then
        if [[ "$req_rc" -eq 10 ]]; then
            echo "[Sys] WARN: 在线 pip upgrade 失败（可能处于离线环境），现有已装依赖完整，继续完成部署" >&2
        else
            echo "[Sys] ERROR: 离线或网络异常且缺少必需 Python 依赖，部署失败" >&2
            exit 1
        fi
    fi
fi

if [[ "$INSTALL_RKNN" == true ]]; then
    "$PYTHON_EXECUTABLE" -m pip install --no-index --no-deps --force-reinstall "${RKNN_WHEELS[0]}"
    install -m 0644 "${RKNN_DIR}/librknnrt.so" /usr/lib/librknnrt.so
    ldconfig
fi
check_environment

echo "Python environment deployment completed."
