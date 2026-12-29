#!/usr/bin/env python3
"""Check CPU service ordering and deployment errors without touching host services."""

from configparser import ConfigParser
from pathlib import Path
import subprocess

import pytest


SCRIPT = Path(__file__).with_name("deploy_rt_performance.sh").resolve()
UNIT = "cpu-performance.service"


@pytest.mark.parametrize("arch,cores,control_cpu", [("x86_64", 16, "2"), ("aarch64", 8, "4,5")])
def test_headless_boot_order(arch, cores, control_cpu):
    preview = subprocess.check_output(
        ["bash", SCRIPT, "--dry-run", "--arch", arch, "--nproc", str(cores)], text=True
    )
    assert f"BXI_RL_CONTROL_CPU={control_cpu}\n" in preview
    unit = ConfigParser()
    unit.read_string(preview.split(f"--- /etc/systemd/system/{UNIT} ---\n")[1])
    assert unit["Install"]["WantedBy"] == "multi-user.target"
    assert unit["Unit"]["After"] == "basic.target"
    assert unit["Unit"]["JobTimeoutSec"] == "60s"
    assert unit["Service"]["TimeoutStartSec"] == "20s"
    assert unit["Service"]["ExecStart"] == "/usr/local/sbin/bxi-cpu-performance.sh"


@pytest.mark.parametrize("result", [0, 1, 124])
def test_restart_result_and_diagnostics(tmp_path, result):
    # Only allow these real tools. Even as root the installer sees no host systemctl.
    for tool in ("bash", "cat", "mktemp", "rm"):
        (tmp_path / tool).symlink_to(f"/usr/bin/{tool}")
    commands = {
        "sudo": 'exec "$@" </dev/null',
        "mkdir": '[[ "$*" == "-p /etc/bxi" ]]',
        "install": 'cat "$3" > "${4##*/}"',
        "systemctl": """
echo "$*" >> calls
case "$1" in
    list-unit-files) exit 1 ;;
    restart)
        if [[ "$RESULT" == 124 ]]; then exec /usr/bin/sleep 4; fi
        exit "$RESULT" ;;
    status) exit 3 ;;
esac
""",
        "timeout": """
echo "timeout $*" >> calls
if [[ "$3" == 65s ]]; then
    shift 3
    exec /usr/bin/timeout -k 1s 0.3s "$@"
fi
exec /usr/bin/timeout "$@"
""",
    }
    for name, body in commands.items():
        stub = tmp_path / name
        stub.write_text("#!/bin/bash\n" + body + "\n")
        stub.chmod(0o755)
    run = subprocess.run(
        ["/bin/bash", SCRIPT, "--arch", "x86_64", "--nproc", "16"],
        cwd=tmp_path, env={"PATH": str(tmp_path), "TMPDIR": str(tmp_path), "RESULT": str(result)},
        capture_output=True, text=True, timeout=5,
    )
    assert run.returncode == result, run.stderr
    assert "After=basic.target" in (tmp_path / UNIT).read_text()
    calls = (tmp_path / "calls").read_text().splitlines()
    assert f"timeout -k 5s 65s systemctl restart {UNIT}" in calls
    assert ("分架构实时性能配置完成" in run.stdout) == (result == 0)
    if result:
        assert f"退出码={result}" in run.stderr
        assert "list-jobs --before --no-pager" in calls
        assert f"status {UNIT} --no-pager" in calls
