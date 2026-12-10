"""Exercise RL-only shutdown with fake pgrep/pkill. Never signal real processes."""

import os
from pathlib import Path
import subprocess
import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "stop_robot.sh"
FAKE_BIN = """#!/bin/sh
name=$(basename "$0")
printf '%s\\t%s\\t%s\\n' "$name" "$1" "$*" >> "$FAKE_ROOT/calls"
[ "$name" != "pgrep" ] && exit 0
case "$*" in *xi_example_py_elf3_demo*)
  [ "$FAKE_MODE" = "stuck" ] && exit 0
  [ "$FAKE_MODE" = "inspect_error" ] && exit 2
  if [ "$FAKE_MODE" = "slow" ]; then
    n=$(cat "$FAKE_ROOT/count" 2>/dev/null || echo 0)
    echo $((n + 1)) > "$FAKE_ROOT/count"
    [ "$n" -lt 2 ] && exit 0
  fi ;;
esac
exit 1
"""


def _run_stop(tmp_path, mode):
    root = tmp_path / mode
    root.mkdir()
    for name in ("pgrep", "pkill", "sleep"):
        (root / name).write_text(FAKE_BIN)
        (root / name).chmod(0o755)
    env = {**os.environ, "PATH": f"{root}{os.pathsep}{os.environ['PATH']}", "FAKE_ROOT": str(root), "FAKE_MODE": mode}
    res = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=10)
    return res, [line.split("\t") for line in (root / "calls").read_text().splitlines()]


@pytest.mark.parametrize("mode", ["clean", "slow"])
def test_stops_only_rl_controller_and_leaves_resident_services_untouched(tmp_path, mode):
    res, calls = _run_stop(tmp_path, mode)
    assert res.returncode == 0, res.stdout + res.stderr
    kills = [c for c in calls if c[0] == "pkill"]
    assert len(kills) == 1
    assert "xi_example_py_elf3_demo" in kills[0][2]
    for resident in ("hardware_elf3", "imu_node", "bxi_imu", "bxi_bms", "bxi-voice"):
        assert resident not in kills[0][2]


def test_stuck_controller_escalates_signals_and_fails_cleanly(tmp_path):
    res, calls = _run_stop(tmp_path, "stuck")
    assert res.returncode == 1
    assert [c[1] for c in calls if c[0] == "pkill"] == ["-SIGINT", "-SIGTERM", "-SIGKILL"]
    res2, calls2 = _run_stop(tmp_path, "inspect_error")
    assert res2.returncode == 1
    assert not any(c[0] == "pkill" and "imu_node" in c[2] for c in calls2)
