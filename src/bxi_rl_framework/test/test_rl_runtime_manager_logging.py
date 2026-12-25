"""Unit tests for unified control/rl-manager_*.log handling in RlLifecycleController."""

from __future__ import annotations

import os
from pathlib import Path
import re
import subprocess
import sys
from threading import Thread
import time

import pytest

FRAMEWORK_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = FRAMEWORK_ROOT.parents[1]
if str(FRAMEWORK_ROOT) not in sys.path:
    sys.path.insert(0, str(FRAMEWORK_ROOT))

import bxi_rl_framework.rl_runtime_manager as rlm  # noqa: E402
from bxi_rl_framework.rl_runtime_manager import (  # noqa: E402
    PRODUCTION_SOURCE,
    RlLifecycleController,
    RlSelection,
    SubprocessManagedWorker,
    build_worker_launch_spec,
    prepare_worker_log_paths,
)

_UNIFIED_RL_LOG_RE = re.compile(r"^rl-manager_\d{2}-\d{2}-\d{2}\.log$")


def _default_selection() -> RlSelection:
    return RlSelection(
        source=PRODUCTION_SOURCE,
        launch_file="example_demo_hw.launch.py",
        setup_path=None,
    )


def test_prepare_and_build_reuse_exported_bxi_log_file(tmp_path: Path, monkeypatch):
    log_root = tmp_path / "bxi_log"
    control_dir = log_root / "2026-12-22" / "control"
    ros_dir = log_root / "2026-12-22" / "ros"
    control_dir.mkdir(parents=True)
    ros_dir.mkdir(parents=True)
    shared_log = control_dir / "rl-manager_09-15-00.log"
    shared_log.write_text("2026-12-22 09:15:00.000 [INFO] [Sys] manager started\n", encoding="utf-8")

    monkeypatch.setenv("BXI_LOG_FILE", str(shared_log))
    monkeypatch.setenv("ROS_LOG_DIR", str(ros_dir))
    monkeypatch.setenv("BXI_LOG_ROOT", str(log_root))

    resolved_log, resolved_ros = prepare_worker_log_paths()
    assert resolved_log == shared_log
    assert resolved_ros == ros_dir

    argv, env, spec_log = build_worker_launch_spec(_default_selection())
    assert argv == ["ros2", "launch", "bxi_example_py_elf3", "example_demo_hw.launch.py"]
    assert spec_log == shared_log
    assert env["BXI_LOG_FILE"] == str(shared_log)
    assert env["ROS_LOG_DIR"] == str(ros_dir)
    # Must not create any extra *_elf.log or second rl-manager_*.log file.
    assert sorted(p.name for p in control_dir.iterdir()) == ["rl-manager_09-15-00.log"]
    assert "manager started" in shared_log.read_text(encoding="utf-8")


def test_prepare_without_bxi_log_file_uses_unified_rl_log_name_and_reuses_path(
    tmp_path: Path, monkeypatch
):
    log_root = tmp_path / "bxi_log"
    monkeypatch.delenv("BXI_LOG_FILE", raising=False)
    monkeypatch.delenv("ROS_LOG_DIR", raising=False)
    monkeypatch.setenv("BXI_LOG_ROOT", str(log_root))

    first_log, first_ros = prepare_worker_log_paths()
    assert first_log is not None
    assert first_ros is not None
    assert _UNIFIED_RL_LOG_RE.fullmatch(first_log.name), first_log.name
    assert "_elf" not in first_log.name
    assert "rl_controller_" not in first_log.name
    assert first_log.parent.name == "control"
    assert first_ros.name == "ros"
    assert (log_root / "current").is_symlink()

    # Subsequent calls with reuse_log_path must reuse the same file instead of splitting.
    second_log, _ = prepare_worker_log_paths(reuse_log_path=first_log)
    assert second_log == first_log
    assert sorted(p.name for p in first_log.parent.iterdir()) == [first_log.name]


def test_prepare_falls_back_when_bxi_log_file_is_directory(tmp_path: Path, monkeypatch):
    log_root = tmp_path / "bxi_log"
    bad_dir = tmp_path / "not_a_file"
    bad_dir.mkdir()
    monkeypatch.setenv("BXI_LOG_FILE", str(bad_dir))
    monkeypatch.delenv("ROS_LOG_DIR", raising=False)
    monkeypatch.setenv("BXI_LOG_ROOT", str(log_root))

    log_path, ros_dir = prepare_worker_log_paths()
    assert log_path is not None
    assert ros_dir is not None
    assert log_path != bad_dir
    assert _UNIFIED_RL_LOG_RE.fullmatch(log_path.name)


def test_subprocess_worker_appends_and_close_preserves_manager_log(tmp_path: Path):
    shared_log = tmp_path / "rl-manager_09-20-00.log"
    manager_fh = open(shared_log, "a", encoding="utf-8")
    try:
        manager_fh.write("[Sys] manager before worker\n")
        manager_fh.flush()

        worker = SubprocessManagedWorker(
            [
                sys.executable,
                "-c",
                "import sys; print('[RL] worker stdout'); print('[RL] worker stderr', file=sys.stderr)",
            ],
            env=dict(os.environ),
            log_path=shared_log,
        )
        assert worker.log_path == shared_log
        assert worker._log_file is None
        assert worker.wait(timeout=5.0) == 0
        worker.close()

        # Closing worker handle must neither truncate nor break manager's own stream.
        manager_fh.write("[Sys] manager after worker close\n")
        manager_fh.flush()
    finally:
        manager_fh.close()

    content = shared_log.read_text(encoding="utf-8")
    assert "[Sys] manager before worker" in content
    assert "[RL] worker stdout" in content
    assert "[RL] worker stderr" in content
    assert "[Sys] manager after worker close" in content


def test_lifecycle_default_spawn_reuses_single_rl_log_and_logs_banner(
    tmp_path: Path, monkeypatch
):
    log_root = tmp_path / "bxi_log"
    monkeypatch.delenv("BXI_LOG_FILE", raising=False)
    monkeypatch.delenv("ROS_LOG_DIR", raising=False)
    monkeypatch.setenv("BXI_LOG_ROOT", str(log_root))

    orig_build = rlm.build_worker_launch_spec
    worker_script = (
        "import os, signal, sys, time; "
        "wid = os.environ.get('BXI_RL_WORKER_ID', ''); "
        "print(f'[RL] worker_boot wid={wid}', flush=True); "
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); "
        "time.sleep(30)"
    )

    def _patched_build(selection, **kwargs):
        _argv, env, log_path = orig_build(selection, **kwargs)
        return [sys.executable, "-c", worker_script], env, log_path

    monkeypatch.setattr(rlm, "build_worker_launch_spec", _patched_build)

    info_logs: list[str] = []
    ctrl = RlLifecycleController(
        selection_loader=_default_selection,
        ota_active_check=lambda: False,
        start_timeout_sec=5.0,
        stop_grace_sec=2.0,
        log_info=info_logs.append,
    )

    def _ready_when_spawned(prev_worker_id: str = ""):
        deadline = time.monotonic() + 2.0
        while (not ctrl._worker_id or ctrl._worker_id == prev_worker_id) and time.monotonic() < deadline:
            time.sleep(0.01)
        owner = f"bxi_example_py:{ctrl._worker_id}"
        ctrl.on_control_owner(owner)
        ctrl.on_worker_ready(ctrl._worker_id, owner)

    # First start/stop cycle (creates control/rl-manager_<HH-MM-SS>.log)
    Thread(target=_ready_when_spawned, args=("",), daemon=True).start()
    res1 = ctrl.set_active(True)
    assert res1["success"] is True
    first_worker_id = ctrl._worker_id
    first_log = ctrl.worker_log_path
    assert first_log is not None
    assert _UNIFIED_RL_LOG_RE.fullmatch(first_log.name)
    assert res1["log_path"] == str(first_log)
    assert ctrl.status_snapshot()["log_path"] == str(first_log)
    assert any("启动受管 Worker" in line and str(first_log) in line for line in info_logs)

    ctrl.on_control_owner("")
    stop1 = ctrl.set_active(False)
    assert stop1["success"] is True
    assert ctrl.worker_log_path == first_log

    # Second start/stop cycle must reuse the exact same rl-manager_*.log file even if clock advances.
    class _LaterDatetime:
        @staticmethod
        def now():
            from datetime import datetime as _dt

            return _dt(2026, 12, 22, 23, 59, 59)

    monkeypatch.setattr(rlm, "datetime", _LaterDatetime)
    Thread(target=_ready_when_spawned, args=(first_worker_id,), daemon=True).start()
    res2 = ctrl.set_active(True)
    assert res2["success"] is True
    assert ctrl.worker_log_path == first_log
    assert res2["log_path"] == str(first_log)

    ctrl.on_control_owner("")
    stop2 = ctrl.set_active(False)
    assert stop2["success"] is True

    # Only one rl-manager_*.log exists and contains both worker runs.
    assert sorted(p.name for p in first_log.parent.iterdir()) == [first_log.name]
    content = first_log.read_text(encoding="utf-8")
    assert content.count("[RL] worker_boot wid=") == 2
    assert sum(1 for line in info_logs if "启动受管 Worker" in line) == 2


def test_lifecycle_default_spawn_uses_exported_bxi_log_file(tmp_path: Path, monkeypatch):
    control_dir = tmp_path / "2026-12-22" / "control"
    control_dir.mkdir(parents=True)
    shared_log = control_dir / "rl-manager_08-30-00.log"
    shared_log.write_text("[Sys] resident manager header\n", encoding="utf-8")

    monkeypatch.setenv("BXI_LOG_FILE", str(shared_log))
    monkeypatch.setenv("BXI_LOG_ROOT", str(tmp_path))

    orig_build = rlm.build_worker_launch_spec
    worker_script = (
        "import signal, sys, time; "
        "print('[RL] worker_under_shared_log', flush=True); "
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); "
        "time.sleep(30)"
    )

    def _patched_build(selection, **kwargs):
        _argv, env, log_path = orig_build(selection, **kwargs)
        return [sys.executable, "-c", worker_script], env, log_path

    monkeypatch.setattr(rlm, "build_worker_launch_spec", _patched_build)

    ctrl = RlLifecycleController(
        selection_loader=_default_selection,
        ota_active_check=lambda: False,
        start_timeout_sec=5.0,
        stop_grace_sec=2.0,
    )
    assert ctrl.worker_log_path == shared_log
    assert ctrl.status_snapshot()["log_path"] == str(shared_log)

    def _ready():
        deadline = time.monotonic() + 2.0
        while not ctrl._worker_id and time.monotonic() < deadline:
            time.sleep(0.01)
        owner = f"bxi_example_py:{ctrl._worker_id}"
        ctrl.on_control_owner(owner)
        ctrl.on_worker_ready(ctrl._worker_id, owner)

    Thread(target=_ready, daemon=True).start()
    res = ctrl.set_active(True)
    assert res["success"] is True
    assert res["log_path"] == str(shared_log)

    ctrl.on_control_owner("")
    assert ctrl.set_active(False)["success"] is True
    assert sorted(p.name for p in control_dir.iterdir()) == ["rl-manager_08-30-00.log"]
    text = shared_log.read_text(encoding="utf-8")
    assert "[Sys] resident manager header" in text
    assert "[RL] worker_under_shared_log" in text


@pytest.mark.parametrize(
    ("script_rel", "expected_pattern"),
    [
        ("script/bxi_rl_manager_start.sh", r'LOG_FILE="\$\{LOG_DIR\}/rl-manager_\$\{LOG_TIME\}\.log"'),
        ("script/bxi_input_controller_start.sh", r'LOG_FILE="\$\{LOG_DIR\}/input-controller_\$\{LOG_TIME\}\.log"'),
        ("script/bxi_camera_start.sh", r'LOG_FILE="\$\{LOG_DIR\}/camera_\$\{LOG_TIME\}\.log"'),
    ],
)
def test_start_scripts_fallback_filenames_and_bxi_log_file_export(
    script_rel: str, expected_pattern: str
):
    text = (REPO_ROOT / script_rel).read_text(encoding="utf-8")
    assert "\r\n" not in text, f"{script_rel} must use LF line endings"
    assert re.search(expected_pattern, text), f"{script_rel} missing unified fallback filename"
    assert 'export BXI_LOG_FILE="$LOG_FILE"' in text
    assert "_elf.log" not in text
