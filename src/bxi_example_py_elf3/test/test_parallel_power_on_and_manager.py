"""Unit tests for parallel hardware power-on, cancellable ResourceManager, and RlLifecycleController."""

from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import sys
from threading import Event, Thread
import time

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
FRAMEWORK_ROOT = PKG_ROOT.parent / "bxi_rl_framework"
for _root in (PKG_ROOT, FRAMEWORK_ROOT):
    if str(_root) not in sys.path:
        sys.path.insert(0, str(_root))

from bxi_example_py_elf3.elf3.parallel_power_on import (  # noqa: E402
    ParallelPowerOnCoordinator,
    PowerOnAttemptResult,
)
from bxi_rl_framework.mod_api.resource import ResourceKey  # noqa: E402
from bxi_rl_framework.runtime.resource_manager import (  # noqa: E402
    ResourceManager,
    StartupCancelledError,
)
from bxi_rl_framework.rl_runtime_manager import (  # noqa: E402
    PRODUCTION_SOURCE,
    RlLifecycleController,
    RlSelection,
    load_rl_selection,
)


# --------------------------------------------------------------------------- #
# 1. ParallelPowerOnCoordinator tests
# --------------------------------------------------------------------------- #


def test_parallel_power_on_succeeds_and_transfers_lock():
    cancel = Event()
    released = []

    coord = ParallelPowerOnCoordinator(
        cancel_event=cancel,
        check_imu_ready=lambda: True,
        power_on=lambda: PowerOnAttemptResult(success=True, dur_ms=42.0),
        release_lock=lambda: released.append(True) or True,
        imu_required=True,
        imu_timeout_sec=2.0,
    )
    coord.start()
    deadline = time.monotonic() + 2.0
    while not coord.is_done() and time.monotonic() < deadline:
        time.sleep(0.01)

    status, snap = coord.poll_for_startup()
    assert status == "succeeded"
    assert snap is not None
    assert snap.succeeded is True
    assert snap.transferred is True
    assert snap.completed_at > 0.0
    assert not cancel.is_set()
    # Once transferred, abort_and_rollback must NOT double-release.
    assert coord.abort_and_rollback(reason="destroy_after_transfer") is False
    assert released == []


def test_parallel_power_on_failure_cancels_model_loading():
    cancel = Event()
    released = []

    coord = ParallelPowerOnCoordinator(
        cancel_event=cancel,
        check_imu_ready=lambda: True,
        power_on=lambda: PowerOnAttemptResult(
            success=False,
            error_code=2,
            active_owner="other_ctrl",
            message="locked by other",
            rejected=True,
        ),
        release_lock=lambda: released.append(True) or True,
        imu_required=True,
        imu_timeout_sec=2.0,
    )
    coord.start()
    assert cancel.wait(timeout=2.0), "power-on rejection must set cancel_event"
    status, snap = coord.poll_for_startup()
    assert status == "failed"
    assert snap is not None
    assert snap.error_code == 2
    assert snap.active_owner == "other_ctrl"
    assert coord.abort_and_rollback(reason="rejected") is False
    assert released == []


def test_parallel_power_on_rolls_back_lock_when_model_load_fails():
    cancel = Event()
    power_on_entered = Event()
    allow_power_on_finish = Event()
    released = []

    def slow_power_on():
        power_on_entered.set()
        allow_power_on_finish.wait(timeout=2.0)
        return PowerOnAttemptResult(success=True, dur_ms=100.0)

    coord = ParallelPowerOnCoordinator(
        cancel_event=cancel,
        check_imu_ready=lambda: True,
        power_on=slow_power_on,
        release_lock=lambda: released.append("reset_0") or True,
        imu_required=True,
        imu_timeout_sec=2.0,
    )
    coord.start()
    assert power_on_entered.wait(timeout=2.0)
    # Simulate main thread failing model load while power-on RPC is still in flight.
    Thread(target=lambda: (time.sleep(0.05), allow_power_on_finish.set()), daemon=True).start()
    rolled_back = coord.abort_and_rollback(reason="runtime_init_failed")
    assert rolled_back is True
    assert released == ["reset_0"]
    # Second rollback must be idempotent.
    assert coord.abort_and_rollback(reason="second_call") is False
    assert released == ["reset_0"]


def test_parallel_power_on_imu_timeout_cancels_before_power_on():
    cancel = Event()
    power_on_called = []

    coord = ParallelPowerOnCoordinator(
        cancel_event=cancel,
        check_imu_ready=lambda: False,
        power_on=lambda: (power_on_called.append(True), PowerOnAttemptResult(success=True))[1],
        release_lock=lambda: True,
        imu_required=True,
        imu_timeout_sec=0.12,
    )
    coord.start()
    assert cancel.wait(timeout=2.0)
    assert power_on_called == []
    status, snap = coord.poll_for_startup()
    assert status == "failed"
    assert snap is not None and snap.timed_out is True


# --------------------------------------------------------------------------- #
# 2. Cancellable ResourceManager test
# --------------------------------------------------------------------------- #


def test_resource_manager_load_startup_cancels_promptly():
    cancel = Event()
    second_loaded = []
    rm = ResourceManager(cancel_event=cancel)
    try:
        key1 = ResourceKey("test/slow_model")
        key2 = ResourceKey("test/second_model")

        def load_first(_ctx):
            time.sleep(0.08)
            return "model_1"

        def load_second(_ctx):
            second_loaded.append(True)
            return "model_2"

        rm.register(key1, owner="test", root=Path("."), factory=load_first, policy="startup")
        rm.register(key2, owner="test", root=Path("."), factory=load_second, policy="startup")

        Thread(target=lambda: (time.sleep(0.02), cancel.set()), daemon=True).start()
        with pytest.raises(StartupCancelledError):
            rm.load_startup(cancel_event=cancel)
    finally:
        rm.close()
    assert second_loaded == []


# --------------------------------------------------------------------------- #
# 3. RlLifecycleController tests
# --------------------------------------------------------------------------- #


class _FakeWorker:
    def __init__(
        self,
        pid: int = 12345,
        *,
        exit_on_sigint: bool = True,
        on_exit=None,
    ) -> None:
        self._pid = pid
        self._exit_on_sigint = exit_on_sigint
        self._on_exit = on_exit
        self._rc: int | None = None
        self.signals: list[int] = []
        self.closed = False
        self._done = Event()

    @property
    def pid(self) -> int:
        return self._pid

    def poll(self) -> int | None:
        return self._rc

    def finish(self, rc: int = 0) -> None:
        self._rc = rc
        if callable(self._on_exit):
            self._on_exit()
        self._done.set()

    def send_signal(self, sig: int) -> None:
        self.signals.append(sig)
        if sig == signal.SIGINT and self._exit_on_sigint:
            self.finish(0)
        elif sig == signal.SIGTERM or (hasattr(signal, "SIGKILL") and sig == signal.SIGKILL):
            self.finish(-sig)

    def wait(self, timeout: float | None = None) -> int:
        if self._done.wait(timeout=timeout):
            assert self._rc is not None
            return self._rc
        raise subprocess.TimeoutExpired(cmd="fake_worker", timeout=timeout or 0.0)

    def close(self) -> None:
        self.closed = True


def _default_selection() -> RlSelection:
    return RlSelection(source=PRODUCTION_SOURCE, launch_file="example_demo_hw.launch.py", setup_path=None)


def _signal_worker_ready(ctrl: RlLifecycleController, owner: str = "bxi_example_py") -> None:
    deadline = time.monotonic() + 1.0
    while not ctrl._worker_id and time.monotonic() < deadline:
        time.sleep(0.005)
    full_owner = f"{owner}:{ctrl._worker_id}"
    ctrl.on_control_owner(full_owner)
    ctrl.on_worker_ready(ctrl._worker_id, full_owner)


def test_lifecycle_start_ready_stop_and_idempotency():
    statuses = []
    ctrl: RlLifecycleController | None = None
    worker = _FakeWorker(
        pid=4242,
        on_exit=lambda: ctrl.on_control_owner("") if ctrl is not None else None,
    )
    ctrl = RlLifecycleController(
        spawn_worker=lambda _sel: worker,
        selection_loader=_default_selection,
        ota_active_check=lambda: False,
        on_status_changed=statuses.append,
        start_timeout_sec=5.0,
        stop_grace_sec=1.0,
    )

    Thread(target=lambda: (time.sleep(0.05), _signal_worker_ready(ctrl)), daemon=True).start()
    res = ctrl.set_active(True)
    assert res["success"] is True
    assert res["state"] == "running"
    assert res["pid"] == 4242

    # Idempotent start while already running
    res2 = ctrl.set_active(True)
    assert res2["success"] is True
    assert res2["state"] == "running"

    # Graceful stop via SIGINT
    stop_res = ctrl.set_active(False)
    assert stop_res["success"] is True
    assert stop_res["state"] == "idle"
    assert signal.SIGINT in worker.signals
    assert worker.closed is True


def test_lifecycle_blocks_on_ota_and_external_lock():
    spawned = []
    ctrl_ota = RlLifecycleController(
        spawn_worker=lambda _sel: spawned.append(1) or _FakeWorker(),
        selection_loader=_default_selection,
        ota_active_check=lambda: True,
    )
    res_ota = ctrl_ota.set_active(True)
    assert res_ota["success"] is False
    assert res_ota["code"] == "ota.task_running"
    assert spawned == []

    ctrl_lock = RlLifecycleController(
        spawn_worker=lambda _sel: spawned.append(1) or _FakeWorker(),
        selection_loader=_default_selection,
        ota_active_check=lambda: False,
    )
    ctrl_lock.on_control_owner("external_dev_script_999")
    res_lock = ctrl_lock.set_active(True)
    assert res_lock["success"] is False
    assert res_lock["code"] == "rl.locked_by_other"
    assert res_lock["active_owner"] == "external_dev_script_999"
    assert spawned == []


def test_lifecycle_aborts_start_on_blocking_diagnostic_and_surfaces_fault():
    worker = _FakeWorker()
    ctrl = RlLifecycleController(
        spawn_worker=lambda _sel: worker,
        selection_loader=_default_selection,
        ota_active_check=lambda: False,
        start_timeout_sec=5.0,
    )

    def inject_fault():
        time.sleep(0.08)
        ctrl.on_diagnostic_event(
            {
                "source": "hardware_elf3",
                "code": 0x2021,  # bit 13 blocking set
                "description": {"zh": "电机初始化失败", "en": "Motor init failed"},
            },
            time.time_ns(),
        )

    Thread(target=inject_fault, daemon=True).start()
    res = ctrl.set_active(True)
    assert res["success"] is False
    assert res["code"] == "robot.startup.diagnostic"
    assert res["fault"]["code"] == 0x2021
    assert signal.SIGINT in worker.signals


def test_lifecycle_stop_cancels_in_progress_start():
    worker = _FakeWorker()
    ctrl = RlLifecycleController(
        spawn_worker=lambda _sel: worker,
        selection_loader=_default_selection,
        ota_active_check=lambda: False,
        start_timeout_sec=5.0,
    )
    start_holder: dict = {}

    def run_start():
        start_holder["res"] = ctrl.set_active(True)

    t = Thread(target=run_start, daemon=True)
    t.start()
    time.sleep(0.1)
    stop_res = ctrl.set_active(False)
    t.join(timeout=3.0)

    assert stop_res["success"] is True
    assert stop_res["state"] == "idle"
    assert start_holder["res"]["success"] is False
    assert start_holder["res"]["code"] == "rl.start_cancelled"


def test_lifecycle_detects_unexpected_worker_crash():
    statuses = []
    ctrl: RlLifecycleController | None = None
    worker = _FakeWorker(
        pid=7777,
        on_exit=lambda: ctrl.on_control_owner("") if ctrl is not None else None,
    )
    ctrl = RlLifecycleController(
        spawn_worker=lambda _sel: worker,
        selection_loader=_default_selection,
        ota_active_check=lambda: False,
        on_status_changed=statuses.append,
        start_timeout_sec=5.0,
    )
    Thread(target=lambda: (time.sleep(0.05), _signal_worker_ready(ctrl)), daemon=True).start()
    assert ctrl.set_active(True)["success"] is True

    worker.finish(rc=2)
    ctrl.poll_health()
    snap = ctrl.status_snapshot()
    assert snap["state"] == "fault"
    assert snap["code"] == "rl.unexpected_exit"
    assert snap["running"] is False


def test_load_rl_selection_reads_branch_launch_and_rejects_unsafe(tmp_path: Path):
    opt_root = tmp_path / "opt"
    ws_dir = opt_root / "sourcecode" / "bxi_rl_controller_ros2_example"
    install_dir = ws_dir / "install"
    ws_setup = install_dir / "setup.bash"
    ws_launch = install_dir / "share" / "bxi_example_py_elf3" / "launch" / "custom_hw.launch.py"
    ws_launch.parent.mkdir(parents=True)
    ws_setup.write_text("# setup\n", encoding="utf-8")
    ws_launch.write_text("# launch\n", encoding="utf-8")

    subprocess.run(["git", "init", "-b", "dev-dual-architecture", str(ws_dir)], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(
        ["git", "-C", str(ws_dir), "-c", "user.name=test", "-c", "user.email=test@bxi", "commit", "--allow-empty", "-m", "init"],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    head = subprocess.check_output(["git", "-C", str(ws_dir), "rev-parse", "HEAD"], text=True).strip()
    (install_dir / ".bxi_build_commit").write_text(head + "\n", encoding="utf-8")

    conf = tmp_path / "rl_controller.conf"
    conf.write_text("branch=dev-dual-architecture\nlaunch=custom_hw.launch.py\n", encoding="utf-8")
    sel = load_rl_selection(conf_path=conf, opt_root=opt_root, workspace_dir=ws_dir)
    assert sel.source == "dev-dual-architecture"
    assert sel.launch_file == "custom_hw.launch.py"
    assert sel.setup_path == ws_setup

    # Unsafe launch injection must fall back safely.
    conf.write_text("branch=production\nlaunch=../evil.sh;rm\n", encoding="utf-8")
    sel_safe = load_rl_selection(conf_path=conf, opt_root=opt_root, workspace_dir=ws_dir)
    assert sel_safe.source == PRODUCTION_SOURCE
    assert sel_safe.launch_file == "example_demo_hw.launch.py"
