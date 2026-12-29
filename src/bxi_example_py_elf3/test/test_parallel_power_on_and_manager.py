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
    WORKSPACE_ONCE_SOURCE,
    RlLifecycleController,
    RlSelection,
    build_worker_launch_spec,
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
                "source": "bxi_hardware",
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


def test_load_rl_selection_reads_launch_and_rejects_unsafe(tmp_path: Path):
    opt_root = tmp_path / "opt"
    prod_dir = opt_root / "bxi_controller_ros2"
    prod_setup = prod_dir / "setup.bash"
    prod_launch = prod_dir / "share" / "bxi_example_py_elf3" / "launch" / "example_factory_hw.launch.py"
    prod_launch.parent.mkdir(parents=True)
    prod_setup.write_text("# setup\n", encoding="utf-8")
    prod_launch.write_text("# launch\n", encoding="utf-8")

    conf = tmp_path / "bxi_rl_manager.conf"
    conf.write_text("package=bxi_example_py_elf3\nlaunch=example_factory_hw.launch.py\n", encoding="utf-8")
    sel = load_rl_selection(conf_path=conf, opt_root=opt_root)
    assert sel.source == PRODUCTION_SOURCE
    assert sel.package_name == "bxi_example_py_elf3"
    assert sel.launch_file == "example_factory_hw.launch.py"
    assert sel.setup_path == prod_setup

    # Unsafe launch injection must fall back safely.
    conf.write_text("launch=../evil.sh;rm\n", encoding="utf-8")
    sel_safe = load_rl_selection(conf_path=conf, opt_root=opt_root)
    assert sel_safe.source == PRODUCTION_SOURCE
    assert sel_safe.launch_file == "example_demo_hw.launch.py"


def test_load_rl_selection_one_shot_workspace_override_and_consume(tmp_path: Path):
    opt_root = tmp_path / "opt"
    prod_dir = opt_root / "bxi_controller_ros2"
    prod_launch = prod_dir / "share" / "bxi_example_py_elf3" / "launch" / "example_demo_hw.launch.py"
    prod_launch.parent.mkdir(parents=True)
    (prod_dir / "setup.bash").write_text("# prod\n", encoding="utf-8")
    prod_launch.write_text("# prod launch\n", encoding="utf-8")

    ws_install = tmp_path / "ws" / "install"
    ws_launch = ws_install / "share" / "bxi_example_py_elf3" / "launch" / "example_factory_hw.launch.py"
    ws_launch.parent.mkdir(parents=True)
    ws_setup = ws_install / "setup.bash"
    ws_setup.write_text("# ws setup\n", encoding="utf-8")
    ws_launch.write_text("# ws launch\n", encoding="utf-8")

    override_file = tmp_path / "rl_override.json"
    override_file.write_text(
        f'{{"workspace": "{ws_install.as_posix()}", "package": "bxi_example_py_elf3", '
        f'"launch": "example_factory_hw.launch.py", "once": true}}\n',
        encoding="utf-8",
    )

    # Peek without consuming keeps the override intact.
    sel_peek = load_rl_selection(
        conf_path=tmp_path / "missing.conf",
        opt_root=opt_root,
        override_path=override_file,
        consume_override=False,
    )
    assert sel_peek.source == WORKSPACE_ONCE_SOURCE
    assert sel_peek.setup_path == ws_setup.resolve()
    assert sel_peek.workspace_path == ws_install.resolve()
    assert sel_peek.launch_file == "example_factory_hw.launch.py"
    assert override_file.is_file()

    # Consuming removes the override file so the next start automatically returns to /opt/bxi.
    sel_once = load_rl_selection(
        conf_path=tmp_path / "missing.conf",
        opt_root=opt_root,
        override_path=override_file,
        consume_override=True,
    )
    assert sel_once.source == WORKSPACE_ONCE_SOURCE
    assert not override_file.exists()

    sel_next = load_rl_selection(
        conf_path=tmp_path / "missing.conf",
        opt_root=opt_root,
        override_path=override_file,
        consume_override=True,
    )
    assert sel_next.source == PRODUCTION_SOURCE
    assert sel_next.workspace_path is None
    assert sel_next.launch_file == "example_demo_hw.launch.py"

    # Build launch spec for workspace override isolates inherited production prefix paths.
    argv, _env, _log = build_worker_launch_spec(sel_once, base_env={"ROS_LOCALHOST_ONLY": "0"})
    assert argv[:2] == ["bash", "-c"]
    assert "unset AMENT_PREFIX_PATH" in argv[2]
    assert "example_factory_hw.launch.py" in argv[2]


def test_lifecycle_does_not_consume_override_when_blocked_by_ota_or_lock(tmp_path: Path, monkeypatch):
    opt_root = tmp_path / "opt"
    ws_install = tmp_path / "ws" / "install"
    ws_launch = ws_install / "share" / "bxi_example_py_elf3" / "launch" / "example_demo_hw.launch.py"
    ws_launch.parent.mkdir(parents=True)
    (ws_install / "setup.bash").write_text("# ws\n", encoding="utf-8")
    ws_launch.write_text("# launch\n", encoding="utf-8")

    override_file = tmp_path / "rl_override.json"
    override_file.write_text(
        f'{{"workspace": "{ws_install.as_posix()}", "once": true}}\n',
        encoding="utf-8",
    )
    monkeypatch.setenv("BXI_RL_OVERRIDE_FILE", str(override_file))
    monkeypatch.setenv("BXI_OPT_ROOT", str(opt_root))

    ctrl = RlLifecycleController(
        spawn_worker=lambda _sel: _FakeWorker(),
        ota_active_check=lambda: True,
    )
    assert ctrl.set_active(True)["code"] == "ota.task_running"
    assert override_file.is_file()

    # Now unblock OTA and start; override should be consumed and reflected in status.
    started_selections: list[RlSelection] = []
    ctrl2: RlLifecycleController | None = None
    worker = _FakeWorker(on_exit=lambda: ctrl2.on_control_owner("") if ctrl2 else None)
    ctrl2 = RlLifecycleController(
        spawn_worker=lambda sel: (started_selections.append(sel), worker)[1],
        ota_active_check=lambda: False,
    )
    Thread(target=lambda: (time.sleep(0.05), _signal_worker_ready(ctrl2)), daemon=True).start()
    res = ctrl2.set_active(True)
    assert res["success"] is True
    assert res["source"] == WORKSPACE_ONCE_SOURCE
    assert res["workspace"] == str(ws_install.resolve())
    assert not override_file.exists()
    assert len(started_selections) == 1 and started_selections[0].source == WORKSPACE_ONCE_SOURCE
    assert ctrl2.set_active(False)["success"] is True


# --------------------------------------------------------------------------- #
# 4. Reusable hardware reset client tests (worker.py)
# --------------------------------------------------------------------------- #


def _load_worker_module_with_stubs(monkeypatch, *, behaviors):
    """Import elf3.worker with lightweight ROS 2 stubs so tests run with or without rclpy."""
    import importlib
    import types

    created_nodes = []
    created_executors = []
    removed_futures = []
    call_index = {"i": 0}

    class _FakeResponse:
        def __init__(self, *, ok=True, code=0, active_owner="", message="ok"):
            self.is_success = ok
            self.error_code = code
            self.active_owner_id = active_owner
            self.message = message

    class _FakeFuture:
        def __init__(self, *, done=True, response=None):
            self._done = done
            self._response = response

        def done(self):
            return self._done

        def result(self):
            return self._response

    class _FakeClient:
        def __init__(self, service_name):
            self.service_name = service_name
            self.wait_calls = 0
            self.requests = []

        def wait_for_service(self, timeout_sec=0.1):
            del timeout_sec
            self.wait_calls += 1
            return True

        def call_async(self, request):
            idx = call_index["i"]
            call_index["i"] += 1
            self.requests.append(request)
            action = behaviors[idx]
            if action == "timeout":
                return _FakeFuture(done=False)
            if isinstance(action, Exception):
                raise action
            return _FakeFuture(done=True, response=_FakeResponse(**action))

        def remove_pending_request(self, future):
            removed_futures.append(future)

    class _FakeClientNode:
        def __init__(self, name):
            self.name = name
            self.destroyed = False
            self.clients = []

        def create_client(self, srv_type, service_name):
            del srv_type
            client = _FakeClient(service_name)
            self.clients.append(client)
            return client

        def destroy_node(self):
            self.destroyed = True

    class _FakeExecutor:
        def __init__(self, context=None):
            self.context = context
            self.nodes = []
            self.shutdown_called = False

        def add_node(self, node):
            self.nodes.append(node)

        def spin_until_future_complete(self, future, timeout_sec=None):
            del future, timeout_sec

        def shutdown(self):
            self.shutdown_called = True

    def _create_node(name, context=None, use_global_arguments=False):
        del context, use_global_arguments
        node = _FakeClientNode(name)
        created_nodes.append(node)
        return node

    def _make_executor(context=None):
        ex = _FakeExecutor(context=context)
        created_executors.append(ex)
        return ex

    fake_comm = types.ModuleType("communication")
    fake_comm_srv = types.ModuleType("communication.srv")

    class _FakeRobotReset:
        class Request:
            def __init__(self):
                self.reset_step = 0
                self.release = False
                self.header = types.SimpleNamespace(frame_id="")
                self.owner_id = ""
                self.lease_timeout_ms = 0
                self.force = False

    fake_comm_srv.RobotReset = _FakeRobotReset
    fake_comm.srv = fake_comm_srv

    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy.create_node = _create_node
    fake_rclpy_exec = types.ModuleType("rclpy.executors")
    fake_rclpy_exec.SingleThreadedExecutor = _make_executor
    fake_rclpy_qos = types.ModuleType("rclpy.qos")
    fake_rclpy_qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL=1)
    fake_rclpy_qos.QoSProfile = lambda **kw: kw
    fake_rclpy_sig = types.ModuleType("rclpy.signals")
    fake_rclpy_sig.SignalHandlerOptions = types.SimpleNamespace(NO=0)
    fake_std = types.ModuleType("std_msgs")
    fake_std_msg = types.ModuleType("std_msgs.msg")
    fake_std_msg.String = lambda data="": types.SimpleNamespace(data=data)
    fake_std.msg = fake_std_msg

    fake_ros_messages = types.ModuleType("bxi_example_py_elf3.elf3.ros_messages")
    fake_ros_messages.robot_reset_request = (
        lambda step, release, *, owner_id="", lease_timeout_ms=0: {
            "step": step,
            "release": release,
            "owner_id": owner_id,
            "lease_timeout_ms": lease_timeout_ms,
        }
    )

    for mod_name, mod_obj in (
        ("communication", fake_comm),
        ("communication.srv", fake_comm_srv),
        ("rclpy", fake_rclpy),
        ("rclpy.executors", fake_rclpy_exec),
        ("rclpy.qos", fake_rclpy_qos),
        ("rclpy.signals", fake_rclpy_sig),
        ("std_msgs", fake_std),
        ("std_msgs.msg", fake_std_msg),
        ("bxi_example_py_elf3.elf3.ros_messages", fake_ros_messages),
    ):
        monkeypatch.setitem(sys.modules, mod_name, mod_obj)

    monkeypatch.delitem(sys.modules, "bxi_example_py_elf3.elf3.worker", raising=False)
    worker_mod = importlib.import_module("bxi_example_py_elf3.elf3.worker")
    return worker_mod, created_nodes, created_executors, removed_futures


class _FakeParentNode:
    def __init__(self, topic_prefix: str = "hardware/", owner_id: str = "host:demo:1:wid"):
        self.topic_prefix = topic_prefix
        self.owner_id = owner_id
        self._startup_cancel_event = Event()
        self.context = type("_Ctx", (), {"ok": lambda _self: True})()
        self.logs: list[str] = []

    def get_name(self) -> str:
        return "bxi_example_py_elf3_demo"

    def get_logger(self):
        logs = self.logs
        return type(
            "_Log",
            (),
            {
                "info": lambda _self, msg: logs.append(f"INFO:{msg}"),
                "error": lambda _self, msg: logs.append(f"ERROR:{msg}"),
            },
        )()


def test_reset_hardware_reuses_single_client_across_steps_and_closes(monkeypatch):
    worker_mod, created_nodes, created_executors, _ = _load_worker_module_with_stubs(
        monkeypatch,
        behaviors=[
            {"ok": True, "active_owner": "host:demo:1:wid"},
            {"ok": True, "active_owner": "host:demo:1:wid"},
            {"ok": True, "active_owner": ""},
        ],
    )
    parent = _FakeParentNode()
    worker_mod.prepare_reset_client(parent)
    assert len(created_nodes) == 1
    assert len(created_executors) == 1

    r1 = worker_mod.reset_hardware(parent, 1, timeout=5.0)
    r_hold = worker_mod.reset_hardware(parent, 1, timeout=2.0, release=False)
    released = worker_mod.release_hardware(parent)

    assert r1.success is True
    assert r_hold.success is True
    assert released is True
    # All RPCs (step=1 default release=True, step=1 release=False, step=0) reuse one client.
    assert len(created_nodes) == 1
    assert len(created_executors) == 1
    assert created_nodes[0].destroyed is False
    reqs = created_nodes[0].clients[0].requests
    assert [req["step"] for req in reqs] == [1, 1, 0]
    assert [req["release"] for req in reqs] == [True, False, False]

    worker_mod.close_reset_client(parent)
    assert created_nodes[0].destroyed is True
    assert created_executors[0].shutdown_called is True


def test_reset_hardware_timeout_clears_pending_request_and_rebuilds_on_error(monkeypatch):
    worker_mod, created_nodes, created_executors, removed_futures = _load_worker_module_with_stubs(
        monkeypatch,
        behaviors=[
            "timeout",
            RuntimeError("rmw transport error"),
            {"ok": True, "active_owner": ""},
        ],
    )
    parent = _FakeParentNode()

    # 1) Timeout clears pending request slot and keeps reusable client alive.
    res_timeout = worker_mod.reset_hardware(parent, 1, timeout=1.0)
    assert res_timeout.success is False
    assert res_timeout.timed_out is True
    assert res_timeout.outcome_unknown is True
    assert len(removed_futures) == 1
    assert len(created_nodes) == 1
    assert created_nodes[0].destroyed is False

    # 2) Transport error discards broken client so subsequent step=0 rebuilds cleanly.
    res_err = worker_mod.reset_hardware(parent, 1, timeout=1.0)
    assert res_err.success is False
    assert res_err.error_code == -1
    assert created_nodes[0].destroyed is True
    assert created_executors[0].shutdown_called is True

    # 3) Next release_hardware creates a fresh client and succeeds.
    assert worker_mod.release_hardware(parent) is True
    assert len(created_nodes) == 2
    assert created_nodes[1].destroyed is False

    worker_mod.close_reset_client(parent)
    assert created_nodes[1].destroyed is True
    assert created_executors[1].shutdown_called is True
