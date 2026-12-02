"""Functional tests for ModNodeManager process lifecycle, restarts, shutdown and states."""

from __future__ import annotations

from collections.abc import Callable
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Any

import pytest
import yaml

from bxi_example_py_elf3.framework.platform.cpu_affinity import (
    CpuAffinityRole,
    CpuAffinitySpec,
)
from bxi_example_py_elf3.framework.runtime.logging import (
    LoggingConfig,
    ScopedLoggers,
)
from bxi_example_py_elf3.framework.runtime.mod_nodes import (
    EnvironmentEdit,
    ModNodeManager,
    ModNodeSpec,
)
from bxi_example_py_elf3.framework.runtime.runtime_profiles import ResolvedRuntime


# ---------------------------------------------------------------------------
# Lightweight real-process and logger/executor test helpers
# ---------------------------------------------------------------------------


class _RecordingLogger:
    def __init__(self, name: str, sink: list[tuple[str, str, str]]) -> None:
        self.name = name
        self._sink = sink
        self.level = 20

    def get_child(self, name: str) -> "_RecordingLogger":
        return _RecordingLogger(name, self._sink)

    def set_level(self, level: int) -> None:
        self.level = level

    def debug(self, msg: str) -> None:
        self._sink.append((self.name, "debug", msg))

    def info(self, msg: str) -> None:
        self._sink.append((self.name, "info", msg))

    def warning(self, msg: str) -> None:
        self._sink.append((self.name, "warning", msg))

    def error(self, msg: str) -> None:
        self._sink.append((self.name, "error", msg))

    def fatal(self, msg: str) -> None:
        self._sink.append((self.name, "fatal", msg))


def _make_loggers() -> tuple[ScopedLoggers, list[tuple[str, str, str]]]:
    records: list[tuple[str, str, str]] = []
    root = _RecordingLogger("root", records)
    return ScopedLoggers(root, LoggingConfig()), records


class _DummyNode:
    def __init__(self, name: str, *, fail_destroy: bool = False) -> None:
        self.name = name
        self.fail_destroy = fail_destroy
        self.destroyed = 0

    def destroy_node(self) -> None:
        self.destroyed += 1
        if self.fail_destroy:
            raise RuntimeError("destroy boom")


class _DummyExecutor:
    def __init__(
        self,
        *,
        reject_add: bool = False,
        fail_add: bool = False,
        fail_remove: bool = False,
    ) -> None:
        self.reject_add = reject_add
        self.fail_add = fail_add
        self.fail_remove = fail_remove
        self.nodes: list[object] = []
        self.removed: list[object] = []

    def add_node(self, node: object) -> bool:
        if self.fail_add:
            raise RuntimeError("add boom")
        if self.reject_add:
            return False
        self.nodes.append(node)
        return True

    def remove_node(self, node: object) -> None:
        if self.fail_remove:
            raise RuntimeError("remove boom")
        self.removed.append(node)
        if node in self.nodes:
            self.nodes.remove(node)


def _write_script(
    root: Path,
    rel_path: str,
    body: str,
    *,
    executable: bool = True,
) -> Path:
    path = root / rel_path
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(body, encoding="utf-8")
    if executable:
        path.chmod(0o755)
    return path


def _wait_until(
    predicate: Callable[[], bool],
    *,
    timeout: float = 10.0,
    interval: float = 0.02,
    on_tick: Callable[[], None] | None = None,
) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if on_tick is not None:
            on_tick()
        if predicate():
            return True
        time.sleep(interval)
    if on_tick is not None:
        on_tick()
    return predicate()


def _make_spec(
    tmp_path: Path,
    local_name: str,
    *,
    mod_id: str = "acme.test",
    execution: str = "process",
    runtime: str = "command",
    lifecycle: str = "mod",
    states: tuple[str, ...] = (),
    entrypoint: str = "script.py",
    executable_path: Path | None = None,
    interpreter: str | None = sys.executable,
    arguments: tuple[str, ...] = (),
    params: dict[str, object] | None = None,
    remappings: dict[str, str] | None = None,
    namespace: str = "",
    environment: dict[str, EnvironmentEdit] | None = None,
    cwd: Path | None = None,
    depends_on: tuple[str, ...] = (),
    restart_max_attempts: int = 0,
    restart_delay: float = 0.05,
    restart_non_retryable_exit_codes: tuple[int, ...] = (),
    shutdown_signal: signal.Signals = signal.SIGTERM,
    shutdown_terminate_after: float | None = None,
    shutdown_kill_after: float = 1.0,
    factory: Any = None,
    unavailable_error: str | None = None,
    warnings: tuple[str, ...] = (),
    resolved_runtime: ResolvedRuntime | None = None,
) -> ModNodeSpec:
    node_id = f"{mod_id}/{local_name}"
    return ModNodeSpec(
        id=node_id,
        mod_id=mod_id,
        local_name=local_name,
        node_name=node_id.replace(".", "_").replace("/", "_"),
        mod_root=tmp_path,
        manifest_path=tmp_path / "mod.yaml",
        entrypoint=entrypoint,
        execution=execution,
        lifecycle=lifecycle,
        states=states,
        params=params or {},
        manifest={"label": f"Node {local_name}"},
        restart_max_attempts=restart_max_attempts,
        restart_delay=restart_delay,
        restart_non_retryable_exit_codes=restart_non_retryable_exit_codes,
        factory=factory,
        runtime=runtime,
        arguments=arguments,
        remappings=remappings or {},
        namespace=namespace,
        executable_path=executable_path,
        interpreter=interpreter,
        environment=environment or {},
        cwd=cwd,
        depends_on=depends_on,
        shutdown_signal=shutdown_signal,
        shutdown_terminate_after=shutdown_terminate_after,
        shutdown_kill_after=shutdown_kill_after,
        unavailable_error=unavailable_error,
        warnings=warnings,
        resolved_runtime=resolved_runtime or ResolvedRuntime(name="host", mode="host"),
        cpu_affinity=CpuAffinitySpec(role=CpuAffinityRole.SHARED),
    )


def _snapshot_map(manager: ModNodeManager) -> dict[str, dict[str, object]]:
    return {str(item["id"]): item for item in manager.snapshot()}


def _can_prepare(manager: ModNodeManager, state_name: str) -> bool:
    try:
        manager.prepare_state(state_name)
        return True
    except RuntimeError as exc:
        if "is still stopping" in str(exc):
            return False
        raise


# ---------------------------------------------------------------------------
# 1. Constructor validation & _ModRuntimeWorker edge cases
# ---------------------------------------------------------------------------


def test_manager_init_validation_and_empty_lifecycle(tmp_path: Path) -> None:
    loggers, _ = _make_loggers()

    # Empty manager starts, polls, prepares and closes cleanly
    empty_mgr = ModNodeManager((), loggers=loggers)
    empty_mgr.start()
    assert empty_mgr.request_prepare_state("acme.test/s1") == "ready"
    assert empty_mgr.state_preparation_status("acme.test/s1") == ("ready", None)
    empty_mgr.cancel_prepared_state_async("acme.test/s1")
    empty_mgr.finish_transition_async("acme.test/s1", "acme.test/s2")
    empty_mgr.poll()
    assert empty_mgr.snapshot() == []
    empty_mgr.close()
    empty_mgr.close()  # idempotent
    empty_mgr.poll()  # no-op after close

    # Duplicate node ids
    s1 = _make_spec(tmp_path, "dup", execution="in_process", runtime="python")
    with pytest.raises(ValueError, match="duplicate Mod node ids"):
        ModNodeManager((s1, s1), loggers=loggers)

    # Unknown dependency
    s_bad_dep = _make_spec(
        tmp_path,
        "child",
        execution="in_process",
        runtime="python",
        depends_on=("acme.test/ghost",),
    )
    with pytest.raises(ValueError, match="depends on unknown node"):
        ModNodeManager((s_bad_dep,), loggers=loggers)

    # Dependency cycle
    ca = _make_spec(
        tmp_path,
        "a",
        execution="in_process",
        runtime="python",
        depends_on=("acme.test/b",),
    )
    cb = _make_spec(
        tmp_path,
        "b",
        execution="in_process",
        runtime="python",
        depends_on=("acme.test/a",),
    )
    with pytest.raises(ValueError, match="Mod node dependency cycle"):
        ModNodeManager((ca, cb), loggers=loggers)


# ---------------------------------------------------------------------------
# 2. Command node real process startup, environment edits, expansion & cwd
# ---------------------------------------------------------------------------


def test_command_node_real_process_env_edits_cwd_and_args(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("INHERITED_DROP", "should-disappear")
    monkeypatch.setenv("BASE_SEED", "seed-val")

    existing_dir = tmp_path / "exists_dir"
    existing_dir.mkdir()
    work_dir = tmp_path / "work_subdir"
    work_dir.mkdir()
    report_file = tmp_path / "probe_report.json"

    script = _write_script(
        tmp_path,
        "probe.py",
        f"""
import json, os, signal, sys, time
report = {{
    "cwd": os.getcwd(),
    "argv": sys.argv[1:],
    "BXI_MOD_ID": os.environ.get("BXI_MOD_ID"),
    "BXI_NODE_ID": os.environ.get("BXI_NODE_ID"),
    "BXI_LOG_SCOPE": os.environ.get("BXI_LOG_SCOPE"),
    "BXI_MOD_ROOT": os.environ.get("BXI_MOD_ROOT"),
    "PYTHONDONTWRITEBYTECODE": os.environ.get("PYTHONDONTWRITEBYTECODE"),
    "PYTHONUNBUFFERED": os.environ.get("PYTHONUNBUFFERED"),
    "INHERITED_DROP": os.environ.get("INHERITED_DROP"),
    "GREETING": os.environ.get("GREETING"),
    "CUSTOM_PATH": os.environ.get("CUSTOM_PATH"),
}}
with open({str(report_file)!r}, "w", encoding="utf-8") as fh:
    json.dump(report, fh)
print("probe-ready", flush=True)
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
while True:
    time.sleep(0.05)
""".lstrip(),
    )

    spec = _make_spec(
        tmp_path,
        "probe",
        executable_path=script,
        interpreter="python3",
        arguments=("--seed=${BASE_SEED}", "--fallback=${UNSET_VAR:-defval}"),
        cwd=work_dir,
        environment={
            "INHERITED_DROP": EnvironmentEdit(unset=True),
            "GREETING": EnvironmentEdit(value="hi-$BASE_SEED-${MISSING:-ok}"),
            "CUSTOM_PATH": EnvironmentEdit(
                value=str(work_dir),
                prepend=(str(existing_dir), str(tmp_path / "missing_dir")),
                append=(str(tmp_path),),
                separator=";",
                existing_only=True,
            ),
        },
        warnings=("startup advisory",),
    )

    loggers, logs = _make_loggers()
    mgr = ModNodeManager((spec,), loggers=loggers)
    try:
        mgr.start()
        assert _wait_until(report_file.is_file, timeout=10.0)
        data = json.loads(report_file.read_text(encoding="utf-8"))
        assert Path(data["cwd"]).resolve() == work_dir.resolve()
        assert data["argv"] == ["--seed=seed-val", "--fallback=defval"]
        assert data["BXI_MOD_ID"] == "acme.test"
        assert data["BXI_NODE_ID"] == "acme.test/probe"
        assert data["BXI_LOG_SCOPE"] == "mod.acme.test.node.probe"
        assert Path(data["BXI_MOD_ROOT"]).resolve() == tmp_path.resolve()
        assert data["PYTHONDONTWRITEBYTECODE"] == "1"
        assert data["PYTHONUNBUFFERED"] == "1"
        assert data["INHERITED_DROP"] is None
        assert data["GREETING"] == "hi-seed-val-ok"
        assert data["CUSTOM_PATH"] == f"{existing_dir};{work_dir};{tmp_path}"

        snap = _snapshot_map(mgr)["acme.test/probe"]
        assert snap["status"] == "running"
        assert snap["warnings"] == ["startup advisory"]
        assert any("startup advisory" in msg for _, lvl, msg in logs if lvl == "warning")
    finally:
        mgr.close()


# ---------------------------------------------------------------------------
# 3. Graceful shutdown, SIGINT->SIGTERM escalation, and SIGKILL process group
# ---------------------------------------------------------------------------


def test_process_shutdown_escalation_and_sigkill_process_group_reap(
    tmp_path: Path,
) -> None:
    # Case A: Ignores SIGINT, exits cleanly on SIGTERM after terminate_after
    term_marker = tmp_path / "got_sigterm.txt"
    escalate_script = _write_script(
        tmp_path,
        "ignore_sigint.py",
        f"""
import signal, sys, time
signal.signal(signal.SIGINT, signal.SIG_IGN)
def on_term(signum, frame):
    with open({str(term_marker)!r}, "w", encoding="utf-8") as fh:
        fh.write("sigterm")
    sys.exit(0)
signal.signal(signal.SIGTERM, on_term)
while True:
    time.sleep(0.05)
""".lstrip(),
    )

    # Case B: Ignores SIGTERM and spawns a child process in same process group;
    # manager must SIGKILL the entire process group after kill_after!
    child_pid_file = tmp_path / "grandchild.pid"
    stubborn_script = _write_script(
        tmp_path,
        "stubborn.py",
        f"""
import signal, subprocess, sys, time
signal.signal(signal.SIGTERM, signal.SIG_IGN)
child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
with open({str(child_pid_file)!r}, "w", encoding="utf-8") as fh:
    fh.write(str(child.pid))
while True:
    time.sleep(0.05)
""".lstrip(),
    )

    spec_esc = _make_spec(
        tmp_path,
        "esc",
        lifecycle="state",
        states=("acme.test/s1",),
        executable_path=escalate_script,
        shutdown_signal=signal.SIGINT,
        shutdown_terminate_after=0.08,
        shutdown_kill_after=0.6,
    )
    spec_kill = _make_spec(
        tmp_path,
        "stubborn",
        lifecycle="state",
        states=("acme.test/s1",),
        executable_path=stubborn_script,
        shutdown_signal=signal.SIGTERM,
        shutdown_kill_after=0.12,
    )

    loggers, logs = _make_loggers()
    mgr = ModNodeManager((spec_esc, spec_kill), loggers=loggers)
    try:
        mgr.start()
        mgr.activate_initial_state("acme.test/s1")
        assert _wait_until(child_pid_file.is_file, timeout=10.0)
        grandchild_pid = int(child_pid_file.read_text(encoding="utf-8").strip())

        # Transition away from s1 -> non-blocking stop, then poll() drives escalation & SIGKILL
        mgr.finish_transition("acme.test/s1", "acme.test/s2")

        def _pid_gone(pid: int) -> bool:
            try:
                os.kill(pid, 0)
                return False
            except ProcessLookupError:
                return True

        assert _wait_until(
            lambda: term_marker.is_file() and _pid_gone(grandchild_pid),
            timeout=10.0,
            on_tick=mgr.poll,
        )
        # Re-prepare s1 to confirm stopping processes were completely cleared and node restarts cleanly
        assert _wait_until(
            lambda: _can_prepare(mgr, "acme.test/s1"),
            timeout=10.0,
            on_tick=mgr.poll,
        )
        assert _snapshot_map(mgr)["acme.test/stubborn"]["status"] == "running"
    finally:
        mgr.close()

    # Wait on close() guarantees the stubborn process group is dead after close() returns
    assert _wait_until(lambda: _pid_gone(int(child_pid_file.read_text(encoding="utf-8").strip())), timeout=10.0)


# ---------------------------------------------------------------------------
# 4. Crash restart backoff, restart limit fault, non-retryable exit & cascade
# ---------------------------------------------------------------------------


def test_crash_restart_backoff_limit_and_dependent_cascade_fault(
    tmp_path: Path,
) -> None:
    count_file = tmp_path / "runs.txt"
    crash_script = _write_script(
        tmp_path,
        "crasher.py",
        f"""
import time, sys
with open({str(count_file)!r}, "a", encoding="utf-8") as fh:
    fh.write("run\\n")
time.sleep(0.03)
sys.exit(7)
""".lstrip(),
    )
    dep_script = _write_script(
        tmp_path,
        "dependent.py",
        "import signal, sys, time\nsignal.signal(signal.SIGTERM, lambda *_: sys.exit(0))\nwhile True: time.sleep(0.05)\n",
    )

    spec_up = _make_spec(
        tmp_path,
        "upstream",
        executable_path=crash_script,
        restart_max_attempts=2,
        restart_delay=0.02,
        shutdown_kill_after=0.5,
    )
    spec_down = _make_spec(
        tmp_path,
        "downstream",
        executable_path=dep_script,
        depends_on=("acme.test/upstream",),
        shutdown_kill_after=0.5,
    )

    loggers, logs = _make_loggers()
    mgr = ModNodeManager((spec_up, spec_down), loggers=loggers)
    try:
        mgr.start()
        # Poll until upstream hits restart limit (1 initial + 2 restarts = 3 runs) and faults
        seen_restarting = False

        def _tick() -> None:
            nonlocal seen_restarting
            mgr.poll()
            if _snapshot_map(mgr)["acme.test/upstream"]["status"] == "restarting":
                seen_restarting = True

        assert _wait_until(
            lambda: _snapshot_map(mgr)["acme.test/upstream"]["status"] == "faulted",
            timeout=15.0,
            on_tick=_tick,
        )
        assert seen_restarting is True
        runs = count_file.read_text(encoding="utf-8").splitlines()
        assert len(runs) == 3

        snaps = _snapshot_map(mgr)
        assert snaps["acme.test/upstream"]["status"] == "faulted"
        assert snaps["acme.test/upstream"]["restart_attempts"] == 2
        assert "restart limit reached" in str(snaps["acme.test/upstream"]["error"])
        # Downstream dependent must be cascade-stopped and faulted!
        assert snaps["acme.test/downstream"]["status"] == "faulted"
        assert "stopped because dependency 'acme.test/upstream' faulted" in str(
            snaps["acme.test/downstream"]["error"]
        )
        assert any("restarted Mod node" in msg for _, lvl, msg in logs if lvl == "info")
    finally:
        mgr.close()


def test_non_retryable_exit_code_and_restart_spawn_failure(tmp_path: Path) -> None:
    nonretry_script = _write_script(
        tmp_path,
        "nonretry.py",
        "import time, sys\ntime.sleep(0.03)\nsys.exit(42)\n",
    )
    vanishing_script = _write_script(
        tmp_path,
        "vanish.py",
        "import os, time, sys\ntime.sleep(0.03)\nsys.exit(3)\n",
    )

    spec_nr = _make_spec(
        tmp_path,
        "nonretry",
        executable_path=nonretry_script,
        restart_max_attempts=5,
        restart_delay=0.02,
        restart_non_retryable_exit_codes=(42,),
    )
    # Use a custom interpreter path that we delete after first startup so restart spawn fails
    fake_interp = _write_script(
        tmp_path,
        "temp_py.sh",
        f"#!/bin/sh\nexec {sys.executable} \"$@\"\n",
    )
    spec_sf = _make_spec(
        tmp_path,
        "spawnfail",
        executable_path=vanishing_script,
        interpreter=str(fake_interp),
        restart_max_attempts=2,
        restart_delay=0.02,
    )

    loggers, _ = _make_loggers()
    mgr = ModNodeManager((spec_nr, spec_sf), loggers=loggers)
    try:
        mgr.start()
        # Remove interpreter so subsequent restart attempts fail inside _spawn_process
        fake_interp.unlink()

        assert _wait_until(
            lambda: (
                _snapshot_map(mgr)["acme.test/nonretry"]["status"] == "faulted"
                and _snapshot_map(mgr)["acme.test/spawnfail"]["status"] == "faulted"
            ),
            timeout=15.0,
            on_tick=mgr.poll,
        )
        snaps = _snapshot_map(mgr)
        assert snaps["acme.test/nonretry"]["restart_attempts"] == 0
        assert "non-retryable code 42" in str(snaps["acme.test/nonretry"]["error"])
        assert "restart failed" in str(snaps["acme.test/spawnfail"]["error"])
    finally:
        mgr.close()


def test_startup_immediate_exit_aborts_and_cleans_up(tmp_path: Path) -> None:
    instant_fail = _write_script(
        tmp_path,
        "instant_fail.py",
        "import sys; sys.exit(9)\n",
    )
    # Wait slightly inside custom process_factory wrapper so poll() sees immediate exit reliably
    def _wait_briefly_popen(*args: Any, **kwargs: Any) -> subprocess.Popen[bytes]:
        proc = subprocess.Popen(*args, **kwargs)
        proc.wait(timeout=5.0)
        return proc

    spec = _make_spec(tmp_path, "boom", executable_path=instant_fail)
    loggers, _ = _make_loggers()
    mgr = ModNodeManager((spec,), loggers=loggers, process_factory=_wait_briefly_popen)
    with pytest.raises(RuntimeError, match="exited during startup with code 9"):
        mgr.start()
    # start() failure automatically closes the manager
    with pytest.raises(RuntimeError, match="manager is closed"):
        mgr.activate_initial_state("acme.test/s1")


# ---------------------------------------------------------------------------
# 5. State lifecycle (sync & async) + in-process nodes + executor attach/detach
# ---------------------------------------------------------------------------


def test_in_process_nodes_executor_and_sync_async_state_lifecycle(
    tmp_path: Path,
) -> None:
    created: dict[str, list[_DummyNode]] = {"mod": [], "s1": [], "s2": []}

    def _mk_factory(bucket: str, *, fail_destroy: bool = False) -> Callable[[Any], _DummyNode]:
        def _factory(ctx: Any) -> _DummyNode:
            node = _DummyNode(ctx.node_id, fail_destroy=fail_destroy)
            created[bucket].append(node)
            return node

        return _factory

    spec_mod = _make_spec(
        tmp_path,
        "mod_node",
        execution="in_process",
        runtime="python",
        lifecycle="mod",
        factory=_mk_factory("mod"),
    )
    spec_s1 = _make_spec(
        tmp_path,
        "s1_node",
        execution="in_process",
        runtime="python",
        lifecycle="state",
        states=("acme.test/s1",),
        factory=_mk_factory("s1"),
    )
    spec_s2 = _make_spec(
        tmp_path,
        "s2_node",
        execution="in_process",
        runtime="python",
        lifecycle="state",
        states=("acme.test/s2",),
        factory=_mk_factory("s2", fail_destroy=True),
    )
    spec_unavail = _make_spec(
        tmp_path,
        "bad_s3",
        execution="in_process",
        runtime="python",
        lifecycle="state",
        states=("acme.test/s3",),
        unavailable_error="missing hardware",
    )

    loggers, logs = _make_loggers()
    mgr = ModNodeManager((spec_mod, spec_s1, spec_s2, spec_unavail), loggers=loggers)
    executor = _DummyExecutor()
    try:
        mgr.start()
        assert len(created["mod"]) == 1
        assert _snapshot_map(mgr)["acme.test/bad_s3"]["status"] == "unavailable"
        assert _snapshot_map(mgr)["acme.test/s1_node"]["status"] == "stopped"

        # Attach executor (idempotent on same executor, error on different executor)
        mgr.attach_executor(executor)
        mgr.attach_executor(executor)
        assert created["mod"][0] in executor.nodes
        with pytest.raises(RuntimeError, match="already attached"):
            mgr.attach_executor(_DummyExecutor())

        # Activate initial state s1 -> s1_node starts and auto-attaches to executor
        mgr.activate_initial_state("acme.test/s1")
        assert len(created["s1"]) == 1
        assert created["s1"][0] in executor.nodes

        # Sync prepare_state idempotency + cancel_prepared_state
        mgr.prepare_state("acme.test/s1")  # already active -> no-op
        mgr.prepare_state("acme.test/s2")
        assert len(created["s2"]) == 1
        assert created["s2"][0] in executor.nodes
        mgr.cancel_prepared_state("acme.test/s2")
        # Detached immediately; instance destruction deferred by ~0.1s while executor is attached
        assert created["s2"][0] in executor.removed
        assert _wait_until(
            lambda: created["s2"][0].destroyed == 1,
            timeout=2.0,
            on_tick=mgr.poll,
        )
        assert any("failed to destroy Mod node" in msg for _, lvl, msg in logs if lvl == "warning")

        # Async state preparation: s3 (unavailable -> failed), s_none (no nodes -> ready), s2 (loading -> ready)
        assert mgr.request_prepare_state("acme.test/s3") == "failed"
        status_s3, err_s3 = mgr.state_preparation_status("acme.test/s3")
        assert status_s3 == "failed" and err_s3 is not None

        assert mgr.request_prepare_state("acme.test/no_nodes_state") == "ready"
        assert mgr.state_preparation_status("acme.test/no_nodes_state") == ("ready", None)

        req_status = mgr.request_prepare_state("acme.test/s2")
        assert req_status in ("loading", "ready")
        assert _wait_until(
            lambda: mgr.state_preparation_status("acme.test/s2")[0] == "ready",
            timeout=2.0,
        )
        # Re-requesting already prepared state returns "ready" immediately
        assert mgr.request_prepare_state("acme.test/s2") == "ready"

        # Async finish transition s1 -> s2
        mgr.finish_transition_async("acme.test/s1", "acme.test/s2")
        assert _wait_until(
            lambda: _snapshot_map(mgr)["acme.test/s1_node"]["status"] == "stopped",
            timeout=2.0,
            on_tick=mgr.poll,
        )
        assert _snapshot_map(mgr)["acme.test/s2_node"]["status"] == "running"

        # Async cancel prepared state
        mgr.request_prepare_state("acme.test/s1")
        mgr.cancel_prepared_state_async("acme.test/s1")
        assert _wait_until(
            lambda: _snapshot_map(mgr)["acme.test/s1_node"]["status"] == "stopped",
            timeout=2.0,
            on_tick=mgr.poll,
        )

        # Detach executor (and idempotent second call)
        mgr.detach_executor()
        mgr.detach_executor()
        assert not executor.nodes
    finally:
        mgr.close()


def test_in_process_errors_executor_rollback_and_factory_failures(
    tmp_path: Path,
) -> None:
    loggers, logs = _make_loggers()

    # 1) Missing in-process factory
    s_nofact = _make_spec(
        tmp_path, "nofact", execution="in_process", runtime="python", factory=None
    )
    mgr1 = ModNodeManager((s_nofact,), loggers=loggers)
    with pytest.raises(RuntimeError, match="has no in-process factory"):
        mgr1.start()

    # 2) Factory returns object without destroy_node
    s_badobj = _make_spec(
        tmp_path,
        "badobj",
        execution="in_process",
        runtime="python",
        factory=lambda ctx: object(),
    )
    mgr2 = ModNodeManager((s_badobj,), loggers=loggers)
    with pytest.raises(TypeError, match="must return an rclpy Node"):
        mgr2.start()

    # 3) Executor rejects second node during attach -> rolls back first node
    nodes_created: list[_DummyNode] = []

    def _ok_factory(ctx: Any) -> _DummyNode:
        n = _DummyNode(ctx.node_id)
        nodes_created.append(n)
        return n

    s_a = _make_spec(
        tmp_path, "na", execution="in_process", runtime="python", factory=_ok_factory
    )
    s_b = _make_spec(
        tmp_path, "nb", execution="in_process", runtime="python", factory=_ok_factory
    )
    mgr3 = ModNodeManager((s_a, s_b), loggers=loggers)
    try:
        mgr3.start()

        class _FailSecondExecutor(_DummyExecutor):
            def add_node(self, node: object) -> bool:
                if len(self.nodes) == 1:
                    return False
                return super().add_node(node)

        exec_fail = _FailSecondExecutor()
        with pytest.raises(RuntimeError, match="executor rejected Mod node"):
            mgr3.attach_executor(exec_fail)
        # First node was rolled back
        assert exec_fail.removed == [nodes_created[0]]

        # Attach working executor with failing remove_node -> detach logs warning without crashing
        exec_bad_rm = _DummyExecutor(fail_remove=True)
        mgr3.attach_executor(exec_bad_rm)
        mgr3.detach_executor()
        assert any("failed to detach Mod node" in msg for _, lvl, msg in logs if lvl == "warning")
    finally:
        mgr3.close()

    # 4) Failing state node during activate_initial_state & prepare_state rolls back cleanly
    s_fail_state = _make_spec(
        tmp_path,
        "fail_st",
        execution="in_process",
        runtime="python",
        lifecycle="state",
        states=("acme.test/bad",),
        factory=lambda ctx: (_ for _ in ()).throw(RuntimeError("state node boom")),
    )
    mgr4 = ModNodeManager((s_fail_state,), loggers=loggers)
    try:
        mgr4.start()
        with pytest.raises(RuntimeError, match="state node boom"):
            mgr4.activate_initial_state("acme.test/bad")
        with pytest.raises(RuntimeError, match="state node boom"):
            mgr4.prepare_state("acme.test/bad")
        # Async prepare records error and reports failed
        mgr4.request_prepare_state("acme.test/bad")
        assert _wait_until(
            lambda: mgr4.state_preparation_status("acme.test/bad")[0] == "failed",
            timeout=2.0,
        )
        _, err = mgr4.state_preparation_status("acme.test/bad")
        assert err is not None and "state node boom" in str(err)
    finally:
        mgr4.close()


# ---------------------------------------------------------------------------
# 6. Process spawn variants: python/executable/ros, params-file, bundled-python,
#    isolated runtime & dependency unavailability errors
# ---------------------------------------------------------------------------


def test_spawn_variants_ros_params_file_python_isolated_and_interpreter_errors(
    tmp_path: Path,
) -> None:
    captured: list[tuple[list[str], dict[str, Any]]] = []

    class _FakeProc:
        def __init__(self) -> None:
            self.pid = 999999
            self.stdout = None
            self.stderr = None
            self._alive = True

        def poll(self) -> int | None:
            return None if self._alive else 0

        def send_signal(self, sig: signal.Signals) -> None:
            self._alive = False

    def _capture_popen(cmd: list[str], **kwargs: Any) -> Any:
        captured.append((list(cmd), dict(kwargs)))
        return _FakeProc()

    # Create a real portable python wrapper path for isolated python & bundled-python tests
    port_root = tmp_path / "portable_rt"
    port_py = _write_script(
        port_root,
        "python/bin/python3",
        f"#!/bin/sh\nexec {sys.executable} \"$@\"\n",
    )
    isolated_rt = ResolvedRuntime(
        name="port",
        mode="portable",
        root=port_root,
        python_executable=port_py,
        isolated=True,
    )

    bin_path = _write_script(tmp_path, "my_ros_bin", "#!/bin/sh\nexit 0\n")
    cmd_script = _write_script(tmp_path, "cmd.py", "print('hi')\n")

    spec_ros = _make_spec(
        tmp_path,
        "ros_node",
        runtime="ros",
        executable_path=bin_path,
        interpreter=None,
        arguments=("--extra",),
        namespace="/robot/arm",
        remappings={"in_topic": "/mapped_in"},
        params={"kp": 12.5, "enabled": True},
    )
    spec_py_iso = _make_spec(
        tmp_path,
        "py_iso",
        runtime="python",
        execution="process",
        interpreter=None,
        resolved_runtime=isolated_rt,
    )
    spec_bundled = _make_spec(
        tmp_path,
        "cmd_bundled",
        runtime="command",
        executable_path=cmd_script,
        interpreter="bundled-python",
        resolved_runtime=isolated_rt,
    )

    spec_ros_cached = _make_spec(
        tmp_path,
        "ros_cached",
        runtime="ros",
        lifecycle="state",
        states=("acme.test/s_ros_cache",),
        executable_path=bin_path,
        interpreter=None,
        params={"kp": 1.0},
    )

    loggers, _ = _make_loggers()
    mgr = ModNodeManager(
        (spec_ros, spec_py_iso, spec_bundled, spec_ros_cached),
        loggers=loggers,
        process_factory=_capture_popen,
    )
    param_dir: Path | None = None
    try:
        mgr.start()
        assert len(captured) == 3

        # 1) ROS / executable command line & generated YAML params file
        ros_cmd, ros_kwargs = captured[0]
        assert ros_cmd[0] == str(bin_path)
        assert "--ros-args" in ros_cmd
        assert f"__node:={spec_ros.node_name}" in ros_cmd
        assert "__ns:=/robot/arm" in ros_cmd
        assert "in_topic:=/mapped_in" in ros_cmd
        params_idx = ros_cmd.index("--params-file") + 1
        params_path = Path(ros_cmd[params_idx])
        assert params_path.is_file()
        param_dir = params_path.parent
        loaded_params = yaml.safe_load(params_path.read_text(encoding="utf-8"))
        assert loaded_params == {
            f"/robot/arm/{spec_ros.node_name}": {
                "ros__parameters": {"kp": 12.5, "enabled": True}
            }
        }
        assert ros_kwargs["cwd"] == str(tmp_path)

        # 2) Isolated python process runner command & trimmed PYTHONPATH
        py_cmd, py_kwargs = captured[1]
        assert py_cmd[0] == str(port_py)
        assert "bxi_example_py_elf3.framework.runtime.mod_node_runner" in py_cmd
        assert "--manifest" in py_cmd and "--node" in py_cmd
        assert py_kwargs["env"]["PYTHONNOUSERSITE"] == "1"

        # 3) Command with bundled-python uses portable python_executable
        cmd_cmd, _ = captured[2]
        assert cmd_cmd[0] == str(port_py)
        assert cmd_cmd[1] == str(cmd_script)
        # Verify second prepare of state-scoped ros_cached reuses cached parameter file
        mgr.prepare_state("acme.test/s_ros_cache")
        mgr.cancel_prepared_state("acme.test/s_ros_cache")
        mgr.poll()
        mgr.prepare_state("acme.test/s_ros_cache")
        cached_cmds = [
            cmd for cmd, _ in captured
            if f"__node:={spec_ros_cached.node_name}" in cmd
        ]
        assert len(cached_cmds) == 2
        assert (
            cached_cmds[0][cached_cmds[0].index("--params-file") + 1]
            == cached_cmds[1][cached_cmds[1].index("--params-file") + 1]
        )
    finally:
        mgr.close()

    # Parameter temp directory must be removed on close()
    assert param_dir is not None and not param_dir.exists()

    # Interpreter & spawn error cases exercised through public ModNodeManager.start()
    bad_specs = [
        (
            _make_spec(tmp_path, "empty_interp", runtime="command", executable_path=cmd_script, interpreter="${UNSET_INTERP:-}"),
            "resolved an empty interpreter",
        ),
        (
            _make_spec(tmp_path, "nonexec_interp", runtime="command", executable_path=cmd_script, interpreter="/nonexistent/path/interp"),
            "not executable",
        ),
        (
            _make_spec(tmp_path, "missing_interp", runtime="command", executable_path=cmd_script, interpreter="definitely_no_such_bin_xyz_99"),
            "was not found",
        ),
        (
            _make_spec(tmp_path, "nocmd", runtime="command", executable_path=None),
            "no resolved command",
        ),
        (
            _make_spec(tmp_path, "noexe", runtime="executable", executable_path=None, interpreter=None),
            "no resolved executable",
        ),
        (
            _make_spec(
                tmp_path,
                "nobundled",
                runtime="command",
                executable_path=cmd_script,
                interpreter="bundled-python",
                resolved_runtime=ResolvedRuntime(name="nopy", mode="host", python_executable=None),
            ),
            "does not provide Python",
        ),
    ]
    for bad_spec, pattern in bad_specs:
        m = ModNodeManager((bad_spec,), loggers=loggers, process_factory=_capture_popen)
        with pytest.raises(RuntimeError, match=pattern):
            m.start()

    # Dependency unavailable prevents dependent process node from starting
    s_unavail_dep = _make_spec(
        tmp_path,
        "dep_u",
        executable_path=cmd_script,
        unavailable_error="missing dep",
    )
    s_consumer = _make_spec(
        tmp_path,
        "consumer",
        executable_path=cmd_script,
        depends_on=("acme.test/dep_u",),
    )
    m_dep = ModNodeManager((s_unavail_dep, s_consumer), loggers=loggers, process_factory=_capture_popen)
    with pytest.raises(RuntimeError, match="dependency 'acme.test/dep_u' is unavailable"):
        m_dep.start()


def test_sync_close_escalation_orphan_pg_reap_and_state_fault_recovery(
    tmp_path: Path,
) -> None:
    # 1) Leader exits early while child stays alive in its process group -> poll() must reap pg
    child_pid_file = tmp_path / "orphan_child.pid"
    leader_exit_script = _write_script(
        tmp_path,
        "leader_exit.py",
        f"""
import subprocess, sys, time
child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
with open({str(child_pid_file)!r}, "w", encoding="utf-8") as fh:
    fh.write(str(child.pid))
time.sleep(0.06)
sys.exit(42)
""".lstrip(),
    )

    # 2) Dependent state-lifecycle node pulling in another state node via depends_on
    dep_ready = tmp_path / "dep_ready.txt"
    dep_script = _write_script(
        tmp_path,
        "dep_state.py",
        f"""
import signal, sys, time
with open({str(dep_ready)!r}, "w", encoding="utf-8") as fh:
    fh.write("ok")
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
while True:
    time.sleep(0.05)
""".lstrip(),
    )

    # 3) Synchronous close() wait path for SIGINT -> SIGTERM -> SIGKILL
    stubborn_pid_file = tmp_path / "stubborn_sync.pid"
    stubborn_sync = _write_script(
        tmp_path,
        "stubborn_sync.py",
        f"""
import os, signal, time
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
with open({str(stubborn_pid_file)!r}, "w", encoding="utf-8") as fh:
    fh.write(str(os.getpid()))
while True:
    time.sleep(0.05)
""".lstrip(),
    )

    spec_leader = _make_spec(
        tmp_path,
        "leader",
        lifecycle="state",
        states=("acme.test/s1",),
        executable_path=leader_exit_script,
        restart_max_attempts=0,
        restart_non_retryable_exit_codes=(42,),
        shutdown_kill_after=0.15,
    )
    spec_dep = _make_spec(
        tmp_path,
        "dep_base",
        lifecycle="state",
        states=("acme.test/s_other",),
        executable_path=dep_script,
    )
    spec_puller = _make_spec(
        tmp_path,
        "puller",
        lifecycle="state",
        states=("acme.test/s2",),
        executable_path=stubborn_sync,
        depends_on=("acme.test/dep_base",),
        shutdown_signal=signal.SIGINT,
        shutdown_terminate_after=0.05,
        shutdown_kill_after=0.12,
    )

    def _pid_dead(pid: int) -> bool:
        try:
            os.kill(pid, 0)
            return False
        except ProcessLookupError:
            return True

    loggers, _ = _make_loggers()
    mgr = ModNodeManager((spec_leader, spec_dep, spec_puller), loggers=loggers)
    try:
        mgr.start()
        mgr.activate_initial_state("acme.test/s1")
        assert _wait_until(child_pid_file.is_file, timeout=10.0)
        orphan_pid = int(child_pid_file.read_text(encoding="utf-8").strip())

        # Poll drives leader exit detection -> non-retryable fault -> signals live process group
        assert _wait_until(
            lambda: _snapshot_map(mgr)["acme.test/leader"]["status"] == "faulted"
            and _pid_dead(orphan_pid),
            timeout=10.0,
            on_tick=mgr.poll,
        )

        # Preparing another unrelated state keeps faulted leader skipped without crashing
        mgr.prepare_state("acme.test/s_empty")
        assert _snapshot_map(mgr)["acme.test/leader"]["status"] == "faulted"

        # Transition s1 -> s2 clears leader fault AND pulls in dep_base via depends_on!
        mgr.finish_transition("acme.test/s1", "acme.test/s2")
        assert _wait_until(
            lambda: dep_ready.is_file() and stubborn_pid_file.is_file(),
            timeout=10.0,
        )
        snaps = _snapshot_map(mgr)
        assert snaps["acme.test/leader"]["status"] == "stopped"
        assert snaps["acme.test/dep_base"]["status"] == "running"
        assert snaps["acme.test/puller"]["status"] == "running"

        # Begin non-blocking stop of puller (stubborn, stays alive until SIGKILL),
        # then immediately trying to re-prepare s2 hits "is still stopping"
        mgr.finish_transition("acme.test/s2", "acme.test/s3")
        with pytest.raises(RuntimeError, match="is still stopping"):
            mgr.prepare_state("acme.test/s2")

        # Wait until puller is fully reaped and s2 can be prepared again; then close() exercises
        # synchronous SIGINT -> SIGTERM -> SIGKILL wait path!
        assert _wait_until(
            lambda: _can_prepare(mgr, "acme.test/s2"),
            timeout=10.0,
            on_tick=mgr.poll,
        )
        assert _snapshot_map(mgr)["acme.test/puller"]["status"] == "running"
    finally:
        mgr.close()

    # After close() returns synchronously, stubborn puller process must be dead
    assert _wait_until(
        lambda: _pid_dead(int(stubborn_pid_file.read_text(encoding="utf-8").strip())),
        timeout=10.0,
    )

    # Closed manager public API guards
    with pytest.raises(RuntimeError, match="manager is closed"):
        mgr.activate_initial_state("acme.test/s1")
    assert mgr.request_prepare_state("acme.test/s2") == "failed"
    mgr.cancel_prepared_state_async("acme.test/s2")
    mgr.finish_transition_async("acme.test/s2", "acme.test/s1")


def test_executor_start_rollback_remove_warning_and_restarting_dependency(
    tmp_path: Path,
) -> None:
    loggers, logs = _make_loggers()
    created: list[_DummyNode] = []

    def _make_dummy(ctx: Any) -> _DummyNode:
        n = _DummyNode(ctx.node_id)
        created.append(n)
        return n

    spec_inproc = _make_spec(
        tmp_path,
        "ip_s1",
        execution="in_process",
        runtime="python",
        lifecycle="state",
        states=("acme.test/s1",),
        factory=_make_dummy,
    )
    # Upstream mod-lifecycle node exits quickly and waits 1.5s before restart
    spec_restarting_dep = _make_spec(
        tmp_path,
        "p_dep",
        lifecycle="mod",
        executable_path=_write_script(
            tmp_path,
            "short_dep.py",
            "import time, sys\ntime.sleep(0.03)\nsys.exit(5)\n",
        ),
        restart_max_attempts=2,
        restart_delay=1.5,
    )
    spec_proc_child = _make_spec(
        tmp_path,
        "p_child",
        lifecycle="state",
        states=("acme.test/s2",),
        executable_path=_write_script(
            tmp_path,
            "child.py",
            "import signal, sys, time\nsignal.signal(signal.SIGTERM, lambda *_: sys.exit(0))\nwhile True: time.sleep(0.05)\n",
        ),
        depends_on=("acme.test/p_dep",),
    )

    mgr = ModNodeManager((spec_inproc, spec_restarting_dep, spec_proc_child), loggers=loggers)
    try:
        mgr.start()

        # 1) Executor rejects node during state start -> destroys newly created node
        bad_exec = _DummyExecutor(reject_add=True)
        mgr.attach_executor(bad_exec)
        with pytest.raises(RuntimeError, match="executor rejected Mod node"):
            mgr.prepare_state("acme.test/s1")
        assert len(created) == 1 and created[0].destroyed == 1

        # 2) Good executor that fails on remove_node during stop -> logs warning & still schedules destroy
        mgr.detach_executor()
        rm_fail_exec = _DummyExecutor(fail_remove=True)
        mgr.attach_executor(rm_fail_exec)
        mgr.prepare_state("acme.test/s1")
        mgr.cancel_prepared_state("acme.test/s1")
        assert any("failed to remove Mod node" in msg for _, lvl, msg in logs if lvl == "warning")

        # 3) state_preparation_status when state nodes are not running reports failed
        status_s1, err_s1 = mgr.state_preparation_status("acme.test/s1")
        assert status_s1 == "failed" and err_s1 is not None

        # 4) While upstream p_dep is in restarting backoff window, preparing s2 fails cleanly
        assert _wait_until(
            lambda: _snapshot_map(mgr)["acme.test/p_dep"]["status"] == "restarting",
            timeout=10.0,
            on_tick=mgr.poll,
        )
        with pytest.raises(RuntimeError, match="dependency 'acme.test/p_dep' is restarting"):
            mgr.prepare_state("acme.test/s2")
    finally:
        mgr.close()

