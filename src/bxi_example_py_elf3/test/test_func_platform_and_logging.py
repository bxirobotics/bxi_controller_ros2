"""Functional tests for framework/runtime/logging, framework/platform/*, framework/inspection and framework/__init__."""

from __future__ import annotations

from collections.abc import Sequence
import json
import os
from pathlib import Path
import subprocess
import sys
from threading import Event, Lock
import time
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

import bxi_example_py_elf3.framework as framework_pkg
from bxi_example_py_elf3.framework.inspection import StateMachineInspector
from bxi_example_py_elf3.framework.joints import (
    JointCommandDefaults,
    JointDefault,
    JointLayout,
    JointStateBuffer,
    JointTargetBuffer,
)
from bxi_example_py_elf3.framework.mod_api import MotorFrame
import bxi_example_py_elf3.framework.platform as platform_pkg
from bxi_example_py_elf3.framework.platform.api import RobotObservation
from bxi_example_py_elf3.framework.platform.config import ControlRuntimeConfig
import bxi_example_py_elf3.framework.platform.cpu_affinity as affinity_mod
from bxi_example_py_elf3.framework.platform.cpu_affinity import (
    CpuAffinityPlan,
    CpuAffinityRole,
    CpuAffinitySpec,
    CpuTopology,
    bootstrap_process_scheduling,
    configure_current_thread,
    format_cpu_set,
    read_cpu_affinity,
)
from bxi_example_py_elf3.framework.platform.cpu_usage import (
    CpuUsageSnapshot,
    SystemCpuUsage,
)
from bxi_example_py_elf3.framework.platform.joint_io import (
    FixedOrderJointCommandEncoder,
    FixedOrderJointStateSource,
    NamedJointCommandEncoder,
    NamedJointStateSource,
)
import bxi_example_py_elf3.framework.platform.runtime as platform_runtime_mod
from bxi_example_py_elf3.framework.platform.runtime import RobotControlRuntime
from bxi_example_py_elf3.framework.platform.status import CachedGraphStatusEncoder
import bxi_example_py_elf3.framework.runtime.logging as logging_mod
from bxi_example_py_elf3.framework.runtime.logging import (
    LoggingConfig,
    ScopedLoggers,
    SubprocessLogRouter,
    SubprocessLoggingConfig,
)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


class RecordingLogger:
    def __init__(self, name: str = "root") -> None:
        self.name = name
        self.level: int | None = None
        self.records: list[tuple[str, str]] = []
        self.children: dict[str, RecordingLogger] = {}
        self._lock = Lock()

    def debug(self, msg: str) -> None:
        with self._lock:
            self.records.append(("debug", msg))

    def info(self, msg: str) -> None:
        with self._lock:
            self.records.append(("info", msg))

    def warning(self, msg: str) -> None:
        with self._lock:
            self.records.append(("warning", msg))

    def error(self, msg: str) -> None:
        with self._lock:
            self.records.append(("error", msg))

    def fatal(self, msg: str) -> None:
        with self._lock:
            self.records.append(("fatal", msg))

    def set_level(self, level: int) -> None:
        self.level = level

    def get_child(self, name: str) -> RecordingLogger:
        child = self.children.get(name)
        if child is None:
            child = RecordingLogger(name)
            self.children[name] = child
        return child


def _make_observation(
    layout: JointLayout,
    *,
    qpos: Sequence[float] | None = None,
    timestamp_ns: int = 1000,
) -> RobotObservation:
    n = layout.dof_num
    buf = JointStateBuffer(layout)
    view = buf.update(
        list(qpos) if qpos is not None else [0.0] * n,
        [0.0] * n,
        timestamp_ns=timestamp_ns,
    )
    return RobotObservation(
        joints=view,
        quat_xyzw=np.asarray([0.0, 0.0, 0.0, 1.0], dtype=np.float64),
        quat_wxyz=np.asarray([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
        omega=np.zeros(3, dtype=np.float64),
        raw_cmd_vel=np.zeros(3, dtype=np.float32),
        linear_acceleration=np.asarray([0.0, 0.0, 9.81], dtype=np.float64),
    )


def _write_minimal_runtime_mod(root: Path) -> Path:
    mod_dir = root / "com.test.rt"
    mod_dir.mkdir(parents=True)
    (mod_dir / "mod.yaml").write_text(
        """
schema: 1
id: com.test.rt
name: Runtime Test Mod
version: 1.0.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events:
  go_fast:
    slot: btn_1
    value: 1
states:
  idle:
    id: 1
    manifest:
      label: Idle
  fast:
    id: 2
    inference_hz: 100
    manifest:
      label: Fast
nodes: {}
routes:
  - from: idle
    event: go_fast
    to: fast
actions: []
""",
        encoding="utf-8",
    )
    (mod_dir / "plugin.py").write_text(
        """
from bxi_example_py_elf3.framework.mod_api import ModDefinition, RobotControlState


class SimpleState(RobotControlState):
    def __init__(self, ctx, val: float):
        super().__init__(ctx.name, ctx.state_id)
        self._val = val

    def on_update(self, ctx, dt: float) -> None:
        n = ctx.robot_layout.dof_num
        frame = self._motor_frame(ctx, [self._val] * n, [15.0] * n, [1.0] * n)
        self._apply_frame(ctx, frame)


def create_mod(_load_ctx) -> ModDefinition:
    return ModDefinition(
        state_factories={
            "idle": lambda ctx: SimpleState(ctx, 0.1),
            "fast": lambda ctx: SimpleState(ctx, 0.9),
        }
    )
""",
        encoding="utf-8",
    )
    return root


# ===========================================================================
# 1. framework/__init__.py & framework/platform/__init__.py lazy exports
# ===========================================================================


def test_package_lazy_exports_and_unknown_attributes() -> None:
    assert framework_pkg.StateMachineInspector is StateMachineInspector
    with pytest.raises(AttributeError):
        getattr(framework_pkg, "DoesNotExist")

    assert platform_pkg.RobotObservation is RobotObservation
    assert platform_pkg.ControlPlatformAdapter is not None
    assert platform_pkg.NamedJointStateSource is NamedJointStateSource
    assert platform_pkg.FixedOrderJointStateSource is FixedOrderJointStateSource
    assert platform_pkg.NamedJointCommandEncoder is NamedJointCommandEncoder
    assert platform_pkg.FixedOrderJointCommandEncoder is FixedOrderJointCommandEncoder
    assert platform_pkg.RobotControlRuntime is RobotControlRuntime
    with pytest.raises(AttributeError):
        getattr(platform_pkg, "NoSuchSymbol")


# ===========================================================================
# 2. framework/runtime/logging.py functional tests
# ===========================================================================


def test_logging_config_parsing_level_resolution_and_validation() -> None:
    default_cfg = LoggingConfig.from_mapping(None)
    assert default_cfg.default_level == "info"
    assert default_cfg.subprocess.max_line_bytes == 16_384
    assert default_cfg.subprocess.max_lines_per_sec == 200

    cfg = LoggingConfig.from_mapping(
        {
            "default_level": "warning",
            "levels": {
                "mod.com.a": "info",
                "mod.com.a.node": "debug",
                "framework.controller": "error",
            },
            "subprocess": {
                "max_line_bytes": 512,
                "max_lines_per_sec": 50,
            },
        }
    )
    # Longest dotted prefix match without false partial prefix matches.
    assert cfg.level_for("mod.com.a.node.cam") == "debug"
    assert cfg.level_for("mod.com.a.state.walk") == "info"
    assert cfg.level_for("mod.com.ab") == "warning"
    assert cfg.level_for("framework.controller") == "error"
    assert cfg.level_for("other.scope") == "warning"
    assert cfg.subprocess.max_line_bytes == 512
    assert cfg.subprocess.max_lines_per_sec == 50

    with pytest.raises(ValueError, match="must not be empty"):
        cfg.level_for("...")


@pytest.mark.parametrize(
    "raw,match",
    [
        ("bad", "must be a YAML map"),
        ({"unknown": 1}, "unknown fields"),
        ({"default_level": "trace"}, "must be one of"),
        ({"levels": ["bad"]}, "string-keyed map"),
        ({"levels": {"": "info"}}, "string-keyed map"),
        ({"levels": {"mod.a": "verbose"}}, "must be one of"),
        ({"subprocess": "bad"}, "must be a YAML map"),
        ({"subprocess": {"extra": 1}}, "unknown fields"),
        ({"subprocess": {"max_line_bytes": 0}}, "positive integer"),
        ({"subprocess": {"max_lines_per_sec": True}}, "positive integer"),
    ],
)
def test_logging_config_rejects_invalid_inputs(raw: object, match: str) -> None:
    with pytest.raises(ValueError, match=match):
        LoggingConfig.from_mapping(raw)


def test_scoped_loggers_naming_caching_and_levels() -> None:
    root = RecordingLogger("root")
    cfg = LoggingConfig.from_mapping(
        {
            "default_level": "info",
            "levels": {
                "framework.controller": "debug",
                "mod.com.demo": "warning",
                "mod.com.demo.state.walk": "error",
                "mod.com.demo.node.cam": "fatal",
            },
        }
    )
    scoped = ScopedLoggers(root, cfg)

    fw_log = scoped.framework("controller")
    assert fw_log is scoped.framework("controller")  # cached
    assert fw_log.name == "fw.controller"
    assert fw_log.level == 10  # debug

    mod_log = scoped.mod("com.demo")
    assert mod_log.name == "com.demo"
    assert mod_log.level == 30  # warning

    state_log = scoped.state("com.demo/walk")
    assert state_log.name == "com.demo.state.walk"
    assert state_log.level == 40  # error

    node_log = scoped.node("com.demo", "cam")
    assert node_log.name == "com.demo.node.cam"
    assert node_log.level == 50  # fatal

    other_log = scoped.get("custom.logger")
    assert other_log.name == "custom.logger"
    assert other_log.level == 20  # info

    with pytest.raises(ValueError, match="not Mod-qualified"):
        scoped.state("unqualified_state")


def test_subprocess_log_router_prefixes_truncation_remainder_and_rate_limit(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    captured: list[tuple[int, bytes]] = []
    cap_lock = Lock()
    all_done = Event()

    def fake_write(fd: int, value: bytes) -> None:
        with cap_lock:
            captured.append((fd, value))
            if b"STDERR_DONE" in value:
                all_done.set()

    monkeypatch.setattr(SubprocessLogRouter, "_write", staticmethod(fake_write))
    monkeypatch.setattr(logging_mod, "configure_current_thread", lambda *_a, **_kw: None)

    router = SubprocessLogRouter(
        SubprocessLoggingConfig(max_line_bytes=20, max_lines_per_sec=3),
        cpu_affinity=frozenset((0,)),
    )
    script = (
        "import sys\n"
        "sys.stdout.buffer.write(b'short\\n')\n"
        "sys.stdout.buffer.write(b'ABCDEFGHIJKLMNOPQRSTUVWXYZ12345\\n')\n"
        "sys.stdout.buffer.write(b'line_4_dropped\\nline_5_dropped\\n')\n"
        "sys.stdout.buffer.write(b'tail_no_nl')\n"
        "sys.stdout.buffer.flush()\n"
        "sys.stderr.buffer.write(b'STDERR_DONE\\n')\n"
        "sys.stderr.buffer.flush()\n"
    )
    proc = subprocess.Popen(
        [sys.executable, "-c", script],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        router.register(proc, mod_id="com.demo", node_name="worker")
        # Registering a dummy process with None streams is safely ignored.
        router.register(
            SimpleNamespace(stdout=None, stderr=None),  # type: ignore[arg-type]
            mod_id="com.demo",
            node_name="noop",
        )
        assert proc.wait(timeout=5.0) == 0
        assert all_done.wait(timeout=5.0)
    finally:
        router.close()

    stdout_lines = [data for fd, data in captured if fd == 1]
    stderr_lines = [data for fd, data in captured if fd == 2]

    assert stdout_lines[0] == b"[com.demo/worker:out] short\n"
    assert stdout_lines[1] == b"[com.demo/worker:out] ABCDEFGHIJKLMNOPQRST [line continued]\n"
    assert stdout_lines[2] == b"[com.demo/worker:out] UVWXYZ12345\n"
    # Remaining lines exceeded max_lines_per_sec=3 and produced a drop summary on EOF/flush.
    assert any(b"dropped " in line and b"excessive log lines" in line for line in stdout_lines)
    assert stderr_lines == [b"[com.demo/worker:err] STDERR_DONE\n"]


def test_subprocess_log_router_window_reset_and_close_drains_live_pipe(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verify rate-limit window reset across >=1s boundary and drain during close()."""
    real_monotonic = time.monotonic
    fake_clock = [real_monotonic() + 0.05]
    monkeypatch.setattr(logging_mod.time, "monotonic", lambda: fake_clock[0])
    monkeypatch.setattr(logging_mod, "configure_current_thread", lambda *_a, **_kw: None)

    out_r, out_w = os.pipe()
    # Direct _write to our real pipe fd to also cover SubprocessLogRouter._write itself.
    orig_write = SubprocessLogRouter._write
    monkeypatch.setattr(
        SubprocessLogRouter,
        "_write",
        staticmethod(lambda _fd, value: orig_write(out_w, value)),
    )

    router = SubprocessLogRouter(
        SubprocessLoggingConfig(max_line_bytes=100, max_lines_per_sec=1),
        cpu_affinity=frozenset((0,)),
    )
    in_r, in_w = os.pipe()
    in_stream = os.fdopen(in_r, "rb", buffering=0)
    try:
        router.register(
            SimpleNamespace(stdout=in_stream, stderr=None),  # type: ignore[arg-type]
            mod_id="m",
            node_name="n",
        )
        # Send two lines in window 0: first emitted, second dropped.
        os.write(in_w, b"first\nsecond_dropped\n")
        # Wait until first line arrives on out_r.
        first_chunk = os.read(out_r, 4096)
        assert b"[m/n:out] first\n" in first_chunk

        # Advance fake clock by 1.5s and send third line + remainder without newline before close().
        fake_clock[0] += 1.5
        os.write(in_w, b"third\nundrained_tail")
        # Leave pipe open briefly until close() drains the remainder.
        for _ in range(100):
            Event().wait(0.005)
            break
    finally:
        if in_w >= 0:
            os.close(in_w)
        router.close()
        os.close(out_w)

    rest = b""
    while True:
        chunk = os.read(out_r, 4096)
        if not chunk:
            break
        rest += chunk
    os.close(out_r)

    combined = first_chunk + rest
    assert b"[m/n:out] dropped 1 excessive log lines\n" in combined
    assert b"[m/n:out] third\n" in combined
    # Writing to an already-closed fd ignores OSError cleanly.
    orig_write(out_w, b"ignored\n")


def test_subprocess_log_router_startup_failure_cleans_up_pipes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        logging_mod,
        "configure_current_thread",
        lambda *_a, **_kw: (_ for _ in ()).throw(OSError("bad affinity")),
    )
    with pytest.raises(RuntimeError, match="cannot initialize subprocess log router"):
        SubprocessLogRouter(
            SubprocessLoggingConfig(),
            cpu_affinity=frozenset((0,)),
        )


# ===========================================================================
# 3. framework/platform/cpu_affinity.py functional tests
# ===========================================================================


def _write_sysfs_cpu(
    root: Path,
    cpu: int,
    *,
    siblings: str | None = None,
    capacity: int | None = None,
    cpuinfo_max_freq: int | None = None,
    scaling_max_freq: int | None = None,
) -> None:
    cpu_dir = root / f"cpu{cpu}"
    if siblings is not None:
        topo = cpu_dir / "topology"
        topo.mkdir(parents=True, exist_ok=True)
        (topo / "thread_siblings_list").write_text(siblings + "\n", encoding="utf-8")
    if capacity is not None:
        cpu_dir.mkdir(parents=True, exist_ok=True)
        (cpu_dir / "cpu_capacity").write_text(str(capacity) + "\n", encoding="utf-8")
    if cpuinfo_max_freq is not None:
        freq = cpu_dir / "cpufreq"
        freq.mkdir(parents=True, exist_ok=True)
        (freq / "cpuinfo_max_freq").write_text(str(cpuinfo_max_freq) + "\n", encoding="utf-8")
    if scaling_max_freq is not None:
        freq = cpu_dir / "cpufreq"
        freq.mkdir(parents=True, exist_ok=True)
        (freq / "scaling_max_freq").write_text(str(scaling_max_freq) + "\n", encoding="utf-8")


def _clear_rt_pinning_env(monkeypatch: pytest.MonkeyPatch) -> None:
    for name in (
        "BXI_RL_CONTROL_CPU",
        "BXI_HW_CONTROL_CPU",
        "BXI_PCI_RX_CPU",
        "BXI_IMU_CPU",
        "BXI_FAST_IO_CPU",
    ):
        monkeypatch.delenv(name, raising=False)


def test_cpu_topology_discovery_and_heterogeneous_affinity_plan(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _clear_rt_pinning_env(monkeypatch)
    # Heterogeneous 6-CPU topology:
    # - Efficiency cores: cpu 0, cpu 1 (capacity=400 / scaling_max_freq=400)
    # - Performance SMT core A: cpu 2, 3 (siblings 2-3, capacity=1024)
    # - Performance SMT core B: cpu 4, 5 (siblings 4,5, cpuinfo_max_freq=1024)
    _write_sysfs_cpu(tmp_path, 0, siblings="0", capacity=400)
    _write_sysfs_cpu(tmp_path, 1, siblings="1", scaling_max_freq=400)
    _write_sysfs_cpu(tmp_path, 2, siblings="2-3", capacity=1024)
    _write_sysfs_cpu(tmp_path, 3, siblings="2-3", capacity=1024)
    _write_sysfs_cpu(tmp_path, 4, siblings="4,5", cpuinfo_max_freq=1024)
    _write_sysfs_cpu(tmp_path, 5, siblings="4,5", cpuinfo_max_freq=1024)

    monkeypatch.setattr(affinity_mod.os, "sched_getaffinity", lambda _pid: {0, 1, 2, 3, 4, 5})
    topo = CpuTopology.discover(sysfs_root=tmp_path)
    assert topo.allowed_cpus == frozenset({0, 1, 2, 3, 4, 5})
    assert topo.online_cpus == frozenset({0, 1, 2, 3, 4, 5})
    assert frozenset({2, 3}) in topo.physical_cores
    assert frozenset({4, 5}) in topo.physical_cores
    assert topo.capacity_by_cpu[0] == 400
    assert topo.capacity_by_cpu[1] == 400
    assert topo.capacity_by_cpu[4] == 1024

    plan = CpuAffinityPlan.from_topology(topo)
    # Control reserves the highest-numbered performance physical core {4,5} and pins min(group)=4.
    assert plan.reserved_control_core == frozenset({4, 5})
    assert plan.roles[CpuAffinityRole.CONTROL] == frozenset({4})
    assert plan.roles[CpuAffinityRole.COMPUTE] == frozenset({2, 3})
    assert plan.roles[CpuAffinityRole.BACKGROUND] == frozenset({0, 1})
    assert plan.roles[CpuAffinityRole.SHARED] == frozenset({0, 1, 2, 3})
    assert plan.roles[CpuAffinityRole.ALL] == frozenset({0, 1, 2, 3, 4, 5})

    assert plan.resolve(CpuAffinitySpec(role=CpuAffinityRole.INHERIT), context="x") is None
    assert plan.resolve(CpuAffinitySpec(role=CpuAffinityRole.COMPUTE), context="x") == frozenset({2, 3})
    assert plan.resolve(CpuAffinitySpec(cpus=(0, 2)), context="x") == frozenset({0, 2})
    with pytest.raises(ValueError, match="outside the available online CPUs"):
        plan.resolve(CpuAffinitySpec(cpus=(99,)), context="test.ctx")

    desc = plan.describe()
    assert "control=4" in desc
    assert "shared=0-3" in desc


def test_cpu_affinity_plan_respects_rt_pinning_env_smt_siblings_and_isolcpus(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _clear_rt_pinning_env(monkeypatch)

    # 1. x86_64 16-thread layout (P-Cores 0-7 with SMT pairs, E-Cores 8-15)
    x86_sysfs = tmp_path / "x86"
    for p_start in (0, 2, 4, 6):
        sib = f"{p_start}-{p_start + 1}"
        _write_sysfs_cpu(x86_sysfs, p_start, siblings=sib, capacity=1024)
        _write_sysfs_cpu(x86_sysfs, p_start + 1, siblings=sib, capacity=1024)
    for e_cpu in range(8, 16):
        _write_sysfs_cpu(x86_sysfs, e_cpu, siblings=str(e_cpu), capacity=512)
    (x86_sysfs / "online").write_text("0-15\n", encoding="utf-8")

    monkeypatch.setattr(affinity_mod.os, "sched_getaffinity", lambda _pid: set(range(16)))
    monkeypatch.setenv("BXI_RL_CONTROL_CPU", "2")
    monkeypatch.setenv("BXI_HW_CONTROL_CPU", "4")
    monkeypatch.setenv("BXI_PCI_RX_CPU", "8")
    monkeypatch.setenv("BXI_FAST_IO_CPU", "9")
    monkeypatch.setenv("BXI_IMU_CPU", "9")

    x86_plan = CpuAffinityPlan.from_topology(CpuTopology.discover(sysfs_root=x86_sysfs))
    assert x86_plan.roles[CpuAffinityRole.CONTROL] == frozenset({2})
    # SMT sibling CPU 3 of RL control CPU 2 and sibling CPU 5 of HW CPU 4 stay reserved.
    assert x86_plan.reserved_control_core == frozenset({2, 3})
    assert x86_plan.roles[CpuAffinityRole.COMPUTE] == frozenset({0, 1, 6, 7})
    assert x86_plan.roles[CpuAffinityRole.BACKGROUND] == frozenset(range(10, 16))
    assert x86_plan.roles[CpuAffinityRole.SHARED] == frozenset({0, 1, 6, 7, *range(10, 16)})

    # Kernel isolcpus=2-5,8 without env vars selects primary thread CPU 2 and avoids all isolated cores.
    _clear_rt_pinning_env(monkeypatch)
    (x86_sysfs / "isolated").write_text("2-5,8\n", encoding="utf-8")
    iso_plan = CpuAffinityPlan.from_topology(CpuTopology.discover(sysfs_root=x86_sysfs))
    assert iso_plan.roles[CpuAffinityRole.CONTROL] == frozenset({2})
    assert iso_plan.reserved_control_core == frozenset({2, 3})
    assert iso_plan.roles[CpuAffinityRole.COMPUTE] == frozenset({0, 1, 6, 7})
    assert iso_plan.roles[CpuAffinityRole.BACKGROUND] == frozenset(range(9, 16))
    assert not (iso_plan.roles[CpuAffinityRole.SHARED] & frozenset({2, 3, 4, 5, 8}))

    # 2. ARM64 RK3588 8-core layout (A55 0-3, A76 4-7) + initial CPUAffinity=0,1 fence check
    rk_sysfs = tmp_path / "rk3588"
    for a55 in range(4):
        _write_sysfs_cpu(rk_sysfs, a55, siblings=str(a55), capacity=400)
    for a76 in range(4, 8):
        _write_sysfs_cpu(rk_sysfs, a76, siblings=str(a76), capacity=1024)
    (rk_sysfs / "online").write_text("0-7\n", encoding="utf-8")

    monkeypatch.setattr(affinity_mod.os, "sched_getaffinity", lambda _pid: set(range(8)))
    monkeypatch.setenv("BXI_RL_CONTROL_CPU", "4,5")
    monkeypatch.setenv("BXI_HW_CONTROL_CPU", "7")
    monkeypatch.setenv("BXI_PCI_RX_CPU", "2")
    monkeypatch.setenv("BXI_FAST_IO_CPU", "3")
    monkeypatch.setenv("BXI_IMU_CPU", "3")

    rk_plan = CpuAffinityPlan.from_topology(CpuTopology.discover(sysfs_root=rk_sysfs))
    assert rk_plan.roles[CpuAffinityRole.CONTROL] == frozenset({4, 5})
    assert rk_plan.roles[CpuAffinityRole.COMPUTE] == frozenset({6})
    assert rk_plan.roles[CpuAffinityRole.BACKGROUND] == frozenset({0, 1})
    assert rk_plan.roles[CpuAffinityRole.SHARED] == frozenset({0, 1, 6})

    # Even when process startup affinity is fenced to {0, 1}, online CPUs {4, 5} remain resolvable.
    monkeypatch.setattr(affinity_mod.os, "sched_getaffinity", lambda _pid: {0, 1})
    fenced_plan = CpuAffinityPlan.from_topology(CpuTopology.discover(sysfs_root=rk_sysfs))
    assert fenced_plan.roles[CpuAffinityRole.CONTROL] == frozenset({4, 5})
    assert fenced_plan.resolve(CpuAffinitySpec(cpus=(4, 5)), context="fenced") == frozenset({4, 5})


def test_cpu_affinity_plan_edge_cases_and_helpers(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _clear_rt_pinning_env(monkeypatch)
    # Single-core machine falls back cleanly so every role is non-empty.
    single_plan = CpuAffinityPlan.from_topology(
        CpuTopology(
            allowed_cpus=frozenset({0}),
            physical_cores=(),
            capacity_by_cpu={},
        )
    )
    for role in CpuAffinityRole:
        assert single_plan.roles[role] == frozenset({0})

    # Empty allowed_cpus raises RuntimeError.
    with pytest.raises(RuntimeError, match="no allowed CPUs"):
        CpuAffinityPlan.from_topology(
            CpuTopology(allowed_cpus=frozenset(), physical_cores=(), capacity_by_cpu={})
        )

    # Fallback when sched_getaffinity fails + missing sysfs files.
    monkeypatch.setattr(
        affinity_mod.os,
        "sched_getaffinity",
        lambda _pid: (_ for _ in ()).throw(OSError("unsupported")),
    )
    monkeypatch.setattr(affinity_mod.os, "cpu_count", lambda: 2)
    fallback_topo = CpuTopology.discover(sysfs_root=tmp_path / "missing_sysfs")
    assert fallback_topo.allowed_cpus == frozenset({0, 1})
    assert fallback_topo.capacity_by_cpu == {0: 1, 1: 1}

    # Invalid reversed CPU range in thread_siblings_list.
    _write_sysfs_cpu(tmp_path / "bad_range", 0, siblings="3-1")
    with pytest.raises(ValueError, match="invalid CPU range"):
        CpuTopology.discover(sysfs_root=tmp_path / "bad_range")

    # format_cpu_set formatting.
    assert format_cpu_set(()) == "none"
    assert format_cpu_set([0, 1, 2, 4, 6, 7]) == "0-2,4,6-7"

    # read_cpu_affinity valid forms & label property.
    s_default = read_cpu_affinity(None, "ctx", default=CpuAffinityRole.SHARED)
    assert s_default.label == "shared"
    assert read_cpu_affinity("compute", "ctx", default=CpuAffinityRole.SHARED).role is CpuAffinityRole.COMPUTE
    assert read_cpu_affinity(-1, "ctx", default=CpuAffinityRole.SHARED).role is CpuAffinityRole.INHERIT
    s_int = read_cpu_affinity(3, "ctx", default=CpuAffinityRole.SHARED)
    assert s_int.cpus == (3,) and s_int.label == "3"
    s_list = read_cpu_affinity([2, 0, 2, 1], "ctx", default=CpuAffinityRole.SHARED)
    assert s_list.cpus == (2, 0, 1) and s_list.label == "0-2"

    for bad_val in ("invalid_role", True, -2, b"0", [], [True], [-1], {"a": 1}):
        with pytest.raises(ValueError):
            read_cpu_affinity(bad_val, "ctx", default=CpuAffinityRole.SHARED)


def test_configure_current_thread_and_bootstrap_scheduling(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls: list[tuple[str, object]] = []

    monkeypatch.setattr(
        affinity_mod.os,
        "sched_setscheduler",
        lambda pid, policy, param: calls.append(("sched", (pid, policy, param.sched_priority))),
    )
    monkeypatch.setattr(
        affinity_mod.os,
        "sched_setaffinity",
        lambda pid, cpus: calls.append(("affinity", (pid, frozenset(cpus)))),
    )

    with pytest.raises(ValueError, match="must not be empty"):
        configure_current_thread(frozenset())
    with pytest.raises(ValueError, match="in \\[0, 99\\]"):
        configure_current_thread(frozenset({0}), realtime_priority=100)

    # realtime_priority == 0 drops RT policy first, then sets affinity.
    configure_current_thread(frozenset({1, 2}), realtime_priority=0)
    assert calls[0][0] == "sched" and calls[0][1][1] == os.SCHED_OTHER
    assert calls[1] == ("affinity", (0, frozenset({1, 2})))

    # realtime_priority > 0 sets affinity first, then promotes to SCHED_FIFO.
    calls.clear()
    configure_current_thread(frozenset({3}), realtime_priority=50)
    assert calls[0] == ("affinity", (0, frozenset({3})))
    assert calls[1][0] == "sched" and calls[1][1] == (0, os.SCHED_FIFO, 50)

    # bootstrap_process_scheduling discovers real host topology and configures shared role.
    calls.clear()
    plan = bootstrap_process_scheduling()
    assert plan.allowed_cpus
    assert any(kind == "affinity" for kind, _ in calls)


# ===========================================================================
# 4. framework/platform/config.py functional tests
# ===========================================================================


def test_control_runtime_config_loading_and_validation() -> None:
    defaults = ControlRuntimeConfig.from_mapping(None)
    assert defaults.period_sec == 0.02
    assert defaults.cpu_affinity.role is CpuAffinityRole.CONTROL

    custom = ControlRuntimeConfig.from_mapping(
        {
            "period_sec": 0.01,
            "compute_budget_sec": 0.003,
            "deadline_tolerance_sec": 0.0005,
            "maintenance_hz": 10.0,
            "statistics_interval_sec": 15.0,
            "deadline_warning_interval_sec": 2.0,
            "maintenance_guard_sec": 0.002,
            "python_switch_interval_sec": 0.0005,
            "cpu_affinity": [0, 1],
            "realtime_priority": 20,
        }
    )
    assert custom.period_sec == 0.01
    assert custom.cpu_affinity.cpus == (0, 1)
    assert custom.realtime_priority == 20


@pytest.mark.parametrize(
    "raw,match",
    [
        ("bad", "must be a YAML map"),
        ({"nope": 1}, "unknown fields"),
        ({"period_sec": True}, "must be a number"),
        ({"period_sec": float("nan")}, "must be finite"),
        ({"period_sec": 0.0}, "period_sec must be greater than zero"),
        ({"compute_budget_sec": -0.001}, "compute_budget_sec"),
        ({"compute_budget_sec": 0.02}, "compute_budget_sec"),
        ({"deadline_tolerance_sec": -1.0}, "deadline_tolerance_sec"),
        ({"maintenance_hz": 0.0}, "maintenance_hz"),
        ({"statistics_interval_sec": 0.0}, "statistics_interval_sec"),
        ({"deadline_warning_interval_sec": 0.0}, "deadline_warning_interval_sec"),
        ({"maintenance_guard_sec": -0.001}, "maintenance_guard_sec"),
        ({"maintenance_guard_sec": 0.02}, "maintenance_guard_sec"),
        ({"python_switch_interval_sec": 0.0}, "python_switch_interval_sec"),
        ({"realtime_priority": True}, "must be an integer"),
        ({"realtime_priority": 100}, "in \\[0, 99\\]"),
    ],
)
def test_control_runtime_config_rejects_invalid_values(
    raw: object, match: str
) -> None:
    with pytest.raises(ValueError, match=match):
        ControlRuntimeConfig.from_mapping(raw)


# ===========================================================================
# 5. framework/platform/cpu_usage.py functional tests
# ===========================================================================


def test_system_cpu_usage_weighted_average_window_reset_and_error_handling(
    tmp_path: Path,
) -> None:
    stat_file = tmp_path / "stat"
    usage = SystemCpuUsage(path=stat_file)

    # Missing file counts as unavailable sample.
    usage.sample()
    snap0 = usage.snapshot()
    assert snap0 == CpuUsageSnapshot(0, 1, None, None, None)

    # Malformed & negative counters also mark unavailable.
    stat_file.write_text("notcpu 1 2 3 4 5 6 7 8\n", encoding="ascii")
    usage.sample()
    stat_file.write_text("cpu 1 2 3 -1 5 6 7 8\n", encoding="ascii")
    usage.sample()
    assert usage.snapshot().unavailable_samples == 3

    # Establish baseline: user=100, nice=0, sys=0, idle=100, iowait=0, irq=0, softirq=0, steal=0
    stat_file.write_text("cpu 100 0 0 100 0 0 0 0\n", encoding="ascii")
    usage.sample()
    assert usage.snapshot().samples == 0

    # Sample 1: +50 busy, +50 idle => total=100, usage=50%
    stat_file.write_text("cpu 150 0 0 150 0 0 0 0\n", encoding="ascii")
    usage.sample()
    # Sample 2: +20 busy, +180 idle+iowait => total=200, usage=10%
    stat_file.write_text("cpu 170 0 0 300 30 0 0 0\n", encoding="ascii")
    usage.sample()

    # Weighted average = (50 + 20) / (100 + 200) = 70 / 300 = 23.333...%
    snap1 = usage.snapshot(reset_window=True)
    assert snap1.samples == 2
    assert snap1.minimum == pytest.approx(10.0)
    assert snap1.maximum == pytest.approx(50.0)
    assert snap1.average == pytest.approx(7000.0 / 300.0)

    # Counter regression / zero delta increments unavailable_samples without crashing.
    stat_file.write_text("cpu 170 0 0 300 30 0 0 0\n", encoding="ascii")
    usage.sample()
    stat_file.write_text("cpu 160 0 0 310 30 0 0 0\n", encoding="ascii")
    usage.sample()
    snap2 = usage.snapshot()
    assert snap2.samples == 0
    assert snap2.unavailable_samples == 2


# ===========================================================================
# 6. framework/platform/joint_io.py & status.py functional tests
# ===========================================================================


def test_joint_io_sources_and_named_command_encoder() -> None:
    source = NamedJointStateSource()
    with pytest.raises(RuntimeError, match="has not received"):
        _ = source.layout
    with pytest.raises(RuntimeError, match="not ready"):
        _ = source.view

    view = source.update(("j1", "j2"), [1.0, 2.0], [0.1, 0.2], timestamp_ns=42)
    assert source.ready is True
    assert source.layout.names == ("j1", "j2")
    assert source.view is view

    full_layout = JointLayout.create(("j1", "j2"))
    sub_layout = JointLayout.create(("j1",))
    extra_layout = JointLayout.create(("j1", "j3"))

    full_target = JointTargetBuffer(full_layout).update([1.0, 2.0], [10.0, 10.0], [1.0, 1.0])
    sub_target = JointTargetBuffer(sub_layout).update([1.0], [10.0], [1.0])
    extra_target = JointTargetBuffer(extra_layout).update([1.0, 3.0], [10.0, 10.0], [1.0, 1.0])

    strict_enc = NamedJointCommandEncoder(supports_partial=False)
    assert strict_enc.encode(sub_target) is sub_target  # no required_layout check
    assert strict_enc.encode(full_target, required_layout=full_layout) is full_target
    with pytest.raises(ValueError, match="outside required layout"):
        strict_enc.encode(extra_target, required_layout=full_layout)
    with pytest.raises(ValueError, match="requires a complete target"):
        strict_enc.encode(sub_target, required_layout=full_layout)

    partial_enc = NamedJointCommandEncoder(supports_partial=True)
    assert partial_enc.encode(sub_target, required_layout=full_layout) is sub_target

    fixed_src = FixedOrderJointStateSource(full_layout)
    fixed_view = fixed_src.update([3.0, 4.0], [0.3, 0.4], timestamp_ns=99)
    assert fixed_view.position.tolist() == [3.0, 4.0]
    fixed_enc = FixedOrderJointCommandEncoder(full_layout)
    encoded = fixed_enc.encode(full_target)
    assert encoded is fixed_enc.target


def test_cached_graph_status_encoder_caches_and_replaces_graph() -> None:
    encoder = CachedGraphStatusEncoder()
    assert encoder.needs_graph is True

    with pytest.raises(ValueError, match="first state-machine status must include a graph"):
        encoder.encode({"loop_count": 1})

    first_raw = encoder.encode({"loop_count": 1, "graph": {"states": ["idle"]}})
    assert encoder.needs_graph is False
    assert json.loads(first_raw) == {"loop_count": 1, "graph": {"states": ["idle"]}}

    # Subsequent tick omits graph and still produces complete JSON with cached graph.
    second_raw = encoder.encode({"loop_count": 2})
    assert json.loads(second_raw) == {"loop_count": 2, "graph": {"states": ["idle"]}}

    # Empty dynamic payload produces valid JSON without leading comma.
    empty_raw = encoder.encode({})
    assert json.loads(empty_raw) == {"graph": {"states": ["idle"]}}

    # Passing a new graph replaces the cached graph.
    updated_raw = encoder.encode({"loop_count": 3, "graph": {"states": ["idle", "walk"]}})
    assert json.loads(updated_raw) == {
        "loop_count": 3,
        "graph": {"states": ["idle", "walk"]},
    }


# ===========================================================================
# 7. framework/platform/runtime.py (RobotControlRuntime) lifecycle tests
# ===========================================================================


def test_platform_runtime_public_lifecycle_cycles_snapshot_and_telemetry(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    mods_root = _write_minimal_runtime_mod(tmp_path)
    layout = JointLayout.create(("j0", "j1"))
    defaults = JointCommandDefaults()
    plan = CpuAffinityPlan.from_topology(
        CpuTopology(
            allowed_cpus=frozenset({0, 1}),
            physical_cores=(frozenset({0}), frozenset({1})),
            capacity_by_cpu={0: 100, 1: 100},
        )
    )

    root_logger = RecordingLogger("ros_runtime")
    monkeypatch.setattr(
        platform_runtime_mod,
        "get_logger",
        lambda name: root_logger.get_child(name),
    )

    class FakeRosNode:
        def get_logger(self) -> RecordingLogger:
            return root_logger

    startup_calls = [0]
    published: list[tuple[str | None, list[float]]] = []
    enough_frames = Event()
    inject_overrun_cycles = [0]
    next_events: list[list[str]] = []
    ev_lock = Lock()

    class FakePlatformAdapter:
        def startup_step(self, now: float) -> bool:
            del now
            startup_calls[0] += 1
            return startup_calls[0] >= 2  # first cycle stays in startup, then active

        def snapshot_control_inputs(self):
            with ev_lock:
                events = next_events.pop(0) if next_events else []
                overrun = inject_overrun_cycles[0] > 0
                if overrun:
                    inject_overrun_cycles[0] -= 1
            if overrun:
                # Exceed 10ms fast period + 2ms tolerance to generate a genuine deadline miss.
                Event().wait(0.018)
            return _make_observation(layout, qpos=[0.0, 0.0]), events

        def publish_motor_frame(
            self, frame: MotorFrame, *, state_name: str | None = None
        ) -> None:
            published.append((state_name, frame.qpos.tolist()))
            if len(published) >= 6:
                enough_frames.set()

    system_config = {
        "initial_state": "com.test.rt/idle",
        "mod_paths": [],
        "default_transition": "instant",
        "transition_profiles": {"instant": {"type": "instant"}},
        "control_runtime": {
            "period_sec": 0.02,
            "compute_budget_sec": 0.005,
            "deadline_tolerance_sec": 0.002,
            "maintenance_hz": 50.0,
            "statistics_interval_sec": 0.05,
            "deadline_warning_interval_sec": 0.01,
            "maintenance_guard_sec": 0.002,
            "python_switch_interval_sec": 0.002,
            "cpu_affinity": "inherit",
            "realtime_priority": 0,
        },
        "logging": {
            "default_level": "info",
        },
    }

    orig_switch = sys.getswitchinterval()
    rt = RobotControlRuntime(
        system_config,
        built_in_mod_root=mods_root,
        command_defaults=defaults,
        ros_node=FakeRosNode(),
        platform=FakePlatformAdapter(),
        cpu_affinity_plan=plan,
    )
    try:
        assert rt.is_running is False
        assert rt.period_sec == pytest.approx(0.02)
        assert rt.current_state_name == "com.test.rt/idle"

        class DummyExecutor:
            def add_node(self, _n: object) -> None:
                pass

            def remove_node(self, _n: object) -> None:
                pass

        rt.attach_executor(DummyExecutor())
        rt.detach_executor()

        # Remote event extraction through public API.
        assert rt.extract_remote_events(SimpleNamespace(btn_1=0), sync_only=True) == []
        ev = rt.extract_remote_events(SimpleNamespace(btn_1=1))
        assert ev == ["com.test.rt/go_fast"]

        rt.start()
        rt.start()  # idempotent start
        assert rt.is_running is True
        assert sys.getswitchinterval() == pytest.approx(0.002)

        # Wait for several idle frames, then request transition to fast (100Hz).
        assert enough_frames.wait(timeout=5.0)
        assert rt.request_state("com.test.rt/fast", trigger="api") is True

        # Wait until scheduler completes a fast cycle (updating period_sec to 0.01)
        # and maintenance emits at least one periodic statistics record after startup.
        rt_logger = root_logger.children["fw.runtime"]
        initial_info_count = sum(1 for lvl, _ in rt_logger.records if lvl == "info")
        for _ in range(250):
            info_count = sum(1 for lvl, _ in rt_logger.records if lvl == "info")
            if (
                rt.current_state_name == "com.test.rt/fast"
                and abs(rt.period_sec - 0.01) < 1e-6
                and info_count > initial_info_count
            ):
                break
            Event().wait(0.01)

        assert rt.current_state_name == "com.test.rt/fast"
        assert rt.period_sec == pytest.approx(0.01)
        assert sum(1 for lvl, _ in rt_logger.records if lvl == "info") > initial_info_count

        # Take a live public snapshot.
        snap = None
        for _ in range(30):
            snap = rt.snapshot(include_graph=True)
            if snap is not None:
                break
            Event().wait(0.01)
        assert snap is not None
        assert "control_timing" in snap
        assert "events" in snap
        assert "graph" in snap

        # Trigger genuine control-cycle overruns via the platform adapter so the
        # scheduler records deadline misses and maintenance logs a warning summary.
        with ev_lock:
            inject_overrun_cycles[0] = 3
        for _ in range(150):
            if (
                rt.scheduler.status_snapshot()["total_deadline_misses"] > 0
                and any(level == "warning" for level, _ in rt_logger.records)
            ):
                break
            Event().wait(0.01)
        assert rt.scheduler.status_snapshot()["total_deadline_misses"] > 0
        assert any(level == "warning" for level, _ in rt_logger.records)

        rt.stop()
        assert rt.is_running is False
        assert sys.getswitchinterval() == pytest.approx(orig_switch)
    finally:
        rt.close()

    # Post-close semantics: close is idempotent, start raises.
    rt.close()
    with pytest.raises(RuntimeError, match="closed"):
        rt.start()


def test_platform_runtime_error_recovery_and_cleanup(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    mods_root = _write_minimal_runtime_mod(tmp_path)
    layout = JointLayout.create(("j0", "j1"))
    root_logger = RecordingLogger("ros_err")
    monkeypatch.setattr(
        platform_runtime_mod,
        "get_logger",
        lambda name: root_logger.get_child(name),
    )

    class FakeRosNode:
        def get_logger(self) -> RecordingLogger:
            return root_logger

    class OkPlatform:
        def startup_step(self, now: float) -> bool:
            del now
            return True

        def snapshot_control_inputs(self):
            return _make_observation(layout), ()

        def publish_motor_frame(self, frame: MotorFrame, *, state_name: str | None = None) -> None:
            del frame, state_name

    plan = CpuAffinityPlan.from_topology(
        CpuTopology(
            allowed_cpus=frozenset({0}),
            physical_cores=(frozenset({0}),),
            capacity_by_cpu={0: 100},
        )
    )
    base_cfg = {
        "initial_state": "com.test.rt/idle",
        "mod_paths": [],
        "default_transition": "instant",
        "transition_profiles": {"instant": {"type": "instant"}},
        "control_runtime": {
            "period_sec": 0.02,
            "compute_budget_sec": 0.005,
            "maintenance_hz": 50.0,
            "statistics_interval_sec": 0.04,
            "deadline_warning_interval_sec": 0.01,
            "cpu_affinity": "inherit",
        },
    }

    # 1. start() rolls back switchinterval and threads if scheduler.start() raises.
    orig_switch = sys.getswitchinterval()
    rt_fail_start = RobotControlRuntime(
        base_cfg,
        built_in_mod_root=mods_root,
        command_defaults=JointCommandDefaults(),
        ros_node=FakeRosNode(),
        platform=OkPlatform(),
        cpu_affinity_plan=plan,
    )
    try:
        monkeypatch.setattr(
            rt_fail_start.scheduler,
            "start",
            lambda: (_ for _ in ()).throw(RuntimeError("sched start failed")),
        )
        with pytest.raises(RuntimeError, match="sched start failed"):
            rt_fail_start.start()
        assert rt_fail_start.is_running is False
        assert sys.getswitchinterval() == pytest.approx(orig_switch)
    finally:
        rt_fail_start.close()

    # 2. Maintenance thread tolerates maintenance_update() errors, reports unavailable CPU
    #    when /proc/stat cannot be read, snapshot returns None when no window is available,
    #    and close() surfaces errors cleanly while still closing framework.
    missing_stat = tmp_path / "no_such_proc_stat"
    monkeypatch.setattr(
        platform_runtime_mod,
        "SystemCpuUsage",
        lambda: SystemCpuUsage(path=missing_stat),
    )
    rt = RobotControlRuntime(
        base_cfg,
        built_in_mod_root=mods_root,
        command_defaults=JointCommandDefaults(),
        ros_node=FakeRosNode(),
        platform=OkPlatform(),
        cpu_affinity_plan=plan,
    )
    monkeypatch.setattr(
        rt.framework,
        "maintenance_update",
        lambda: (_ for _ in ()).throw(RuntimeError("maint boom")),
    )
    rt.start()
    try:
        rt_logger = root_logger.children["fw.runtime"]
        initial_info_count = sum(1 for lvl, _ in rt_logger.records if lvl == "info")
        for _ in range(150):
            has_maint_warn = any(
                lvl == "warning" and "control maintenance failed" in msg
                for lvl, msg in rt_logger.records
            )
            has_stats_report = (
                sum(1 for lvl, _ in rt_logger.records if lvl == "info")
                > initial_info_count
            )
            if has_maint_warn and has_stats_report:
                break
            Event().wait(0.01)
        assert any(
            lvl == "warning" and "control maintenance failed" in msg
            for lvl, msg in rt_logger.records
        )
        assert (
            sum(1 for lvl, _ in rt_logger.records if lvl == "info")
            > initial_info_count
        )

        # When maintenance window is always unavailable, snapshot() returns None.
        monkeypatch.setattr(rt.scheduler, "maintenance_wait_sec", lambda _g: 1.0)
        assert rt.snapshot() is None
    finally:
        monkeypatch.undo()
        orig_sched_stop = rt.scheduler.stop
        orig_fw_close = rt.framework.close

        def failing_stop(*args, **kwargs):
            orig_sched_stop(*args, **kwargs)
            raise RuntimeError("sched stop boom")

        def failing_fw_close():
            orig_fw_close()
            raise RuntimeError("fw close boom")

        rt.scheduler.stop = failing_stop  # type: ignore[method-assign]
        rt.framework.close = failing_fw_close  # type: ignore[method-assign]
        with pytest.raises(RuntimeError, match="sched stop boom"):
            rt.close()


def test_platform_runtime_fatal_callback_on_platform_exception(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    mods_root = _write_minimal_runtime_mod(tmp_path)
    root_logger = RecordingLogger("ros_fatal")
    monkeypatch.setattr(
        platform_runtime_mod,
        "get_logger",
        lambda name: root_logger.get_child(name),
    )

    class FakeRosNode:
        def get_logger(self) -> RecordingLogger:
            return root_logger

    class CrashingPlatform:
        def startup_step(self, now: float) -> bool:
            del now
            return True

        def snapshot_control_inputs(self):
            raise RuntimeError("hardware transport lost")

        def publish_motor_frame(self, frame: MotorFrame, *, state_name: str | None = None) -> None:
            del frame, state_name

    fatal_event = Event()
    fatal_messages: list[str] = []

    plan = CpuAffinityPlan.from_topology(
        CpuTopology(
            allowed_cpus=frozenset({0}),
            physical_cores=(frozenset({0}),),
            capacity_by_cpu={0: 100},
        )
    )
    rt = RobotControlRuntime(
        {
            "initial_state": "com.test.rt/idle",
            "mod_paths": [],
            "default_transition": "instant",
            "transition_profiles": {"instant": {"type": "instant"}},
            "control_runtime": {"cpu_affinity": "inherit"},
        },
        built_in_mod_root=mods_root,
        command_defaults=JointCommandDefaults(),
        ros_node=FakeRosNode(),
        platform=CrashingPlatform(),
        cpu_affinity_plan=plan,
        fatal_callback=lambda msg: (fatal_messages.append(msg), fatal_event.set()),
    )
    try:
        rt.start()
        assert fatal_event.wait(timeout=3.0)
        assert any("hardware transport lost" in m for m in fatal_messages)
    finally:
        rt.close()


# ===========================================================================
# 8. framework/inspection.py (StateMachineInspector) offline inspection tests
# ===========================================================================


def _write_inspector_tree(
    root: Path,
    *,
    base_yaml: str,
    mods: dict[str, str],
    extra_mods: dict[str, str] | None = None,
) -> tuple[Path, Path]:
    cfg_dir = root / "config"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    cfg_path = cfg_dir / "sm.yaml"
    cfg_path.write_text(base_yaml, encoding="utf-8")

    built_in = root / "mods"
    built_in.mkdir(parents=True, exist_ok=True)
    for mod_id, yaml_text in mods.items():
        mod_dir = built_in / mod_id
        mod_dir.mkdir(parents=True, exist_ok=True)
        (mod_dir / "mod.yaml").write_text(yaml_text, encoding="utf-8")
        (mod_dir / "plugin.py").write_text(
            "raise AssertionError('offline inspector must never import Mod code')\n",
            encoding="utf-8",
        )

    if extra_mods:
        extra_root = root / "extra_mods"
        extra_root.mkdir(parents=True, exist_ok=True)
        for mod_id, yaml_text in extra_mods.items():
            mod_dir = extra_root / mod_id
            mod_dir.mkdir(parents=True, exist_ok=True)
            (mod_dir / "mod.yaml").write_text(yaml_text, encoding="utf-8")
    return cfg_path, built_in


def test_inspector_full_graph_extra_roots_behavior_names_and_disabled_mods(
    tmp_path: Path,
) -> None:
    base_yaml = """
initial_state: com.base/idle
mod_paths:
  - ../extra_mods
default_transition: instant
transition_profiles:
  instant:
    type: instant
"""
    mod_base = """
schema: 1
id: com.base
name: Base
version: 1.0.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events:
  go: {slot: btn_1, value: 1}
states:
  idle:
    factory: states:IdleBehavior
    inference_hz: 50
    manifest: {label: Idle}
nodes:
  base_node:
    runtime: python
    entrypoint: node:create
    execution: in_process
    lifecycle: startup
    states: []
    manifest: {label: BaseNode}
routes: []
actions: []
"""
    mod_extra = """
schema: 1
id: com.extra
name: Extra
version: 2.0.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires:
  - com.base
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states:
  work:
    factory: mod.impl:WorkBehavior
    manifest: {label: Work}
nodes:
  worker_node:
    runtime: command
    entrypoint: cmd
    execution: process
    lifecycle: state
    states: [work]
    depends_on: [com.base/base_node]
    manifest: {label: WorkerNode}
routes:
  - from: com.base/idle
    event: com.base/go
    to: work
actions: []
"""
    mod_disabled = """
schema: 1
id: com.disabled
name: Disabled
version: 0.1.0
api: ">=4,<5"
enable: false
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states: {}
nodes: {}
routes: []
actions: []
"""
    cfg_path, built_in = _write_inspector_tree(
        tmp_path,
        base_yaml=base_yaml,
        mods={"com.base": mod_base, "com.disabled": mod_disabled},
        extra_mods={"com.extra": mod_extra},
    )

    inspector = StateMachineInspector(cfg_path, built_in_mod_root=built_in)
    # config property returns a defensive deep copy.
    cfg_copy = inspector.config
    cfg_copy["initial_state"] = "mutated"
    assert inspector.config["initial_state"] == "com.base/idle"

    snap = inspector.snapshot(include_graph=True)
    assert snap["schema_version"] == 1
    assert snap["offline"] is True
    statuses = {m["id"]: m["status"] for m in snap["mods"]}
    assert statuses == {
        "com.base": "enabled",
        "com.extra": "enabled",
        "com.disabled": "disabled",
    }
    behaviors = {s["name"]: s["behavior"] for s in snap["graph"]["states"]}
    assert behaviors == {
        "com.base/idle": "IdleBehavior",
        "com.extra/work": "WorkBehavior",
    }
    node_map = {n["id"]: n for n in snap["nodes"]}
    assert node_map["com.extra/worker_node"]["depends_on"] == ["com.base/base_node"]
    assert node_map["com.extra/worker_node"]["states"] == ["com.extra/work"]
    assert inspector.snapshot(include_graph=False).get("graph") is None
    assert inspector.graph() == snap["graph"]


@pytest.mark.parametrize(
    "case,match",
    [
        ("no_enabled", "no enabled Mods found"),
        ("requires_disabled", "requires disabled Mod"),
        ("bad_mod_paths", "mod_paths must be a list"),
        ("node_unknown_state", "references unknown states"),
        ("node_unknown_dep", "depends on unknown nodes"),
    ],
)
def test_inspector_static_validation_errors(
    tmp_path: Path, case: str, match: str
) -> None:
    base_yaml = """
initial_state: com.a/idle
mod_paths: []
default_transition: instant
transition_profiles:
  instant: {type: instant}
"""
    if case == "no_enabled":
        mods = {
            "com.a": """
schema: 1
id: com.a
name: A
version: 1.0.0
api: ">=4,<5"
enable: false
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states: {}
nodes: {}
routes: []
actions: []
"""
        }
    elif case == "requires_disabled":
        mods = {
            "com.a": """
schema: 1
id: com.a
name: A
version: 1.0.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires: [com.b]
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states: {idle: {}}
nodes: {}
routes: []
actions: []
""",
            "com.b": """
schema: 1
id: com.b
name: B
version: 1.0.0
api: ">=4,<5"
enable: false
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states: {}
nodes: {}
routes: []
actions: []
""",
        }
    elif case == "bad_mod_paths":
        base_yaml = """
initial_state: com.a/idle
mod_paths: not-a-list
default_transition: instant
transition_profiles:
  instant: {type: instant}
"""
        mods = {}
    elif case == "node_unknown_state":
        mods = {
            "com.a": """
schema: 1
id: com.a
name: A
version: 1.0.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states: {idle: {}}
nodes:
  n1:
    runtime: python
    entrypoint: n:create
    states: [ghost]
routes: []
actions: []
"""
        }
    else:  # node_unknown_dep
        mods = {
            "com.a": """
schema: 1
id: com.a
name: A
version: 1.0.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states: {idle: {}}
nodes:
  n1:
    runtime: python
    entrypoint: n:create
    depends_on: [missing_node]
routes: []
actions: []
"""
        }

    cfg_path, built_in = _write_inspector_tree(
        tmp_path, base_yaml=base_yaml, mods=mods
    )
    with pytest.raises(ValueError, match=match):
        StateMachineInspector(cfg_path, built_in_mod_root=built_in)


def test_inspector_from_package_with_stubbed_ament_index(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    share = tmp_path / "share" / "demo_pkg"
    base_yaml = """
initial_state: com.pkg/idle
mod_paths: []
default_transition: instant
transition_profiles:
  instant: {type: instant}
"""
    mod_yaml = """
schema: 1
id: com.pkg
name: Pkg
version: 1.0.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states: {idle: {}}
nodes: {}
routes: []
actions: []
"""
    _write_inspector_tree(share, base_yaml=base_yaml, mods={"com.pkg": mod_yaml})
    (share / "config" / "elf3_state_machine.yaml").write_text(base_yaml, encoding="utf-8")

    ament = ModuleType("ament_index_python")
    packages = ModuleType("ament_index_python.packages")
    packages.get_package_share_path = lambda _name: share  # type: ignore[attr-defined]
    ament.packages = packages  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "ament_index_python", ament)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)

    inspector = StateMachineInspector.from_package("demo_pkg")
    assert inspector.package_name == "demo_pkg"
    assert inspector.snapshot()["package"] == "demo_pkg"
