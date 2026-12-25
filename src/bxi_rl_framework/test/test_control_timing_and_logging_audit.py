"""Unit tests for RL 15s control timing summary and logging audit fixes (F-6/F-10/F-11)."""

from __future__ import annotations

import importlib
import logging
from pathlib import Path
import re
import sys
import types

import pytest
import yaml

FRAMEWORK_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = FRAMEWORK_ROOT.parents[1]
if str(FRAMEWORK_ROOT) not in sys.path:
    sys.path.insert(0, str(FRAMEWORK_ROOT))

from bxi_rl_framework.platform.config import ControlRuntimeConfig  # noqa: E402
from bxi_rl_framework.platform.cpu_usage import CpuUsageSnapshot  # noqa: E402
from bxi_rl_framework.inference.backends import onnxruntime as ort_backend  # noqa: E402
from bxi_rl_framework.inference.backends import rknn_builder  # noqa: E402

_TIMESTAMP_PREFIX_RE = re.compile(r"^\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3} ")


class _FakeLogger:
    def __init__(self) -> None:
        self.records: list[tuple[str, str]] = []

    def debug(self, msg: str) -> None:
        self.records.append(("debug", msg))

    def info(self, msg: str) -> None:
        self.records.append(("info", msg))

    def warning(self, msg: str) -> None:
        self.records.append(("warning", msg))

    def error(self, msg: str) -> None:
        self.records.append(("error", msg))


class _FakeCpuUsage:
    def snapshot(self, *, reset_window: bool = False) -> CpuUsageSnapshot:
        del reset_window
        return CpuUsageSnapshot(
            minimum=10.0,
            maximum=25.0,
            average=17.5,
            samples=15,
            unavailable_samples=0,
        )


def _import_with_stub_deps(module_name: str, monkeypatch):
    """Import a module even when optional runtime extensions (rclpy / ament / bxi_rt_native) are absent."""
    if module_name in sys.modules:
        return sys.modules[module_name]
    try:
        return importlib.import_module(module_name)
    except ModuleNotFoundError as exc:
        if exc.name not in {
            "rclpy",
            "rclpy.logging",
            "bxi_rt_native",
            "ament_index_python",
            "ament_index_python.packages",
        }:
            raise
        if "rclpy" not in sys.modules:
            rclpy_mod = types.ModuleType("rclpy")
            rclpy_logging = types.ModuleType("rclpy.logging")
            rclpy_logging.get_logger = lambda _name="": _FakeLogger()
            rclpy_mod.logging = rclpy_logging
            monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
            monkeypatch.setitem(sys.modules, "rclpy.logging", rclpy_logging)
        if "ament_index_python" not in sys.modules:
            ament_mod = types.ModuleType("ament_index_python")
            ament_pkgs = types.ModuleType("ament_index_python.packages")
            ament_pkgs.PackageNotFoundError = KeyError
            ament_pkgs.get_package_prefix = lambda _name: ""
            ament_pkgs.get_package_share_path = lambda _name: Path(".")
            ament_mod.packages = ament_pkgs
            monkeypatch.setitem(sys.modules, "ament_index_python", ament_mod)
            monkeypatch.setitem(sys.modules, "ament_index_python.packages", ament_pkgs)
        if "bxi_rt_native" not in sys.modules:
            class _NativeStub(types.ModuleType):
                def __getattr__(self, _name: str) -> int:
                    return 0

            monkeypatch.setitem(sys.modules, "bxi_rt_native", _NativeStub("bxi_rt_native"))
        return importlib.import_module(module_name)


def test_control_runtime_config_defaults_and_yaml_alignment():
    cfg = ControlRuntimeConfig()
    assert cfg.deadline_warning_interval_sec == 5.0
    assert cfg.statistics_interval_sec == 15.0

    from_empty = ControlRuntimeConfig.from_mapping({})
    assert from_empty.deadline_warning_interval_sec == 5.0
    assert from_empty.statistics_interval_sec == 15.0

    for rel in (
        "src/bxi_example_py_elf3/config/elf3_state_machine.yaml",
        "src/bxi_example_py_elf3/config/elf3_factory_state_machine.yaml",
    ):
        data = yaml.safe_load((REPO_ROOT / rel).read_text(encoding="utf-8"))
        parsed = ControlRuntimeConfig.from_mapping(data["control_runtime"])
        assert parsed.statistics_interval_sec == 15.0, rel
        assert parsed.deadline_warning_interval_sec == 5.0, rel


def test_report_control_timing_emits_info_summary_even_when_zero_overruns(monkeypatch):
    runtime_mod = _import_with_stub_deps("bxi_rl_framework.platform.runtime", monkeypatch)
    RobotControlRuntime = runtime_mod.RobotControlRuntime

    snapshots = [
        {
            "state": "com.bxi.basic_actions/normal",
            "total_cycles": 750,
            "total_budget_overruns": 0,
            "total_deadline_misses": 0,
            "total_skipped_periods": 0,
            "period_ms": 20.0,
            "wake_late_ms": {"p50": 0.05, "p95": 0.10, "p99": 0.15, "max": 0.20},
            "cycle_ms": {"p50": 1.25, "p95": 1.80, "p99": 2.10, "max": 2.40},
            "frame_interval_ms": {"p50": 20.0, "p95": 20.05, "p99": 20.1, "max": 20.2},
        },
        {
            "state": "com.bxi.basic_actions/normal",
            "total_cycles": 1500,
            "total_budget_overruns": 3,
            "total_deadline_misses": 1,
            "total_skipped_periods": 0,
            "period_ms": 20.0,
            "wake_late_ms": {"p50": 0.05, "p95": 0.10, "p99": 0.15, "max": 0.20},
            "cycle_ms": {"avg": 1.60, "p50": 1.40, "p95": 4.20, "p99": 5.30, "max": 6.10},
            "frame_interval_ms": {"p50": 20.0, "p95": 20.05, "p99": 20.1, "max": 20.2},
        },
    ]

    class _FakeCoord:
        def __init__(self) -> None:
            self.index = 0

        def timing_snapshot(self, *, reset_window: bool = False):
            assert reset_window is True
            snap = snapshots[self.index]
            self.index += 1
            return snap

    rt = object.__new__(RobotControlRuntime)
    rt.config = ControlRuntimeConfig(compute_budget_sec=0.005, statistics_interval_sec=15.0)
    rt._native_coordinator = _FakeCoord()
    rt._logger = _FakeLogger()
    rt._cpu_usage = _FakeCpuUsage()
    rt._last_reported_total_cycles = 0
    rt._last_reported_total_budget_overruns = 0
    rt._last_reported_total_deadline_misses = 0
    rt._last_reported_total_skipped_periods = 0

    rt._report_control_timing()
    info_msgs = [msg for lvl, msg in rt._logger.records if lvl == "info"]
    debug_msgs = [msg for lvl, msg in rt._logger.records if lvl == "debug"]
    assert len(info_msgs) == 1
    assert info_msgs[0] == (
        "[RL] 控制时序摘要 state=com.bxi.basic_actions/normal "
        "ticks=750 avg_ms=1.25 max_ms=2.40 overrun=0 budget_ms=5.00"
    )
    assert len(debug_msgs) == 1
    assert "[RL] 控制周期性能统计" in debug_msgs[0]

    rt._report_control_timing()
    info_msgs = [msg for lvl, msg in rt._logger.records if lvl == "info"]
    assert len(info_msgs) == 2
    assert info_msgs[1] == (
        "[RL] 控制时序摘要 state=com.bxi.basic_actions/normal "
        "ticks=750 avg_ms=1.60 max_ms=6.10 overrun=3 budget_ms=5.00"
    )


def test_native_engine_fatal_callback_ensures_rl_prefix(monkeypatch):
    native_mod = _import_with_stub_deps("bxi_rl_framework.runtime.native_engine", monkeypatch)
    NativeControlCoordinator = native_mod.NativeControlCoordinator

    logged: list[tuple[str, str]] = []
    fatals: list[str] = []

    class _FakeRuntime:
        def _log(self, level: str, message: str) -> bool:
            logged.append((level, message))
            return True

        def _on_control_fatal(self, message: str) -> None:
            fatals.append(message)

    coord = object.__new__(NativeControlCoordinator)
    coord._runtime = _FakeRuntime()
    coord._fatal_error = None

    coord._on_fatal_callback("scheduler crashed")
    assert coord._fatal_error == "[RL] scheduler crashed"
    assert logged[-1] == ("error", "[RL] scheduler crashed")
    assert fatals[-1] == "[RL] scheduler crashed"

    coord._on_fatal_callback("[RL] already prefixed")
    assert coord._fatal_error == "[RL] already prefixed"

    coord._on_fatal_callback("")
    assert coord._fatal_error == "[RL] C++ 控制线程致命异常"


def test_rknn_builder_fallback_includes_timestamp_and_rl_prefix(monkeypatch, capsys):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    monkeypatch.setitem(sys.modules, "rclpy.logging", None)
    rknn_logger = logging.getLogger("bxi.rknn_builder")
    monkeypatch.setattr(rknn_logger, "hasHandlers", lambda: False)
    rknn_builder._log_info("convert started")
    captured = capsys.readouterr().err
    assert _TIMESTAMP_PREFIX_RE.match(captured), captured
    assert "[INFO] [bxi.rknn_builder] [RL] convert started" in captured


def test_onnx_backend_warning_uses_injected_logger_or_timestamped_stderr(
    monkeypatch, capsys
):
    backend = object.__new__(ort_backend.OnnxBackend)
    fake_logger = _FakeLogger()
    backend._logger = fake_logger
    backend._log_warning("[RL] ONNX IO 绑定不可用")
    assert fake_logger.records == [("warning", "[RL] ONNX IO 绑定不可用")]

    backend._logger = None
    monkeypatch.setitem(sys.modules, "rclpy", None)
    monkeypatch.setitem(sys.modules, "rclpy.logging", None)
    from bxi_rl_framework.inference import runtime as inf_runtime

    monkeypatch.setattr(inf_runtime, "get_default_runtime_logger", lambda: None)
    ort_logger = logging.getLogger(ort_backend.__name__)
    monkeypatch.setattr(ort_logger, "hasHandlers", lambda: False)
    backend._log_warning("[RL] ONNX IO 绑定不可用")
    captured = capsys.readouterr().err
    assert _TIMESTAMP_PREFIX_RE.match(captured), captured
    assert "[WARN] [bxi.onnxruntime] [RL] ONNX IO 绑定不可用" in captured


@pytest.mark.parametrize(
    "rel_path",
    [
        "src/bxi_example_py_elf3/launch/example_demo_hw.launch.py",
        "src/bxi_example_py_elf3/launch/example_factory_hw.launch.py",
        "src/remote_controller/launch/remote_controller.launch.py",
        "src/remote_controller/launch/remote_controller_keyboard.launch.py",
        "src/bxi_depth_camera/launch/cameras.launch.py",
        "src/bxi_rl_framework/bxi_rl_framework/mod_api/hardware_launch.py",
    ],
)
def test_production_launches_disable_emulate_tty_and_keep_output_format(rel_path: str):
    text = (REPO_ROOT / rel_path).read_text(encoding="utf-8")
    assert "emulate_tty=True" not in text, rel_path
    assert "emulate_tty=False" in text, rel_path
    assert 'output_format="{line}"' in text, rel_path


@pytest.mark.parametrize(
    "script_rel",
    [
        "script/bxi_rl_manager_start.sh",
        "script/bxi_input_controller_start.sh",
        "script/bxi_camera_start.sh",
    ],
)
def test_start_scripts_warn_on_fallback_dir_failure_and_use_lf(script_rel: str):
    raw = (REPO_ROOT / script_rel).read_bytes()
    assert b"\r\n" not in raw, f"{script_rel} contains CRLF"
    text = raw.decode("utf-8")
    assert "[WARN] [Sys]" in text, script_rel
