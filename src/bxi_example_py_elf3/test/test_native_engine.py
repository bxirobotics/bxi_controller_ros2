"""Offline regressions for the C++ engine and its Python control plane."""

from pathlib import Path
import shutil
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from bxi_example_py_elf3.elf3.model import (
    ELF3_BODY_JOINTS, ELF3_COMMAND_DEFAULTS, ELF3_RESET_JOINTS,
)
from bxi_example_py_elf3.framework.joints import JointLayout, JointStateBuffer
from bxi_example_py_elf3.framework.platform import RobotControlRuntime, RobotObservation
from bxi_example_py_elf3.framework.platform.cpu_affinity import CpuAffinityPlan
from bxi_example_py_elf3.framework.runtime.native_engine import (
    CMotionSnapshot, NativeControlCoordinator, load_rt_library,
)
from bxi_example_py_elf3.framework.runtime.state_machine import RemoteEventAdapter, TransitionRule
from bxi_example_py_elf3.framework.runtime.transition import compile_transition

ROOT = Path(__file__).resolve().parents[1]
BASIC = "com.bxi.basic_actions/"


def test_remote_velocity_is_independent_of_button_edges():
    coord = object.__new__(NativeControlCoordinator)
    coord._motion_buf = CMotionSnapshot()
    coord._platform = SimpleNamespace(raw_cmd_vel=np.zeros(3))
    coord._fast_io = SimpleNamespace(_handle=1)
    coord._c_remote_active = True
    adapter = RemoteEventAdapter({"zero": {"slot": "btn_2", "value": 1}})
    coord._runtime = SimpleNamespace(extract_remote_events=adapter.extract_events)
    edges = iter([1, 0])

    def pop(handle, out):
        edge = next(edges, None)
        if edge is None:
            return 0
        out._obj.slots[2] = edge
        return 1

    def snapshot(handle, out):
        out._obj.vel_des[:] = (0.25, -0.5, 1.0)
        return 1

    coord._lib = SimpleNamespace(
        bxi_fast_io_pop_motion_edge=pop, bxi_fast_io_snapshot_motion=snapshot,
    )
    assert coord._drain_remote_events(sync_only=False) == ["zero"]
    coord._platform.raw_cmd_vel.fill(0)
    assert coord._drain_remote_events(sync_only=False) == []
    np.testing.assert_equal(coord._platform.raw_cmd_vel, [0.25, -0.5, 1.0])


def test_unknown_step_keeps_entire_sequence_in_python():
    coord = object.__new__(NativeControlCoordinator)
    hold = compile_transition("hold", {"type": "hold", "duration": 0.02})
    custom = SimpleNamespace(type_name="customer_transition")
    sequence = SimpleNamespace(type_name="sequence", _plans=(hold, custom))
    assert coord._compile_transition_steps(sequence) == []


def _wait_until(condition):
    deadline = time.monotonic() + 5.0
    while not condition():
        assert time.monotonic() < deadline, "native control did not reach expected state"
        time.sleep(0.005)


@pytest.fixture
def native_runtime(tmp_path, monkeypatch, request):
    # Use real built-in resources with no ROS node, DDS, publishers or hardware.
    if load_rt_library() is None:
        pytest.skip("requires the built Fast I/O library")
    pytest.importorskip("onnxruntime")
    monkeypatch.setenv("BXI_NATIVE_CONTROL", "1")
    monkeypatch.setenv("BXI_ONNX_INTRA_OP_THREADS", "1")
    mods = tmp_path / "mods"
    shutil.copytree(ROOT / "mods" / BASIC[:-1], mods / BASIC[:-1])
    config = yaml.safe_load((ROOT / "config/elf3_state_machine.yaml").read_text())
    config["mod_paths"] = []
    config["graph"] = {"validate": False}
    config["control_runtime"] = {"period_sec": 0.02, "realtime_priority": 0}
    layout = getattr(request, "param", ELF3_RESET_JOINTS)
    joints = JointStateBuffer(layout, dtype=np.float32)
    obs = RobotObservation(
        joints.view, np.array([0., 0., 0., 1.]), np.array([1., 0., 0., 0.]),
        np.zeros(3), np.zeros(3, dtype=np.float32),
    )
    platform = SimpleNamespace(
        _fast_io=SimpleNamespace(_handle=None),
        startup_step=lambda now: True,
        snapshot_control_inputs=lambda: (obs, ()),
    )
    rt = RobotControlRuntime(
        config, built_in_mod_root=mods, command_defaults=ELF3_COMMAND_DEFAULTS,
        ros_node=Mock(), platform=platform, cpu_affinity_plan=CpuAffinityPlan.discover(),
    )
    try:
        coord = rt._native_coordinator
        assert coord is not None
        coord.start()
        _wait_until(lambda: coord._robot_configured)
        yield rt, coord
    finally:
        rt.close()


def test_live_requests_hold_last_frame_and_native_transition(native_runtime):
    rt, coord = native_runtime
    assert rt.request_state(BASIC + "initial_pos", trigger="test")
    assert rt.request_state(BASIC + "pd_brake", trigger="test", transition="first_frame_switch")
    sm = rt.framework.state_machine
    with rt._framework_lock:
        assert sm._active is coord._native_transition
        assert rt.framework.last_motor_frame.kp[0] == 500.0
    _wait_until(lambda: rt.current_state_name == BASIC + "pd_brake")
    coord.stop()
    coord.sync_telemetry_to_framework()
    assert coord._tel_buf.python_fallback_cycles == 4  # startup, two requests, completion
    assert coord._tel_buf.native_zero_gil_cycles >= 49
    assert coord.fatal_error is None


def test_multiple_after_rules_without_status_polling(native_runtime):
    rt, coord = native_runtime
    sm = rt.framework.state_machine
    fired = []
    with rt._framework_lock:
        sm._actions["mark"] = lambda: fired.append(sm.state_elapsed)
        sm._rules[BASIC + "initial_pos"] = [
            TransitionRule(action="mark", after=0.06),
            TransitionRule(to_state=BASIC + "zero_torque", after=0.12),
        ]
    assert rt.request_state(BASIC + "initial_pos", trigger="test")
    _wait_until(lambda: rt.current_state_name == BASIC + "zero_torque")
    assert fired == pytest.approx([0.06])
    assert coord.fatal_error is None


@pytest.mark.parametrize("native_runtime", [
    ELF3_BODY_JOINTS, ELF3_RESET_JOINTS,
    JointLayout(tuple(reversed(ELF3_RESET_JOINTS.names)), label="permuted"),
], indirect=True, ids=["29", "31", "permuted"])
def test_applause_targets_only_named_arms_and_finishes_once(native_runtime):
    rt, coord = native_runtime
    state = rt.framework.robot_states[BASIC + "applause"]
    for resource in state.required_resources:
        resource.request()
    _wait_until(lambda: all(r.status == "ready" for r in state.required_resources))
    assert state.policy._native_policy is not None
    markers = np.arange(14, dtype=np.float32) + 10
    object.__setattr__(state.clip, "positions", np.tile(markers, (20, 1)))
    object.__setattr__(state.clip, "fps", 50.0)
    assert rt.request_state(state.name, trigger="test")
    _wait_until(lambda: rt.current_state_name == state.name)
    coord.stop()
    last = rt.framework.last_motor_frame
    for i, name in enumerate(ELF3_BODY_JOINTS.names[-14:]):
        assert last.qpos[last.layout.index(name)] == markers[i]
    for name in ELF3_BODY_JOINTS.names[:15]:
        assert last.qpos[last.layout.index(name)] < 10
    coord.start()
    _wait_until(lambda: rt.framework.state_machine.in_transition)
    coord.stop()
    coord.sync_telemetry_to_framework()
    assert coord._tel_buf.python_fallback_cycles == 3  # startup, entry and finish
    assert state.frame == 20
    assert coord.fatal_error is None


def test_native_normal_run_preheat_and_blend(native_runtime):
    rt, coord = native_runtime
    assert rt.request_state(BASIC + "normal", trigger="test")
    assert rt.request_state(BASIC + "normal_run", trigger="test", transition="dual_running_blend")
    _wait_until(lambda: rt.current_state_name == BASIC + "normal_run" or coord.fatal_error)
    assert coord.fatal_error is None
    pol = rt.framework.state_machine.current.policy
    assert pol._native_policy is not None
    # Duplicate Python inference session is closed once C++ session owns execution,
    # while cached custom metadata stays readable.
    assert pol._backend._session is None
    assert isinstance(pol._backend.metadata, dict)


def test_rknn_disabled_by_default_until_env_opted_in(tmp_path, monkeypatch):
    from bxi_example_py_elf3.framework.inference.backends.base import (
        BackendAvailability,
        BackendFactory,
        InferenceBackend,
    )
    from bxi_example_py_elf3.framework.inference.backends.rknn import (
        RknnBackend,
        RknnBackendFactory,
    )
    from bxi_example_py_elf3.framework.inference.model import (
        ModelArtifact,
        ModelSpec,
        OnnxArtifact,
        RknnArtifact,
    )
    from bxi_example_py_elf3.framework.inference.runtime import (
        BackendRegistry,
        InferenceRuntime,
        rknn_enabled_by_env,
    )
    from bxi_example_py_elf3.framework.runtime.native_engine import NativePolicyHandle

    monkeypatch.delenv("BXI_ENABLE_RKNN", raising=False)
    assert rknn_enabled_by_env() is False

    onnx_file = tmp_path / "policy.onnx"
    rknn_file = tmp_path / "policy.rknn"
    onnx_file.write_bytes(b"onnx")
    rknn_file.write_bytes(b"rknn")

    rknn_open_called = False

    class _GuardedRknnFactory(RknnBackendFactory):
        def availability(self, artifact: ModelArtifact) -> BackendAvailability:
            if isinstance(artifact, RknnArtifact):
                return BackendAvailability(True, "mock rknn available")
            return BackendAvailability(False, "not rknn")

        def open(self, artifact: ModelArtifact, spec: ModelSpec) -> InferenceBackend:
            nonlocal rknn_open_called
            rknn_open_called = True
            raise AssertionError("RKNN must not be opened when BXI_ENABLE_RKNN is unset")

    class _StubOnnxBackend(InferenceBackend):
        backend_name = "onnxruntime"
        input_names = ("obs",)
        output_names = ("action",)

        def input_shape(self, name: str):
            return (1, 4)

        def output_shape(self, name: str):
            return (1, 2)

        def run(self, inputs):
            return {"action": np.zeros((1, 2), dtype=np.float32)}

    class _StubOnnxFactory(BackendFactory):
        backend_name = "onnxruntime"

        def availability(self, artifact: ModelArtifact) -> BackendAvailability:
            return BackendAvailability(isinstance(artifact, OnnxArtifact), "stub onnx")

        def open(self, artifact: ModelArtifact, spec: ModelSpec) -> InferenceBackend:
            return _StubOnnxBackend()

    warnings_seen: list[str] = []
    logger = SimpleNamespace(info=lambda msg: None, warning=warnings_seen.append)
    runtime = InferenceRuntime(
        registry=BackendRegistry((_GuardedRknnFactory(), _StubOnnxFactory())),
        logger=logger,
    )
    spec = ModelSpec(
        artifacts=(RknnArtifact(rknn_file), OnnxArtifact(onnx_file)),
        input_names=("obs",),
        output_names=("action",),
    )
    backend = runtime.open_backend(spec)
    assert backend.backend_name == "onnxruntime"
    assert rknn_open_called is False
    assert warnings_seen == []

    fake_rknn_obj = object.__new__(RknnBackend)
    assert NativePolicyHandle._resolve_native_backend(fake_rknn_obj, spec) is None

    monkeypatch.setenv("BXI_ENABLE_RKNN", "1")
    assert rknn_enabled_by_env() is True
    resolved = NativePolicyHandle._resolve_native_backend(fake_rknn_obj, spec)
    assert resolved is not None and resolved[1] == str(rknn_file)


def test_reentrant_request_state_on_sync_thread_and_native_imu_latch():
    import threading
    from bxi_example_py_elf3.framework.runtime.native_engine import CEngineTelemetry

    coord = object.__new__(NativeControlCoordinator)
    coord._handle = 123
    coord._robot_configured = True
    coord._imu_notified = False
    coord._sync_thread_id = threading.get_ident()
    coord._requests = []
    coord._tel_buf = CEngineTelemetry()
    coord._native_states = set()
    coord._native_transition = None

    requested: list[tuple[str, dict]] = []
    coord._runtime = SimpleNamespace(
        _stop_event=threading.Event(),
        _framework_lock=threading.RLock(),
    )
    coord._framework = SimpleNamespace(
        loop_count=0,
        current_cmd_vel=np.zeros(3, dtype=np.float32),
        state_machine=SimpleNamespace(_active=None, current_state_name="s0", current_state_id=1),
        request_state=lambda name, **kw: (requested.append((name, kw)) or True),
    )

    # Re-entrant call on _sync_thread_id delegates immediately without waiting on Future/CV.
    assert coord.request_state(BASIC + "pd_brake", trigger="action_cb") is True
    assert requested == [(BASIC + "pd_brake", {"trigger": "action_cb"})]

    # Native IMU timeout telemetry triggers diagnostic hook once and clears cleanly via C API.
    latched_logs = []
    cleared_handles = []
    coord._platform = SimpleNamespace(
        _latch_imu_timeout_from_native=lambda: latched_logs.append(True),
    )

    def fake_get_tel(handle, out_ptr):
        out_ptr._obj.loop_count = 42
        out_ptr._obj.imu_protection_latched = 1

    coord._lib = SimpleNamespace(
        bxi_rt_engine_get_telemetry=fake_get_tel,
        bxi_rt_engine_clear_imu_protection=lambda h: cleared_handles.append(h),
    )
    coord.sync_telemetry_to_framework()
    assert latched_logs == [True]
    assert coord._imu_notified is True
    assert requested[-1] == (
        "com.bxi.basic_actions/imu_protection",
        {"trigger": "imu_timeout", "force": True},
    )
    # Re-entrant request while IMU protection is latched must be rejected.
    assert coord.request_state(BASIC + "pd_brake", trigger="blocked") is False

    coord.clear_imu_protection()
    assert cleared_handles == [123]
    assert coord._imu_notified is False
