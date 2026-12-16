"""pybind11 control-plane coordinator and policy factories for bxi_rt_native."""

from __future__ import annotations

from collections.abc import Sequence
from concurrent.futures import Future, TimeoutError as FutureTimeout
from dataclasses import dataclass
import importlib.util
import os
from pathlib import Path
import threading
import time
from typing import Any

import bxi_rt_native
import numpy as np
from numpy.typing import NDArray

from bxi_example_py_elf3.framework.inference.backends.onnxruntime import onnx_intra_op_threads
from bxi_example_py_elf3.framework.inference.model import ModelSpec, OnnxArtifact, RknnArtifact
from bxi_example_py_elf3.framework.inference.runtime import rknn_enabled_by_env

_MOTION_SLOT_NAMES = (
    "mode",
    "btn_1", "btn_2", "btn_3", "btn_4", "btn_5",
    "btn_6", "btn_7", "btn_8", "btn_9", "btn_10",
    "axis_1", "axis_2", "axis_3", "axis_4", "axis_5",
    "axis_6", "axis_7", "axis_8", "axis_9", "axis_10",
)

_FEATURE_KIND = {
    "command": bxi_rt_native.FEATURE_COMMAND,
    "motion_anchor_ori_b": bxi_rt_native.FEATURE_MOTION_ANCHOR_ORI_B,
    "projected_gravity": bxi_rt_native.FEATURE_PROJECTED_GRAVITY,
    "base_ang_vel": bxi_rt_native.FEATURE_BASE_ANG_VEL,
    "base_lin_vel": bxi_rt_native.FEATURE_BASE_LIN_VEL,
    "joint_pos": bxi_rt_native.FEATURE_JOINT_POS,
    "joint_vel": bxi_rt_native.FEATURE_JOINT_VEL,
    "actions": bxi_rt_native.FEATURE_ACTIONS,
}

_CURVE_MAP = {
    "linear": bxi_rt_native.CURVE_LINEAR,
    "smoothstep": bxi_rt_native.CURVE_SMOOTHSTEP,
    "smootherstep": bxi_rt_native.CURVE_SMOOTHERSTEP,
}

_GAIN_START_MAP = {
    "current": bxi_rt_native.GAIN_START_CURRENT,
    "zero": bxi_rt_native.GAIN_START_ZERO,
    "target": bxi_rt_native.GAIN_START_TARGET,
}


def locate_onnxruntime_shared_library() -> str:
    override = os.environ.get("BXI_ORT_LIB", "").strip()
    if override and Path(override).is_file():
        return override
    spec = importlib.util.find_spec("onnxruntime")
    if spec is None or spec.origin is None:
        return ""
    capi_dir = Path(spec.origin).resolve().parent / "capi"
    if not capi_dir.is_dir():
        return ""
    for pattern in ("libonnxruntime.so*", "onnxruntime.dll", "libonnxruntime*.dylib"):
        for candidate in sorted(capi_dir.glob(pattern)):
            if candidate.is_file() and "providers" not in candidate.name:
                return str(candidate)
    return ""


@dataclass(frozen=True, slots=True)
class NativeModelInfo:
    """Resolved model artifact and ONNX metadata without opening an ORT session."""

    backend_type: int
    model_path: str
    lib_path: str
    core_mask: int
    metadata: dict[str, str]
    input_shapes: dict[str, tuple[object, ...]]
    output_shapes: dict[str, tuple[object, ...]]


def _pb_fields(buf: memoryview):
    """Minimal protobuf wire iterator yielding (field_no, wire_type, value)."""
    pos, end = 0, len(buf)
    while pos < end:
        tag = shift = 0
        while True:
            b = buf[pos]; pos += 1
            tag |= (b & 0x7F) << shift
            if not (b & 0x80):
                break
            shift += 7
        field_no, wire = tag >> 3, tag & 7
        if wire == 0:
            val = shift = 0
            while True:
                b = buf[pos]; pos += 1
                val |= (b & 0x7F) << shift
                if not (b & 0x80):
                    break
                shift += 7
            yield field_no, wire, val
        elif wire == 1:
            pos += 8
        elif wire == 2:
            ln = shift = 0
            while True:
                b = buf[pos]; pos += 1
                ln |= (b & 0x7F) << shift
                if not (b & 0x80):
                    break
                shift += 7
            yield field_no, wire, buf[pos : pos + ln]
            pos += ln
        elif wire == 5:
            pos += 4
        else:
            raise ValueError(f"unsupported protobuf wire type {wire}")


def _parse_onnx_value_info(buf: memoryview) -> tuple[str, tuple[object, ...]]:
    name, dims = "", []
    for fno, wire, val in _pb_fields(buf):
        if fno == 1 and wire == 2:
            name = bytes(val).decode("utf-8")
        elif fno == 2 and wire == 2:
            for tfno, twire, tval in _pb_fields(val):
                if tfno == 1 and twire == 2:  # tensor_type
                    for sfno, swire, sval in _pb_fields(tval):
                        if sfno == 2 and swire == 2:  # shape
                            for dfno, dwire, dval in _pb_fields(sval):
                                if dfno == 1 and dwire == 2:  # dim
                                    dim: object = "?"
                                    for xfno, xwire, xval in _pb_fields(dval):
                                        if xfno == 1 and xwire == 0 and xval:
                                            dim = int(xval)
                                        elif xfno == 2 and xwire == 2:
                                            dim = bytes(xval).decode("utf-8") or "?"
                                    dims.append(dim)
    return name, tuple(dims)


def _inspect_onnx_file(path: Path) -> tuple[dict[str, str], dict[str, tuple[object, ...]], dict[str, tuple[object, ...]]]:
    """Read metadata_props and graph I/O shapes directly from ONNX protobuf."""
    meta: dict[str, str] = {}
    in_shapes: dict[str, tuple[object, ...]] = {}
    out_shapes: dict[str, tuple[object, ...]] = {}
    raw = memoryview(path.read_bytes())
    for fno, wire, val in _pb_fields(raw):
        if fno == 14 and wire == 2:  # metadata_props
            k = v = ""
            for mfno, mwire, mval in _pb_fields(val):
                if mfno == 1 and mwire == 2:
                    k = bytes(mval).decode("utf-8")
                elif mfno == 2 and mwire == 2:
                    v = bytes(mval).decode("utf-8")
            if k:
                meta[k] = v
        elif fno == 7 and wire == 2:  # graph
            for gfno, gwire, gval in _pb_fields(val):
                if gfno == 11 and gwire == 2:  # input
                    name, shape = _parse_onnx_value_info(gval)
                    if name:
                        in_shapes[name] = shape
                elif gfno == 12 and gwire == 2:  # output
                    name, shape = _parse_onnx_value_info(gval)
                    if name:
                        out_shapes[name] = shape
    return meta, in_shapes, out_shapes


def resolve_native_model(model: str | Path | ModelSpec, *, backend: str = "auto") -> NativeModelInfo:
    """Read model metadata and pick C++ ONNX or RKNN backend."""
    onnx_path: Path | None = None
    rknn_path: Path | None = None
    core_mask = 0
    meta: dict[str, str] = {}
    in_shapes: dict[str, tuple[object, ...]] = {}
    out_shapes: dict[str, tuple[object, ...]] = {}

    if isinstance(model, ModelSpec):
        for art in model.artifacts:
            if isinstance(art, RknnArtifact):
                rknn_path = art.resolved_path
                core_mask = int(art.core_mask) if isinstance(art.core_mask, int) else 0
                if art.source_onnx is not None and onnx_path is None:
                    onnx_path = Path(art.source_onnx).expanduser().resolve()
                meta = dict(art.metadata) if art.metadata else meta
                in_shapes = dict(art.input_shapes) if art.input_shapes else in_shapes
                out_shapes = dict(art.output_shapes) if art.output_shapes else out_shapes
            elif isinstance(art, OnnxArtifact) and onnx_path is None:
                onnx_path = art.resolved_path
    else:
        onnx_path = Path(model).expanduser().resolve()
        rknn_path = onnx_path.with_suffix(".rknn")

    if onnx_path is not None and (not meta or not in_shapes):
        if not onnx_path.is_file():
            raise FileNotFoundError(f"ONNX model not found: {onnx_path}")
        f_meta, f_in, f_out = _inspect_onnx_file(onnx_path)
        meta, in_shapes, out_shapes = meta or f_meta, in_shapes or f_in, out_shapes or f_out

    if rknn_path is not None and rknn_path.is_file() and (backend == "rknn" or (backend == "auto" and rknn_enabled_by_env())):
        return NativeModelInfo(
            bxi_rt_native.BACKEND_RKNN, str(rknn_path), os.environ.get("BXI_RKNN_LIB", ""),
            core_mask, meta, in_shapes, out_shapes,
        )
    if onnx_path is None or not onnx_path.is_file():
        raise FileNotFoundError(f"cannot resolve native model file from {model!r}")
    return NativeModelInfo(
        bxi_rt_native.BACKEND_ONNX, str(onnx_path), locate_onnxruntime_shared_library(),
        0, meta, in_shapes, out_shapes,
    )


def create_normal_kernel(
    info: NativeModelInfo, default_pos: Any, kp: Any, kd: Any, action_scale: Any
) -> bxi_rt_native.PolicyKernel:
    return bxi_rt_native.PolicyKernel.create_normal(
        info.backend_type, info.model_path, info.lib_path, onnx_intra_op_threads(), info.core_mask,
        default_pos, kp, kd, action_scale,
    )


def create_amp_kernel(
    info: NativeModelInfo, default_pos: Any, kp: Any, kd: Any, action_scale: Any,
    subset_indices: Sequence[int] | NDArray[np.integer] = (),
) -> bxi_rt_native.PolicyKernel:
    return bxi_rt_native.PolicyKernel.create_amp(
        info.backend_type, info.model_path, info.lib_path, onnx_intra_op_threads(), info.core_mask,
        default_pos, kp, kd, action_scale, np.asarray(subset_indices, dtype=np.int32),
    )


def create_motion_kernel(
    info: NativeModelInfo, *, is_history_mode: bool, include_gravity: bool,
    reference_residual: bool, fixed_pos: bool, start_frame: int,
    default_pos: Any, kp: Any, kd: Any, action_scale: Any,
    motion_quat_wxyz: Any, motion_joint_pos: Any, motion_joint_vel: Any,
    window_offsets: Sequence[int] = (), observation_names: Sequence[str] = (),
    observation_history_lengths: Sequence[int] = (),
) -> bxi_rt_native.PolicyKernel:
    mq = np.asarray(motion_quat_wxyz, dtype=np.float32)
    if mq.ndim == 3:
        mq = mq[:, 0, :]
    feature_kinds: list[int] = []
    if is_history_mode:
        for fname in observation_names:
            if fname not in _FEATURE_KIND:
                raise ValueError(f"unsupported motion observation feature: {fname!r}")
            feature_kinds.append(_FEATURE_KIND[fname])
    return bxi_rt_native.PolicyKernel.create_motion(
        backend_type=info.backend_type, model_path=info.model_path, lib_path=info.lib_path,
        intra_op_threads=onnx_intra_op_threads(), rknn_core_mask=info.core_mask,
        is_history_mode=bool(is_history_mode), include_gravity=bool(include_gravity),
        reference_residual=bool(reference_residual), fixed_pos=bool(fixed_pos),
        start_frame=int(start_frame), default_pos=default_pos, kp=kp, kd=kd, action_scale=action_scale,
        motion_quat_wxyz=mq, motion_joint_pos=motion_joint_pos, motion_joint_vel=motion_joint_vel,
        window_offsets=[int(v) for v in window_offsets], feature_kinds=feature_kinds,
        feature_history_lengths=[int(v) for v in observation_history_lengths],
    )


class _MotionSlotNamespace:
    __slots__ = _MOTION_SLOT_NAMES

    def __init__(self, slots: Sequence[int]) -> None:
        for idx, attr in enumerate(_MOTION_SLOT_NAMES):
            setattr(self, attr, int(slots[idx]))


class NativeControlCoordinator:
    """Own the C++ 50 Hz RT loop while keeping Python state-machine authority."""

    def __init__(self, *, runtime: Any, fast_io: Any, control_cpus: frozenset[int] | None) -> None:
        if fast_io is None or fast_io.native is None:
            raise RuntimeError("active FastIoBridge is required for NativeControlCoordinator")
        self._runtime = runtime
        self._framework = runtime.framework
        self._builtin_ids = {
            mod.id for mod in self._framework.mod_runtime.mods
            if mod.root.parent.resolve() == runtime._built_in_mod_root
        }
        self._platform = runtime._platform
        self._fast_io = fast_io
        self._plan_gen = 0
        self._robot_configured = False
        self._native_states: set[str] = set()
        self._native_transition = None
        self._source_slot = -1
        self._requests: list[tuple[Future[bool], str, dict[str, Any]]] = []
        self._imu_notified = False
        self._sync_thread_id: int | None = None
        self._uses_python_cycle = False
        self._navigation_lock = threading.Lock()
        self._running = False
        self._fatal_error: str | None = None

        if not fast_io.enable_remote_and_override(
            motion_topic="motion_commands",
            override_topic=str(getattr(self._platform, "motor_override_topic", "")),
            override_timeout_sec=float(getattr(self._platform, "motor_override_timeout_sec", 0.2)),
            override_release_blend_sec=float(getattr(self._platform, "motor_override_release_blend_sec", 0.2)),
        ):
            raise RuntimeError("native remote and override subscriptions unavailable")

        cfg = runtime.config
        self._engine: bxi_rt_native.RtControlEngine | None = bxi_rt_native.RtControlEngine(
            fast_io.native,
            int(round(cfg.period_sec * 1e9)), int(round(cfg.compute_budget_sec * 1e9)),
            int(round(cfg.deadline_tolerance_sec * 1e9)),
            sorted(control_cpus) if control_cpus else (), int(cfg.realtime_priority),
            self._on_sync_callback, self._on_warn_callback, self._on_fatal_callback,
        )

    @property
    def is_running(self) -> bool:
        return self._running and self._engine is not None and self._fatal_error is None

    @property
    def fatal_error(self) -> str | None:
        return self._fatal_error

    @property
    def uses_python_cycle(self) -> bool:
        return self._uses_python_cycle

    def clear_imu_protection(self) -> None:
        with self._runtime._framework_lock:
            self._imu_notified = False
            if self._engine is not None:
                self._engine.clear_imu_protection()

    def start(self) -> None:
        if self._engine is None or self._running:
            return
        self._fatal_error = None
        with self._runtime._framework_lock:
            self._running = True
            if not self._engine.start():
                self._running = False
                raise RuntimeError("failed to start C++ 50 Hz RT control engine")

    def request_stop(self) -> None:
        if self._engine is not None:
            self._engine.request_stop()

    def stop(self, timeout_sec: float = 5.0) -> None:
        if self._engine is None:
            return
        if not self._engine.stop(float(timeout_sec)):
            raise RuntimeError("C++ 50 Hz RT control engine did not stop within timeout")
        if self._running:
            with self._runtime._framework_lock:
                if self._robot_configured:
                    self._read_control_frame()
                self._running = False
                self._reject_requests()

    def close(self) -> None:
        engine = self._engine
        if engine is None:
            return
        if self._running:
            self.stop(3.0)
        with self._runtime._framework_lock, self._navigation_lock:
            self._engine = None
            engine.close()

    def maintenance_wait_sec(self, guard_sec: float) -> float:
        if self._engine is None:
            return 0.0
        wait_ns = int(self._engine.maintenance_wait_ns(max(0, int(round(float(guard_sec) * 1e9)))))
        return wait_ns / 1e9 if wait_ns > 0 else 0.0

    def _decorate_timing(self, data: dict[str, Any]) -> dict[str, object]:
        data["state"] = self._state_name_for_id(int(data.pop("last_state_id", 0)))
        last_miss = data.get("last_miss")
        if isinstance(last_miss, dict):
            last_miss["state"] = self._state_name_for_id(int(last_miss.pop("state_id", 0)))
        data["fatal_error"] = self._fatal_error
        return data

    def timing_snapshot(self, *, reset_window: bool = False) -> dict[str, object]:
        if self._engine is None:
            z = {"p50": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0}
            return {
                "period_ms": self._runtime.config.period_sec * 1000.0,
                "compute_budget_ms": self._runtime.config.compute_budget_sec * 1000.0,
                "cycles": 0, "budget_overruns": 0, "deadline_misses": 0, "skipped_periods": 0,
                "total_cycles": 0, "total_budget_overruns": 0, "total_deadline_misses": 0, "total_skipped_periods": 0,
                "state": "stopped", "wake_late_ms": dict(z), "cycle_ms": dict(z),
                "frame_interval_ms": dict(z), "finish_late_ms": dict(z), "last_miss": None, "fatal_error": self._fatal_error,
            }
        return self._decorate_timing(dict(self._engine.get_timing(bool(reset_window))))

    def status_snapshot(self) -> dict[str, object]:
        if self._engine is None:
            return {
                "period_ms": self._runtime.config.period_sec * 1000.0,
                "compute_budget_ms": self._runtime.config.compute_budget_sec * 1000.0,
                "total_cycles": 0, "total_budget_overruns": 0, "total_deadline_misses": 0, "total_skipped_periods": 0,
                "state": "stopped", "last_miss": None, "fatal_error": self._fatal_error,
            }
        return self._decorate_timing(dict(self._engine.get_status()))

    def drain_completion_misses(self) -> list[dict[str, object]]:
        if self._engine is None:
            return []
        return [{**item, "state": self._state_name_for_id(int(item["state_id"]))} for item in self._engine.pop_misses()]

    def sync_telemetry_to_framework(self) -> None:
        if self._engine is None or not self._robot_configured:
            return
        t = self._engine.get_telemetry()
        self._framework.loop_count = int(t["loop_count"])
        self._framework.current_cmd_vel[:] = t["current_cmd_vel"]
        sm = self._framework.state_machine
        if t["imu_protection_latched"]:
            self._reject_requests()
            if not self._imu_notified:
                latch_log = getattr(self._platform, "_latch_imu_timeout_from_native", None)
                if callable(latch_log):
                    latch_log()
                else:
                    self._platform._imu_protection_latched = True
                self._framework.request_state("com.bxi.basic_actions/imu_protection", trigger="imu_timeout", force=True)
                self._imu_notified = True
            return
        if sm._active is not None and sm._active is self._native_transition:
            if t["in_transition"]:
                sm._active.session._elapsed = float(t["transition_elapsed_sec"])
        elif sm.current_state_name in self._native_states and int(t["active_state_id"]) == sm.current_state_id and not t["in_transition"]:
            sm.state_elapsed = float(t["state_elapsed_sec"])

    def update_navigation(self, enabled: bool, command: Sequence[float]) -> None:
        with self._navigation_lock:
            if self._engine is not None:
                self._engine.update_nav_cmd(bool(enabled), *(float(v) for v in command))

    def _read_control_frame(self) -> None:
        assert self._engine is not None
        last = self._framework.last_motor_frame
        elapsed = float(self._engine.read_last_frame(last.qpos, last.vel, last.torque, last.kp, last.kd))
        if elapsed < 0.0:
            raise RuntimeError("failed to read native control frame")
        sm = self._framework.state_machine
        if sm.current_state_name in self._native_states and sm._active is None:
            sm.state_elapsed = elapsed

    def _reject_requests(self) -> None:
        for future, _, _ in self._requests:
            future.set_result(False)
        self._requests.clear()

    def request_state(self, name: str, **kwargs: Any) -> bool:
        if self._sync_thread_id == threading.get_ident():
            if self._engine is None or self._runtime._stop_event.is_set() or self._imu_notified:
                return False
            return self._framework.request_state(name, **kwargs)
        with self._runtime._framework_lock:
            if self._engine is None or self._runtime._stop_event.is_set():
                return False
            if not self._robot_configured:
                return self._framework.request_state(name, **kwargs)
            if self._imu_notified:
                return False
            if not self._running:
                self._read_control_frame()
                accepted = self._framework.request_state(name, **kwargs)
                if accepted:
                    self._commit_current_plan()
                return accepted
            result: Future[bool] = Future()
            self._requests.append((result, name, kwargs))
            self._engine.request_sync()
        while True:
            try:
                return result.result(timeout=self._runtime.config.period_sec)
            except FutureTimeout:
                if result.done():
                    return result.result()
                with self._runtime._framework_lock:
                    self.sync_telemetry_to_framework()
                    if not self.is_running or self._runtime._stop_event.is_set():
                        self._reject_requests()

    def _state_name_for_id(self, state_id: int) -> str:
        return "startup" if state_id == 0 and not self._robot_configured else self._framework.state_name_by_id.get(state_id, "unknown")

    def _on_warn_callback(self, text: str) -> None:
        if text:
            self._runtime._log("warning", f"[RL] C++ 实时控制线程调度降级 detail={text}")

    def _on_fatal_callback(self, text: str) -> None:
        msg = text or "[RL] C++ 控制线程致命异常"
        self._fatal_error = msg
        self._runtime._log("error", msg)
        self._runtime._on_control_fatal(msg)

    def _drain_remote_events(self, *, sync_only: bool) -> list[str]:
        events: list[str] = []
        while (edge := self._fast_io.pop_motion_edge()) is not None:
            events.extend(self._runtime.extract_remote_events(_MotionSlotNamespace(edge.slots), sync_only=sync_only))
        snap = self._fast_io.snapshot_motion()
        if snap is not None:
            self._platform.raw_cmd_vel[:] = snap.vel_des
        return events

    def _on_sync_callback(
        self, reason: int, dt_sec: float,
        out_pos: NDArray[np.float32], out_vel: NDArray[np.float32],
        out_torque: NDArray[np.float32], out_kp: NDArray[np.float32], out_kd: NDArray[np.float32],
    ) -> tuple[int, int, int]:
        default_period_ns = int(round(self._runtime.config.period_sec * 1e9))
        try:
            return self._handle_sync(int(reason), float(dt_sec), out_pos, out_vel, out_torque, out_kp, out_kd, default_period_ns)
        except BaseException as exc:
            msg = f"[RL] 控制面边界同步异常 err={exc}"
            self._fatal_error = msg
            self.request_stop()
            self._runtime._log("error", msg)
            self._runtime._on_control_fatal(msg)
            return (-1, 0, default_period_ns)

    def _handle_sync(
        self, reason: int, dt_sec: float,
        out_pos: NDArray[np.float32], out_vel: NDArray[np.float32],
        out_torque: NDArray[np.float32], out_kp: NDArray[np.float32], out_kd: NDArray[np.float32],
        default_period_ns: int,
    ) -> tuple[int, int, int]:
        if self._runtime._stop_event.is_set():
            return (-1, 0, default_period_ns)

        if reason == bxi_rt_native.SYNC_STARTUP:
            self._drain_remote_events(sync_only=True)
            if not self._platform.startup_step(time.monotonic()):
                return (-1, 0, default_period_ns)
            obs, init_events = self._platform.snapshot_control_inputs()
            with self._runtime._framework_lock:
                self._sync_thread_id = threading.get_ident()
                try:
                    self._framework._set_observation(obs)
                    self._framework._apply_pending_state_requests()
                    if init_events:
                        self._framework.state_machine._handle_events(init_events)
                    self._configure_robot_and_states_once()
                    self._commit_current_plan()
                    return (0, int(self._framework.current_state_id), int(round(self._framework.desired_control_period * 1e9)))
                finally:
                    self._sync_thread_id = None

        post_step = reason in (bxi_rt_native.SYNC_TRANSITION_FINISHED, bxi_rt_native.SYNC_REPLAY_FINISHED)
        events = () if post_step else self._drain_remote_events(sync_only=False)
        obs, py_events = self._platform.snapshot_control_inputs()
        all_events = (*py_events, *events)
        if all_events:
            self._runtime._last_control_events = all_events

        with self._runtime._framework_lock:
            self._sync_thread_id = threading.get_ident()
            try:
                fw, sm = self._framework, self._framework.state_machine
                self._read_control_frame()
                fw._set_observation(obs)
                frame = None
                if reason == bxi_rt_native.SYNC_ORIENTATION_UNSAFE:
                    self._reject_requests()
                    fw.is_orientation_unsafe(obs.quat_xyzw)
                    fw.request_state("com.bxi.basic_actions/zero_torque", trigger="safety", force=True)
                elif reason == bxi_rt_native.SYNC_TRANSITION_FINISHED:
                    if sm._active is not self._native_transition or sm._active is None:
                        raise RuntimeError("unexpected native transition completion")
                    sm._finish_active_transition()
                elif reason == bxi_rt_native.SYNC_REPLAY_FINISHED:
                    sm.current.on_replay_finished(fw)
                else:
                    fw.dt = dt_sec
                    for future, name, kwargs in self._requests:
                        try:
                            future.set_result(fw.request_state(name, **kwargs))
                        except Exception as exc:
                            future.set_exception(exc)
                    self._requests.clear()
                    if reason == bxi_rt_native.SYNC_PYTHON_FALLBACK:
                        frame = fw.update(obs, all_events, dt_sec)
                    else:
                        source = sm.current
                        sm._handle_events(all_events)
                        if sm._active is None:
                            sm._advance_pending(dt_sec)
                            sm._poll_resource_preparation()
                        if sm._active is None and sm.current is source:
                            sm.state_elapsed += dt_sec
                            sm._handle_after_rules()
                        if not self._commit_current_plan():
                            if sm.current is source and sm._active is None:
                                sm.state_elapsed = max(0.0, sm.state_elapsed - dt_sec)
                            frame = fw.update(obs, (), dt_sec)
                        else:
                            return (0, int(fw.current_state_id), int(round(fw.desired_control_period * 1e9)))

                self._commit_current_plan()
                state_id = int(fw.current_state_id)
                next_period_ns = int(round(fw.desired_control_period * 1e9))
                if frame is not None and out_pos.shape[0] == frame.layout.dof_num:
                    np.copyto(out_pos, frame.qpos)
                    np.copyto(out_vel, frame.vel)
                    np.copyto(out_torque, frame.torque)
                    np.copyto(out_kp, frame.kp)
                    np.copyto(out_kd, frame.kd)
                    return (1, state_id, next_period_ns)
                return (0, state_id, next_period_ns)
            finally:
                self._sync_thread_id = None

    def _configure_robot_and_states_once(self) -> None:
        if self._robot_configured or self._engine is None:
            return
        robot_layout = self._framework.robot_layout
        prot_state = self._framework.robot_states.get("com.bxi.basic_actions/imu_protection")
        ok = self._engine.configure_robot(
            int(robot_layout.dof_num),
            bool(getattr(self._platform, "imu_required", False)),
            float(getattr(self._platform, "imu_runtime_timeout_sec", 1.0)),
            float(getattr(prot_state, "_kp_value", 20.0)) if prot_state else 20.0,
            float(getattr(prot_state, "_kd_value", 2.0)) if prot_state else 2.0,
            int(self._framework.state_id_by_name.get("com.bxi.basic_actions/imu_protection", -1)),
            int(self._framework.state_id_by_name.get("com.bxi.basic_actions/zero_torque", -1)),
            bool(getattr(self._platform, "motor_override_allow_in_zero_torque", False)),
        )
        if not ok:
            raise RuntimeError("native engine rejected robot layout")
        last = self._framework.last_motor_frame
        self._engine.sync_last_frame(last.qpos, last.vel, last.torque, last.kp, last.kd)
        self._robot_configured = True

    def _attach_policy(self, policy_obj: Any) -> int:
        kernel = getattr(policy_obj, "_native_policy", None)
        return -1 if self._engine is None or kernel is None else int(self._engine.attach_policy(kernel))

    def _populate_mapper(self, spec: bxi_rt_native.StateSpec, obs_layout: Any, act_layout: Any) -> None:
        robot_layout = self._framework.robot_layout
        robot_dof = int(robot_layout.dof_num)
        if obs_layout is not None:
            spec.set_gather(robot_dof, [robot_layout.index(n) for n in obs_layout.names])
        if act_layout is not None:
            b = self._framework._command_resolver.compile(act_layout)
            spec.set_scatter(
                int(act_layout.dof_num), robot_dof,
                b._selected_source_indices, b._selected_robot_indices,
                b._missing_indices, b._missing_position, b._missing_kp, b._missing_kd,
            )

    def _bind_policy(self, spec: bxi_rt_native.StateSpec, pol: Any) -> int:
        pid = self._attach_policy(pol)
        if pid >= 0:
            self._populate_mapper(spec, pol.joint_contract.observation, pol.joint_contract.action)
            spec.primary_policy_id = pid
        return pid

    def _compile_single_state(self, state: Any) -> int:
        assert self._engine is not None
        spec = bxi_rt_native.StateSpec()
        spec.state_id = int(state.state_id)
        hz = float(state.inference_hz) if state.inference_hz is not None else (1.0 / self._runtime.config.period_sec)
        spec.desired_period_ns = int(round(1e9 / hz))
        spec.primary_policy_id = -1
        spec.secondary_policy_id = -1
        spec.playing = bool(getattr(state, "playing", True))
        spec.kind = bxi_rt_native.STATE_PYTHON_FALLBACK

        prof_name = getattr(state, "speed_profile_name", None)
        profiles = getattr(self._framework, "speed_profiles", {})
        if prof_name and isinstance(profiles.get(prof_name), dict):
            p = profiles[prof_name]
            c = lambda k, d: max(-1e9, min(1e9, float(p.get(k, d))))
            spec.speed_profile = bxi_rt_native.SpeedProfile(
                True, c("vx_scale", 1.0), c("vx_min", -1e9), c("vx_max", 1e9),
                c("vy_scale", 1.0), c("vy_min", -1e9), c("vy_max", 1e9),
                c("yaw_scale", 1.0), c("yaw_min", -1e9), c("yaw_max", 1e9),
            )

        cls, cls_name = type(state), type(state).__name__
        from bxi_example_py_elf3.framework.mod_api.states import MotionReplayState

        if state.name.partition("/")[0] in self._builtin_ids:
            if cls_name == "ZeroTorqueState":
                spec.kind = bxi_rt_native.STATE_ZERO_TORQUE
            elif cls_name == "ImuProtectionState":
                spec.kind = bxi_rt_native.STATE_IMU_PROTECTION
                spec.protection_kp = float(getattr(state, "_kp_value", 20.0))
                spec.protection_kd = float(getattr(state, "_kd_value", 2.0))
            elif cls_name == "InitialPosState":
                from bxi_example_py_elf3.policies.joints import ELF3_POLICY_JOINTS

                self._populate_mapper(spec, None, ELF3_POLICY_JOINTS)
                spec.set_fixed_pose(state._TARGET_POSITION, state._KP, state._KD)
                spec.kind = bxi_rt_native.STATE_FIXED_POSE
            elif cls_name == "PdBrakeState" and state._policy.status == "ready":
                dtgt = state._policy.get().default_target
                self._populate_mapper(spec, None, dtgt.layout)
                spec.set_fixed_pose(dtgt.position, dtgt.kp, dtgt.kd)
                spec.kind = bxi_rt_native.STATE_FIXED_POSE
            elif cls_name == "NormalState" and state._policy.status == "ready":
                walk_pol = getattr(state, "_walk", None) or state._policy.get()
                stand_pol = getattr(state, "_stand", None)
                pid_s = self._attach_policy(stand_pol) if stand_pol else -1
                if (stand_pol is None or pid_s >= 0) and self._bind_policy(spec, walk_pol) >= 0:
                    spec.secondary_policy_id = pid_s
                    spec.check_orientation_safety = True
                    spec.kind = bxi_rt_native.STATE_NORMAL_WALK_STAND
            elif cls_name in {"NormalRunState", "AmpRunState"} and state._policy.status == "ready":
                if self._bind_policy(spec, state._policy.get()) >= 0:
                    spec.check_orientation_safety = True
                    if cls_name == "AmpRunState":
                        spec.use_xy_ema, spec.xy_ema_prev_weight = True, 0.98
                    spec.kind = bxi_rt_native.STATE_SINGLE_POLICY
            elif cls_name == "DanceState" and state._policy.status == "ready":
                if self._bind_policy(spec, state._policy.get()) >= 0:
                    spec.check_orientation_safety = True
                    spec.has_replay_finish = spec.check_finish_before_step = True
                    spec.end_frame_trim = 0
                    spec.kind = bxi_rt_native.STATE_SINGLE_POLICY
            elif isinstance(state, MotionReplayState) and cls.on_update is MotionReplayState.on_update and state._policy_handle.status == "ready":
                if self._bind_policy(spec, state._policy_handle.get()) >= 0:
                    spec.has_replay_finish, spec.check_finish_before_step = True, False
                    spec.end_frame_trim = int(state.end_frame_trim)
                    spec.kind = bxi_rt_native.STATE_SINGLE_POLICY
            elif cls_name == "RecoverState" and getattr(state, "motion_selected", False):
                pol = getattr(state, "_active_policy", None)
                if pol is not None and self._bind_policy(spec, pol) >= 0:
                    spec.has_replay_finish = spec.check_finish_before_step = True
                    spec.end_frame_trim = int(state.end_frame_trim)
                    spec.kind = bxi_rt_native.STATE_SINGLE_POLICY
            elif cls_name == "ApplauseState" and state._policy.status == "ready" and state._clip.status == "ready":
                pol, clip = state._policy.get(), state._clip.get()
                if self._bind_policy(spec, pol) >= 0:
                    c_pos = np.asarray(clip.positions, dtype=np.float32)
                    if c_pos.ndim != 2 or c_pos.shape[1] != len(state.arm_joints):
                        raise ValueError("applause clip does not match arm joint layout")
                    spec.check_orientation_safety = spec.has_replay_finish = True
                    spec.set_applause_clip(float(clip.fps), [pol.output.joints.layout.index(n) for n in state.arm_joints], c_pos)
                    spec.kind = bxi_rt_native.STATE_APPLAUSE_OVERLAY
            elif cls_name == "HelloState" and state._policy.status == "ready":
                pol = state._policy.get()
                if self._bind_policy(spec, pol) >= 0:
                    rl, pl = self._framework.robot_layout, pol.output.joints.layout
                    wave = ("r_shoulder_y_joint", "r_shoulder_z_joint", "r_elbow_y_joint")
                    spec.hello_wave_robot_indices = [rl.index(n) if n in rl.names else -1 for n in wave]
                    spec.hello_wave_kp = [float(pol.output.joints.kp[pl.index(n)]) for n in wave]
                    spec.hello_wave_kd = [float(pol.output.joints.kd[pl.index(n)]) for n in wave]
                    spec.hello_head_robot_indices = [rl.index(n) if n in rl.names else -1 for n in ("head_y_joint", "head_z_joint")]
                    spec.hello_head_kp, spec.hello_head_kd = float(state.HEAD_KP), float(state.HEAD_KD)
                    spec.check_orientation_safety = True
                    spec.kind = bxi_rt_native.STATE_HELLO_OVERLAY

        slot = int(self._engine.register_state(spec))
        if slot < 0:
            raise RuntimeError(f"failed to register state {state.name}")
        (self._native_states.add if spec.kind != bxi_rt_native.STATE_PYTHON_FALLBACK else self._native_states.discard)(state.name)
        sm = self._framework.state_machine
        next_after = min(
            (r.after for i, r in enumerate(sm._rules.get(state.name, ())) if r.after is not None and (state.name, i) not in sm._fired_after_rules),
            default=-1.0,
        )
        self._engine.set_state_after_rule(slot, float(next_after))
        return slot

    def _compile_transition_steps(self, plan: Any) -> list[bxi_rt_native.TransitionStepSpec]:
        tname = getattr(plan, "type_name", "")
        if tname == "sequence":
            steps: list[bxi_rt_native.TransitionStepSpec] = []
            for sub in getattr(plan, "_plans", ()):
                compiled = self._compile_transition_steps(sub)
                if not compiled:
                    return []
                steps.extend(compiled)
            return steps
        dur = float(getattr(plan, "duration", 0.0))
        if tname in ("instant", "hold"):
            return [bxi_rt_native.TransitionStepSpec(
                type=bxi_rt_native.TRANSITION_INSTANT if tname == "instant" else bxi_rt_native.TRANSITION_HOLD,
                duration_sec=dur,
            )]
        if tname == "entry_gain_ramp":
            return [bxi_rt_native.TransitionStepSpec(
                type=bxi_rt_native.TRANSITION_ENTRY_GAIN_RAMP, duration_sec=dur,
                kp_from=_GAIN_START_MAP.get(getattr(plan, "_kp_from", "current"), bxi_rt_native.GAIN_START_CURRENT),
                kd_from=_GAIN_START_MAP.get(getattr(plan, "_kd_from", "target"), bxi_rt_native.GAIN_START_TARGET),
            )]
        if tname == "running_blend":
            return [bxi_rt_native.TransitionStepSpec(
                type=bxi_rt_native.TRANSITION_RUNNING_BLEND, duration_sec=dur,
                curve=_CURVE_MAP.get(getattr(plan, "_curve", "smoothstep"), bxi_rt_native.CURVE_SMOOTHSTEP),
                sample_from=bool(getattr(plan, "_sample_from", True)),
                sample_to=bool(getattr(plan, "_sample_to", True)),
                advance_from=bool(getattr(plan, "_advance_from", True)),
                advance_to=bool(getattr(plan, "_advance_to", False)),
            )]
        return []

    def _commit_current_plan(self) -> bool:
        if self._engine is None or not self._robot_configured:
            return False
        sm = self._framework.state_machine
        active = sm._active
        if active is not None and active is self._native_transition:
            self._engine.set_state_playing(self._source_slot, bool(getattr(sm.current, "playing", True)))
            return True

        slot = self._compile_single_state(sm.current)
        self._source_slot = slot
        native = sm.current_state_name in self._native_states
        steps: list[bxi_rt_native.TransitionStepSpec] = []
        target = -1
        if active is not None:
            target = self._compile_single_state(active.to_state)
            if native and active.to_state.name in self._native_states and not active.session.elapsed:
                steps = self._compile_transition_steps(active.transition.plan)
            native = bool(steps)
        self._native_transition = active if native else None
        needs_sync = sm._pending is not None or sm._preparing is not None
        self._uses_python_cycle = (not native) or needs_sync
        self._plan_gen += 1
        self._engine.commit_plan(self._plan_gen, True, slot if native else -1, bool(steps), slot, target, steps)
        if native and needs_sync:
            self._engine.request_sync()
        return native


__all__ = [
    "NativeControlCoordinator",
    "NativeModelInfo",
    "create_amp_kernel",
    "create_motion_kernel",
    "create_normal_kernel",
    "locate_onnxruntime_shared_library",
    "resolve_native_model",
]
