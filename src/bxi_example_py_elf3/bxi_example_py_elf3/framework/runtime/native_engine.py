"""ctypes bindings and control-plane coordinator for the C++ 50 Hz RT engine."""

from __future__ import annotations

import ctypes
from concurrent.futures import Future, TimeoutError as FutureTimeout
import importlib.util
import os
from pathlib import Path
import threading
import time
from collections.abc import Sequence
from typing import Any, Callable

import numpy as np
from numpy.typing import NDArray

from bxi_example_py_elf3.elf3.fast_io import (
    fast_io_enabled_by_env,
    locate_fast_io_library,
)


def native_control_enabled_by_env() -> bool:
    raw = os.environ.get("BXI_NATIVE_CONTROL", "1").strip().lower()
    return raw not in {"0", "false", "no", "off"}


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
    patterns = (
        "libonnxruntime.so*",
        "onnxruntime.dll",
        "libonnxruntime*.dylib",
    )
    for pattern in patterns:
        for candidate in sorted(capi_dir.glob(pattern)):
            if candidate.is_file() and "providers" not in candidate.name:
                return str(candidate)
    return ""


# ------------------------ C ABI ctypes structures ----------------------------


class CMotionSnapshot(ctypes.Structure):
    _fields_ = [
        ("vel_des", ctypes.c_float * 3),
        ("slots", ctypes.c_int32 * 21),
        ("mono_ns", ctypes.c_int64),
    ]


class CTimingSnapshot(ctypes.Structure):
    _fields_ = [
        ("period_ms", ctypes.c_double),
        ("compute_budget_ms", ctypes.c_double),
        ("window_cycles", ctypes.c_uint64),
        ("window_budget_overruns", ctypes.c_uint64),
        ("window_deadline_misses", ctypes.c_uint64),
        ("window_skipped_periods", ctypes.c_uint64),
        ("total_cycles", ctypes.c_uint64),
        ("total_budget_overruns", ctypes.c_uint64),
        ("total_deadline_misses", ctypes.c_uint64),
        ("total_skipped_periods", ctypes.c_uint64),
        ("last_state_id", ctypes.c_int32),
        ("has_last_miss", ctypes.c_int32),
        ("last_miss_state_id", ctypes.c_int32),
        ("reserved0", ctypes.c_int32),
        ("last_miss_period_ms", ctypes.c_double),
        ("last_miss_wake_late_ms", ctypes.c_double),
        ("last_miss_cycle_ms", ctypes.c_double),
        ("last_miss_finish_late_ms", ctypes.c_double),
        ("last_miss_count", ctypes.c_uint64),
        ("wake_p50_ms", ctypes.c_double),
        ("wake_p95_ms", ctypes.c_double),
        ("wake_p99_ms", ctypes.c_double),
        ("wake_max_ms", ctypes.c_double),
        ("cycle_p50_ms", ctypes.c_double),
        ("cycle_p95_ms", ctypes.c_double),
        ("cycle_p99_ms", ctypes.c_double),
        ("cycle_max_ms", ctypes.c_double),
        ("interval_p50_ms", ctypes.c_double),
        ("interval_p95_ms", ctypes.c_double),
        ("interval_p99_ms", ctypes.c_double),
        ("interval_max_ms", ctypes.c_double),
        ("finish_p50_ms", ctypes.c_double),
        ("finish_p95_ms", ctypes.c_double),
        ("finish_p99_ms", ctypes.c_double),
        ("finish_max_ms", ctypes.c_double),
    ]


class CDeadlineMissEvent(ctypes.Structure):
    _fields_ = [
        ("state_id", ctypes.c_int32),
        ("reserved0", ctypes.c_int32),
        ("period_ms", ctypes.c_double),
        ("wake_late_ms", ctypes.c_double),
        ("cycle_ms", ctypes.c_double),
        ("finish_late_ms", ctypes.c_double),
        ("count", ctypes.c_uint64),
    ]


class CMotionConfig(ctypes.Structure):
    _fields_ = [
        ("is_history_mode", ctypes.c_int32),
        ("include_gravity", ctypes.c_int32),
        ("reference_residual", ctypes.c_int32),
        ("fixed_pos", ctypes.c_int32),
        ("start_frame", ctypes.c_int32),
        ("num_frames", ctypes.c_int32),
        ("dof", ctypes.c_int32),
        ("num_window_offsets", ctypes.c_int32),
        ("window_offsets", ctypes.POINTER(ctypes.c_int32)),
        ("num_features", ctypes.c_int32),
        ("feature_kinds", ctypes.POINTER(ctypes.c_uint8)),
        ("feature_history_lengths", ctypes.POINTER(ctypes.c_int32)),
    ]


class CStateSpec(ctypes.Structure):
    _fields_ = [
        ("state_id", ctypes.c_int32),
        ("kind", ctypes.c_int32),
        ("desired_period_ns", ctypes.c_int64),
        ("primary_policy_id", ctypes.c_int32),
        ("secondary_policy_id", ctypes.c_int32),
        ("robot_dof", ctypes.c_int32),
        ("policy_dof", ctypes.c_int32),
        ("gather_indices", ctypes.POINTER(ctypes.c_int32)),
        ("scatter_source_dof", ctypes.c_int32),
        ("num_selected", ctypes.c_int32),
        ("selected_source_indices", ctypes.POINTER(ctypes.c_int32)),
        ("selected_robot_indices", ctypes.POINTER(ctypes.c_int32)),
        ("num_missing", ctypes.c_int32),
        ("missing_robot_indices", ctypes.POINTER(ctypes.c_int32)),
        ("missing_pos", ctypes.POINTER(ctypes.c_float)),
        ("missing_kp", ctypes.POINTER(ctypes.c_float)),
        ("missing_kd", ctypes.POINTER(ctypes.c_float)),
        ("has_speed_profile", ctypes.c_int32),
        ("speed_profile", ctypes.c_float * 9),
        ("use_xy_ema", ctypes.c_int32),
        ("xy_ema_prev_weight", ctypes.c_float),
        ("check_orientation_safety", ctypes.c_int32),
        ("has_replay_finish", ctypes.c_int32),
        ("check_finish_before_step", ctypes.c_int32),
        ("end_frame_trim", ctypes.c_int32),
        ("playing", ctypes.c_int32),
        ("fixed_pos", ctypes.POINTER(ctypes.c_float)),
        ("fixed_kp", ctypes.POINTER(ctypes.c_float)),
        ("fixed_kd", ctypes.POINTER(ctypes.c_float)),
        ("protection_kp", ctypes.c_float),
        ("protection_kd", ctypes.c_float),
        ("clip_frames", ctypes.c_int32),
        ("clip_dof", ctypes.c_int32),
        ("clip_fps", ctypes.c_float),
        ("clip_policy_indices", ctypes.POINTER(ctypes.c_int32)),
        ("clip_positions", ctypes.POINTER(ctypes.c_float)),
        ("hello_wave_robot_indices", ctypes.c_int32 * 3),
        ("hello_wave_kp", ctypes.c_float * 3),
        ("hello_wave_kd", ctypes.c_float * 3),
        ("hello_head_robot_indices", ctypes.c_int32 * 2),
        ("hello_head_kp", ctypes.c_float),
        ("hello_head_kd", ctypes.c_float),
    ]


class CTransitionStepSpec(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_int32),
        ("curve", ctypes.c_int32),
        ("kp_from", ctypes.c_int32),
        ("kd_from", ctypes.c_int32),
        ("duration_sec", ctypes.c_double),
        ("sample_from", ctypes.c_int32),
        ("sample_to", ctypes.c_int32),
        ("advance_from", ctypes.c_int32),
        ("advance_to", ctypes.c_int32),
    ]


class CEngineTelemetry(ctypes.Structure):
    _fields_ = [
        ("loop_count", ctypes.c_uint64),
        ("native_zero_gil_cycles", ctypes.c_uint64),
        ("python_fallback_cycles", ctypes.c_uint64),
        ("active_state_id", ctypes.c_int32),
        ("in_transition", ctypes.c_int32),
        ("imu_protection_latched", ctypes.c_int32),
        ("reserved0", ctypes.c_int32),
        ("state_elapsed_sec", ctypes.c_double),
        ("current_cmd_vel", ctypes.c_float * 3),
        ("transition_elapsed_sec", ctypes.c_float),
    ]


CSyncCallbackType = ctypes.CFUNCTYPE(
    ctypes.c_int32,
    ctypes.c_int32,
    ctypes.c_double,
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_float),
    ctypes.c_int32,
    ctypes.POINTER(ctypes.c_int32),
    ctypes.POINTER(ctypes.c_int64),
)

CMessageCallbackType = ctypes.CFUNCTYPE(None, ctypes.c_char_p)

BXI_RT_BACKEND_ONNX = 1
BXI_RT_BACKEND_RKNN = 2

# NativeStateKind constants
NATIVE_STATE_PYTHON_FALLBACK = 0
NATIVE_STATE_ZERO_TORQUE = 1
NATIVE_STATE_IMU_PROTECTION = 2
NATIVE_STATE_FIXED_POSE = 3
NATIVE_STATE_SINGLE_POLICY = 4
NATIVE_STATE_NORMAL_WALK_STAND = 5
NATIVE_STATE_APPLAUSE_OVERLAY = 6
NATIVE_STATE_HELLO_OVERLAY = 7

# RtControlSyncReason constants
RT_SYNC_NONE = 0
RT_SYNC_STARTUP = 1
RT_SYNC_PYTHON_FALLBACK = 2
RT_SYNC_REMOTE_EDGE = 3
RT_SYNC_REPLAY_FINISHED = 4
RT_SYNC_ORIENTATION_UNSAFE = 5
RT_SYNC_IMU_TIMEOUT = 6
RT_SYNC_TRANSITION_FINISHED = 7
RT_SYNC_AFTER_RULE_DUE = 8
RT_SYNC_CONTROL_REQUEST = 9

_MOTION_SLOT_NAMES = (
    "mode",
    "btn_1", "btn_2", "btn_3", "btn_4", "btn_5",
    "btn_6", "btn_7", "btn_8", "btn_9", "btn_10",
    "axis_1", "axis_2", "axis_3", "axis_4", "axis_5",
    "axis_6", "axis_7", "axis_8", "axis_9", "axis_10",
)

_FEATURE_NAME_TO_KIND: dict[str, int] = {
    "command": 0,
    "motion_anchor_ori_b": 1,
    "projected_gravity": 2,
    "base_ang_vel": 3,
    "base_lin_vel": 4,
    "joint_pos": 5,
    "joint_vel": 6,
    "actions": 7,
}

_LIB_LOCK = threading.Lock()
_CACHED_RT_LIB: ctypes.CDLL | None = None
_LIB_PROBED = False


def load_rt_library() -> ctypes.CDLL | None:
    global _CACHED_RT_LIB, _LIB_PROBED
    # ctypes releases the GIL during loading. Do not expose a partial probe
    # to another model being loaded on the resource worker.
    with _LIB_LOCK:
        if _LIB_PROBED:
            return _CACHED_RT_LIB
        _LIB_PROBED = True
        if not fast_io_enabled_by_env():
            return None
        path = locate_fast_io_library()
        if path is None:
            return None
        try:
            lib = ctypes.CDLL(str(path))
            if not hasattr(lib, "bxi_rt_engine_request_sync"):
                return None
            _bind_rt_signatures(lib)
            _CACHED_RT_LIB = lib
        except OSError:
            _CACHED_RT_LIB = None
        return _CACHED_RT_LIB


def _bind_rt_signatures(lib: ctypes.CDLL) -> None:
    c_vp = ctypes.c_void_p
    c_cp = ctypes.c_char_p
    c_i32 = ctypes.c_int32
    c_i64 = ctypes.c_int64
    c_u64 = ctypes.c_uint64
    c_f32 = ctypes.c_float
    c_f64 = ctypes.c_double
    c_sz = ctypes.c_size_t
    c_fp = ctypes.POINTER(ctypes.c_float)
    c_dp = ctypes.POINTER(ctypes.c_double)
    c_i32p = ctypes.POINTER(ctypes.c_int32)

    if hasattr(lib, "bxi_fast_io_enable_remote_and_override"):
        lib.bxi_fast_io_enable_remote_and_override.argtypes = [
            c_vp, c_cp, c_cp, c_f64, c_f64
        ]
        lib.bxi_fast_io_enable_remote_and_override.restype = c_i32
        lib.bxi_fast_io_snapshot_motion.argtypes = [c_vp, ctypes.POINTER(CMotionSnapshot)]
        lib.bxi_fast_io_snapshot_motion.restype = c_i32
        lib.bxi_fast_io_pop_motion_edge.argtypes = [c_vp, ctypes.POINTER(CMotionSnapshot)]
        lib.bxi_fast_io_pop_motion_edge.restype = c_i32

    lib.bxi_rt_monotonic_now_ns.argtypes = []
    lib.bxi_rt_monotonic_now_ns.restype = c_i64

    lib.bxi_rt_scheduler_create.argtypes = [c_i64, c_i64, c_i64]
    lib.bxi_rt_scheduler_create.restype = c_vp
    lib.bxi_rt_scheduler_destroy.argtypes = [c_vp]
    lib.bxi_rt_scheduler_destroy.restype = None
    lib.bxi_rt_scheduler_request_stop.argtypes = [c_vp]
    lib.bxi_rt_scheduler_request_stop.restype = None
    lib.bxi_rt_scheduler_wait_until_ns.argtypes = [c_vp, c_i64]
    lib.bxi_rt_scheduler_wait_until_ns.restype = c_i32
    lib.bxi_rt_scheduler_record_cycle.argtypes = [
        c_vp, c_i32, c_i64, c_i64, c_i64, c_i64, c_i64, c_i64
    ]
    lib.bxi_rt_scheduler_record_cycle.restype = None
    lib.bxi_rt_scheduler_reset_window.argtypes = [c_vp]
    lib.bxi_rt_scheduler_reset_window.restype = None
    lib.bxi_rt_scheduler_get_timing.argtypes = [
        c_vp, ctypes.POINTER(CTimingSnapshot), c_i32
    ]
    lib.bxi_rt_scheduler_get_timing.restype = None
    lib.bxi_rt_scheduler_get_status.argtypes = [
        c_vp, ctypes.POINTER(CTimingSnapshot)
    ]
    lib.bxi_rt_scheduler_get_status.restype = None

    lib.bxi_rt_policy_create_normal.argtypes = [
        c_i32, c_cp, c_cp, c_i32, c_i32, c_i32,
        c_fp, c_fp, c_fp, c_fp, c_cp, c_sz,
    ]
    lib.bxi_rt_policy_create_normal.restype = c_vp

    lib.bxi_rt_policy_create_amp.argtypes = [
        c_i32, c_cp, c_cp, c_i32, c_i32, c_i32,
        c_fp, c_fp, c_fp, c_fp, c_i32p, c_i32, c_cp, c_sz,
    ]
    lib.bxi_rt_policy_create_amp.restype = c_vp

    lib.bxi_rt_policy_create_motion.argtypes = [
        c_i32, c_cp, c_cp, c_i32, c_i32, ctypes.POINTER(CMotionConfig),
        c_fp, c_fp, c_fp, c_fp, c_fp, c_fp, c_fp, c_cp, c_sz,
    ]
    lib.bxi_rt_policy_create_motion.restype = c_vp

    lib.bxi_rt_policy_destroy.argtypes = [c_vp]
    lib.bxi_rt_policy_destroy.restype = None
    lib.bxi_rt_policy_reset.argtypes = [c_vp, c_fp, c_fp, c_dp, c_dp, c_fp]
    lib.bxi_rt_policy_reset.restype = None
    lib.bxi_rt_policy_configure_range.argtypes = [c_vp, c_i32, c_i32]
    lib.bxi_rt_policy_configure_range.restype = None
    lib.bxi_rt_policy_finished.argtypes = [c_vp, c_i32]
    lib.bxi_rt_policy_finished.restype = c_i32
    lib.bxi_rt_policy_step.argtypes = [
        c_vp, c_fp, c_fp, c_dp, c_dp, c_fp, c_fp,
        c_f64, c_i32, c_i32, c_fp, c_fp, c_cp, c_sz,
    ]
    lib.bxi_rt_policy_step.restype = c_i32

    lib.bxi_rt_engine_create.argtypes = [
        c_vp, c_i64, c_i64, c_i64, c_i32p, c_i32, c_i32,
        CSyncCallbackType, CMessageCallbackType, CMessageCallbackType,
    ]
    lib.bxi_rt_engine_create.restype = c_vp
    lib.bxi_rt_engine_destroy.argtypes = [c_vp]
    lib.bxi_rt_engine_destroy.restype = None
    lib.bxi_rt_engine_configure_robot.argtypes = [
        c_vp, c_i32, c_i32, c_f64, c_f32, c_f32, c_i32, c_i32, c_i32
    ]
    lib.bxi_rt_engine_configure_robot.restype = c_i32
    lib.bxi_rt_engine_attach_policy.argtypes = [c_vp, c_vp]
    lib.bxi_rt_engine_attach_policy.restype = c_i32
    lib.bxi_rt_engine_register_state.argtypes = [c_vp, ctypes.POINTER(CStateSpec)]
    lib.bxi_rt_engine_register_state.restype = c_i32
    lib.bxi_rt_engine_set_state_playing.argtypes = [c_vp, c_i32, c_i32]
    lib.bxi_rt_engine_set_state_playing.restype = None
    lib.bxi_rt_engine_set_state_after_rule.argtypes = [c_vp, c_i32, c_f64]
    lib.bxi_rt_engine_set_state_after_rule.restype = None
    lib.bxi_rt_engine_update_nav_cmd.argtypes = [c_vp, c_i32, c_f32, c_f32, c_f32]
    lib.bxi_rt_engine_update_nav_cmd.restype = None
    lib.bxi_rt_engine_commit_plan.argtypes = [
        c_vp, c_u64, c_i32, c_i32, c_i32, c_i32, c_i32,
        ctypes.POINTER(CTransitionStepSpec), c_i32,
    ]
    lib.bxi_rt_engine_commit_plan.restype = None
    lib.bxi_rt_engine_sync_last_frame.argtypes = [
        c_vp, c_fp, c_fp, c_fp, c_fp, c_fp, c_i32
    ]
    lib.bxi_rt_engine_sync_last_frame.restype = None
    lib.bxi_rt_engine_read_last_frame.argtypes = [
        c_vp, c_fp, c_fp, c_fp, c_fp, c_fp, c_i32
    ]
    lib.bxi_rt_engine_read_last_frame.restype = c_f64
    lib.bxi_rt_engine_request_sync.argtypes = [c_vp]
    lib.bxi_rt_engine_request_sync.restype = None
    lib.bxi_rt_engine_clear_imu_protection.argtypes = [c_vp]
    lib.bxi_rt_engine_clear_imu_protection.restype = None
    lib.bxi_rt_engine_start.argtypes = [c_vp]
    lib.bxi_rt_engine_start.restype = c_i32
    lib.bxi_rt_engine_request_stop.argtypes = [c_vp]
    lib.bxi_rt_engine_request_stop.restype = None
    lib.bxi_rt_engine_stop.argtypes = [c_vp, c_f64]
    lib.bxi_rt_engine_stop.restype = c_i32
    lib.bxi_rt_engine_maintenance_wait_ns.argtypes = [c_vp, c_i64]
    lib.bxi_rt_engine_maintenance_wait_ns.restype = c_i64
    lib.bxi_rt_engine_get_timing.argtypes = [
        c_vp, ctypes.POINTER(CTimingSnapshot), c_i32
    ]
    lib.bxi_rt_engine_get_timing.restype = None
    lib.bxi_rt_engine_get_status.argtypes = [c_vp, ctypes.POINTER(CTimingSnapshot)]
    lib.bxi_rt_engine_get_status.restype = None
    lib.bxi_rt_engine_pop_miss.argtypes = [c_vp, ctypes.POINTER(CDeadlineMissEvent)]
    lib.bxi_rt_engine_pop_miss.restype = c_i32
    lib.bxi_rt_engine_get_telemetry.argtypes = [
        c_vp, ctypes.POINTER(CEngineTelemetry)
    ]
    lib.bxi_rt_engine_get_telemetry.restype = None


def _as_c_f32(arr: Any) -> NDArray[np.float32]:
    a = np.asarray(arr, dtype=np.float32)
    return a if a.flags.c_contiguous else np.ascontiguousarray(a, dtype=np.float32)


def _as_c_f64(arr: Any) -> NDArray[np.float64]:
    a = np.asarray(arr, dtype=np.float64)
    return a if a.flags.c_contiguous else np.ascontiguousarray(a, dtype=np.float64)


def _as_c_i32(arr: Any) -> NDArray[np.int32]:
    a = np.asarray(arr, dtype=np.int32)
    return a if a.flags.c_contiguous else np.ascontiguousarray(a, dtype=np.int32)


def format_c_timing_dict(
    c: CTimingSnapshot,
    state_name_lookup: Callable[[int], str],
    fatal_error: str | None = None,
    *,
    status_only: bool = False,
) -> dict[str, object]:
    state_name = state_name_lookup(int(c.last_state_id))
    last_miss = None
    if c.has_last_miss:
        last_miss = {
            "state": state_name_lookup(int(c.last_miss_state_id)),
            "period_ms": float(c.last_miss_period_ms),
            "wake_late_ms": float(c.last_miss_wake_late_ms),
            "cycle_ms": float(c.last_miss_cycle_ms),
            "finish_late_ms": float(c.last_miss_finish_late_ms),
            "count": int(c.last_miss_count),
        }
    if status_only:
        return {
            "period_ms": float(c.period_ms),
            "compute_budget_ms": float(c.compute_budget_ms),
            "total_cycles": int(c.total_cycles),
            "total_budget_overruns": int(c.total_budget_overruns),
            "total_deadline_misses": int(c.total_deadline_misses),
            "total_skipped_periods": int(c.total_skipped_periods),
            "state": state_name,
            "last_miss": last_miss,
            "fatal_error": fatal_error,
        }
    return {
        "period_ms": float(c.period_ms),
        "compute_budget_ms": float(c.compute_budget_ms),
        "cycles": int(c.window_cycles),
        "budget_overruns": int(c.window_budget_overruns),
        "deadline_misses": int(c.window_deadline_misses),
        "skipped_periods": int(c.window_skipped_periods),
        "total_cycles": int(c.total_cycles),
        "total_budget_overruns": int(c.total_budget_overruns),
        "total_deadline_misses": int(c.total_deadline_misses),
        "total_skipped_periods": int(c.total_skipped_periods),
        "state": state_name,
        "wake_late_ms": {
            "p50": float(c.wake_p50_ms),
            "p95": float(c.wake_p95_ms),
            "p99": float(c.wake_p99_ms),
            "max": float(c.wake_max_ms),
        },
        "cycle_ms": {
            "p50": float(c.cycle_p50_ms),
            "p95": float(c.cycle_p95_ms),
            "p99": float(c.cycle_p99_ms),
            "max": float(c.cycle_max_ms),
        },
        "frame_interval_ms": {
            "p50": float(c.interval_p50_ms),
            "p95": float(c.interval_p95_ms),
            "p99": float(c.interval_p99_ms),
            "max": float(c.interval_max_ms),
        },
        "finish_late_ms": {
            "p50": float(c.finish_p50_ms),
            "p95": float(c.finish_p95_ms),
            "p99": float(c.finish_p99_ms),
            "max": float(c.finish_max_ms),
        },
        "last_miss": last_miss,
        "fatal_error": fatal_error,
    }


# --------------------- Native Policy Wrapper (ONNX / RKNN) -------------------


class NativePolicyHandle:
    """Thin ctypes wrapper around a shared C++ RtPolicyKernel."""

    def __init__(self, lib: ctypes.CDLL, handle: int, backend_label: str) -> None:
        self._lib = lib
        self._handle: int | None = handle
        self.backend_label = backend_label
        self._err_buf = ctypes.create_string_buffer(512)

    @property
    def raw_handle(self) -> int | None:
        return self._handle

    def close(self) -> None:
        h = self._handle
        if h is not None:
            self._handle = None
            self._lib.bxi_rt_policy_destroy(h)

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass

    @staticmethod
    def _resolve_native_backend(backend_obj: Any, spec: Any) -> tuple[int, str, str, int] | None:
        """Select RKNN C API or ONNX Runtime C API only for real production backends."""
        # Preserve Python mock/proxy/instrumented backends (unit tests, calibration capture, elf3_perf).
        if "run" in getattr(backend_obj, "__dict__", {}):
            return None
        from bxi_example_py_elf3.framework.inference.backends.composite import CompositeBackend
        from bxi_example_py_elf3.framework.inference.backends.onnxruntime import OnnxBackend
        from bxi_example_py_elf3.framework.inference.backends.rknn import RknnBackend
        from bxi_example_py_elf3.framework.inference.model import OnnxArtifact, RknnArtifact
        from bxi_example_py_elf3.framework.inference.runtime import rknn_enabled_by_env

        bcls = type(backend_obj)
        if rknn_enabled_by_env() and bcls in (RknnBackend, CompositeBackend):
            if bcls is CompositeBackend and type(backend_obj._primary) is not RknnBackend:
                return None
            for art in getattr(spec, "artifacts", ()):
                if isinstance(art, RknnArtifact) and art.resolved_path.is_file():
                    cmask = int(art.core_mask) if isinstance(art.core_mask, int) else 0
                    return (
                        BXI_RT_BACKEND_RKNN,
                        str(art.resolved_path),
                        os.environ.get("BXI_RKNN_LIB", ""),
                        cmask,
                    )
        if bcls is OnnxBackend:
            for art in getattr(spec, "artifacts", ()):
                if isinstance(art, OnnxArtifact) and art.resolved_path.is_file():
                    return (
                        BXI_RT_BACKEND_ONNX,
                        str(art.resolved_path),
                        locate_onnxruntime_shared_library(),
                        0,
                    )
        return None

    @classmethod
    def try_create_normal(
        cls,
        backend_obj: Any,
        spec: Any,
        default_pos: NDArray[np.float32],
        kp: NDArray[np.float32],
        kd: NDArray[np.float32],
        action_scale: NDArray[np.float32],
    ) -> "NativePolicyHandle | None":
        if not native_control_enabled_by_env():
            return None
        lib = load_rt_library()
        if lib is None:
            return None
        resolved = cls._resolve_native_backend(backend_obj, spec)
        if resolved is None:
            return None
        btype, model_path, lib_path, core_mask = resolved
        from bxi_example_py_elf3.framework.inference.backends.onnxruntime import (
            onnx_intra_op_threads,
        )

        c_def = _as_c_f32(default_pos)
        c_kp = _as_c_f32(kp)
        c_kd = _as_c_f32(kd)
        c_sc = _as_c_f32(action_scale)
        err = ctypes.create_string_buffer(512)
        c_fp = ctypes.POINTER(ctypes.c_float)

        h = lib.bxi_rt_policy_create_normal(
            btype,
            model_path.encode("utf-8"),
            lib_path.encode("utf-8"),
            onnx_intra_op_threads(),
            core_mask,
            int(c_def.shape[0]),
            c_def.ctypes.data_as(c_fp),
            c_kp.ctypes.data_as(c_fp),
            c_kd.ctypes.data_as(c_fp),
            c_sc.ctypes.data_as(c_fp),
            err,
            len(err),
        )
        if not h:
            return None
        return cls(lib, int(h), "rknn_c" if btype == BXI_RT_BACKEND_RKNN else "onnx_c")

    @classmethod
    def try_create_amp(
        cls,
        backend_obj: Any,
        spec: Any,
        default_pos: NDArray[np.float32],
        kp: NDArray[np.float32],
        kd: NDArray[np.float32],
        action_scale: NDArray[np.float32],
        subset_indices: NDArray[np.intp],
    ) -> "NativePolicyHandle | None":
        if not native_control_enabled_by_env():
            return None
        lib = load_rt_library()
        if lib is None:
            return None
        resolved = cls._resolve_native_backend(backend_obj, spec)
        if resolved is None:
            return None
        btype, model_path, lib_path, core_mask = resolved
        from bxi_example_py_elf3.framework.inference.backends.onnxruntime import (
            onnx_intra_op_threads,
        )

        c_def = _as_c_f32(default_pos)
        c_kp = _as_c_f32(kp)
        c_kd = _as_c_f32(kd)
        c_sc = _as_c_f32(action_scale)
        c_sub = _as_c_i32(subset_indices)
        err = ctypes.create_string_buffer(512)
        c_fp = ctypes.POINTER(ctypes.c_float)

        h = lib.bxi_rt_policy_create_amp(
            btype,
            model_path.encode("utf-8"),
            lib_path.encode("utf-8"),
            onnx_intra_op_threads(),
            core_mask,
            int(c_def.shape[0]),
            c_def.ctypes.data_as(c_fp),
            c_kp.ctypes.data_as(c_fp),
            c_kd.ctypes.data_as(c_fp),
            c_sc.ctypes.data_as(c_fp),
            c_sub.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
            int(c_sub.shape[0]),
            err,
            len(err),
        )
        if not h:
            return None
        return cls(lib, int(h), "rknn_c" if btype == BXI_RT_BACKEND_RKNN else "onnx_c")

    @classmethod
    def try_create_motion(
        cls,
        backend_obj: Any,
        spec: Any,
        *,
        is_history_mode: bool,
        include_gravity: bool,
        reference_residual: bool,
        fixed_pos: bool,
        start_frame: int,
        default_pos: NDArray[np.float32],
        kp: NDArray[np.float32],
        kd: NDArray[np.float32],
        action_scale: NDArray[np.float32],
        motion_quat_wxyz: NDArray[np.generic],
        motion_joint_pos: NDArray[np.generic],
        motion_joint_vel: NDArray[np.generic],
        window_offsets: Sequence[int] = (),
        observation_names: Sequence[str] = (),
        observation_history_lengths: Sequence[int] = (),
    ) -> "NativePolicyHandle | None":
        if not native_control_enabled_by_env():
            return None
        lib = load_rt_library()
        if lib is None:
            return None
        resolved = cls._resolve_native_backend(backend_obj, spec)
        if resolved is None:
            return None
        btype, model_path, lib_path, core_mask = resolved
        from bxi_example_py_elf3.framework.inference.backends.onnxruntime import (
            onnx_intra_op_threads,
        )

        # Anchor quaternion in .npz is motionquat[:, 0, :] -> shape [T, 4]
        mq = np.asarray(motion_quat_wxyz, dtype=np.float32)
        if mq.ndim == 3:
            mq = mq[:, 0, :]
        c_mq = _as_c_f32(mq)
        c_mp = _as_c_f32(motion_joint_pos)
        c_mv = _as_c_f32(motion_joint_vel)

        c_def = _as_c_f32(default_pos)
        c_kp = _as_c_f32(kp)
        c_kd = _as_c_f32(kd)
        c_sc = _as_c_f32(action_scale)

        mcfg = CMotionConfig()
        mcfg.is_history_mode = 1 if is_history_mode else 0
        mcfg.include_gravity = 1 if include_gravity else 0
        mcfg.reference_residual = 1 if reference_residual else 0
        mcfg.fixed_pos = 1 if fixed_pos else 0
        mcfg.start_frame = int(start_frame)
        mcfg.num_frames = int(c_mp.shape[0])
        mcfg.dof = int(c_def.shape[0])

        c_win = _as_c_i32(window_offsets) if len(window_offsets) > 0 else None
        if c_win is not None:
            mcfg.num_window_offsets = int(c_win.shape[0])
            mcfg.window_offsets = c_win.ctypes.data_as(ctypes.POINTER(ctypes.c_int32))

        c_fkinds = None
        c_flens = None
        if is_history_mode:
            kinds_list: list[int] = []
            for fname in observation_names:
                if fname not in _FEATURE_NAME_TO_KIND:
                    return None
                kinds_list.append(_FEATURE_NAME_TO_KIND[fname])
            c_fkinds = np.ascontiguousarray(kinds_list, dtype=np.uint8)
            c_flens = _as_c_i32(observation_history_lengths)
            mcfg.num_features = int(c_fkinds.shape[0])
            mcfg.feature_kinds = c_fkinds.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8))
            mcfg.feature_history_lengths = c_flens.ctypes.data_as(
                ctypes.POINTER(ctypes.c_int32)
            )

        err = ctypes.create_string_buffer(512)
        c_fp = ctypes.POINTER(ctypes.c_float)
        h = lib.bxi_rt_policy_create_motion(
            btype,
            model_path.encode("utf-8"),
            lib_path.encode("utf-8"),
            onnx_intra_op_threads(),
            core_mask,
            ctypes.byref(mcfg),
            c_def.ctypes.data_as(c_fp),
            c_kp.ctypes.data_as(c_fp),
            c_kd.ctypes.data_as(c_fp),
            c_sc.ctypes.data_as(c_fp),
            c_mq.ctypes.data_as(c_fp),
            c_mp.ctypes.data_as(c_fp),
            c_mv.ctypes.data_as(c_fp),
            err,
            len(err),
        )
        if not h:
            return None
        return cls(lib, int(h), "rknn_c" if btype == BXI_RT_BACKEND_RKNN else "onnx_c")

    def reset(
        self,
        joint_pos: NDArray[np.float32],
        joint_vel: NDArray[np.float32],
        quat_wxyz: NDArray[np.generic],
        omega: NDArray[np.generic],
        cmd_vel: NDArray[np.generic] | None,
    ) -> None:
        if self._handle is None:
            return
        c_q = _as_c_f32(joint_pos)
        c_dq = _as_c_f32(joint_vel)
        c_quat = _as_c_f64(quat_wxyz)
        c_w = _as_c_f64(omega)
        c_cmd = _as_c_f32(cmd_vel) if cmd_vel is not None else None
        c_fp = ctypes.POINTER(ctypes.c_float)
        c_dp = ctypes.POINTER(ctypes.c_double)
        self._lib.bxi_rt_policy_reset(
            self._handle,
            c_q.ctypes.data_as(c_fp),
            c_dq.ctypes.data_as(c_fp),
            c_quat.ctypes.data_as(c_dp),
            c_w.ctypes.data_as(c_dp),
            None if c_cmd is None else c_cmd.ctypes.data_as(c_fp),
        )

    def configure_range(self, start_frame: int | None, end_frame: int | None) -> None:
        if self._handle is None:
            return
        self._lib.bxi_rt_policy_configure_range(
            self._handle,
            -1 if start_frame is None else int(start_frame),
            -1 if end_frame is None else int(end_frame),
        )

    def finished(self, trim: int = 0) -> bool:
        if self._handle is None:
            return False
        return bool(self._lib.bxi_rt_policy_finished(self._handle, int(trim)))

    def step_into(
        self,
        joint_pos: NDArray[np.float32],
        joint_vel: NDArray[np.float32],
        quat_wxyz: NDArray[np.generic],
        omega: NDArray[np.generic],
        cmd_vel: NDArray[np.generic] | None,
        base_lin_vel: NDArray[np.generic] | None,
        dt: float,
        *,
        advance: bool,
        advance_motion: bool,
        out_target_pos: NDArray[np.float32],
        out_est_vel: NDArray[np.float32] | None = None,
    ) -> None:
        if self._handle is None:
            raise RuntimeError("NativePolicyHandle is closed")
        c_q = _as_c_f32(joint_pos)
        c_dq = _as_c_f32(joint_vel)
        c_quat = _as_c_f64(quat_wxyz)
        c_w = _as_c_f64(omega)
        c_cmd = _as_c_f32(cmd_vel) if cmd_vel is not None else None
        c_lin = _as_c_f32(base_lin_vel) if base_lin_vel is not None else None
        c_fp = ctypes.POINTER(ctypes.c_float)
        c_dp = ctypes.POINTER(ctypes.c_double)

        rc = int(
            self._lib.bxi_rt_policy_step(
                self._handle,
                c_q.ctypes.data_as(c_fp),
                c_dq.ctypes.data_as(c_fp),
                c_quat.ctypes.data_as(c_dp),
                c_w.ctypes.data_as(c_dp),
                None if c_cmd is None else c_cmd.ctypes.data_as(c_fp),
                None if c_lin is None else c_lin.ctypes.data_as(c_fp),
                float(dt),
                1 if advance else 0,
                1 if advance_motion else 0,
                out_target_pos.ctypes.data_as(c_fp),
                None if out_est_vel is None else out_est_vel.ctypes.data_as(c_fp),
                self._err_buf,
                len(self._err_buf),
            )
        )
        if rc != 1:
            detail = self._err_buf.value.decode("utf-8", errors="replace")
            raise RuntimeError(f"native C++ policy step failed: {detail}")


# ---------------- 50 Hz Zero-GIL Control-Plane Coordinator -------------------


class _MotionSlotNamespace:
    __slots__ = _MOTION_SLOT_NAMES

    def __init__(self, slots: Any) -> None:
        for idx, attr in enumerate(_MOTION_SLOT_NAMES):
            setattr(self, attr, int(slots[idx]))


class NativeControlCoordinator:
    """Own the C++ 50 Hz RT loop while keeping Python state-machine authority."""

    def __init__(
        self,
        lib: ctypes.CDLL,
        *,
        runtime: Any,
        fast_io: Any,
        control_cpus: frozenset[int] | None,
    ) -> None:
        self._lib = lib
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
        self._miss_buf = CDeadlineMissEvent()
        self._tel_buf = CEngineTelemetry()
        self._motion_buf = CMotionSnapshot()

        # Subscribe motion_commands & actuators_cmds_override directly in C++ I/O!
        self._c_remote_active = False
        raw_fio_handle = getattr(fast_io, "_handle", None)
        if raw_fio_handle and hasattr(lib, "bxi_fast_io_enable_remote_and_override"):
            override_topic = getattr(self._platform, "motor_override_topic", "")
            timeout_sec = float(getattr(self._platform, "motor_override_timeout_sec", 0.2))
            blend_sec = float(
                getattr(self._platform, "motor_override_release_blend_sec", 0.2)
            )
            rc = int(
                lib.bxi_fast_io_enable_remote_and_override(
                    raw_fio_handle,
                    b"motion_commands",
                    override_topic.encode("utf-8"),
                    timeout_sec,
                    blend_sec,
                )
            )
            self._c_remote_active = rc == 1
        if raw_fio_handle and not self._c_remote_active:
            raise RuntimeError("native remote and override subscriptions unavailable")

        self._c_sync_cb = CSyncCallbackType(self._on_c_sync_callback)
        self._c_warn_cb = CMessageCallbackType(self._on_c_warn_callback)
        self._c_fatal_cb = CMessageCallbackType(self._on_c_fatal_callback)

        cfg = runtime.config
        period_ns = int(round(cfg.period_sec * 1_000_000_000.0))
        budget_ns = int(round(cfg.compute_budget_sec * 1_000_000_000.0))
        tol_ns = int(round(cfg.deadline_tolerance_sec * 1_000_000_000.0))
        cpu_arr = (
            _as_c_i32(sorted(control_cpus)) if control_cpus else None
        )
        self._cpu_arr = cpu_arr

        handle = lib.bxi_rt_engine_create(
            raw_fio_handle or None,
            period_ns,
            budget_ns,
            tol_ns,
            None
            if cpu_arr is None
            else cpu_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
            0 if cpu_arr is None else int(cpu_arr.shape[0]),
            int(cfg.realtime_priority),
            self._c_sync_cb,
            self._c_warn_cb,
            self._c_fatal_cb,
        )
        if not handle:
            raise RuntimeError("bxi_rt_engine_create failed")
        self._handle: int | None = int(handle)
        self._running = False
        self._fatal_error: str | None = None

    @classmethod
    def try_create(
        cls,
        *,
        runtime: Any,
        fast_io: Any,
        control_cpus: frozenset[int] | None,
    ) -> "NativeControlCoordinator | None":
        if not native_control_enabled_by_env() or fast_io is None:
            return None
        lib = load_rt_library()
        if lib is None:
            return None
        try:
            return cls(
                lib,
                runtime=runtime,
                fast_io=fast_io,
                control_cpus=control_cpus,
            )
        except Exception as exc:
            runtime._log("warning", f"[RL] 原生控制初始化失败，回退 Python err={exc}")
            return None

    @property
    def is_running(self) -> bool:
        return self._running and self._handle is not None and self._fatal_error is None

    @property
    def fatal_error(self) -> str | None:
        return self._fatal_error

    @property
    def uses_python_cycle(self) -> bool:
        return self._uses_python_cycle

    def clear_imu_protection(self) -> None:
        with self._runtime._framework_lock:
            self._imu_notified = False
            if self._handle is not None:
                self._lib.bxi_rt_engine_clear_imu_protection(self._handle)

    def start(self) -> None:
        if self._handle is None or self._running:
            return
        self._fatal_error = None
        with self._runtime._framework_lock:
            self._running = True
            if self._lib.bxi_rt_engine_start(self._handle) != 1:
                self._running = False
                raise RuntimeError("failed to start C++ 50 Hz RT control engine")

    def request_stop(self) -> None:
        if self._handle is not None:
            self._lib.bxi_rt_engine_request_stop(self._handle)

    def stop(self, timeout_sec: float = 5.0) -> None:
        if self._handle is None:
            return
        rc = int(self._lib.bxi_rt_engine_stop(self._handle, float(timeout_sec)))
        if rc != 1:
            raise RuntimeError("C++ 50 Hz RT control engine did not stop within timeout")
        if self._running:
            with self._runtime._framework_lock:
                if self._robot_configured:
                    self._read_control_frame()
                self._running = False
                self._reject_requests()

    def close(self) -> None:
        h = self._handle
        if h is None:
            return
        if self._running:
            self.stop(3.0)
        with self._runtime._framework_lock, self._navigation_lock:
            self._handle = None
            self._lib.bxi_rt_engine_destroy(h)

    def maintenance_wait_sec(self, guard_sec: float) -> float:
        if self._handle is None:
            return 0.0
        guard_ns = max(0, int(round(float(guard_sec) * 1_000_000_000.0)))
        wait_ns = int(self._lib.bxi_rt_engine_maintenance_wait_ns(self._handle, guard_ns))
        return wait_ns / 1_000_000_000.0 if wait_ns > 0 else 0.0

    def timing_snapshot(self, *, reset_window: bool = False) -> dict[str, object]:
        timing = CTimingSnapshot()
        if self._handle is not None:
            self._lib.bxi_rt_engine_get_timing(
                self._handle,
                ctypes.byref(timing),
                1 if reset_window else 0,
            )
        return format_c_timing_dict(
            timing,
            self._state_name_for_id,
            self._fatal_error,
            status_only=False,
        )

    def status_snapshot(self) -> dict[str, object]:
        timing = CTimingSnapshot()
        if self._handle is not None:
            self._lib.bxi_rt_engine_get_status(
                self._handle, ctypes.byref(timing)
            )
        return format_c_timing_dict(
            timing,
            self._state_name_for_id,
            self._fatal_error,
            status_only=True,
        )

    def drain_completion_misses(self) -> list[dict[str, object]]:
        events: list[dict[str, object]] = []
        if self._handle is None:
            return events
        while int(
            self._lib.bxi_rt_engine_pop_miss(self._handle, ctypes.byref(self._miss_buf))
        ) == 1:
            m = self._miss_buf
            events.append(
                {
                    "state": self._state_name_for_id(int(m.state_id)),
                    "period_ms": float(m.period_ms),
                    "wake_late_ms": float(m.wake_late_ms),
                    "cycle_ms": float(m.cycle_ms),
                    "finish_late_ms": float(m.finish_late_ms),
                    "count": int(m.count),
                }
            )
        return events

    def sync_telemetry_to_framework(self) -> None:
        if self._handle is None or not self._robot_configured:
            return
        self._lib.bxi_rt_engine_get_telemetry(
            self._handle, ctypes.byref(self._tel_buf)
        )
        t = self._tel_buf
        self._framework.loop_count = int(t.loop_count)
        self._framework.current_cmd_vel[:] = (
            t.current_cmd_vel[0],
            t.current_cmd_vel[1],
            t.current_cmd_vel[2],
        )
        sm = self._framework.state_machine
        if t.imu_protection_latched:
            self._reject_requests()
            if not self._imu_notified:
                latch_log = getattr(self._platform, "_latch_imu_timeout_from_native", None)
                if callable(latch_log):
                    latch_log()
                else:
                    self._platform._imu_protection_latched = True
                self._framework.request_state(
                    "com.bxi.basic_actions/imu_protection", trigger="imu_timeout", force=True
                )
                self._imu_notified = True
            return
        if sm._active is not None and sm._active is self._native_transition:
            if t.in_transition:
                sm._active.session._elapsed = float(t.transition_elapsed_sec)
        elif (sm.current_state_name in self._native_states
              and t.active_state_id == sm.current_state_id and not t.in_transition):
            sm.state_elapsed = float(t.state_elapsed_sec)

    def update_navigation(self, enabled: bool, command: Sequence[float]) -> None:
        with self._navigation_lock:
            if self._handle is not None:
                self._lib.bxi_rt_engine_update_nav_cmd(
                    self._handle, int(enabled), *(float(v) for v in command)
                )

    def _read_control_frame(self) -> None:
        # Only called on the owning thread or after join. Never copy a stale
        # Python frame back over a newer command produced in the native loop.
        last = self._framework.last_motor_frame
        ptr = ctypes.POINTER(ctypes.c_float)
        elapsed = self._lib.bxi_rt_engine_read_last_frame(
            self._handle,
            *(arr.ctypes.data_as(ptr) for arr in
              (last.qpos, last.vel, last.torque, last.kp, last.kd)),
            last.layout.dof_num,
        )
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
            if self._handle is None or self._runtime._stop_event.is_set() or self._imu_notified:
                return False
            return self._framework.request_state(name, **kwargs)
        with self._runtime._framework_lock:
            if self._handle is None or self._runtime._stop_event.is_set():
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
            # Preserve the synchronous request result, but execute on_prepare,
            # model resets and C++ registration exclusively at a cycle boundary.
            result = Future()
            self._requests.append((result, name, kwargs))
            self._lib.bxi_rt_engine_request_sync(self._handle)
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

    # ------------------------- Internal C Callbacks --------------------------

    def _state_name_for_id(self, state_id: int) -> str:
        if state_id == 0 and not self._robot_configured:
            return "startup"
        return self._framework.state_name_by_id.get(state_id, "unknown")

    def _on_c_warn_callback(self, raw_msg: bytes | None) -> None:
        if not raw_msg:
            return
        text = raw_msg.decode("utf-8", errors="replace")
        self._runtime._log(
            "warning",
            f"[RL] C++ 实时控制线程调度降级 detail={text}",
        )

    def _on_c_fatal_callback(self, raw_msg: bytes | None) -> None:
        text = (
            raw_msg.decode("utf-8", errors="replace")
            if raw_msg
            else "[RL] C++ 控制线程致命异常"
        )
        self._fatal_error = text
        self._runtime._log("error", text)
        self._runtime._on_control_fatal(text)

    def _drain_remote_events(self, *, sync_only: bool) -> list[str]:
        events: list[str] = []
        raw_fio = getattr(self._fast_io, "_handle", None)
        if self._c_remote_active and raw_fio:
            while (
                int(
                    self._lib.bxi_fast_io_pop_motion_edge(
                        raw_fio, ctypes.byref(self._motion_buf)
                    )
                )
                == 1
            ):
                ns = _MotionSlotNamespace(self._motion_buf.slots)
                events.extend(
                    self._runtime.extract_remote_events(ns, sync_only=sync_only)
                )
            if self._lib.bxi_fast_io_snapshot_motion(raw_fio, ctypes.byref(self._motion_buf)) == 1:
                self._platform.raw_cmd_vel[:] = self._motion_buf.vel_des
        return events

    def _on_c_sync_callback(
        self,
        reason: int,
        dt_sec: float,
        out_pos: Any,
        out_vel: Any,
        out_torque: Any,
        out_kp: Any,
        out_kd: Any,
        dof: int,
        out_state_id: Any,
        out_next_period_ns: Any,
    ) -> int:
        try:
            return self._handle_sync_locked(
                int(reason),
                float(dt_sec),
                out_pos,
                out_vel,
                out_torque,
                out_kp,
                out_kd,
                int(dof),
                out_state_id,
                out_next_period_ns,
            )
        except BaseException as exc:
            msg = f"[RL] 控制面边界同步异常 err={exc}"
            self._fatal_error = msg
            self.request_stop()
            self._runtime._log("error", msg)
            self._runtime._on_control_fatal(msg)
            return -1

    def _handle_sync_locked(
        self,
        reason: int,
        dt_sec: float,
        out_pos: Any,
        out_vel: Any,
        out_torque: Any,
        out_kp: Any,
        out_kd: Any,
        dof: int,
        out_state_id: Any,
        out_next_period_ns: Any,
    ) -> int:
        if self._runtime._stop_event.is_set():
            return -1

        if reason == RT_SYNC_STARTUP:
            self._drain_remote_events(sync_only=True)
            if not self._platform.startup_step(time.monotonic()):
                out_state_id[0] = 0
                out_next_period_ns[0] = int(
                    round(self._runtime.config.period_sec * 1_000_000_000.0)
                )
                return -1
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
                    out_state_id[0] = int(self._framework.current_state_id)
                    out_next_period_ns[0] = int(
                        round(self._framework.desired_control_period * 1_000_000_000.0)
                    )
                finally:
                    self._sync_thread_id = None
            return 0

        post_step = reason in (RT_SYNC_TRANSITION_FINISHED, RT_SYNC_REPLAY_FINISHED)
        events = () if post_step else self._drain_remote_events(sync_only=False)
        obs, py_events = self._platform.snapshot_control_inputs()
        all_events = (*py_events, *events)
        if all_events:
            self._runtime._last_control_events = all_events

        with self._runtime._framework_lock:
            self._sync_thread_id = threading.get_ident()
            try:
                fw = self._framework
                sm = fw.state_machine
                self._read_control_frame()
                fw._set_observation(obs)
                frame = None
                if reason == RT_SYNC_ORIENTATION_UNSAFE:
                    self._reject_requests()
                    fw.is_orientation_unsafe(obs.quat_xyzw)
                    fw.request_state("com.bxi.basic_actions/zero_torque", trigger="safety", force=True)
                elif reason == RT_SYNC_TRANSITION_FINISHED:
                    if sm._active is not self._native_transition or sm._active is None:
                        raise RuntimeError("unexpected native transition completion")
                    # No session.update() here: C++ already sampled both policies.
                    sm._finish_active_transition()
                elif reason == RT_SYNC_REPLAY_FINISHED:
                    sm.current.on_replay_finished(fw)
                else:
                    fw.dt = dt_sec
                    for future, name, kwargs in self._requests:
                        try:
                            future.set_result(fw.request_state(name, **kwargs))
                        except Exception as exc:
                            future.set_exception(exc)
                    self._requests.clear()
                    if reason == RT_SYNC_PYTHON_FALLBACK:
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
                            # A boundary selected a third-party state or transition.
                            # Its first update belongs to this tick, without reusing events.
                            if sm.current is source and sm._active is None:
                                sm.state_elapsed = max(0.0, sm.state_elapsed - dt_sec)
                            frame = fw.update(obs, (), dt_sec)
                        else:
                            out_state_id[0] = fw.current_state_id
                            out_next_period_ns[0] = round(fw.desired_control_period * 1e9)
                            return 0

                self._commit_current_plan()
                out_state_id[0] = int(self._framework.current_state_id)
                out_next_period_ns[0] = int(
                    round(self._framework.desired_control_period * 1_000_000_000.0)
                )
                if frame is not None and dof == frame.layout.dof_num:
                    nbytes = dof * 4
                    ctypes.memmove(out_pos, frame.qpos.ctypes.data, nbytes)
                    ctypes.memmove(out_vel, frame.vel.ctypes.data, nbytes)
                    ctypes.memmove(out_torque, frame.torque.ctypes.data, nbytes)
                    ctypes.memmove(out_kp, frame.kp.ctypes.data, nbytes)
                    ctypes.memmove(out_kd, frame.kd.ctypes.data, nbytes)
                    return 1
                return 0
            finally:
                self._sync_thread_id = None

    # ------------------ State & Transition Compilation -----------------------

    def _configure_robot_and_states_once(self) -> None:
        if self._robot_configured or self._handle is None:
            return
        robot_layout = self._framework.robot_layout
        prot_state = self._framework.robot_states.get(
            "com.bxi.basic_actions/imu_protection"
        )
        prot_kp = float(getattr(prot_state, "_kp_value", 20.0)) if prot_state else 20.0
        prot_kd = float(getattr(prot_state, "_kd_value", 2.0)) if prot_state else 2.0
        prot_id = self._framework.state_id_by_name.get(
            "com.bxi.basic_actions/imu_protection", -1
        )
        zt_id = self._framework.state_id_by_name.get(
            "com.bxi.basic_actions/zero_torque", -1
        )
        imu_req = bool(getattr(self._platform, "imu_required", False))
        imu_to = float(getattr(self._platform, "imu_runtime_timeout_sec", 1.0))
        allow_zt = bool(
            getattr(self._platform, "motor_override_allow_in_zero_torque", False)
        )
        ok = self._lib.bxi_rt_engine_configure_robot(
            self._handle,
            int(robot_layout.dof_num),
            1 if imu_req else 0,
            imu_to,
            prot_kp,
            prot_kd,
            int(prot_id),
            int(zt_id),
            1 if allow_zt else 0,
        )
        if not ok:
            raise RuntimeError("native engine rejected robot layout")
        last = self._framework.last_motor_frame
        c_fp = ctypes.POINTER(ctypes.c_float)
        self._lib.bxi_rt_engine_sync_last_frame(
            self._handle,
            _as_c_f32(last.qpos).ctypes.data_as(c_fp),
            _as_c_f32(last.vel).ctypes.data_as(c_fp),
            _as_c_f32(last.torque).ctypes.data_as(c_fp),
            _as_c_f32(last.kp).ctypes.data_as(c_fp),
            _as_c_f32(last.kd).ctypes.data_as(c_fp),
            int(robot_layout.dof_num),
        )
        self._robot_configured = True

    def _attach_policy_handle(self, policy_obj: Any) -> int:
        if self._handle is None or policy_obj is None:
            return -1
        native: NativePolicyHandle | None = getattr(policy_obj, "_native_policy", None)
        if native is None or native.raw_handle is None:
            return -1
        return int(self._lib.bxi_rt_engine_attach_policy(self._handle, native.raw_handle))

    def _populate_mapper_fields(
        self,
        cspec: CStateSpec,
        obs_layout: Any,
        act_layout: Any,
        keepalive: list[Any],
    ) -> None:
        robot_layout = self._framework.robot_layout
        cspec.robot_dof = int(robot_layout.dof_num)

        if obs_layout is not None:
            gather = _as_c_i32([robot_layout.index(n) for n in obs_layout.names])
            keepalive.append(gather)
            cspec.policy_dof = int(gather.shape[0])
            cspec.gather_indices = gather.ctypes.data_as(ctypes.POINTER(ctypes.c_int32))

        if act_layout is not None:
            binding = self._framework._command_resolver.compile(act_layout)
            cspec.scatter_source_dof = int(act_layout.dof_num)
            sel_src = _as_c_i32(binding._selected_source_indices)
            sel_dst = _as_c_i32(binding._selected_robot_indices)
            miss_idx = _as_c_i32(binding._missing_indices)
            miss_p = _as_c_f32(binding._missing_position)
            miss_kp = _as_c_f32(binding._missing_kp)
            miss_kd = _as_c_f32(binding._missing_kd)
            keepalive.extend(
                (sel_src, sel_dst, miss_idx, miss_p, miss_kp, miss_kd)
            )
            cspec.num_selected = int(sel_src.shape[0])
            cspec.selected_source_indices = sel_src.ctypes.data_as(
                ctypes.POINTER(ctypes.c_int32)
            )
            cspec.selected_robot_indices = sel_dst.ctypes.data_as(
                ctypes.POINTER(ctypes.c_int32)
            )
            cspec.num_missing = int(miss_idx.shape[0])
            if cspec.num_missing > 0:
                cspec.missing_robot_indices = miss_idx.ctypes.data_as(
                    ctypes.POINTER(ctypes.c_int32)
                )
                cspec.missing_pos = miss_p.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                cspec.missing_kp = miss_kp.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                cspec.missing_kd = miss_kd.ctypes.data_as(ctypes.POINTER(ctypes.c_float))

    def _compile_single_state(self, state: Any) -> int:
        assert self._handle is not None
        keepalive: list[Any] = []
        cspec = CStateSpec()
        cspec.state_id = int(state.state_id)
        default_hz = 1.0 / self._runtime.config.period_sec
        hz = float(state.inference_hz) if state.inference_hz is not None else default_hz
        cspec.desired_period_ns = int(round((1.0 / hz) * 1_000_000_000.0))
        cspec.primary_policy_id = -1
        cspec.secondary_policy_id = -1
        cspec.playing = 1 if bool(getattr(state, "playing", True)) else 0
        cspec.kind = NATIVE_STATE_PYTHON_FALLBACK

        # Speed profile extraction:
        prof_name = getattr(state, "speed_profile_name", None)
        profiles = getattr(self._framework, "speed_profiles", {})
        if prof_name and isinstance(profiles.get(prof_name), dict):
            p = profiles[prof_name]
            cspec.has_speed_profile = 1
            vals = (
                float(p.get("vx_scale", 1.0)),
                float(p.get("vx_min", -1e9)),
                float(p.get("vx_max", 1e9)),
                float(p.get("vy_scale", 1.0)),
                float(p.get("vy_min", -1e9)),
                float(p.get("vy_max", 1e9)),
                float(p.get("yaw_scale", 1.0)),
                float(p.get("yaw_min", -1e9)),
                float(p.get("yaw_max", 1e9)),
            )
            for idx, val in enumerate(vals):
                cspec.speed_profile[idx] = max(-1e9, min(1e9, val))

        cls = type(state)
        cls_name = cls.__name__
        from bxi_example_py_elf3.framework.mod_api.states import MotionReplayState

        is_builtin_mod = state.name.partition("/")[0] in self._builtin_ids
        if is_builtin_mod:
            if cls_name == "ZeroTorqueState":
                cspec.kind = NATIVE_STATE_ZERO_TORQUE
            elif cls_name == "ImuProtectionState":
                cspec.kind = NATIVE_STATE_IMU_PROTECTION
                cspec.protection_kp = float(getattr(state, "_kp_value", 20.0))
                cspec.protection_kd = float(getattr(state, "_kd_value", 2.0))
            elif cls_name == "InitialPosState":
                from bxi_example_py_elf3.policies.joints import ELF3_POLICY_JOINTS

                self._populate_mapper_fields(cspec, None, ELF3_POLICY_JOINTS, keepalive)
                fp = _as_c_f32(state._TARGET_POSITION)
                fkp = _as_c_f32(state._KP)
                fkd = _as_c_f32(state._KD)
                keepalive.extend((fp, fkp, fkd))
                cspec.fixed_pos = fp.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                cspec.fixed_kp = fkp.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                cspec.fixed_kd = fkd.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                cspec.kind = NATIVE_STATE_FIXED_POSE
            elif cls_name == "PdBrakeState" and state._policy.status == "ready":
                pol = state._policy.get()
                dtgt = pol.default_target
                self._populate_mapper_fields(cspec, None, dtgt.layout, keepalive)
                fp = _as_c_f32(dtgt.position)
                fkp = _as_c_f32(dtgt.kp)
                fkd = _as_c_f32(dtgt.kd)
                keepalive.extend((fp, fkp, fkd))
                cspec.fixed_pos = fp.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                cspec.fixed_kp = fkp.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                cspec.fixed_kd = fkd.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
                cspec.kind = NATIVE_STATE_FIXED_POSE
            elif cls_name == "NormalState" and state._policy.status == "ready":
                walk_pol = getattr(state, "_walk", None) or state._policy.get()
                stand_pol = getattr(state, "_stand", None)
                pid_w = self._attach_policy_handle(walk_pol)
                pid_s = self._attach_policy_handle(stand_pol) if stand_pol else -1
                if pid_w >= 0 and (stand_pol is None or pid_s >= 0):
                    self._populate_mapper_fields(
                        cspec,
                        walk_pol.joint_contract.observation,
                        walk_pol.joint_contract.action,
                        keepalive,
                    )
                    cspec.primary_policy_id = pid_w
                    cspec.secondary_policy_id = pid_s
                    cspec.check_orientation_safety = 1
                    cspec.kind = NATIVE_STATE_NORMAL_WALK_STAND
            elif cls_name in {"NormalRunState", "AmpRunState"} and state._policy.status == "ready":
                pol = state._policy.get()
                pid = self._attach_policy_handle(pol)
                if pid >= 0:
                    self._populate_mapper_fields(
                        cspec,
                        pol.joint_contract.observation,
                        pol.joint_contract.action,
                        keepalive,
                    )
                    cspec.primary_policy_id = pid
                    cspec.check_orientation_safety = 1
                    if cls_name == "AmpRunState":
                        cspec.use_xy_ema = 1
                        cspec.xy_ema_prev_weight = 0.98
                    cspec.kind = NATIVE_STATE_SINGLE_POLICY
            elif cls_name == "DanceState" and state._policy.status == "ready":
                pol = state._policy.get()
                pid = self._attach_policy_handle(pol)
                if pid >= 0:
                    self._populate_mapper_fields(
                        cspec,
                        pol.joint_contract.observation,
                        pol.joint_contract.action,
                        keepalive,
                    )
                    cspec.primary_policy_id = pid
                    cspec.check_orientation_safety = 1
                    cspec.has_replay_finish = 1
                    cspec.check_finish_before_step = 1
                    cspec.end_frame_trim = 0
                    cspec.kind = NATIVE_STATE_SINGLE_POLICY
            elif (
                isinstance(state, MotionReplayState)
                and cls.on_update is MotionReplayState.on_update
                and state._policy_handle.status == "ready"
            ):
                pol = state._policy_handle.get()
                pid = self._attach_policy_handle(pol)
                if pid >= 0:
                    self._populate_mapper_fields(
                        cspec,
                        pol.joint_contract.observation,
                        pol.joint_contract.action,
                        keepalive,
                    )
                    cspec.primary_policy_id = pid
                    cspec.has_replay_finish = 1
                    cspec.check_finish_before_step = 0
                    cspec.end_frame_trim = int(state.end_frame_trim)
                    cspec.kind = NATIVE_STATE_SINGLE_POLICY
            elif cls_name == "RecoverState" and getattr(state, "motion_selected", False):
                pol = getattr(state, "_active_policy", None)
                pid = self._attach_policy_handle(pol)
                if pid >= 0 and pol is not None:
                    self._populate_mapper_fields(
                        cspec,
                        pol.joint_contract.observation,
                        pol.joint_contract.action,
                        keepalive,
                    )
                    cspec.primary_policy_id = pid
                    cspec.has_replay_finish = 1
                    cspec.check_finish_before_step = 1
                    cspec.end_frame_trim = int(state.end_frame_trim)
                    cspec.kind = NATIVE_STATE_SINGLE_POLICY
            elif (
                cls_name == "ApplauseState"
                and state._policy.status == "ready"
                and state._clip.status == "ready"
            ):
                pol = state._policy.get()
                clip = state._clip.get()
                pid = self._attach_policy_handle(pol)
                if pid >= 0:
                    self._populate_mapper_fields(
                        cspec,
                        pol.joint_contract.observation,
                        pol.joint_contract.action,
                        keepalive,
                    )
                    arm_names = state.arm_joints
                    c_idx = _as_c_i32(
                        [pol.output.joints.layout.index(n) for n in arm_names]
                    )
                    c_pos = _as_c_f32(clip.positions)
                    if c_pos.ndim != 2 or c_pos.shape[1] != len(arm_names):
                        raise ValueError("applause clip does not match arm joint layout")
                    keepalive.extend((c_idx, c_pos))
                    cspec.primary_policy_id = pid
                    cspec.check_orientation_safety = 1
                    cspec.has_replay_finish = 1
                    cspec.clip_frames = int(c_pos.shape[0])
                    cspec.clip_dof = int(c_pos.shape[1])
                    cspec.clip_fps = float(clip.fps)
                    cspec.clip_policy_indices = c_idx.ctypes.data_as(
                        ctypes.POINTER(ctypes.c_int32)
                    )
                    cspec.clip_positions = c_pos.ctypes.data_as(
                        ctypes.POINTER(ctypes.c_float)
                    )
                    cspec.kind = NATIVE_STATE_APPLAUSE_OVERLAY
            elif cls_name == "HelloState" and state._policy.status == "ready":
                pol = state._policy.get()
                pid = self._attach_policy_handle(pol)
                if pid >= 0:
                    self._populate_mapper_fields(
                        cspec,
                        pol.joint_contract.observation,
                        pol.joint_contract.action,
                        keepalive,
                    )
                    rlayout = self._framework.robot_layout
                    playout = pol.output.joints.layout
                    wave_names = (
                        "r_shoulder_y_joint",
                        "r_shoulder_z_joint",
                        "r_elbow_y_joint",
                    )
                    for k, wname in enumerate(wave_names):
                        cspec.hello_wave_robot_indices[k] = (
                            rlayout.index(wname) if wname in rlayout.names else -1
                        )
                        pidx = playout.index(wname)
                        cspec.hello_wave_kp[k] = float(pol.output.joints.kp[pidx])
                        cspec.hello_wave_kd[k] = float(pol.output.joints.kd[pidx])
                    for k, hname in enumerate(("head_y_joint", "head_z_joint")):
                        cspec.hello_head_robot_indices[k] = (
                            rlayout.index(hname) if hname in rlayout.names else -1
                        )
                    cspec.hello_head_kp = float(state.HEAD_KP)
                    cspec.hello_head_kd = float(state.HEAD_KD)
                    cspec.primary_policy_id = pid
                    cspec.check_orientation_safety = 1
                    cspec.kind = NATIVE_STATE_HELLO_OVERLAY

        slot = int(
            self._lib.bxi_rt_engine_register_state(self._handle, ctypes.byref(cspec))
        )
        if slot < 0:
            raise RuntimeError(f"failed to register state {state.name}")
        if cspec.kind != NATIVE_STATE_PYTHON_FALLBACK:
            self._native_states.add(state.name)
        else:
            self._native_states.discard(state.name)
        sm = self._framework.state_machine
        next_after = min(
            (rule.after for i, rule in enumerate(sm._rules.get(state.name, ()))
             if rule.after is not None and (state.name, i) not in sm._fired_after_rules),
            default=-1.0,
        )
        self._lib.bxi_rt_engine_set_state_after_rule(self._handle, slot, next_after)
        return slot

    def _compile_transition_steps(self, plan: Any) -> list[CTransitionStepSpec]:
        tname = getattr(plan, "type_name", "")
        curve_map = {"linear": 0, "smoothstep": 1, "smootherstep": 2}
        gain_map = {"current": 0, "zero": 1, "target": 2}

        if tname == "sequence":
            steps: list[CTransitionStepSpec] = []
            for sub in getattr(plan, "_plans", ()):
                compiled = self._compile_transition_steps(sub)
                if not compiled:
                    return []
                steps.extend(compiled)
            return steps
        return self._compile_plan_item(plan, curve_map, gain_map)

    def _compile_plan_item(
        self,
        plan: Any,
        curve_map: dict[str, int],
        gain_map: dict[str, int],
    ) -> list[CTransitionStepSpec]:
        tname = getattr(plan, "type_name", "")
        c = CTransitionStepSpec()
        c.duration_sec = float(getattr(plan, "duration", 0.0))
        if tname == "instant":
            c.type = 0
            return [c]
        if tname == "hold":
            c.type = 1
            return [c]
        if tname == "entry_gain_ramp":
            c.type = 2
            c.kp_from = gain_map.get(getattr(plan, "_kp_from", "current"), 0)
            c.kd_from = gain_map.get(getattr(plan, "_kd_from", "target"), 2)
            return [c]
        if tname == "running_blend":
            c.type = 3
            c.curve = curve_map.get(getattr(plan, "_curve", "smoothstep"), 1)
            c.sample_from = 1 if getattr(plan, "_sample_from", True) else 0
            c.sample_to = 1 if getattr(plan, "_sample_to", True) else 0
            c.advance_from = 1 if getattr(plan, "_advance_from", True) else 0
            c.advance_to = 1 if getattr(plan, "_advance_to", False) else 0
            return [c]
        # Custom non-standard Python transition -> force Python fallback during transition
        return []

    def _commit_current_plan(self) -> bool:
        if self._handle is None or not self._robot_configured:
            return False
        sm = self._framework.state_machine
        active = sm._active
        if active is not None and active is self._native_transition:
            # An unrelated edge (including button release) must not restart a blend.
            self._lib.bxi_rt_engine_set_state_playing(
                self._handle, self._source_slot, int(getattr(sm.current, "playing", True))
            )
            return True

        slot = self._compile_single_state(sm.current)
        self._source_slot = slot
        native = sm.current_state_name in self._native_states
        steps = []
        target = -1
        if active is not None:
            target = self._compile_single_state(active.to_state)
            # A Python transition already in progress must finish on that path.
            if (native and active.to_state.name in self._native_states
                    and not active.session.elapsed):
                steps = self._compile_transition_steps(active.transition.plan)
            native = bool(steps)
        self._native_transition = active if native else None
        needs_sync = sm._pending is not None or sm._preparing is not None
        self._uses_python_cycle = (not native) or needs_sync
        self._plan_gen += 1
        self._lib.bxi_rt_engine_commit_plan(
            self._handle, self._plan_gen, 1,
            slot if native else -1, int(bool(steps)), slot, target,
            (CTransitionStepSpec * len(steps))(*steps) if steps else None, len(steps),
        )
        if native and needs_sync:
            self._lib.bxi_rt_engine_request_sync(self._handle)
        return native


__all__ = [
    "NativeControlCoordinator",
    "NativePolicyHandle",
    "load_rt_library",
    "locate_onnxruntime_shared_library",
    "native_control_enabled_by_env",
]
