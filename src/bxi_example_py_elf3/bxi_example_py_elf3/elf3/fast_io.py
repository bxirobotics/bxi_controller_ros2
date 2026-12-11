"""Zero-GIL ctypes wrapper for the optional C++ bxi_elf3_fast_io bridge."""

from __future__ import annotations

import ctypes
import os
from pathlib import Path
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray


class _CImuSnapshot(ctypes.Structure):
    _fields_ = [
        ("quat_xyzw", ctypes.c_double * 4),
        ("gyro", ctypes.c_double * 3),
        ("accel", ctypes.c_double * 3),
        ("stamp_ns", ctypes.c_int64),
        ("last_rx_mono_ns", ctypes.c_int64),
        ("received", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 7),
    ]


class _CDiagnostics(ctypes.Structure):
    _fields_ = [
        ("joint_rx_count", ctypes.c_uint64),
        ("joint_invalid_count", ctypes.c_uint64),
        ("imu_rx_count", ctypes.c_uint64),
        ("imu_accepted_count", ctypes.c_uint64),
        ("imu_rejected_count", ctypes.c_uint64),
        ("last_imu_entry_mono_ns", ctypes.c_int64),
        ("last_imu_accept_mono_ns", ctypes.c_int64),
        ("max_imu_gap_ns", ctypes.c_int64),
        ("last_imu_header_age_ms", ctypes.c_double),
        ("has_imu_header_age", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 7),
    ]


def fast_io_enabled_by_env() -> bool:
    raw = os.environ.get("BXI_FAST_IO", "1").strip().lower()
    return raw not in {"0", "false", "no", "off"}


def fast_io_cpu_from_env() -> int:
    raw = os.environ.get("BXI_FAST_IO_CPU", "-1").strip()
    try:
        value = int(raw)
    except ValueError:
        return -1
    return value if value >= 0 else -1


def locate_fast_io_library() -> Path | None:
    override = os.environ.get("BXI_FAST_IO_LIB", "").strip()
    if override:
        path = Path(override)
        return path if path.is_file() else None

    candidates: list[Path] = []
    try:
        from ament_index_python.packages import get_package_prefix

        prefix = Path(get_package_prefix("bxi_elf3_fast_io"))
        candidates.append(prefix / "lib" / "libbxi_elf3_fast_io.so")
    except Exception:
        pass

    for env_key in ("AMENT_PREFIX_PATH", "LD_LIBRARY_PATH"):
        for entry in os.environ.get(env_key, "").split(os.pathsep):
            if not entry:
                continue
            base = Path(entry)
            candidates.append(base / "libbxi_elf3_fast_io.so")
            candidates.append(base / "lib" / "libbxi_elf3_fast_io.so")

    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return None


def _bind_library(lib: ctypes.CDLL) -> ctypes.CDLL:
    c_void_p = ctypes.c_void_p
    c_char_p = ctypes.c_char_p
    c_int = ctypes.c_int
    c_int32 = ctypes.c_int32
    c_uint32 = ctypes.c_uint32
    c_int64_p = ctypes.POINTER(ctypes.c_int64)
    c_float_p = ctypes.POINTER(ctypes.c_float)

    lib.bxi_fast_io_create.argtypes = [c_char_p, c_char_p, c_char_p, c_char_p, c_int]
    lib.bxi_fast_io_create.restype = c_void_p

    lib.bxi_fast_io_destroy.argtypes = [c_void_p]
    lib.bxi_fast_io_destroy.restype = None

    lib.bxi_fast_io_joint_count.argtypes = [c_void_p]
    lib.bxi_fast_io_joint_count.restype = c_int32

    lib.bxi_fast_io_copy_joint_names.argtypes = [c_void_p, ctypes.c_char_p, ctypes.c_size_t]
    lib.bxi_fast_io_copy_joint_names.restype = c_int32

    lib.bxi_fast_io_snapshot_joints.argtypes = [
        c_void_p,
        c_float_p,
        c_float_p,
        c_int32,
        c_int64_p,
    ]
    lib.bxi_fast_io_snapshot_joints.restype = c_int32

    if hasattr(lib, "bxi_fast_io_snapshot_joints_full"):
        lib.bxi_fast_io_snapshot_joints_full.argtypes = [
            c_void_p,
            c_float_p,
            c_float_p,
            c_float_p,
            c_int32,
            ctypes.POINTER(ctypes.c_uint8),
            c_int64_p,
        ]
        lib.bxi_fast_io_snapshot_joints_full.restype = c_int32

    lib.bxi_fast_io_snapshot_imu.argtypes = [c_void_p, ctypes.POINTER(_CImuSnapshot)]
    lib.bxi_fast_io_snapshot_imu.restype = c_int32

    lib.bxi_fast_io_get_diagnostics.argtypes = [
        c_void_p,
        ctypes.POINTER(_CDiagnostics),
        c_int32,
    ]
    lib.bxi_fast_io_get_diagnostics.restype = c_int32

    lib.bxi_fast_io_publish_cmd.argtypes = [
        c_void_p,
        c_float_p,
        c_float_p,
        c_float_p,
        c_float_p,
        c_float_p,
        c_int32,
        c_int32,
        c_uint32,
    ]
    lib.bxi_fast_io_publish_cmd.restype = c_int32
    return lib


def _as_contiguous_float32(array: NDArray[np.float32]) -> NDArray[np.float32]:
    if array.dtype == np.float32 and array.flags.c_contiguous:
        return array
    return np.ascontiguousarray(array, dtype=np.float32)


class FastIoBridge:
    """Thin ctypes handle around libbxi_elf3_fast_io.so."""

    def __init__(
        self,
        lib: ctypes.CDLL,
        handle: int,
        *,
        library_path: Path,
        io_cpu: int,
    ) -> None:
        self._lib = lib
        self._handle: int | None = handle
        self.library_path = library_path
        self.io_cpu = io_cpu
        self._imu_buf = _CImuSnapshot()
        self._diag_buf = _CDiagnostics()
        self._ts_buf = ctypes.c_int64(0)
        self._has_effort_buf = ctypes.c_uint8(0)
        self._diag_window_started_ns = time.monotonic_ns()

    @classmethod
    def try_create(
        cls,
        *,
        node_name: str,
        topic_prefix: str,
        frame_id: str,
        owner_id: str,
        io_cpu: int | None = None,
    ) -> "FastIoBridge | None":
        if not fast_io_enabled_by_env():
            return None
        lib_path = locate_fast_io_library()
        if lib_path is None:
            return None
        resolved_cpu = fast_io_cpu_from_env() if io_cpu is None else int(io_cpu)
        try:
            lib = _bind_library(ctypes.CDLL(str(lib_path)))
            handle = lib.bxi_fast_io_create(
                node_name.encode("utf-8"),
                topic_prefix.encode("utf-8"),
                frame_id.encode("utf-8"),
                owner_id.encode("utf-8"),
                resolved_cpu,
            )
        except OSError:
            return None
        if not handle:
            return None
        return cls(lib, int(handle), library_path=lib_path, io_cpu=resolved_cpu)

    @property
    def active(self) -> bool:
        return self._handle is not None

    def close(self) -> None:
        handle = self._handle
        if handle is None:
            return
        self._handle = None
        self._lib.bxi_fast_io_destroy(handle)

    def joint_count(self) -> int:
        if self._handle is None:
            return 0
        return int(self._lib.bxi_fast_io_joint_count(self._handle))

    def read_joint_names(self) -> tuple[str, ...] | None:
        if self._handle is None:
            return None
        buf = ctypes.create_string_buffer(2048)
        written = int(
            self._lib.bxi_fast_io_copy_joint_names(self._handle, buf, len(buf))
        )
        if written == 0:
            return None
        if written < 0:
            buf = ctypes.create_string_buffer(-written)
            written = int(
                self._lib.bxi_fast_io_copy_joint_names(self._handle, buf, len(buf))
            )
            if written <= 0:
                return None
        raw = buf.raw[:written].decode("utf-8")
        return tuple(raw.split("\n"))

    def snapshot_joints_into(
        self,
        out_pos: NDArray[np.float32],
        out_vel: NDArray[np.float32],
    ) -> int | None:
        if self._handle is None:
            return None
        dof = int(out_pos.shape[0])
        rc = int(
            self._lib.bxi_fast_io_snapshot_joints(
                self._handle,
                out_pos.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                out_vel.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                dof,
                ctypes.byref(self._ts_buf),
            )
        )
        if rc != 1:
            return None
        return int(self._ts_buf.value)

    def snapshot_joints_full_into(
        self,
        out_pos: NDArray[np.float32] | None,
        out_vel: NDArray[np.float32] | None,
        out_effort: NDArray[np.float32] | None,
        expected_dof: int,
    ) -> tuple[int | None, bool]:
        if self._handle is None:
            return None, False
        c_float_p = ctypes.POINTER(ctypes.c_float)
        if not hasattr(self._lib, "bxi_fast_io_snapshot_joints_full"):
            if out_pos is None or out_vel is None:
                return None, False
            ts = self.snapshot_joints_into(out_pos, out_vel)
            return ts, False
        self._has_effort_buf.value = 0
        rc = int(
            self._lib.bxi_fast_io_snapshot_joints_full(
                self._handle,
                None if out_pos is None else out_pos.ctypes.data_as(c_float_p),
                None if out_vel is None else out_vel.ctypes.data_as(c_float_p),
                None if out_effort is None else out_effort.ctypes.data_as(c_float_p),
                int(expected_dof),
                ctypes.byref(self._has_effort_buf),
                ctypes.byref(self._ts_buf),
            )
        )
        if rc != 1:
            return None, False
        return int(self._ts_buf.value), bool(self._has_effort_buf.value)

    def snapshot_imu_status(self) -> tuple[bool, float | None]:
        if self._handle is None:
            return False, None
        rc = int(
            self._lib.bxi_fast_io_snapshot_imu(self._handle, ctypes.byref(self._imu_buf))
        )
        if rc != 1 or self._imu_buf.received == 0:
            return False, None
        return True, self._imu_buf.last_rx_mono_ns / 1e9

    def snapshot_imu_into(
        self,
        quat_xyzw: NDArray[np.float64],
        quat_wxyz: NDArray[np.float64],
        omega: NDArray[np.float64],
        linear_acceleration: NDArray[np.float64],
    ) -> tuple[bool, float | None]:
        if self._handle is None:
            return False, None
        rc = int(
            self._lib.bxi_fast_io_snapshot_imu(self._handle, ctypes.byref(self._imu_buf))
        )
        if rc != 1 or self._imu_buf.received == 0:
            return False, None
        q = self._imu_buf.quat_xyzw
        g = self._imu_buf.gyro
        a = self._imu_buf.accel
        quat_xyzw[0], quat_xyzw[1], quat_xyzw[2], quat_xyzw[3] = q[0], q[1], q[2], q[3]
        quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3] = q[3], q[0], q[1], q[2]
        omega[0], omega[1], omega[2] = g[0], g[1], g[2]
        linear_acceleration[0], linear_acceleration[1], linear_acceleration[2] = (
            a[0],
            a[1],
            a[2],
        )
        return True, self._imu_buf.last_rx_mono_ns / 1e9

    def publish_cmd(
        self,
        pos: NDArray[np.float32],
        vel: NDArray[np.float32],
        torque: NDArray[np.float32],
        kp: NDArray[np.float32],
        kd: NDArray[np.float32],
        *,
        stamp_sec: int = -1,
        stamp_nanosec: int = 0,
    ) -> bool:
        if self._handle is None:
            return False
        c_pos = _as_contiguous_float32(pos)
        c_vel = _as_contiguous_float32(vel)
        c_torque = _as_contiguous_float32(torque)
        c_kp = _as_contiguous_float32(kp)
        c_kd = _as_contiguous_float32(kd)
        dof = int(c_pos.shape[0])
        c_float_p = ctypes.POINTER(ctypes.c_float)
        rc = int(
            self._lib.bxi_fast_io_publish_cmd(
                self._handle,
                c_pos.ctypes.data_as(c_float_p),
                c_vel.ctypes.data_as(c_float_p),
                c_torque.ctypes.data_as(c_float_p),
                c_kp.ctypes.data_as(c_float_p),
                c_kd.ctypes.data_as(c_float_p),
                dof,
                int(stamp_sec),
                int(stamp_nanosec),
            )
        )
        return rc == 1

    def diagnostics_snapshot(self, *, reset_window: bool = False) -> dict[str, Any]:
        now_ns = time.monotonic_ns()
        if self._handle is None:
            return {"backend": "fast_io_closed"}
        self._lib.bxi_fast_io_get_diagnostics(
            self._handle,
            ctypes.byref(self._diag_buf),
            1 if reset_window else 0,
        )
        d = self._diag_buf

        def age_ms(mono_ns: int) -> float | None:
            if mono_ns <= 0:
                return None
            return round(max(0, now_ns - mono_ns) / 1e6, 3)

        window_ms = round(max(0, now_ns - self._diag_window_started_ns) / 1e6, 3)
        if reset_window:
            self._diag_window_started_ns = now_ns

        last_accept_age = age_ms(d.last_imu_accept_mono_ns)
        if last_accept_age is not None and last_accept_age < 50.0:
            hint = "recent_valid_update"
        elif d.imu_rx_count > 0 and d.imu_accepted_count == 0:
            hint = "entered_but_no_valid_update"
        else:
            hint = "no_imu_entry_delivery_or_executor_unknown"

        return {
            "backend": "cpp_fast_io",
            "io_cpu": self.io_cpu,
            "window_ms": window_ms,
            "callback_counts": {
                "joints": int(d.joint_rx_count),
                "imu": int(d.imu_rx_count),
            },
            "joint_invalid": int(d.joint_invalid_count),
            "accepted": int(d.imu_accepted_count),
            "rejected": int(d.imu_rejected_count),
            "last_entry_age_ms": age_ms(d.last_imu_entry_mono_ns),
            "last_valid_update_age_ms": last_accept_age,
            "last_header_age_ms": (
                round(float(d.last_imu_header_age_ms), 3)
                if d.has_imu_header_age
                else None
            ),
            "max_entry_gap_ms": round(d.max_imu_gap_ns / 1e6, 3),
            "hint": hint,
        }


__all__ = [
    "FastIoBridge",
    "fast_io_cpu_from_env",
    "fast_io_enabled_by_env",
    "locate_fast_io_library",
]
