"""Thin Python wrapper around the pybind11 bxi_rt_native.FastIoBridge."""

from __future__ import annotations

import os
import time
from typing import Any

import bxi_rt_native
import numpy as np
from numpy.typing import NDArray


def fast_io_cpu_from_env() -> int:
    try:
        value = int(os.environ.get("BXI_FAST_IO_CPU", "-1").strip())
    except ValueError:
        return -1
    return value if value >= 0 else -1


class FastIoBridge:
    """Zero-GIL C++ ROS 2 sensor/command bridge backed by bxi_rt_native."""

    def __init__(self, native: bxi_rt_native.FastIoBridge, *, io_cpu: int) -> None:
        self._native: bxi_rt_native.FastIoBridge | None = native
        self.io_cpu = int(io_cpu)
        self._diag_window_started_ns = time.monotonic_ns()

    @classmethod
    def create(
        cls, *, node_name: str, topic_prefix: str, frame_id: str, owner_id: str, io_cpu: int | None = None
    ) -> "FastIoBridge":
        resolved_cpu = fast_io_cpu_from_env() if io_cpu is None else int(io_cpu)
        return cls(
            bxi_rt_native.FastIoBridge(node_name, topic_prefix, frame_id, owner_id, resolved_cpu),
            io_cpu=resolved_cpu,
        )

    try_create = create

    @property
    def native(self) -> bxi_rt_native.FastIoBridge | None:
        return self._native

    @property
    def active(self) -> bool:
        return self._native is not None and bool(self._native.active)

    def close(self) -> None:
        native, self._native = self._native, None
        if native is not None:
            native.close()

    def enable_remote_and_override(
        self, *, motion_topic: str = "motion_commands", override_topic: str = "",
        override_timeout_sec: float = 0.2, override_release_blend_sec: float = 0.2,
    ) -> bool:
        return self._native is not None and bool(
            self._native.enable_remote_and_override(
                motion_topic, override_topic, float(override_timeout_sec), float(override_release_blend_sec)
            )
        )

    def joint_count(self) -> int:
        return 0 if self._native is None else int(self._native.joint_count())

    def read_joint_names(self) -> tuple[str, ...] | None:
        names = None if self._native is None else self._native.joint_names()
        return tuple(names) if names is not None else None

    def snapshot_joints_into(self, out_pos: NDArray[np.float32], out_vel: NDArray[np.float32]) -> int | None:
        return None if self._native is None else self._native.snapshot_joints_into(out_pos, out_vel)

    def snapshot_joints_full_into(
        self, out_pos: Any, out_vel: Any, out_effort: Any, expected_dof: int
    ) -> tuple[int | None, bool]:
        if self._native is None:
            return None, False
        ts_ns, has_effort = self._native.snapshot_joints_full_into(out_pos, out_vel, out_effort, int(expected_dof))
        return ts_ns, bool(has_effort)

    def snapshot_temperatures_into(
        self, out_motor_c: NDArray[np.float32], out_driver_c: NDArray[np.float32], expected_dof: int
    ) -> float | None:
        if self._native is None:
            return None
        return self._native.snapshot_temperatures_into(out_motor_c, out_driver_c, int(expected_dof))

    def snapshot_imu_status(self) -> tuple[bool, float | None]:
        if self._native is None:
            return False, None
        snap = self._native.snapshot_imu()
        return (True, float(snap.last_rx_mono_ns) / 1e9) if snap.received else (False, None)

    def snapshot_imu_into(
        self, quat_xyzw: Any, quat_wxyz: Any, omega: Any, linear_acceleration: Any
    ) -> tuple[bool, float | None]:
        if self._native is None:
            return False, None
        received, last_rx = self._native.snapshot_imu_into(quat_xyzw, quat_wxyz, omega, linear_acceleration)
        return bool(received), last_rx

    def snapshot_motion(self) -> Any:
        return None if self._native is None else self._native.snapshot_motion()

    def pop_motion_edge(self) -> Any:
        return None if self._native is None else self._native.pop_motion_edge()

    def publish_cmd(
        self, pos: Any, vel: Any, torque: Any, kp: Any, kd: Any,
        *, stamp_sec: int = -1, stamp_nanosec: int = 0,
    ) -> bool:
        return self._native is not None and bool(
            self._native.publish_cmd(pos, vel, torque, kp, kd, int(stamp_sec), int(stamp_nanosec))
        )

    def diagnostics_snapshot(self, *, reset_window: bool = False) -> dict[str, Any]:
        now_ns = time.monotonic_ns()
        if self._native is None:
            return {"backend": "fast_io_closed"}
        d = self._native.diagnostics(bool(reset_window))
        age_ms = lambda ns: None if ns <= 0 else round(max(0, now_ns - ns) / 1e6, 3)
        window_ms = round(max(0, now_ns - self._diag_window_started_ns) / 1e6, 3)
        if reset_window:
            self._diag_window_started_ns = now_ns
        imu_rx, imu_acc = int(d["imu_rx_count"]), int(d["imu_accepted_count"])
        last_accept_age = age_ms(int(d["last_imu_accept_mono_ns"]))
        hint = (
            "recent_valid_update" if last_accept_age is not None and last_accept_age < 50.0
            else "entered_but_no_valid_update" if imu_rx > 0 and imu_acc == 0
            else "no_imu_entry_delivery_or_executor_unknown"
        )
        return {
            "backend": "cpp_fast_io", "io_cpu": self.io_cpu, "window_ms": window_ms,
            "callback_counts": {"joints": int(d["joint_rx_count"]), "imu": imu_rx},
            "joint_invalid": int(d["joint_invalid_count"]), "accepted": imu_acc,
            "rejected": int(d["imu_rejected_count"]),
            "last_entry_age_ms": age_ms(int(d["last_imu_entry_mono_ns"])),
            "last_valid_update_age_ms": last_accept_age,
            "last_header_age_ms": round(float(d["last_imu_header_age_ms"]), 3) if d["has_imu_header_age"] else None,
            "max_entry_gap_ms": round(int(d["max_imu_gap_ns"]) / 1e6, 3), "hint": hint,
        }


__all__ = ["FastIoBridge", "fast_io_cpu_from_env"]
