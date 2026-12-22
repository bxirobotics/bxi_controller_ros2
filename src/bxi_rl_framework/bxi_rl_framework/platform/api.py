"""Public platform boundary types."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from bxi_rl_framework.joints import JointStateView
from bxi_rl_framework.mod_api import MotorFrame


FloatArray = NDArray[np.floating]


@dataclass(frozen=True, slots=True)
class ActuatorTemperatures:
    """Latest motor and driver temperatures in Celsius keyed by canonical joint names."""

    names: tuple[str, ...]
    motor_c: tuple[float, ...]
    driver_c: tuple[float, ...]
    received_at: float


@dataclass(slots=True)
class RobotObservation:
    """One coherent platform observation for a control cycle."""

    joints: JointStateView
    quat_xyzw: FloatArray
    quat_wxyz: FloatArray
    omega: FloatArray
    raw_cmd_vel: FloatArray
    linear_acceleration: FloatArray | None = None
    actuator_temperatures: ActuatorTemperatures | None = None


class ControlPlatformAdapter(Protocol):
    """Minimal platform boundary used by :class:`RobotControlRuntime`."""

    def startup_step(self, now: float) -> bool:
        ...

    def snapshot_control_inputs(
        self,
    ) -> tuple[RobotObservation, Sequence[str]]:
        ...

    def publish_motor_frame(
        self,
        frame: MotorFrame,
        *,
        state_name: str | None = None,
    ) -> None:
        ...


__all__ = ["ActuatorTemperatures", "ControlPlatformAdapter", "RobotObservation"]
