from __future__ import annotations

from typing import TYPE_CHECKING

from bxi_example_py_elf3.policies import HumanoidGaitPolicyLiteIsaaclab
from bxi_rl_framework.mod_api import ResourceHandle
from bxi_rl_framework.mod_api import RobotControlState
from bxi_rl_framework.mod_api.transition import (
    EntryFrameProvider,
    MotorFrame,
    RunningFrameProvider,
)

if TYPE_CHECKING:
    from bxi_rl_framework.mod_api import RobotControlContext


class PdBrakeState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    def __init__(
        self,
        name: str,
        state_id: int,
        policy: ResourceHandle[HumanoidGaitPolicyLiteIsaaclab],
    ) -> None:
        super().__init__(name, state_id, resources=(policy,))
        self._policy = policy

    def _frame(self, ctx: RobotControlContext) -> MotorFrame:
        policy = self._policy.get()
        return self._motor_frame_from_target(ctx, policy.default_target)

    def get_entry_frame(self, ctx: RobotControlContext) -> MotorFrame:
        return self._frame(ctx)

    def sample_running_frame(
        self, ctx: RobotControlContext, dt: float, *, advance: bool
    ) -> MotorFrame:
        return self._frame(ctx)

    def on_update(self, ctx: RobotControlContext, dt: float) -> None:
        self._apply_frame(ctx, self._frame(ctx))

    def native_cache_key(self) -> object | None:
        ready = self._policy.status == "ready"
        return ("pd_brake", id(self._policy.get()) if ready else None)

    def compile_native_spec(self, spec: object, compiler: object) -> None:
        if self._policy.status == "ready":
            dtgt = self._policy.get().default_target
            compiler.populate_mapper(spec, None, dtgt.layout)
            spec.set_fixed_pose(dtgt.position, dtgt.kp, dtgt.kd)
            spec.kind = compiler.native.STATE_FIXED_POSE
