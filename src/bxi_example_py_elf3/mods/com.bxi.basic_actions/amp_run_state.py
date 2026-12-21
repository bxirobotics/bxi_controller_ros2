from __future__ import annotations

from typing import TYPE_CHECKING
import numpy as np
from numpy.typing import NDArray

from bxi_example_py_elf3.policies import HumanoidGaitPolicyLiteIsaaclab
from bxi_rl_framework.mod_api import ResourceHandle
from bxi_rl_framework.mod_api import RobotControlState
from bxi_rl_framework.mod_api import StateBehavior
from bxi_rl_framework.mod_api.transition import (
    EntryFrameProvider,
    MotorFrame,
    RunningFrameProvider,
)

if TYPE_CHECKING:
    from bxi_rl_framework.mod_api import RobotControlContext


class AmpRunState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    def __init__(
        self,
        name: str,
        state_id: int,
        policy: ResourceHandle[HumanoidGaitPolicyLiteIsaaclab],
    ) -> None:
        super().__init__(name, state_id, resources=(policy,))
        self._policy = policy
        self.pre_cmd_vel_run = np.zeros(3, dtype=np.float32)
        self.cmd_vel_run = np.zeros(3, dtype=np.float32)

    @property
    def policy(self) -> HumanoidGaitPolicyLiteIsaaclab:
        return self._policy.get()

    def on_prepare(
        self, ctx: RobotControlContext, from_state: StateBehavior[RobotControlContext]
    ) -> None:
        ctx.preheat_model(self.policy, command=self.get_cmd_vel(ctx))

    def on_enter(self, ctx: RobotControlContext) -> None:
        self.pre_cmd_vel_run.fill(0.0)
        self.cmd_vel_run.fill(0.0)

    def get_entry_frame(self, ctx: RobotControlContext) -> MotorFrame:
        return self._motor_frame_from_target(ctx, self.policy.output.joints)

    def process_cmd_vel(
        self, ctx: RobotControlContext, cmd_vel: NDArray[np.float32]
    ) -> NDArray[np.float32]:
        self.cmd_vel_run[:2] = 0.98 * self.pre_cmd_vel_run[:2] + 0.02 * cmd_vel[:2]
        self.cmd_vel_run[2] = cmd_vel[2]
        self.pre_cmd_vel_run[:] = self.cmd_vel_run
        return self.cmd_vel_run

    def sample_running_frame(
        self, ctx: RobotControlContext, dt: float, *, advance: bool
    ) -> MotorFrame:
        self.get_cmd_vel(ctx)
        output = self.policy.step(
            ctx.inference_frame,
            dt,
            advance=advance,
        )
        return self._motor_frame_from_target(ctx, output.joints)

    def on_update(self, ctx: RobotControlContext, dt: float) -> None:
        if ctx.is_orientation_unsafe(ctx.current_quat_xyzw):
            ctx.request_state("com.bxi.basic_actions/zero_torque", trigger="safety")
            return
        self._apply_frame(ctx, self.sample_running_frame(ctx, dt, advance=True))

    def native_cache_key(self) -> object | None:
        ready = self._policy.status == "ready"
        return ("amp_run", id(self._policy.get()) if ready else None)

    def compile_native_spec(self, spec: object, compiler: object) -> None:
        if self._policy.status == "ready" and compiler.bind_policy(spec, self._policy.get()) >= 0:
            spec.check_orientation_safety = True
            spec.use_xy_ema = True
            spec.xy_ema_prev_weight = 0.98
            spec.kind = compiler.native.STATE_SINGLE_POLICY
