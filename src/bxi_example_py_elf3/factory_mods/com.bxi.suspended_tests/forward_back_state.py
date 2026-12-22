from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING

import numpy as np

from bxi_rl_framework.mod_api import ResourceHandle, RobotControlState, StateBehavior
from bxi_rl_framework.mod_api.transition import (
    EntryFrameProvider,
    MotorFrame,
    RunningFrameProvider,
)

if TYPE_CHECKING:
    from bxi_example_py_elf3.policies import HumanoidGaitPolicyLiteIsaaclab
    from bxi_rl_framework.mod_api import RobotControlContext


class ForwardBackState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    """Run the normal gait policy with an internal alternating velocity command."""

    def __init__(
        self,
        name: str,
        state_id: int,
        policy: ResourceHandle[HumanoidGaitPolicyLiteIsaaclab],
        *,
        speed: float = 0.5,
        backward_speed: float = 0.5,
        segment_sec: float = 2.0,
        backward_segment_sec: float = 6.0,
    ) -> None:
        super().__init__(name, state_id, resources=(policy,))
        if not math.isfinite(speed) or not 0.0 < speed <= 1.0:
            raise ValueError("forward_back speed must be in (0, 1]")
        if not math.isfinite(backward_speed) or not 0.0 < backward_speed <= 1.0:
            raise ValueError("forward_back backward_speed must be in (0, 1]")
        if not math.isfinite(segment_sec) or segment_sec <= 0.0:
            raise ValueError("forward_back segment_sec must be positive")
        if not math.isfinite(backward_segment_sec) or backward_segment_sec <= 0.0:
            raise ValueError("forward_back backward_segment_sec must be positive")
        self._policy = policy
        self._walk: HumanoidGaitPolicyLiteIsaaclab | None = None
        self.speed = float(speed)
        self.backward_speed = float(backward_speed)
        self.segment_sec = float(segment_sec)
        self.backward_segment_sec = float(backward_segment_sec)
        self._entered_at: float | None = None

    def on_bind(self, ctx: RobotControlContext) -> None:
        self.logger.info(
            "[RL] 自动前后行走测试态已绑定（采用内置交替速度指令，忽略手柄与 /cmd_vel）"
        )

    def on_prepare(
        self,
        ctx: RobotControlContext,
        from_state: StateBehavior[RobotControlContext],
    ) -> None:
        del from_state
        self._walk = self._policy.get()
        ctx.preheat_model(self._walk, command=self.get_cmd_vel(ctx))

    def on_enter(self, ctx: RobotControlContext) -> None:
        if self._walk is None:
            self.on_prepare(ctx, self)
        self._entered_at = time.monotonic()
        self.logger.info(
            f"[RL] 自动前后行走测试启动 forward=+{self.speed:.3f} "
            f"backward=-{self.backward_speed:.3f} "
            f"forward_seg={self.segment_sec:.3f}s backward_seg={self.backward_segment_sec:.3f}s"
        )

    def get_cmd_vel(self, ctx: RobotControlContext) -> np.ndarray:
        elapsed = (
            0.0 if self._entered_at is None else max(0.0, time.monotonic() - self._entered_at)
        )
        phase = elapsed % (self.segment_sec + self.backward_segment_sec)
        speed = self.speed if phase < self.segment_sec else -self.backward_speed
        self._cmd_vel_buffer[:] = (speed, 0.0, 0.0)
        return self._publish_cmd_vel(ctx, self._cmd_vel_buffer)

    def get_entry_frame(self, ctx: RobotControlContext) -> MotorFrame:
        policy = self._walk or self._policy.get()
        return self._motor_frame_from_target(ctx, policy.output.joints)

    def sample_running_frame(
        self, ctx: RobotControlContext, dt: float, *, advance: bool
    ) -> MotorFrame:
        self.get_cmd_vel(ctx)
        policy = self._walk or self._policy.get()
        output = policy.step(ctx.inference_frame, dt, advance=advance)
        return self._motor_frame_from_target(ctx, output.joints)

    def on_update(self, ctx: RobotControlContext, dt: float) -> None:
        if ctx.is_orientation_unsafe(ctx.current_quat_xyzw):
            ctx.request_state("com.bxi.basic_actions/zero_torque", trigger="safety")
            return
        self._apply_frame(ctx, self.sample_running_frame(ctx, dt, advance=True))
