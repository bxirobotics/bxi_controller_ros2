from __future__ import annotations

import math
from typing import TYPE_CHECKING

from bxi_example_py_elf3.policies import (
    DanceMotionPolicyGravityIsaaclabV3,
)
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


class RecoverState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    def __init__(
        self,
        name: str,
        state_id: int,
        policy: ResourceHandle[DanceMotionPolicyGravityIsaaclabV3],
        face_policy: ResourceHandle[DanceMotionPolicyGravityIsaaclabV3],
    ) -> None:
        super().__init__(name, state_id, resources=(policy, face_policy))
        self._policy = policy
        self._face_policy = face_policy
        self._active_policy: DanceMotionPolicyGravityIsaaclabV3 | None = None
        self.playing = True
        self.motion_selected = False
        self.end_frame_trim = 0

    @property
    def policy(
        self,
    ) -> DanceMotionPolicyGravityIsaaclabV3:
        if self._active_policy is None:
            raise RuntimeError("recover policy has not been selected")
        return self._active_policy

    @staticmethod
    def _pitch_rad(quat_xyzw) -> float:
        x, y, z, w = quat_xyzw
        sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        return math.asin(sin_pitch)

    def is_available(self, ctx: RobotControlContext) -> bool:
        if not super().is_available(ctx):
            return False
        return abs(self._pitch_rad(ctx.current_quat_xyzw)) > (math.pi / 4.0)

    def on_prepare(
        self, ctx: RobotControlContext, from_state: StateBehavior[RobotControlContext]
    ) -> None:
        self.playing = True
        if self._configure_motion(ctx):
            ctx.preheat_model(self.policy)

    def on_enter(self, ctx: RobotControlContext) -> None:
        self.playing = True
        if not self.motion_selected:
            if self._logger is not None:
                pitch_deg = math.degrees(self._pitch_rad(ctx.current_quat_xyzw))
                self._logger.warning(
                    f"[RL] 起身恢复姿态不满足条件，退回零力矩 "
                    f"pitch={pitch_deg:.1f} min_abs_pitch=45.0"
                )
            ctx.request_state(
                "com.bxi.basic_actions/zero_torque",
                trigger="recover_pose_rejected",
            )

    def _configure_motion(self, ctx: RobotControlContext) -> bool:
        pitch = self._pitch_rad(ctx.current_quat_xyzw)
        if pitch < -(math.pi / 4.0):
            self._active_policy = self._face_policy.get()
            self._active_policy.configure_range(start_frame=0, end_frame=355)
            self.end_frame_trim = 20
        elif pitch > (math.pi / 4.0):
            self._active_policy = self._policy.get()
            self._active_policy.configure_range(start_frame=0, end_frame=295)
            self.end_frame_trim = 0
        else:
            self._active_policy = None
            self.motion_selected = False
            return False
        self.motion_selected = True
        return True

    def get_entry_frame(self, ctx: RobotControlContext) -> MotorFrame:
        if not self.motion_selected:
            last = ctx.last_motor_frame
            return self._motor_frame(
                ctx,
                last.qpos,
                last.kp,
                last.kd,
            )
        return self._motor_frame_from_target(ctx, self.policy.output.joints)

    def sample_running_frame(
        self, ctx: RobotControlContext, dt: float, *, advance: bool
    ) -> MotorFrame | None:
        if not self.motion_selected or self.policy.finished():
            return None
        output = self.policy.step(
            ctx.inference_frame,
            dt,
            advance=self.playing and advance,
        )
        return self._motor_frame_from_target(ctx, output.joints)

    def on_update(self, ctx: RobotControlContext, dt: float) -> None:
        if not self.motion_selected:
            return
        if self.policy.finished(self.end_frame_trim):
            self.on_replay_finished(ctx)
            return
        self._apply_frame(ctx, self.sample_running_frame(ctx, dt, advance=True))

    def on_replay_finished(self, ctx: RobotControlContext) -> None:
        ctx.request_state(
            "com.bxi.basic_actions/normal",
            trigger="recover_finished",
            transition={
                "profile": "dual_running_blend",
                "duration": 0.5,
                "sample_from": True,
            },
        )

    def native_cache_key(self) -> object | None:
        return ("recover", bool(self.motion_selected), id(self._active_policy), int(self.end_frame_trim))

    def compile_native_spec(self, spec: object, compiler: object) -> None:
        if (
            self.motion_selected
            and self._active_policy is not None
            and compiler.bind_policy(spec, self._active_policy) >= 0
        ):
            spec.has_replay_finish = True
            spec.check_finish_before_step = True
            spec.end_frame_trim = int(self.end_frame_trim)
            spec.kind = compiler.native.STATE_SINGLE_POLICY
