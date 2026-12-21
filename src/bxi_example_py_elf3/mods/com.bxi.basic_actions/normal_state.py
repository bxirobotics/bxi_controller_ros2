from __future__ import annotations

import math
from threading import Lock
from typing import TYPE_CHECKING

import numpy as np
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile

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


class NormalState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    _CMD_VEL_TOPIC = "/cmd_vel"
    _CMD_VEL_MINIMUM = np.asarray((-1.0, -0.5, -1.5), dtype=np.float32)
    _CMD_VEL_MAXIMUM = np.asarray((1.0, 0.5, 1.5), dtype=np.float32)
    _STAND_DELAY = 0.3
    _BLEND_DURATION = 0.3

    def __init__(
        self,
        name: str,
        state_id: int,
        policy: ResourceHandle[HumanoidGaitPolicyLiteIsaaclab],
        standing_policy: ResourceHandle[HumanoidGaitPolicyLiteIsaaclab],
    ) -> None:
        super().__init__(name, state_id, resources=(policy, standing_policy))
        self._policy = policy
        self._standing_policy = standing_policy
        self._active_policy: HumanoidGaitPolicyLiteIsaaclab | None = None
        layout = HumanoidGaitPolicyLiteIsaaclab.joint_contract.action
        self._blend_start = np.empty(layout.dof_num, dtype=np.float32)
        self._navigation_control = False
        self._navigation_command = np.zeros(3, dtype=np.float32)
        self._navigation_command_lock = Lock()
        self._cmd_vel_subscription = None
        self._invalid_cmd_vel_warned = False
        self._ctx_ref: RobotControlContext | None = None

    def on_bind(self, ctx: RobotControlContext) -> None:
        self._ctx_ref = ctx
        self._cmd_vel_subscription = ctx.ros_node.create_subscription(
            Twist,
            self._CMD_VEL_TOPIC,
            self._cmd_vel_callback,
            QoSProfile(depth=1),
        )
        self.logger.debug(
            f"[RL] 正常步态已订阅导航速度输入 topic={self._CMD_VEL_TOPIC}"
        )

    def on_unbind(self, ctx: RobotControlContext) -> None:
        self._ctx_ref = None
        subscription = self._cmd_vel_subscription
        self._cmd_vel_subscription = None
        if subscription is not None:
            ctx.ros_node.destroy_subscription(subscription)

    def on_enter(self, ctx: RobotControlContext) -> None:
        with self._navigation_command_lock:
            self._navigation_control = False
            self._sync_navigation()
        if self._active_policy is None:
            self.on_prepare(ctx, self)

    def _cmd_vel_callback(self, msg: Twist) -> None:
        command = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(value) for value in command):
            if not self._invalid_cmd_vel_warned:
                self.logger.warning(
                    f"[RL] 忽略非法非有限速度指令 topic={self._CMD_VEL_TOPIC}"
                )
                self._invalid_cmd_vel_warned = True
            return

        with self._navigation_command_lock:
            self._navigation_command[:] = command
            self._sync_navigation()
        self._invalid_cmd_vel_warned = False

    def _sync_navigation(self) -> None:
        coord = getattr(self._ctx_ref, "_native_coordinator", None)
        if coord is not None:
            coord.update_navigation(self._navigation_control, self._navigation_command)

    def get_cmd_vel(self, ctx: RobotControlContext) -> np.ndarray:
        if not self._navigation_control:
            return super().get_cmd_vel(ctx)

        with self._navigation_command_lock:
            np.clip(
                self._navigation_command,
                self._CMD_VEL_MINIMUM,
                self._CMD_VEL_MAXIMUM,
                out=self._cmd_vel_buffer,
            )
        return self._publish_cmd_vel(ctx, self._cmd_vel_buffer)

    def on_prepare(
        self,
        ctx: RobotControlContext,
        from_state: StateBehavior[RobotControlContext],
    ) -> None:
        with self._navigation_command_lock:
            self._navigation_control = False
            self._sync_navigation()
        self._walk = self._policy.get()
        self._stand = self._standing_policy.get()
        self._active_policy = self._walk
        self._idle_elapsed = 0.0
        self._blend_elapsed = self._BLEND_DURATION
        self._robot_to_policy = [
            ctx.robot_layout.index(name) for name in self._walk.output.joints.layout.names
        ]
        try:
            ctx.preheat_model(self._stand, command=(0.0, 0.0, 0.0))
            if not np.isfinite(self._stand.output.joints.position).all():
                raise ValueError("non-finite standing target")
        except Exception as exc:
            self._stand = None
            self.logger.warning(
                f"[RL] 站立策略预热失败，保持正常行走策略 err={exc}"
            )
        ctx.preheat_model(self._walk, command=self.get_cmd_vel(ctx))

    def get_entry_frame(self, ctx: RobotControlContext) -> MotorFrame:
        policy = self._policy.get()
        return self._motor_frame_from_target(ctx, policy.output.joints)

    def sample_running_frame(
        self, ctx: RobotControlContext, dt: float, *, advance: bool
    ) -> MotorFrame:
        command = self.get_cmd_vel(ctx)
        if advance:
            self._blend_elapsed = min(self._blend_elapsed + dt, self._BLEND_DURATION)
            self._idle_elapsed = (
                0.0 if command.any() else min(self._idle_elapsed + dt, self._STAND_DELAY)
            )
            next_policy = self._walk
            if self._stand is not None and self._idle_elapsed >= self._STAND_DELAY:
                next_policy = self._stand
            if next_policy is not self._active_policy:
                self._switch_policy(ctx, next_policy)

        policy = self._active_policy
        assert policy is not None
        try:
            output = policy.step(ctx.inference_frame, dt, advance=advance)
            if policy is self._stand and not np.isfinite(output.joints.position).all():
                raise ValueError("non-finite standing target")
        except Exception as exc:
            if policy is not self._stand:
                raise
            if advance:
                self._stand = None
                self._switch_policy(ctx, self._walk)
                self.logger.warning(
                    f"[RL] 站立策略推理失败，回退正常行走策略 err={exc}"
                )
            output = self._walk.step(ctx.inference_frame, dt, advance=advance)

        frame = self._motor_frame_from_target(ctx, output.joints)
        if self._blend_elapsed < self._BLEND_DURATION:
            progress = self._blend_elapsed / self._BLEND_DURATION
            alpha = progress * progress * (3.0 - 2.0 * progress)
            # Both policies use the same gains and zero velocity/torque targets.
            frame.qpos[:] -= self._blend_start
            frame.qpos[:] *= alpha
            frame.qpos[:] += self._blend_start
        return frame

    def _switch_policy(
        self, ctx: RobotControlContext, policy: HumanoidGaitPolicyLiteIsaaclab
    ) -> None:
        np.take(ctx.last_motor_frame.qpos, self._robot_to_policy, out=self._blend_start)
        policy.reset(ctx.inference_frame)
        self._active_policy = policy
        self._blend_elapsed = 0.0

    def on_update(self, ctx: RobotControlContext, dt: float) -> None:
        if ctx.is_orientation_unsafe(ctx.current_quat_xyzw):
            ctx.request_state("com.bxi.basic_actions/zero_torque", trigger="safety")
            return
        self._apply_frame(ctx, self.sample_running_frame(ctx, dt, advance=True))

    def on_action(self, ctx: RobotControlContext, action_name: str) -> bool:
        if action_name != "toggle_navigation_control":
            return False
        with self._navigation_command_lock:
            self._navigation_control = not self._navigation_control
            self._sync_navigation()
        control_source = (
            f"navigation topic={self._CMD_VEL_TOPIC}"
            if self._navigation_control
            else "manual"
        )
        self.logger.info(f"[RL] 正常步态控制源切换 source={control_source}")
        return True

    def native_cache_key(self) -> object | None:
        if self._policy.status != "ready":
            return ("normal_wait", self._policy.status)
        walk = getattr(self, "_walk", None) or self._policy.get()
        stand = getattr(self, "_stand", None)
        return ("normal", id(walk), id(stand))

    def compile_native_spec(self, spec: object, compiler: object) -> None:
        if self._policy.status == "ready":
            walk_pol = getattr(self, "_walk", None) or self._policy.get()
            stand_pol = getattr(self, "_stand", None)
            pid_s = compiler.attach_policy(stand_pol) if stand_pol is not None else -1
            if (stand_pol is None or pid_s >= 0) and compiler.bind_policy(spec, walk_pol) >= 0:
                spec.secondary_policy_id = pid_s
                spec.check_orientation_safety = True
                spec.kind = compiler.native.STATE_NORMAL_WALK_STAND
