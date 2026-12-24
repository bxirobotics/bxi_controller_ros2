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

    def __init__(
        self,
        name: str,
        state_id: int,
        policy: ResourceHandle[HumanoidGaitPolicyLiteIsaaclab],
    ) -> None:
        super().__init__(name, state_id, resources=(policy,))
        self._policy = policy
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
        ctx.preheat_model(self._policy.get(), command=self.get_cmd_vel(ctx))

    def get_entry_frame(self, ctx: RobotControlContext) -> MotorFrame:
        policy = self._policy.get()
        return self._motor_frame_from_target(ctx, policy.output.joints)

    def sample_running_frame(
        self, ctx: RobotControlContext, dt: float, *, advance: bool
    ) -> MotorFrame:
        policy = self._policy.get()
        self.get_cmd_vel(ctx)
        output = policy.step(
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
        return ("normal", id(self._policy.get()))

    def compile_native_spec(self, spec: object, compiler: object) -> None:
        if self._policy.status == "ready":
            walk_pol = self._policy.get()
            if compiler.bind_policy(spec, walk_pol) >= 0:
                spec.secondary_policy_id = -1
                spec.check_orientation_safety = True
                spec.kind = compiler.native.STATE_NORMAL_WALK_STAND
