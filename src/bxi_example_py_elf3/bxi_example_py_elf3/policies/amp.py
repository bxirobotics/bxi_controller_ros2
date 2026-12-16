"""AMP locomotion policy backed directly by the C++ PolicyKernel."""

from __future__ import annotations

import bxi_rt_native
import numpy as np

from .joints import ELF3_ISAAC_PARAMETERS, ELF3_LOWER_BODY_JOINTS

from bxi_example_py_elf3.framework.inference.api import InferenceFrame, PolicyOutput
from bxi_example_py_elf3.framework.inference.contract import PolicyJointContract
from bxi_example_py_elf3.framework.inference.model import ModelSpec
from bxi_example_py_elf3.framework.inference.policy import JointPolicy
from bxi_example_py_elf3.framework.inference.runtime import InferenceRuntime
from bxi_example_py_elf3.framework.joints import CompiledJointMap, JointTargetView
from bxi_example_py_elf3.framework.runtime.native_engine import (
    create_amp_kernel,
    resolve_native_model,
)


class HumanoidGaitPolicyLiteIsaaclab(JointPolicy):
    """不带步态输入的 AMP 行走动作策略管理类（C++ PolicyKernel 直驱）。"""

    joint_contract = PolicyJointContract(
        observation=ELF3_ISAAC_PARAMETERS.layout,
        action=ELF3_ISAAC_PARAMETERS.layout,
    )

    def __init__(
        self,
        model: str | ModelSpec,
        *,
        runtime: InferenceRuntime | None = None,
        backend: str = "auto",
    ) -> None:
        del runtime
        super().__init__()
        self._policy_name = "amp"
        self._parameters = ELF3_ISAAC_PARAMETERS
        self._command = np.zeros(3, dtype=np.float32)
        self.obs_history_len = 10

        model_info = resolve_native_model(model, backend=backend)
        input_shape = model_info.input_shapes.get("obs") or next(iter(model_info.input_shapes.values()), None)
        actual_input_dim = int(input_shape[-1]) if isinstance(input_shape, (list, tuple)) and len(input_shape) > 1 else 960

        if actual_input_dim == 540:
            self.single_obs_dim, model_layout, self.extra_obs_dim = 54, ELF3_LOWER_BODY_JOINTS, 0
        elif actual_input_dim == 960:
            self.single_obs_dim, model_layout, self.extra_obs_dim = 96, self._parameters.layout, 0
        elif actual_input_dim == 1020:
            self.single_obs_dim, model_layout, self.extra_obs_dim = 102, self._parameters.layout, 6
        else:
            raise ValueError(f"Unsupported AMP model input dimension: {actual_input_dim}. Expected 540, 960, or 1020.")

        self.num_obs = self.single_obs_dim * self.obs_history_len
        self._model_layout = model_layout
        self._model_indices = CompiledJointMap.compile(self._parameters.layout, model_layout).indices

        self._target = self._target_buffer.position
        np.copyto(self._target, self._parameters.default_position)
        self._estimated_velocity = np.zeros(3, dtype=np.float32)

        self._native_policy: bxi_rt_native.PolicyKernel | None = create_amp_kernel(
            model_info,
            self._parameters.default_position,
            self._parameters.kp,
            self._parameters.kd,
            self._parameters.action_scale,
            self._model_indices,
        )
        self.default_target = JointTargetView(
            self.joint_contract.action, self._parameters.default_position, self._parameters.kp, self._parameters.kd
        )
        self.publish_output(
            self._target, self._parameters.kp, self._parameters.kd, estimated_velocity=self._estimated_velocity
        )

    def reset(self, frame: InferenceFrame) -> None:
        if self._native_policy is None:
            raise RuntimeError("HumanoidGaitPolicyLiteIsaaclab is closed")
        joints = self.bind_joints(frame)
        if frame.command is None:
            raise ValueError("HumanoidGaitPolicyLiteIsaaclab requires frame.command")
        self._estimated_velocity.fill(0.0)
        np.copyto(self._command, frame.command, casting="unsafe")
        np.copyto(self._target, self._parameters.default_position)
        self._native_policy.reset(
            joints.position, joints.velocity, frame.quat_wxyz, frame.angular_velocity, self._command
        )
        self.publish_output(
            self._target, self._parameters.kp, self._parameters.kd, estimated_velocity=self._estimated_velocity
        )

    def step(
        self, frame: InferenceFrame, dt: float, *, advance: bool = True
    ) -> PolicyOutput:
        if self._native_policy is None:
            raise RuntimeError("HumanoidGaitPolicyLiteIsaaclab is closed")
        joints = self.bind_joints(frame)
        if frame.command is None:
            raise ValueError("HumanoidGaitPolicyLiteIsaaclab requires frame.command")
        self._native_policy.step_into(
            joints.position, joints.velocity, frame.quat_wxyz, frame.angular_velocity,
            frame.command, None, float(dt), bool(advance), bool(advance),
            self._target, self._estimated_velocity,
        )
        return self.output

    def close(self) -> None:
        self._native_policy = None


__all__ = ["HumanoidGaitPolicyLiteIsaaclab"]
