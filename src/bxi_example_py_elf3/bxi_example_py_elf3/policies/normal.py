"""Normal locomotion policy backed directly by the C++ PolicyKernel."""

from __future__ import annotations

import ast

import bxi_rt_native
import numpy as np

from .joints import ELF3_POLICY_JOINTS

from bxi_example_py_elf3.framework.inference.api import InferenceFrame, PolicyOutput
from bxi_example_py_elf3.framework.inference.contract import PolicyJointContract
from bxi_example_py_elf3.framework.inference.model import ModelSpec
from bxi_example_py_elf3.framework.inference.policy import JointPolicy
from bxi_example_py_elf3.framework.inference.runtime import InferenceRuntime
from bxi_example_py_elf3.framework.joints import JointParameterSet
from bxi_example_py_elf3.framework.runtime.native_engine import (
    create_normal_kernel,
    resolve_native_model,
)


class NormalMotionPolicyMjlab(JointPolicy):
    """96D proprioceptive locomotion policy."""

    joint_contract = PolicyJointContract(
        observation=ELF3_POLICY_JOINTS,
        action=ELF3_POLICY_JOINTS,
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
        self._policy_name = "normal"
        model_info = resolve_native_model(model, backend=backend)
        metadata = model_info.metadata
        raw_names = metadata.get("joint_names")
        if not raw_names:
            raise ValueError("model metadata is missing required joint_names")
        names = tuple(name.strip() for name in raw_names.split(","))
        if names != self.joint_contract.observation.names:
            raise ValueError(
                "model joint_names metadata does not match the class-defined "
                "NormalMotionPolicyMjlab joint contract"
            )
        self._parameters = JointParameterSet.from_arrays(
            self.joint_contract.action,
            default_position=self._metadata_array(metadata, "default_joint_pos"),
            kp=self._metadata_array(metadata, "joint_stiffness"),
            kd=self._metadata_array(metadata, "joint_damping"),
            action_scale=self._metadata_array(metadata, "action_scale"),
        )
        self._target = self._target_buffer.position
        np.copyto(self._target, self._parameters.default_position)
        self._native_policy: bxi_rt_native.PolicyKernel | None = create_normal_kernel(
            model_info,
            self._parameters.default_position,
            self._parameters.kp,
            self._parameters.kd,
            self._parameters.action_scale,
        )
        self.publish_output(self._target, self._parameters.kp, self._parameters.kd)

    @staticmethod
    def _metadata_array(metadata: dict[str, str], key: str) -> np.ndarray:
        return np.asarray(ast.literal_eval(metadata[key]), dtype=np.float32)

    def reset(self, frame: InferenceFrame) -> None:
        if self._native_policy is None:
            raise RuntimeError("NormalMotionPolicyMjlab is closed")
        joints = self.bind_joints(frame)
        np.copyto(self._target, self._parameters.default_position)
        self._native_policy.reset(
            joints.position, joints.velocity, frame.quat_wxyz, frame.angular_velocity, frame.command
        )
        self.publish_output(self._target, self._parameters.kp, self._parameters.kd)

    def step(
        self, frame: InferenceFrame, dt: float, *, advance: bool = True
    ) -> PolicyOutput:
        if self._native_policy is None:
            raise RuntimeError("NormalMotionPolicyMjlab is closed")
        joints = self.bind_joints(frame)
        command = frame.command
        if command is None:
            raise ValueError("NormalMotionPolicyMjlab requires frame.command")
        self._native_policy.step_into(
            joints.position, joints.velocity, frame.quat_wxyz, frame.angular_velocity,
            command, None, float(dt), bool(advance), bool(advance), self._target, None,
        )
        return self.output

    def close(self) -> None:
        self._native_policy = None


__all__ = ["NormalMotionPolicyMjlab"]
