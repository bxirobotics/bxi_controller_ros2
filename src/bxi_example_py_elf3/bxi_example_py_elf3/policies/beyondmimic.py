"""Motion-tracking policies backed directly by the C++ PolicyKernel."""

from __future__ import annotations

import bxi_rt_native
import numpy as np

from .joints import ELF3_ISAAC_PARAMETERS, ELF3_POLICY_JOINTS

from bxi_example_py_elf3.framework.inference.api import InferenceFrame, PolicyOutput
from bxi_example_py_elf3.framework.inference.contract import PolicyJointContract
from bxi_example_py_elf3.framework.inference.model import ModelSpec
from bxi_example_py_elf3.framework.inference.policy import JointPolicy
from bxi_example_py_elf3.framework.inference.runtime import InferenceRuntime
from bxi_example_py_elf3.framework.joints import JointParameterSet
from bxi_example_py_elf3.framework.runtime.native_engine import (
    create_motion_kernel,
    resolve_native_model,
)


def _csv_floats(value: str) -> np.ndarray:
    return np.fromstring(value, sep=",", dtype=np.float32)


class _MotionPolicy(JointPolicy):
    """Thin metadata + .npz loader delegating all inference to C++ PolicyKernel."""

    joint_contract = PolicyJointContract(
        observation=ELF3_POLICY_JOINTS,
        action=ELF3_POLICY_JOINTS,
    )

    def __init__(
        self,
        motion_npz_path: str,
        model_onnx_path: str | ModelSpec,
        start_frame: int = 0,
        fixed_pos: bool = False,
        *,
        is_history_mode: bool,
        include_gravity: bool,
        gains_from_metadata: bool,
        reference_residual: bool,
        runtime: InferenceRuntime | None = None,
        backend: str = "auto",
    ) -> None:
        del runtime
        super().__init__()
        self.motion_npz_path = motion_npz_path
        self.fixed_pos = fixed_pos
        self._policy_name = "motion-history" if is_history_mode else "motion"

        with np.load(motion_npz_path) as motion:
            motion_quat = np.asarray(motion["body_quat_w"], dtype=np.float32)
            motion_pos = np.asarray(motion["joint_pos"], dtype=np.float32)
            motion_vel = np.asarray(motion["joint_vel"], dtype=np.float32)

        model_info = resolve_native_model(model_onnx_path, backend=backend)
        meta = model_info.metadata
        metadata_joint_names = tuple(name.strip() for name in meta["joint_names"].split(","))
        self.num_actions = len(metadata_joint_names)
        expected_layout = self.joint_contract.observation
        if metadata_joint_names != expected_layout.names:
            raise ValueError(f"model joint_names metadata does not match layout for {type(self).__name__}")
        if gains_from_metadata:
            kp, kd = _csv_floats(meta["joint_stiffness"]), _csv_floats(meta["joint_damping"])
        else:
            if expected_layout != ELF3_ISAAC_PARAMETERS.layout:
                raise ValueError("fixed gains do not match the model joint layout")
            kp, kd = ELF3_ISAAC_PARAMETERS.kp, ELF3_ISAAC_PARAMETERS.kd

        self._parameters = JointParameterSet.from_arrays(
            self.joint_contract.action,
            default_position=_csv_floats(meta["default_joint_pos"]),
            kp=kp, kd=kd, action_scale=_csv_floats(meta["action_scale"]),
        )
        self._start_frame = int(start_frame)
        self._end_frame = int(motion_pos.shape[0]) - 1
        self._frame = float(self._start_frame)
        self._requires_base_lin_vel = False

        window_offsets: list[int] = []
        observation_names: list[str] = []
        observation_history_lengths: list[int] = []
        if is_history_mode:
            offsets_arr = np.fromstring(
                meta.get("command_window_offsets", "-2,0,2,5,10"), sep=",", dtype=np.float32
            ).astype(np.int64)
            window_offsets = [int(v) for v in offsets_arr]
            observation_names = meta.get(
                "observation_names",
                "command,motion_anchor_ori_b,projected_gravity,base_ang_vel,joint_pos,joint_vel,actions",
            ).split(",")
            observation_history_lengths = [
                int(float(v)) for v in meta.get("observation_history_lengths", "1,1,10,10,10,10,10").split(",")
            ]
            if "motion_anchor_pos_b" in observation_names:
                raise ValueError("models requiring motion_anchor_pos_b are not supported")
            self._requires_base_lin_vel = "base_lin_vel" in observation_names
            obs_shape = model_info.input_shapes.get("obs")
            self.num_obs = int(obs_shape[1]) if isinstance(obs_shape, (list, tuple)) and len(obs_shape) > 1 else 0
        else:
            self.num_obs = 157 if include_gravity else 154

        self._target = self._target_buffer.position
        np.copyto(self._target, self._parameters.default_position)
        self._native_policy: bxi_rt_native.PolicyKernel | None = create_motion_kernel(
            model_info,
            is_history_mode=is_history_mode, include_gravity=include_gravity,
            reference_residual=reference_residual, fixed_pos=self.fixed_pos,
            start_frame=self._start_frame,
            default_pos=self._parameters.default_position, kp=self._parameters.kp,
            kd=self._parameters.kd, action_scale=self._parameters.action_scale,
            motion_quat_wxyz=motion_quat, motion_joint_pos=motion_pos, motion_joint_vel=motion_vel,
            window_offsets=window_offsets, observation_names=observation_names,
            observation_history_lengths=observation_history_lengths,
        )
        self.publish_output(self._target, self._parameters.kp, self._parameters.kd)

    def configure_range(self, start_frame=None, end_frame=None) -> None:
        if start_frame is not None:
            self._start_frame = int(start_frame)
        if end_frame is not None:
            self._end_frame = int(end_frame)
        if self._native_policy is not None:
            self._native_policy.configure_range(self._start_frame, self._end_frame)

    def reset(self, frame: InferenceFrame) -> None:
        if self._native_policy is None:
            raise RuntimeError(f"{type(self).__name__} is closed")
        joints = self.bind_joints(frame)
        self._frame = float(self._start_frame)
        np.copyto(self._target, self._parameters.default_position)
        self._native_policy.reset(
            joints.position, joints.velocity, frame.quat_wxyz, frame.angular_velocity, None
        )
        self.publish_output(self._target, self._parameters.kp, self._parameters.kd)

    def step(
        self, frame: InferenceFrame, dt: float, *, advance: bool = True, advance_motion: bool | None = None
    ) -> PolicyOutput:
        if self._native_policy is None:
            raise RuntimeError(f"{type(self).__name__} is closed")
        if advance_motion is None:
            advance_motion = advance
        if self._requires_base_lin_vel and frame.base_linear_velocity is None:
            raise ValueError("current model requires base_lin_vel_b")
        joints = self.bind_joints(frame)
        self._native_policy.step_into(
            joints.position, joints.velocity, frame.quat_wxyz, frame.angular_velocity,
            None, frame.base_linear_velocity, float(dt), bool(advance), bool(advance_motion),
            self._target, None,
        )
        if advance_motion:
            self.advance(dt)
        self._policy_output.completed = bool(self._native_policy.finished(0))
        return self.output

    def advance(self, dt: float) -> None:
        self._frame += 50.0 * dt

    def finished(self, trim: int = 0) -> bool:
        return False if self._native_policy is None else bool(self._native_policy.finished(int(trim)))

    def close(self) -> None:
        self._native_policy = None


class DanceMotionPolicyMjlab(_MotionPolicy):
    joint_contract = PolicyJointContract(observation=ELF3_POLICY_JOINTS, action=ELF3_POLICY_JOINTS)

    def __init__(self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs):
        super().__init__(
            motion_npz_path, model_onnx_path, start_frame, fixed_pos,
            is_history_mode=False, include_gravity=False, gains_from_metadata=True, reference_residual=False, **kwargs,
        )


class DanceMotionPolicyGravityMjlab(_MotionPolicy):
    joint_contract = PolicyJointContract(observation=ELF3_POLICY_JOINTS, action=ELF3_POLICY_JOINTS)

    def __init__(self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs):
        super().__init__(
            motion_npz_path, model_onnx_path, start_frame, fixed_pos,
            is_history_mode=False, include_gravity=True, gains_from_metadata=True, reference_residual=False, **kwargs,
        )


class DanceMotionPolicyGravityIsaaclab(_MotionPolicy):
    joint_contract = PolicyJointContract(observation=ELF3_ISAAC_PARAMETERS.layout, action=ELF3_ISAAC_PARAMETERS.layout)

    def __init__(self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs):
        super().__init__(
            motion_npz_path, model_onnx_path, start_frame, fixed_pos,
            is_history_mode=False, include_gravity=True, gains_from_metadata=False, reference_residual=False, **kwargs,
        )


class DanceMotionPolicyGravityIsaaclabV2(_MotionPolicy):
    joint_contract = PolicyJointContract(observation=ELF3_ISAAC_PARAMETERS.layout, action=ELF3_ISAAC_PARAMETERS.layout)

    def __init__(self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs):
        super().__init__(
            motion_npz_path, model_onnx_path, start_frame, fixed_pos,
            is_history_mode=True, include_gravity=True, gains_from_metadata=False, reference_residual=True, **kwargs,
        )


class DanceMotionPolicyGravityIsaaclabV3(_MotionPolicy):
    joint_contract = PolicyJointContract(observation=ELF3_ISAAC_PARAMETERS.layout, action=ELF3_ISAAC_PARAMETERS.layout)

    def __init__(self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs):
        super().__init__(
            motion_npz_path, model_onnx_path, start_frame, fixed_pos,
            is_history_mode=True, include_gravity=True, gains_from_metadata=False, reference_residual=False, **kwargs,
        )


__all__ = [
    "DanceMotionPolicyGravityIsaaclab",
    "DanceMotionPolicyGravityIsaaclabV2",
    "DanceMotionPolicyGravityIsaaclabV3",
    "DanceMotionPolicyGravityMjlab",
    "DanceMotionPolicyMjlab",
]
