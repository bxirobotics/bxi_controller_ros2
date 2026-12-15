"""Motion-tracking policies built on shared backend and history primitives."""

from __future__ import annotations

import math

import numpy as np

from bxi_example_py_elf3.framework.mod_api.geometry import (
    get_gravity_orientation,
)
from .joints import (
    ELF3_ISAAC_PARAMETERS,
    ELF3_POLICY_JOINTS,
)

from bxi_example_py_elf3.framework.inference.api import InferenceFrame, PolicyOutput
from bxi_example_py_elf3.framework.inference.contract import PolicyJointContract
from bxi_example_py_elf3.framework.inference.history import HistoryBuffer
from bxi_example_py_elf3.framework.inference.model import ModelSpec
from bxi_example_py_elf3.framework.inference.policy import JointPolicy
from bxi_example_py_elf3.framework.inference.runtime import (
    InferenceRuntime,
    default_runtime,
)
from bxi_example_py_elf3.framework.joints import JointParameterSet
from bxi_example_py_elf3.framework.runtime.native_engine import NativePolicyHandle


def _csv_floats(value: str) -> np.ndarray:
    return np.fromstring(value, sep=",", dtype=np.float32)


class _MotionGeometry:
    init_to_world: np.ndarray

    def compute_init_to_world(self, robot_quat, motion_quat):
        mw, mx, my, mz = motion_quat
        rw, rx, ry, rz = robot_quat
        yaw_motion = math.atan2(2.0 * (mw * mz + mx * my), 1.0 - 2.0 * (my * my + mz * mz))
        yaw_robot = math.atan2(2.0 * (rw * rz + rx * ry), 1.0 - 2.0 * (ry * ry + rz * rz))
        half = 0.5 * (yaw_robot - yaw_motion)
        target = getattr(self, "init_to_world", None)
        if target is None or target.shape != (4,):
            target = np.empty(4, dtype=np.float64)
            self.init_to_world = target
        target[0] = math.cos(half)
        target[1] = 0.0
        target[2] = 0.0
        target[3] = math.sin(half)

    def compute_relmatrix(self, robot_quat, motion_quat, out=None):
        iw, ix, iy, iz = self.init_to_world
        mw, mx, my, mz = motion_quat
        # q_tmp = init_to_world ⊗ motion_quat (ix == iy == 0)
        tw = iw * mw - iz * mz
        tx = iw * mx - iz * my
        ty = iw * my + iz * mx
        tz = iw * mz + iz * mw

        rw, rx, ry, rz = robot_quat
        # rel_quat = conj(robot_quat) ⊗ q_tmp
        w = rw * tw + rx * tx + ry * ty + rz * tz
        x = rw * tx - rx * tw - ry * tz + rz * ty
        y = rw * ty + rx * tz - ry * tw - rz * tx
        z = rw * tz - rx * ty + ry * tx - rz * tw

        inv_norm = 1.0 / max(math.sqrt(w * w + x * x + y * y + z * z), 1e-8)
        w *= inv_norm
        x *= inv_norm
        y *= inv_norm
        z *= inv_norm

        r00 = 1.0 - 2.0 * (y * y + z * z)
        r01 = 2.0 * (x * y - z * w)
        r10 = 2.0 * (x * y + z * w)
        r11 = 1.0 - 2.0 * (x * x + z * z)
        r20 = 2.0 * (x * z - y * w)
        r21 = 2.0 * (y * z + x * w)
        if out is not None:
            out[0] = r00
            out[1] = r01
            out[2] = r10
            out[3] = r11
            out[4] = r20
            out[5] = r21
            return out
        return np.array((r00, r01, r10, r11, r20, r21), dtype=np.float32)


class _LegacyMotionPolicy(_MotionGeometry, JointPolicy):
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
        include_gravity: bool,
        gains_from_metadata: bool,
        runtime: InferenceRuntime | None = None,
        backend: str = "auto",
    ) -> None:
        JointPolicy.__init__(self)
        self.motion_npz_path = motion_npz_path
        self.fixed_pos = fixed_pos
        self._alignment_samples = 0
        self._include_gravity = include_gravity
        self.num_obs = 157 if include_gravity else 154
        self._runtime = runtime or default_runtime()
        self._policy_name = "motion"

        self.motion = np.load(motion_npz_path)
        self._motion_position = self.motion["body_pos_w"]
        self.motionquat = self.motion["body_quat_w"]
        self.motioninputpos = self.motion["joint_pos"]
        self.motioninputvel = self.motion["joint_vel"]

        spec = (
            model_onnx_path
            if isinstance(model_onnx_path, ModelSpec)
            else ModelSpec.portable_onnx(
                model_onnx_path,
                input_names=("obs", "time_step"),
                output_names=("actions",),
            )
        )
        self._backend = self._runtime.open_backend(spec, backend=backend)
        meta = dict(self._backend.metadata)

        metadata_joint_names = tuple(
            name.strip() for name in meta["joint_names"].split(",")
        )
        self.num_actions = len(metadata_joint_names)
        expected_model_layout = self.joint_contract.observation
        if metadata_joint_names != expected_model_layout.names:
            raise ValueError(
                "model joint_names metadata does not match the class-defined "
                f"layout for {type(self).__name__}"
            )
        if gains_from_metadata:
            kp = _csv_floats(meta["joint_stiffness"])
            kd = _csv_floats(meta["joint_damping"])
        else:
            if expected_model_layout != ELF3_ISAAC_PARAMETERS.layout:
                raise ValueError("fixed gains do not match the model joint layout")
            kp = ELF3_ISAAC_PARAMETERS.kp
            kd = ELF3_ISAAC_PARAMETERS.kd
        self._parameters = JointParameterSet.from_arrays(
            expected_model_layout,
            default_position=_csv_floats(meta["default_joint_pos"]),
            kp=kp,
            kd=kd,
            action_scale=_csv_floats(meta["action_scale"]),
        )

        self._start_frame = int(start_frame)
        self._end_frame = self._motion_position.shape[0] - 1
        self._frame = float(self._start_frame)
        self._obs = np.zeros(self.num_obs, dtype=np.float32)
        self._input = self._obs.reshape(1, -1)
        self._time_input = np.zeros((1, 1), dtype=np.float32)
        self._inputs = {"obs": self._input, "time_step": self._time_input}
        self._action = np.zeros(self.num_actions, dtype=np.float32)
        self._previous_action = np.zeros(self.num_actions, dtype=np.float32)
        self._alignment_checkpoint = np.empty(4, dtype=np.float64)
        self._target = self._target_buffer.position
        np.copyto(self._target, self._parameters.default_position)
        self._joint_delta = np.empty(self.num_actions, dtype=np.float32)
        self._scaled_action = np.empty(self.num_actions, dtype=np.float32)
        self._native_policy = NativePolicyHandle.try_create_motion(
            self._backend,
            spec,
            is_history_mode=False,
            include_gravity=self._include_gravity,
            reference_residual=False,
            fixed_pos=self.fixed_pos,
            start_frame=self._start_frame,
            default_pos=self._parameters.default_position,
            kp=self._parameters.kp,
            kd=self._parameters.kd,
            action_scale=self._parameters.action_scale,
            motion_quat_wxyz=self.motionquat,
            motion_joint_pos=self.motioninputpos,
            motion_joint_vel=self.motioninputvel,
        )
        if self._native_policy is not None:
            self._backend.close()
        self.publish_output(
            self._target,
            self._parameters.kp,
            self._parameters.kd,
        )

    def step(
        self,
        frame: InferenceFrame,
        dt: float,
        *,
        advance: bool = True,
    ) -> PolicyOutput:
        alignment_samples = self._alignment_samples
        if not advance and alignment_samples:
            np.copyto(self._alignment_checkpoint, self.init_to_world)
        joints = self.bind_joints(frame)
        if self._native_policy is not None:
            self._native_policy.step_into(
                joints.position,
                joints.velocity,
                frame.quat_wxyz,
                frame.angular_velocity,
                None,
                None,
                dt,
                advance=advance,
                advance_motion=advance,
                out_target_pos=self._target,
            )
            if advance:
                self.advance(dt)
            self._policy_output.completed = self._native_policy.finished()
            return self.output
        self._build_input(
            joints.position,
            joints.velocity,
            frame.quat_wxyz,
            frame.angular_velocity,
        )
        self._time_input[0, 0] = int(math.floor(self._frame + 1e-9))
        raw = self._backend.run(self._inputs)["actions"]
        np.copyto(self._action, np.asarray(raw).reshape(-1))
        if advance:
            np.copyto(self._previous_action, self._action)

        np.multiply(
            self._action,
            self._parameters.action_scale,
            out=self._scaled_action,
        )
        np.add(
            self._parameters.default_position,
            self._scaled_action,
            out=self._target,
        )
        if advance:
            self.advance(dt)
        else:
            self._alignment_samples = alignment_samples
            if alignment_samples:
                np.copyto(self.init_to_world, self._alignment_checkpoint)
        self._policy_output.completed = self.finished()
        return self.output

    def _build_input(self, q, dq, quat, omega):
        t = min(int(math.floor(self._frame + 1e-9)), self.motioninputpos.shape[0] - 1)
        motion_quat = self.motionquat[t, 0, :]
        if self.fixed_pos:
            if self._alignment_samples < 2:
                self._alignment_samples += 1
                self.compute_init_to_world(quat, motion_quat)
        else:
            self.compute_init_to_world(quat, motion_quat)

        obs = self._obs
        obs[0:29] = self.motioninputpos[t]
        obs[29:58] = self.motioninputvel[t]
        offset = 58
        self.compute_relmatrix(quat, motion_quat, out=obs[offset : offset + 6])
        offset += 6
        if self._include_gravity:
            get_gravity_orientation(quat, out=obs[offset : offset + 3])
            offset += 3
        obs[offset : offset + 3] = omega
        offset += 3

        np.subtract(
            q,
            self._parameters.default_position,
            out=obs[offset : offset + 29],
        )
        offset += 29
        obs[offset : offset + 29] = dq
        offset += 29
        obs[offset : offset + 29] = self._previous_action

    def configure_range(self, start_frame=None, end_frame=None) -> None:
        if start_frame is not None:
            self._start_frame = int(start_frame)
        if end_frame is not None:
            self._end_frame = int(end_frame)
        if self._native_policy is not None:
            self._native_policy.configure_range(self._start_frame, self._end_frame)

    def reset(self, frame: InferenceFrame) -> None:
        joints = self.bind_joints(frame)
        self._frame = float(self._start_frame)
        self._alignment_samples = 0
        self._action.fill(0.0)
        self._previous_action.fill(0.0)
        np.copyto(self._target, self._parameters.default_position)
        if self._native_policy is not None:
            self._native_policy.reset(
                joints.position,
                joints.velocity,
                frame.quat_wxyz,
                frame.angular_velocity,
                None,
            )
        self.publish_output(
            self._target,
            self._parameters.kp,
            self._parameters.kd,
        )

    def advance(self, dt: float) -> None:
        self._frame += 50.0 * dt

    def finished(self, trim: int = 0) -> bool:
        if self._native_policy is not None:
            return self._native_policy.finished(trim)
        return self._frame > (self._end_frame - trim) + 1e-9

    def close(self):
        if self._native_policy is not None:
            self._native_policy.close()
            self._native_policy = None
        self._backend.close()
        self.motion.close()


class DanceMotionPolicyMjlab(_LegacyMotionPolicy):
    joint_contract = PolicyJointContract(
        observation=ELF3_POLICY_JOINTS,
        action=ELF3_POLICY_JOINTS,
    )

    def __init__(
        self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs
    ):
        super().__init__(
            motion_npz_path,
            model_onnx_path,
            start_frame,
            fixed_pos,
            include_gravity=False,
            gains_from_metadata=True,
            **kwargs,
        )


class DanceMotionPolicyGravityMjlab(_LegacyMotionPolicy):
    joint_contract = PolicyJointContract(
        observation=ELF3_POLICY_JOINTS,
        action=ELF3_POLICY_JOINTS,
    )

    def __init__(
        self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs
    ):
        super().__init__(
            motion_npz_path,
            model_onnx_path,
            start_frame,
            fixed_pos,
            include_gravity=True,
            gains_from_metadata=True,
            **kwargs,
        )


class DanceMotionPolicyGravityIsaaclab(_LegacyMotionPolicy):
    joint_contract = PolicyJointContract(
        observation=ELF3_ISAAC_PARAMETERS.layout,
        action=ELF3_ISAAC_PARAMETERS.layout,
    )

    def __init__(
        self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs
    ):
        super().__init__(
            motion_npz_path,
            model_onnx_path,
            start_frame,
            fixed_pos,
            include_gravity=True,
            gains_from_metadata=False,
            **kwargs,
        )


class _HistoryMotionPolicy(_MotionGeometry, JointPolicy):
    joint_contract = PolicyJointContract(
        observation=ELF3_ISAAC_PARAMETERS.layout,
        action=ELF3_ISAAC_PARAMETERS.layout,
    )

    def __init__(
        self,
        motion_npz_path: str,
        model_onnx_path: str | ModelSpec,
        start_frame: int = 0,
        fixed_pos: bool = False,
        *,
        reference_residual: bool,
        runtime: InferenceRuntime | None = None,
        backend: str = "auto",
    ) -> None:
        JointPolicy.__init__(self)
        self.motion_npz_path = motion_npz_path
        self.fixed_pos = fixed_pos
        self._alignment_samples = 0
        self._reference_residual = reference_residual
        self._runtime = runtime or default_runtime()
        self._policy_name = "motion-history"
        self.motion = np.load(motion_npz_path)
        self._motion_position = self.motion["body_pos_w"]
        self.motionquat = self.motion["body_quat_w"]
        self.motioninputpos = self.motion["joint_pos"]
        self.motioninputvel = self.motion["joint_vel"]

        logical_outputs = (
            ("actions", "joint_pos")
            if reference_residual
            else ("actions",)
        )
        spec = (
            model_onnx_path
            if isinstance(model_onnx_path, ModelSpec)
            else ModelSpec.portable_onnx(
                model_onnx_path,
                input_names=("obs", "time_step"),
                output_names=logical_outputs,
                # The framework preserves the complete logical ONNX contract
                # and routes this compiler-compatible output subset to RKNN.
                rknn_output_names=("actions",),
            )
        )
        self._backend = self._runtime.open_backend(spec, backend=backend)
        meta = dict(self._backend.metadata)
        metadata_joint_names = tuple(
            name.strip() for name in meta["joint_names"].split(",")
        )
        self.num_actions = len(metadata_joint_names)
        if metadata_joint_names != self.joint_contract.observation.names:
            raise ValueError(
                "model joint_names metadata does not match the class-defined "
                f"layout for {type(self).__name__}"
            )
        self._parameters = JointParameterSet.from_arrays(
            self.joint_contract.action,
            default_position=_csv_floats(meta["default_joint_pos"]),
            kp=ELF3_ISAAC_PARAMETERS.kp,
            kd=ELF3_ISAAC_PARAMETERS.kd,
            action_scale=_csv_floats(meta["action_scale"]),
        )
        self.command_window_offsets = np.fromstring(
            meta.get("command_window_offsets", "-2,0,2,5,10"), sep=",", dtype=np.float32
        ).astype(np.int64)
        self.observation_names = meta.get(
            "observation_names",
            "command,motion_anchor_ori_b,projected_gravity,base_ang_vel,joint_pos,joint_vel,actions",
        ).split(",")
        self.observation_history_lengths = [
            int(float(value))
            for value in meta.get(
                "observation_history_lengths", "1,1,10,10,10,10,10"
            ).split(",")
        ]

        self._start_frame = int(start_frame)
        self._end_frame = self.motioninputpos.shape[0] - 1
        self._frame = float(self._start_frame)
        self.num_obs = int(self._backend.input_shape("obs")[1])
        self._obs = np.zeros(self.num_obs, dtype=np.float32)
        self._input = self._obs.reshape(1, -1)
        self._time_input = np.zeros((1, 1), dtype=np.float32)
        self._inputs = {"obs": self._input, "time_step": self._time_input}
        self._action = np.zeros(self.num_actions, dtype=np.float32)
        self._previous_action = np.zeros(self.num_actions, dtype=np.float32)
        self._alignment_checkpoint = np.empty(4, dtype=np.float64)
        self._target = self._target_buffer.position
        np.copyto(self._target, self._parameters.default_position)
        self._scaled_action = np.empty(self.num_actions, dtype=np.float32)
        self._joint_delta = np.empty(self.num_actions, dtype=np.float32)

        feature_dims = {
            "command": int(self.command_window_offsets.size * self.num_actions * 2),
            "motion_anchor_ori_b": 6,
            "projected_gravity": 3,
            "base_ang_vel": 3,
            "base_lin_vel": 3,
            "joint_pos": self.num_actions,
            "joint_vel": self.num_actions,
            "actions": self.num_actions,
        }
        if "motion_anchor_pos_b" in self.observation_names:
            raise ValueError("models requiring motion_anchor_pos_b are not supported")
        self.history_buffers: dict[str, HistoryBuffer] = {}
        self._feature_slices: dict[str, slice] = {}
        self._feature_values: dict[str, np.ndarray] = {}
        offset = 0
        for name, history_length in zip(
            self.observation_names, self.observation_history_lengths
        ):
            dim = feature_dims[name]
            width = dim * history_length
            feature_slice = slice(offset, offset + width)
            self._feature_slices[name] = feature_slice
            if history_length > 1:
                self._feature_values[name] = np.empty(dim, dtype=np.float32)
                self.history_buffers[name] = HistoryBuffer(history_length, (dim,))
            else:
                self._feature_values[name] = self._obs[feature_slice]
            offset += width
        if offset != self.num_obs:
            raise ValueError(f"obs dim mismatch: layout={offset}, model={self.num_obs}")
        self._native_policy = NativePolicyHandle.try_create_motion(
            self._backend,
            spec,
            is_history_mode=True,
            include_gravity=True,
            reference_residual=self._reference_residual,
            fixed_pos=self.fixed_pos,
            start_frame=self._start_frame,
            default_pos=self._parameters.default_position,
            kp=self._parameters.kp,
            kd=self._parameters.kd,
            action_scale=self._parameters.action_scale,
            motion_quat_wxyz=self.motionquat,
            motion_joint_pos=self.motioninputpos,
            motion_joint_vel=self.motioninputvel,
            window_offsets=[int(v) for v in self.command_window_offsets],
            observation_names=self.observation_names,
            observation_history_lengths=self.observation_history_lengths,
        )
        if self._native_policy is not None:
            self._backend.close()
        self.publish_output(
            self._target,
            self._parameters.kp,
            self._parameters.kd,
        )

    def step(
        self,
        frame: InferenceFrame,
        dt: float,
        *,
        advance: bool = True,
        advance_motion: bool | None = None,
    ) -> PolicyOutput:
        """Infer while optionally freezing only the motion reference cursor."""

        if advance_motion is None:
            advance_motion = advance
        alignment_samples = self._alignment_samples
        if not advance and alignment_samples:
            np.copyto(self._alignment_checkpoint, self.init_to_world)
        joints = self.bind_joints(frame)
        if self._native_policy is not None:
            if "base_lin_vel" in self._feature_values and frame.base_linear_velocity is None:
                raise ValueError("current model requires base_lin_vel_b")
            self._native_policy.step_into(
                joints.position,
                joints.velocity,
                frame.quat_wxyz,
                frame.angular_velocity,
                None,
                frame.base_linear_velocity,
                dt,
                advance=advance,
                advance_motion=bool(advance_motion),
                out_target_pos=self._target,
            )
            if advance_motion:
                self.advance(dt)
            self._policy_output.completed = self._native_policy.finished()
            return self.output
        self._build_input(
            joints.position,
            joints.velocity,
            frame.quat_wxyz,
            frame.angular_velocity,
            frame.base_linear_velocity,
            frame.world_position,
            advance_history=advance,
        )
        self._time_input[0, 0] = int(math.floor(self._frame + 1e-9))
        outputs = self._backend.run(self._inputs)
        np.copyto(self._action, np.asarray(outputs["actions"]).reshape(-1))
        if advance:
            np.copyto(self._previous_action, self._action)
        np.multiply(
            self._action,
            self._parameters.action_scale,
            out=self._scaled_action,
        )
        if self._reference_residual:
            reference = np.asarray(outputs["joint_pos"]).reshape(-1)
            np.add(reference, self._scaled_action, out=self._target)
        else:
            np.add(
                self._parameters.default_position,
                self._scaled_action,
                out=self._target,
            )
        if advance_motion:
            self.advance(dt)
        elif not advance:
            self._alignment_samples = alignment_samples
            if alignment_samples:
                np.copyto(self.init_to_world, self._alignment_checkpoint)
        self._policy_output.completed = self.finished()
        return self.output

    def _build_input(
        self,
        q,
        dq,
        quat,
        omega,
        base_lin_vel_b=None,
        robot_pos_w=None,
        *,
        advance_history: bool,
    ):
        t = min(int(math.floor(self._frame + 1e-9)), self._end_frame)
        motion_quat = self.motionquat[t, 0, :]
        if self.fixed_pos:
            if self._alignment_samples < 2:
                self._alignment_samples += 1
                self.compute_init_to_world(quat, motion_quat)
        else:
            self.compute_init_to_world(quat, motion_quat)

        values = self._feature_values
        self._build_command_window_into(t, values["command"])
        self.compute_relmatrix(quat, motion_quat, out=values["motion_anchor_ori_b"])
        get_gravity_orientation(quat, out=values["projected_gravity"])
        values["base_ang_vel"][:] = omega
        np.subtract(
            q,
            self._parameters.default_position,
            out=values["joint_pos"],
        )
        values["joint_vel"][:] = dq
        values["actions"][:] = self._previous_action
        if "base_lin_vel" in values:
            if base_lin_vel_b is None:
                raise ValueError("current model requires base_lin_vel_b")
            values["base_lin_vel"][:] = base_lin_vel_b

        for name, history_length in zip(
            self.observation_names, self.observation_history_lengths
        ):
            if history_length == 1:
                continue
            target = self._obs[self._feature_slices[name]]
            value = values[name]
            history = self.history_buffers[name]
            if not history.initialized:
                if advance_history:
                    history.fill(value)
                    history.write_into(target)
                else:
                    target.reshape((history_length, *value.shape))[...] = value
            elif advance_history:
                history.append(value)
                history.write_into(target)
            else:
                history.preview_append_into(value, target)

    def _build_command_window_into(self, timestep: int, output: np.ndarray):
        offset = 0
        for frame_offset in self.command_window_offsets:
            frame = min(max(timestep + int(frame_offset), 0), self._end_frame)
            output[offset : offset + self.num_actions] = self.motioninputpos[frame]
            offset += self.num_actions
            output[offset : offset + self.num_actions] = self.motioninputvel[frame]
            offset += self.num_actions

    def configure_range(self, start_frame=None, end_frame=None) -> None:
        if start_frame is not None:
            self._start_frame = int(start_frame)
        if end_frame is not None:
            self._end_frame = int(end_frame)
        if self._native_policy is not None:
            self._native_policy.configure_range(self._start_frame, self._end_frame)

    def reset(self, frame: InferenceFrame) -> None:
        joints = self.bind_joints(frame)
        self._frame = float(self._start_frame)
        self._alignment_samples = 0
        self._action.fill(0.0)
        self._previous_action.fill(0.0)
        np.copyto(self._target, self._parameters.default_position)
        for history in self.history_buffers.values():
            history.clear()
        if self._native_policy is not None:
            self._native_policy.reset(
                joints.position,
                joints.velocity,
                frame.quat_wxyz,
                frame.angular_velocity,
                None,
            )
        self.publish_output(
            self._target,
            self._parameters.kp,
            self._parameters.kd,
        )

    def advance(self, dt: float) -> None:
        self._frame += 50.0 * dt

    def finished(self, trim: int = 0) -> bool:
        if self._native_policy is not None:
            return self._native_policy.finished(trim)
        return self._frame > (self._end_frame - trim) + 1e-9

    def close(self):
        if self._native_policy is not None:
            self._native_policy.close()
            self._native_policy = None
        self._backend.close()
        self.motion.close()


class DanceMotionPolicyGravityIsaaclabV2(_HistoryMotionPolicy):
    def __init__(
        self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs
    ):
        super().__init__(
            motion_npz_path,
            model_onnx_path,
            start_frame,
            fixed_pos,
            reference_residual=True,
            **kwargs,
        )


class DanceMotionPolicyGravityIsaaclabV3(_HistoryMotionPolicy):
    def __init__(
        self, motion_npz_path, model_onnx_path, start_frame=0, fixed_pos=False, **kwargs
    ):
        super().__init__(
            motion_npz_path,
            model_onnx_path,
            start_frame,
            fixed_pos,
            reference_residual=False,
            **kwargs,
        )


__all__ = [
    "DanceMotionPolicyGravityIsaaclab",
    "DanceMotionPolicyGravityIsaaclabV2",
    "DanceMotionPolicyGravityIsaaclabV3",
    "DanceMotionPolicyGravityMjlab",
    "DanceMotionPolicyMjlab",
]
