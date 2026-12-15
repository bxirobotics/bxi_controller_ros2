"""Functional end-to-end tests for ELF3 policies using deterministic backends."""

from __future__ import annotations

from collections.abc import Mapping
import math
from pathlib import Path

import numpy as np
import pytest

from bxi_example_py_elf3.elf3.model import ELF3_BODY_JOINTS, ELF3_RESET_JOINTS
from bxi_example_py_elf3.framework.inference.api import InferenceFrame
from bxi_example_py_elf3.framework.inference.backends.base import (
    BackendAvailability,
    BackendFactory,
    InferenceBackend,
)
from bxi_example_py_elf3.framework.inference.model import ModelArtifact, ModelSpec
from bxi_example_py_elf3.framework.inference.runtime import (
    BackendRegistry,
    InferenceRuntime,
    RuntimeOptions,
)
from bxi_example_py_elf3.framework.joints import JointLayout, JointStateBuffer
from bxi_example_py_elf3.policies import (
    DanceMotionPolicyGravityIsaaclab,
    DanceMotionPolicyGravityIsaaclabV2,
    DanceMotionPolicyGravityIsaaclabV3,
    DanceMotionPolicyGravityMjlab,
    DanceMotionPolicyMjlab,
    ELF3_ISAAC_JOINTS,
    ELF3_ISAAC_PARAMETERS,
    ELF3_LOWER_BODY_JOINTS,
    ELF3_POLICY_JOINTS,
    HumanoidGaitPolicyLiteIsaaclab,
    NormalMotionPolicyMjlab,
)


@pytest.fixture(autouse=True)
def _synthetic_model_descriptions(monkeypatch: pytest.MonkeyPatch) -> None:
    # The deterministic backend supplies tensor shapes and metadata. Its
    # paths are logical names, even when the optional onnx parser is installed.
    monkeypatch.setattr(
        "bxi_example_py_elf3.framework.inference.model._load_onnx_for_inspection",
        lambda path: None,
    )


class _ComputableBackend(InferenceBackend):
    """Deterministic backend that records inputs and evaluates a real numpy function."""

    def __init__(
        self,
        *,
        input_shapes: Mapping[str, tuple[object, ...]],
        output_shapes: Mapping[str, tuple[object, ...]],
        compute,
        metadata: Mapping[str, str] | None = None,
    ) -> None:
        self.backend_name = "onnxruntime"
        self.input_names = tuple(input_shapes.keys())
        self.output_names = tuple(output_shapes.keys())
        self._input_shapes = dict(input_shapes)
        self._output_shapes = dict(output_shapes)
        self._compute = compute
        self._metadata = dict(metadata or {})
        self.calls: list[dict[str, np.ndarray]] = []
        self.closed = False

    @property
    def metadata(self) -> Mapping[str, str]:
        return self._metadata

    def input_shape(self, name: str) -> tuple[object, ...]:
        return self._input_shapes[name]

    def output_shape(self, name: str) -> tuple[object, ...]:
        return self._output_shapes[name]

    def run(self, inputs: Mapping[str, np.ndarray]) -> Mapping[str, np.ndarray]:
        snapshot = {k: np.array(v, copy=True) for k, v in inputs.items()}
        self.calls.append(snapshot)
        return self._compute(snapshot)

    def close(self) -> None:
        self.closed = True


class _SingleBackendFactory(BackendFactory):
    backend_name = "onnxruntime"

    def __init__(self, backend: _ComputableBackend) -> None:
        self._backend = backend

    def availability(self, artifact: ModelArtifact) -> BackendAvailability:
        del artifact
        return BackendAvailability(True, "ready")

    def open(self, artifact: ModelArtifact, spec: ModelSpec) -> InferenceBackend:
        del artifact, spec
        return self._backend


def _make_runtime(backend: _ComputableBackend, *, warmup_runs: int = 1) -> InferenceRuntime:
    return InferenceRuntime(
        registry=BackendRegistry((_SingleBackendFactory(backend),)),
        options=RuntimeOptions(
            backend="onnxruntime",
            warmup_runs=warmup_runs,
            warn_on_fallback=False,
        ),
    )


def _make_frame(
    layout: JointLayout,
    *,
    position_by_name: Mapping[str, float] | None = None,
    velocity_by_name: Mapping[str, float] | None = None,
    quat_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
    angular_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0),
    command: tuple[float, float, float] | None = (0.0, 0.0, 0.0),
    base_linear_velocity: tuple[float, float, float] | None = None,
) -> InferenceFrame:
    buf = JointStateBuffer(layout)
    if position_by_name:
        for name, val in position_by_name.items():
            if name in layout.names:
                buf.position[layout.index(name)] = val
    if velocity_by_name:
        for name, val in velocity_by_name.items():
            if name in layout.names:
                buf.velocity[layout.index(name)] = val
    return InferenceFrame(
        joints=buf.view,
        quat_wxyz=np.array(quat_wxyz, dtype=np.float32),
        angular_velocity=np.array(angular_velocity, dtype=np.float32),
        command=None if command is None else np.array(command, dtype=np.float32),
        base_linear_velocity=(
            None
            if base_linear_velocity is None
            else np.array(base_linear_velocity, dtype=np.float32)
        ),
    )


def _quat_from_axis_angle(axis: str, angle_rad: float) -> tuple[float, float, float, float]:
    c = math.cos(angle_rad / 2.0)
    s = math.sin(angle_rad / 2.0)
    if axis == "x":
        return (c, s, 0.0, 0.0)
    if axis == "y":
        return (c, 0.0, s, 0.0)
    if axis == "z":
        return (c, 0.0, 0.0, s)
    raise ValueError(axis)


def _normal_metadata(
    joint_names: tuple[str, ...] = ELF3_POLICY_JOINTS.names,
    *,
    default_pos: np.ndarray | None = None,
    kp: np.ndarray | None = None,
    kd: np.ndarray | None = None,
    action_scale: np.ndarray | None = None,
) -> dict[str, str]:
    n = len(joint_names)
    dpos = np.linspace(-0.2, 0.2, n, dtype=np.float32) if default_pos is None else default_pos
    kp_arr = np.linspace(20.0, 80.0, n, dtype=np.float32) if kp is None else kp
    kd_arr = np.linspace(1.0, 4.0, n, dtype=np.float32) if kd is None else kd
    scale = np.linspace(0.1, 0.4, n, dtype=np.float32) if action_scale is None else action_scale
    return {
        "joint_names": ",".join(joint_names),
        "default_joint_pos": repr(dpos.tolist()),
        "joint_stiffness": repr(kp_arr.tolist()),
        "joint_damping": repr(kd_arr.tolist()),
        "action_scale": repr(scale.tolist()),
    }


def _csv_metadata(
    joint_names: tuple[str, ...],
    *,
    default_pos: np.ndarray | None = None,
    kp: np.ndarray | None = None,
    kd: np.ndarray | None = None,
    action_scale: np.ndarray | None = None,
    extra: Mapping[str, str] | None = None,
) -> dict[str, str]:
    n = len(joint_names)
    dpos = np.linspace(-0.15, 0.15, n, dtype=np.float32) if default_pos is None else default_pos
    kp_arr = np.linspace(30.0, 90.0, n, dtype=np.float32) if kp is None else kp
    kd_arr = np.linspace(1.5, 4.5, n, dtype=np.float32) if kd is None else kd
    scale = np.linspace(0.15, 0.35, n, dtype=np.float32) if action_scale is None else action_scale
    meta = {
        "joint_names": ",".join(joint_names),
        "default_joint_pos": ",".join(f"{float(v):.8g}" for v in dpos),
        "joint_stiffness": ",".join(f"{float(v):.8g}" for v in kp_arr),
        "joint_damping": ",".join(f"{float(v):.8g}" for v in kd_arr),
        "action_scale": ",".join(f"{float(v):.8g}" for v in scale),
    }
    if extra:
        meta.update(extra)
    return meta


def _write_motion_npz(path: Path, num_frames: int = 8) -> Path:
    joint_pos = np.zeros((num_frames, 29), dtype=np.float32)
    joint_vel = np.zeros((num_frames, 29), dtype=np.float32)
    body_pos_w = np.zeros((num_frames, 1, 3), dtype=np.float32)
    body_quat_w = np.zeros((num_frames, 1, 4), dtype=np.float32)
    for t in range(num_frames):
        joint_pos[t] = (t + 1) * 0.1 + np.arange(29, dtype=np.float32) * 0.01
        joint_vel[t] = -(t + 1) * 0.05 - np.arange(29, dtype=np.float32) * 0.002
        body_pos_w[t, 0] = [0.1 * t, 0.0, 0.9]
        body_quat_w[t, 0] = _quat_from_axis_angle("z", 0.0)
    np.savez(
        path,
        body_pos_w=body_pos_w,
        body_quat_w=body_quat_w,
        joint_pos=joint_pos,
        joint_vel=joint_vel,
    )
    return path


# ---------------------------------------------------------------------------
# 1. policies/joints.py & __init__.py
# ---------------------------------------------------------------------------


def test_policy_joint_layouts_and_isaac_parameters_invariants() -> None:
    assert ELF3_POLICY_JOINTS is ELF3_BODY_JOINTS
    assert ELF3_POLICY_JOINTS.dof_num == 29
    assert ELF3_LOWER_BODY_JOINTS.dof_num == 15
    assert ELF3_LOWER_BODY_JOINTS.names == ELF3_POLICY_JOINTS.names[:15]

    assert ELF3_ISAAC_JOINTS.dof_num == 29
    assert set(ELF3_ISAAC_JOINTS.names) == set(ELF3_POLICY_JOINTS.names)
    assert ELF3_ISAAC_JOINTS.names != ELF3_POLICY_JOINTS.names
    assert ELF3_ISAAC_PARAMETERS.layout is ELF3_ISAAC_JOINTS

    # Verify mirrored arm roll defaults and positive gains/scales.
    l_sh_x = ELF3_ISAAC_JOINTS.index("l_shoulder_x_joint")
    r_sh_x = ELF3_ISAAC_JOINTS.index("r_shoulder_x_joint")
    assert ELF3_ISAAC_PARAMETERS.default_position[l_sh_x] == pytest.approx(0.2)
    assert ELF3_ISAAC_PARAMETERS.default_position[r_sh_x] == pytest.approx(-0.2)
    assert ELF3_ISAAC_PARAMETERS.default_position[ELF3_ISAAC_JOINTS.index("l_knee_y_joint")] == pytest.approx(0.6)
    assert np.all(ELF3_ISAAC_PARAMETERS.kp > 0.0)
    assert np.all(ELF3_ISAAC_PARAMETERS.kd > 0.0)
    assert np.all(ELF3_ISAAC_PARAMETERS.action_scale > 0.0)


# ---------------------------------------------------------------------------
# 2. policies/normal.py (NormalMotionPolicyMjlab)
# ---------------------------------------------------------------------------


def test_normal_policy_metadata_contract_errors(tmp_path: Path) -> None:
    model_path = str(tmp_path / "normal.onnx")

    # Missing joint_names raises ValueError.
    bad_missing = _ComputableBackend(
        input_shapes={"obs": (1, 96)},
        output_shapes={"actions": (1, 29)},
        compute=lambda inp: {"actions": np.zeros((1, 29), dtype=np.float32)},
        metadata={},
    )
    with pytest.raises(ValueError, match="missing required joint_names"):
        NormalMotionPolicyMjlab(model_path, runtime=_make_runtime(bad_missing))

    # Wrong joint order (Isaac order instead of body order) raises ValueError.
    bad_order = _ComputableBackend(
        input_shapes={"obs": (1, 96)},
        output_shapes={"actions": (1, 29)},
        compute=lambda inp: {"actions": np.zeros((1, 29), dtype=np.float32)},
        metadata=_normal_metadata(ELF3_ISAAC_JOINTS.names),
    )
    with pytest.raises(ValueError, match="does not match"):
        NormalMotionPolicyMjlab(model_path, runtime=_make_runtime(bad_order))


def test_normal_policy_end_to_end_observation_action_preview_reset_and_31dof(
    tmp_path: Path,
) -> None:
    default_pos = np.linspace(-0.3, 0.3, 29, dtype=np.float32)
    kp = np.full(29, 60.0, dtype=np.float32)
    kd = np.full(29, 3.0, dtype=np.float32)
    scale = np.full(29, 0.25, dtype=np.float32)
    meta = _normal_metadata(
        ELF3_POLICY_JOINTS.names,
        default_pos=default_pos,
        kp=kp,
        kd=kd,
        action_scale=scale,
    )

    # Linear deterministic policy: action[i] = 0.5 * obs[93] + 0.1 * obs[6 + i] + 0.2 * obs[64 + i]
    def _compute(inp):
        obs = inp["obs"][0]
        act = 0.5 * obs[93] + 0.1 * obs[6:35] + 0.2 * obs[64:93]
        return {"actions": act.astype(np.float32).reshape(1, 29)}

    backend = _ComputableBackend(
        input_shapes={"obs": (1, 96)},
        output_shapes={"actions": (1, 29)},
        compute=_compute,
        metadata=meta,
    )
    policy = NormalMotionPolicyMjlab(
        str(tmp_path / "normal.onnx"),
        runtime=_make_runtime(backend, warmup_runs=2),
    )
    # Warmup executed twice; initial output holds default_position & metadata gains.
    assert len(backend.calls) == 2
    np.testing.assert_allclose(policy.output.joints.position, default_pos)
    np.testing.assert_allclose(policy.output.joints.kp, kp)
    np.testing.assert_allclose(policy.output.joints.kd, kd)

    # Missing command raises ValueError.
    with pytest.raises(ValueError, match="requires frame.command"):
        policy.step(_make_frame(ELF3_POLICY_JOINTS, command=None), dt=0.02)

    # Build physical joint state and test identical result across 29-DOF and 31-DOF layouts.
    pos_map = {
        name: float(default_pos[i] + 0.1 * (i + 1))
        for i, name in enumerate(ELF3_POLICY_JOINTS.names)
    }
    vel_map = {name: float(-0.05 * (i + 1)) for i, name in enumerate(ELF3_POLICY_JOINTS.names)}
    pos_map_31 = dict(pos_map, head_z_joint=1.23, head_y_joint=-0.45)
    vel_map_31 = dict(vel_map, head_z_joint=9.9, head_y_joint=-8.8)

    quat_pitch90 = _quat_from_axis_angle("y", math.pi / 2.0)  # gravity in body frame -> [+1, 0, 0]
    omega = (0.2, -0.3, 0.4)
    cmd = (1.0, -0.5, 0.25)

    frame_29 = _make_frame(
        ELF3_POLICY_JOINTS,
        position_by_name=pos_map,
        velocity_by_name=vel_map,
        quat_wxyz=quat_pitch90,
        angular_velocity=omega,
        command=cmd,
    )
    frame_31 = _make_frame(
        ELF3_RESET_JOINTS,
        position_by_name=pos_map_31,
        velocity_by_name=vel_map_31,
        quat_wxyz=quat_pitch90,
        angular_velocity=omega,
        command=cmd,
    )

    # Preview twice with advance=False using 29-DOF then 31-DOF: last_action stays 0 and outputs match.
    out_prev_29 = policy.step(frame_29, dt=0.02, advance=False).joints.position.copy()
    obs_prev_29 = backend.calls[-1]["obs"][0].copy()
    out_prev_31 = policy.step(frame_31, dt=0.02, advance=False).joints.position.copy()
    obs_prev_31 = backend.calls[-1]["obs"][0].copy()

    np.testing.assert_allclose(obs_prev_29, obs_prev_31, atol=1e-6)
    np.testing.assert_allclose(out_prev_29, out_prev_31, atol=1e-6)
    np.testing.assert_allclose(obs_prev_29[0:3], omega, atol=1e-6)
    np.testing.assert_allclose(obs_prev_29[3:6], [1.0, 0.0, 0.0], atol=1e-5)
    expected_q_rel = np.array([0.1 * (i + 1) for i in range(29)], dtype=np.float32)
    expected_dq = np.array([-0.05 * (i + 1) for i in range(29)], dtype=np.float32)
    np.testing.assert_allclose(obs_prev_29[6:35], expected_q_rel, atol=1e-5)
    np.testing.assert_allclose(obs_prev_29[35:64], expected_dq, atol=1e-5)
    np.testing.assert_allclose(obs_prev_29[64:93], np.zeros(29), atol=1e-6)
    np.testing.assert_allclose(obs_prev_29[93:96], cmd, atol=1e-6)

    expected_act_step1 = 0.5 * cmd[0] + 0.1 * expected_q_rel
    np.testing.assert_allclose(out_prev_29, default_pos + expected_act_step1 * scale, atol=1e-5)

    # Advancing step 1 writes last_action; step 2 sees step 1's raw action in obs[64:93].
    policy.step(frame_29, dt=0.02, advance=True)
    out_step2 = policy.step(frame_29, dt=0.02, advance=True).joints.position.copy()
    obs_step2 = backend.calls[-1]["obs"][0]
    np.testing.assert_allclose(obs_step2[64:93], expected_act_step1, atol=1e-5)
    expected_act_step2 = 0.5 * cmd[0] + 0.1 * expected_q_rel + 0.2 * expected_act_step1
    np.testing.assert_allclose(out_step2, default_pos + expected_act_step2 * scale, atol=1e-5)

    # reset() clears last_action and restores target to default_position.
    policy.reset(frame_29)
    np.testing.assert_allclose(policy.output.joints.position, default_pos)
    policy.step(frame_29, dt=0.02, advance=True)
    np.testing.assert_allclose(backend.calls[-1]["obs"][0][64:93], np.zeros(29), atol=1e-6)

    policy.close()
    assert backend.closed is True


# ---------------------------------------------------------------------------
# 3. policies/amp.py (HumanoidGaitPolicyLiteIsaaclab)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("input_shape", "expected_single_dim", "expected_extra_dim", "expected_model_dof"),
    [
        ((1, 540), 54, 0, 15),
        ((1, 960), 96, 0, 29),
        ((1, 1020), 102, 6, 29),
        ((960,), 96, 0, 29),  # 1D shape falls back to default 960D layout
    ],
)
def test_amp_policy_input_dimension_detection(
    tmp_path: Path,
    input_shape: tuple[int, ...],
    expected_single_dim: int,
    expected_extra_dim: int,
    expected_model_dof: int,
) -> None:
    out_dim = 15 if expected_model_dof == 15 else 29
    backend = _ComputableBackend(
        input_shapes={"obs": input_shape},
        output_shapes={"actions": (1, out_dim)},
        compute=lambda inp: {"actions": np.zeros((1, out_dim), dtype=np.float32)},
    )
    policy = HumanoidGaitPolicyLiteIsaaclab(
        str(tmp_path / "amp.onnx"),
        runtime=_make_runtime(backend),
    )
    assert policy.single_obs_dim == expected_single_dim
    assert policy.extra_obs_dim == expected_extra_dim
    assert policy.num_obs == expected_single_dim * 10
    policy.step(_make_frame(ELF3_ISAAC_JOINTS, command=(0.0, 0.0, 0.0)), dt=0.02, advance=False)
    assert backend.calls[-1]["obs"].shape == (1, expected_single_dim * 10)
    policy.close()
    assert backend.closed is True


def test_amp_policy_unsupported_input_dim_and_short_output_errors(tmp_path: Path) -> None:
    bad_in = _ComputableBackend(
        input_shapes={"obs": (1, 720)},
        output_shapes={"actions": (1, 29)},
        compute=lambda inp: {"actions": np.zeros((1, 29), dtype=np.float32)},
    )
    with pytest.raises(ValueError, match="Unsupported AMP model input dimension: 720"):
        HumanoidGaitPolicyLiteIsaaclab(str(tmp_path / "amp.onnx"), runtime=_make_runtime(bad_in))

    short_out = _ComputableBackend(
        input_shapes={"obs": (1, 960)},
        output_shapes={"actions": (1, 10)},
        compute=lambda inp: {"actions": np.zeros((1, 10), dtype=np.float32)},
    )
    policy = HumanoidGaitPolicyLiteIsaaclab(
        ModelSpec.onnx(tmp_path / "amp.onnx"),
        runtime=_make_runtime(short_out),
    )
    frame = _make_frame(ELF3_ISAAC_JOINTS, command=(0.5, 0.0, 0.0))
    with pytest.raises(ValueError, match="expected at least 29"):
        policy.step(frame, dt=0.02)

    with pytest.raises(ValueError, match="requires frame.command"):
        policy.step(_make_frame(ELF3_ISAAC_JOINTS, command=None), dt=0.02)
    with pytest.raises(ValueError, match="requires frame.command"):
        policy.reset(_make_frame(ELF3_ISAAC_JOINTS, command=None))


@pytest.mark.parametrize("output_dim", [15, 18, 29, 32])
def test_amp_540d_lower_body_only_commands_waist_and_legs(
    tmp_path: Path, output_dim: int
) -> None:
    # Deterministic output: constant ramp [0.1, 0.2, ...] + optional velocity estimate tail.
    raw = np.arange(1, output_dim + 1, dtype=np.float32) * 0.1
    backend = _ComputableBackend(
        input_shapes={"obs": (1, 540)},
        output_shapes={"actions": (1, output_dim)},
        compute=lambda inp: {"actions": raw.reshape(1, output_dim)},
    )
    policy = HumanoidGaitPolicyLiteIsaaclab(
        str(tmp_path / "amp540.onnx"),
        runtime=_make_runtime(backend),
    )

    # Supply 31-DOF robot frame; verify lower-body extraction & arm preservation.
    pos_map = {
        name: float(ELF3_ISAAC_PARAMETERS.default_position[ELF3_ISAAC_JOINTS.index(name)] + 0.05)
        for name in ELF3_ISAAC_JOINTS.names
    }
    frame = _make_frame(
        ELF3_RESET_JOINTS,
        position_by_name=pos_map,
        angular_velocity=(0.1, 0.2, 0.3),
        command=(0.6, -0.2, 0.1),
    )

    out = policy.step(frame, dt=0.02, advance=True)
    # Newest slice of 10-frame history (540D -> last 54 elements) holds current frame obs.
    latest_obs = backend.calls[-1]["obs"][0][-54:]
    np.testing.assert_allclose(latest_obs[0:3], [0.1, 0.2, 0.3], atol=1e-6)
    np.testing.assert_allclose(latest_obs[3:6], [0.0, 0.0, -1.0], atol=1e-6)
    np.testing.assert_allclose(latest_obs[6:9], [0.6, -0.2, 0.1], atol=1e-6)
    np.testing.assert_allclose(latest_obs[9:24], np.full(15, 0.05), atol=1e-5)

    # Arms (joints not in ELF3_LOWER_BODY_JOINTS) must stay strictly at default_position.
    lower_set = set(ELF3_LOWER_BODY_JOINTS.names)
    for idx, name in enumerate(ELF3_ISAAC_JOINTS.names):
        if name not in lower_set:
            assert out.joints.position[idx] == pytest.approx(
                ELF3_ISAAC_PARAMETERS.default_position[idx]
            )
        else:
            src_action = raw[idx] if output_dim >= 29 else raw[ELF3_LOWER_BODY_JOINTS.index(name)]
            expected = (
                ELF3_ISAAC_PARAMETERS.default_position[idx]
                + src_action * ELF3_ISAAC_PARAMETERS.action_scale[idx]
            )
            assert out.joints.position[idx] == pytest.approx(expected, abs=1e-5)

    # Velocity estimate is populated iff output_dim exceeds action count (15 or 29).
    if output_dim == 18:
        np.testing.assert_allclose(out.estimated_velocity, raw[15:18], atol=1e-6)
    elif output_dim == 32:
        np.testing.assert_allclose(out.estimated_velocity, raw[29:32], atol=1e-6)
    else:
        np.testing.assert_allclose(out.estimated_velocity, [0.0, 0.0, 0.0], atol=1e-6)


def test_amp_1020d_gait_phase_history_window_preview_and_reset(tmp_path: Path) -> None:
    # Deterministic backend whose output depends on latest cmd_vel and latest sin(phase_l).
    def _compute(inp):
        latest = inp["obs"][0][-102:]
        act = np.full(29, float(latest[6] + 0.5 * latest[96]), dtype=np.float32)
        vel = np.array([latest[6], latest[7], latest[8]], dtype=np.float32)
        return {"actions": np.concatenate([act, vel]).reshape(1, 32)}

    backend = _ComputableBackend(
        input_shapes={"obs": (1, 1020)},
        output_shapes={"actions": (1, 32)},
        compute=_compute,
    )
    policy = HumanoidGaitPolicyLiteIsaaclab(
        str(tmp_path / "amp1020.onnx"),
        runtime=_make_runtime(backend),
    )

    frame_cmd1 = _make_frame(
        ELF3_POLICY_JOINTS,
        quat_wxyz=_quat_from_axis_angle("x", math.pi / 2.0),  # gravity -> [0, -1, 0]
        angular_velocity=(0.5, -0.5, 0.25),
        command=(0.8, 0.1, -0.2),
    )

    # Preview (advance=False) must NOT advance episode_length_buf, gait_phase, or history.
    prev1 = policy.step(frame_cmd1, dt=0.05, advance=False).joints.position.copy()
    obs_prev1 = backend.calls[-1]["obs"][0].copy()
    prev2 = policy.step(frame_cmd1, dt=0.05, advance=False).joints.position.copy()
    obs_prev2 = backend.calls[-1]["obs"][0].copy()
    assert policy.episode_length_buf == 0
    np.testing.assert_allclose(obs_prev1, obs_prev2, atol=1e-6)
    np.testing.assert_allclose(prev1, prev2, atol=1e-6)
    # Initial 9 history frames still reflect default upright gravity [0, 0, -1], while preview slot has [0, -1, 0].
    np.testing.assert_allclose(obs_prev1[3:6], [0.0, 0.0, -1.0], atol=1e-5)
    np.testing.assert_allclose(obs_prev1[-102 + 3 : -102 + 6], [0.0, -1.0, 0.0], atol=1e-5)

    # Advancing steps advance gait phase by dt / gait_cycle and shift the 10-frame sliding window.
    dt = 0.085  # exactly 0.1 of gait_cycle=0.85
    out1 = policy.step(frame_cmd1, dt=dt, advance=True)
    assert policy.episode_length_buf == 1
    expected_phase_1 = np.array([(0.1 + 0.38) % 1.0, (0.1 + 0.88) % 1.0])
    latest1 = backend.calls[-1]["obs"][0][-102:]
    np.testing.assert_allclose(latest1[96:98], np.sin(2.0 * np.pi * expected_phase_1), atol=1e-5)
    np.testing.assert_allclose(latest1[98:100], np.cos(2.0 * np.pi * expected_phase_1), atol=1e-5)
    np.testing.assert_allclose(latest1[100:102], [0.38, 0.38], atol=1e-6)
    np.testing.assert_allclose(out1.estimated_velocity, [0.8, 0.1, -0.2], atol=1e-6)

    # Step 2 with a new command: frame -2 in history holds step 1's command, frame -1 holds step 2's command.
    frame_cmd2 = _make_frame(ELF3_POLICY_JOINTS, command=(0.2, 0.3, 0.4))
    policy.step(frame_cmd2, dt=dt, advance=True)
    obs2 = backend.calls[-1]["obs"][0]
    np.testing.assert_allclose(obs2[-204 + 6 : -204 + 9], [0.8, 0.1, -0.2], atol=1e-6)
    np.testing.assert_allclose(obs2[-102 + 6 : -102 + 9], [0.2, 0.3, 0.4], atol=1e-6)
    # Step 2's last_action slot (67:96) contains step 1's raw action.
    step1_raw_val = 0.8 + 0.5 * math.sin(2.0 * math.pi * expected_phase_1[0])
    np.testing.assert_allclose(obs2[-102 + 67 : -102 + 96], np.full(29, step1_raw_val), atol=1e-5)

    # reset() zeroes episode_length_buf, clears previous action & velocity, and fills all 10 frames with reset frame.
    policy.reset(frame_cmd2)
    assert policy.episode_length_buf == 0
    np.testing.assert_allclose(policy.output.joints.position, ELF3_ISAAC_PARAMETERS.default_position)
    np.testing.assert_allclose(policy.output.estimated_velocity, [0.0, 0.0, 0.0])
    policy.step(frame_cmd2, dt=dt, advance=False)
    obs_after_reset = backend.calls[-1]["obs"][0]
    for slot in range(10):
        np.testing.assert_allclose(
            obs_after_reset[slot * 102 + 6 : slot * 102 + 9],
            [0.2, 0.3, 0.4],
            atol=1e-6,
        )
        np.testing.assert_allclose(
            obs_after_reset[slot * 102 + 67 : slot * 102 + 96],
            np.zeros(29),
            atol=1e-6,
        )


# ---------------------------------------------------------------------------
# 4. policies/beyondmimic.py (Legacy & History Motion Policies)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("policy_cls", "layout", "expected_obs_dim", "include_gravity", "gains_from_meta"),
    [
        (DanceMotionPolicyMjlab, ELF3_POLICY_JOINTS, 154, False, True),
        (DanceMotionPolicyGravityMjlab, ELF3_POLICY_JOINTS, 157, True, True),
        (DanceMotionPolicyGravityIsaaclab, ELF3_ISAAC_JOINTS, 157, True, False),
    ],
)
def test_legacy_motion_policies_end_to_end_playback_alignment_and_completion(
    tmp_path: Path,
    policy_cls,
    layout: JointLayout,
    expected_obs_dim: int,
    include_gravity: bool,
    gains_from_meta: bool,
) -> None:
    npz_path = _write_motion_npz(tmp_path / "dance.npz", num_frames=6)
    default_pos = np.linspace(-0.1, 0.1, 29, dtype=np.float32)
    kp_meta = np.full(29, 77.0, dtype=np.float32)
    kd_meta = np.full(29, 3.5, dtype=np.float32)
    scale = np.full(29, 0.2, dtype=np.float32)
    meta = _csv_metadata(
        layout.names,
        default_pos=default_pos,
        kp=kp_meta,
        kd=kd_meta,
        action_scale=scale,
    )

    def _compute(inp):
        # Deterministic action driven by motion ref joint_pos[0] + time_step.
        t_val = float(inp["time_step"][0, 0])
        val = float(inp["obs"][0, 0]) + 0.1 * t_val
        return {"actions": np.full((1, 29), val, dtype=np.float32)}

    backend = _ComputableBackend(
        input_shapes={"obs": (1, expected_obs_dim), "time_step": (1, 1)},
        output_shapes={"actions": (1, 29)},
        compute=_compute,
        metadata=meta,
    )
    policy = policy_cls(
        str(npz_path),
        str(tmp_path / "dance.onnx"),
        start_frame=1,
        fixed_pos=True,
        runtime=_make_runtime(backend),
    )
    assert policy.num_obs == expected_obs_dim
    if gains_from_meta:
        np.testing.assert_allclose(policy.output.joints.kp, kp_meta)
    else:
        np.testing.assert_allclose(policy.output.joints.kp, ELF3_ISAAC_PARAMETERS.kp)

    # Step with 31-DOF input; verify pure yaw offset is compensated to identity relmatrix on first 2 samples.
    quat_yaw90 = _quat_from_axis_angle("z", math.pi / 2.0)
    frame_yaw90 = _make_frame(
        ELF3_RESET_JOINTS,
        quat_wxyz=quat_yaw90,
        angular_velocity=(0.1, -0.2, 0.3),
    )

    # Preview before first advancing step does not consume alignment samples or frame cursor.
    policy.step(frame_yaw90, dt=0.02, advance=False)
    assert backend.calls[-1]["time_step"][0, 0] == pytest.approx(1.0)
    obs0 = backend.calls[-1]["obs"][0]
    np.testing.assert_allclose(obs0[58:64], [1.0, 0.0, 0.0, 1.0, 0.0, 0.0], atol=1e-5)
    if include_gravity:
        np.testing.assert_allclose(obs0[64:67], [0.0, 0.0, -1.0], atol=1e-5)
        np.testing.assert_allclose(obs0[67:70], [0.1, -0.2, 0.3], atol=1e-5)
    else:
        np.testing.assert_allclose(obs0[64:67], [0.1, -0.2, 0.3], atol=1e-5)

    # Check compute_relmatrix standalone (out=None) returns fresh float32 array.
    standalone_rel = policy.compute_relmatrix(quat_yaw90, np.array([1.0, 0.0, 0.0, 0.0]))
    assert standalone_rel.dtype == np.float32
    np.testing.assert_allclose(standalone_rel, [1.0, 0.0, 0.0, 1.0, 0.0, 0.0], atol=1e-5)

    # Two advancing steps lock init_to_world at yaw=90 deg (fixed_pos=True); dt=0.02 advances 1 frame @ 50Hz.
    out1 = policy.step(frame_yaw90, dt=0.02, advance=True)
    assert backend.calls[-1]["time_step"][0, 0] == pytest.approx(1.0)
    assert out1.completed is False
    expected_act1 = 0.2 + 0.1 * 1.0  # frame 1 joint_pos[0] = 0.2
    np.testing.assert_allclose(out1.joints.position, default_pos + expected_act1 * scale, atol=1e-5)

    policy.step(frame_yaw90, dt=0.02, advance=True)  # frame 2 -> 3, alignment locked after 2nd sample
    assert backend.calls[-1]["time_step"][0, 0] == pytest.approx(2.0)

    # Preview after alignment lock must keep frame cursor at 3 and keep locked alignment intact.
    policy.step(frame_yaw90, dt=0.02, advance=False)
    assert backend.calls[-1]["time_step"][0, 0] == pytest.approx(3.0)

    # On 3rd advancing step, robot yaws back to 0 deg while init_to_world stays locked at +90 deg:
    # rel_quat is +90 deg about Z -> first two columns of R_z(+90 deg) are [0, -1, 1, 0, 0, 0].
    frame_yaw0 = _make_frame(ELF3_RESET_JOINTS, quat_wxyz=(1.0, 0.0, 0.0, 0.0))
    policy.step(frame_yaw0, dt=0.02, advance=True)  # frame 3 -> 4
    assert backend.calls[-1]["time_step"][0, 0] == pytest.approx(3.0)
    obs_locked = backend.calls[-1]["obs"][0]
    np.testing.assert_allclose(obs_locked[58:64], [0.0, -1.0, 1.0, 0.0, 0.0, 0.0], atol=1e-5)

    # Configure custom range and step past end_frame -> completed becomes True.
    policy.configure_range(start_frame=2, end_frame=4)
    assert policy.finished() is False
    assert policy.finished(trim=1) is True
    out_end = policy.step(frame_yaw0, dt=0.02, advance=True)  # frame 4 -> 5 > 4
    assert out_end.completed is True

    # Reset rewinds to configured start_frame=2, clears previous action, and unlocks yaw alignment.
    policy.reset(frame_yaw0)
    np.testing.assert_allclose(policy.output.joints.position, default_pos, atol=1e-6)
    policy.step(frame_yaw0, dt=0.02, advance=False)
    assert backend.calls[-1]["time_step"][0, 0] == pytest.approx(2.0)
    np.testing.assert_allclose(backend.calls[-1]["obs"][0][58:64], [1.0, 0.0, 0.0, 1.0, 0.0, 0.0], atol=1e-5)

    policy.close()
    assert backend.closed is True


def test_legacy_motion_policy_dynamic_yaw_realignment_when_fixed_pos_false(
    tmp_path: Path,
) -> None:
    npz_path = _write_motion_npz(tmp_path / "dance_free.npz", num_frames=5)
    backend = _ComputableBackend(
        input_shapes={"obs": (1, 154), "time_step": (1, 1)},
        output_shapes={"actions": (1, 29)},
        compute=lambda inp: {"actions": np.zeros((1, 29), dtype=np.float32)},
        metadata=_csv_metadata(ELF3_POLICY_JOINTS.names),
    )
    policy = DanceMotionPolicyMjlab(
        str(npz_path),
        str(tmp_path / "dance_free.onnx"),
        fixed_pos=False,
        runtime=_make_runtime(backend),
    )
    # Unlike fixed_pos=True, changing robot yaw after 3+ steps continues to re-align to identity.
    for angle in (0.0, math.pi / 4.0, math.pi / 2.0, math.pi):
        frame = _make_frame(
            ELF3_POLICY_JOINTS,
            quat_wxyz=_quat_from_axis_angle("z", angle),
        )
        policy.step(frame, dt=0.02, advance=True)
        np.testing.assert_allclose(
            backend.calls[-1]["obs"][0][58:64],
            [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            atol=1e-5,
        )
    policy.close()


def test_legacy_motion_policy_rejects_mismatched_joint_metadata(tmp_path: Path) -> None:
    npz_path = _write_motion_npz(tmp_path / "dance.npz", num_frames=4)
    wrong_meta = _csv_metadata(ELF3_ISAAC_JOINTS.names)
    backend = _ComputableBackend(
        input_shapes={"obs": (1, 154), "time_step": (1, 1)},
        output_shapes={"actions": (1, 29)},
        compute=lambda inp: {"actions": np.zeros((1, 29), dtype=np.float32)},
        metadata=wrong_meta,
    )
    with pytest.raises(ValueError, match="does not match"):
        DanceMotionPolicyMjlab(
            str(npz_path),
            str(tmp_path / "dance.onnx"),
            runtime=_make_runtime(backend),
        )


def test_history_motion_policies_v2_and_v3_command_window_history_and_contracts(
    tmp_path: Path,
) -> None:
    npz_path = _write_motion_npz(tmp_path / "dance_hist.npz", num_frames=5)
    default_pos = np.linspace(-0.2, 0.2, 29, dtype=np.float32)
    scale = np.full(29, 0.25, dtype=np.float32)

    # Compact custom observation layout exercising history=1, history=3, command offsets, and base_lin_vel:
    # command: 3 offsets * 58 = 174 (hist 1)
    # motion_anchor_ori_b: 6 (hist 1)
    # projected_gravity: 3 * 3 = 9
    # base_ang_vel: 3 * 3 = 9
    # base_lin_vel: 3 * 1 = 3
    # joint_pos: 29 * 3 = 87
    # joint_vel: 29 * 3 = 87
    # actions: 29 * 3 = 87
    # Total = 174 + 6 + 9 + 9 + 3 + 87 + 87 + 87 = 462
    obs_names = (
        "command,motion_anchor_ori_b,projected_gravity,base_ang_vel,"
        "base_lin_vel,joint_pos,joint_vel,actions"
    )
    obs_hist = "1,1,3,3,1,3,3,3"
    total_obs_dim = 462
    meta = _csv_metadata(
        ELF3_ISAAC_JOINTS.names,
        default_pos=default_pos,
        action_scale=scale,
        extra={
            "command_window_offsets": "-2,0,3",
            "observation_names": obs_names,
            "observation_history_lengths": obs_hist,
        },
    )

    # V2: reference_residual=True -> target = outputs["joint_pos"] + action * action_scale.
    def _compute_v2(inp):
        t = float(inp["time_step"][0, 0])
        return {
            "actions": np.full((1, 29), 0.4 + 0.1 * t, dtype=np.float32),
            "joint_pos": np.full((1, 29), 1.0 + 0.05 * t, dtype=np.float32),
        }

    backend_v2 = _ComputableBackend(
        input_shapes={"obs": (1, total_obs_dim), "time_step": (1, 1)},
        output_shapes={"actions": (1, 29), "joint_pos": (1, 29)},
        compute=_compute_v2,
        metadata=meta,
    )
    v2 = DanceMotionPolicyGravityIsaaclabV2(
        str(npz_path),
        str(tmp_path / "v2.onnx"),
        start_frame=0,
        fixed_pos=False,
        runtime=_make_runtime(backend_v2),
    )

    # Missing base_linear_velocity raises ValueError when base_lin_vel is in observation_names.
    with pytest.raises(ValueError, match="requires base_lin_vel_b"):
        v2.step(_make_frame(ELF3_ISAAC_JOINTS, base_linear_velocity=None), dt=0.02)

    frame_a = _make_frame(
        ELF3_RESET_JOINTS,
        quat_wxyz=(1.0, 0.0, 0.0, 0.0),
        angular_velocity=(0.2, 0.4, 0.6),
        base_linear_velocity=(1.5, -0.5, 0.25),
    )

    # Preview while history buffers are uninitialized tiles current feature without initializing buffers.
    out_pre_init = v2.step(frame_a, dt=0.02, advance=False)
    assert all(not h.initialized for h in v2.history_buffers.values())
    obs_pre = backend_v2.calls[-1]["obs"][0]
    # Command window at t=0 with offsets (-2, 0, 3) clamps -2 -> 0, 0 -> 0, 3 -> 3.
    with np.load(npz_path) as motion:
        np.testing.assert_allclose(obs_pre[0:29], motion["joint_pos"][0], atol=1e-6)
        np.testing.assert_allclose(obs_pre[58:87], motion["joint_pos"][0], atol=1e-6)
        np.testing.assert_allclose(obs_pre[116:145], motion["joint_pos"][3], atol=1e-6)
    # base_lin_vel slice sits at offset 174 + 6 + 9 + 9 = 198..201.
    np.testing.assert_allclose(obs_pre[198:201], [1.5, -0.5, 0.25], atol=1e-6)
    # V2 target = reference joint_pos (1.0) + action (0.4) * scale (0.25) = 1.1.
    np.testing.assert_allclose(out_pre_init.joints.position, np.full(29, 1.1), atol=1e-5)

    # Step with advance=True, advance_motion=False: initializes history & previous_action but freezes frame cursor at 0.
    v2.step(frame_a, dt=0.02, advance=True, advance_motion=False)
    assert all(h.initialized for h in v2.history_buffers.values())

    # Preview after initialization uses preview_append_into without mutating history and still reads time_step=0.
    frame_b = _make_frame(
        ELF3_RESET_JOINTS,
        quat_wxyz=(1.0, 0.0, 0.0, 0.0),
        angular_velocity=(2.0, 3.0, 4.0),
        base_linear_velocity=(0.0, 0.0, 0.0),
    )
    v2.step(frame_b, dt=0.02, advance=False)
    assert backend_v2.calls[-1]["time_step"][0, 0] == pytest.approx(0.0)
    obs_after_prev = backend_v2.calls[-1]["obs"][0]
    # base_ang_vel slice is [189:198] (3 frames * 3D): oldest two are frame_a, newest preview is frame_b.
    np.testing.assert_allclose(obs_after_prev[189:195], [0.2, 0.4, 0.6, 0.2, 0.4, 0.6], atol=1e-5)
    np.testing.assert_allclose(obs_after_prev[195:198], [2.0, 3.0, 4.0], atol=1e-5)

    # Real advancing step with frame_a confirms preview frame_b did not leak into history and advances cursor 0 -> 1.
    v2.step(frame_a, dt=0.02, advance=True)
    obs_clean = backend_v2.calls[-1]["obs"][0]
    np.testing.assert_allclose(obs_clean[189:198], [0.2, 0.4, 0.6] * 3, atol=1e-5)

    # configure_range, completion, reset clears all history buffers and rewinds cursor to start_frame=1.
    v2.configure_range(start_frame=1, end_frame=2)
    v2.step(frame_a, dt=0.04, advance=True)  # time_step=1 -> cursor 3 > 2
    assert backend_v2.calls[-1]["time_step"][0, 0] == pytest.approx(1.0)
    assert v2.finished() is True
    assert v2.output.completed is True
    v2.reset(frame_a)
    assert all(not h.initialized for h in v2.history_buffers.values())
    v2.step(frame_a, dt=0.02, advance=False)
    assert backend_v2.calls[-1]["time_step"][0, 0] == pytest.approx(1.0)
    v2.close()
    assert backend_v2.closed is True

    # V3: reference_residual=False -> target = default_position + action * action_scale.
    backend_v3 = _ComputableBackend(
        input_shapes={"obs": (1, total_obs_dim), "time_step": (1, 1)},
        output_shapes={"actions": (1, 29)},
        compute=lambda inp: {"actions": np.full((1, 29), 0.8, dtype=np.float32)},
        metadata=meta,
    )
    v3 = DanceMotionPolicyGravityIsaaclabV3(
        str(npz_path),
        str(tmp_path / "v3.onnx"),
        fixed_pos=True,
        runtime=_make_runtime(backend_v3),
    )
    out_v3 = v3.step(frame_a, dt=0.02, advance=True)
    np.testing.assert_allclose(out_v3.joints.position, default_pos + 0.8 * scale, atol=1e-5)
    # Preview after 1st fixed_pos sample must not consume the 2nd alignment sample:
    # a subsequent advancing step at yaw=90 deg still re-aligns to identity relmatrix.
    frame_yaw90 = _make_frame(
        ELF3_RESET_JOINTS,
        quat_wxyz=_quat_from_axis_angle("z", math.pi / 2.0),
        base_linear_velocity=(0.0, 0.0, 0.0),
    )
    v3.step(frame_yaw90, dt=0.02, advance=False)
    v3.step(frame_yaw90, dt=0.02, advance=True)
    np.testing.assert_allclose(
        backend_v3.calls[-1]["obs"][0][174:180],
        [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        atol=1e-5,
    )
    v3.close()
    assert backend_v3.closed is True


@pytest.mark.parametrize(
    ("meta_override", "input_dim", "match"),
    [
        ({"joint_names": ",".join(ELF3_POLICY_JOINTS.names)}, 459, "does not match"),
        (
            {
                "observation_names": "command,motion_anchor_pos_b,motion_anchor_ori_b",
                "observation_history_lengths": "1,1,1",
            },
            200,
            "motion_anchor_pos_b are not supported",
        ),
        (
            {
                "command_window_offsets": "0",
                "observation_names": "command,motion_anchor_ori_b,projected_gravity,base_ang_vel,joint_pos,joint_vel,actions",
                "observation_history_lengths": "1,1,1,1,1,1,1",
            },
            999,
            "obs dim mismatch",
        ),
    ],
)
def test_history_motion_policy_rejects_invalid_model_contracts(
    tmp_path: Path,
    meta_override: Mapping[str, str],
    input_dim: int,
    match: str,
) -> None:
    npz_path = _write_motion_npz(tmp_path / "bad.npz", num_frames=4)
    meta = _csv_metadata(ELF3_ISAAC_JOINTS.names, extra=meta_override)
    backend = _ComputableBackend(
        input_shapes={"obs": (1, input_dim), "time_step": (1, 1)},
        output_shapes={"actions": (1, 29)},
        compute=lambda inp: {"actions": np.zeros((1, 29), dtype=np.float32)},
        metadata=meta,
    )
    with pytest.raises(ValueError, match=match):
        DanceMotionPolicyGravityIsaaclabV3(
            str(npz_path),
            str(tmp_path / "bad.onnx"),
            runtime=_make_runtime(backend),
        )
