"""Functional tests for Mod API contracts, geometry invariants, and all 17 mod files."""

from __future__ import annotations

from dataclasses import dataclass, field
import importlib.util
import math
from pathlib import Path
import pickle
import sys
from types import ModuleType
from typing import Any, Callable, Optional

import numpy as np
import pytest

from bxi_example_py_elf3.elf3.model import (
    ELF3_BODY_JOINTS,
    ELF3_COMMAND_DEFAULTS,
    ELF3_RESET_JOINTS,
)
from bxi_example_py_elf3.framework.inference import InferenceFrame, PolicyOutput
from bxi_example_py_elf3.framework.joints import (
    JointCommandResolver,
    JointLayout,
    JointStateBuffer,
    JointTargetBuffer,
)
from bxi_example_py_elf3.framework.mod_api import (
    MOD_API_VERSION,
    JointCommandComposer,
    JointCommandLayer,
    ModDefinition,
    ModLoadContext,
    MotionReplayState,
    MotorFrame,
    NodeBuildContext,
    PolicyState,
    PoseState,
    ProceduralState,
    ResourceHandle,
    ResourceKey,
    ResourceLoadContext,
    RobotControlState,
    StateBehavior,
    StateBuildContext,
)
from bxi_example_py_elf3.framework.mod_api.geometry import (
    get_gravity_orientation,
    matrix_to_quaternion_simple,
    quat_rotate_inverse,
    quaternion_conjugate,
    quaternion_multiply,
    quaternion_to_euler_array,
    quaternion_to_rotation_matrix,
    yaw_quat,
)
from bxi_example_py_elf3.framework.mod_api_version import (
    parse_numeric_version,
    parse_version_constraint,
    version_matches,
)
from bxi_example_py_elf3.policies.joints import ELF3_POLICY_JOINTS


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MODS_ROOT = PACKAGE_ROOT / "mods"


# ---------------------------------------------------------------------------
# Compact reusable fixtures: mod loader, fake context, deterministic policies
# ---------------------------------------------------------------------------


_LOADED_MOD_PLUGINS: dict[str, ModuleType] = {}


def _load_mod_plugin(mod_id: str) -> ModuleType:
    """Import a mod package's plugin.py the same way mod_loader does."""
    cached = _LOADED_MOD_PLUGINS.get(mod_id)
    if cached is not None:
        return cached

    mod_dir = MODS_ROOT / mod_id
    pkg_name = f"_func_test_mod_{mod_id.replace('.', '_')}"
    pkg = ModuleType(pkg_name)
    pkg.__path__ = [str(mod_dir)]
    pkg.__package__ = pkg_name
    sys.modules[pkg_name] = pkg

    plugin_path = mod_dir / "plugin.py"
    spec = importlib.util.spec_from_file_location(f"{pkg_name}.plugin", plugin_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[f"{pkg_name}.plugin"] = module
    spec.loader.exec_module(module)
    _LOADED_MOD_PLUGINS[mod_id] = module
    return module


class _ListLogger:
    def __init__(self) -> None:
        self.records: list[tuple[str, str]] = []

    def debug(self, message: str) -> None:
        self.records.append(("debug", message))

    def info(self, message: str) -> None:
        self.records.append(("info", message))

    def warning(self, message: str) -> None:
        self.records.append(("warning", message))

    def error(self, message: str) -> None:
        self.records.append(("error", message))


class _FakeSubscription:
    def __init__(self, msg_type: Any, topic: str, callback: Callable[[Any], None], qos: Any) -> None:
        self.msg_type = msg_type
        self.topic = topic
        self.callback = callback
        self.qos = qos
        self.destroyed = False


class _FakeRosNode:
    def __init__(self) -> None:
        self.subscriptions: list[_FakeSubscription] = []

    def create_subscription(
        self, msg_type: Any, topic: str, callback: Callable[[Any], None], qos: Any
    ) -> _FakeSubscription:
        sub = _FakeSubscription(msg_type, topic, callback, qos)
        self.subscriptions.append(sub)
        return sub

    def destroy_subscription(self, sub: _FakeSubscription) -> None:
        sub.destroyed = True


class _InMemoryResourceRegistry:
    """Minimal ResourceRegistry implementing both _ResourceRegistry and _ResourceResolver."""

    def __init__(self) -> None:
        self.registered: dict[ResourceKey[Any], dict[str, Any]] = {}
        self.values: dict[ResourceKey[Any], Any] = {}
        self.statuses: dict[ResourceKey[Any], str] = {}
        self.errors: dict[ResourceKey[Any], BaseException | None] = {}
        self.requested: list[ResourceKey[Any]] = []

    def register(
        self,
        key: ResourceKey[Any],
        *,
        owner: str,
        root: Path,
        factory: Any,
        policy: str,
    ) -> None:
        self.registered[key] = {
            "owner": owner,
            "root": root,
            "factory": factory,
            "policy": policy,
        }
        self.statuses.setdefault(key, "unloaded")

    def handle(self, key: ResourceKey[Any]) -> ResourceHandle[Any]:
        return ResourceHandle(self, key)

    def provide(self, key: ResourceKey[Any], value: Any) -> ResourceHandle[Any]:
        self.values[key] = value
        self.statuses[key] = "ready"
        self.errors[key] = None
        return ResourceHandle(self, key)

    def get(self, key: ResourceKey[Any]) -> Any:
        return self.values[key]

    def request(self, key: ResourceKey[Any]) -> None:
        self.requested.append(key)

    def status(self, key: ResourceKey[Any]) -> Any:
        return self.statuses.get(key, "unloaded")

    def error(self, key: ResourceKey[Any]) -> BaseException | None:
        return self.errors.get(key)


class _DeterministicPolicy:
    """Deterministic policy stub implementing the real PolicyOutput/JointTargetView contract."""

    def __init__(
        self,
        layout: JointLayout = ELF3_POLICY_JOINTS,
        *,
        base_pos: float = 0.2,
        step_inc: float = 0.05,
        kp: float = 80.0,
        kd: float = 3.0,
        total_frames: int = 5,
    ) -> None:
        self.layout = layout
        self._buf = JointTargetBuffer(layout)
        self._default_buf = JointTargetBuffer(layout)
        self._default_buf.update(
            np.full(layout.dof_num, base_pos, dtype=np.float32),
            np.full(layout.dof_num, kp, dtype=np.float32),
            np.full(layout.dof_num, kd, dtype=np.float32),
        )
        self._buf.update(
            self._default_buf.position.copy(),
            self._default_buf.kp.copy(),
            self._default_buf.kd.copy(),
        )
        self.output = PolicyOutput(joints=self._buf.view)
        self.default_target = self._default_buf.view
        self.base_pos = base_pos
        self.step_inc = step_inc
        self.total_frames = total_frames
        self.cursor = 0
        self.start_frame = 0
        self.end_frame: int | None = None
        self.reset_count = 0
        self.step_calls: list[tuple[bool, bool | None]] = []

    def configure_range(
        self, *, start_frame: int = 0, end_frame: int | None = None
    ) -> None:
        self.start_frame = start_frame
        self.end_frame = end_frame
        self.cursor = start_frame

    def reset(self, frame: InferenceFrame) -> None:
        self.reset_count += 1
        self.cursor = self.start_frame
        self._buf.update_position(
            np.full(self.layout.dof_num, self.base_pos, dtype=np.float32)
        )

    def finished(self, trim: int = 0) -> bool:
        limit = self.total_frames if self.end_frame is None else self.end_frame
        return self.cursor >= max(0, limit - trim)

    def step(
        self,
        frame: InferenceFrame,
        dt: float,
        *,
        advance: bool = True,
        advance_motion: bool | None = None,
    ) -> PolicyOutput:
        self.step_calls.append((advance, advance_motion))
        should_advance = advance if advance_motion is None else (advance and advance_motion)
        val = self.base_pos + self.step_inc * float(self.cursor)
        self._buf.update_position(np.full(self.layout.dof_num, val, dtype=np.float32))
        if should_advance:
            self.cursor += 1
        return self.output


class _FakeRobotControlContext:
    """Real RobotControlContext implementation for driving mod states end-to-end."""

    def __init__(
        self,
        robot_layout: JointLayout = ELF3_RESET_JOINTS,
        *,
        unsafe_orientation: bool = False,
    ) -> None:
        self.dt = 0.02
        self.loop_count = 0
        self.robot_layout = robot_layout
        self._state_buf = JointStateBuffer(robot_layout, dtype=np.float64)
        self.robot_joints = self._state_buf.view
        self.current_quat_xyzw = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        self.current_quat_wxyz = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.current_omega = np.zeros(3, dtype=np.float64)
        self.current_raw_cmd_vel = np.zeros(3, dtype=np.float32)
        self.current_cmd_vel = np.zeros(3, dtype=np.float32)
        self.inference_frame = InferenceFrame(
            joints=self.robot_joints,
            quat_wxyz=self.current_quat_wxyz,
            angular_velocity=self.current_omega,
            command=self.current_cmd_vel,
        )
        self.speed_profiles: dict[str, dict[str, float]] = {
            "walk": {
                "vx_scale": 0.5,
                "vx_min": -0.4,
                "vx_max": 0.6,
                "vy_scale": 0.5,
                "vy_min": -0.3,
                "vy_max": 0.3,
                "yaw_scale": 1.0,
                "yaw_min": -1.0,
                "yaw_max": 1.0,
            }
        }
        self._resolver = JointCommandResolver(robot_layout, ELF3_COMMAND_DEFAULTS)
        self.last_motor_frame = MotorFrame.create(
            robot_layout,
            np.zeros(robot_layout.dof_num, dtype=np.float32),
            np.full(robot_layout.dof_num, 10.0, dtype=np.float32),
            np.full(robot_layout.dof_num, 1.0, dtype=np.float32),
        )
        self._ros_node = _FakeRosNode()
        self.unsafe_orientation = unsafe_orientation
        self.applied_frames: list[MotorFrame] = []
        self.state_requests: list[dict[str, Any]] = []
        self.preheated: list[tuple[object, object | None]] = []

    @property
    def ros_node(self) -> _FakeRosNode:
        return self._ros_node

    def set_joint_positions(self, positions: np.ndarray) -> None:
        self._state_buf.update(positions, np.zeros_like(positions))

    def resolve_motor_frame(self, frame: MotorFrame, output: MotorFrame) -> MotorFrame:
        self._resolver.resolve_into(frame, output)
        return output

    def set_motor_target(self, frame: MotorFrame) -> None:
        resolved = MotorFrame.empty(self.robot_layout)
        self._resolver.resolve_into(frame, resolved)
        self.last_motor_frame = resolved
        self.applied_frames.append(
            MotorFrame.create(
                self.robot_layout,
                resolved.qpos,
                resolved.kp,
                resolved.kd,
                vel=resolved.vel,
                torque=resolved.torque,
            )
        )

    def request_state(
        self,
        state_name: str,
        *,
        trigger: str,
        transition: Any = None,
        delay: float = 0.0,
        force: bool = False,
    ) -> bool:
        self.state_requests.append(
            {
                "state_name": state_name,
                "trigger": trigger,
                "transition": transition,
                "delay": delay,
                "force": force,
            }
        )
        return True

    def preheat_model(self, model: object, command: object | None = None) -> None:
        self.preheated.append((model, None if command is None else np.array(command, copy=True)))

    def is_orientation_unsafe(self, quat_xyzw: object) -> bool:
        return self.unsafe_orientation


def _bind_logger(state: RobotControlState) -> _ListLogger:
    logger = _ListLogger()
    state._bind_logger(logger)
    return logger


def _quat_from_axis_angle_wxyz(axis: tuple[float, float, float], angle: float) -> np.ndarray:
    vec = np.asarray(axis, dtype=np.float64)
    vec = vec / np.linalg.norm(vec)
    half = angle / 2.0
    return np.array([math.cos(half), *(vec * math.sin(half))], dtype=np.float64)


# ===========================================================================
# 1. framework/mod_api_version.py
# ===========================================================================


def test_mod_api_version_parsing_and_constraint_matching() -> None:
    assert parse_numeric_version(MOD_API_VERSION) == (4, 0, 0)
    assert parse_numeric_version("1.2.3") == (1, 2, 3)

    for bad_ver in ("", "4.0-rc1", "v4.0", "4..0"):
        with pytest.raises(ValueError, match="numeric dot version"):
            parse_numeric_version(bad_ver)

    clauses = parse_version_constraint(">=4.0, <5.0.0, !=4.1")
    assert clauses == ((">=", (4, 0)), ("<", (5, 0, 0)), ("!=", (4, 1)))

    for bad_constraint in ("", "~=4.0", ">=4.0, bad", "==4.0a"):
        with pytest.raises(ValueError, match="unsupported version constraint"):
            parse_version_constraint(bad_constraint)

    assert version_matches("4.0.0", "==4.0")
    assert version_matches("4.2", ">=4.0.0, <=4.2.0, >4.1, <5")
    assert not version_matches("4.1.0", ">=4.0, !=4.1")
    assert not version_matches("5.0.0", ">=4.0, <5.0")


# ===========================================================================
# 2. framework/mod_api/frame.py
# ===========================================================================


def test_motor_frame_construction_immutability_isolation_and_validation() -> None:
    layout = JointLayout(("j0", "j1"))
    q = np.array([0.1, 0.2], dtype=np.float32)
    kp = np.array([20.0, 30.0], dtype=np.float32)
    kd = np.array([1.0, 2.0], dtype=np.float32)

    frame = MotorFrame.create(layout, q, kp, kd)
    # Mutating original arrays must not mutate MotorFrame.create copy
    q[0] = 99.0
    assert frame.qpos[0] == pytest.approx(0.1)
    np.testing.assert_allclose(frame.vel, [0.0, 0.0])
    np.testing.assert_allclose(frame.torque, [0.0, 0.0])

    # Unpacking iterates (qpos, kp, kd)
    u_q, u_kp, u_kd = frame
    np.testing.assert_allclose(u_q, frame.qpos)
    np.testing.assert_allclose(u_kp, frame.kp)
    np.testing.assert_allclose(u_kd, frame.kd)

    # In-place update writes MIT fields and zeroes omitted ones
    frame.update([1.0, 2.0], [10.0, 20.0], [0.5, 1.5], vel=[0.3, 0.4], torque=[-1.0, 1.0])
    np.testing.assert_allclose(frame.vel, [0.3, 0.4])
    np.testing.assert_allclose(frame.torque, [-1.0, 1.0])
    frame.update([3.0, 4.0], [10.0, 20.0], [0.5, 1.5])
    np.testing.assert_allclose(frame.vel, [0.0, 0.0])
    np.testing.assert_allclose(frame.torque, [0.0, 0.0])

    with pytest.raises(ValueError, match="shape"):
        MotorFrame(layout, np.zeros(3, dtype=np.float32), kp, kd)
    with pytest.raises(TypeError, match="float32"):
        MotorFrame(layout, np.zeros(2, dtype=np.float64), kp, kd)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="shapes must match"):
        MotorFrame.create(layout, [0.0], kp, kd)
    with pytest.raises(ValueError, match="vel"):
        MotorFrame.create(layout, [0.0, 0.0], kp, kd, vel=[0.0])
    with pytest.raises(ValueError, match="qpos"):
        frame.update([0.0], kp, kd)
    with pytest.raises(ValueError, match="torque"):
        frame.update([0.0, 0.0], kp, kd, torque=[0.0])


# ===========================================================================
# 3. framework/mod_api/geometry.py (physical 3D rotation invariants)
# ===========================================================================


def test_geometry_quaternion_algebra_rotation_matrix_and_round_trip() -> None:
    q_x90 = _quat_from_axis_angle_wxyz((1.0, 0.0, 0.0), math.pi / 2)
    q_y90 = _quat_from_axis_angle_wxyz((0.0, 1.0, 0.0), math.pi / 2)

    # q * conj(q) == identity
    np.testing.assert_allclose(
        quaternion_multiply(q_x90, quaternion_conjugate(q_x90)),
        [1.0, 0.0, 0.0, 0.0],
        atol=1e-12,
    )
    # 3D rotations do not commute
    q_xy = quaternion_multiply(q_x90, q_y90)
    q_yx = quaternion_multiply(q_y90, q_x90)
    assert not np.allclose(q_xy, q_yx)

    # Non-unit quaternion auto-normalized into proper SO(3) matrix
    R = quaternion_to_rotation_matrix(q_xy * 3.5)
    np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
    assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-12)

    # Cover all 4 matrix_to_quaternion_simple branches (trace>0, m00, m11, m22 max)
    test_quats = [
        _quat_from_axis_angle_wxyz((0.0, 0.0, 1.0), 0.4),  # trace > 0
        _quat_from_axis_angle_wxyz((1.0, 0.0, 0.0), math.pi),  # m00 max
        _quat_from_axis_angle_wxyz((0.0, 1.0, 0.0), math.pi),  # m11 max
        _quat_from_axis_angle_wxyz((0.0, 0.0, 1.0), math.pi),  # m22 max
    ]
    for q in test_quats:
        rot = quaternion_to_rotation_matrix(q)
        q_back = matrix_to_quaternion_simple(rot)
        rot_back = quaternion_to_rotation_matrix(q_back)
        np.testing.assert_allclose(rot_back, rot, atol=1e-10)


def test_geometry_gravity_yaw_inverse_rotate_and_euler() -> None:
    # Upright: gravity points along -Z in body frame
    upright = np.array([1.0, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(get_gravity_orientation(upright), [0.0, 0.0, -1.0], atol=1e-12)

    # Upside-down (180 deg around X): gravity points along +Z in body frame
    upside_down = _quat_from_axis_angle_wxyz((1.0, 0.0, 0.0), math.pi)
    out_buf = np.empty(3, dtype=np.float64)
    ret = get_gravity_orientation(upside_down, out=out_buf)
    assert ret is out_buf
    np.testing.assert_allclose(out_buf, [0.0, 0.0, 1.0], atol=1e-12)

    # Pitched forward +90 deg around Y: world -Z maps to body +X
    pitch_fwd = _quat_from_axis_angle_wxyz((0.0, 1.0, 0.0), math.pi / 2)
    np.testing.assert_allclose(get_gravity_orientation(pitch_fwd), [1.0, 0.0, 0.0], atol=1e-12)

    # quat_rotate_inverse agrees with R.T @ v: rotating world +X by inverse of +90deg Z gives -Y
    q_z90 = _quat_from_axis_angle_wxyz((0.0, 0.0, 1.0), math.pi / 2)
    v_world = np.array([1.0, 0.0, 0.0])
    v_body = quat_rotate_inverse(q_z90, v_world)
    np.testing.assert_allclose(v_body, [0.0, -1.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(v_body, quaternion_to_rotation_matrix(q_z90).T @ v_world, atol=1e-12)

    # yaw_quat extracts pure Z rotation from composite yaw*pitch*roll
    q_yaw = _quat_from_axis_angle_wxyz((0.0, 0.0, 1.0), 0.7)
    q_pitch = _quat_from_axis_angle_wxyz((0.0, 1.0, 0.0), 0.25)
    q_comp = quaternion_multiply(q_yaw, q_pitch)
    extracted = yaw_quat(q_comp)
    assert extracted[1] == 0.0 and extracted[2] == 0.0
    np.testing.assert_allclose(extracted, q_yaw, atol=1e-12)

    # quaternion_to_euler_array expects [x, y, z, w]
    q_wxyz = _quat_from_axis_angle_wxyz((0.0, 1.0, 0.0), 0.35)
    q_xyzw = np.array([q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]])
    euler = quaternion_to_euler_array(q_xyzw)
    np.testing.assert_allclose(euler, [0.0, 0.35, 0.0], atol=1e-12)


# ===========================================================================
# 4. framework/mod_api/composition.py
# ===========================================================================


def test_joint_command_composer_layering_and_validation() -> None:
    full = JointLayout(("hip", "arm", "head"))
    body = JointLayout(("hip", "arm"))
    arm = JointLayout(("arm",))
    head = JointLayout(("head",))

    body_buf = JointTargetBuffer(body)
    body_buf.update([0.1, 0.2], [100.0, 50.0], [5.0, 2.5])
    arm_buf = JointTargetBuffer(arm)
    arm_buf.update([-0.9], [40.0], [2.0])
    head_buf = JointTargetBuffer(head)
    head_buf.update([0.15], [16.0], [1.0])

    # Layer validation
    with pytest.raises(ValueError, match="non-empty string"):
        JointCommandLayer("", body_buf.view)
    with pytest.raises(TypeError, match="JointTargetView"):
        JointCommandLayer("bad", object())  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="bool"):
        JointCommandLayer("bad", body_buf.view, override=1)  # type: ignore[arg-type]

    # Composer validation
    with pytest.raises(TypeError, match="JointLayout"):
        JointCommandComposer(("hip",), [])  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="at least one layer"):
        JointCommandComposer(full, ())
    with pytest.raises(TypeError, match="JointCommandLayer"):
        JointCommandComposer(full, (object(),))  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="unique"):
        JointCommandComposer(
            full,
            (
                JointCommandLayer("dup", body_buf.view),
                JointCommandLayer("dup", head_buf.view),
            ),
        )
    with pytest.raises(ValueError, match="outside"):
        JointCommandComposer(
            body,
            (
                JointCommandLayer("body", body_buf.view),
                JointCommandLayer("head", head_buf.view),
            ),
        )
    with pytest.raises(ValueError, match="ownership conflicts"):
        JointCommandComposer(
            full,
            (
                JointCommandLayer("body", body_buf.view),
                JointCommandLayer("arm", arm_buf.view, override=False),
                JointCommandLayer("head", head_buf.view),
            ),
        )
    with pytest.raises(ValueError, match="do not cover"):
        JointCommandComposer(full, (JointCommandLayer("body", body_buf.view),))

    # Valid composition with identity base layer + override layer
    full_buf = JointTargetBuffer(full)
    full_buf.update([0.1, 0.2, 0.3], [100.0, 50.0, 15.0], [5.0, 2.5, 1.0])
    composer = JointCommandComposer(
        full,
        (
            JointCommandLayer("base", full_buf.view),
            JointCommandLayer("arm_override", arm_buf.view, override=True),
        ),
    )
    frame = composer.compose()
    assert frame is composer.frame
    np.testing.assert_allclose(frame.qpos, [0.1, -0.9, 0.3])
    np.testing.assert_allclose(frame.kp, [100.0, 40.0, 15.0])

    # Dynamic update to underlying buffer is immediately reflected on next compose()
    arm_buf.update_position([-0.5])
    composer.compose()
    np.testing.assert_allclose(frame.qpos, [0.1, -0.5, 0.3])

    # Layout mutation after compilation is rejected
    arm_buf.view.layout = JointLayout(("hip",))
    with pytest.raises(ValueError, match="changed layout"):
        composer.compose()


# ===========================================================================
# 5. framework/mod_api/{mod,node,resource}.py
# ===========================================================================


@dataclass(frozen=True)
class _SampleStateParams:
    required_count: int
    gain: float = 1.5
    enabled: bool = True
    tag: Optional[str] = None
    items: list = field(default_factory=list)


@dataclass(frozen=True)
class _BadUnionParams:
    mixed: int | str = 1


@dataclass(frozen=True)
class _BadAnnotationParams:
    raw: Any = 1


def test_state_build_context_scalar_and_dataclass_params() -> None:
    ctx = StateBuildContext(
        name="demo",
        state_id=7,
        params={
            "count": 3,
            "gain": 2,
            "label": "ok",
            "flag": False,
            "extra_dict": {"k": 1},
        },
    )
    assert ctx.int_param("count", 0) == 3
    assert ctx.float_param("gain", 0.0) == 2.0
    assert ctx.string_param("label", "") == "ok"
    assert ctx.bool_param("flag", True) is False
    assert ctx.param("extra_dict", dict, {}) == {"k": 1}
    ctx.finish()

    # Unknown parameter rejected by finish()
    ctx_unknown = StateBuildContext("demo", 1, {"unused": 1})
    with pytest.raises(ValueError, match="unknown params"):
        ctx_unknown.finish()

    # Type rejections including bool-is-not-int/float
    bad_ctx = StateBuildContext("demo", 1, {"b": True, "s": 123, "f": "no"})
    with pytest.raises(ValueError, match="integer"):
        bad_ctx.int_param("b", 0)
    with pytest.raises(ValueError, match="number"):
        bad_ctx.float_param("b", 0.0)
    with pytest.raises(ValueError, match="string"):
        bad_ctx.string_param("s", "")
    with pytest.raises(ValueError, match="boolean"):
        bad_ctx.bool_param("s", False)
    with pytest.raises(ValueError, match="must be dict"):
        bad_ctx.param("f", dict, {})

    # dataclass_params valid cases (including Optional None and int->float promotion)
    dc_ctx = StateBuildContext(
        "demo",
        1,
        {"required_count": 4, "gain": 2, "enabled": False, "tag": None, "items": ["a"]},
    )
    parsed = dc_ctx.dataclass_params(_SampleStateParams)
    assert parsed == _SampleStateParams(4, 2.0, False, None, ["a"])
    dc_ctx.finish()

    dc_ctx2 = StateBuildContext("demo", 1, {"required_count": 1, "tag": "hi"})
    assert dc_ctx2.dataclass_params(_SampleStateParams).tag == "hi"

    with pytest.raises(TypeError, match="expects a dataclass"):
        dc_ctx.dataclass_params(dict)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="missing required param"):
        StateBuildContext("demo", 1, {}).dataclass_params(_SampleStateParams)
    with pytest.raises(ValueError, match="must be a string"):
        StateBuildContext("demo", 1, {"required_count": 1, "tag": 99}).dataclass_params(
            _SampleStateParams
        )
    with pytest.raises(TypeError, match="unsupported union"):
        StateBuildContext("demo", 1, {"mixed": 1}).dataclass_params(_BadUnionParams)
    with pytest.raises(TypeError, match="unsupported annotation"):
        StateBuildContext("demo", 1, {"raw": 1}).dataclass_params(_BadAnnotationParams)


def test_resource_and_node_asset_boundary_and_handles(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="namespaced"):
        ResourceKey("no_namespace")

    mod_root = tmp_path / "com.example.mod"
    assets_dir = mod_root / "assets"
    assets_dir.mkdir(parents=True)
    model_file = assets_dir / "policy.onnx"
    model_file.write_bytes(b"fake")
    secret_file = tmp_path / "secret.txt"
    secret_file.write_text("secret", encoding="utf-8")

    # ResourceLoadContext and NodeBuildContext enforce assets/ containment
    res_ctx = ResourceLoadContext("com.example.mod", mod_root)
    node_ctx = NodeBuildContext("com.example.mod", "n1", "node_1", mod_root, {})
    assert res_ctx.asset("assets/policy.onnx") == model_file.resolve()
    assert node_ctx.asset("assets/policy.onnx") == model_file.resolve()

    for ctx_obj in (res_ctx, node_ctx):
        with pytest.raises(ValueError, match="assets folder"):
            ctx_obj.asset("../secret.txt")
        with pytest.raises(FileNotFoundError, match="does not exist"):
            ctx_obj.asset("assets/missing.onnx")

    # ModLoadContext + ResourceHandle delegation
    registry = _InMemoryResourceRegistry()
    mod_ctx = ModLoadContext("com.example.mod", mod_root, registry)
    key = ResourceKey[str]("com.example.mod/greeting")
    mod_ctx.register_resource(key, lambda _c: "hello", policy="on_demand")
    assert registry.registered[key]["policy"] == "on_demand"

    handle = mod_ctx.resource(key)
    assert handle.key == key
    assert handle.status == "unloaded"
    handle.request()
    assert registry.requested == [key]

    registry.provide(key, "hello")
    assert handle.status == "ready"
    assert handle.get() == "hello"
    assert handle.error is None


# ===========================================================================
# 6. framework/mod_api/{state,states}.py
# ===========================================================================


class _DemoPoseState(PoseState[float]):
    def __init__(self, name: str, state_id: int, target: float, *, provide_gains: bool = True) -> None:
        super().__init__(name, state_id, params=target)
        self._provide_gains = provide_gains

    def gains(self, ctx: Any) -> tuple[object, object]:
        if not self._provide_gains:
            return super().gains(ctx)
        n = ctx.robot_layout.dof_num
        return np.full(n, 40.0, dtype=np.float32), np.full(n, 2.0, dtype=np.float32)

    def target_position(self, ctx: Any) -> object:
        return np.full(ctx.robot_layout.dof_num, self.params or 0.0, dtype=np.float32)


class _DemoProceduralState(ProceduralState[None]):
    def gains(self, ctx: Any) -> tuple[object, object]:
        n = ctx.robot_layout.dof_num
        return np.full(n, 30.0, dtype=np.float32), np.full(n, 1.5, dtype=np.float32)

    def compute_frame(self, ctx: Any, elapsed: float) -> MotorFrame:
        return self.frame(ctx, np.full(ctx.robot_layout.dof_num, elapsed, dtype=np.float32))


class _DemoPolicyState(PolicyState[_DeterministicPolicy]):
    def __init__(self, name: str, state_id: int, policy: ResourceHandle[_DeterministicPolicy]) -> None:
        super().__init__(name, state_id, policy)
        self.reset_calls = 0

    def reset_policy(self, ctx: Any, policy: _DeterministicPolicy) -> None:
        self.reset_calls += 1
        policy.reset(ctx.inference_frame)

    def policy_entry_position(self, ctx: Any, policy: _DeterministicPolicy) -> object:
        return policy.default_target.position

    def infer_position(
        self, ctx: Any, policy: _DeterministicPolicy, dt: float, *, advance: bool
    ) -> object:
        return policy.step(ctx.inference_frame, dt, advance=advance).joints.position


def test_robot_control_state_cmd_vel_profiling_caching_and_logger() -> None:
    ctx = _FakeRobotControlContext(JointLayout(("j0", "j1")))
    state = _DemoPoseState("pose", 1, 0.5)

    # Accessing unbound logger raises RuntimeError
    with pytest.raises(RuntimeError, match="logger is not bound"):
        _ = state.logger

    logger = _bind_logger(state)
    state.on_bind(ctx)
    state.on_unbind(ctx)
    assert state.is_available(ctx) is True
    assert state.on_action(ctx, "unknown") is False

    # No speed profile configured -> zero command published
    ctx.current_raw_cmd_vel[:] = [2.0, 2.0, 2.0]
    np.testing.assert_allclose(state.get_cmd_vel(ctx), [0.0, 0.0, 0.0])

    # Unknown speed profile -> warns once, returns zeros
    state.speed_profile_name = "missing_profile"
    np.testing.assert_allclose(state.get_cmd_vel(ctx), [0.0, 0.0, 0.0])
    np.testing.assert_allclose(state.get_cmd_vel(ctx), [0.0, 0.0, 0.0])
    warnings_logged = [m for lvl, m in logger.records if lvl == "warning"]
    assert len(warnings_logged) == 1

    # Valid speed profile scales and clamps, and publishes into ctx.current_cmd_vel
    state.speed_profile_name = "walk"
    ctx.current_raw_cmd_vel[:] = [2.0, -2.0, 0.5]
    cmd = state.get_cmd_vel(ctx)
    # vx=2*0.5=1.0 -> clamped to 0.6; vy=-2*0.5=-1.0 -> clamped to -0.3; yaw=0.5
    np.testing.assert_allclose(cmd, [0.6, -0.3, 0.5])
    np.testing.assert_allclose(ctx.current_cmd_vel, [0.6, -0.3, 0.5])


def test_pose_procedural_policy_and_motion_replay_base_states() -> None:
    layout = JointLayout(("j0", "j1"))
    ctx = _FakeRobotControlContext(layout)

    # PoseState
    no_gains = _DemoPoseState("no_gains", 1, 0.5, provide_gains=False)
    with pytest.raises(NotImplementedError, match="override gains"):
        no_gains.get_entry_frame(ctx)

    pose = _DemoPoseState("pose", 2, 0.75)
    pose.on_update(ctx, 0.02)
    np.testing.assert_allclose(ctx.applied_frames[-1].qpos, [0.75, 0.75])
    np.testing.assert_allclose(ctx.applied_frames[-1].kp, [40.0, 40.0])

    # ProceduralState: preview advance=False must not advance elapsed
    proc = _DemoProceduralState("proc", 3)
    proc.on_enter(ctx)
    np.testing.assert_allclose(proc.get_entry_frame(ctx).qpos, [0.0, 0.0])
    np.testing.assert_allclose(proc.sample_running_frame(ctx, 0.1, advance=False).qpos, [0.0, 0.0])
    assert proc.elapsed == 0.0
    proc.on_update(ctx, 0.1)
    assert proc.elapsed == pytest.approx(0.1)
    proc.on_update(ctx, 0.1)
    np.testing.assert_allclose(ctx.applied_frames[-1].qpos, [0.1, 0.1])

    # PolicyState: prepare resets + preheats, enter resets, preview does not advance cursor
    reg = _InMemoryResourceRegistry()
    policy = _DeterministicPolicy(layout, base_pos=0.1, step_inc=0.2, total_frames=3)
    handle = reg.provide(ResourceKey("test/p"), policy)
    pstate = _DemoPolicyState("pol", 4, handle)
    assert pstate.policy is policy
    assert pstate.required_resources == (handle,)
    pstate.on_prepare(ctx, pose)
    assert pstate.reset_calls == 1
    assert ctx.preheated[-1][0] is policy
    pstate.on_enter(ctx)
    assert pstate.reset_calls == 2
    np.testing.assert_allclose(pstate.get_entry_frame(ctx).qpos, [0.1, 0.1])
    np.testing.assert_allclose(pstate.sample_running_frame(ctx, 0.02, advance=False).qpos, [0.1, 0.1])
    assert policy.cursor == 0
    pstate.on_update(ctx, 0.02)
    assert policy.cursor == 1

    # PolicyState.policy_gains fallback to policy.kps / kds when output.joints absent
    class _LegacyPolicy:
        kps = np.array([11.0, 12.0], dtype=np.float32)
        kds = np.array([1.0, 2.0], dtype=np.float32)

    kp_fb, kd_fb = pstate.policy_gains(ctx, _LegacyPolicy())  # type: ignore[arg-type]
    np.testing.assert_allclose(kp_fb, [11.0, 12.0])
    np.testing.assert_allclose(kd_fb, [1.0, 2.0])

    # MotionReplayState: pause toggle, advance gating, finish transition request
    replay_pol = _DeterministicPolicy(layout, base_pos=0.0, step_inc=0.1, total_frames=2)
    replay_handle = reg.provide(ResourceKey("test/replay"), replay_pol)
    replay = MotionReplayState(
        "replay",
        5,
        replay_handle,
        finish_state="com.bxi.basic_actions/normal",
        finish_trigger="done",
        end_frame_trim=0,
        end_transition="blend",
    )
    replay.on_prepare(ctx, pose)
    replay.on_enter(ctx)
    assert replay.get_entry_frame(ctx).layout == layout
    assert replay.on_action(ctx, "other") is False
    assert replay.on_action(ctx, "toggle_pause") is True
    assert replay.playing is False
    replay.on_update(ctx, 0.02)
    assert replay_pol.cursor == 0  # paused -> cursor frozen

    assert replay.on_action(ctx, "toggle_pause") is True
    replay.on_update(ctx, 0.02)
    assert replay_pol.cursor == 1
    assert not ctx.state_requests
    replay.on_update(ctx, 0.02)
    assert replay_pol.cursor == 2
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/normal"
    assert ctx.state_requests[-1]["trigger"] == "done"
    assert ctx.state_requests[-1]["transition"] == "blend"


# ===========================================================================
# 7. All 17 mods/**/*.py: Safety invariants, behaviors & plugin factories
# ===========================================================================


def test_basic_actions_safety_states_zero_torque_imu_protection_pd_brake_initial_pos() -> None:
    basic = _load_mod_plugin("com.bxi.basic_actions")
    ctx = _FakeRobotControlContext(ELF3_RESET_JOINTS)
    current_q = np.linspace(-0.5, 0.5, 31, dtype=np.float64)
    ctx.set_joint_positions(current_q)

    # ZeroTorqueState: kp=0, kd=0, vel=0, torque=0, qpos tracks live joint position
    zt = basic.ZeroTorqueState("zero_torque", 0)
    zt.on_update(ctx, 0.02)
    f_zt = ctx.applied_frames[-1]
    np.testing.assert_allclose(f_zt.qpos, current_q, atol=1e-6)
    np.testing.assert_array_equal(f_zt.kp, 0.0)
    np.testing.assert_array_equal(f_zt.kd, 0.0)
    np.testing.assert_array_equal(f_zt.vel, 0.0)
    np.testing.assert_array_equal(f_zt.torque, 0.0)
    assert zt.get_entry_frame(ctx).layout == ELF3_RESET_JOINTS
    assert zt.sample_running_frame(ctx, 0.02, advance=True).layout == ELF3_RESET_JOINTS

    # ImuProtectionState: rejects negative gains; latches enter pose and ignores subsequent motion
    with pytest.raises(ValueError, match="non-negative"):
        basic.ImuProtectionState("imu_bad", 1, kp=-1.0, kd=1.0)
    with pytest.raises(ValueError, match="non-negative"):
        basic.ImuProtectionState("imu_bad", 1, kp=10.0, kd=-0.5)

    imu = basic.ImuProtectionState("imu_protection", 1, kp=20.0, kd=1.0)
    imu_log = _bind_logger(imu)
    # Calling get_entry_frame before explicit on_enter auto-latches current pose
    entry = imu.get_entry_frame(ctx)
    np.testing.assert_allclose(entry.qpos, current_q, atol=1e-6)
    np.testing.assert_array_equal(entry.kp, 20.0)
    np.testing.assert_array_equal(entry.kd, 1.0)
    assert any(lvl == "error" for lvl, _ in imu_log.records)

    # Move joints after latching: ImuProtectionState MUST hold latched pose, not drift
    ctx.set_joint_positions(current_q + 1.0)
    imu.on_update(ctx, 0.02)
    np.testing.assert_allclose(ctx.applied_frames[-1].qpos, current_q, atol=1e-6)
    np.testing.assert_allclose(
        imu.sample_running_frame(ctx, 0.02, advance=True).qpos, current_q, atol=1e-6
    )

    # PdBrakeState: emits policy.default_target expanded to 31 joints with head defaults
    reg = _InMemoryResourceRegistry()
    pol = _DeterministicPolicy(ELF3_POLICY_JOINTS, base_pos=-0.25, kp=150.0, kd=6.0)
    pol_handle = reg.provide(basic.NORMAL_POLICY, pol)
    brake = basic.PdBrakeState("pd_brake", 2, pol_handle)
    brake.on_update(ctx, 0.02)
    f_brake = ctx.applied_frames[-1]
    np.testing.assert_allclose(f_brake.qpos[:29], -0.25)
    np.testing.assert_allclose(f_brake.kp[:29], 150.0)
    np.testing.assert_allclose(f_brake.kd[:29], 6.0)
    assert brake.get_entry_frame(ctx).layout == ELF3_POLICY_JOINTS
    assert brake.sample_running_frame(ctx, 0.02, advance=False).layout == ELF3_POLICY_JOINTS

    # InitialPosState: 29 zero target positions + strictly positive stiffness/damping
    init_pos = basic.InitialPosState("initial_pos", 3)
    init_pos.on_update(ctx, 0.02)
    f_init = ctx.applied_frames[-1]
    np.testing.assert_allclose(f_init.qpos, 0.0)
    assert np.all(f_init.kp > 0.0)
    assert np.all(f_init.kd > 0.0)
    assert init_pos.get_entry_frame(ctx).layout == ELF3_POLICY_JOINTS
    assert init_pos.sample_running_frame(ctx, 0.02, advance=True).layout == ELF3_POLICY_JOINTS


def test_normal_normal_run_and_amp_run_states() -> None:
    from geometry_msgs.msg import Twist

    basic = _load_mod_plugin("com.bxi.basic_actions")
    reg = _InMemoryResourceRegistry()
    ctx = _FakeRobotControlContext(ELF3_RESET_JOINTS)

    # --- NormalState ---
    pol_norm = _DeterministicPolicy(ELF3_POLICY_JOINTS, base_pos=0.1, step_inc=0.05)
    standing = _DeterministicPolicy(ELF3_POLICY_JOINTS)
    norm_state = basic.NormalState(
        "normal", 10, reg.provide(basic.NORMAL_POLICY, pol_norm),
        reg.provide(basic.STANDING_POLICY, standing),
    )
    norm_state.speed_profile_name = "walk"
    norm_log = _bind_logger(norm_state)

    norm_state.on_bind(ctx)
    assert len(ctx.ros_node.subscriptions) == 1
    sub = ctx.ros_node.subscriptions[0]
    assert sub.topic == "/cmd_vel"

    norm_state.on_prepare(ctx, norm_state)
    assert ctx.preheated[-1][0] is pol_norm
    norm_state.on_enter(ctx)

    # Manual control uses speed profile
    ctx.current_raw_cmd_vel[:] = [1.0, 0.0, 0.5]
    np.testing.assert_allclose(norm_state.get_cmd_vel(ctx), [0.5, 0.0, 0.5])

    # Toggle navigation control -> reads /cmd_vel with safety clamp [-1,1]x[-0.5,0.5]x[-1.5,1.5]
    assert norm_state.on_action(ctx, "unknown") is False
    assert norm_state.on_action(ctx, "toggle_navigation_control") is True

    twist = Twist()
    twist.linear.x = 5.0
    twist.linear.y = -2.0
    twist.angular.z = 3.0
    sub.callback(twist)
    np.testing.assert_allclose(norm_state.get_cmd_vel(ctx), [1.0, -0.5, 1.5])

    # Non-finite Twist is rejected and previous valid command is preserved; warns once
    bad_twist = Twist()
    bad_twist.linear.x = float("nan")
    sub.callback(bad_twist)
    sub.callback(bad_twist)
    np.testing.assert_allclose(norm_state.get_cmd_vel(ctx), [1.0, -0.5, 1.5])
    assert sum(1 for lvl, _ in norm_log.records if lvl == "warning") == 1

    # Normal update advances policy and emits frame
    assert norm_state.get_entry_frame(ctx).layout == ELF3_POLICY_JOINTS
    norm_state.on_update(ctx, 0.02)
    assert pol_norm.cursor == 1
    assert len(ctx.applied_frames) == 1

    # Orientation unsafe immediately requests zero_torque without stepping policy
    ctx.unsafe_orientation = True
    norm_state.on_update(ctx, 0.02)
    assert pol_norm.cursor == 1
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/zero_torque"
    assert ctx.state_requests[-1]["trigger"] == "safety"

    # Toggle back and unbind cleanly destroys subscription
    assert norm_state.on_action(ctx, "toggle_navigation_control") is True
    norm_state.on_unbind(ctx)
    assert sub.destroyed is True

    # --- NormalRunState ---
    ctx.unsafe_orientation = False
    ctx.state_requests.clear()
    pol_nrun = _DeterministicPolicy(ELF3_POLICY_JOINTS)
    nrun = basic.NormalRunState("normal_run", 11, reg.provide(basic.NORMAL_RUN_POLICY, pol_nrun))
    nrun.on_prepare(ctx, norm_state)
    nrun.on_enter(ctx)
    assert pol_nrun.reset_count == 1
    assert nrun.get_entry_frame(ctx).layout == ELF3_POLICY_JOINTS
    nrun.on_update(ctx, 0.02)
    assert pol_nrun.cursor == 1
    ctx.unsafe_orientation = True
    nrun.on_update(ctx, 0.02)
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/zero_torque"

    # --- AmpRunState (low-pass filter on vx/vy, instant yaw) ---
    ctx.unsafe_orientation = False
    ctx.state_requests.clear()
    pol_amp = _DeterministicPolicy(ELF3_POLICY_JOINTS)
    amp = basic.AmpRunState("amp_run", 12, reg.provide(basic.AMP_RUN_POLICY, pol_amp))
    amp.speed_profile_name = "walk"
    amp.on_prepare(ctx, norm_state)
    amp.on_enter(ctx)
    assert amp.get_entry_frame(ctx).layout == ELF3_POLICY_JOINTS

    ctx.current_raw_cmd_vel[:] = [1.0, 0.4, 0.8]  # profiled -> [0.5, 0.2, 0.8]
    amp.on_update(ctx, 0.02)
    # First step: vx = 0.02 * 0.5 = 0.01, vy = 0.02 * 0.2 = 0.004, yaw = 0.8 (instant)
    np.testing.assert_allclose(ctx.current_cmd_vel, [0.01, 0.004, 0.8], atol=1e-5)
    amp.on_update(ctx, 0.02)
    assert ctx.current_cmd_vel[0] > 0.01  # monotonically approaching target

    ctx.unsafe_orientation = True
    amp.on_update(ctx, 0.02)
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/zero_torque"


def test_applause_hello_and_dance_states(tmp_path: Path) -> None:
    basic = _load_mod_plugin("com.bxi.basic_actions")
    reg = _InMemoryResourceRegistry()
    ctx = _FakeRobotControlContext(ELF3_RESET_JOINTS)

    # --- load_clip validation & trimming ---
    bad_pkl = tmp_path / "bad.pkl"
    bad_pkl.write_bytes(pickle.dumps([1, 2, 3]))
    with pytest.raises(ValueError, match="must contain a map"):
        basic.load_clip(bad_pkl, start_frame=0, tail_trim_frames=0)

    good_pkl = tmp_path / "clip.pkl"
    dof_pos = np.arange(5 * 29, dtype=np.float32).reshape(5, 29) * 0.01
    good_pkl.write_bytes(pickle.dumps({"dof_pos": dof_pos, "fps": 50.0}))

    with pytest.raises(ValueError, match="empty after trimming"):
        basic.load_clip(good_pkl, start_frame=3, tail_trim_frames=3)

    clip = basic.load_clip(good_pkl, start_frame=1, tail_trim_frames=1)
    assert clip.positions.shape == (3, 14)
    assert clip.fps == 50.0
    np.testing.assert_allclose(clip.positions[0], dof_pos[1, -14:])

    # --- ApplauseState: lower body from policy, 14 arm joints from clip ---
    pol_noarm = _DeterministicPolicy(ELF3_POLICY_JOINTS, base_pos=0.1, step_inc=0.0)
    applause = basic.ApplauseState(
        "applause",
        20,
        reg.provide(basic.WITHOUT_ARM_POLICY, pol_noarm),
        reg.provide(basic.APPLAUSE_CLIP, clip),
    )
    applause.on_prepare(ctx, applause)
    applause.on_enter(ctx)

    entry = applause.get_entry_frame(ctx)
    np.testing.assert_allclose(entry.qpos[:15], 0.1)
    np.testing.assert_allclose(entry.qpos[-14:], clip.positions[0])

    # Pause freezes clip cursor
    assert applause.on_action(ctx, "bad") is False
    assert applause.on_action(ctx, "toggle_pause") is True
    applause.on_update(ctx, 0.02)
    assert applause.frame == 0.0

    # Resume and play all 3 frames at 50 Hz (1 frame per 0.02 s) -> triggers normal
    assert applause.on_action(ctx, "toggle_pause") is True
    for _ in range(3):
        applause.on_update(ctx, 0.02)
    assert not ctx.state_requests
    applause.on_update(ctx, 0.02)
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/normal"
    assert ctx.state_requests[-1]["trigger"] == "applause_finished"

    ctx.unsafe_orientation = True
    applause.on_update(ctx, 0.02)
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/zero_torque"

    # --- HelloState: 3-layer composer (policy + right-arm wave + head) & 50-frame kp ramp ---
    ctx.unsafe_orientation = False
    ctx.state_requests.clear()
    pol_hello = _DeterministicPolicy(ELF3_POLICY_JOINTS, base_pos=0.2, step_inc=0.0, kp=60.0)
    hello = basic.HelloState("hello", 21, reg.provide(basic.WITHOUT_ARM_POLICY, pol_hello))
    with pytest.raises(RuntimeError, match="has not been prepared"):
        hello.get_entry_frame(ctx)

    hello.on_prepare(ctx, hello)
    hello.on_enter(ctx)
    h_entry = hello.get_entry_frame(ctx)
    assert h_entry.layout.dof_num == 31
    assert h_entry.qpos[h_entry.layout.index("r_shoulder_y_joint")] == pytest.approx(-0.9)
    assert h_entry.qpos[h_entry.layout.index("head_z_joint")] == pytest.approx(0.0)

    # At shaketime=0, wave joints kp is scaled by 0/50 == 0
    hello.on_update(ctx, 0.02)
    f0 = ctx.applied_frames[-1]
    assert f0.kp[ELF3_RESET_JOINTS.index("r_shoulder_y_joint")] == pytest.approx(0.0)
    assert f0.kp[ELF3_RESET_JOINTS.index("l_hip_y_joint")] == pytest.approx(60.0)

    # After 25 frames, wave joints kp is scaled by 25/50 == 0.5 -> 30.0
    for _ in range(24):
        hello.on_update(ctx, 0.02)
    hello.on_update(ctx, 0.02)
    f25 = ctx.applied_frames[-1]
    assert f25.kp[ELF3_RESET_JOINTS.index("r_shoulder_y_joint")] == pytest.approx(30.0)
    assert f25.qpos[ELF3_RESET_JOINTS.index("head_z_joint")] != 0.0

    # Pause freezes shaketime
    assert hello.on_action(ctx, "nope") is False
    assert hello.on_action(ctx, "toggle_pause") is True
    frozen_time = hello.shaketime
    hello.on_update(ctx, 0.02)
    assert hello.shaketime == frozen_time

    ctx.unsafe_orientation = True
    hello.on_update(ctx, 0.02)
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/zero_torque"

    # --- DanceState: pause keeps advance=True while freezing advance_motion ---
    ctx.unsafe_orientation = False
    ctx.state_requests.clear()
    pol_dance = _DeterministicPolicy(ELF3_POLICY_JOINTS, total_frames=102)
    dance = basic.DanceState(
        "dance", 22, reg.provide(basic.DANCE_POLICY, pol_dance), start_frame=100
    )
    _bind_logger(dance)
    dance.on_prepare(ctx, dance)
    assert pol_dance.start_frame == 100
    dance.on_enter(ctx)
    assert dance.get_entry_frame(ctx).layout == ELF3_POLICY_JOINTS

    # Preview sample uses advance=False, advance_motion=False
    dance.sample_running_frame(ctx, 0.02, advance=False)
    assert pol_dance.step_calls[-1] == (False, False)

    # Toggle pause: update sends advance=True, advance_motion=False
    assert dance.on_action(ctx, "bad") is False
    assert dance.on_action(ctx, "toggle_pause") is True
    dance.on_update(ctx, 0.02)
    assert pol_dance.step_calls[-1] == (True, False)
    assert pol_dance.cursor == 100

    # Resume and advance to completion (100 -> 101 -> 102)
    assert dance.on_action(ctx, "toggle_pause") is True
    dance.on_update(ctx, 0.02)
    dance.on_update(ctx, 0.02)
    assert pol_dance.finished() is True
    assert dance.sample_running_frame(ctx, 0.02, advance=True) is None

    # Finished update resets policy and requests normal with sample_from=False
    dance.on_update(ctx, 0.02)
    assert pol_dance.reset_count == 1
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/normal"
    assert ctx.state_requests[-1]["transition"]["sample_from"] is False

    # Safety check while running
    ctx.unsafe_orientation = True
    dance.on_update(ctx, 0.02)
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/zero_torque"


def test_recover_state_pitch_selection_rejection_and_completion() -> None:
    basic = _load_mod_plugin("com.bxi.basic_actions")
    reg = _InMemoryResourceRegistry()
    ctx = _FakeRobotControlContext(ELF3_RESET_JOINTS)

    back_pol = _DeterministicPolicy(ELF3_POLICY_JOINTS, base_pos=0.3, total_frames=295)
    face_pol = _DeterministicPolicy(ELF3_POLICY_JOINTS, base_pos=-0.3, total_frames=355)
    recover = basic.RecoverState(
        "recover",
        30,
        reg.provide(basic.RECOVER_POLICY, back_pol),
        reg.provide(basic.RECOVER_FACE_POLICY, face_pol),
    )

    _bind_logger(recover)

    # Upright pose (pitch = 0): unavailable, rejected on enter -> requests zero_torque
    ctx.current_quat_xyzw[:] = [0.0, 0.0, 0.0, 1.0]
    assert recover.is_available(ctx) is False
    recover.on_prepare(ctx, recover)
    assert recover.motion_selected is False
    with pytest.raises(RuntimeError, match="has not been selected"):
        _ = recover.policy
    # Fallback entry frame copies last_motor_frame; sample returns None; update is no-op
    np.testing.assert_allclose(recover.get_entry_frame(ctx).kp, ctx.last_motor_frame.kp)
    assert recover.sample_running_frame(ctx, 0.02, advance=True) is None
    recover.on_update(ctx, 0.02)
    recover.on_enter(ctx)
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/zero_torque"
    assert ctx.state_requests[-1]["trigger"] == "recover_pose_rejected"

    # Face-down fall (pitch = -60 deg < -45 deg): selects face_policy (end_frame=355, trim=20)
    q_face = _quat_from_axis_angle_wxyz((0.0, 1.0, 0.0), -math.pi / 3)
    ctx.current_quat_xyzw[:] = [q_face[1], q_face[2], q_face[3], q_face[0]]
    assert recover.is_available(ctx) is True
    recover.on_prepare(ctx, recover)
    assert recover.policy is face_pol
    assert face_pol.end_frame == 355
    assert recover.end_frame_trim == 20
    recover.on_enter(ctx)
    np.testing.assert_allclose(recover.get_entry_frame(ctx).qpos, -0.3)

    # Step once and then jump to trimmed end (355 - 20 = 335) -> requests normal
    recover.on_update(ctx, 0.02)
    assert face_pol.cursor == 1
    face_pol.cursor = 335
    recover.on_update(ctx, 0.02)
    assert ctx.state_requests[-1]["state_name"] == "com.bxi.basic_actions/normal"
    assert ctx.state_requests[-1]["trigger"] == "recover_finished"

    # Back-down fall (pitch = +60 deg > +45 deg): selects back_policy (end_frame=295, trim=0)
    q_back = _quat_from_axis_angle_wxyz((0.0, 1.0, 0.0), math.pi / 3)
    ctx.current_quat_xyzw[:] = [q_back[1], q_back[2], q_back[3], q_back[0]]
    assert recover.is_available(ctx) is True
    recover.on_prepare(ctx, recover)
    assert recover.policy is back_pol
    assert back_pol.end_frame == 295
    assert recover.end_frame_trim == 0


def test_lie_down_back_flip_and_forward_flip_states() -> None:
    basic = _load_mod_plugin("com.bxi.basic_actions")
    back_flip_mod = _load_mod_plugin("com.bxi.back_flip")
    forward_flip_mod = _load_mod_plugin("com.bxi.forward_flip")

    reg = _InMemoryResourceRegistry()
    ctx = _FakeRobotControlContext(ELF3_RESET_JOINTS)

    specs = [
        (
            basic.LieDownState,
            basic.LIE_DOWN_POLICY,
            "com.bxi.basic_actions/pd_brake",
            "lie_down_finished",
            225,
        ),
        (
            back_flip_mod.BackFlipState,
            back_flip_mod.POLICY,
            "com.bxi.basic_actions/normal",
            "back_flip_finished",
            30,
        ),
        (
            forward_flip_mod.ForwardFlipState,
            forward_flip_mod.POLICY,
            "com.bxi.basic_actions/normal",
            "forward_flip_finished",
            125,
        ),
    ]
    for state_cls, key, finish_state, finish_trigger, trim in specs:
        ctx.state_requests.clear()
        pol = _DeterministicPolicy(ELF3_POLICY_JOINTS, total_frames=trim + 1)
        state = state_cls(state_cls.__name__, 40, reg.provide(key, pol))
        state.on_prepare(ctx, state)
        state.on_enter(ctx)
        # Step 1 advances cursor from 0 -> 1 == (total_frames - trim) -> finishes
        state.on_update(ctx, 0.02)
        assert ctx.state_requests[-1]["state_name"] == finish_state
        assert ctx.state_requests[-1]["trigger"] == finish_trigger


def test_all_three_mod_plugins_register_resources_and_build_states(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    basic = _load_mod_plugin("com.bxi.basic_actions")
    back_flip = _load_mod_plugin("com.bxi.back_flip")
    forward_flip = _load_mod_plugin("com.bxi.forward_flip")

    # --- com.bxi.basic_actions plugin ---
    reg_basic = _InMemoryResourceRegistry()
    mod_basic = basic.create_mod(
        ModLoadContext("com.bxi.basic_actions", MODS_ROOT / "com.bxi.basic_actions", reg_basic)
    )
    assert isinstance(mod_basic, ModDefinition)
    assert reg_basic.registered[basic.NORMAL_POLICY]["policy"] == "startup"
    assert reg_basic.registered[basic.DANCE_POLICY]["policy"] == "on_demand"
    assert set(mod_basic.state_factories) == {
        "normal",
        "zero_torque",
        "imu_protection",
        "pd_brake",
        "initial_pos",
        "dance",
        "recover",
        "amp_run",
        "normal_run",
        "applause",
        "hello",
        "lie_down",
    }

    # Build every declared state through StateBuildContext to verify factory wiring
    for name, factory in mod_basic.state_factories.items():
        params: dict[str, object] = {}
        if name == "imu_protection":
            params = {"kp": 15.0, "kd": 1.5}
        elif name == "dance":
            params = {"start_frame": 80}
        bctx = StateBuildContext(name, 1, params)
        built = factory(bctx)
        bctx.finish()
        assert isinstance(built, RobotControlState)

    # Verify every registered resource loader resolves real mod assets & passes expected kwargs
    load_calls: list[tuple[str, tuple[Any, ...], dict[str, Any]]] = []

    def _capture(tag: str) -> Callable[..., dict[str, Any]]:
        def _fn(*args: Any, **kwargs: Any) -> dict[str, Any]:
            load_calls.append((tag, args, kwargs))
            return {"tag": tag, "args": args, "kwargs": kwargs}

        return _fn

    monkeypatch.setattr(basic, "HumanoidGaitPolicyLiteIsaaclab", _capture("gait"))
    monkeypatch.setattr(basic, "NormalMotionPolicyMjlab", _capture("normal_run"))
    monkeypatch.setattr(basic, "DanceMotionPolicyGravityIsaaclabV3", _capture("dance_v3"))
    monkeypatch.setattr(basic, "load_clip", _capture("clip"))

    res_ctx_basic = ResourceLoadContext(
        "com.bxi.basic_actions", MODS_ROOT / "com.bxi.basic_actions"
    )
    for key, meta in reg_basic.registered.items():
        loaded = meta["factory"](res_ctx_basic)
        assert loaded["tag"] in {"gait", "normal_run", "dance_v3", "clip"}
    assert len(load_calls) == 10
    assert reg_basic.registered[basic.STANDING_POLICY]["policy"] == "startup"

    # --- com.bxi.back_flip and com.bxi.forward_flip plugins ---
    for mod_id, plugin_mod, expected_state, expected_start_frame in (
        ("com.bxi.back_flip", back_flip, "back_flip", 40),
        ("com.bxi.forward_flip", forward_flip, "forward_flip", 150),
    ):
        reg = _InMemoryResourceRegistry()
        defn = plugin_mod.create_mod(ModLoadContext(mod_id, MODS_ROOT / mod_id, reg))
        assert set(defn.state_factories) == {expected_state}
        assert reg.registered[plugin_mod.POLICY]["policy"] == "on_demand"

        bctx = StateBuildContext(expected_state, 1, {})
        built = defn.state_factories[expected_state](bctx)
        bctx.finish()
        assert isinstance(built, MotionReplayState)

        captured: list[tuple[tuple[Any, ...], dict[str, Any]]] = []
        monkeypatch.setattr(
            plugin_mod,
            "DanceMotionPolicyGravityIsaaclab",
            lambda *a, **kw: captured.append((a, kw)) or (a, kw),
        )
        res_ctx = ResourceLoadContext(mod_id, MODS_ROOT / mod_id)
        reg.registered[plugin_mod.POLICY]["factory"](res_ctx)
        assert len(captured) == 1
        assert captured[0][1]["start_frame"] == expected_start_frame
