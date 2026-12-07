"""Functional tests for ELF3 joint contracts, command override, and transitions."""

from __future__ import annotations

import math
import threading
import warnings
from typing import Any

import numpy as np
import pytest

from bxi_example_py_elf3.elf3.model import (
    ELF3_BODY_JOINTS,
    ELF3_COMMAND_DEFAULTS,
    ELF3_RESET_JOINTS,
    ROBOT_NAME,
)
from bxi_example_py_elf3.framework.joints import (
    CompiledCommandBinding,
    CompiledJointMap,
    ExactJointTargetAssembler,
    JointCalibration,
    JointCommandDefaults,
    JointCommandResolver,
    JointDefault,
    JointLayout,
    JointParameterSet,
    JointStateBuffer,
    JointStateView,
    JointTargetBuffer,
    JointTargetView,
    NamedJointCommandOverride,
    PartialJointTargetAssembler,
)
from bxi_example_py_elf3.framework.mod_api.frame import MotorFrame
from bxi_example_py_elf3.framework.mod_api.transition import (
    ConfigReader,
    EntryFrameProvider,
    RunningFrameProvider,
    SingleClassTransition,
    TransitionCapabilityError,
    normalized_progress,
    require_entry_frame_provider,
    require_running_frame_provider,
)
from bxi_example_py_elf3.framework.runtime.transition import (
    compile_transition,
    register_transition_plugin,
    release_transition_plugins,
    restore_transition_plugins,
    snapshot_transition_plugins,
)
from bxi_example_py_elf3.framework.transitions import (
    BUILTIN_TRANSITION_PLUGINS,
    EntryGainRampTransition,
    HoldTransition,
    InstantTransition,
    RunningBlendTransition,
    SequenceTransition,
)


# ---------------------------------------------------------------------------
# Minimal real test fixtures for transition execution
# ---------------------------------------------------------------------------


class _MiniTransitionContext:
    """Minimal real control context with layout resolution and command capture."""

    def __init__(
        self,
        robot_layout: JointLayout,
        defaults: JointCommandDefaults | None = None,
    ) -> None:
        self.robot_layout = robot_layout
        self._resolver = JointCommandResolver(
            robot_layout,
            defaults if defaults is not None else JointCommandDefaults({}),
        )
        self.last_motor_frame = MotorFrame.create(
            robot_layout,
            np.zeros(robot_layout.dof_num, dtype=np.float32),
            np.zeros(robot_layout.dof_num, dtype=np.float32),
            np.zeros(robot_layout.dof_num, dtype=np.float32),
        )
        self.recorded: list[MotorFrame] = []

    def resolve_motor_frame(
        self,
        frame: MotorFrame,
        output: MotorFrame,
    ) -> MotorFrame:
        self._resolver.resolve_into(frame, output)
        return output

    def set_motor_target(self, frame: MotorFrame) -> None:
        resolved = MotorFrame.empty(self.robot_layout)
        self._resolver.resolve_into(frame, resolved)
        self.last_motor_frame = resolved
        self.recorded.append(
            MotorFrame.create(
                self.robot_layout,
                resolved.qpos,
                resolved.kp,
                resolved.kd,
                vel=resolved.vel,
                torque=resolved.torque,
            )
        )


class _BareState:
    def __init__(self, name: str = "bare") -> None:
        self.name = name


class _EntryOnlyState:
    def __init__(self, entry_frame: MotorFrame, name: str = "entry_only") -> None:
        self.name = name
        self._entry_frame = entry_frame

    def get_entry_frame(self, ctx: Any) -> MotorFrame:
        return self._entry_frame


class _DynamicState:
    """Real Entry + Running provider whose position ramps linearly with step."""

    def __init__(
        self,
        layout: JointLayout,
        *,
        base_qpos: np.ndarray,
        step_delta: np.ndarray,
        kp: np.ndarray,
        kd: np.ndarray,
        vel: np.ndarray | None = None,
        torque: np.ndarray | None = None,
        return_none_on_sample: bool = False,
        name: str = "dynamic",
    ) -> None:
        self.name = name
        self.layout = layout
        self._base_qpos = np.asarray(base_qpos, dtype=np.float32)
        self._step_delta = np.asarray(step_delta, dtype=np.float32)
        self._kp = np.asarray(kp, dtype=np.float32)
        self._kd = np.asarray(kd, dtype=np.float32)
        self._vel = (
            np.zeros(layout.dof_num, dtype=np.float32)
            if vel is None
            else np.asarray(vel, dtype=np.float32)
        )
        self._torque = (
            np.zeros(layout.dof_num, dtype=np.float32)
            if torque is None
            else np.asarray(torque, dtype=np.float32)
        )
        self.return_none_on_sample = return_none_on_sample
        self.ticks = 0
        self.advance_calls: list[bool] = []

    def get_entry_frame(self, ctx: Any) -> MotorFrame:
        return MotorFrame.create(
            self.layout,
            self._base_qpos,
            self._kp,
            self._kd,
            vel=self._vel,
            torque=self._torque,
        )

    def sample_running_frame(
        self,
        ctx: Any,
        dt: float,
        *,
        advance: bool,
    ) -> MotorFrame | None:
        self.advance_calls.append(advance)
        if self.return_none_on_sample:
            return None
        qpos = self._base_qpos + self._step_delta * float(self.ticks)
        if advance:
            self.ticks += 1
        return MotorFrame.create(
            self.layout,
            qpos,
            self._kp,
            self._kd,
            vel=self._vel,
            torque=self._torque,
        )


# ===========================================================================
# 1. ELF3 Model Contract
# ===========================================================================


def test_elf3_model_layout_and_head_defaults_contract() -> None:
    assert ROBOT_NAME == "elf3"
    assert ELF3_BODY_JOINTS.dof_num == 29
    assert ELF3_RESET_JOINTS.dof_num == 31
    missing = ELF3_RESET_JOINTS.missing_from(ELF3_BODY_JOINTS)
    assert set(missing) == {"head_y_joint", "head_z_joint"}

    head_defaults = ELF3_COMMAND_DEFAULTS.require(missing)
    assert len(head_defaults) == 2
    for item in head_defaults:
        assert item.position == 0.0
        assert item.kp > 0.0
        assert item.kd > 0.0


# ===========================================================================
# 2. JointLayout & CompiledJointMap
# ===========================================================================


@pytest.mark.parametrize(
    "bad_names",
    [
        (),
        ("",),
        ("j1", ""),
        ("j1", 123),
        ("j1", "j2", "j1"),
    ],
)
def test_joint_layout_rejects_invalid_names(bad_names: tuple[Any, ...]) -> None:
    with pytest.raises(ValueError):
        JointLayout(bad_names)  # type: ignore[arg-type]


def test_joint_layout_lookup_selection_and_missing() -> None:
    full = JointLayout.create(("hip", "knee", "ankle"), label="leg")
    assert full.dof_num == 3
    assert full.index("knee") == 1

    with pytest.raises(KeyError, match="leg"):
        full.index("wrist")

    unlabeled = JointLayout(("hip",))
    with pytest.raises(KeyError, match="joint layout does not contain"):
        unlabeled.index("knee")

    subset = full.select(("ankle", "hip"), label="subset")
    assert subset.names == ("ankle", "hip")
    assert full.missing_from(subset) == ("knee",)

    with pytest.raises(ValueError, match="not in source layout"):
        full.select(("hip", "ghost"))


def test_compiled_joint_map_identity_reorder_and_validation() -> None:
    src = JointLayout(("a", "b", "c"), label="src")
    reordered = JointLayout(("c", "a"), label="reordered")
    exact_reordered = JointLayout(("c", "a", "b"), label="exact")

    id_map = CompiledJointMap.compile(src, JointLayout(("a", "b", "c")), require_exact=True)
    assert id_map.is_identity
    assert not id_map.indices.flags.writeable
    dst = np.zeros(3, dtype=np.float32)
    id_map.map_into(np.array([1.0, 2.0, 3.0], dtype=np.float32), dst)
    np.testing.assert_allclose(dst, [1.0, 2.0, 3.0])

    sub_map = CompiledJointMap.compile(src, reordered)
    assert not sub_map.is_identity
    dst_sub = np.zeros(2, dtype=np.float64)
    sub_map.map_into(np.array([10.0, 20.0, 30.0]), dst_sub)
    np.testing.assert_allclose(dst_sub, [30.0, 10.0])

    exact_map = CompiledJointMap.compile(src, exact_reordered, require_exact=True)
    dst_exact = np.zeros(3, dtype=np.float32)
    exact_map.map_into(np.array([1.0, 2.0, 3.0], dtype=np.float32), dst_exact)
    np.testing.assert_allclose(dst_exact, [3.0, 1.0, 2.0])

    with pytest.raises(ValueError, match="missing joints"):
        CompiledJointMap.compile(reordered, src)

    with pytest.raises(ValueError, match="same names"):
        CompiledJointMap.compile(src, reordered, require_exact=True)

    with pytest.raises(ValueError, match="source joint values"):
        sub_map.map_into(np.zeros(2), dst_sub)

    with pytest.raises(ValueError, match="target joint values"):
        sub_map.map_into(np.zeros(3), np.zeros(3))


# ===========================================================================
# 3. JointCalibration
# ===========================================================================


def test_joint_calibration_round_trip_and_direction_validation() -> None:
    layout = JointLayout(("j0", "j1", "j2"))
    cal = JointCalibration(layout, direction=[1, -1, 1], zero_offset=[0.2, -0.5, 0.0])

    hw_pos = np.array([1.0, 2.0, -0.75], dtype=np.float64)
    hw_vel = np.array([0.5, -1.5, 3.0], dtype=np.float64)
    sem_pos = np.empty(3, dtype=np.float64)
    sem_vel = np.empty(3, dtype=np.float64)
    cal.state_into(hw_pos, hw_vel, sem_pos, sem_vel)

    # j1 is inverted and shifted by -0.5: -2.0 + (-0.5) = -2.5; vel flips sign to +1.5
    np.testing.assert_allclose(sem_pos, [1.2, -2.5, -0.75])
    np.testing.assert_allclose(sem_vel, [0.5, 1.5, 3.0])

    recovered_hw_pos = np.empty(3, dtype=np.float64)
    cal.position_to_hardware_into(sem_pos, recovered_hw_pos)
    np.testing.assert_allclose(recovered_hw_pos, hw_pos)

    # Default calibration is pure identity
    identity_cal = JointCalibration(layout)
    identity_cal.state_into(hw_pos, hw_vel, sem_pos, sem_vel)
    np.testing.assert_allclose(sem_pos, hw_pos)
    np.testing.assert_allclose(sem_vel, hw_vel)

    for bad_dir in ([1, 0, 1], [1, 2, -1]):
        with pytest.raises(ValueError, match="\\+1 or -1"):
            JointCalibration(layout, direction=bad_dir)


# ===========================================================================
# 4. JointDefault, JointCommandDefaults, JointParameterSet
# ===========================================================================


@pytest.mark.parametrize(
    ("pos", "kp", "kd"),
    [
        (float("nan"), 10.0, 1.0),
        (0.0, float("inf"), 1.0),
        (0.0, 10.0, float("-inf")),
        (0.0, -0.1, 1.0),
        (0.0, 10.0, -0.1),
    ],
)
def test_joint_default_rejects_non_finite_or_negative_gains(
    pos: float, kp: float, kd: float
) -> None:
    with pytest.raises(ValueError):
        JointDefault(position=pos, kp=kp, kd=kd)


def test_joint_command_defaults_validation_and_lookup() -> None:
    d_head_y = JointDefault(position=0.1, kp=0.0, kd=0.0)
    d_head_z = JointDefault(position=-0.2, kp=15.0, kd=1.5)
    defaults = JointCommandDefaults({"head_y": d_head_y, "head_z": d_head_z})

    assert defaults.require(("head_z", "head_y")) == (d_head_z, d_head_y)
    assert defaults.require(()) == ()

    with pytest.raises(ValueError, match="missing_joint"):
        defaults.require(("head_y", "missing_joint"))

    with pytest.raises(ValueError, match="non-empty strings"):
        JointCommandDefaults({"": d_head_y})

    with pytest.raises(TypeError, match="JointDefault instances"):
        JointCommandDefaults({"head_y": (0.0, 1.0, 1.0)})  # type: ignore[dict-item]


def test_joint_parameter_set_rows_arrays_immutability_and_select() -> None:
    layout = JointLayout(("hip", "knee", "ankle"), label="leg")
    params = JointParameterSet.from_rows(
        layout,
        (
            ("hip", -0.3, 180.0, 10.0, 0.25),
            ("knee", 0.6, 170.0, 9.0, 0.20),
            ("ankle", -0.3, 35.0, 2.0, 0.35),
        ),
    )
    assert not params.default_position.flags.writeable
    assert not params.kp.flags.writeable
    assert params.select(JointLayout(("hip", "knee", "ankle"))) is params

    sub = params.select(JointLayout(("ankle", "hip"), label="sub"))
    np.testing.assert_allclose(sub.default_position, [-0.3, -0.3])
    np.testing.assert_allclose(sub.kp, [35.0, 180.0])
    np.testing.assert_allclose(sub.kd, [2.0, 10.0])
    np.testing.assert_allclose(sub.action_scale, [0.35, 0.25])

    with pytest.raises(ValueError, match="shape"):
        JointParameterSet.from_arrays(
            layout,
            default_position=[0.0, 0.0],
            kp=[1.0, 1.0, 1.0],
            kd=[1.0, 1.0, 1.0],
            action_scale=[1.0, 1.0, 1.0],
        )

    with pytest.raises(ValueError, match="do not match"):
        JointParameterSet.from_rows(
            layout,
            (
                ("knee", 0.0, 1.0, 1.0, 1.0),
                ("hip", 0.0, 1.0, 1.0, 1.0),
                ("ankle", 0.0, 1.0, 1.0, 1.0),
            ),
        )


# ===========================================================================
# 5. JointStateBuffer / JointTargetBuffer / Assemblers
# ===========================================================================


def test_joint_state_view_and_buffer_updates() -> None:
    layout = JointLayout(("a", "b", "c"))
    src_layout = JointLayout(("c", "a", "b"))
    reorder = CompiledJointMap.compile(src_layout, layout, require_exact=True)

    with pytest.raises(ValueError, match="shapes must match"):
        JointStateView(layout, np.zeros(2), np.zeros(3))
    with pytest.raises(TypeError, match="floating arrays"):
        JointStateView(layout, np.zeros(3, dtype=np.int32), np.zeros(3))
    with pytest.raises(TypeError, match="floating"):
        JointStateBuffer(layout, dtype=np.int32)

    buf = JointStateBuffer(layout, dtype=np.float32)
    initial_view = buf.view
    # Integer inputs safely converted on identity update
    view = buf.update(
        np.array([1, 2, 3], dtype=np.int32),
        np.array([4, 5, 6], dtype=np.int32),
        timestamp_ns=99,
    )
    assert view is initial_view
    assert view.timestamp_ns == 99
    np.testing.assert_allclose(view.position, [1.0, 2.0, 3.0])
    np.testing.assert_allclose(view.velocity, [4.0, 5.0, 6.0])

    # Reordered float64 input mapped into float32 buffer
    buf.update(
        np.array([30.0, 10.0, 20.0], dtype=np.float64),
        np.array([3.0, 1.0, 2.0], dtype=np.float64),
        timestamp_ns=123,
        mapping=reorder,
    )
    np.testing.assert_allclose(buf.position, [10.0, 20.0, 30.0])
    np.testing.assert_allclose(buf.velocity, [1.0, 2.0, 3.0])
    assert buf.view.timestamp_ns == 123

    wrong_map = CompiledJointMap.compile(layout, JointLayout(("a", "b")))
    with pytest.raises(ValueError, match="does not match state layout"):
        buf.update([1.0, 2.0, 3.0], [1.0, 2.0, 3.0], mapping=wrong_map)
    with pytest.raises(ValueError, match="do not match layout"):
        buf.update([1.0, 2.0], [1.0, 2.0])


def test_joint_target_view_buffer_and_assemblers() -> None:
    ctrl_layout = JointLayout(("a", "b", "c"), label="ctrl")
    reordered_layout = JointLayout(("c", "a", "b"), label="reordered")
    partial_layout = JointLayout(("b",), label="partial")

    with pytest.raises(ValueError, match="shapes must match"):
        JointTargetView(
            ctrl_layout,
            np.zeros(2, dtype=np.float32),
            np.zeros(3, dtype=np.float32),
            np.zeros(3, dtype=np.float32),
        )
    with pytest.raises(TypeError, match="float32"):
        JointTargetView(
            ctrl_layout,
            np.zeros(3, dtype=np.float64),
            np.zeros(3, dtype=np.float32),
            np.zeros(3, dtype=np.float32),
        )

    buf = JointTargetBuffer(ctrl_layout)
    buf.update(
        np.array([1.0, 2.0, 3.0], dtype=np.float32),
        np.array([10.0, 20.0, 30.0], dtype=np.float32),
        np.array([0.5, 1.0, 1.5], dtype=np.float32),
    )
    buf.update_position(np.array([4.0, 5.0, 6.0], dtype=np.float32))
    # In-place self-update must succeed without error
    buf.update(buf.position, buf.kp, buf.kd)
    buf.update_position(buf.position)
    np.testing.assert_allclose(buf.view.position, [4.0, 5.0, 6.0])

    with pytest.raises(ValueError, match="has shape"):
        buf.update(np.zeros(2, dtype=np.float32), buf.kp, buf.kd)
    with pytest.raises(ValueError, match="has shape"):
        buf.update_position(np.zeros(2, dtype=np.float32))

    # ExactJointTargetAssembler reorders and caches compiled mapping
    exact = ExactJointTargetAssembler(ctrl_layout)
    src_buf = JointTargetBuffer(reordered_layout)
    src_buf.update(
        np.array([30.0, 10.0, 20.0], dtype=np.float32),
        np.array([300.0, 100.0, 200.0], dtype=np.float32),
        np.array([3.0, 1.0, 2.0], dtype=np.float32),
    )
    out = exact.compose(src_buf.view)
    assert out is exact.target
    np.testing.assert_allclose(out.position, [10.0, 20.0, 30.0])
    np.testing.assert_allclose(out.kp, [100.0, 200.0, 300.0])
    np.testing.assert_allclose(out.kd, [1.0, 2.0, 3.0])

    # PartialJointTargetAssembler overlays only declared subset onto explicit fallback
    partial_asm = PartialJointTargetAssembler(ctrl_layout)
    partial_buf = JointTargetBuffer(partial_layout)
    partial_buf.update(
        np.array([99.0], dtype=np.float32),
        np.array([50.0], dtype=np.float32),
        np.array([5.0], dtype=np.float32),
    )
    composed = partial_asm.compose(partial_buf.view, fallback=src_buf.view)
    assert composed is partial_asm.target
    np.testing.assert_allclose(composed.position, [10.0, 99.0, 30.0])
    np.testing.assert_allclose(composed.kp, [100.0, 50.0, 300.0])
    np.testing.assert_allclose(composed.kd, [1.0, 5.0, 3.0])

    outside_buf = JointTargetBuffer(JointLayout(("b", "unknown")))
    with pytest.raises(ValueError, match="outside control layout"):
        partial_asm.compose(outside_buf.view, fallback=src_buf.view)


# ===========================================================================
# 6. JointCommandResolver (29 / 31 / N-joint compatibility)
# ===========================================================================


def test_resolver_29_to_31_fills_defaults_and_zeroes_missing_mit_fields() -> None:
    resolver = JointCommandResolver(ELF3_RESET_JOINTS, ELF3_COMMAND_DEFAULTS)
    qpos_29 = np.linspace(-0.5, 0.5, 29, dtype=np.float32)
    kp_29 = np.full(29, 120.0, dtype=np.float32)
    kd_29 = np.full(29, 4.0, dtype=np.float32)
    vel_29 = np.full(29, 0.25, dtype=np.float32)
    torque_29 = np.full(29, 1.5, dtype=np.float32)
    src = MotorFrame.create(
        ELF3_BODY_JOINTS, qpos_29, kp_29, kd_29, vel=vel_29, torque=torque_29
    )

    # Pre-populate output with non-zero garbage to verify missing MIT fields are zeroed
    out = MotorFrame.create(
        ELF3_RESET_JOINTS,
        np.full(31, 99.0, dtype=np.float32),
        np.full(31, 99.0, dtype=np.float32),
        np.full(31, 99.0, dtype=np.float32),
        vel=np.full(31, 88.0, dtype=np.float32),
        torque=np.full(31, 77.0, dtype=np.float32),
    )
    resolver.resolve_into(src, out)

    np.testing.assert_allclose(out.qpos[:29], qpos_29)
    np.testing.assert_allclose(out.vel[:29], vel_29)
    np.testing.assert_allclose(out.torque[:29], torque_29)
    for head_name in ("head_z_joint", "head_y_joint"):
        idx = ELF3_RESET_JOINTS.index(head_name)
        assert out.qpos[idx] == pytest.approx(0.0)
        assert out.kp[idx] == pytest.approx(16.747, rel=1e-4)
        assert out.kd[idx] == pytest.approx(1.066, rel=1e-4)
        assert out.vel[idx] == 0.0
        assert out.torque[idx] == 0.0

    # Cached binding hit on repeated compile of identical layout
    assert resolver.compile(ELF3_BODY_JOINTS) is resolver.compile(ELF3_BODY_JOINTS)


def test_resolver_identity_extra_ignored_warning_and_mismatches() -> None:
    robot = JointLayout(("j0", "j1", "j2"))
    defaults = JointCommandDefaults({"j2": JointDefault(position=0.5, kp=12.0, kd=1.2)})

    # Identity fast-path copies all 5 MIT fields
    resolver = JointCommandResolver(robot, defaults)
    full_src = MotorFrame.create(
        robot,
        [1.0, 2.0, 3.0],
        [10.0, 20.0, 30.0],
        [1.0, 2.0, 3.0],
        vel=[0.1, 0.2, 0.3],
        torque=[4.0, 5.0, 6.0],
    )
    full_out = MotorFrame.empty(robot)
    resolver.resolve_into(full_src, full_out)
    np.testing.assert_allclose(full_out.qpos, [1.0, 2.0, 3.0])
    np.testing.assert_allclose(full_out.vel, [0.1, 0.2, 0.3])
    np.testing.assert_allclose(full_out.torque, [4.0, 5.0, 6.0])

    # Extra unknown joints ignored with callback warning (emitted once per unique layout)
    recorded_warnings: list[str] = []
    cb_resolver = JointCommandResolver(robot, defaults, warning_callback=recorded_warnings.append)
    extra_layout = JointLayout(("ghost_a", "j1", "j0", "ghost_b"))
    extra_src = MotorFrame.create(
        extra_layout,
        [999.0, 2.5, 1.5, -999.0],
        [999.0, 25.0, 15.0, 999.0],
        [999.0, 2.5, 1.5, 999.0],
        vel=[7.0, 0.2, 0.1, 8.0],
        torque=[9.0, 4.0, 3.0, 10.0],
    )
    cb_resolver.resolve_into(extra_src, full_out)
    assert len(recorded_warnings) == 1
    assert "ghost_a" in recorded_warnings[0] and "ghost_b" in recorded_warnings[0]
    np.testing.assert_allclose(full_out.qpos, [1.5, 2.5, 0.5])
    np.testing.assert_allclose(full_out.kp, [15.0, 25.0, 12.0])
    np.testing.assert_allclose(full_out.kd, [1.5, 2.5, 1.2])
    np.testing.assert_allclose(full_out.vel, [0.1, 0.2, 0.0])
    np.testing.assert_allclose(full_out.torque, [3.0, 4.0, 0.0])

    # Re-resolving same layout name tuple via a fresh JointLayout instance hits cache, no duplicate warning
    cb_resolver.compile(JointLayout(("ghost_a", "j1", "j0", "ghost_b")))
    assert len(recorded_warnings) == 1

    # Without callback, RuntimeWarning is emitted via warnings.warn
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        resolver.compile(extra_layout)
    assert any(issubclass(w.category, RuntimeWarning) for w in caught)

    # Missing default joint is refused
    with pytest.raises(ValueError, match="j1"):
        resolver.compile(JointLayout(("j0",)))

    # CompiledCommandBinding refuses mismatched source or output layouts
    binding = CompiledCommandBinding(extra_layout, robot, defaults)
    with pytest.raises(ValueError, match="source motor frame"):
        binding.resolve_into(full_src, full_out)
    with pytest.raises(ValueError, match="output motor frame"):
        binding.resolve_into(extra_src, MotorFrame.empty(JointLayout(("j0", "j1"))))


# ===========================================================================
# 7. NamedJointCommandOverride (safety gate, validation, release blend, threads)
# ===========================================================================


@pytest.mark.parametrize(
    ("timeout", "blend"),
    [(-0.1, 0.5), (float("nan"), 0.5), (0.5, -0.1), (0.5, float("inf"))],
)
def test_override_rejects_invalid_timing_parameters(timeout: float, blend: float) -> None:
    with pytest.raises(ValueError):
        NamedJointCommandOverride(timeout_sec=timeout, release_blend_sec=blend)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"names": (), "qpos": [], "kp": [], "kd": []},
        {"names": ("",), "qpos": [0.0], "kp": [1.0], "kd": [1.0]},
        {"names": ("j0", "j0"), "qpos": [0.0, 0.0], "kp": [1.0, 1.0], "kd": [1.0, 1.0]},
        {"names": ("unknown",), "qpos": [0.0], "kp": [1.0], "kd": [1.0]},
        {"names": ("j0",), "qpos": [0.0, 1.0], "kp": [1.0], "kd": [1.0]},
        {"names": ("j0",), "qpos": [float("nan")], "kp": [1.0], "kd": [1.0]},
        {"names": ("j0",), "qpos": [0.0], "kp": [-1.0], "kd": [1.0]},
        {"names": ("j0",), "qpos": [0.0], "kp": [1.0], "kd": [-0.5]},
        {"names": ("j0",), "qpos": [0.0], "kp": [1.0], "kd": [1.0], "vel": [0.0, 1.0]},
        {"names": ("j0",), "qpos": [0.0], "kp": [1.0], "kd": [1.0], "torque": [float("inf")]},
        {"names": ("j0",), "qpos": [0.0], "kp": [1.0], "kd": [1.0], "received_at": float("nan")},
    ],
)
def test_override_submit_rejects_invalid_inputs(kwargs: dict[str, Any]) -> None:
    robot = JointLayout(("j0", "j1", "j2"))
    override = NamedJointCommandOverride(timeout_sec=0.5, release_blend_sec=0.5)
    with pytest.raises(ValueError):
        override.submit(robot, **kwargs)


def test_override_apply_safety_gate_timeout_and_linear_release() -> None:
    robot = JointLayout(("j0", "j1", "j2"))
    base = MotorFrame.create(
        robot,
        [0.0, 0.0, 0.0],
        [10.0, 10.0, 10.0],
        [1.0, 1.0, 1.0],
        vel=[0.0, 0.0, 0.0],
        torque=[0.0, 0.0, 0.0],
    )
    override = NamedJointCommandOverride(timeout_sec=0.5, release_blend_sec=1.0)

    # Idle fast-path returns the base object untouched
    assert override.apply(base, now=1.0) is base

    accepted = override.submit(
        robot,
        ("j2", "j0"),
        qpos=[2.0, -1.0],
        kp=[30.0, 50.0],
        kd=[3.0, 5.0],
        vel=[0.4, -0.2],
        torque=[2.0, -4.0],
        received_at=10.0,
    )
    assert accepted == ("j2", "j0")

    # Within timeout and permitted=True: only j0 and j2 overridden; j1 preserves base
    out = override.apply(base, now=10.4, permitted=True)
    assert out is not base
    np.testing.assert_allclose(out.qpos, [-1.0, 0.0, 2.0])
    np.testing.assert_allclose(out.kp, [50.0, 10.0, 30.0])
    np.testing.assert_allclose(out.kd, [5.0, 1.0, 3.0])
    np.testing.assert_allclose(out.vel, [-0.2, 0.0, 0.4])
    np.testing.assert_allclose(out.torque, [-4.0, 0.0, 2.0])

    # Timeout triggers smooth linear release starting at t=10.6 (elapsed=0 -> still overridden)
    rel0 = override.apply(base, now=10.6, permitted=True)
    np.testing.assert_allclose(rel0.qpos, [-1.0, 0.0, 2.0])

    # Midpoint of release blend (t=11.1, alpha=0.5): exact midpoint between override and base
    rel_mid = override.apply(base, now=11.1, permitted=True)
    np.testing.assert_allclose(rel_mid.qpos, [-0.5, 0.0, 1.0])
    np.testing.assert_allclose(rel_mid.kp, [30.0, 10.0, 20.0])
    np.testing.assert_allclose(rel_mid.kd, [3.0, 1.0, 2.0])
    np.testing.assert_allclose(rel_mid.vel, [-0.1, 0.0, 0.2])
    np.testing.assert_allclose(rel_mid.torque, [-2.0, 0.0, 1.0])

    # After release_blend_sec completes (t=11.6): returns base directly
    assert override.apply(base, now=11.6, permitted=True) is base
    assert override.apply(base, now=12.0, permitted=True) is base

    # Safety gate permitted=False drops override immediately without blending
    override.submit(robot, ("j1",), [1.5], [40.0], [4.0], received_at=20.0)
    applied = override.apply(base, now=20.1, permitted=True)
    np.testing.assert_allclose(applied.qpos, [0.0, 1.5, 0.0])
    assert override.apply(base, now=20.2, permitted=False) is base
    # Re-enabling after timeout with permitted=False cleared _was_applied -> no ghost release
    assert override.apply(base, now=21.0, permitted=True) is base

    # clear() also initiates release blend
    override.submit(robot, ("j1",), [2.0], [30.0], [3.0], received_at=30.0)
    override.apply(base, now=30.1, permitted=True)
    override.clear()
    override.apply(base, now=30.2, permitted=True)  # start release at 30.2
    rel_clear = override.apply(base, now=30.7, permitted=True)  # alpha = 0.5
    np.testing.assert_allclose(rel_clear.qpos, [0.0, 1.0, 0.0])

    # Invalid runtime apply args and layout change rejected
    override.submit(robot, ("j1",), [1.0], [10.0], [1.0], received_at=40.0)
    with pytest.raises(ValueError, match="apply time"):
        override.apply(base, now=float("inf"))
    with pytest.raises(TypeError, match="bool"):
        override.apply(base, now=40.1, permitted=1)  # type: ignore[arg-type]

    other_robot = JointLayout(("j0", "j1", "j9"))
    other_base = MotorFrame.empty(other_robot)
    with pytest.raises(ValueError, match="output robot layout changed"):
        override.apply(other_base, now=40.1)


def test_override_zero_timeout_and_zero_release_blend_and_layout_mismatch() -> None:
    robot = JointLayout(("j0", "j1"))
    base = MotorFrame.create(robot, [0.0, 0.0], [5.0, 5.0], [0.5, 0.5])
    override = NamedJointCommandOverride(timeout_sec=0.0, release_blend_sec=0.0)

    override.submit(robot, ("j0",), [1.0], [20.0], [2.0], received_at=0.0)
    # timeout_sec=0 never expires even far in the future
    out = override.apply(base, now=9999.0, permitted=True)
    np.testing.assert_allclose(out.qpos, [1.0, 0.0])

    # release_blend_sec=0 drops immediately on clear
    override.clear()
    assert override.apply(base, now=10000.0, permitted=True) is base

    # Submitting with a different robot layout than apply's base layout fails
    override.submit(JointLayout(("j0", "j2")), ("j0",), [1.0], [10.0], [1.0], received_at=10001.0)
    with pytest.raises(ValueError, match="robot layout changed"):
        override.apply(base, now=10001.1, permitted=True)


def test_override_concurrent_submit_and_apply_is_atomic() -> None:
    robot = JointLayout(("j0", "j1"))
    base = MotorFrame.create(robot, [0.0, 0.0], [1.0, 1.0], [0.1, 0.1])
    override = NamedJointCommandOverride(timeout_sec=10.0, release_blend_sec=0.0)
    errors: list[BaseException] = []
    stop = threading.Event()

    def writer() -> None:
        try:
            for gen in range(1, 200):
                val = float(gen)
                override.submit(robot, ("j0", "j1"), [val, val], [10.0, 10.0], [1.0, 1.0], received_at=0.0)
        except BaseException as exc:  # pragma: no cover - failure reporting
            errors.append(exc)
        finally:
            stop.set()

    thread = threading.Thread(target=writer)
    thread.start()
    while not stop.is_set():
        frame = override.apply(base, now=1.0, permitted=True)
        # Atomic invariant: both joints always belong to the exact same generation
        assert frame.qpos[0] == frame.qpos[1]
    thread.join()
    assert not errors


# ===========================================================================
# 8. Transitions, ConfigReader & Transition Registry
# ===========================================================================


def test_transition_config_reader_progress_and_capabilities() -> None:
    assert normalized_progress(0.5, 0.0) == 1.0
    assert normalized_progress(-1.0, 2.0) == 0.0
    assert normalized_progress(1.0, 2.0) == 0.5
    assert normalized_progress(5.0, 2.0) == 1.0

    with pytest.raises(ValueError, match="duration must be >= 0"):
        HoldTransition("bad", -0.1)

    reader = ConfigReader({"type": "custom", "duration": 2, "flag": True, "mode": "a", "items": [{"x": 1}]}, "p")
    assert reader.float("duration", minimum=0.0) == 2.0
    assert reader.boolean("flag", default=False) is True
    assert reader.literal("mode", ("a", "b"), default="b") == "a"
    assert reader.mappings("items") == [{"x": 1}]
    reader.finish()

    with pytest.raises(ValueError, match="must be a number"):
        ConfigReader({"duration": True}, "p").float("duration")
    with pytest.raises(ValueError, match=">= 0.0"):
        ConfigReader({"duration": -1.0}, "p").float("duration", minimum=0.0)
    with pytest.raises(ValueError, match="must be a bool"):
        ConfigReader({"flag": "yes"}, "p").boolean("flag", default=False)
    with pytest.raises(ValueError, match="must be one of"):
        ConfigReader({"mode": "z"}, "p").literal("mode", ("a", "b"), default="a")
    with pytest.raises(ValueError, match="must be a list"):
        ConfigReader({"items": "not-a-list"}, "p").mappings("items")
    with pytest.raises(ValueError, match="must be a map"):
        ConfigReader({"items": [123]}, "p").mappings("items")
    with pytest.raises(ValueError, match="unknown fields"):
        ConfigReader({"type": "x", "extra": 1}, "p").finish()

    bare = _BareState("no_cap")
    with pytest.raises(TransitionCapabilityError, match="EntryFrameProvider"):
        require_entry_frame_provider(bare)
    with pytest.raises(TransitionCapabilityError, match="RunningFrameProvider"):
        require_running_frame_provider(bare)


def test_transition_registry_compile_custom_plugin_and_release() -> None:
    assert set(BUILTIN_TRANSITION_PLUGINS) == {
        "entry_gain_ramp",
        "hold",
        "instant",
        "running_blend",
        "sequence",
    }

    with pytest.raises(ValueError, match="string field 'type'"):
        compile_transition("bad", {})
    with pytest.raises(ValueError, match="unknown transition type"):
        compile_transition("bad", {"type": "nonexistent"})

    saved = snapshot_transition_plugins()
    try:
        class _NoTypePlugin(SingleClassTransition):
            type_name = ""

            @classmethod
            def from_config(cls, name: str, raw: Any) -> "_NoTypePlugin":
                return cls(name, 0.0)

            def apply(self, ctx: Any, dt: float, progress: float) -> None:
                pass

        with pytest.raises(TypeError, match="must define type_name"):
            register_transition_plugin(_NoTypePlugin)

        class _CustomPluginA(SingleClassTransition):
            type_name = "test_custom_transition"

            @classmethod
            def from_config(cls, name: str, raw: Any) -> "_CustomPluginA":
                return cls(name, 0.2)

            def apply(self, ctx: Any, dt: float, progress: float) -> None:
                pass

        class _CustomPluginConflict(SingleClassTransition):
            type_name = "test_custom_transition"

            @classmethod
            def from_config(cls, name: str, raw: Any) -> "_CustomPluginConflict":
                return cls(name, 0.2)

            def apply(self, ctx: Any, dt: float, progress: float) -> None:
                pass

        register_transition_plugin(_CustomPluginA)
        register_transition_plugin(_CustomPluginA)  # idempotent
        with pytest.raises(TypeError, match="duplicate transition type"):
            register_transition_plugin(_CustomPluginConflict)

        plan = compile_transition("my_custom", {"type": "test_custom_transition"})
        assert plan.duration == pytest.approx(0.2)

        release_transition_plugins((_CustomPluginA.__module__,))
        with pytest.raises(ValueError, match="unknown transition type"):
            compile_transition("my_custom", {"type": "test_custom_transition"})
    finally:
        restore_transition_plugins(saved)


def test_instant_and_hold_transitions() -> None:
    robot = JointLayout(("j0", "j1"))
    ctx = _MiniTransitionContext(robot)
    ctx.last_motor_frame = MotorFrame.create(
        robot, [0.5, -0.5], [40.0, 60.0], [2.0, 3.0], vel=[0.1, 0.2], torque=[1.0, -1.0]
    )
    bare = _BareState()

    instant = compile_transition("inst", {"type": "instant"})
    assert isinstance(instant, InstantTransition)
    assert instant.duration == 0.0
    sess_i = instant.create_session(ctx, bare, bare)
    assert sess_i.update(ctx, 0.02) is True
    assert ctx.recorded == []

    hold = compile_transition("wait", {"type": "hold", "duration": 0.4})
    assert isinstance(hold, HoldTransition)
    assert hold.snapshot() == {"name": "wait", "type": "hold", "duration": 0.4}

    with pytest.raises(RuntimeError, match="has not started"):
        hold.apply(ctx, 0.1, 0.25)

    sess_h = hold.create_session(ctx, bare, bare)
    # Mutating ctx.last_motor_frame after start must NOT alter the held snapshot
    ctx.last_motor_frame = MotorFrame.create(robot, [9.0, 9.0], [99.0, 99.0], [9.0, 9.0])
    assert sess_h.update(ctx, 0.2) is False
    np.testing.assert_allclose(ctx.recorded[-1].qpos, [0.5, -0.5])
    np.testing.assert_allclose(ctx.recorded[-1].kp, [40.0, 60.0])
    np.testing.assert_allclose(ctx.recorded[-1].torque, [1.0, -1.0])
    assert sess_h.update(ctx, 0.2) is True


@pytest.mark.parametrize(
    ("kp_from", "kd_from", "expected_mid_kp", "expected_mid_kd"),
    [
        ("current", "target", [60.0, 16.747], [4.0, 1.066]),
        ("zero", "zero", [50.0, 8.3735], [2.0, 0.533]),
        ("target", "current", [100.0, 16.747], [7.0, 5.533]),
    ],
)
def test_entry_gain_ramp_modes_and_partial_layout_expansion(
    kp_from: str,
    kd_from: str,
    expected_mid_kp: list[float],
    expected_mid_kd: list[float],
) -> None:
    robot = JointLayout(("body", "head"))
    policy_layout = JointLayout(("body",))
    defaults = JointCommandDefaults({"head": JointDefault(position=0.0, kp=16.747, kd=1.066)})
    ctx = _MiniTransitionContext(robot, defaults)
    ctx.last_motor_frame = MotorFrame.create(robot, [0.0, 0.0], [20.0, 16.747], [10.0, 10.0])

    target_entry = MotorFrame.create(
        policy_layout, [1.0], [100.0], [4.0], vel=[0.2], torque=[0.5]
    )
    to_state = _EntryOnlyState(target_entry, name="target")
    from_state = _BareState("from")

    plan = compile_transition(
        "ramp",
        {"type": "entry_gain_ramp", "duration": 1.0, "kp_from": kp_from, "kd_from": kd_from},
    )
    assert isinstance(plan, EntryGainRampTransition)
    assert plan.config_snapshot() == {"kp_from": kp_from, "kd_from": kd_from}
    plan.validate_states(from_state, to_state)

    with pytest.raises(TransitionCapabilityError):
        plan.validate_states(from_state, from_state)
    with pytest.raises(RuntimeError, match="has not started"):
        plan.apply(ctx, 0.5, 0.5)

    session = plan.create_session(ctx, from_state, to_state)
    assert session.update(ctx, 0.5) is False
    mid = ctx.recorded[-1]
    # Position / vel / torque jump to resolved entry target; gains ramp smoothly
    np.testing.assert_allclose(mid.qpos, [1.0, 0.0])
    np.testing.assert_allclose(mid.vel, [0.2, 0.0])
    np.testing.assert_allclose(mid.torque, [0.5, 0.0])
    np.testing.assert_allclose(mid.kp, expected_mid_kp, rtol=1e-4)
    np.testing.assert_allclose(mid.kd, expected_mid_kd, rtol=1e-4)

    assert session.update(ctx, 0.5) is True
    end = ctx.recorded[-1]
    np.testing.assert_allclose(end.kp, [100.0, 16.747], rtol=1e-4)
    np.testing.assert_allclose(end.kd, [4.0, 1.066], rtol=1e-4)


def test_entry_gain_ramp_rejects_mismatched_current_gain_shape() -> None:
    robot = JointLayout(("j0", "j1", "j2"))
    ctx = _MiniTransitionContext(robot)
    ctx.last_motor_frame = MotorFrame.create(
        JointLayout(("j0", "j1")), [0.0, 0.0], [10.0, 10.0], [1.0, 1.0]
    )
    to_state = _EntryOnlyState(
        MotorFrame.create(robot, [0.0, 0.0, 0.0], [50.0, 50.0, 50.0], [2.0, 2.0, 2.0])
    )
    plan = compile_transition(
        "ramp_bad",
        {"type": "entry_gain_ramp", "duration": 0.5, "kp_from": "current", "kd_from": "target"},
    )
    with pytest.raises(ValueError, match="does not match target"):
        plan.create_session(ctx, _BareState("from"), to_state)


@pytest.mark.parametrize(
    ("curve", "expected_at_quarter", "expected_at_half"),
    [
        ("linear", 0.25, 0.5),
        ("smoothstep", 0.15625, 0.5),
        ("smootherstep", 0.103515625, 0.5),
    ],
)
def test_running_blend_curves_and_advance_semantics(
    curve: str, expected_at_quarter: float, expected_at_half: float
) -> None:
    robot = JointLayout(("j0", "j1"))
    ctx = _MiniTransitionContext(robot)
    ctx.last_motor_frame = MotorFrame.create(robot, [0.0, 0.0], [10.0, 10.0], [1.0, 1.0])

    from_state = _DynamicState(
        robot,
        base_qpos=np.array([0.0, 0.0]),
        step_delta=np.array([0.0, 0.0]),
        kp=np.array([10.0, 20.0]),
        kd=np.array([1.0, 2.0]),
        name="from",
    )
    to_state = _DynamicState(
        robot,
        base_qpos=np.array([1.0, 2.0]),
        step_delta=np.array([10.0, 10.0]),
        kp=np.array([50.0, 60.0]),
        kd=np.array([5.0, 6.0]),
        name="to",
    )

    plan = compile_transition(
        "blend",
        {
            "type": "running_blend",
            "duration": 1.0,
            "curve": curve,
            "sample_from": True,
            "sample_to": True,
            "advance_from": True,
            "advance_to": False,
        },
    )
    assert isinstance(plan, RunningBlendTransition)
    assert plan.config_snapshot()["curve"] == curve
    plan.validate_states(from_state, to_state)

    with pytest.raises(RuntimeError, match="has not started"):
        plan.apply(ctx, 0.25, 0.25)

    session = plan.create_session(ctx, from_state, to_state)
    assert session.update(ctx, 0.25) is False
    np.testing.assert_allclose(
        ctx.recorded[-1].qpos,
        [expected_at_quarter, 2.0 * expected_at_quarter],
        atol=1e-6,
    )
    assert session.update(ctx, 0.25) is False
    np.testing.assert_allclose(
        ctx.recorded[-1].qpos,
        [expected_at_half, 2.0 * expected_at_half],
        atol=1e-6,
    )
    assert session.update(ctx, 0.5) is True
    np.testing.assert_allclose(ctx.recorded[-1].qpos, [1.0, 2.0], atol=1e-6)

    # advance_from=True incremented from_state.ticks; advance_to=False never incremented to_state.ticks
    assert from_state.ticks == 3
    assert to_state.ticks == 0
    assert to_state.advance_calls == [False, False, False]


def test_running_blend_fallbacks_and_capability_rejection() -> None:
    robot = JointLayout(("j0",))
    ctx = _MiniTransitionContext(robot)
    ctx.last_motor_frame = MotorFrame.create(robot, [10.0], [100.0], [10.0])

    from_none = _DynamicState(
        robot,
        base_qpos=np.array([999.0]),
        step_delta=np.array([0.0]),
        kp=np.array([1.0]),
        kd=np.array([1.0]),
        return_none_on_sample=True,
    )
    to_none = _DynamicState(
        robot,
        base_qpos=np.array([20.0]),
        step_delta=np.array([0.0]),
        kp=np.array([200.0]),
        kd=np.array([20.0]),
        return_none_on_sample=True,
    )

    # When providers return None, blend falls back to last_frame and to_entry
    plan = compile_transition(
        "blend_fb",
        {"type": "running_blend", "duration": 1.0, "curve": "linear"},
    )
    session = plan.create_session(ctx, from_none, to_none)
    session.update(ctx, 0.5)
    np.testing.assert_allclose(ctx.recorded[-1].qpos, [15.0])
    np.testing.assert_allclose(ctx.recorded[-1].kp, [150.0])

    # Static mode (sample_from=False, sample_to=False) does not require RunningFrameProvider
    bare_from = _BareState("bare_from")
    entry_to = _EntryOnlyState(MotorFrame.create(robot, [20.0], [200.0], [20.0]), name="entry_to")
    static_plan = compile_transition(
        "static_blend",
        {
            "type": "running_blend",
            "duration": 1.0,
            "curve": "linear",
            "sample_from": False,
            "sample_to": False,
        },
    )
    static_plan.validate_states(bare_from, entry_to)
    # Previous blend left ctx.last_motor_frame at 15.0; blending to 20.0 at t=0.5 yields 17.5
    s2 = static_plan.create_session(ctx, bare_from, entry_to)
    s2.update(ctx, 0.5)
    np.testing.assert_allclose(ctx.recorded[-1].qpos, [17.5])

    # Requiring running frame on non-provider raises TransitionCapabilityError
    with pytest.raises(TransitionCapabilityError):
        plan.validate_states(bare_from, to_none)
    with pytest.raises(TransitionCapabilityError):
        plan.validate_states(from_none, entry_to)
    with pytest.raises(TransitionCapabilityError):
        static_plan.validate_states(bare_from, bare_from)


def test_sequence_transition_executes_steps_carries_dt_and_validates() -> None:
    robot = JointLayout(("j0",))
    ctx = _MiniTransitionContext(robot)
    ctx.last_motor_frame = MotorFrame.create(robot, [0.0], [0.0], [0.0])

    from_state = _BareState("from")
    to_state = _EntryOnlyState(MotorFrame.create(robot, [2.0], [100.0], [10.0]), name="to")

    with pytest.raises(ValueError, match="must not be empty"):
        compile_transition("empty_seq", {"type": "sequence", "steps": []})

    seq = compile_transition(
        "stand_up_seq",
        {
            "type": "sequence",
            "steps": [
                {"type": "hold", "duration": 0.2},
                {"type": "entry_gain_ramp", "duration": 0.4, "kp_from": "zero", "kd_from": "zero"},
            ],
        },
    )
    assert isinstance(seq, SequenceTransition)
    assert seq.duration == pytest.approx(0.6)
    snap = seq.snapshot()
    assert snap["type"] == "sequence"
    assert len(snap["steps"]) == 2  # type: ignore[arg-type]

    seq.validate_states(from_state, to_state)
    with pytest.raises(TransitionCapabilityError):
        seq.validate_states(from_state, from_state)
    with pytest.raises(RuntimeError, match="has not started"):
        seq.apply(ctx, 0.1, 0.1)

    session = seq.create_session(ctx, from_state, to_state)
    # First 0.1s stays in hold -> qpos remains 0.0, kp remains 0.0
    assert session.update(ctx, 0.1) is False
    np.testing.assert_allclose(ctx.recorded[-1].qpos, [0.0])
    np.testing.assert_allclose(ctx.recorded[-1].kp, [0.0])

    # Next 0.3s finishes remaining 0.1s of hold AND carries 0.2s (50%) into entry_gain_ramp
    assert session.update(ctx, 0.3) is False
    np.testing.assert_allclose(ctx.recorded[-1].qpos, [2.0])
    np.testing.assert_allclose(ctx.recorded[-1].kp, [50.0], atol=1e-4)
    np.testing.assert_allclose(ctx.recorded[-1].kd, [5.0], atol=1e-4)

    # Final 0.2s finishes entry_gain_ramp
    assert session.update(ctx, 0.2) is True
    np.testing.assert_allclose(ctx.recorded[-1].kp, [100.0], atol=1e-4)
    np.testing.assert_allclose(ctx.recorded[-1].kd, [10.0], atol=1e-4)
