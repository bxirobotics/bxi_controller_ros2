"""Functional tests for state_builder, state_machine, controller, resource_manager and control_scheduler."""

from __future__ import annotations

from collections.abc import Callable, Sequence
import math
from pathlib import Path
from threading import Event, current_thread
from types import SimpleNamespace
import zlib

import numpy as np
import pytest

from bxi_example_py_elf3.framework.joints import (
    JointCommandDefaults,
    JointDefault,
    JointLayout,
    JointStateBuffer,
    JointTargetBuffer,
)
from bxi_example_py_elf3.framework.mod_api import (
    JointCommandComposer,
    JointCommandLayer,
    MotorFrame,
    ResourceHandle,
    ResourceKey,
    RobotControlState,
    SingleClassTransition,
    StateBuildContext,
)
from bxi_example_py_elf3.framework.platform.api import RobotObservation
from bxi_example_py_elf3.framework.platform.cpu_affinity import (
    CpuAffinityPlan,
    CpuTopology,
)
import bxi_example_py_elf3.framework.runtime.control_scheduler as scheduler_mod
from bxi_example_py_elf3.framework.runtime.control_scheduler import (
    ControlCycleResult,
    ControlScheduler,
)
from bxi_example_py_elf3.framework.runtime.controller import RobotControlFramework
from bxi_example_py_elf3.framework.runtime.logging import LoggingConfig, ScopedLoggers
import bxi_example_py_elf3.framework.runtime.resource_manager as resource_mgr_mod
from bxi_example_py_elf3.framework.runtime.resource_manager import ResourceManager
from bxi_example_py_elf3.framework.runtime.state_builder import (
    build_robot_states,
    configured_states,
)
from bxi_example_py_elf3.framework.runtime.state_machine import (
    RemoteEventAdapter,
    RobotStateMachine,
    load_state_machine_config,
)
from bxi_example_py_elf3.framework.runtime.transition import (
    register_transition_plugin,
    restore_transition_plugins,
    snapshot_transition_plugins,
)


# ---------------------------------------------------------------------------
# Shared test doubles (public-interface fakes, never mutating private fields)
# ---------------------------------------------------------------------------


class RecordingLogger:
    """Minimal LoggerLike collecting log records and tracking set_level."""

    def __init__(self, name: str = "root") -> None:
        self.name = name
        self.level: int | None = None
        self.records: list[tuple[str, str]] = []
        self.children: dict[str, RecordingLogger] = {}

    def debug(self, msg: str) -> None:
        self.records.append(("debug", msg))

    def info(self, msg: str) -> None:
        self.records.append(("info", msg))

    def warning(self, msg: str) -> None:
        self.records.append(("warning", msg))

    def error(self, msg: str) -> None:
        self.records.append(("error", msg))

    def fatal(self, msg: str) -> None:
        self.records.append(("fatal", msg))

    def set_level(self, level: int) -> None:
        self.level = level

    def get_child(self, name: str) -> RecordingLogger:
        child = self.children.get(name)
        if child is None:
            child = RecordingLogger(name)
            self.children[name] = child
        return child


class FakeRosNode:
    def __init__(self) -> None:
        self._logger = RecordingLogger("ros_node")

    def get_logger(self) -> RecordingLogger:
        return self._logger


class FakeState(RobotControlState):
    """Configurable state recording lifecycle callbacks for state-machine tests."""

    def __init__(
        self,
        name: str,
        state_id: int,
        *,
        available: bool = True,
        resources: Sequence[ResourceHandle[object]] = (),
        on_prepare_error: Exception | None = None,
        handled_actions: Sequence[str] = (),
        on_update_hook: Callable[[object, float], None] | None = None,
    ) -> None:
        super().__init__(name, state_id, resources=resources)
        self.available = available
        self.on_prepare_error = on_prepare_error
        self.handled_actions = set(handled_actions)
        self.on_update_hook = on_update_hook
        self.calls: list[str] = []

    def is_available(self, ctx: object) -> bool:
        del ctx
        return self.available

    def on_prepare(self, ctx: object, from_state: object) -> None:
        del ctx
        self.calls.append(f"prepare:{getattr(from_state, 'name', '')}")
        if self.on_prepare_error is not None:
            raise self.on_prepare_error

    def on_prepare_cancel(self, ctx: object, from_state: object) -> None:
        del ctx
        self.calls.append(f"prepare_cancel:{getattr(from_state, 'name', '')}")

    def on_enter(self, ctx: object) -> None:
        del ctx
        self.calls.append("enter")

    def on_update(self, ctx: object, dt: float) -> None:
        self.calls.append(f"update:{dt:.3f}")
        if self.on_update_hook is not None:
            self.on_update_hook(ctx, dt)

    def on_exit(self, ctx: object) -> None:
        del ctx
        self.calls.append("exit")

    def on_action(self, ctx: object, action_name: str) -> bool:
        del ctx
        self.calls.append(f"action:{action_name}")
        return action_name in self.handled_actions


class FakeSmContext:
    """Minimal RobotControlContext supporting HoldTransition / MotorFrame."""

    def __init__(self, joint_names: Sequence[str] = ("j0", "j1")) -> None:
        self.robot_layout = JointLayout.create(joint_names)
        self.last_motor_frame = MotorFrame.create(
            self.robot_layout,
            [0.0] * len(joint_names),
            [10.0] * len(joint_names),
            [1.0] * len(joint_names),
        )
        self.applied_frames: list[MotorFrame] = []

    def set_motor_target(self, frame: MotorFrame) -> None:
        self.applied_frames.append(frame)


class SyncNodeLifecycle:
    """Implements the synchronous StateNodeLifecycle protocol."""

    def __init__(self, *, fail_states: dict[str, Exception] | None = None) -> None:
        self.fail_states = dict(fail_states or {})
        self.events: list[tuple[str, ...]] = []

    def prepare_state(self, state_name: str) -> None:
        self.events.append(("prepare", state_name))
        if state_name in self.fail_states:
            raise self.fail_states[state_name]

    def cancel_prepared_state(self, state_name: str) -> None:
        self.events.append(("cancel", state_name))

    def finish_transition(self, from_state: str, to_state: str) -> None:
        self.events.append(("finish", from_state, to_state))


class AsyncNodeLifecycle:
    """Implements the asynchronous node preparation & transition lifecycle."""

    def __init__(self) -> None:
        self.status_by_state: dict[str, tuple[str, Exception | None]] = {}
        self.events: list[tuple[str, ...]] = []

    def request_prepare_state(self, state_name: str) -> str:
        self.events.append(("request_prepare", state_name))
        status, _err = self.status_by_state.get(state_name, ("ready", None))
        return status

    def state_preparation_status(self, state_name: str) -> tuple[str, Exception | None]:
        return self.status_by_state.get(state_name, ("ready", None))

    def cancel_prepared_state_async(self, state_name: str) -> None:
        self.events.append(("cancel_async", state_name))

    def finish_transition_async(self, from_state: str, to_state: str) -> None:
        self.events.append(("finish_async", from_state, to_state))


class FailingSessionTransition(SingleClassTransition):
    """Transition plugin whose create_session or apply can raise on demand."""

    type_name = "test_failing_transition"

    def __init__(
        self,
        name: str,
        duration: float,
        *,
        fail_on: str = "apply",
    ) -> None:
        super().__init__(name, duration)
        self._fail_on = fail_on

    @classmethod
    def from_config(cls, name: str, raw: dict[str, object]) -> FailingSessionTransition:
        duration = float(raw.get("duration", 0.0))
        fail_on = str(raw.get("fail_on", "apply"))
        return cls(name, duration, fail_on=fail_on)

    def create_session(self, ctx, from_state, to_state):  # type: ignore[override]
        if self._fail_on == "create":
            raise RuntimeError("session creation exploded")
        return super().create_session(ctx, from_state, to_state)

    def apply(self, ctx, dt: float, progress: float) -> None:  # type: ignore[override]
        del ctx, dt, progress
        if self._fail_on == "apply":
            raise RuntimeError("session apply exploded")


def _make_observation(
    layout: JointLayout,
    *,
    qpos: Sequence[float] | None = None,
    qvel: Sequence[float] | None = None,
    quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
    omega: Sequence[float] = (0.0, 0.0, 0.0),
    raw_cmd_vel: Sequence[float] = (0.0, 0.0, 0.0),
    linear_acceleration: Sequence[float] | None = (0.0, 0.0, 9.81),
    timestamp_ns: int = 1000,
) -> RobotObservation:
    n = layout.dof_num
    buf = JointStateBuffer(layout)
    view = buf.update(
        list(qpos) if qpos is not None else [0.0] * n,
        list(qvel) if qvel is not None else [0.0] * n,
        timestamp_ns=timestamp_ns,
    )
    qxyzw = np.asarray(quat_xyzw, dtype=np.float64)
    qwxyz = np.asarray(
        [qxyzw[3], qxyzw[0], qxyzw[1], qxyzw[2]], dtype=np.float64
    )
    return RobotObservation(
        joints=view,
        quat_xyzw=qxyzw,
        quat_wxyz=qwxyz,
        omega=np.asarray(omega, dtype=np.float64),
        raw_cmd_vel=np.asarray(raw_cmd_vel, dtype=np.float32),
        linear_acceleration=(
            None
            if linear_acceleration is None
            else np.asarray(linear_acceleration, dtype=np.float64)
        ),
    )


def _quat_from_roll_pitch(roll: float, pitch: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    x = sr * cp
    y = cr * sp
    z = -sr * sp
    w = cr * cp
    return (x, y, z, w)


# ===========================================================================
# 1. state_builder.py functional tests
# ===========================================================================


def test_configured_states_compiles_explicit_and_stable_crc_ids() -> None:
    config = {
        "states": {
            "mod/a": {
                "id": 7,
                "params": {"gain": 1.5},
                "speed_profile": "normal",
                "inference_hz": 50,
                "manifest": {"label": "A"},
            },
            "mod/b": {
                "manifest": {"label": "B"},
            },
        }
    }
    compiled = configured_states(config)
    assert [s.name for s in compiled] == ["mod/a", "mod/b"]
    assert compiled[0].state_id == 7
    assert compiled[0].speed_profile == "normal"
    assert compiled[0].inference_hz == 50.0
    assert compiled[0].params == {"gain": 1.5}
    assert compiled[0].manifest == {"label": "A"}
    assert compiled[1].state_id == (zlib.crc32(b"mod/b") & 0x7FFFFFFF)
    assert compiled[1].inference_hz is None


@pytest.mark.parametrize(
    "config,match",
    [
        ({}, "must define states"),
        ({"states": {"a": {"id": True}}}, "must be an integer"),
        ({"states": {"a": {"id": -1}}}, "non-negative int32"),
        ({"states": {"a": {"id": 0x80000000}}}, "non-negative int32"),
        ({"states": {"a": {"id": 5}, "b": {"id": 5}}}, "duplicate state id"),
        ({"states": {"a": {"speed_profile": 123}}}, "must be a string"),
        ({"states": {"a": {"inference_hz": True}}}, "must be a number"),
        ({"states": {"a": {"inference_hz": "50"}}}, "must be a number"),
        ({"states": {"a": {"inference_hz": 0.0}}}, "finite and positive"),
        ({"states": {"a": {"inference_hz": float("inf")}}}, "finite and positive"),
    ],
)
def test_configured_states_rejects_invalid_config(
    config: dict[str, object], match: str
) -> None:
    with pytest.raises(ValueError, match=match):
        configured_states(config)


def test_configured_states_detects_stable_crc32_collision() -> None:
    target_crc = zlib.crc32(b"mod/colliding") & 0x7FFFFFFF
    config = {
        "states": {
            "mod/explicit": {"id": target_crc},
            "mod/colliding": {},
        }
    }
    with pytest.raises(ValueError, match="stable state id collision"):
        configured_states(config)


def test_build_robot_states_wires_metadata_and_validates_factories() -> None:
    config = {
        "states": {
            "mod/run": {
                "id": 11,
                "params": {"scale": 2.0},
                "speed_profile": "fast",
                "inference_hz": 100,
                "manifest": {"label": "Run", "group": "Motion"},
            }
        }
    }

    def factory(ctx: StateBuildContext) -> RobotControlState:
        scale = ctx.float_param("scale", 1.0)
        state = FakeState(ctx.name, ctx.state_id)
        state.manifest["scale"] = scale
        return state

    states = build_robot_states(config, {"mod/run": factory})
    built = states["mod/run"]
    assert built.state_id == 11
    assert built.speed_profile_name == "fast"
    assert built.inference_hz == 100.0
    assert built.manifest["label"] == "Run"
    assert built.manifest["scale"] == 2.0

    with pytest.raises(ValueError, match="no Mod factory registered"):
        build_robot_states(config, {})

    with pytest.raises(TypeError, match="must return RobotControlState"):
        build_robot_states(config, {"mod/run": lambda _ctx: object()})  # type: ignore[arg-type,return-value]

    with pytest.raises(ValueError, match="unknown params"):
        build_robot_states(
            config,
            {"mod/run": lambda ctx: FakeState(ctx.name, ctx.state_id)},
        )


# ===========================================================================
# 2. state_machine.py functional tests
# ===========================================================================


def test_load_state_machine_config_valid_empty_and_invalid(tmp_path: Path) -> None:
    valid_path = tmp_path / "valid.yaml"
    valid_path.write_text("initial_state: a\n", encoding="utf-8")
    assert load_state_machine_config(str(valid_path)) == {"initial_state": "a"}

    empty_path = tmp_path / "empty.yaml"
    empty_path.write_text("", encoding="utf-8")
    assert load_state_machine_config(str(empty_path)) == {}

    list_path = tmp_path / "bad.yaml"
    list_path.write_text("- a\n- b\n", encoding="utf-8")
    with pytest.raises(ValueError, match="must be a YAML map"):
        load_state_machine_config(str(list_path))


def test_remote_event_adapter_edge_detection_and_validation() -> None:
    adapter = RemoteEventAdapter(
        {
            "ev_any": "btn_1",
            "ev_exact": {"slot": "btn_2", "value": 3},
            "ev_map_any": {"slot": "btn_3"},
        },
        initial_values={"ev_any": 1, "unknown_ignored": 9},
    )
    # Initial value for ev_any is already 1 -> no edge emitted.
    msg0 = SimpleNamespace(btn_1=1, btn_2=0, btn_3=0)
    assert adapter.extract_events(msg0) == []

    # sync_only updates baselines without emitting.
    msg_sync = SimpleNamespace(btn_1=2, btn_2=3, btn_3=5)
    assert adapter.extract_events(msg_sync, sync_only=True) == []
    assert adapter.extract_events(msg_sync) == []

    # Exact value mismatch does not emit; match does emit.
    assert adapter.extract_events(SimpleNamespace(btn_1=2, btn_2=2, btn_3=5)) == []
    assert adapter.extract_events(SimpleNamespace(btn_1=4, btn_2=3, btn_3=6)) == [
        "ev_any",
        "ev_exact",
        "ev_map_any",
    ]

    with pytest.raises(ValueError, match="must define a string slot"):
        RemoteEventAdapter({"bad": {"slot": 123}})


def test_state_machine_graph_validation_diagnostics_and_exports(tmp_path: Path) -> None:
    ctx = FakeSmContext()
    logger = RecordingLogger()
    states = {
        "idle": FakeState("idle", 1),
        "walk": FakeState("walk", 2),
        "orphan": FakeState("orphan", 3),
    }

    dot_out = tmp_path / "exports" / "graph.dot"
    mermaid_out = tmp_path / "exports" / "graph.mmd"
    config = {
        "initial_state": "idle",
        "default_transition": "instant",
        "transition_profiles": {
            "instant": {"type": "instant"},
            "hold_short": {"type": "hold", "duration": 0.2},
        },
        "remote_events": {"go_walk": "btn_1"},
        "actions": [
            {
                "from": "idle",
                "event": "go_walk",
                "action": "beep",
                "manifest": {"label": "Beep"},
            }
        ],
        "graph": {
            "validate": True,
            "export": {"dot": str(dot_out), "mermaid": str(mermaid_out)},
        },
        "states": {
            "idle": {
                "transitions": {
                    "on_event": {
                        "go_walk": {
                            "to": "walk",
                            "action": "beep",
                            "transition": "hold_short",
                        },
                        "undeclared_ev": "walk",
                    },
                    "after": [{"seconds": 2.0, "to": "walk"}],
                }
            },
            "walk": {
                "transitions": {
                    "after": [{"after": 1.0, "to": "idle"}],
                }
            },
            "orphan": {},
        },
    }
    sm = RobotStateMachine(ctx, config, states, logger=logger)
    assert dot_out.is_file()
    assert mermaid_out.is_file()
    dot_text = dot_out.read_text(encoding="utf-8")
    mmd_text = mermaid_out.read_text(encoding="utf-8")
    assert '"idle" [shape=doublecircle]' in dot_text
    assert "[hold_short]" in dot_text
    assert "[*] --> idle" in mmd_text
    assert "idle --> walk" in mmd_text

    diags = sm.validate_graph("idle")
    warnings = [d.message for d in diags if d.severity == "warning"]
    assert any("undeclared remote event 'undeclared_ev'" in w for w in warnings)
    assert any("state 'orphan' is unreachable" in w for w in warnings)
    assert any("state 'orphan' has no configured outgoing transitions" in w for w in warnings)
    assert any("automatic after-transition cycle detected" in w for w in warnings)

    snap = sm.snapshot(include_graph=True)
    assert snap["mode"] == "state"
    assert snap["graph"]["actions"][0]["label"] == "Beep"
    assert len(snap["graph"]["transitions"]) == 4


@pytest.mark.parametrize(
    "config_patch,match",
    [
        ({"default_transition": ""}, "must define default_transition"),
        ({"default_transition": "missing"}, "unknown profile 'missing'"),
        ({"initial_state": "nope"}, "unknown initial_state"),
        ({"states": {"ghost": {}}}, "unknown state in state machine config"),
        (
            {"states": {"idle": {"transitions": {"after": "not_a_list"}}}},
            "after must be a list",
        ),
        (
            {"states": {"idle": {"transitions": {"on_event": {"ev": {}}}}}},
            "must define either 'to' or 'action'",
        ),
        (
            {"states": {"idle": {"transitions": {"on_event": {"ev": "unknown"}}}}},
            "targets unknown state 'unknown'",
        ),
        (
            {
                "states": {
                    "idle": {
                        "transitions": {
                            "on_event": {
                                "ev": {
                                    "to": "walk",
                                    "transition": {
                                        "type": "running_blend",
                                        "duration": 0.2,
                                    },
                                }
                            }
                        }
                    }
                }
            },
            "invalid transition idle -> walk",
        ),
        (
            {"states": {"idle": {"transitions": {"on_event": {"ev": {"to": "walk", "delay": -0.1}}}}}},
            "must be >= 0.0",
        ),
        (
            {"states": {"idle": {"transitions": {"on_event": {"ev": {"to": "walk", "delay": True}}}}}},
            "must be a number",
        ),
        (
            {"states": {"idle": {"transitions": {"on_event": {"ev": {"to": 123}}}}}},
            "expected string",
        ),
        (
            {"states": {"idle": {"transitions": {"on_event": {"ev": {"to": "walk", "transition": "no_such_profile"}}}}}},
            "unknown profile 'no_such_profile'",
        ),
        (
            {"states": {"idle": {"transitions": {"on_event": {"ev": {"to": "walk", "transition": {"profile": "no_such"}}}}}}},
            "unknown profile 'no_such'",
        ),
        ({"transition_profiles": "bad"}, "must be a map"),
        ({"transition_profiles": {1: {}}}, "keys must be strings"),
    ],
)
def test_state_machine_rejects_malformed_configs(
    config_patch: dict[str, object], match: str
) -> None:
    ctx = FakeSmContext()
    logger = RecordingLogger()
    states = {"idle": FakeState("idle", 1), "walk": FakeState("walk", 2)}
    base: dict[str, object] = {
        "initial_state": "idle",
        "default_transition": "instant",
        "transition_profiles": {"instant": {"type": "instant"}},
        "states": {"idle": {}, "walk": {}},
    }
    base.update(config_patch)
    with pytest.raises(ValueError, match=match):
        RobotStateMachine(ctx, base, states, logger=logger)


def test_state_machine_validate_disabled_default_initial_and_bad_actions() -> None:
    ctx = FakeSmContext()
    logger = RecordingLogger()
    states = {"first": FakeState("first", 1), "second": FakeState("second", 2)}
    config = {
        # initial_state omitted -> picks first state in dict
        "default_transition": "instant",
        "transition_profiles": {"instant": {"type": "instant"}},
        "graph": {"validate": False},
        "actions": "not-a-list",
        "states": {
            "first": {"transitions": {"on_event": {"broken": "ghost"}}},
            "second": {},
        },
    }
    sm = RobotStateMachine(ctx, config, states, logger=logger, enter_initial=False)
    assert sm.current_state_name == "first"
    assert sm.current_state_id == 1
    assert states["first"].calls == []

    with pytest.raises(ValueError, match="actions must be a list"):
        sm.snapshot(include_graph=True)


def test_state_machine_event_priority_actions_availability_force_and_delays() -> None:
    ctx = FakeSmContext()
    logger = RecordingLogger()
    action_log: list[str] = []

    s_idle = FakeState("idle", 1, handled_actions=("state_act",))
    s_walk = FakeState("walk", 2, available=False)
    s_estop = FakeState("estop", 3, available=False)
    s_delayed = FakeState("delayed", 4, available=True)
    s_idle.inference_hz = 40.0
    s_walk.inference_hz = 100.0

    config = {
        "initial_state": "idle",
        "default_transition": "instant",
        "transition_profiles": {
            "instant": {"type": "instant"},
            "hold_half": {"type": "hold", "duration": 0.5},
        },
        "remote_events": {
            "ev_action_ext": "btn_1",
            "ev_action_state": "btn_2",
            "ev_action_missing": "btn_3",
            "ev_walk": "btn_4",
            "ev_delay": "btn_5",
            "ev_estop": "btn_6",
        },
        "states": {
            "idle": {
                "transitions": {
                    "on_event": {
                        "ev_action_ext": {"action": "ext_act"},
                        "ev_action_state": {"action": "state_act"},
                        "ev_action_missing": {"action": "unknown_act"},
                        "ev_walk": {
                            "to": "walk",
                            "transition": {"profile": "hold_half", "duration": 0.4},
                        },
                        "ev_delay": {"to": "delayed", "delay": 0.3},
                        "ev_estop": "estop",
                    }
                }
            },
            "walk": {
                "transitions": {
                    "on_event": {"ev_estop": "estop"},
                    "after": [{"seconds": 0.2, "action": "ext_act", "to": "idle"}],
                }
            },
            "delayed": {
                "transitions": {"on_event": {"ev_estop": "estop"}}
            },
            "estop": {
                "transitions": {"on_event": {"ev_walk": "idle"}}
            },
        },
    }
    sync_nodes = SyncNodeLifecycle()
    sm = RobotStateMachine(
        ctx,
        config,
        {"idle": s_idle, "walk": s_walk, "estop": s_estop, "delayed": s_delayed},
        action_handlers={"ext_act": lambda: action_log.append("ext")},
        node_lifecycle=sync_nodes,
        logger=logger,
    )

    # 1. Event rule priority: when both ev_action_ext and ev_delay arrive together,
    #    the first rule declared on 'idle' wins and returns without firing the second.
    assert sm.update(0.02, ["ev_delay", "ev_action_ext"]) is False
    assert action_log == ["ext"]
    assert sm.snapshot()["mode"] == "state"

    # 2. State-handled action and unhandled action error.
    sm.update(0.02, ["ev_action_state"])
    assert "action:state_act" in s_idle.calls
    with pytest.raises(ValueError, match="has no handler"):
        sm.update(0.02, ["ev_action_missing"])

    # 3. is_available() == False rejects normal transition; force=True overrides it.
    sm.update(0.02, ["ev_walk"])
    assert sm.current_state_name == "idle"
    assert sm.request_transition("estop", trigger="test", force=False) is False
    assert sm.current_state_name == "idle"

    with pytest.raises(ValueError, match="delay must be >= 0"):
        sm.request_transition("walk", delay=-1.0)
    with pytest.raises(TypeError, match="force must be a bool"):
        sm.request_transition("walk", force="yes")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="unknown transition target"):
        sm.request_transition("nonexistent")

    # 4. Delayed transition: accepted -> pending -> idempotent dedup -> becomes unavailable at expiry -> rejected.
    sm.update(0.02, ["ev_delay"])
    snap_pending = sm.snapshot()
    assert snap_pending["mode"] == "pending"
    assert snap_pending["pending"]["to"] == "delayed"
    # Sending the same event while pending is idempotent and does not reset elapsed.
    sm.update(0.10, ["ev_delay"])
    assert sm.snapshot()["pending"]["elapsed"] == pytest.approx(0.12)
    # Target becomes unavailable before delay completes -> rejected at expiry.
    s_delayed.available = False
    sm.update(0.20, [])
    assert sm.current_state_name == "idle"
    assert sm.snapshot()["mode"] == "state"

    # Delayed transition rejected immediately if target is unavailable.
    s_delayed.available = False
    assert sm.request_transition("delayed", trigger="req_unavail", delay=0.1) is False
    assert sm.update(0.02, ["ev_delay"]) is False
    assert sm.snapshot()["mode"] == "state"

    # Delayed transition succeeds when still available (including with hold transition).
    s_delayed.available = True
    assert sm.request_transition("delayed", trigger="req", delay=0.1, transition="hold_half") is True
    assert sm.request_transition("delayed", trigger="req", delay=0.1, transition="hold_half") is True
    assert sm.update(0.11, []) is True  # expiry starts active hold transition
    assert sm.in_transition is True
    assert sm.update(0.50, []) is True
    assert sm.current_state_name == "delayed"

    # 5. Force transition bypasses is_available=False.
    assert sm.request_transition("estop", trigger="safety", force=True) is True
    assert sm.current_state_name == "estop"

    # 6. Return to idle and test active transition interruption, self-cancel, and completion.
    sm.update(0.02, ["ev_walk"])
    assert sm.current_state_name == "idle"
    s_walk.available = True
    assert sm.update(0.05, ["ev_walk"]) is True
    assert sm.in_transition is True
    assert sm.snapshot()["mode"] == "transition"
    # During transition between idle (40Hz) and walk (100Hz), requested rate is max -> 100Hz.
    assert sm.requested_inference_hz(50.0) == 100.0

    # Duplicate request while active transition is in flight is a no-op.
    assert sm.update(0.05, ["ev_walk"]) is True
    assert sm.in_transition is True

    # Transitioning back to current source state cancels the active transition cleanly.
    assert sm.request_transition("idle", trigger="abort") is True
    assert sm.in_transition is False
    assert "prepare_cancel:idle" in s_walk.calls
    assert ("cancel", "walk") in sync_nodes.events

    # Start transition again and interrupt it mid-flight with a forced estop.
    assert sm.update(0.05, ["ev_walk"]) is True
    assert sm.in_transition is True
    assert sm.request_transition("estop", trigger="e_stop", force=True) is True
    assert sm.in_transition is False
    assert sm.current_state_name == "estop"

    # Complete full hold transition into walk and let after-rule fire once back to idle.
    sm.update(0.02, ["ev_walk"])  # estop -> idle
    assert sm.update(0.10, ["ev_walk"]) is True
    assert sm.update(0.15, []) is True
    assert sm.update(0.20, []) is True  # finishes 0.4s hold
    assert sm.in_transition is False
    assert sm.current_state_name == "walk"
    assert ("finish", "idle", "walk") in sync_nodes.events
    assert sm.requested_inference_hz(50.0) == 100.0

    # Advance walk past after=0.2s -> executes ext_act and transitions to idle.
    sm.update(0.10, [])
    assert sm.current_state_name == "walk"
    sm.update(0.15, [])
    assert sm.current_state_name == "idle"
    assert action_log == ["ext", "ext"]


def test_state_machine_exception_rollback_and_sync_node_failure() -> None:
    ctx = FakeSmContext()
    logger = RecordingLogger()
    saved_plugins = snapshot_transition_plugins()
    try:
        register_transition_plugin(FailingSessionTransition)

        s_idle = FakeState("idle", 1)
        s_bad_prep = FakeState("bad_prep", 2, on_prepare_error=RuntimeError("prep boom"))
        s_ok = FakeState("ok", 3)
        sync_nodes = SyncNodeLifecycle(
            fail_states={"node_fail": RuntimeError("node start boom")}
        )
        s_node_fail = FakeState("node_fail", 4)

        config = {
            "initial_state": "idle",
            "default_transition": "instant",
            "transition_profiles": {
                "instant": {"type": "instant"},
                "fail_create": {
                    "type": "test_failing_transition",
                    "duration": 0.2,
                    "fail_on": "create",
                },
                "fail_apply_zero": {
                    "type": "test_failing_transition",
                    "duration": 0.0,
                    "fail_on": "apply",
                },
                "fail_apply_dur": {
                    "type": "test_failing_transition",
                    "duration": 0.2,
                    "fail_on": "apply",
                },
            },
            "graph": {"validate": False},
            "states": {
                "idle": {},
                "bad_prep": {},
                "ok": {},
                "node_fail": {},
            },
        }
        sm = RobotStateMachine(
            ctx,
            config,
            {
                "idle": s_idle,
                "bad_prep": s_bad_prep,
                "ok": s_ok,
                "node_fail": s_node_fail,
            },
            node_lifecycle=sync_nodes,
            logger=logger,
        )

        # Sync node prepare failure rejects transition without crashing.
        assert sm.request_transition("node_fail") is False
        assert sm.current_state_name == "idle"

        # on_prepare raising cancels prepared nodes.
        with pytest.raises(RuntimeError, match="prep boom"):
            sm.request_transition("bad_prep")
        assert ("cancel", "bad_prep") in sync_nodes.events

        # create_session raising calls on_prepare_cancel and cancels nodes.
        with pytest.raises(RuntimeError, match="session creation exploded"):
            sm.request_transition("ok", transition="fail_create")
        assert "prepare_cancel:idle" in s_ok.calls
        assert ("cancel", "ok") in sync_nodes.events

        # duration == 0 session.update raising cancels active transition cleanly.
        s_ok.calls.clear()
        with pytest.raises(RuntimeError, match="session apply exploded"):
            sm.request_transition("ok", transition="fail_apply_zero")
        assert sm.in_transition is False
        assert "prepare_cancel:idle" in s_ok.calls

        # duration > 0 session.update raising during sm.update cancels active transition.
        s_ok.calls.clear()
        assert sm.request_transition("ok", transition="fail_apply_dur") is True
        assert sm.in_transition is True
        with pytest.raises(RuntimeError, match="session apply exploded"):
            sm.update(0.05, [])
        assert sm.in_transition is False
        assert "prepare_cancel:idle" in s_ok.calls
    finally:
        restore_transition_plugins(saved_plugins)


def test_state_machine_async_resource_and_node_preparation_flows(tmp_path: Path) -> None:
    ctx = FakeSmContext()
    logger = RecordingLogger()
    rm = ResourceManager()
    gate_ok = Event()
    gate_fail = Event()
    gate_discard = Event()

    key_ok: ResourceKey[str] = ResourceKey("mod/ok_model")
    key_fail: ResourceKey[str] = ResourceKey("mod/fail_model")
    key_discard: ResourceKey[str] = ResourceKey("mod/discard_model")

    def make_ok(_load_ctx) -> str:
        gate_ok.wait(timeout=5.0)
        return "MODEL_READY"

    def make_fail(_load_ctx) -> str:
        gate_fail.wait(timeout=5.0)
        raise RuntimeError("corrupt weights")

    def make_discard(_load_ctx) -> str:
        gate_discard.wait(timeout=5.0)
        return "DISCARDED_READY"

    try:
        rm.register(key_ok, owner="mod", root=tmp_path, factory=make_ok, policy="on_demand")
        rm.register(key_fail, owner="mod", root=tmp_path, factory=make_fail, policy="on_demand")
        rm.register(
            key_discard, owner="mod", root=tmp_path, factory=make_discard, policy="on_demand"
        )

        h_ok = rm.handle(key_ok)
        h_fail = rm.handle(key_fail)
        h_discard = rm.handle(key_discard)

        async_nodes = AsyncNodeLifecycle()
        async_nodes.status_by_state["target_ok"] = ("loading", None)
        async_nodes.status_by_state["target_node_fail"] = (
            "failed",
            RuntimeError("async node crash"),
        )

        source_hook_trigger = [False]
        sm_holder: list[RobotStateMachine] = []

        def on_idle_update(_ctx: object, _dt: float) -> None:
            if source_hook_trigger[0]:
                source_hook_trigger[0] = False
                # Source state forces transition to safe before preparing commits.
                sm_holder[0].request_transition("safe", trigger="safety", force=True)

        s_idle = FakeState("idle", 1, on_update_hook=on_idle_update)
        s_target_ok = FakeState("target_ok", 2, resources=(h_ok,))
        s_target_fail = FakeState("target_fail", 3, resources=(h_fail,))
        s_target_node_fail = FakeState("target_node_fail", 4)
        s_target_discard = FakeState("target_discard", 5, resources=(h_discard,))
        s_safe = FakeState("safe", 6)

        config = {
            "initial_state": "idle",
            "default_transition": "instant",
            "transition_profiles": {"instant": {"type": "instant"}},
            "graph": {"validate": False},
            "states": {
                "idle": {},
                "target_ok": {},
                "target_fail": {},
                "target_node_fail": {},
                "target_discard": {},
                "safe": {},
            },
        }
        sm = RobotStateMachine(
            ctx,
            config,
            {
                "idle": s_idle,
                "target_ok": s_target_ok,
                "target_fail": s_target_fail,
                "target_node_fail": s_target_node_fail,
                "target_discard": s_target_discard,
                "safe": s_safe,
            },
            node_lifecycle=async_nodes,
            logger=logger,
        )
        sm_holder.append(sm)

        # 1. Async node fails immediately on request_prepare_state -> rejected.
        assert sm.request_transition("target_node_fail") is False
        assert sm.current_state_name == "idle"

        # 2. Request target_ok: resource & async node both loading -> enters preparing mode.
        assert sm.request_transition("target_ok", trigger="user") is True
        snap = sm.snapshot()
        assert snap["mode"] == "preparing"
        assert snap["preparing"]["to"] == "target_ok"
        assert snap["preparing"]["resources"][0]["id"] == "mod/ok_model"

        # Duplicate request while preparing is deduplicated.
        assert sm.request_transition("target_ok", trigger="user") is True

        # Still loading -> stays in idle during update_current_state.
        sm.update_current_state(0.02)
        assert sm.current_state_name == "idle"

        # Finish resource loading while node is still loading -> still waiting.
        gate_ok.set()
        for _ in range(200):
            if h_ok.status == "ready":
                break
            Event().wait(0.005)
        assert h_ok.status == "ready"
        sm.update_current_state(0.02)
        assert sm.current_state_name == "idle"

        # Mark async node ready -> commits transition on next update_current_state.
        async_nodes.status_by_state["target_ok"] = ("ready", None)
        sm.update_current_state(0.02)
        assert sm.current_state_name == "target_ok"
        assert ("finish_async", "idle", "target_ok") in async_nodes.events

        # 3. Return to idle and test async resource failure rollback.
        assert sm.request_transition("idle") is True
        assert sm.request_transition("target_fail") is True
        gate_fail.set()
        for _ in range(200):
            if h_fail.status == "failed":
                break
            Event().wait(0.005)
        assert h_fail.status == "failed"
        sm.update_current_state(0.02)
        assert sm.current_state_name == "idle"
        assert ("cancel_async", "target_fail") in async_nodes.events
        # Subsequent request against already-failed resource fails immediately.
        assert sm.request_transition("target_fail") is False

        # 4. Async node fails during polling -> rejects cleanly.
        async_nodes.status_by_state["target_ok"] = ("loading", None)
        assert sm.request_transition("target_ok") is True
        async_nodes.status_by_state["target_ok"] = ("failed", RuntimeError("late node fail"))
        sm.update_current_state(0.02)
        assert sm.current_state_name == "idle"

        # 5. Target becomes unavailable before async preparation commits -> cancelled.
        async_nodes.status_by_state["target_ok"] = ("loading", None)
        assert sm.request_transition("target_ok") is True
        async_nodes.status_by_state["target_ok"] = ("ready", None)
        s_target_ok.available = False
        sm.update_current_state(0.02)
        assert sm.current_state_name == "idle"
        assert ("cancel_async", "target_ok") in async_nodes.events

        # 6. Safety switch inside on_update supersedes ready preparing transition.
        assert sm.request_transition("target_discard") is True
        gate_discard.set()
        for _ in range(200):
            if h_discard.status == "ready":
                break
            Event().wait(0.005)
        source_hook_trigger[0] = True
        sm.update_current_state(0.02)
        assert sm.current_state_name == "safe"
    finally:
        gate_ok.set()
        gate_fail.set()
        gate_discard.set()
        rm.close()


# ===========================================================================
# 3. resource_manager.py functional tests
# ===========================================================================


def test_resource_manager_lifecycle_caching_and_close_order(tmp_path: Path) -> None:
    close_order: list[str] = []

    class CloseableResource:
        def __init__(self, tag: str, fail_on_close: bool = False) -> None:
            self.tag = tag
            self.fail_on_close = fail_on_close

        def close(self) -> None:
            close_order.append(self.tag)
            if self.fail_on_close:
                raise RuntimeError(f"close failed: {self.tag}")

    rm = ResourceManager()
    k_start = ResourceKey("m/start")
    k_lazy = ResourceKey("m/lazy")
    k_none = ResourceKey("m/none")
    k_unknown = ResourceKey("m/missing")

    # Invalid policy rejected.
    with pytest.raises(ValueError, match="policy must be"):
        rm.register(
            k_start, owner="m", root=tmp_path, factory=lambda _c: object(), policy="bad"  # type: ignore[arg-type]
        )

    calls = {"lazy": 0}
    rm.register(
        k_start,
        owner="m",
        root=tmp_path,
        factory=lambda _c: CloseableResource("start", fail_on_close=True),
        policy="startup",
    )
    with pytest.raises(ValueError, match="duplicate resource"):
        rm.register(
            k_start, owner="m2", root=tmp_path, factory=lambda _c: object(), policy="startup"
        )

    def lazy_factory(ctx) -> CloseableResource:
        calls["lazy"] += 1
        assert ctx.mod_id == "m"
        assert ctx.mod_root == tmp_path
        return CloseableResource("lazy")

    rm.register(k_lazy, owner="m", root=tmp_path, factory=lazy_factory, policy="on_demand")
    rm.register(k_none, owner="m", root=tmp_path, factory=lambda _c: None, policy="on_demand")

    with pytest.raises(ValueError, match="no loaded Mod provides"):
        rm.handle(k_unknown)

    h_start = rm.handle(k_start)
    h_lazy = rm.handle(k_lazy)
    h_none = rm.handle(k_none)

    # Unloaded get fails.
    with pytest.raises(RuntimeError, match="is unloaded"):
        h_lazy.get()

    rm.load_startup()
    assert h_start.status == "ready"
    assert h_start.get().tag == "start"
    assert h_start.error is None

    # Registering startup resource after startup began is forbidden.
    with pytest.raises(RuntimeError, match="after startup loading began"):
        rm.register(
            ResourceKey("m/late_startup"),
            owner="m",
            root=tmp_path,
            factory=lambda _c: object(),
            policy="startup",
        )

    # On-demand request is cached and idempotent.
    h_lazy.request()
    h_lazy.request()
    for _ in range(200):
        if h_lazy.status == "ready":
            break
        Event().wait(0.005)
    assert h_lazy.status == "ready"
    assert h_lazy.get() is h_lazy.get()
    assert calls["lazy"] == 1

    # Factory returning None transitions to failed.
    h_none.request()
    for _ in range(200):
        if h_none.status == "failed":
            break
        Event().wait(0.005)
    assert h_none.status == "failed"
    assert isinstance(h_none.error, RuntimeError)
    with pytest.raises(RuntimeError, match="preparation failed"):
        h_none.get()

    # Close invokes close() in reverse registration order and raises first error.
    with pytest.raises(RuntimeError, match="close failed: start"):
        rm.close()
    assert close_order == ["lazy", "start"]

    # Second close is idempotent; register/request after close raise.
    rm.close()
    with pytest.raises(RuntimeError, match="closed"):
        rm.register(
            ResourceKey("m/after"), owner="m", root=tmp_path, factory=lambda _c: 1, policy="on_demand"
        )
    with pytest.raises(RuntimeError, match="closed"):
        rm.request(k_lazy)


def test_resource_manager_startup_failure_timeout_and_affinity_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # 1. Startup factory failure raises on load_startup().
    rm_fail = ResourceManager()
    try:
        rm_fail.register(
            ResourceKey("m/boom"),
            owner="m",
            root=tmp_path,
            factory=lambda _c: (_ for _ in ()).throw(ValueError("bad file")),
            policy="startup",
        )
        with pytest.raises(RuntimeError, match="cannot prepare startup resource"):
            rm_fail.load_startup()
    finally:
        rm_fail.close()

    # 2. Stuck factory triggers bounded close timeout without deadlocking.
    release = Event()
    started = Event()
    rm_stuck = ResourceManager()
    rm_stuck.register(
        ResourceKey("m/stuck"),
        owner="m",
        root=tmp_path,
        factory=lambda _c: (started.set(), release.wait(timeout=5.0), "done")[2],
        policy="on_demand",
    )
    rm_stuck.request(ResourceKey("m/stuck"))
    assert started.wait(timeout=2.0)
    with pytest.raises(RuntimeError, match="did not stop within"):
        rm_stuck.close(timeout=0.05)
    release.set()

    # 3. Worker affinity configuration failure surfaces cleanly during __init__.
    def boom_affinity(*_args, **_kwargs) -> None:
        raise OSError("affinity denied")

    monkeypatch.setattr(resource_mgr_mod, "configure_current_thread", boom_affinity)
    with pytest.raises(RuntimeError, match="cannot initialize resource worker"):
        ResourceManager(cpu_affinity=frozenset((0,)))


# ===========================================================================
# 4. controller.py (RobotControlFramework) multi-cycle closed-loop tests
# ===========================================================================


def _write_test_mod(
    root: Path,
    *,
    include_disabled: bool = False,
    include_unavailable: bool = False,
    initial_needs_on_demand: bool = False,
    fail_on_bind: bool = False,
    fail_on_unbind: bool = False,
) -> Path:
    mod_dir = root / "com.test.ctrl"
    mod_dir.mkdir(parents=True)
    mod_yaml = """
schema: 1
id: com.test.ctrl
name: Test Control Mod
version: 1.0.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements:
  python: []
  ros: []
  system: []
events:
  start_walk:
    slot: btn_1
    value: 1
  go_idle:
    slot: btn_2
    value: 1
  estop:
    slot: btn_3
    value: 1
speed_profiles:
  walk_gear:
    vx_scale: 0.5
    vx_min: -0.6
    vx_max: 0.8
    vy_scale: 0.5
    vy_min: -0.3
    vy_max: 0.3
    yaw_scale: 1.0
    yaw_min: -0.5
    yaw_max: 0.5
states:
  idle:
    id: 1
    manifest:
      label: Idle
  walk:
    id: 2
    inference_hz: 100
    speed_profile: walk_gear
    manifest:
      label: Walk
  protect:
    id: 3
    manifest:
      label: Protect
nodes: {}
routes:
  - from: idle
    event: start_walk
    to: walk
  - from: walk
    event: go_idle
    to: idle
  - from: walk
    event: estop
    to: protect
  - from: idle
    event: estop
    to: protect
  - from: protect
    event: go_idle
    to: idle
actions: []
"""
    (mod_dir / "mod.yaml").write_text(mod_yaml, encoding="utf-8")

    plugin_py = f"""
from __future__ import annotations
import numpy as np
from bxi_example_py_elf3.framework.joints import JointLayout, JointTargetBuffer
from bxi_example_py_elf3.framework.mod_api import (
    JointCommandComposer,
    JointCommandLayer,
    ModDefinition,
    ModLoadContext,
    MotorFrame,
    ResourceKey,
    RobotControlState,
    StateBuildContext,
)

OVERLAY_ENABLED = [True]
FAIL_ON_BIND = {fail_on_bind!r}
FAIL_ON_UNBIND = {fail_on_unbind!r}
INITIAL_NEEDS_ON_DEMAND = {initial_needs_on_demand!r}


class IdleState(RobotControlState):
    def __init__(self, ctx: StateBuildContext, resources=()):
        super().__init__(ctx.name, ctx.state_id, resources=resources)
        self.entered = 0
        self.unbound = 0
        # Subset layout omitting 'arm_joint' to verify JointCommandDefaults resolution.
        self._subset_layout = JointLayout.create(("hip_joint", "knee_joint"))

    def on_bind(self, ctx):
        if FAIL_ON_BIND:
            raise RuntimeError("bind exploded")

    def on_unbind(self, ctx):
        self.unbound += 1
        if FAIL_ON_UNBIND:
            raise RuntimeError("unbind exploded")

    def on_enter(self, ctx):
        self.entered += 1

    def on_update(self, ctx, dt: float) -> None:
        frame = self._motor_frame(
            ctx,
            [0.1, 0.2],
            [20.0, 25.0],
            [1.0, 1.5],
            layout=self._subset_layout,
        )
        self._apply_frame(ctx, frame)


class WalkState(RobotControlState):
    def __init__(self, ctx: StateBuildContext):
        super().__init__(ctx.name, ctx.state_id)
        self._composer = None
        self._base_buf = None
        self._overlay_buf = None

    def on_enter(self, ctx):
        layout = ctx.robot_layout
        self._base_buf = JointTargetBuffer(layout)
        self._overlay_buf = JointTargetBuffer(JointLayout.create(("arm_joint",)))
        self._composer = JointCommandComposer(
            layout,
            (
                JointCommandLayer("base", self._base_buf.view),
                JointCommandLayer("arm_overlay", self._overlay_buf.view, override=True),
            ),
        )

    def on_update(self, ctx, dt: float) -> None:
        if ctx.is_orientation_unsafe(ctx.current_quat_xyzw):
            ctx.request_state("com.test.ctrl/protect", trigger="tilt_guard", force=True)
            return
        cmd = self.get_cmd_vel(ctx)
        self._base_buf.update(
            [float(cmd[0]), float(cmd[1]), 0.0],
            [30.0, 30.0, 30.0],
            [2.0, 2.0, 2.0],
        )
        if OVERLAY_ENABLED[0]:
            self._overlay_buf.update([1.25], [45.0], [3.5])
        else:
            self._overlay_buf.update([0.0], [30.0], [2.0])
        self._apply_frame(ctx, self._composer.compose())


class ProtectState(RobotControlState):
    def __init__(self, ctx: StateBuildContext):
        super().__init__(ctx.name, ctx.state_id)

    def on_update(self, ctx, dt: float) -> None:
        # Protection mode ignores overlays and outputs pure damped zero-torque hold.
        n = ctx.robot_layout.dof_num
        frame = self._motor_frame(
            ctx,
            ctx.robot_joints.position,
            [0.0] * n,
            [4.0] * n,
        )
        self._apply_frame(ctx, frame)


def create_mod(load_ctx: ModLoadContext) -> ModDefinition:
    lazy_key = ResourceKey("com.test.ctrl/lazy_asset")
    load_ctx.register_resource(lazy_key, lambda _c: "lazy", policy="on_demand")
    idle_resources = (load_ctx.resource(lazy_key),) if INITIAL_NEEDS_ON_DEMAND else ()
    return ModDefinition(
        state_factories={{
            "idle": lambda ctx: IdleState(ctx, resources=idle_resources),
            "walk": lambda ctx: WalkState(ctx),
            "protect": lambda ctx: ProtectState(ctx),
        }}
    )
"""
    (mod_dir / "plugin.py").write_text(plugin_py, encoding="utf-8")

    if include_disabled:
        dis_dir = root / "com.test.disabled"
        dis_dir.mkdir(parents=True)
        (dis_dir / "mod.yaml").write_text(
            """
schema: 1
id: com.test.disabled
name: Disabled Mod
version: 0.1.0
api: ">=4,<5"
enable: false
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements: {python: [], ros: [], system: []}
events: {}
states: {}
nodes: {}
routes: []
actions: []
""",
            encoding="utf-8",
        )

    if include_unavailable:
        unavail_dir = root / "com.test.unavail"
        unavail_dir.mkdir(parents=True)
        (unavail_dir / "mod.yaml").write_text(
            """
schema: 1
id: com.test.unavail
name: Unavailable Mod
version: 0.2.0
api: ">=4,<5"
enable: true
entrypoint: plugin:create_mod
visibility: public
requires: []
conflicts: []
python_exports: []
runtime_requirements:
  python:
    - import: definitely_nonexistent_pkg_xyz
  ros: []
  system: []
events: {}
states: {}
nodes: {}
routes: []
actions: []
""",
            encoding="utf-8",
        )
    return root


def _base_ctrl_config(initial_state: str = "com.test.ctrl/idle") -> dict[str, object]:
    return {
        "initial_state": initial_state,
        "mod_paths": [],
        "default_transition": "instant",
        "transition_profiles": {"instant": {"type": "instant"}},
    }


def _make_scoped_loggers() -> tuple[RecordingLogger, ScopedLoggers]:
    root = RecordingLogger("root")
    return root, ScopedLoggers(root, LoggingConfig())


def test_controller_full_multi_cycle_closed_loop(tmp_path: Path) -> None:
    mods_root = _write_test_mod(
        tmp_path, include_disabled=True, include_unavailable=True
    )
    ros_node = FakeRosNode()
    _, loggers = _make_scoped_loggers()
    layout = JointLayout.create(("hip_joint", "knee_joint", "arm_joint"))
    defaults = JointCommandDefaults(
        {"arm_joint": JointDefault(position=-0.5, kp=12.0, kd=0.8)}
    )
    plan = CpuAffinityPlan.from_topology(
        CpuTopology(
            allowed_cpus=frozenset((0, 1)),
            physical_cores=(frozenset((0,)), frozenset((1,))),
            capacity_by_cpu={0: 100, 1: 100},
        )
    )

    fw = RobotControlFramework(
        _base_ctrl_config(),
        built_in_mod_root=mods_root,
        command_defaults=defaults,
        ros_node=ros_node,
        loggers=loggers,
        control_period=0.02,
        cpu_affinity_plan=plan,
    )
    try:
        assert fw.ros_node is ros_node
        assert fw.current_state_name == "com.test.ctrl/idle"
        assert fw.current_state_id == 1
        assert fw.desired_control_period == pytest.approx(0.02)

        # Before first observation, layout/joints/frame/last_motor_frame raise RuntimeError.
        for attr in ("robot_layout", "robot_joints", "inference_frame", "last_motor_frame"):
            with pytest.raises(RuntimeError):
                getattr(fw, attr)

        # Invalid force type rejected; pre-observation request_state is queued.
        with pytest.raises(TypeError, match="force must be a bool"):
            fw.request_state("com.test.ctrl/walk", trigger="bad", force="true")  # type: ignore[arg-type]

        fw.log_startup()
        fw.maintenance_update()

        class DummyExecutor:
            def __init__(self) -> None:
                self.nodes: list[object] = []

            def add_node(self, node: object) -> None:
                self.nodes.append(node)

            def remove_node(self, node: object) -> None:
                self.nodes.remove(node)

        exec_fake = DummyExecutor()
        fw.attach_executor(exec_fake)
        fw.detach_executor()

        # Cycle 1: idle produces subset frame -> resolved with JointCommandDefaults for arm_joint.
        obs1 = _make_observation(layout, qpos=[0.0, 0.0, 0.0], linear_acceleration=None)
        frame1 = fw.update(obs1, [], 0.02)
        assert frame1 is not None
        assert fw.loop_count == 1
        assert fw.inference_frame.linear_acceleration is None
        np.testing.assert_allclose(frame1.qpos, [0.1, 0.2, -0.5])
        np.testing.assert_allclose(frame1.kp, [20.0, 25.0, 12.0])
        np.testing.assert_allclose(frame1.kd, [1.0, 1.5, 0.8])
        np.testing.assert_allclose(fw.last_motor_frame.qpos, [0.1, 0.2, -0.5])

        # Remote event extraction (sync_only + edge) transitions idle -> walk.
        assert fw.extract_remote_events(SimpleNamespace(btn_1=0, btn_2=0, btn_3=0), sync_only=True) == []
        events = fw.extract_remote_events(SimpleNamespace(btn_1=1, btn_2=0, btn_3=0))
        assert events == ["com.test.ctrl/start_walk"]

        # Cycle 2: enter walk, speed_profile clamps raw_cmd_vel (2.0*0.5=1.0 -> 0.8, -1.0*0.5=-0.5 -> -0.3),
        # and arm overlay overrides arm_joint to qpos=1.25, kp=45.
        obs2 = _make_observation(
            layout,
            qpos=[0.1, 0.2, 0.3],
            raw_cmd_vel=(2.0, -1.0, 0.9),
            linear_acceleration=(0.1, -0.2, 9.8),
        )
        frame2 = fw.update(obs2, events, 0.02)
        assert fw.current_state_name == "com.test.ctrl/walk"
        assert fw.desired_control_period == pytest.approx(0.01)  # 100 Hz
        assert fw.inference_frame.linear_acceleration is not None
        np.testing.assert_allclose(fw.current_cmd_vel, [0.8, -0.3, 0.5], atol=1e-6)
        assert frame2 is not None
        np.testing.assert_allclose(frame2.qpos, [0.8, -0.3, 1.25], atol=1e-6)
        np.testing.assert_allclose(frame2.kp, [30.0, 30.0, 45.0])

        # Orientation safety check: safe within 60 deg, unsafe beyond 60 deg, plus sin_pitch clamping.
        assert fw.is_orientation_unsafe(_quat_from_roll_pitch(0.2, -0.2)) is False
        assert fw.is_orientation_unsafe(_quat_from_roll_pitch(math.radians(70.0), 0.0)) is True
        assert fw.is_orientation_unsafe(_quat_from_roll_pitch(0.0, math.radians(-70.0))) is True
        assert fw.is_orientation_unsafe((0.0, 2.0, 0.0, 2.0)) is True  # sin_pitch > 1 clamped
        assert fw.is_orientation_unsafe((0.0, -2.0, 0.0, 2.0)) is True  # sin_pitch < -1 clamped

        # Cycle 3: tilted observation -> WalkState triggers forced protection;
        # Cycle 4: ProtectState runs and masks overlay with damped zero-kp frame.
        obs_tilted = _make_observation(
            layout,
            qpos=[0.4, 0.5, 0.6],
            quat_xyzw=_quat_from_roll_pitch(math.radians(75.0), 0.0),
        )
        fw.update(obs_tilted, [], 0.01)
        assert fw.current_state_name == "com.test.ctrl/protect"
        frame_protect = fw.update(obs_tilted, [], 0.02)
        assert frame_protect is not None
        np.testing.assert_allclose(frame_protect.qpos, [0.4, 0.5, 0.6])
        np.testing.assert_allclose(frame_protect.kp, [0.0, 0.0, 0.0])
        np.testing.assert_allclose(frame_protect.kd, [4.0, 4.0, 4.0])

        # preheat_model runs reset + non-advancing step, and rejects wrong command shape.
        preheat_calls: list[tuple[str, object]] = []

        class FakeModel:
            def reset(self, frame) -> None:
                preheat_calls.append(("reset", frame.timestamp_ns))

            def step(self, frame, dt: float, *, advance: bool) -> None:
                preheat_calls.append(("step", (dt, advance, frame.command.tolist())))

        fw.preheat_model(FakeModel(), command=[0.1, 0.2, 0.3])
        assert preheat_calls[0][0] == "reset"
        assert preheat_calls[1][1][1] is False
        np.testing.assert_allclose(preheat_calls[1][1][2], [0.1, 0.2, 0.3], atol=1e-6)
        with pytest.raises(ValueError, match="preheat command shape"):
            fw.preheat_model(FakeModel(), command=[0.1, 0.2])

        # Layout change & bad vector shape rejected cleanly.
        other_layout = JointLayout.create(("hip_joint", "knee_joint"))
        with pytest.raises(ValueError, match="robot joint layout changed"):
            fw.update(_make_observation(other_layout), [], 0.02)
        bad_obs = _make_observation(layout)
        bad_obs.omega = np.zeros(2, dtype=np.float64)
        with pytest.raises(ValueError, match="omega has shape"):
            fw.update(bad_obs, [], 0.02)

        # Snapshot reports mods (loaded + unavailable + disabled), loop_count, graph.
        snap = fw.snapshot(include_graph=True)
        assert snap["loop_count"] == 4
        mod_statuses = {m["id"]: m["status"] for m in snap["mods"]}
        assert mod_statuses["com.test.ctrl"] == "loaded"
        assert mod_statuses["com.test.disabled"] == "disabled"
        assert mod_statuses["com.test.unavail"] == "unavailable"
        assert "graph" in snap
    finally:
        fw.close()

    # Post-close semantics: idempotent close, update raises, maintenance_update is no-op.
    fw.close()
    fw.maintenance_update()
    with pytest.raises(RuntimeError, match="closed"):
        fw.update(_make_observation(layout), [], 0.02)


def test_controller_pre_observation_request_and_startup_validation_errors(
    tmp_path: Path,
) -> None:
    mods_root = _write_test_mod(tmp_path / "m_ok")
    _, loggers = _make_scoped_loggers()
    layout = JointLayout.create(("hip_joint", "knee_joint", "arm_joint"))
    defaults = JointCommandDefaults(
        {"arm_joint": JointDefault(position=0.0, kp=10.0, kd=1.0)}
    )

    # 1. Pre-observation request_state is applied on first update().
    fw = RobotControlFramework(
        _base_ctrl_config(),
        built_in_mod_root=mods_root,
        command_defaults=defaults,
        ros_node=FakeRosNode(),
        loggers=loggers,
    )
    try:
        assert fw.request_state("com.test.ctrl/protect", trigger="boot_estop", force=True) is True
        fw.update(_make_observation(layout), [], 0.02)
        assert fw.current_state_name == "com.test.ctrl/protect"
    finally:
        fw.close()

    # 2. Validation failures during __init__.
    with pytest.raises(ValueError, match="control_period must be greater than zero"):
        RobotControlFramework(
            _base_ctrl_config(),
            built_in_mod_root=mods_root,
            command_defaults=defaults,
            ros_node=FakeRosNode(),
            loggers=loggers,
            control_period=0.0,
        )

    bad_mod_paths = dict(_base_ctrl_config(), mod_paths="not-a-list")
    with pytest.raises(ValueError, match="mod_paths must be a list"):
        RobotControlFramework(
            bad_mod_paths,
            built_in_mod_root=mods_root,
            command_defaults=defaults,
            ros_node=FakeRosNode(),
            loggers=loggers,
        )

    with pytest.raises(ValueError, match="initial_state references unavailable"):
        RobotControlFramework(
            _base_ctrl_config(initial_state="com.test.ctrl/missing"),
            built_in_mod_root=mods_root,
            command_defaults=defaults,
            ros_node=FakeRosNode(),
            loggers=loggers,
        )

    # Resolver access before first observation raises RuntimeError.
    fw_pre = RobotControlFramework(
        _base_ctrl_config(),
        built_in_mod_root=mods_root,
        command_defaults=defaults,
        ros_node=FakeRosNode(),
        loggers=loggers,
    )
    try:
        sub = MotorFrame.empty(JointLayout.create(("hip_joint",)))
        out = MotorFrame.empty(layout)
        with pytest.raises(RuntimeError, match="not initialized"):
            fw_pre.resolve_motor_frame(sub, out)
        # Force set_motor_target to take non-direct path fails cleanly before layout binding.
        with pytest.raises(RuntimeError, match="not bound"):
            fw_pre.set_motor_target(sub)
    finally:
        fw_pre.close()

    # 3. Initial state requiring non-startup resource rejected and cleaned up.
    mods_lazy = _write_test_mod(tmp_path / "m_lazy", initial_needs_on_demand=True)
    with pytest.raises(ValueError, match="not policy='startup'"):
        RobotControlFramework(
            _base_ctrl_config(),
            built_in_mod_root=mods_lazy,
            command_defaults=defaults,
            ros_node=FakeRosNode(),
            loggers=loggers,
        )

    # 4. State on_bind failure triggers full cleanup rollback.
    mods_bind_fail = _write_test_mod(tmp_path / "m_bind_fail", fail_on_bind=True)
    with pytest.raises(RuntimeError, match="bind exploded"):
        RobotControlFramework(
            _base_ctrl_config(),
            built_in_mod_root=mods_bind_fail,
            command_defaults=defaults,
            ros_node=FakeRosNode(),
            loggers=loggers,
        )

    # 5. State on_unbind failure still closes node_manager & runtime and re-raises,
    #    even when subsequent cleanup steps also raise.
    mods_unbind_fail = _write_test_mod(tmp_path / "m_unbind_fail", fail_on_unbind=True)
    fw_u = RobotControlFramework(
        _base_ctrl_config(),
        built_in_mod_root=mods_unbind_fail,
        command_defaults=defaults,
        ros_node=FakeRosNode(),
        loggers=loggers,
    )
    orig_node_close = fw_u.node_manager.close
    orig_rt_close = fw_u.mod_runtime.close

    def failing_node_close() -> None:
        orig_node_close()
        raise RuntimeError("node close secondary boom")

    def failing_rt_close() -> None:
        orig_rt_close()
        raise RuntimeError("runtime close secondary boom")

    fw_u.node_manager.close = failing_node_close  # type: ignore[method-assign]
    fw_u.mod_runtime.close = failing_rt_close  # type: ignore[method-assign]
    with pytest.raises(RuntimeError, match="unbind exploded"):
        fw_u.close()


# ===========================================================================
# 5. control_scheduler.py functional tests (controlled clock & event sync)
# ===========================================================================


@pytest.mark.parametrize(
    "kwargs,match",
    [
        ({"period_sec": 0.0, "compute_budget_sec": 0.0}, "period must be greater than zero"),
        ({"period_sec": 0.02, "compute_budget_sec": -0.001}, "compute budget"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.02}, "compute budget"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.002, "deadline_tolerance_sec": -0.001}, "deadline tolerance"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.002, "realtime_priority": 100}, "realtime priority"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.002, "cpu_affinity": True}, "CPU indices"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.002, "cpu_affinity": -2}, "-1 or non-negative"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.002, "cpu_affinity": "0"}, "CPU indices"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.002, "cpu_affinity": []}, "must not be empty"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.002, "cpu_affinity": [-1]}, "non-negative indices"),
        ({"period_sec": 0.02, "compute_budget_sec": 0.002, "cpu_affinity": object()}, "CPU indices"),
    ],
)
def test_control_scheduler_constructor_validation(
    kwargs: dict[str, object], match: str
) -> None:
    logger = RecordingLogger()
    with pytest.raises(ValueError, match=match):
        ControlScheduler(
            lambda: ControlCycleResult(state="ok"),
            logger=logger,
            **kwargs,  # type: ignore[arg-type]
        )


def test_control_scheduler_affinity_normalization_and_empty_snapshot() -> None:
    logger = RecordingLogger()
    s1 = ControlScheduler(
        lambda: ControlCycleResult(state="ok"),
        period_sec=0.02,
        compute_budget_sec=0.002,
        cpu_affinity=-1,
        logger=logger,
    )
    assert s1.cpu_affinity is None
    assert s1.period_sec == 0.02
    assert s1.is_running is False
    assert s1.fatal_error is None
    assert s1.maintenance_window_available(0.005) is True
    assert s1.maintenance_wait_sec(0.005) == 0.0

    snap = s1.timing_snapshot()
    assert snap["cycles"] == 0
    assert snap["cycle_ms"]["p50"] == 0.0
    assert s1.status_snapshot()["total_cycles"] == 0

    s2 = ControlScheduler(
        lambda: ControlCycleResult(state="ok"),
        period_sec=0.02,
        compute_budget_sec=0.002,
        cpu_affinity=0,
        logger=logger,
    )
    assert s2.cpu_affinity == frozenset((0,))
    s3 = ControlScheduler(
        lambda: ControlCycleResult(state="ok"),
        period_sec=0.02,
        compute_budget_sec=0.002,
        cpu_affinity=[0, 1],
        logger=logger,
    )
    assert s3.cpu_affinity == frozenset((0, 1))
    s3.stop()  # stop when never started is a no-op


def test_control_scheduler_period_switching_deadlines_and_maintenance_window(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Drive ControlScheduler with a deterministic fake monotonic_ns clock."""
    logger = RecordingLogger()
    now_ns = [1_000_000_000]  # 1.0s

    def fake_monotonic_ns() -> int:
        return now_ns[0]

    monkeypatch.setattr(scheduler_mod.time, "monotonic_ns", fake_monotonic_ns)
    monkeypatch.setattr(
        scheduler_mod,
        "configure_current_thread",
        lambda *_a, **_kw: (_ for _ in ()).throw(OSError("no rt perms")),
    )

    done = Event()
    misses: list[dict[str, object]] = []
    step = [0]

    def on_miss(event: dict[str, object]) -> None:
        misses.append(event)
        if len(misses) == 2:
            raise RuntimeError("callback error should be logged and ignored")

    def cycle() -> ControlCycleResult:
        idx = step[0]
        step[0] += 1
        if idx == 0:
            # Inactive startup cycle exceeding one period (25ms > 20ms) tests _next_release_after skip.
            now_ns[0] += 25_000_000
            return ControlCycleResult(state="startup", active=False)
        if idx == 1:
            # First active cycle: normal 1ms compute, requests switch to 10ms period.
            now_ns[0] += 1_000_000
            return ControlCycleResult(state="walk", active=True, next_period_sec=0.01)
        if idx == 2:
            # Overruns 2ms budget and 10ms period + skips 1 period (takes 25ms).
            now_ns[0] += 25_000_000
            return ControlCycleResult(state="walk", active=True)
        if idx == 3:
            # Late wake + late finish triggering second miss callback (which raises).
            now_ns[0] += 15_000_000
            return ControlCycleResult(state="walk", active=True)
        # Final cycle: stop scheduler after setting up a future wake target.
        now_ns[0] += 1_000_000
        sched.request_stop()
        done.set()
        return ControlCycleResult(state="walk", active=True)

    # Patch Event.wait inside scheduler thread only for positive sleeps by advancing clock.
    orig_wait = Event.wait

    def fast_wait(self: Event, timeout: float | None = None) -> bool:
        if (
            timeout is not None
            and timeout > 0.0
            and current_thread().name == "bxi-control"
        ):
            now_ns[0] += int(round(timeout * 1_000_000_000.0)) + 100_000
            return self.is_set()
        return orig_wait(self, timeout)

    monkeypatch.setattr(Event, "wait", fast_wait)

    sched = ControlScheduler(
        cycle,
        period_sec=0.02,
        compute_budget_sec=0.002,
        deadline_tolerance_sec=0.001,
        realtime_priority=10,
        logger=logger,
        deadline_miss_callback=on_miss,
    )
    sched.start()
    try:
        assert done.wait(timeout=3.0)
    finally:
        sched.stop(timeout_sec=3.0)

    assert sched.is_running is False
    assert sched.period_sec == pytest.approx(0.01)
    assert sched.period_ns == 10_000_000
    assert len(misses) >= 2
    assert any(level == "warning" and "cannot configure" in msg for level, msg in logger.records)
    assert any(level == "error" and "deadline miss callback failed" in msg for level, msg in logger.records)

    snap = sched.timing_snapshot(reset_window=False)
    assert snap["total_cycles"] == 4
    assert snap["total_budget_overruns"] >= 2
    assert snap["total_deadline_misses"] >= 2
    assert snap["total_skipped_periods"] >= 1
    assert snap["last_miss"] is not None
    assert snap["state"] == "walk"

    snap_reset = sched.timing_snapshot(reset_window=True)
    assert snap_reset["cycles"] == 4
    assert sched.timing_snapshot()["cycles"] == 0
    assert sched.status_snapshot()["total_cycles"] == 4


def test_control_scheduler_maintenance_window_queries(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    logger = RecordingLogger()
    now_ns = [1_000_000_000]
    monkeypatch.setattr(scheduler_mod.time, "monotonic_ns", lambda: now_ns[0])
    monkeypatch.setattr(scheduler_mod, "configure_current_thread", lambda *_a, **_kw: None)

    entered_wait = Event()
    allow_exit = Event()
    orig_wait = Event.wait

    def blocking_wait(self: Event, timeout: float | None = None) -> bool:
        if (
            self is not allow_exit
            and current_thread().name == "bxi-control"
            and timeout is not None
            and timeout > 0.0
        ):
            entered_wait.set()
            return orig_wait(allow_exit, 3.0)
        return orig_wait(self, timeout)

    monkeypatch.setattr(Event, "wait", blocking_wait)

    def cycle() -> ControlCycleResult:
        # Take 1ms so next release is at 1.02s (19ms ahead of now=1.001s).
        now_ns[0] += 1_000_000
        return ControlCycleResult(state="idle", active=True)

    sched = ControlScheduler(
        cycle,
        period_sec=0.02,
        compute_budget_sec=0.002,
        logger=logger,
    )
    sched.start()
    try:
        assert entered_wait.wait(timeout=3.0)
        sched.start()  # idempotent while running
        # 19ms until next wake -> 5ms guard has plenty of window.
        assert sched.maintenance_window_available(0.005) is True
        assert sched.maintenance_wait_sec(0.005) == 0.0

        # Advance to 2ms before next wake -> guard not available, wait includes budget.
        now_ns[0] = 1_018_000_000
        assert sched.maintenance_window_available(0.005) is False
        assert sched.maintenance_wait_sec(0.005) == pytest.approx(0.004)
    finally:
        sched.request_stop()
        allow_exit.set()
        sched.stop(timeout_sec=3.0)


@pytest.mark.parametrize(
    "bad_return,expected_fragment",
    [
        ("not_a_result", "must return ControlCycleResult"),
        (ControlCycleResult(state="x", next_period_sec=True), "must be a number"),  # type: ignore[arg-type]
        (ControlCycleResult(state="x", next_period_sec=float("nan")), "finite and positive"),
        (ControlCycleResult(state="x", next_period_sec=1e-12), "below scheduler resolution"),
        (ControlCycleResult(state="x", next_period_sec=0.002), "greater than the configured compute budget"),
    ],
)
def test_control_scheduler_fatal_on_bad_cycle_return_and_callback_error(
    monkeypatch: pytest.MonkeyPatch,
    bad_return: object,
    expected_fragment: str,
) -> None:
    logger = RecordingLogger()
    monkeypatch.setattr(scheduler_mod, "configure_current_thread", lambda *_a, **_kw: None)
    fatal_seen = Event()
    fatal_messages: list[str] = []

    def fatal_cb(msg: str) -> None:
        fatal_messages.append(msg)
        fatal_seen.set()
        raise RuntimeError("fatal callback itself failed")

    sched = ControlScheduler(
        lambda: bad_return,  # type: ignore[return-value]
        period_sec=0.02,
        compute_budget_sec=0.002,
        logger=logger,
        fatal_callback=fatal_cb,
    )
    sched.start()
    try:
        assert fatal_seen.wait(timeout=3.0)
    finally:
        sched.stop(timeout_sec=3.0)

    assert sched.fatal_error is not None
    assert expected_fragment in sched.fatal_error
    assert len(fatal_messages) == 1
    assert any("fatal callback also failed" in msg for _, msg in logger.records)


def test_control_scheduler_stop_timeout_when_cycle_blocks(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    logger = RecordingLogger()
    monkeypatch.setattr(scheduler_mod, "configure_current_thread", lambda *_a, **_kw: None)
    in_cycle = Event()
    release_cycle = Event()

    def stuck_cycle() -> ControlCycleResult:
        in_cycle.set()
        release_cycle.wait(timeout=5.0)
        return ControlCycleResult(state="stuck", active=True)

    sched = ControlScheduler(
        stuck_cycle,
        period_sec=0.02,
        compute_budget_sec=0.002,
        logger=logger,
    )
    sched.start()
    assert in_cycle.wait(timeout=3.0)
    with pytest.raises(RuntimeError, match="did not stop within timeout"):
        sched.stop(timeout_sec=0.02)
    release_cycle.set()
    sched.stop(timeout_sec=3.0)
