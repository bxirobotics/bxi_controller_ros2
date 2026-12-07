"""Core runtime isolation, history, resource and recovery regressions."""

from collections import deque
import importlib
import importlib.util
import json
import math
from pathlib import Path
from threading import Event, Lock, Thread
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest

from bxi_example_py_elf3.elf3.model import ELF3_BODY_JOINTS, ELF3_RESET_JOINTS
from bxi_example_py_elf3.elf3.ros_messages import simulation_reset_request
from bxi_example_py_elf3.framework.inference.history import HistoryBuffer
from bxi_example_py_elf3.framework.mod_api.resource import ResourceKey
from bxi_example_py_elf3.framework.platform.cpu_usage import SystemCpuUsage
from bxi_example_py_elf3.framework.platform.runtime import RobotControlRuntime
from bxi_example_py_elf3.framework.platform.status import CachedGraphStatusEncoder
from bxi_example_py_elf3.framework.runtime.resource_manager import ResourceManager
from bxi_example_py_elf3.framework.runtime.state_machine import RemoteEventAdapter


@pytest.fixture
def demo_class():
    with patch("bxi_example_py_elf3.framework.platform.cpu_affinity.bootstrap_process_scheduling"):
        return importlib.import_module("bxi_example_py_elf3.bxi_example_demo").BxiExample


def _motion(button):
    return SimpleNamespace(btn_1=button, vel_des=SimpleNamespace(x=0.2, y=-0.1), yawdot_des=0.3)


def test_remote_callback_finishes_while_control_lock_is_held(demo_class):
    adapter = RemoteEventAdapter({"activate": {"slot": "btn_1", "value": 1}})
    runtime = object.__new__(RobotControlRuntime)
    runtime._framework_lock, runtime._remote_event_lock = Lock(), Lock()
    runtime.framework = SimpleNamespace(
        extract_remote_events=lambda v, sync_only=False: adapter.extract_events(v, sync_only=sync_only)
    )
    platform = SimpleNamespace(
        runtime=runtime, step=2, lock_in=Lock(),
        raw_cmd_vel=np.zeros(3), pending_remote_events=deque(),
    )
    done, errors = Event(), []

    def callback():
        try:
            demo_class.joy_callback(platform, _motion(1))
        except BaseException as exc:
            errors.append(exc)
        finally:
            done.set()

    worker = Thread(target=callback, daemon=True)
    try:
        with runtime._framework_lock:
            worker.start()
            assert done.wait(1.0), "remote callback waited for control/inference"
    finally:
        worker.join(timeout=1.0)
    assert not errors
    assert list(platform.pending_remote_events) == ["activate"]
    np.testing.assert_allclose(platform.raw_cmd_vel, [0.2, -0.1, 0.3])


def test_remote_edge_order_and_startup_sync_are_preserved():
    adapter = RemoteEventAdapter(
        {"activate": {"slot": "btn_1", "value": 1}, "brake": {"slot": "btn_1", "value": 2}}
    )
    assert adapter.extract_events(_motion(1), sync_only=True) == []
    assert adapter.extract_events(_motion(1)) == []
    events = [e for v in (0, 1, 1, 0, 1, 2, 2, 0) for e in adapter.extract_events(_motion(v))]
    assert events == ["activate", "activate", "brake"]


def test_cached_graph_encoder_reuses_and_replaces_graph():
    encoder = CachedGraphStatusEncoder()
    with pytest.raises(ValueError, match="include a graph"):
        encoder.encode({"loop_count": 0})
    graph = {"states": [{"name": '走路"\\\n', "id": 1}], "transitions": []}
    first = {"graph": graph, "current": {"name": "idle"}, "loop_count": 1}
    assert encoder.needs_graph and json.loads(encoder.encode(first)) == first
    assert first["graph"] is graph and not encoder.needs_graph
    second = json.loads(encoder.encode({"current": {"name": "normal"}, "loop_count": 2}))
    assert second == {"graph": graph, "current": {"name": "normal"}, "loop_count": 2}
    new_graph = {"states": [{"name": "new"}]}
    encoder.encode({"graph": new_graph})
    assert json.loads(encoder.encode({}))["graph"] == new_graph


@pytest.mark.parametrize("size", [29, 31])
def test_simulation_reset_request_matches_robot_layout(size):
    layout = ELF3_BODY_JOINTS if size == 29 else ELF3_RESET_JOINTS
    req = simulation_reset_request(layout)
    assert req.header.frame_id == "elf3"
    assert req.base_pose.position.z == req.base_pose.orientation.w == 1.0
    assert tuple(req.joint_state.name) == layout.names and len(req.joint_state.name) == size
    if size == 31:
        assert layout.names == ELF3_BODY_JOINTS.names + ("head_z_joint", "head_y_joint")
    for values in (req.joint_state.position, req.joint_state.velocity, req.joint_state.effort):
        assert list(values) == [0.0] * size


class _WritableArrayView:
    def __init__(self, array):
        self.array = array

    def __array__(self, dtype=None):
        return np.asarray(self.array, dtype=dtype)


@pytest.mark.parametrize("wrap", [lambda a: a.T, _WritableArrayView], ids=["transposed", "array_protocol"])
def test_history_zero_copy_preview_rollback_and_copy_rejection(wrap):
    history = HistoryBuffer(3, 2)
    samples = np.arange(12, dtype=np.float32).reshape(6, 2)
    storage = np.empty((2, 3), dtype=np.float32)
    output = wrap(storage)
    view = np.asarray(output)
    assert np.shares_memory(view, storage)
    for index, item in enumerate(samples):
        before = history.storage.copy()
        history.preview_append_into(item, output)
        expected = np.zeros((3, 2), dtype=np.float32)
        recent = samples[max(0, index - 2) : index + 1]
        expected[-len(recent) :] = recent
        np.testing.assert_array_equal(view.ravel(), expected.ravel())
        np.testing.assert_array_equal(history.storage, before)
        history.append(item)
        storage.fill(-1)
        history.write_into(output)
        np.testing.assert_array_equal(view.ravel(), expected.ravel())
    with pytest.raises(TypeError):
        HistoryBuffer(2, 1).write_into([np.float32(0), np.float32(0)])


def test_resource_shutdown_drains_accepted_loads(tmp_path):
    manager = ResourceManager()
    started, release, closed = Event(), Event(), []
    first, second = ResourceKey("test/first"), ResourceKey("test/second")

    def slow_factory(_):
        started.set()
        assert release.wait(2)
        return SimpleNamespace(close=lambda: closed.append(first))

    manager.register(first, owner="test", root=tmp_path, factory=slow_factory, policy="startup")
    manager.register(
        second, owner="test", root=tmp_path, policy="on_demand",
        factory=lambda _: SimpleNamespace(close=lambda: closed.append(second)),
    )
    startup = Thread(target=manager.load_startup)
    startup.start()
    worker = None
    try:
        assert started.wait(2)
        with pytest.raises(RuntimeError, match="after startup"):
            manager.register(
                ResourceKey("test/late"), owner="test", root=tmp_path,
                factory=slow_factory, policy="startup",
            )
        manager.request(second)
        worker = Thread(target=manager.close)
        worker.start()
    finally:
        release.set()
        startup.join(2)
        manager.close()
    if worker is not None:
        worker.join(2)
    assert not startup.is_alive() and (worker is None or not worker.is_alive())
    assert closed == [second, first]
    with pytest.raises(RuntimeError, match="closed"):
        manager.request(first)


def test_machine_cpu_deltas_weighted_mean_and_invalid_rebaseline(tmp_path):
    path = tmp_path / "stat"
    sampler = SystemCpuUsage(path)

    def sample(user, idle, iowait=0, guest=0):
        path.write_text(f"cpu  {user} 0 0 {idle} {iowait} 0 0 0 {guest} 0\n", encoding="ascii")
        sampler.sample()

    sample(1000, 1000, iowait=100, guest=500)
    assert sampler.snapshot().average is None
    sample(1020, 1070, iowait=110, guest=520)  # 20/100 = 20%
    sample(1140, 1140, iowait=120, guest=640)  # 120/200 = 60%, weighted = 140/300
    stats = sampler.snapshot(reset_window=True)
    assert (stats.samples, stats.unavailable_samples) == (2, 0)
    assert stats.minimum == pytest.approx(20.0) and stats.maximum == pytest.approx(60.0)
    assert stats.average == pytest.approx(100.0 * 140 / 300)
    path.unlink()
    sampler.sample()
    for u, i in ((10, 10), (10, 10), (5, 5)):
        sample(u, i)
    bad = sampler.snapshot()
    assert bad.samples == 0 and bad.unavailable_samples == 3 and bad.average is None
    sample(15, 15)
    assert sampler.snapshot().average == pytest.approx(50.0)


def test_recover_state_availability_and_unselected_guard():
    recover_path = Path(__file__).resolve().parents[1] / "mods/com.bxi.basic_actions/recover_state.py"
    spec = importlib.util.spec_from_file_location("_test_recover_state", recover_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    state = module.RecoverState("com.bxi.basic_actions/recover", 10, Mock(), Mock())
    upright = SimpleNamespace(current_quat_xyzw=np.array([0.0, 0.0, 0.0, 1.0]))
    assert state.is_available(upright) is False
    half = math.sqrt(0.5)
    assert state.is_available(SimpleNamespace(current_quat_xyzw=np.array([0.0, half, 0.0, half]))) is True
    assert state.is_available(SimpleNamespace(current_quat_xyzw=np.array([0.0, -half, 0.0, half]))) is True
    assert state.sample_running_frame(upright, 0.02, advance=True) is None
    state.on_update(upright, 0.02)
