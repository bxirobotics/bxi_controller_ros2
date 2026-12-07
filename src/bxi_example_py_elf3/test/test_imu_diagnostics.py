"""IMU diagnostics, runtime safety latch, and snapshot consistency tests."""

import importlib
import json
from threading import Event, Lock
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest

from bxi_example_py_elf3.framework.platform.joint_io import NamedJointStateSource
from bxi_example_py_elf3.imu_diagnostics import ImuReceiveDiagnostics
from bxi_example_py_elf3.imu_freshness import ImuStampObserver


def _imu_msg(q=(0.0, 0.0, 0.0, 1.0), g=(0.0, 0.0, 0.0), a=(0.0, 0.0, 9.8)):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
        orientation=SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3]),
        angular_velocity=SimpleNamespace(x=g[0], y=g[1], z=g[2]),
        linear_acceleration=SimpleNamespace(x=a[0], y=a[1], z=a[2]),
    )


@pytest.fixture
def demo_class():
    with patch("bxi_example_py_elf3.framework.platform.cpu_affinity.bootstrap_process_scheduling"):
        return importlib.import_module("bxi_example_py_elf3.bxi_example_demo").BxiExample


def _platform():
    joints = NamedJointStateSource()
    joints.update(["knee"], [0.0], [0.0])
    return SimpleNamespace(
        _shutting_down=Event(), context=SimpleNamespace(ok=lambda: True), imu_required=True,
        lock_in=Lock(), _imu_last_received_at=1.0, _imu_received=True, _imu_protection_latched=False,
        imu_runtime_timeout_sec=1.0, _imu_diagnostics=ImuReceiveDiagnostics(),
        _imu_stamp_observer=ImuStampObserver(), _imu_stamp_warning_count=0,
        _next_imu_stamp_warning=float("inf"), _imu_invalid_frame_count=0,
        _next_imu_invalid_warning=float("inf"), _joint_source=joints, _joint_snapshot=None,
        _quat_xyzw_snapshot=np.empty(4), _quat_wxyz_snapshot=np.empty(4),
        _omega_snapshot=np.empty(3), _linear_acceleration_snapshot=np.empty(3),
        raw_cmd_vel=np.zeros(3), _cmd_snapshot=np.zeros(3), pending_remote_events=[],
        runtime=Mock(current_state_name="com.bxi.basic_actions/normal"), get_logger=Mock(return_value=Mock()),
    )


def test_diagnostics_fault_classification_bounds_and_leak_protection():
    now = [1_000_000_000]
    clock = lambda: now[0]
    advance = lambda ms: now.__setitem__(0, now[0] + int(ms * 1e6))
    diag = ImuReceiveDiagnostics(clock=clock, wall_clock=clock)
    diag.begin("imu", _imu_msg()); diag.accepted(0); diag.end("imu"); advance(121)
    assert diag.snapshot()["hint"] == "no_imu_entry_delivery_or_executor_unknown"
    diag.begin("imu", _imu_msg()); diag.phase("imu", "wait_input_lock"); advance(80)
    assert diag.snapshot()["hint"] == "imu_callback_waiting_input_lock"
    diag.accepted(80_000_000); diag.end("imu")
    assert diag.snapshot()["hint"] == "recent_valid_update"
    diag.begin("joints", object()); advance(60)
    assert diag.snapshot()["hint"] == "sensor_callback_group_busy"
    diag.end("joints"); diag.begin("imu", _imu_msg()); diag.rejected(); diag.end("imu")
    assert diag.snapshot()["hint"] == "entered_but_no_valid_update"
    with pytest.raises(ValueError):
        diag.wrap("imu", Mock(side_effect=ValueError("bad")))(_imu_msg())
    assert diag.snapshot()["active_callbacks"] == {} and diag.snapshot()["callback_errors"] == 1
    for _ in range(30):
        diag.begin("imu", _imu_msg()); diag.accepted(0); diag.end("imu"); advance(60)
    snap = diag.snapshot(reset_window=True)
    assert len(snap["recent"]) == 16 and snap["max_entry_gap_ms"] >= 60 and json.loads(json.dumps(snap)) == snap
    assert diag.snapshot()["max_entry_gap_ms"] == 0 and diag.snapshot()["last_valid_update_age_ms"] == 60


def test_runtime_outage_latches_but_expected_shutdown_does_not(demo_class):
    for stop_event, context_ok in ((True, True), (False, False)):
        node = _platform()
        if stop_event:
            node._shutting_down.set()
        node.context.ok = lambda: context_ok
        demo_class._check_imu_runtime_safety(node)
        assert not node._imu_protection_latched
        node.runtime.request_state.assert_not_called()
        node.get_logger.assert_not_called()
    node = _platform()
    with patch("bxi_example_py_elf3.bxi_example_demo.time.monotonic", return_value=2.1):
        demo_class._check_imu_runtime_safety(node)
    assert node._imu_protection_latched
    node.runtime.request_state.assert_called_once_with(
        "com.bxi.basic_actions/imu_protection", trigger="imu_timeout", force=True
    )
    text = node.get_logger().error.call_args.args[0]
    assert "no frame for 1.100s" in text and "imu_receive_diag=" in text


def test_nan_frame_rejected_and_snapshot_keeps_coherent_frame(demo_class):
    node = _platform()
    cb = node._imu_diagnostics.wrap("imu", lambda m: demo_class.imu_callback(node, m))
    cb(_imu_msg(q=(0.5, -0.5, 0.5, -0.5), g=(3.0, 0.0, 0.0)))
    accepted_at, accepted_sample = node._imu_last_received_at, node._imu_sample
    cb(_imu_msg(g=(float("nan"), 0.0, 0.0)))
    assert node._imu_last_received_at == accepted_at and node._imu_sample is accepted_sample
    diag = node._imu_diagnostics.snapshot()
    assert diag["accepted"] == 1 and diag["rejected"] == 1 and diag["active_callbacks"] == {}
    node.imu_required = False
    obs, _ = demo_class.snapshot_control_inputs(node)
    cb(_imu_msg())
    assert obs.quat_xyzw.tolist() == [0.5, -0.5, 0.5, -0.5]
    assert obs.quat_wxyz.tolist() == [-0.5, 0.5, -0.5, 0.5] and obs.omega.tolist() == [3.0, 0.0, 0.0]
    next_obs, _ = demo_class.snapshot_control_inputs(node)
    assert next_obs is obs and next_obs.quat_wxyz.tolist() == [1.0, 0.0, 0.0, 0.0]
