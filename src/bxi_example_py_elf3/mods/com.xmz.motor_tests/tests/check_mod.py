#!/usr/bin/env python3
"""Offline only: synthetic named feedback, no ROS nodes or actuator publication."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

PACKAGE = Path(sys.argv.pop(1)).resolve()
sys.path.insert(0, str(PACKAGE))
from bxi_example_py_elf3.framework.joints import JointLayout, JointStateView
from bxi_example_py_elf3.framework.runtime.mod_loader import load_mod_runtime
from bxi_example_py_elf3.framework.runtime.state_builder import build_robot_states

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("arm05_motor_test_state", ROOT / "state.py")
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


class MotorTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        clock = patch.object(mod.time, "monotonic", lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.make("vibration")

    def make(self, kind, **kwargs):
        self.state = mod.MotorTestState("com.xmz.motor_tests/" + kind, 10, kind=kind, **kwargs)
        self.state._bind_logger(Mock())
        names = tuple(reversed(self.state.layout.names)) + ("head_y_joint", "head_z_joint")
        layout = JointLayout(names)
        joints = JointStateView(layout, np.r_[self.state.center[::-1], [0., 0.]], np.zeros(31), timestamp_ns=0)
        self.ctx = SimpleNamespace(robot_layout=layout, robot_joints=joints,
            current_quat_wxyz=np.array([1., 0., 0., 0.]), current_omega=np.zeros(3),
            ros_node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=0))),
            request_state=Mock(return_value=True), set_motor_target=Mock())
        self.state.on_command(None)
        self.state.on_prepare(self.ctx, None)

    def tick(self, dt=.005, *, follow=True, remote=True):
        if follow:
            self.ctx.robot_joints.position[:29] = self.state.target[::-1]
            self.ctx.robot_joints.velocity[:] = 0
        self.now += dt
        if remote:
            self.state.on_command(None)
        self.state.on_update(self.ctx, dt)
        self.assertFalse(self.state.faulted, self.state.logger.error.call_args)

    def until(self, phase, limit=100000, dt=.005):
        for _ in range(limit):
            if self.state.phase == phase:
                return
            self.tick(dt)
        self.fail(f"Did not reach {phase}: {self.state.phase}")

    def test_named_mapping_and_current_pd(self):
        np.testing.assert_allclose(self.state.start, self.state.center)
        self.assertEqual(self.state.signs[self.state.layout.index("waist_x_joint")], 0)
        for suffix in ("hip_x", "hip_z", "wrist_x", "ankle_x"):
            self.assertEqual(self.state.signs[self.state.layout.index("l_" + suffix + "_joint")], 1)
            self.assertEqual(self.state.signs[self.state.layout.index("r_" + suffix + "_joint")], -1)
        self.assertEqual(self.state.center.shape, (29,))

    def test_full_range_entry_with_slow_logging(self):
        self.make("full_range")
        def slow_log(message):
            self.now += .023  # Observed per-joint ROS log latency on ARM-03.
        self.state.logger.info.side_effect = slow_log
        self.state.logger.warning.side_effect = slow_log
        self.state.on_enter(self.ctx)
        self.tick()
        self.assertEqual(self.state.phase, "prepare")
        self.now += .051
        self.assert_fault_zero()

    def test_complete_sweep_and_return(self):
        self.until("sweep")
        samples = 0
        while self.state.phase == "sweep":
            self.tick()
            delta = self.state.target - self.state.test_center
            self.assertLessEqual(float(np.max(abs(delta))), self.state.amplitude + 1e-7)
            self.assertAlmostEqual(delta[self.state.layout.index("waist_x_joint")], 0.)
            samples += 1
        self.assertGreaterEqual(samples, 60000)
        self.until("done")
        self.ctx.request_state.assert_called_with(mod.PD, trigger="xmz_motor_test_complete", transition="instant")

    def test_rom_covers_29_urdf_joints_and_finishes(self):
        self.make("full_range")
        names = {name for group, *_ in self.state.segments for name in group}
        self.assertEqual(names, set(self.state.layout.names))
        self.assertEqual(len(self.state.segments), 48)
        for i, name in enumerate(self.state.layout.names):
            targets = [s[2][i] for s in self.state.segments if name in s[0]]
            self.assertAlmostEqual(min(targets), self.state.rom_lower[i])
            self.assertAlmostEqual(max(targets), self.state.rom_upper[i])
        for group, a, b, duration in self.state.segments:
            self.assertLessEqual(1.875 * float(np.max(abs(b-a))) / duration, self.state.speed + 1e-7)
            self.assertEqual({self.state.layout.names[i] for i in np.flatnonzero(a != b)}, set(group))
            if group[0].startswith("l_"):
                self.assertEqual(group[1], "r_" + group[0][2:])
                i, j = map(self.state.layout.index, group)
                self.assertEqual(np.sign(b[i]-a[i]), self.state.signs[j] * np.sign(b[j]-a[j]))
            else:
                self.assertEqual(len(group), 1)
        self.until("done", dt=.02)
        self.assertEqual(self.state.segment_index, len(self.state.segments))
        self.assertLess(self.now - 100., 372.)

    def test_rom_foot_clearance_and_feedback_guard(self):
        self.make("full_range")
        state = self.state
        for group, start, end, _ in state.segments:
            for u in np.linspace(0, 1, 101):
                q = start + u * (end - start)
                self.assertGreater(state.foot_gap(q), .065, group)
        # At zero hip roll, simultaneous toe-in crosses the midline on both models.
        risky = state.test_center.copy()
        for side, sign in (("l", 1), ("r", -1)):
            i = state.layout.index(side + "_hip_x_joint")
            self.assertAlmostEqual(state.test_center[i], sign * np.deg2rad(10))
            risky[i] = 0.
            risky[state.layout.index(side + "_hip_z_joint")] = -sign * np.pi/2
        self.assertLess(state.foot_gap(risky), 0.)
        self.until("move", dt=.02)
        self.ctx.robot_joints.position[:29] = risky[::-1]
        self.assert_fault_zero()
        self.assertIn("foot clearance", state.logger.error.call_args.args[0])

    def test_sweep_speed_cap_and_phase_continuous_stop(self):
        for hz, peak in ((10., .20), (20., .15)):
            self.make("vibration", start_hz=hz, end_hz=hz)
            self.until("sweep", dt=.02)
            for _ in range(203):
                self.tick()
            state = self.state
            self.assertTrue(state.on_action(self.ctx, "stop"))
            stopped = self.now
            for step in range(300):
                before = state.target.copy()
                self.tick()
                if step == 50:
                    state.on_action(self.ctx, "stop")
                wave = peak * np.sin(2*np.pi*hz*(self.now-state.phase_at))
                expected = wave * mod.smooth(1 - (self.now-stopped)/1.5)
                np.testing.assert_allclose(state.target, state.test_center + state.signs*expected, atol=1e-10)
                self.assertLess(np.max(abs(state.target-before))/.005, 20)
            self.until("done")

    def test_running_compensates_hip_tilt_and_loops(self):
        self.make("running", duration_sec=5.)
        state = self.state
        np.testing.assert_array_equal(state.stride[0], state.stride[-1])
        def axis_rotation(axis, angle):
            c, s = np.cos(angle), np.sin(angle)
            return np.roll(np.roll(np.array([[1,0,0],[0,c,-s],[0,s,c]]), axis, 0), axis, 1)
        for frame in state.stride:
            for side, sign in (("l", -1), ("r", 1)):
                a = sign * .25586527
                y, x, z = (frame[state.layout.index(f"{side}_hip_{axis}_joint")] for axis in "yxz")
                rotation = axis_rotation(0,a) @ axis_rotation(1,y) @ axis_rotation(0,x-a) @ axis_rotation(2,z)
                np.testing.assert_allclose(rotation[:,1], [0,1,0], atol=1e-9)
        def column(name):
            return state.stride[:-1, state.layout.index(name + "_joint")]
        np.testing.assert_allclose(column("l_knee_y"), np.roll(column("r_knee_y"), 100))
        self.assertLess(np.corrcoef(column("l_hip_y"),column("l_shoulder_y"))[0,1], -.9)
        self.until("run")
        self.until("done")
        np.testing.assert_array_equal(state.target, state.center)

    def test_stop_from_preparation_sweep_and_rom(self):
        for kind in ("vibration", "full_range", "running"):
            for early in (True, False):
                with self.subTest(kind=kind, early=early):
                    self.make(kind)
                    if not early:
                        self.until({"vibration":"sweep", "full_range":"move", "running":"run"}[kind])
                        for _ in range(20): self.tick()
                    target = self.state.target.copy()
                    self.assertTrue(self.state.on_action(self.ctx, "stop"))
                    np.testing.assert_array_equal(self.state.target, target)
                    if not early and kind != "full_range":
                        self.assertEqual(self.state.stop_at, self.now)
                        self.tick()
                        self.assertLess(np.max(abs(self.state.target - self.state.test_center)), .02)
                    self.until("done", dt=.02)

    def test_remote_timeout_returns_to_pd(self):
        for _ in range(110): self.tick(remote=False)
        self.assertEqual(self.state.phase, "return")
        self.until("done")

    def test_rom_stop_at_extreme_returns_via_spread_center(self):
        self.make("full_range")
        i = self.state.layout.index("l_hip_z_joint")
        self.state.target[:] = self.state.test_center
        self.state.target[i] = self.state.safe_upper[i]
        self.state.target[self.state.layout.index("r_hip_z_joint")] = -self.state.safe_upper[i]
        self.state.phase = "hold"
        self.state.on_action(self.ctx, "stop")
        np.testing.assert_array_equal(self.state.return_goal, self.state.test_center)
        self.until("done", dt=.02)
        np.testing.assert_array_equal(self.state.target, self.state.center)

    def assert_fault_zero(self):
        self.state.on_update(self.ctx, .005)
        self.assertTrue(self.state.faulted)
        frame = self.ctx.set_motor_target.call_args.args[0]
        self.assertEqual(frame.layout.dof_num, 31)
        for a in (frame.qpos, frame.kp, frame.kd, frame.vel, frame.torque):
            np.testing.assert_array_equal(a, 0)
        self.ctx.request_state.assert_called_with(mod.ZERO, trigger="xmz_motor_test_fault", transition="instant", force=True)

    def test_faults_zero_all_robot_fields(self):
        for issue in ("gap", "stale", "nan", "tilt", "limits", "layout"):
            with self.subTest(issue=issue):
                self.make("vibration")
                if issue == "gap": self.now += .051
                if issue == "stale": self.ctx.robot_joints.timestamp_ns = -101_000_000
                if issue == "nan": self.ctx.robot_joints.velocity[0] = np.nan
                if issue == "tilt": self.ctx.current_quat_wxyz[:] = [0., 1., 0., 0.]
                if issue == "limits": self.ctx.robot_joints.position[0] = 20.
                if issue == "layout":
                    self.ctx.robot_joints = JointStateView(JointLayout(tuple(reversed(self.ctx.robot_layout.names))),
                                                          np.zeros(31), np.zeros(31), timestamp_ns=0)
                self.assert_fault_zero()

    def test_bad_parameters_and_missing_joints_rejected(self):
        for kwargs in ({"amplitude_rad": .23}, {"end_hz": 30.}, {"duration_sec": float("nan")},
                       {"mechanical_margin_deg": -1.}, {"range_speed_deg_s": 0.}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                mod.MotorTestState("test", 1, kind="vibration", **kwargs)
        self.ctx.robot_joints = JointStateView(JointLayout(self.ctx.robot_layout.names[1:]),
                                              np.zeros(30), np.zeros(30), timestamp_ns=0)
        with self.assertRaises((KeyError, ValueError)):
            self.state.on_prepare(self.ctx, None)

    def test_failed_preparation_or_return_zeros(self):
        for phase in ("prepare", "return"):
            self.make("full_range")
            if phase == "return": self.state.on_action(self.ctx, "stop")
            self.state.phase_at = self.now - 20
            self.ctx.robot_joints.position[0] += .2
            self.assert_fault_zero()

    def test_lost_commands_do_not_continue_cyclic_motion(self):
        for kind, phase in (("running", "run"), ("vibration", "sweep")):
            self.make(kind)
            self.until(phase)
            for _ in range(250):
                self.tick()
            self.state.on_action(self.ctx, "stop")
            for _ in range(110):
                self.tick(remote=False)
            self.assertEqual(self.state.phase, "return")
            self.until("done")

    def test_actual_state_machine_buttons_and_emergency_zero(self):
        from bxi_example_py_elf3.framework.mod_api import MotorFrame
        from bxi_example_py_elf3.framework.joints import JointCommandResolver, JointCommandDefaults, JointDefault
        from bxi_example_py_elf3.framework.runtime.state_machine import RobotStateMachine, RemoteEventAdapter
        cfg = yaml.safe_load((PACKAGE / "config/elf3_state_machine.yaml").read_text())
        runtime = load_mod_runtime(cfg, built_in_root=PACKAGE / "mods", extra_roots=[])
        self.addCleanup(runtime.close)
        states = build_robot_states(runtime.config, runtime.state_factories)
        for state in states.values(): state._bind_logger(Mock())
        tests = [states["com.xmz.motor_tests/" + kind] for kind in ("vibration", "full_range", "running")]
        resolver = JointCommandResolver(self.ctx.robot_layout, JointCommandDefaults({
            n: JointDefault(position=0., kp=0., kd=0.) for n in ("head_y_joint", "head_z_joint")}))
        self.ctx.last_motor_frame = MotorFrame.empty(self.ctx.robot_layout)
        def resolve(frame, output):
            resolver.resolve_into(frame, output)
            return output
        self.ctx.resolve_motor_frame = resolve
        self.ctx.set_motor_target = lambda frame: resolve(frame, self.ctx.last_motor_frame)
        config = dict(runtime.config, graph={}, initial_state=mod.PD)
        machine = RobotStateMachine(self.ctx, config, states, logger=Mock())
        self.ctx.request_state = machine.request_transition
        adapter = RemoteEventAdapter(config['remote_events'])
        def tick(slot=None):
            self.now += .005
            for state in tests: state.on_command(None)
            adapter.extract_events(SimpleNamespace())
            events = adapter.extract_events(SimpleNamespace(**({slot: 1} if slot else {})))
            machine.update(.005, events)
            machine.update_current_state(.005)
            np.copyto(self.ctx.robot_joints.position, self.ctx.last_motor_frame.qpos)
        for slot, other, kind in (("btn_8", "btn_7", "vibration"), ("btn_7", "btn_8", "full_range"),
                                  ("btn_5", "btn_8", "running")):
            for stop in (slot, "btn_3"):
                self.ctx.robot_joints.position[:29] = self.state.center[::-1]
                tick(slot)
                active = states["com.xmz.motor_tests/" + kind]
                self.assertEqual(machine.current_state_name, active.name)
                self.assertEqual(machine.requested_inference_hz(50), 200)
                tick(other)
                self.assertEqual(machine.current_state_name, active.name)
                tick(stop)
                self.assertEqual(active.phase, "return")
                for _ in range(2000):
                    tick()
                    if machine.current_state_name == mod.PD: break
                self.assertEqual(machine.current_state_name, mod.PD)
            self.ctx.robot_joints.position[:29] = self.state.center[::-1]
            tick(slot)
            tick("btn_2")
            self.assertEqual(machine.current_state_name, mod.ZERO)
            for array in (self.ctx.last_motor_frame.kp, self.ctx.last_motor_frame.kd,
                          self.ctx.last_motor_frame.vel, self.ctx.last_motor_frame.torque):
                np.testing.assert_array_equal(array, 0)
            self.assertTrue(machine.request_transition(mod.PD, transition="instant"))

    def test_scheduler_allows_motor_test_periods(self):
        from bxi_example_py_elf3.framework.platform.runtime import ControlRuntimeConfig
        cfg = yaml.safe_load((PACKAGE / "config/elf3_state_machine.yaml").read_text())
        control = ControlRuntimeConfig.from_mapping(cfg["control_runtime"])
        manifest = yaml.safe_load((ROOT / "mod.yaml").read_text())
        for name, state in manifest["states"].items():
            with self.subTest(state=name):
                period = 1.0 / state["inference_hz"]
                self.assertLess(control.compute_budget_sec, period)
                self.assertLess(control.maintenance_guard_sec, period)

    def test_manifest_and_runtime_loader(self):
        cfg = yaml.safe_load((PACKAGE / "config/elf3_state_machine.yaml").read_text())
        runtime = load_mod_runtime(cfg, built_in_root=PACKAGE / "mods", extra_roots=[])
        self.addCleanup(runtime.close)
        states = build_robot_states(runtime.config, runtime.state_factories)
        for name in ("vibration", "full_range", "running"):
            self.assertEqual(states["com.xmz.motor_tests/" + name].inference_hz, 200)
        manifest = yaml.safe_load((ROOT / "mod.yaml").read_text())
        self.assertEqual(manifest["events"], {"vibration": {"slot": "btn_8", "value": 1},
                                               "full_range": {"slot": "btn_7", "value": 1},
                                               "running": {"slot": "btn_5", "value": 1}})
        self.assertEqual(len([r for r in manifest["routes"] if r["from"] == mod.PD]), 3)


if __name__ == "__main__":
    unittest.main()
