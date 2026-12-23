"""Named-joint suspended tests using the host's only actuator publisher."""

import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np

from bxi_example_py_elf3.framework.mod_api import MotorFrame, RobotControlState
from bxi_example_py_elf3.policies.joints import ELF3_ISAAC_PARAMETERS


PD = "com.bxi.basic_actions/pd_brake"
ZERO = "com.bxi.basic_actions/zero_torque"
URDF = Path(__file__).parent / "assets/elf4_xmz.urdf"
# ROM with both arms abducted, checked against ELF4 and V2.1.
COLLISION_RANGE_DEG = {
    "l_shoulder_x_joint": (0., 175.), "r_shoulder_x_joint": (-175., 0.),
    "l_shoulder_z_joint": (-28., 165.), "r_shoulder_z_joint": (-165., 28.),
    "l_elbow_y_joint": (-15., 95.), "r_elbow_y_joint": (-15., 82.),
    "l_hip_x_joint": (-9., 126.), "r_hip_x_joint": (-126., 9.),
    "l_hip_y_joint": (-123., 156.), "r_hip_y_joint": (-123., 156.),
}
ORDER = ("wrist_z", "wrist_y", "wrist_x", "elbow_y", "shoulder_z", "shoulder_x",
         "shoulder_y", "waist_z", "waist_x", "waist_y", "ankle_x", "ankle_y",
         "knee_y", "hip_z", "hip_x", "hip_y")
LEG = ("hip_y", "hip_x", "hip_z", "knee_y", "ankle_y", "ankle_x")


def inner_foot_edge(angles, side, tilt):
    """Project the ELF4 leg chain and foot box onto the pelvis lateral axis (m)."""
    pitch, roll, yaw, knee, ankle, bank = angles
    a = -side * tilt
    # Lateral row of Rx(a) Ry(pitch), then the offset to the hip roll axis.
    x = math.sin(a) * math.sin(pitch)
    y = math.cos(a)
    z = -math.sin(a) * math.cos(pitch)
    offset = side * (.1175 + .01941143 * y) - .07244444 * z
    c, s = math.cos(roll - a), math.sin(roll - a)
    y, z = y*c + z*s, z*c - y*s
    c, s = math.cos(yaw), math.sin(yaw)
    x, y = x*c + y*s, y*c - x*s
    for length, angle in ((.345, knee), (.420, ankle)):
        offset -= length * z
        c, s = math.cos(angle), math.sin(angle)
        x, z = x*c - z*s, z*c + x*s
    c, s = math.cos(bank), math.sin(bank)
    y, z = y*c + z*s, z*c - y*s
    # Symmetric box encloses the toe, heel and ankle meshes of both revisions.
    return side * offset - (.170 * abs(x) + .055 * abs(y) + .044 * abs(z))


def smooth(value):
    s = float(np.clip(value, 0., 1.))
    return float(np.clip(s**3 * (10. + s * (-15. + 6. * s)), 0., 1.))


class MotorTestState(RobotControlState):
    def __init__(self, name, state_id, *, kind, amplitude_rad=.20, start_hz=10.,
                 end_hz=20., duration_sec=300., range_speed_deg_s=30.,
                 mechanical_margin_deg=2.):
        super().__init__(name, state_id)
        values = (amplitude_rad, start_hz, end_hz, duration_sec,
                  range_speed_deg_s, mechanical_margin_deg)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Motor test parameters must be finite")
        if kind not in ("vibration", "full_range", "running"):
            raise ValueError("Unknown motor test")
        if not (0 < amplitude_rad <= .20 and 0 < start_hz <= end_hz <= 20
                and duration_sec >= 2 and 0 < range_speed_deg_s <= 30
                and mechanical_margin_deg >= 2):
            raise ValueError("Invalid motor test amplitude, frequency, duration, speed or margin")
        self.kind = kind
        self.amplitude, self.start_hz, self.end_hz = amplitude_rad, start_hz, end_hz
        self.duration, self.speed = duration_sec, math.radians(range_speed_deg_s)
        p = ELF3_ISAAC_PARAMETERS
        self.layout = p.layout
        self.center = np.array(p.default_position, dtype=np.float64)
        self.kp, self.kd = p.kp, p.kd
        robot = ET.parse(URDF)
        limits = {j.get("name"): j.find("limit").attrib for j in robot.findall("joint")
                  if j.find("limit") is not None}
        self.lower = np.array([float(limits[n]["lower"]) for n in self.layout.names])
        self.upper = np.array([float(limits[n]["upper"]) for n in self.layout.names])
        velocity = np.array([float(limits[n]["velocity"]) for n in self.layout.names])
        if not (np.isfinite([self.lower, self.upper, velocity]).all()
                and np.all(self.lower < self.upper) and np.all(velocity > 0)
                and np.isfinite([self.center, self.kp, self.kd]).all()
                and np.all(self.kp >= 0) and np.all(self.kd >= 0)):
            raise ValueError("Invalid URDF limits or PD parameters")
        margin = math.radians(mechanical_margin_deg)
        # Keep ordinary-axis targets inside the host's ±3 rad diagnostic threshold.
        self.safe_lower = np.maximum(self.lower, -3.) + margin
        self.safe_upper = np.minimum(self.upper, 3.) - margin
        for name, (lower, upper) in COLLISION_RANGE_DEG.items():
            i = self.layout.index(name)
            self.safe_lower[i] = max(self.safe_lower[i], math.radians(lower))
            self.safe_upper[i] = min(self.safe_upper[i], math.radians(upper))
        self.signs = np.array([0. if n == "waist_x_joint" else
                               -1. if n.startswith("r_") and n.endswith(("_x_joint", "_z_joint"))
                               else 1. for n in self.layout.names])
        self.test_center = np.zeros_like(self.center) if kind == "full_range" else self.center.copy()
        for side, sign in (("l", 1), ("r", -1)):
            if kind == "full_range":
                self.test_center[self.layout.index(side + "_shoulder_x_joint")] = sign * math.radians(35)
                self.test_center[self.layout.index(side + "_hip_x_joint")] = sign * math.radians(10)
            elif kind == "vibration":
                self.test_center[self.layout.index(side + "_shoulder_x_joint")] = sign * .30
                self.test_center[self.layout.index(side + "_hip_x_joint")] += sign * math.radians(9)
        self.check_target(self.center)
        self.check_target(self.test_center)
        self.segments = []
        if kind == "vibration":
            self.check_target(self.test_center - abs(self.signs) * self.amplitude)
            self.check_target(self.test_center + abs(self.signs) * self.amplitude)
            # A*f <= 3. Reserve speed for the fade and the frequency-dependent amplitude.
            if np.any(abs(self.signs) * (2 * math.pi * min(3., self.amplitude * end_hz) + .55) > velocity):
                raise ValueError("Vibration target speed exceeds the URDF velocity limit")
        elif kind == "running":
            self.build_stride(robot, velocity)
        else:
            self.legs = [np.array([self.layout.index(f"{side}_{joint}_joint") for joint in LEG])
                         for side in ("l", "r")]
            self.hip_tilts = (.25586527, math.radians(15))
            # Only the sweep endpoints are narrowed. PD has slight hip adduction.
            self.rom_lower, self.rom_upper = self.safe_lower.copy(), self.safe_upper.copy()
            self.rom_lower[self.layout.index("l_hip_x_joint")] = math.radians(5)
            self.rom_upper[self.layout.index("r_hip_x_joint")] = -math.radians(5)
            self.build_segments()
        self.last_remote = 0.
        self.phase = "inactive"
        self.target = self.center.copy()
        self.faulted = False

    def check_target(self, q):
        # Endpoint interpolation can round a few ulps outside the exact bound.
        if not np.isfinite(q).all() or np.any(q < self.safe_lower - 1e-12) or np.any(q > self.safe_upper + 1e-12):
            raise ValueError("Motor test target exceeds margined URDF joint limits")

    def foot_gap(self, q):
        left, right = (q[leg] for leg in self.legs)
        return min(inner_foot_edge(left, 1, tilt) + inner_foot_edge(right, -1, tilt)
                   for tilt in self.hip_tilts)

    def check_foot_gap(self, q):
        gap = self.foot_gap(q)
        if not math.isfinite(gap) or gap < .045:
            raise ValueError(f"ROM foot clearance below 45 mm ({gap*1000:.1f} mm)")

    def build_segments(self):
        previous = self.test_center.copy()
        for suffix in ORDER:
            names = (suffix + "_joint",) if suffix.startswith("waist") else (
                "l_" + suffix + "_joint", "r_" + suffix + "_joint")
            low, high = self.test_center.copy(), self.test_center.copy()
            for name in names:
                i = self.layout.index(name)
                lo, hi = self.rom_lower[i], self.rom_upper[i]
                low[i], high[i] = (hi, lo) if self.signs[i] < 0 else (lo, hi)
            for target in (low, high, self.test_center):
                self.check_target(target)
                self.check_foot_gap(target)
                duration = max(1.5, 1.875 * float(np.max(abs(target - previous))) / self.speed)
                self.segments.append((names, previous.copy(), target.copy(), duration))
                previous = target.copy()

    def build_stride(self, robot, velocity):
        # Reduced harmonics of robot_test data.txt frames 200:220, slowed to 1.5 strides/s.
        self.stride = np.tile(self.center, (201, 1))
        angle = np.linspace(0, 2 * math.pi, len(self.stride))
        for side, offset in (("l", 0.), ("r", math.pi)):
            def put(joint, values):
                self.stride[:, self.layout.index(f"{side}_{joint}_joint")] = values

            c, s = np.cos(angle + offset), np.sin(angle + offset)
            c2, s2 = np.cos(2 * angle), np.sin(2 * angle)
            pitch = -.28 + .36*c + .04*s
            # Solve Rx(a) Ry(y) Rx(x-a) Rz(z) = Ry(pitch) for the tilted hip.
            origin = robot.find(f"joint[@name='{side}_hip_y_joint']/origin")
            a = float(origin.get("rpy").split()[0])
            sa, ca = math.sin(a), math.cos(a)
            put("hip_y", np.arctan2(np.sin(pitch), ca * np.cos(pitch)))
            put("hip_x", a - np.arcsin(sa * np.cos(pitch)))
            put("hip_z", np.arctan2(-sa * np.sin(pitch), ca))
            put("knee_y", .87 - .155*c + .367*s - .109*c2 - .083*s2)
            put("ankle_y", -.17 + .06*c + .14*s + .037*c2 + .095*s2)
            put("ankle_x", 0.)
            put("shoulder_y", .08 - .27*c - .07*s)
            put("elbow_y", .55 - .14*c - .02*s)
        self.stride[-1] = self.stride[0]
        self.check_target(self.stride)
        self.stride_rate = 1.5 * (len(self.stride) - 1)
        if np.any(abs(np.diff(self.stride, axis=0)) * self.stride_rate
                  + 1.875 * abs(self.stride[:-1] - self.center) > velocity):
            raise ValueError("Suspended running exceeds the URDF velocity limit")

    def on_bind(self, ctx):
        from communication.msg import MotionCommands
        from rclpy.qos import qos_profile_sensor_data
        # ROS logging can exceed the 50 ms watchdog during state entry.
        self.logger.warning(f"{self.kind} configured for suspended testing only, 29 joints, 200 Hz")
        if self.kind == "full_range":
            limits = ", ".join(
                f"{name} {math.degrees(lo):.2f}..{math.degrees(hi):.2f}"
                for name, lo, hi in zip(self.layout.names, self.rom_lower, self.rom_upper))
            self.logger.info(f"full_range limits (deg): {limits}")
        self.subscription = ctx.ros_node.create_subscription(
            MotionCommands, "/motion_commands", self.on_command, qos_profile_sensor_data)

    def on_unbind(self, ctx):
        ctx.ros_node.destroy_subscription(self.subscription)

    def on_command(self, msg):
        self.last_remote = time.monotonic()

    def read_feedback(self, ctx):
        joints = ctx.robot_joints
        age = ctx.ros_node.get_clock().now().nanoseconds - joints.timestamp_ns
        if not -5_000_000 <= age <= 100_000_000:
            raise ValueError("Motor test joint feedback is stale or from the future")
        if joints.layout != self.input_layout:
            raise ValueError("Motor test feedback layout changed")
        q, dq = joints.position[self.indices], joints.velocity[self.indices]
        if not np.isfinite([q, dq]).all() or np.any(q < self.lower) or np.any(q > self.upper):
            raise ValueError("Motor test feedback is nonfinite or outside URDF limits")
        if self.kind == "full_range":
            self.check_foot_gap(q)
        quat, omega = np.asarray(ctx.current_quat_wxyz), np.asarray(ctx.current_omega)
        if (quat.shape != (4,) or omega.shape != (3,) or not np.isfinite(quat).all()
                or not np.isfinite(omega).all() or not .9**2 <= float(quat @ quat) <= 1.1**2):
            raise ValueError("Invalid motor test IMU feedback")
        if 1 - 2 * (quat[1]**2 + quat[2]**2) / float(quat @ quat) < math.cos(math.pi / 4):
            raise ValueError("Motor test torso tilt exceeds 45 degrees")
        return q, dq

    def on_prepare(self, ctx, from_state):
        if time.monotonic() - self.last_remote > .5:
            raise ValueError("Motor test requires fresh remote messages")
        joints = ctx.robot_joints
        self.input_layout = joints.layout
        self.indices = np.array([joints.layout.index(n) for n in self.layout.names], dtype=np.intp)
        zeros = np.zeros(ctx.robot_layout.dof_num)
        self.zero_frame = MotorFrame.create(ctx.robot_layout, zeros, zeros, zeros)
        q, _ = self.read_feedback(ctx)
        if not self.settled(q, joints.velocity[self.indices], self.center):
            raise ValueError("Motor test requires settled PD default posture")
        self.start = q.copy()
        self.target[:] = q
        self.phase, self.faulted = "prepare", False
        self.phase_at = time.monotonic()
        self.last_tick = self.phase_at
        self.segment_index = 0
        self.stop_at = None

    def on_action(self, ctx, action_name):
        if action_name != "stop":
            return False
        if self.phase in ("sweep", "run") and self.stop_at is None:
            self.stop_at = time.monotonic()
        elif self.phase in ("prepare", "move", "hold") and not self.faulted:
            self.begin_return()
        return True

    def begin_return(self):
        retrace = self.phase in ("move", "hold")
        self.phase, self.phase_at = "return", time.monotonic()
        self.start = self.target.copy()
        # Retrace the current ROM group before blending back to PD.
        self.return_goal = self.test_center if retrace else self.center
        self.return_sec = max(.5, 1.875 * float(np.max(abs(self.start - self.return_goal))) / self.speed)

    def fault(self, ctx, exc):
        self.faulted = True
        self._apply_frame(ctx, self.zero_frame)
        self.logger.error(f"{self.kind} fault: {exc}; zero torque")
        ctx.request_state(ZERO, trigger="xmz_motor_test_fault", transition="instant", force=True)

    def settled(self, q, dq, target):
        return np.max(abs(q - target)) <= math.radians(5) and np.max(abs(dq)) <= .5

    def step(self, ctx, now, q, dq):
        elapsed = now - self.phase_at
        if self.phase == "prepare":
            self.target[:] = self.test_center if elapsed >= 3 else self.start + smooth(elapsed / 3.) * (self.test_center - self.start)
            if elapsed >= 3 and self.settled(q, dq, self.test_center):
                self.phase = {"vibration": "sweep", "running": "run", "full_range": "move"}[self.kind]
                self.phase_at = now
                self.logger.debug(f"{self.kind}: preparation complete")
            elif elapsed > 8:
                raise ValueError("Motor test preparation did not settle")
        elif self.phase in ("sweep", "run"):
            remaining = self.duration - elapsed
            if self.stop_at is not None:
                remaining = min(remaining, self.stop_at + 1.5 - now)
            if remaining <= 0:
                self.target[:] = self.test_center
                self.begin_return()
                return
            attack = elapsed if self.stop_at is None else self.stop_at - self.phase_at
            fade = smooth(attack) * smooth(remaining / 1.5)
            if self.phase == "run":
                frame = (elapsed * self.stride_rate) % (len(self.stride) - 1)
                i = int(frame)
                pose = self.stride[i] + (frame - i) * (self.stride[i + 1] - self.stride[i])
                self.target[:] = self.center + fade * (pose - self.center)
                return
            slope = (self.end_hz - self.start_hz) / self.duration
            phase = 2 * math.pi * (self.start_hz * elapsed + .5 * slope * elapsed**2)
            amplitude = min(self.amplitude, 3. / (self.start_hz + slope * elapsed))
            self.target[:] = self.test_center + self.signs * amplitude * fade * math.sin(phase)
        elif self.phase in ("move", "hold"):
            if self.segment_index == len(self.segments):
                self.on_action(ctx, "stop")
                return
            name, start, target, duration = self.segments[self.segment_index]
            if self.phase == "move":
                self.target[:] = target if elapsed >= duration else start + smooth(elapsed / duration) * (target - start)
                if elapsed >= duration:
                    self.phase, self.phase_at = "hold", now
            else:
                self.target[:] = target
                if elapsed >= .2 and self.settled(q, dq, target):
                    self.segment_index += 1
                    self.phase, self.phase_at = "move", now
                    self.logger.debug(f"full_range: {name}, segment {self.segment_index}/{len(self.segments)} complete")
                elif elapsed > 5:
                    raise ValueError(f"Motor test {name} failed to track endpoint")
        elif self.phase == "return":
            self.target[:] = self.return_goal if elapsed >= self.return_sec else self.start + smooth(elapsed / self.return_sec) * (self.return_goal - self.start)
            if elapsed >= self.return_sec and self.settled(q, dq, self.return_goal):
                if not np.array_equal(self.return_goal, self.center):
                    self.start = self.return_goal.copy()
                    self.return_goal = self.center
                    self.phase_at = now
                    self.return_sec = max(.5, 1.875 * float(np.max(abs(self.start - self.center))) / self.speed)
                    return
                self._apply_frame(ctx, self._motor_frame(ctx, self.center, self.kp, self.kd, layout=self.layout))
                if ctx.request_state(PD, trigger="xmz_motor_test_complete", transition="instant") is False:
                    raise ValueError("PD return was rejected")
                self.phase = "done"
            elif elapsed > self.return_sec + 5:
                raise ValueError("Motor test return did not settle")

    def on_update(self, ctx, dt):
        if self.faulted:
            self._apply_frame(ctx, self.zero_frame)
            return
        try:
            now = time.monotonic()
            if not 0 <= now - self.last_tick <= .05:
                raise ValueError("Motor test control cycle gap exceeded 50 ms")
            self.last_tick = now
            q, dq = self.read_feedback(ctx)
            if now - self.last_remote > .5 and self.phase not in ("return", "done"):
                self.begin_return()
            self.step(ctx, now, q, dq)
            if self.phase != "done":
                if self.kind == "full_range":
                    self.check_foot_gap(self.target)
                if self.phase != "prepare":
                    self.check_target(self.target)
                self._apply_frame(ctx, self._motor_frame(ctx, self.target, self.kp, self.kd, layout=self.layout))
        except Exception as exc:
            self.fault(ctx, exc)
