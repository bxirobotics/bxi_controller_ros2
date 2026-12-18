"""Translate ELF3 controller data to the communication package's wire types."""

import os
import socket
import uuid

from communication.msg import ActuatorCmds
from communication.srv import RobotReset, SimulationReset
from numpy.typing import NDArray
from numpy import float32

from bxi_rl_framework.joints import JointLayout
from bxi_rl_framework.mod_api import MotorFrame
from .model import ROBOT_NAME


def make_owner_id(node_name: str) -> str:
    """Build a cross-host unique ownership identifier for exclusive hardware reset."""
    host = socket.gethostname().strip() or "unknown"
    unique_id = os.environ.get("BXI_RL_WORKER_ID") or uuid.uuid4().hex
    return f"{host}:{node_name}:{os.getpid()}:{unique_id}"


def _field_bytes(values: NDArray[float32]) -> memoryview | bytes:
    # frombytes needs a contiguous, byte-sized buffer. Pack only strided inputs.
    if values.flags.c_contiguous:
        return memoryview(values).cast("B")
    return values.tobytes()


def motor_command(frame: MotorFrame, stamp, *, owner_id: str = "") -> ActuatorCmds:
    msg = ActuatorCmds(actuators_name=frame.layout.names)
    msg.header.frame_id = ROBOT_NAME
    msg.header.stamp = stamp
    msg.pos.frombytes(_field_bytes(frame.qpos))
    msg.vel.frombytes(_field_bytes(frame.vel))
    msg.torque.frombytes(_field_bytes(frame.torque))
    msg.kp.frombytes(_field_bytes(frame.kp))
    msg.kd.frombytes(_field_bytes(frame.kd))
    if owner_id and hasattr(msg, "owner_id"):
        msg.owner_id = owner_id
    return msg


def robot_reset_request(
    step: int,
    release: bool,
    *,
    owner_id: str = "",
    force: bool = False,
    lease_timeout_ms: int = 0,
) -> RobotReset.Request:
    req = RobotReset.Request()
    req.header.frame_id = ROBOT_NAME
    req.reset_step = step
    req.release = release
    if hasattr(req, "owner_id"):
        req.owner_id = owner_id
    if hasattr(req, "force"):
        req.force = force
    if hasattr(req, "lease_timeout_ms"):
        req.lease_timeout_ms = int(lease_timeout_ms)
    return req


def simulation_reset_request(layout: JointLayout) -> SimulationReset.Request:
    req = SimulationReset.Request()
    req.header.frame_id = ROBOT_NAME
    req.base_pose.position.z = 1.0
    req.base_pose.orientation.w = 1.0
    req.joint_state.name = layout.names
    zeros = [0.0] * layout.dof_num
    req.joint_state.position = zeros
    req.joint_state.velocity = zeros
    req.joint_state.effort = zeros
    return req
