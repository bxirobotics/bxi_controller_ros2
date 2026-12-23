from bxi_example_py_elf3.framework.mod_api import ModDefinition

from .state import MotorTestState


def create_mod(context):
    return ModDefinition(state_factories={
        "vibration": lambda s: MotorTestState(s.name, s.state_id, kind="vibration", **{
            k: s.float_param(k, v) for k, v in dict(
                amplitude_rad=.20, start_hz=10., end_hz=20., duration_sec=300.).items()}),
        "running": lambda s: MotorTestState(s.name, s.state_id, kind="running",
                                           duration_sec=s.float_param("duration_sec", 60.)),
        "full_range": lambda s: MotorTestState(s.name, s.state_id, kind="full_range", **{
            k: s.float_param(k, v) for k, v in dict(
                range_speed_deg_s=30., mechanical_margin_deg=2.).items()}),
    })
