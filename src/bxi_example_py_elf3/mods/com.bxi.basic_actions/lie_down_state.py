from __future__ import annotations

from bxi_example_py_elf3.policies import DanceMotionPolicyGravityIsaaclabV3
from bxi_example_py_elf3.framework.mod_api import ResourceHandle
from bxi_example_py_elf3.framework.mod_api import MotionReplayState


PD_BRAKE_STATE = "com.bxi.basic_actions/pd_brake"


class LieDownState(MotionReplayState[DanceMotionPolicyGravityIsaaclabV3]):
    def __init__(
        self,
        name: str,
        state_id: int,
        policy: ResourceHandle[DanceMotionPolicyGravityIsaaclabV3],
    ) -> None:
        super().__init__(
            name,
            state_id,
            policy,
            finish_state=PD_BRAKE_STATE,
            finish_trigger="lie_down_finished",
            end_frame_trim=225,
            end_transition={
                "profile": "dual_running_blend",
                "duration": 1.0,
                "curve": "smootherstep",
                "sample_from": True,
            },
        )
