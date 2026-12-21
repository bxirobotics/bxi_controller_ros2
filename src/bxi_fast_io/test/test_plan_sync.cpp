#include "bxi_fast_io/rt_engine/rt_control_engine.hpp"

int main() {
  using namespace bxi_fast_io;
  NativeActivePlan plan;
  plan.startup_complete = true;
  plan.generation = 1;
  NativeStateSpec state;
  state.kind = NativeStateKind::kZeroTorque;
  state.state_id = 1;
  int frames = 0;
  RtControlEngine engine(
      {}, nullptr, [&](auto...) { ++frames; },
      [&](int32_t reason, auto...) {
        if (reason != kRtSyncControlRequest) return -1;
        // A previously unvisited state gets its slot during the sync callback.
        state.state_id = 2;
        plan.active_state_slot = engine.register_or_update_state(state);
        ++plan.generation;
        engine.commit_plan(plan);
        return 0;
      });
  if (!engine.configure_robot(2, false, 1, 0, 0, 3, 2, false)) return 1;
  plan.active_state_slot = engine.register_or_update_state(state);
  engine.commit_plan(plan);
  engine.request_sync();
  const auto outcome = engine.step_once(20000000);
  return outcome.active && outcome.state_id == 2 && frames == 1 ? 0 : 2;
}
