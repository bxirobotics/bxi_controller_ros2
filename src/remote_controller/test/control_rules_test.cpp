#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include "remote_controller/input_mapper.hpp"

namespace {

using remote_controller::AnalogOutputConfig;
using remote_controller::ConditionConfig;
using remote_controller::ControlConfig;
using remote_controller::ControlInputConfig;
using remote_controller::ControlInputKind;
using remote_controller::InputMapper;
using remote_controller::RemoteConfig;

void expect(bool value) { if (!value) { std::abort(); } }
void expect_close(double a, double b) { expect(std::fabs(a - b) <= 1e-6); }

ControlInputConfig source_in(const std::string &src, int prio = 0)
{
    ControlInputConfig in;
    in.name = src;
    in.priority = prio;
    in.kind = ControlInputKind::kSource;
    in.source.source = src;
    return in;
}

ControlInputConfig cond_in(const ConditionConfig &c, double val, int prio = 0)
{
    ControlInputConfig in;
    in.name = "conditional";
    in.priority = prio;
    in.kind = ControlInputKind::kConditionalValue;
    in.when = c;
    in.analog_value = val;
    return in;
}

ConditionConfig make_cond(
    const std::string &kind, const std::string &target,
    const std::string &val = "", double lo = 0.0, double hi = 0.0)
{
    ConditionConfig c;
    c.kind = kind;
    (kind == "raw_range" ? c.source : c.control) = target;
    c.value = val;
    c.min = lo;
    c.max = hi;
    return c;
}

AnalogOutputConfig yaw_out(const std::string &ctrl)
{
    AnalogOutputConfig out;
    out.field = "yawdot_des";
    out.controls = {ctrl};
    return out;
}

double yaw(InputMapper &m)
{
    communication::msg::MotionCommands msg;
    m.fill_message(msg);
    return msg.yawdot_des;
}

void test_enum_conditions_ignore_raw_gaps()
{
    RemoteConfig cfg;
    ControlConfig group;
    group.name = "button_group";
    group.type = "enum";
    group.mix = "first_active";
    group.default_enum = "idle";
    group.inputs = {source_in("raw.group")};
    group.positions = {{"idle", -0.1, 0.1}, {"dpad_up", 0.2, 0.3}, {"dpad_left", 0.6, 0.7}, {"dpad_right", 0.9, 1.0}};

    ControlConfig yaw_ctrl;
    yaw_ctrl.name = "yaw";
    yaw_ctrl.type = "analog";
    yaw_ctrl.mix = "sum";
    yaw_ctrl.inputs = {
        cond_in(make_cond("equals", "button_group", "dpad_left"), 1.0),
        cond_in(make_cond("equals", "button_group", "dpad_right"), -1.0),
    };
    cfg.controls = {group, yaw_ctrl};
    cfg.analog_outputs = {yaw_out("yaw")};

    InputMapper m(cfg);
    m.set_signal("raw.group", 0.65); expect_close(yaw(m), 1.0);
    m.set_signal("raw.group", 0.95); expect_close(yaw(m), -1.0);
    m.set_signal("raw.group", 0.25); expect_close(yaw(m), 0.0);
}

void test_priority_and_bool_all_rules()
{
    RemoteConfig cfg;
    ControlConfig axis;
    axis.name = "priority_axis";
    axis.type = "analog";
    axis.mix = "sum";
    axis.inputs = {
        source_in("raw.axis", 0),
        cond_in(make_cond("raw_range", "raw.override", "", 0.5, 1.0), -1.0, 100),
    };
    cfg.controls = {axis};
    cfg.analog_outputs = {yaw_out("priority_axis")};

    InputMapper m(cfg);
    m.set_signals({{"raw.axis", 0.8}, {"raw.override", 0.0}});
    expect_close(yaw(m), 0.8);
    m.set_signal("raw.override", 0.7);
    expect_close(yaw(m), -1.0);

    RemoteConfig both_cfg;
    ControlConfig both;
    both.name = "both";
    both.type = "bool";
    both.mix = "all";
    both.inputs = {source_in("raw.left"), source_in("raw.right")};

    ControlConfig gate;
    gate.name = "gate";
    gate.type = "analog";
    gate.inputs = {cond_in(make_cond("pressed", "both"), 1.0)};
    both_cfg.controls = {both, gate};
    both_cfg.analog_outputs = {yaw_out("gate")};

    InputMapper bm(both_cfg);
    bm.set_signals({{"raw.left", 1.0}, {"raw.right", 0.0}});
    expect_close(yaw(bm), 0.0);
    bm.set_signal("raw.right", 1.0);
    expect_close(yaw(bm), 1.0);
}

void test_debug_trace_and_filtered_zero_snap()
{
    RemoteConfig cfg;
    ControlConfig dbg;
    dbg.name = "debug_axis";
    dbg.type = "analog";
    dbg.inputs = {cond_in(make_cond("raw_range", "raw.gate", "", 0.1, 1.0), 0.5)};

    ControlConfig filt;
    filt.name = "filtered_axis";
    filt.type = "analog";
    filt.inputs = {source_in("raw.axis")};
    filt.deadzone = 0.1;
    filt.alpha = 0.1;
    cfg.controls = {dbg, filt};
    cfg.analog_outputs = {yaw_out("filtered_axis")};

    InputMapper m(cfg);
    m.set_debug_enabled(true);
    m.take_debug_messages();
    m.set_signal("raw.gate", 0.5);
    const auto msgs = m.take_debug_messages();
    expect(!msgs.empty() && msgs.front().find("debug_axis") != std::string::npos);

    m.set_signal("raw.axis", 0.2);
    for (int i = 0; i < 20; ++i) { yaw(m); }
    expect(yaw(m) > 0.1);

    m.set_signal("raw.axis", 0.0);
    for (int i = 0; i < 20; ++i) { yaw(m); }
    expect(yaw(m) == 0.0);
}

void test_xbox_chords_and_crsf_sources()
{
    const RemoteConfig cfg = remote_controller::load_remote_config(
        REMOTE_CONTROLLER_TEST_CONFIG_PATH);

    struct ChordCase { double lb, rb, lt, rt; const char *face; int b1, b5, b10; };
    const ChordCase cases[] = {
        {1.0, 0.0, 0.0, 0.0, "js.button.3", 0, 1, 0},   // LB+X -> btn_5=1
        {0.0, 1.0, 0.0, 0.0, "js.button.3", 1, 0, 0},   // RB+X -> btn_1=1
        {1.0, 1.0, 0.0, 0.0, "js.button.3", 0, 0, 9},   // LB+RB+X excludes 2-btn chords
        {0.0, 0.0, 1.0, 0.0, "js.button.3", 0, 0, 1},   // LT+X -> btn_10=1
        {1.0, 1.0, 1.0, 1.0, "js.button.4", 0, 0, 54},  // 4-aux+Y -> btn_10=54
    };
    for (const auto &tc : cases) {
        InputMapper m(cfg);
        m.set_signals({
            {"js.button.6", tc.lb}, {"js.button.7", tc.rb},
            {"js.axis.5", tc.lt}, {"js.axis.4", tc.rt}, {tc.face, 1.0},
        });
        communication::msg::MotionCommands msg;
        m.fill_message(msg);
        expect(msg.btn_1 == tc.b1 && msg.btn_5 == tc.b5 && msg.btn_10 == tc.b10);
    }

    InputMapper crsf(cfg);
    const auto stop_out = crsf.set_signal("crsf.xbox.button.back", 1.0);
    expect(std::find(stop_out.begin(), stop_out.end(), "system.stop") != stop_out.end());
    const auto start_out = crsf.set_signal("crsf.xbox.button.start", 1.0);
    expect(std::find(start_out.begin(), start_out.end(), "system.start") != start_out.end());
    crsf.set_signals({{"crsf.xbox.button.rb", 1.0}, {"crsf.xbox.button.x", 1.0}});
    communication::msg::MotionCommands msg;
    crsf.fill_message(msg);
    expect(msg.btn_1 == 1);
}

}  // namespace

int main()
{
    test_enum_conditions_ignore_raw_gaps();
    test_priority_and_bool_all_rules();
    test_debug_trace_and_filtered_zero_snap();
    test_xbox_chords_and_crsf_sources();
    return 0;
}
