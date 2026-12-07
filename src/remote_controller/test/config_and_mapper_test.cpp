#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "remote_controller/config.hpp"
#include "remote_controller/input_mapper.hpp"
#include "remote_controller/motion_commands_adapter.hpp"

namespace {

using remote_controller::AnalogOutputConfig;
using remote_controller::Binding;
using remote_controller::CalibrationConfig;
using remote_controller::ConditionConfig;
using remote_controller::ControlConfig;
using remote_controller::ControlInputConfig;
using remote_controller::ControlInputKind;
using remote_controller::CurveConfig;
using remote_controller::InputMapper;
using remote_controller::RemoteConfig;
using remote_controller::SourceRuntimeConfig;

void expect(bool cond, const char *msg)
{
    if (!cond) {
        std::cerr << "FAIL: " << msg << std::endl;
        std::abort();
    }
}

void expect_close(double actual, double expected, double tol = 1e-5, const char *msg = "close")
{
    if (std::fabs(actual - expected) > tol) {
        std::cerr << "FAIL (" << msg << "): actual=" << actual
                  << " expected=" << expected << std::endl;
        std::abort();
    }
}

class TempYaml {
public:
    explicit TempYaml(const std::string &content)
    {
        static int counter = 0;
        path_ = "/tmp/rc_cfg_test_" + std::to_string(::getpid()) + "_" +
            std::to_string(++counter) + ".yaml";
        std::ofstream out(path_.c_str());
        expect(out.good(), "open temp yaml");
        out << content;
        out.close();
    }

    ~TempYaml()
    {
        std::remove(path_.c_str());
    }

    const std::string &path() const { return path_; }

private:
    std::string path_;
};

void expect_load_error(const std::string &yaml, const std::string &expected_substr)
{
    TempYaml file(yaml);
    try {
        remote_controller::load_remote_config(file.path());
    } catch (const std::runtime_error &err) {
        const std::string message = err.what();
        if (message.find(expected_substr) == std::string::npos) {
            std::cerr << "FAIL: expected error containing '" << expected_substr
                      << "', got '" << message << "'" << std::endl;
            std::abort();
        }
        return;
    }
    std::cerr << "FAIL: expected exception containing '" << expected_substr
              << "' but config loaded cleanly" << std::endl;
    std::abort();
}

bool has_diagnostic(
    const RemoteConfig &config,
    const std::string &severity,
    const std::string &substr)
{
    for (const auto &d : config.diagnostics) {
        if (d.severity == severity && d.message.find(substr) != std::string::npos) {
            return true;
        }
    }
    return false;
}

void test_motion_commands_adapter_all_fields_and_slots()
{
    expect(remote_controller::is_motion_command_field_supported("vel_des.x"), "vel_des.x");
    expect(remote_controller::is_motion_command_field_supported("vel_des.y"), "vel_des.y");
    expect(remote_controller::is_motion_command_field_supported("vel_des.z"), "vel_des.z");
    expect(remote_controller::is_motion_command_field_supported("yawdot_des"), "yawdot_des");
    expect(remote_controller::is_motion_command_field_supported("height_des"), "height_des");
    expect(!remote_controller::is_motion_command_field_supported("unknown_field"), "unknown field");

    communication::msg::MotionCommands msg;
    expect(remote_controller::set_motion_command_field(msg, "vel_des.x", 1.25), "set x");
    expect(remote_controller::set_motion_command_field(msg, "vel_des.y", -0.5), "set y");
    expect(remote_controller::set_motion_command_field(msg, "vel_des.z", 0.75), "set z");
    expect(remote_controller::set_motion_command_field(msg, "yawdot_des", -1.5), "set yaw");
    expect(remote_controller::set_motion_command_field(msg, "height_des", 0.85), "set height");
    expect(!remote_controller::set_motion_command_field(msg, "bogus", 3.0), "reject bogus");

    expect_close(msg.vel_des.x, 1.25, 1e-5, "vel_des.x");
    expect_close(msg.vel_des.y, -0.5, 1e-5, "vel_des.y");
    expect_close(msg.vel_des.z, 0.75, 1e-5, "vel_des.z");
    expect_close(msg.yawdot_des, -1.5, 1e-5, "yawdot_des");
    expect_close(msg.height_des, 0.85, 1e-5, "height_des");

    for (int slot = 1; slot <= 10; ++slot) {
        remote_controller::set_motion_command_button_slot(msg, slot, slot * 10);
    }
    // Out-of-range slots must be safely ignored.
    remote_controller::set_motion_command_button_slot(msg, 0, 999);
    remote_controller::set_motion_command_button_slot(msg, 11, 999);

    expect(msg.btn_1 == 10 && msg.btn_2 == 20 && msg.btn_3 == 30 &&
           msg.btn_4 == 40 && msg.btn_5 == 50 && msg.btn_6 == 60 &&
           msg.btn_7 == 70 && msg.btn_8 == 80 && msg.btn_9 == 90 &&
           msg.btn_10 == 100, "all 10 button slots");
}

void test_key_name_parsing()
{
    expect(remote_controller::key_from_name("space") == ' ', "space");
    expect(remote_controller::key_from_name("tab") == '\t', "tab");
    expect(remote_controller::key_from_name("esc") == '\x1b', "esc");
    expect(remote_controller::key_from_name("escape") == '\x1b', "escape");
    expect(remote_controller::key_from_name("w") == 'w', "single char");
    expect(remote_controller::key_from_name("invalid_key") == '\0', "invalid key");
    expect(remote_controller::key_from_name("") == '\0', "empty key");
}

void test_full_yaml_config_and_end_to_end_mapping()
{
    const std::string yaml = R"(
unknown_top_key: 123
inputs:
  selection:
    scan_interval_ms: 80
    promote_stable_ms: 250
sources:
  pad:
    type: gamepad
    js: /dev/input/jsTest
    priority: 50
    ready_timeout_ms: 500
    loss_timeout_ms: 200
    cooldown_ms: 100
    extra_opt: enabled
    signals:
      pad.vx: {from: js.axis.1, timeout_ms: 25, failsafe: 1.5}
      pad.vy: {from: js.axis.2}
      pad.vz: {from: js.axis.3}
      pad.mode: {from: js.axis.4}
      pad.btn_a: {from: js.button.0}
      pad.btn_b: {from: js.button.1}
      pad.unused: {from: js.button.9}
      "bad@sig": {from: "bad@raw"}
  kb:
    type: keyboard
    priority: 10
    poll_timeout_us: 10000
    hold_ms: 150
    stop: esc
    signals:
      kb.vx: {from: keyboard.axis, negative: s, positive: w, hold_ms: 100}
      kb.vy: {from: keyboard.axis, negative: d, positive: a}
      kb.yaw: {from: keyboard.axis, negative: e, positive: q}
      kb.ping: {from: keyboard.key, key: tab, hold_ms: 50}
  custom_link:
    type: udp
    device: 127.0.0.1:9000
    priority: 5
    signals:
      udp.h: {from: udp.height}
curves:
  cal_expo:
    type: expo
    deadzone: 0.05
    expo: 0.5
    limit: [-0.9, 0.9]
    calibration:
      input_min: -2.0
      input_center: 0.0
      input_max: 2.0
      output_min: -1.0
      output_center: 0.0
      output_max: 1.0
      clamp: true
  pw_curve:
    type: piecewise
    calibration:
      input: [-1.0, 0.0, 1.0]
      output: [-1.0, 0.0, 1.0]
      clamp: false
    points:
      - [-1.0, -0.8]
      - [0.0, 0.0]
      - [0.5, 0.25]
      - [1.0, 1.0]
  unused_curve:
    type: expo
    expo: 0.2
controls:
  derived_vx:
    type: analog
    mix: first_active
    invert: true
    inputs:
      - name: high_override
        priority: 10
        when:
          all:
            - pressed: btn_a
            - not: {released: btn_b}
        value: 0.4
      - source: pad.vx
        curve: cal_expo
        direction: 1.0
        scale: 1.0
        offset: 0.0
        deadzone: 0.02
        expo: 0.0
      - value: 0.0
  vy_ctrl:
    type: analog
    mix: sum
    curve: pw_curve
    inputs:
      - source: pad.vy
      - source: kb.vy
  vz_ctrl:
    type: analog
    mix: max_abs
    default: 0.0
    inputs:
      - source: pad.vz
        expo: 0.5
  yaw_ctrl:
    type: analog
    inputs:
      - source: kb.yaw
  height_ctrl:
    type: analog
    inputs:
      - source: udp.h
  btn_a:
    type: bool
    mix: any
    threshold: 0.5
    hysteresis: 0.1
    inputs:
      - source: pad.btn_a
      - source: kb.ping
  btn_b:
    type: bool
    mix: first_active
    default: false
    inputs:
      - source: pad.btn_b
      - when: {raw_range: {source: pad.vy, min: 0.8, max: 1.0}}
        value: true
      - value: false
  mode_sel:
    type: enum
    mix: first_active
    default: idle
    hysteresis: 0.05
    positions:
      idle: [-0.1, 0.1]
      walk: [0.3, 0.6]
      run: [0.55, 1.0]
    inputs:
      - source: pad.mode
      - when:
          any:
            - range: {control: vz_ctrl, min: 0.5, max: 1.0}
            - equals: {control: mode_sel_const, value: forced}
        value: boost
  mode_sel_const:
    type: enum
    default: normal
    inputs:
      - value: normal
  "unused@ctrl":
    type: bool
    inputs:
      - source: "bad@sig"
outputs:
  conflict_policy: error
  publish_on_change: false
  analog:
    vx: derived_vx
    vy:
      control: vy_ctrl
      mix: sum
      scale: 2.0
      offset: 0.1
      limit: [-1.5, 1.5]
    vz:
      controls: [vz_ctrl]
      mix: first_active
    yaw:
      controls: [yaw_ctrl, vy_ctrl]
      mix: max_abs
    height: height_ctrl
  level:
    - output: btn_1
      when: mode_sel=walk
    - output: btn_1=2
      when: [btn_a, btn_b]
    - output: btn_2=7
      when: mode_sel=boost
  edge:
    - output: btn_3=4
      when: btn_a
    - output: btn_3=5
      when: btn_b
    - output: system.start
      when: {pressed: btn_a}
    - output: system.stop
      when: {released: btn_b}
system:
  start: ["echo", "start"]
  stop: ["echo", "stop"]
system_mutexes:
  run_lock:
    acquire: start
    release: stop
system_reset_motion_after: stop
)";
    TempYaml file(yaml);
    const RemoteConfig cfg = remote_controller::load_remote_config(file.path());

    expect(cfg.js_device == "/dev/input/jsTest", "js fallback device");
    expect(cfg.input_selection.scan_interval_ms == 80, "scan_interval_ms");
    expect(cfg.input_selection.promote_stable_ms == 250, "promote_stable_ms");
    expect(cfg.keyboard.stop == '\x1b', "keyboard stop esc");
    expect(cfg.keyboard.forward == 's' && cfg.keyboard.backward == 'w', "kb vx keys");
    expect(cfg.keyboard.strafe_left == 'd' && cfg.keyboard.strafe_right == 'a', "kb vy keys");
    expect(cfg.keyboard.yaw_left == 'e' && cfg.keyboard.yaw_right == 'q', "kb yaw keys");
    expect(!cfg.publish_on_change, "publish_on_change");
    expect(cfg.system_mutexes.size() == 1, "system_mutexes");
    expect(cfg.reset_motion_after_system.count("stop") == 1, "reset_motion_after_system");

    // Verify real config diagnostics for risky/unused config items.
    expect(has_diagnostic(cfg, "warning", "unknown top-level config field"), "warn unknown root");
    expect(has_diagnostic(cfg, "warning", "failsafe is outside normalized range"), "warn failsafe");
    expect(has_diagnostic(cfg, "warning", "unusual characters"), "warn unusual name");
    expect(has_diagnostic(cfg, "warning", "overlapping positions"), "warn overlap");
    expect(has_diagnostic(cfg, "warning", "curve is defined but not used"), "warn unused curve");
    expect(has_diagnostic(cfg, "warning", "source is defined but not used"), "warn unused source");
    expect(has_diagnostic(cfg, "warning", "control is defined but not used"), "warn unused control");
    expect(has_diagnostic(cfg, "warning", "multiple possible level values"), "warn level multi");
    expect(has_diagnostic(cfg, "warning", "multiple possible pulse values"), "warn edge multi");

    InputMapper mapper(cfg);
    expect(&mapper.config() != nullptr, "config getter");
    expect(mapper.set_signals({}).empty(), "empty set_signals");

    // Test calibration + expo + invert on derived_vx:
    // raw=1.0 -> calibration(input[-2,0,2]->output[-1,0,1]) => 0.5
    // expo(0.5, 0.5) = 0.5*0.5 + 0.125*0.5 = 0.3125; invert => -0.3125
    mapper.set_signal("js.axis.1", 1.0);
    // Test piecewise interpolation on vy_ctrl: raw=0.25 -> 0.125; output scale=2, offset=0.1 -> 0.35
    mapper.set_signal("js.axis.2", 0.25);
    // Test source expo on vz_ctrl: raw=0.5, expo=0.5 -> 0.3125
    mapper.set_signal("js.axis.3", 0.5);
    // Test explicit height_des output
    mapper.set_signal("udp.height", 0.72);

    communication::msg::MotionCommands msg;
    mapper.fill_message(msg);
    expect_close(msg.vel_des.x, -0.3125, 1e-4, "cal+expo+invert vx");
    expect_close(msg.vel_des.y, 0.35, 1e-4, "piecewise+scale+offset vy");
    expect_close(msg.vel_des.z, 0.3125, 1e-4, "source expo vz");
    expect_close(msg.height_des, 0.72, 1e-4, "explicit height_des");

    // Piecewise clamp ends (below min point and above max point) + output limit clamp
    mapper.set_signal("js.axis.2", -2.0);
    mapper.fill_message(msg);
    // pw_curve(-2.0) = -0.8 -> *2 + 0.1 = -1.5 (at limit)
    expect_close(msg.vel_des.y, -1.5, 1e-4, "piecewise low end + limit");

    mapper.set_signal("js.axis.2", 2.0);
    mapper.fill_message(msg);
    // pw_curve(2.0) = 1.0 -> *2 + 0.1 = 2.1 -> clamped to 1.5
    expect_close(msg.vel_des.y, 1.5, 1e-4, "piecewise high end + limit");
    mapper.set_signal("js.axis.2", 0.0);

    // Calibration negative branch: raw=-1.0 -> -0.5 -> expo -0.3125 -> invert +0.3125
    mapper.set_signal("js.axis.1", -1.0);
    mapper.fill_message(msg);
    expect_close(msg.vel_des.x, 0.3125, 1e-4, "calibration negative half");

    // Enum hysteresis: enter walk at 0.45, drop to 0.27 (within 0.3-0.05=0.25) -> stays walk
    mapper.set_signal("js.axis.4", 0.45);
    mapper.fill_message(msg);
    expect(msg.btn_1 == 1, "enum entered walk");
    mapper.set_signal("js.axis.4", 0.27);
    mapper.fill_message(msg);
    expect(msg.btn_1 == 1, "enum hysteresis holds walk");
    mapper.set_signal("js.axis.4", 0.20);
    mapper.fill_message(msg);
    expect(msg.btn_1 == 0, "enum exits walk outside hysteresis");

    // Bool hysteresis on btn_a (threshold=0.5, hysteresis=0.1 -> on>=0.6, off<0.4)
    auto edge_out = mapper.set_signal("js.button.0", 0.55);
    expect(edge_out.empty(), "below threshold+hysteresis does not trigger");
    edge_out = mapper.set_signal("js.button.0", 0.65);
    expect(edge_out.size() == 1 && edge_out[0] == "system.start", "edge triggers system.start");
    mapper.fill_message(msg);
    expect(msg.btn_3 == 4, "edge pulse btn_3=4 emitted once");
    mapper.fill_message(msg);
    expect(msg.btn_3 == 0, "edge pulse cleared after one fill_message");

    // Stay pressed at 0.45 (above 0.5-0.1=0.4)
    mapper.set_signal("js.button.0", 0.45);
    // Press btn_b too -> all(btn_a, not released btn_b) activates high_override=0.4, invert=-0.4
    mapper.set_signal("js.button.1", 1.0);
    mapper.fill_message(msg);
    expect_close(msg.vel_des.x, -0.4, 1e-4, "hysteresis kept btn_a + priority override");
    expect(msg.btn_1 == 2, "level btn_1=2 when both pressed");

    // Conflict policy = error throws when two level bindings disagree on btn_1
    bool threw_level_conflict = false;
    try {
        mapper.set_signal("js.axis.4", 0.45);
    } catch (const std::runtime_error &err) {
        threw_level_conflict =
            std::string(err.what()).find("conflicting level outputs") != std::string::npos;
    }
    expect(threw_level_conflict, "error conflict policy throws on level conflict");

    // Clear signals resets source without emitting edges
    mapper.clear_signals({"js.button.0", "js.button.1", "js.axis.4"});
    mapper.fill_message(msg);
    expect(msg.btn_1 == 0, "clear_signals clears level outputs");

    // Test source timeout failsafe + touch_runtime_sources + tick()
    mapper.set_signal("js.axis.1", 0.2);
    mapper.touch_runtime_sources({"js.axis.1"});
    expect(mapper.tick().empty(), "tick before timeout does nothing");
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    mapper.tick();
    mapper.fill_message(msg);
    // failsafe=1.5 -> cal_expo(1.5): cal=0.75, expo(0.75,0.5)=0.5859375, invert=-0.5859375
    expect_close(msg.vel_des.x, -0.5859375, 1e-4, "timeout applied failsafe");

    // reset_motion zeroes motion axis signals & pending edge pulses while preserving non-axis buttons
    mapper.set_signals({{"js.axis.1", 1.0}, {"js.axis.2", 0.5}, {"js.axis.3", 0.5}});
    mapper.set_signal("js.button.0", 1.0);
    mapper.reset_motion();
    mapper.fill_message(msg);
    expect_close(msg.vel_des.x, 0.0, 1e-5, "reset_motion zeroes vx");
    expect_close(msg.vel_des.y, 0.1, 1e-5, "reset_motion zeroes vy back to offset");
    expect_close(msg.vel_des.z, 0.0, 1e-5, "reset_motion zeroes vz");
    expect(msg.btn_3 == 0, "reset_motion clears pending edge pulse");
}

void test_conflict_policies_edge_suppression_and_debug()
{
    auto make_conflict_config = [](const std::string &policy) {
        RemoteConfig cfg;
        cfg.output_conflict_policy = policy;

        ControlConfig a;
        a.name = "a";
        a.type = "bool";
        a.mix = "any";
        ControlInputConfig a_in;
        a_in.name = "raw.a";
        a_in.kind = ControlInputKind::kSource;
        a_in.source.source = "raw.a";
        a.inputs.push_back(a_in);
        cfg.controls.push_back(a);

        ControlConfig b = a;
        b.name = "b";
        b.inputs[0].name = "raw.b";
        b.inputs[0].source.source = "raw.b";
        cfg.controls.push_back(b);

        // Include bool & enum controls with value rules to exercise debug formatting.
        ControlConfig dbg_bool;
        dbg_bool.name = "dbg_bool";
        dbg_bool.type = "bool";
        dbg_bool.mix = "first_active";
        ControlInputConfig db_in;
        db_in.name = "rule_b";
        db_in.kind = ControlInputKind::kConditionalValue;
        db_in.when.kind = "pressed";
        db_in.when.control = "a";
        db_in.bool_value = true;
        dbg_bool.inputs.push_back(db_in);
        cfg.controls.push_back(dbg_bool);

        ControlConfig dbg_enum;
        dbg_enum.name = "dbg_enum";
        dbg_enum.type = "enum";
        dbg_enum.mix = "first_active";
        dbg_enum.default_enum = "off";
        ControlInputConfig de_in;
        de_in.name = "rule_e";
        de_in.kind = ControlInputKind::kConditionalValue;
        de_in.when.kind = "pressed";
        de_in.when.control = "a";
        de_in.enum_value = "on";
        dbg_enum.inputs.push_back(de_in);
        cfg.controls.push_back(dbg_enum);

        Binding lvl1{"btn_1=1", "level", {"pressed", "a", "", "", 0.0, 0.0, {}}};
        Binding lvl2{"btn_1=2", "level", {"pressed", "b", "", "", 0.0, 0.0, {}}};
        Binding edge1{"btn_2=3", "edge", {"pressed", "a", "", "", 0.0, 0.0, {}}};
        Binding edge2{"btn_2=4", "edge", {"pressed", "b", "", "", 0.0, 0.0, {}}};
        cfg.bindings = {lvl1, lvl2, edge1, edge2};
        return cfg;
    };

    // first_wins keeps first active level and edge values
    {
        InputMapper mapper(make_conflict_config("first_wins"));
        mapper.set_debug_enabled(true);
        mapper.set_signals({{"raw.a", 1.0}, {"raw.b", 1.0}});
        const auto traces = mapper.take_debug_messages();
        expect(!traces.empty(), "debug traces captured for bool/enum");
        mapper.set_debug_enabled(false);
        expect(mapper.take_debug_messages().empty(), "debug disabled clears messages");

        communication::msg::MotionCommands msg;
        mapper.fill_message(msg);
        expect(msg.btn_1 == 1, "first_wins level");
        expect(msg.btn_2 == 3, "first_wins edge");
        // Default height_des converges to kStandHeight when no height output is mapped
        expect_close(msg.height_des, 1.0, 1e-5, "default height_des");
    }

    // last_wins picks last active level and edge values; set_input_edges_enabled(false) suppresses edge
    {
        InputMapper mapper(make_conflict_config("last_wins"));
        mapper.set_signals({{"raw.a", 1.0}, {"raw.b", 1.0}});
        communication::msg::MotionCommands msg;
        mapper.fill_message(msg);
        expect(msg.btn_1 == 2, "last_wins level");
        expect(msg.btn_2 == 4, "last_wins edge");

        mapper.set_signals({{"raw.a", 0.0}, {"raw.b", 0.0}});
        mapper.set_input_edges_enabled(false);
        mapper.set_signals({{"raw.a", 1.0}, {"raw.b", 1.0}});
        mapper.fill_message(msg);
        expect(msg.btn_2 == 0, "disabled edges suppress pulse");
    }

    // error policy throws specifically on conflicting edge pulses when level slots do not conflict
    {
        RemoteConfig edge_err_cfg = make_conflict_config("error");
        edge_err_cfg.bindings.erase(edge_err_cfg.bindings.begin(), edge_err_cfg.bindings.begin() + 2);
        InputMapper mapper(edge_err_cfg);
        bool threw = false;
        try {
            mapper.set_signals({{"raw.a", 1.0}, {"raw.b", 1.0}});
        } catch (const std::runtime_error &err) {
            threw = std::string(err.what()).find("conflicting edge pulse") != std::string::npos;
        }
        expect(threw, "error policy throws on edge pulse conflict");
    }

    // Cycle in direct InputMapper construction throws
    {
        RemoteConfig cyclic;
        ControlConfig c1;
        c1.name = "c1";
        c1.type = "bool";
        ControlInputConfig in1;
        in1.kind = ControlInputKind::kConditionalValue;
        in1.when.kind = "pressed";
        in1.when.control = "c2";
        in1.bool_value = true;
        c1.inputs.push_back(in1);

        ControlConfig c2 = c1;
        c2.name = "c2";
        c2.inputs[0].when.control = "c1";
        cyclic.controls = {c1, c2};

        bool threw = false;
        try {
            InputMapper mapper(cyclic);
        } catch (const std::runtime_error &err) {
            threw = std::string(err.what()).find("cycle") != std::string::npos;
        }
        expect(threw, "InputMapper detects control cycle");
    }
}

void test_invalid_yaml_configs_rejected()
{
    const std::string base_src = R"(
sources:
  pad:
    type: joystick
    signals:
      pad.x: {from: js.axis.0}
)";
    const std::string base_ctrl = base_src + R"(
controls:
  vx:
    type: analog
    inputs:
      - source: pad.x
)";

    struct BadCase {
        std::string yaml;
        std::string err;
    };
    const std::vector<BadCase> cases = {
        // inputs validation
        {"inputs: [1, 2]\nsources: {}\ncontrols: {}\noutputs: {}\n", "must be a YAML map"},
        {"inputs: {scan_interval_ms: 0}\nsources: {}\ncontrols: {}\noutputs: {}\n", "scan_interval_ms"},
        {"inputs: {promote_stable_ms: -1}\nsources: {}\ncontrols: {}\noutputs: {}\n", "promote_stable_ms"},

        // sources validation
        {"sources:\n  pad: {signals: {}}\ncontrols: {}\noutputs: {}\n", "must contain type"},
        {"sources:\n  pad: {type: joystick, ready_timeout_ms: 0, signals: {}}\ncontrols: {}\noutputs: {}\n", "ready_timeout_ms"},
        {"sources:\n  pad:\n    type: joystick\n    signals:\n      a: {from: \"\"}\ncontrols: {}\noutputs: {}\n", "must contain from"},
        {"sources:\n  pad:\n    type: joystick\n    signals:\n      a: {from: js.0}\n  pad2:\n    type: joystick\n    signals:\n      a: {from: js.1}\ncontrols: {}\noutputs: {}\n", "duplicate source signal"},
        {"sources:\n  pad:\n    type: joystick\n    signals:\n      a: {from: js.0, timeout_ms: -5}\ncontrols: {}\noutputs: {}\n", "timeout_ms"},

        // keyboard source validation
        {"sources:\n  kb: {type: keyboard, poll_timeout_us: -1, signals: {}}\ncontrols: {}\noutputs: {}\n", "poll_timeout_us"},
        {"sources:\n  kb: {type: keyboard, hold_ms: -1, signals: {}}\ncontrols: {}\noutputs: {}\n", "hold_ms"},
        {"sources:\n  kb: {type: keyboard, stop: invalid, signals: {}}\ncontrols: {}\noutputs: {}\n", "unsupported key name"},
        {"sources:\n  kb:\n    type: keyboard\n    signals:\n      kb.vx: {from: keyboard.axis}\ncontrols: {}\noutputs: {}\n", "negative or positive"},
        {"sources:\n  kb:\n    type: keyboard\n    signals:\n      kb.vx: {from: keyboard.axis, positive: w, hold_ms: -1}\ncontrols: {}\noutputs: {}\n", "hold_ms"},
        {"sources:\n  kb:\n    type: keyboard\n    signals:\n      kb.bad: {from: keyboard.axis, positive: w}\ncontrols: {}\noutputs: {}\n", "must end with vx, vy, or yaw"},
        {"sources:\n  kb:\n    type: keyboard\n    signals:\n      kb.k: {from: keyboard.key}\ncontrols: {}\noutputs: {}\n", "must contain key"},
        {"sources:\n  kb:\n    type: keyboard\n    signals:\n      kb.k: {from: keyboard.key, key: a, hold_ms: -2}\ncontrols: {}\noutputs: {}\n", "hold_ms"},
        {"sources:\n  kb:\n    type: keyboard\n    signals:\n      kb.k: {from: keyboard.other}\ncontrols: {}\noutputs: {}\n", "unsupported from"},

        // curves validation
        {base_ctrl + "curves:\n  c: {type: bad}\noutputs: {}\n", "expo or piecewise"},
        {base_ctrl + "curves:\n  c: {type: expo, limit: [1]}\noutputs: {}\n", "must be [min, max]"},
        {base_ctrl + "curves:\n  c: {type: expo, deadzone: -0.1}\noutputs: {}\n", "deadzone"},
        {base_ctrl + "curves:\n  c: {type: expo, expo: 1.5}\noutputs: {}\n", "expo"},
        {base_ctrl + "curves:\n  c: {type: expo, min: 1.0, max: -1.0}\noutputs: {}\n", "min must be <= max"},
        {base_ctrl + "curves:\n  c: {type: expo, calibration: {input: [1, 2]}}\noutputs: {}\n", "calibration.input"},
        {base_ctrl + "curves:\n  c: {type: expo, calibration: {output: [1, 2]}}\noutputs: {}\n", "calibration.output"},
        {base_ctrl + "curves:\n  c: {type: expo, calibration: {input: [0.0, 0.0, 1.0]}}\noutputs: {}\n", "min < center < max"},
        {base_ctrl + "curves:\n  c: {type: piecewise, points: [[0.0]]}\noutputs: {}\n", "must be [input, output]"},
        {base_ctrl + "curves:\n  c: {type: piecewise, points: [[0.5, 0.5], [0.5, 1.0]]}\noutputs: {}\n", "sorted by input"},
        {base_ctrl + "curves:\n  c: {type: piecewise, points: [[0.0, 0.0]]}\noutputs: {}\n", "at least two points"},

        // controls validation
        {base_src + "controls:\n  a: {source: pad.x}\noutputs: {}\n", "removed source/sources/expr"},
        {base_src + "controls:\n  a: {type: bad, inputs: [{source: pad.x}]}\noutputs: {}\n", "analog, bool, or enum"},
        {base_src + "controls:\n  a: {type: analog, mix: all, inputs: [{source: pad.x}]}\noutputs: {}\n", "unsupported mix"},
        {base_src + "controls:\n  a: {type: analog, deadzone: -1, inputs: [{source: pad.x}]}\noutputs: {}\n", "deadzone"},
        {base_src + "controls:\n  a: {type: analog, alpha: 2.0, inputs: [{source: pad.x}]}\noutputs: {}\n", "alpha"},
        {base_src + "controls:\n  a: {type: analog, expo: -0.1, inputs: [{source: pad.x}]}\noutputs: {}\n", "expo"},
        {base_src + "controls:\n  a: {type: bool, hysteresis: -0.1, inputs: [{source: pad.x}]}\noutputs: {}\n", "hysteresis"},
        {base_src + "controls:\n  a: {type: analog, min: 2, max: 1, inputs: [{source: pad.x}]}\noutputs: {}\n", "min must be <= max"},
        {base_src + "controls:\n  a: {type: analog, inputs: []}\noutputs: {}\n", "must not be empty"},
        {base_src + "controls:\n  a: {type: analog, inputs: [{source: pad.x, value: 1.0}]}\noutputs: {}\n", "exactly one of source"},
        {base_src + "controls:\n  a: {type: analog, inputs: [{when: b}]}\noutputs: {}\n", "when must contain value"},
        {base_src + "controls:\n  a: {type: analog, inputs: [{}]}\noutputs: {}\n", "must contain source"},
        {base_src + "controls:\n  a: {type: analog, inputs: [{source: unknown_sig}]}\noutputs: {}\n", "unknown source"},
        {base_src + "controls:\n  a: {type: analog, inputs: [{source: pad.x, deadzone: -0.2}]}\noutputs: {}\n", "deadzone"},
        {base_src + "controls:\n  a: {type: analog, inputs: [{source: pad.x, expo: 1.2}]}\noutputs: {}\n", "expo"},
        {base_src + "controls:\n  a: {type: analog, curve: no_such_curve, inputs: [{source: pad.x}]}\noutputs: {}\n", "unknown curve"},
        {base_src + "controls:\n  e: {type: enum, inputs: [{source: pad.x}]}\noutputs: {}\n", "non-empty default"},
        {base_src + "controls:\n  e: {type: enum, default: idle, inputs: [{source: pad.x}]}\noutputs: {}\n", "must contain positions"},
        {base_src + "controls:\n  e: {type: enum, default: idle, positions: {a: [1]}, inputs: [{source: pad.x}]}\noutputs: {}\n", "must be [min, max]"},
        {base_src + "controls:\n  e: {type: enum, default: idle, positions: {a: [1, 0]}, inputs: [{source: pad.x}]}\noutputs: {}\n", "min > max"},
        {base_src + "controls:\n  e: {type: enum, default: idle, inputs: [{value: \"\"}]}\noutputs: {}\n", "must not be empty"},
        {base_src + "controls:\n  a: {type: bool, inputs: [{when: missing_ctrl, value: true}]}\noutputs: {}\n", "unknown control"},
        {base_src + "controls:\n  a: {type: bool, inputs: [{when: b, value: true}]}\n  b: {type: bool, inputs: [{when: a, value: true}]}\noutputs: {}\n", "cycle"},

        // conditions validation
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: \"=val\"}]\n", "empty control name"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: []}]\n", "empty condition list"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: {a: 1, b: 2}}]\n", "single-key map"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: {bogus: vx}}]\n", "unsupported condition kind"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: {raw_range: {min: 0, max: 1}}}]\n", "must contain source"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: {all: []}}]\n", "must not be empty"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: {pressed: \"\"}}]\n", "must contain control"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: {range: {control: vx, min: 1, max: 0}}}]\n", "min must be <= max"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: {raw_range: {source: unknown.raw, min: 0, max: 1}}}]\n", "unknown raw source"},

        // outputs & system validation
        {base_ctrl + "outputs:\n  bad_key: {}\n", "not supported"},
        {base_ctrl + "outputs:\n  conflict_policy: bogus\n", "conflict_policy"},
        {base_ctrl + "outputs:\n  analog:\n    vx: {mix: sum}\n", "must contain a control"},
        {base_ctrl + "outputs:\n  analog:\n    vx: {control: vx, limit: [1]}\n", "must be [min, max]"},
        {base_ctrl + "outputs:\n  analog:\n    unknown_field: vx\n", "unknown MotionCommands field"},
        {base_ctrl + "outputs:\n  analog:\n    vx: vx\n    vel_des.x: vx\n", "duplicate continuous output field"},
        {base_ctrl + "outputs:\n  analog:\n    vx: {control: vx, mix: bad}\n", "max_abs, sum, or first_active"},
        {base_ctrl + "outputs:\n  analog:\n    vx: {control: vx, min: 2, max: 1}\n", "min must be <= max"},
        {base_ctrl + "outputs:\n  analog:\n    vx: missing\n", "unknown control"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1}]\n", "must contain output and when"},
        {base_ctrl + "outputs:\n  level: [{output: \"\", when: vx}]\n", "must contain output and when"},
        {base_ctrl + "outputs:\n  level: [{output: system.go, when: vx}]\nsystem:\n  go: [echo]\n", "must be under outputs.edge"},
        {base_ctrl + "outputs:\n  level: [{output: btn_99, when: vx}]\n", "unsupported outputs.level target"},
        {base_ctrl + "outputs:\n  edge: [{output: btn_bad, when: vx}]\n", "unsupported outputs.edge target"},
        {base_ctrl + "outputs:\n  edge: [{output: system.missing, when: vx}]\n", "unknown system action"},
        {base_ctrl + "outputs:\n  level: [{output: btn_1, when: ghost}]\n", "unknown control"},
        {base_ctrl + "outputs: {}\nsystem_mutexes:\n  m: {acquire: a}\n", "acquire and release"},
        {base_ctrl + "outputs: {}\nsystem:\n  a: [echo]\nsystem_mutexes:\n  m: {acquire: no_act, release: a}\n", "acquire references unknown"},
        {base_ctrl + "outputs: {}\nsystem:\n  a: [echo]\nsystem_mutexes:\n  m: {acquire: a, release: no_act}\n", "release references unknown"},
        {base_ctrl + "outputs: {}\nsystem_reset_motion_after: [no_act]\n", "unknown action"},
    };

    for (const auto &tc : cases) {
        expect_load_error(tc.yaml, tc.err);
    }
}

}  // namespace

int main()
{
    test_motion_commands_adapter_all_fields_and_slots();
    test_key_name_parsing();
    test_full_yaml_config_and_end_to_end_mapping();
    test_conflict_policies_edge_suppression_and_debug();
    test_invalid_yaml_configs_rejected();
    return 0;
}
