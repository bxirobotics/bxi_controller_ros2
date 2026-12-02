#pragma once

#include <chrono>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <communication/msg/motion_commands.hpp>

#include "remote_controller/config.hpp"

namespace remote_controller {

class InputMapper {
public:
    explicit InputMapper(RemoteConfig config);

    const RemoteConfig &config() const;

    std::vector<std::string> set_signal(const std::string &source, double value);
    // Atomically applies one coherent device frame and evaluates bindings once.
    // Protocol drivers should use this instead of calling set_signal repeatedly.
    std::vector<std::string> set_signals(
        const std::vector<std::pair<std::string, double>> &signals);
    void touch_runtime_sources(const std::set<std::string> &sources);
    void clear_signals(const std::set<std::string> &sources);
    void set_input_edges_enabled(bool enabled);
    void set_debug_enabled(bool enabled);
    std::vector<std::string> take_debug_messages();
    void reset_motion();
    std::vector<std::string> tick();

    void fill_message(communication::msg::MotionCommands &message);

private:
    struct ControlValue {
        double analog = 0.0;
        bool pressed = false;
        std::string value;
        std::string debug_trace;
    };

    struct CompiledControl {
        const ControlConfig *config = nullptr;
        bool has_value_rule = false;
    };

    struct InputCandidate {
        const ControlInputConfig *config = nullptr;
        bool active = false;
        double analog = 0.0;
        bool boolean = false;
        std::string enumeration;
    };

    RemoteConfig config_;
    std::map<std::string, const ControlConfig *> control_configs_by_name_;
    std::vector<CompiledControl> control_eval_order_;
    std::map<std::string, double> signals_;
    std::map<std::string, ControlValue> controls_;
    std::map<std::string, std::chrono::steady_clock::time_point> signal_expiry_;
    std::map<std::string, std::chrono::steady_clock::time_point> signal_update_time_;
    std::set<std::string> timed_out_sources_;
    bool debug_enabled_ = false;
    std::vector<std::string> debug_messages_;
    bool input_edges_enabled_ = true;
    std::vector<bool> binding_active_;
    int output_slots_[kButtonSlotCount + 1] = {0};
    int edge_pulse_slots_[kButtonSlotCount + 1] = {0};
    int last_logged_output_slots_[kButtonSlotCount + 1] = {0};
    double height_filtered_ = kStandHeight;

    void compile_control_order();
    void visit_control_order(
        const std::string &control,
        std::set<std::string> &visiting,
        std::set<std::string> &visited);
    void visit_condition_dependencies(
        const ConditionConfig &condition,
        std::set<std::string> &visiting,
        std::set<std::string> &visited);
    std::vector<std::string> refresh_bindings(bool emit_edges = true);
    void log_button_output_changes();
    void refresh_controls();
    const ControlConfig *find_control_config(const std::string &control) const;
    ControlValue evaluate_control(const ControlConfig &control, bool has_value_rule);
    InputCandidate evaluate_input(
        const ControlConfig &control,
        const ControlInputConfig &input,
        const ControlValue &previous) const;
    double read_source(const SignalSourceConfig &source) const;
    std::string enum_from_raw(
        const ControlConfig &control,
        double raw,
        const std::string &previous) const;
    double apply_calibration(double value, const CalibrationConfig &calibration) const;
    double apply_piecewise(double value, const std::vector<CurvePoint> &points) const;
    double apply_curve(double value, const std::string &curve_name) const;
    double apply_expo(double value, double expo) const;
    bool conditions_match(const Binding &binding) const;
    bool condition_matches(const ConditionConfig &condition) const;
    void record_debug_trace(const std::string &control, ControlValue &value);
    bool apply_level_output(const std::string &output);
    bool apply_edge_pulse_output(const std::string &output);
    bool parse_button_output(const std::string &output, int &slot, int &value) const;
    double read_analog_output(const AnalogOutputConfig &output) const;
    double read_analog_control(const std::string &control) const;
};

}  // namespace remote_controller
