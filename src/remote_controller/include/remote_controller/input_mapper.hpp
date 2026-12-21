#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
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
    enum class ControlKind : uint8_t {
        kBool = 0,
        kAnalog = 1,
        kEnum = 2,
    };

    enum class MixKind : uint8_t {
        kDefault = 0,
        kSum = 1,
        kFirstActive = 2,
        kAll = 3,
    };

    enum class ConditionKind : uint8_t {
        kInvalid = 0,
        kAll = 1,
        kAny = 2,
        kNot = 3,
        kRawRange = 4,
        kPressed = 5,
        kReleased = 6,
        kEquals = 7,
        kRange = 8,
    };

    enum class ConflictPolicy : uint8_t {
        kLastWins = 0,
        kFirstWins = 1,
        kError = 2,
    };

    struct ControlValue {
        double analog = 0.0;
        bool pressed = false;
        std::string value;
        std::string debug_trace;
    };

    struct CompiledCondition {
        ConditionKind kind = ConditionKind::kInvalid;
        int target_id = -1;  // control_id or signal_id for kRawRange
        double min = 0.0;
        double max = 0.0;
        std::string value;
        std::vector<CompiledCondition> children;
    };

    struct CompiledInput {
        const ControlInputConfig *config = nullptr;
        int signal_id = -1;
        int curve_id = -1;
        CompiledCondition when;
    };

    struct CompiledControl {
        int control_id = -1;
        const ControlConfig *config = nullptr;
        ControlKind kind = ControlKind::kBool;
        MixKind mix = MixKind::kDefault;
        int curve_id = -1;
        bool has_value_rule = false;
        std::vector<CompiledInput> inputs;
    };

    struct CompiledBinding {
        const Binding *raw = nullptr;
        bool is_edge = false;
        bool is_button_slot = false;
        int btn_slot = 0;
        int btn_value = 0;
        CompiledCondition when;
    };

    struct CompiledAnalogOutput {
        const AnalogOutputConfig *config = nullptr;
        MixKind mix = MixKind::kDefault;
        bool is_height_des = false;
        std::vector<int> control_ids;
    };

    struct CompiledSourceRuntime {
        int signal_id = -1;
        int timeout_ms = 0;
        double failsafe = 0.0;
    };

    struct InputCandidate {
        const ControlInputConfig *config = nullptr;
        bool active = false;
        double analog = 0.0;
        bool boolean = false;
        std::string enumeration;
    };

    RemoteConfig config_;
    ConflictPolicy conflict_policy_ = ConflictPolicy::kLastWins;

    // Integer-indexed signal table (eliminates std::map string lookups on 100 Hz hot path):
    std::unordered_map<std::string, int> signal_id_by_name_;
    std::vector<std::string> signal_names_;
    std::vector<double> signal_values_;
    std::vector<uint8_t> signal_is_motion_;
    std::vector<uint8_t> signal_has_expiry_;
    std::vector<std::chrono::steady_clock::time_point> signal_expiries_;
    std::vector<int> active_expiry_ids_;
    std::vector<uint8_t> signal_has_update_time_;
    std::vector<std::chrono::steady_clock::time_point> signal_update_times_;
    std::vector<uint8_t> signal_timed_out_;

    // Integer-indexed curve, control, binding & output tables:
    std::unordered_map<std::string, int> curve_id_by_name_;
    std::vector<const CurveConfig *> curves_flat_;
    std::unordered_map<std::string, int> control_id_by_name_;
    std::vector<const ControlConfig *> control_configs_by_id_;
    std::vector<ControlValue> control_values_;
    std::vector<CompiledControl> control_eval_order_;
    std::vector<CompiledBinding> compiled_bindings_;
    std::vector<CompiledAnalogOutput> compiled_analog_outputs_;
    std::vector<CompiledSourceRuntime> compiled_source_runtime_;

    // Reusable scratch buffers to avoid heap allocations on 100 Hz evaluation:
    std::vector<InputCandidate> all_candidates_scratch_;
    std::vector<InputCandidate> active_candidates_scratch_;

    bool debug_enabled_ = false;
    std::vector<std::string> debug_messages_;
    bool input_edges_enabled_ = true;
    std::vector<bool> binding_active_;
    int output_slots_[kButtonSlotCount + 1] = {0};
    int edge_pulse_slots_[kButtonSlotCount + 1] = {0};
    int last_logged_output_slots_[kButtonSlotCount + 1] = {0};
    double height_filtered_ = kStandHeight;

    int ensure_signal_id(const std::string &source);
    int find_signal_id(const std::string &source) const;
    int find_curve_id(const std::string &curve_name) const;
    int find_control_id(const std::string &control_name) const;
    CompiledCondition compile_condition(const ConditionConfig &condition);
    void compile_control_order();
    void visit_control_order(
        int control_id,
        std::vector<uint8_t> &state);
    void visit_condition_dependencies(
        const ConditionConfig &condition,
        std::vector<uint8_t> &state);
    std::vector<std::string> refresh_bindings(bool emit_edges = true);
    void log_button_output_changes();
    void refresh_controls();
    void evaluate_control(const CompiledControl &compiled);
    InputCandidate evaluate_input(
        const CompiledControl &control,
        const CompiledInput &input,
        const ControlValue &previous) const;
    double read_source(const CompiledInput &input) const;
    std::string enum_from_raw(
        const ControlConfig &control,
        double raw,
        const std::string &previous) const;
    double apply_calibration(double value, const CalibrationConfig &calibration) const;
    double apply_piecewise(double value, const std::vector<CurvePoint> &points) const;
    double apply_curve_by_id(double value, int curve_id) const;
    double apply_expo(double value, double expo) const;
    bool condition_matches(const CompiledCondition &condition) const;
    void apply_slot_output(int slot, int value, int *slots, const char *err_kind);
    double read_analog_output(const CompiledAnalogOutput &output) const;
};

}  // namespace remote_controller
