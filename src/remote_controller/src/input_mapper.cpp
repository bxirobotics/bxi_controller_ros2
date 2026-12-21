#include "remote_controller/input_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include "remote_controller/motion_commands_adapter.hpp"

namespace remote_controller {
namespace {

bool is_axis_source(const std::string &source)
{
    return source.find(".axis.") != std::string::npos ||
           starts_with(source, "keyboard.axis.");
}

}  // namespace

InputMapper::InputMapper(RemoteConfig config)
    : config_(std::move(config)),
      binding_active_(config_.bindings.size(), false)
{
    compile_control_order();
    refresh_controls();
    refresh_bindings();
}

const RemoteConfig &InputMapper::config() const
{
    return config_;
}

int InputMapper::ensure_signal_id(const std::string &source)
{
    const auto it = signal_id_by_name_.find(source);
    if (it != signal_id_by_name_.end()) {
        return it->second;
    }
    const int id = static_cast<int>(signal_values_.size());
    signal_id_by_name_.emplace(source, id);
    signal_names_.push_back(source);
    signal_values_.push_back(0.0);
    signal_is_motion_.push_back(is_axis_source(source) ? 1 : 0);
    signal_has_expiry_.push_back(0);
    signal_expiries_.emplace_back();
    signal_has_update_time_.push_back(0);
    signal_update_times_.emplace_back();
    signal_timed_out_.push_back(0);
    return id;
}

int InputMapper::find_signal_id(const std::string &source) const
{
    const auto it = signal_id_by_name_.find(source);
    return it == signal_id_by_name_.end() ? -1 : it->second;
}

int InputMapper::find_curve_id(const std::string &curve_name) const
{
    if (curve_name.empty()) {
        return -1;
    }
    const auto it = curve_id_by_name_.find(curve_name);
    return it == curve_id_by_name_.end() ? -1 : it->second;
}

int InputMapper::find_control_id(const std::string &control_name) const
{
    const auto it = control_id_by_name_.find(control_name);
    return it == control_id_by_name_.end() ? -1 : it->second;
}

std::vector<std::string> InputMapper::set_signal(const std::string &source, double value)
{
    const int id = ensure_signal_id(source);
    const auto uidx = static_cast<std::size_t>(id);
    signal_values_[uidx] = value;
    signal_has_expiry_[uidx] = 0;
    signal_has_update_time_[uidx] = 1;
    signal_update_times_[uidx] = std::chrono::steady_clock::now();
    signal_timed_out_[uidx] = 0;
    return refresh_bindings();
}

std::vector<std::string> InputMapper::set_signals(
    const std::vector<std::pair<std::string, double>> &signals)
{
    if (signals.empty()) {
        return {};
    }

    const auto now = std::chrono::steady_clock::now();
    for (const auto &signal : signals) {
        const int id = ensure_signal_id(signal.first);
        const auto uidx = static_cast<std::size_t>(id);
        signal_values_[uidx] = signal.second;
        signal_has_expiry_[uidx] = 0;
        signal_has_update_time_[uidx] = 1;
        signal_update_times_[uidx] = now;
        signal_timed_out_[uidx] = 0;
    }
    return refresh_bindings();
}

void InputMapper::set_input_edges_enabled(bool enabled)
{
    input_edges_enabled_ = enabled;
    if (!enabled) {
        std::fill(edge_pulse_slots_, edge_pulse_slots_ + kButtonSlotCount + 1, 0);
    }
}

void InputMapper::set_debug_enabled(bool enabled)
{
    debug_enabled_ = enabled;
    debug_messages_.clear();
    std::fill(last_logged_output_slots_, last_logged_output_slots_ + kButtonSlotCount + 1, 0);
    if (!debug_enabled_) {
        return;
    }
    for (auto &control : control_values_) {
        control.debug_trace.clear();
    }
    refresh_controls();
}

std::vector<std::string> InputMapper::take_debug_messages()
{
    std::vector<std::string> messages;
    messages.swap(debug_messages_);
    return messages;
}

void InputMapper::touch_runtime_sources(const std::set<std::string> &sources)
{
    const auto now = std::chrono::steady_clock::now();
    for (const auto &rt : compiled_source_runtime_) {
        const auto uidx = static_cast<std::size_t>(rt.signal_id);
        if (sources.count(signal_names_[uidx]) > 0) {
            signal_has_update_time_[uidx] = 1;
            signal_update_times_[uidx] = now;
            signal_timed_out_[uidx] = 0;
        }
    }
}

void InputMapper::clear_signals(const std::set<std::string> &sources)
{
    if (sources.empty()) {
        return;
    }

    std::vector<uint8_t> cleared_ids(signal_values_.size(), 0);
    for (const auto &source : sources) {
        const int id = ensure_signal_id(source);
        const auto uidx = static_cast<std::size_t>(id);
        if (uidx >= cleared_ids.size()) {
            cleared_ids.resize(signal_values_.size(), 0);
        }
        cleared_ids[uidx] = 1;
        signal_values_[uidx] = 0.0;
        signal_has_expiry_[uidx] = 0;
        signal_has_update_time_[uidx] = 0;
        signal_timed_out_[uidx] = 0;
    }

    for (const auto &entry : control_eval_order_) {
        for (const auto &input : entry.inputs) {
            if (input.config->kind == ControlInputKind::kSource &&
                input.signal_id >= 0 &&
                static_cast<std::size_t>(input.signal_id) < cleared_ids.size() &&
                cleared_ids[static_cast<std::size_t>(input.signal_id)] != 0) {
                control_values_[static_cast<std::size_t>(entry.control_id)] = ControlValue();
                break;
            }
        }
    }

    refresh_bindings(false);
}

void InputMapper::reset_motion()
{
    for (std::size_t i = 0; i < signal_values_.size(); ++i) {
        if (signal_is_motion_[i] != 0) {
            signal_values_[i] = 0.0;
            signal_has_expiry_[i] = 0;
        }
    }
    for (auto &control : control_values_) {
        control.analog = 0.0;
    }
    std::fill(output_slots_, output_slots_ + kButtonSlotCount + 1, 0);
    std::fill(edge_pulse_slots_, edge_pulse_slots_ + kButtonSlotCount + 1, 0);
    height_filtered_ = kStandHeight;
    refresh_bindings();
}

std::vector<std::string> InputMapper::tick()
{
    const auto now = std::chrono::steady_clock::now();
    bool changed = false;

    for (std::size_t i = 0; i < active_expiry_ids_.size();) {
        const auto uidx = static_cast<std::size_t>(active_expiry_ids_[i]);
        if (signal_has_expiry_[uidx] == 0) {
            active_expiry_ids_[i] = active_expiry_ids_.back();
            active_expiry_ids_.pop_back();
            continue;
        }
        if (signal_expiries_[uidx] <= now) {
            signal_values_[uidx] = 0.0;
            signal_has_expiry_[uidx] = 0;
            active_expiry_ids_[i] = active_expiry_ids_.back();
            active_expiry_ids_.pop_back();
            changed = true;
            continue;
        }
        ++i;
    }

    for (const auto &rt : compiled_source_runtime_) {
        const auto uidx = static_cast<std::size_t>(rt.signal_id);
        if (rt.timeout_ms <= 0 || signal_timed_out_[uidx] != 0 || signal_has_update_time_[uidx] == 0) {
            continue;
        }
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - signal_update_times_[uidx]);
        if (age.count() >= rt.timeout_ms) {
            signal_values_[uidx] = rt.failsafe;
            signal_timed_out_[uidx] = 1;
            changed = true;
        }
    }

    if (!changed) {
        return {};
    }
    return refresh_bindings();
}

void InputMapper::fill_message(communication::msg::MotionCommands &message)
{
    refresh_controls();

    bool height_written = false;
    for (const auto &output : compiled_analog_outputs_) {
        const double value = read_analog_output(output);
        if (set_motion_command_field(message, output.config->field, value) && output.is_height_des) {
            height_written = true;
        }
    }

    for (int slot = 1; slot <= kButtonSlotCount; ++slot) {
        const int value = edge_pulse_slots_[slot] != 0 ? edge_pulse_slots_[slot] : output_slots_[slot];
        set_motion_command_button_slot(message, slot, value);
        edge_pulse_slots_[slot] = 0;
    }
    log_button_output_changes();

    if (!height_written) {
        height_filtered_ = height_filtered_ * 0.9 + kStandHeight * 0.1;
        message.height_des = static_cast<float>(height_filtered_);
    }
}

std::vector<std::string> InputMapper::refresh_bindings(bool emit_edges)
{
    refresh_controls();
    std::fill(output_slots_, output_slots_ + kButtonSlotCount + 1, 0);

    std::vector<std::string> edge_outputs;
    for (std::size_t index = 0; index < compiled_bindings_.size(); ++index) {
        const CompiledBinding &binding = compiled_bindings_[index];
        const bool active = condition_matches(binding.when);

        if (binding.is_edge) {
            if (emit_edges && input_edges_enabled_ && active && !binding_active_[index]) {
                if (binding.is_button_slot) {
                    apply_slot_output(
                        binding.btn_slot, binding.btn_value, edge_pulse_slots_, "edge pulse");
                } else {
                    edge_outputs.push_back(binding.raw->output);
                }
            }
        } else if (active && binding.is_button_slot) {
            apply_slot_output(
                binding.btn_slot, binding.btn_value, output_slots_, "level");
        }

        binding_active_[index] = active;
    }
    log_button_output_changes();

    return edge_outputs;
}

void InputMapper::log_button_output_changes()
{
    if (!debug_enabled_) {
        return;
    }

    bool changed = false;
    for (int slot = 1; slot <= kButtonSlotCount; ++slot) {
        const int value = edge_pulse_slots_[slot] != 0 ? edge_pulse_slots_[slot] : output_slots_[slot];
        if (value != last_logged_output_slots_[slot]) {
            changed = true;
            break;
        }
    }
    if (!changed) {
        return;
    }

    std::string line = "遥控按键输出变更";
    for (int slot = 1; slot <= kButtonSlotCount; ++slot) {
        const int value = edge_pulse_slots_[slot] != 0 ? edge_pulse_slots_[slot] : output_slots_[slot];
        if (value == last_logged_output_slots_[slot]) {
            continue;
        }
        line += " btn_" + std::to_string(slot) +
                "=" + std::to_string(last_logged_output_slots_[slot]) +
                "->" + std::to_string(value);
        last_logged_output_slots_[slot] = value;
    }
    debug_messages_.push_back(std::move(line));
}

InputMapper::CompiledCondition InputMapper::compile_condition(const ConditionConfig &condition)
{
    CompiledCondition out;
    out.min = condition.min;
    out.max = condition.max;
    out.value = condition.value;

    if (condition.kind == "all") {
        out.kind = ConditionKind::kAll;
    } else if (condition.kind == "any") {
        out.kind = ConditionKind::kAny;
    } else if (condition.kind == "not") {
        out.kind = ConditionKind::kNot;
    } else if (condition.kind == "raw_range") {
        out.kind = ConditionKind::kRawRange;
        out.target_id = ensure_signal_id(condition.source);
    } else if (condition.kind == "pressed") {
        out.kind = ConditionKind::kPressed;
        out.target_id = find_control_id(condition.control);
    } else if (condition.kind == "released") {
        out.kind = ConditionKind::kReleased;
        out.target_id = find_control_id(condition.control);
    } else if (condition.kind == "equals") {
        out.kind = ConditionKind::kEquals;
        out.target_id = find_control_id(condition.control);
    } else if (condition.kind == "range") {
        out.kind = ConditionKind::kRange;
        out.target_id = find_control_id(condition.control);
    } else {
        out.kind = ConditionKind::kInvalid;
    }

    out.children.reserve(condition.children.size());
    for (const auto &child : condition.children) {
        out.children.push_back(compile_condition(child));
    }
    return out;
}

void InputMapper::compile_control_order()
{
    if (config_.output_conflict_policy == "first_wins") {
        conflict_policy_ = ConflictPolicy::kFirstWins;
    } else if (config_.output_conflict_policy == "error") {
        conflict_policy_ = ConflictPolicy::kError;
    } else {
        conflict_policy_ = ConflictPolicy::kLastWins;
    }

    curve_id_by_name_.clear();
    curves_flat_.clear();
    curves_flat_.reserve(config_.curves.size());
    for (const auto &item : config_.curves) {
        const int cid = static_cast<int>(curves_flat_.size());
        curve_id_by_name_.emplace(item.first, cid);
        curves_flat_.push_back(&item.second);
    }

    control_id_by_name_.clear();
    control_configs_by_id_.clear();
    control_values_.assign(config_.controls.size(), ControlValue{});
    control_configs_by_id_.reserve(config_.controls.size());
    for (std::size_t i = 0; i < config_.controls.size(); ++i) {
        control_id_by_name_.emplace(config_.controls[i].name, static_cast<int>(i));
        control_configs_by_id_.push_back(&config_.controls[i]);
    }

    // Pre-register keyboard & source_runtime signals:
    const int kvx = ensure_signal_id(config_.keyboard.vx_source);
    const int kvy = ensure_signal_id(config_.keyboard.vy_source);
    const int kyaw = ensure_signal_id(config_.keyboard.yaw_source);
    signal_is_motion_[static_cast<std::size_t>(kvx)] = 1;
    signal_is_motion_[static_cast<std::size_t>(kvy)] = 1;
    signal_is_motion_[static_cast<std::size_t>(kyaw)] = 1;

    compiled_source_runtime_.clear();
    compiled_source_runtime_.reserve(config_.source_runtime.size());
    for (const auto &item : config_.source_runtime) {
        const SourceRuntimeConfig &rt = item.second;
        compiled_source_runtime_.push_back(
            {ensure_signal_id(rt.source), rt.timeout_ms, rt.failsafe});
    }

    control_eval_order_.clear();
    control_eval_order_.reserve(config_.controls.size());
    // 0 = unvisited, 1 = visiting, 2 = visited
    std::vector<uint8_t> visit_state(config_.controls.size(), 0);
    for (std::size_t i = 0; i < config_.controls.size(); ++i) {
        visit_control_order(static_cast<int>(i), visit_state);
    }

    compiled_bindings_.clear();
    compiled_bindings_.reserve(config_.bindings.size());
    for (const auto &binding : config_.bindings) {
        CompiledBinding cb;
        cb.raw = &binding;
        cb.is_edge = (binding.mode == "edge");
        cb.is_button_slot = parse_button_output_spec(binding.output, cb.btn_slot, cb.btn_value);
        cb.when = compile_condition(binding.when);
        compiled_bindings_.push_back(std::move(cb));
    }

    auto parse_mix = [](const std::string &mix) -> MixKind {
        if (mix == "sum") return MixKind::kSum;
        if (mix == "first_active") return MixKind::kFirstActive;
        if (mix == "all") return MixKind::kAll;
        return MixKind::kDefault;
    };

    compiled_analog_outputs_.clear();
    compiled_analog_outputs_.reserve(config_.analog_outputs.size());
    for (const auto &output : config_.analog_outputs) {
        CompiledAnalogOutput co;
        co.config = &output;
        co.mix = parse_mix(output.mix);
        co.is_height_des = (output.field == "height_des");
        co.control_ids.reserve(output.controls.size());
        for (const auto &ctrl_name : output.controls) {
            const int cid = find_control_id(ctrl_name);
            if (cid >= 0) {
                co.control_ids.push_back(cid);
                const ControlConfig *ccfg = control_configs_by_id_[static_cast<std::size_t>(cid)];
                for (const auto &inp : ccfg->inputs) {
                    if (inp.kind == ControlInputKind::kSource) {
                        const int sid = ensure_signal_id(inp.source.source);
                        signal_is_motion_[static_cast<std::size_t>(sid)] = 1;
                    }
                }
            }
        }
        compiled_analog_outputs_.push_back(std::move(co));
    }
}

void InputMapper::visit_control_order(
    int control_id,
    std::vector<uint8_t> &state)
{
    if (control_id < 0 || static_cast<std::size_t>(control_id) >= state.size()) {
        return;
    }
    const auto uidx = static_cast<std::size_t>(control_id);
    if (state[uidx] == 2) {
        return;
    }
    const ControlConfig *config = control_configs_by_id_[uidx];
    if (state[uidx] == 1) {
        throw std::runtime_error("control condition cycle detected at: " + config->name);
    }

    state[uidx] = 1;
    bool has_value_rule = false;
    for (const auto &input : config->inputs) {
        if (input.kind != ControlInputKind::kSource) {
            has_value_rule = true;
        }
        if (input.kind == ControlInputKind::kConditionalValue) {
            visit_condition_dependencies(input.when, state);
        }
    }
    state[uidx] = 2;

    CompiledControl cc;
    cc.control_id = control_id;
    cc.config = config;
    if (config->type == "analog") {
        cc.kind = ControlKind::kAnalog;
    } else if (config->type == "enum") {
        cc.kind = ControlKind::kEnum;
    } else {
        cc.kind = ControlKind::kBool;
    }
    if (config->mix == "sum") {
        cc.mix = MixKind::kSum;
    } else if (config->mix == "first_active") {
        cc.mix = MixKind::kFirstActive;
    } else if (config->mix == "all") {
        cc.mix = MixKind::kAll;
    } else {
        cc.mix = MixKind::kDefault;
    }
    cc.curve_id = find_curve_id(config->curve);
    cc.has_value_rule = has_value_rule;
    cc.inputs.reserve(config->inputs.size());
    for (const auto &inp : config->inputs) {
        CompiledInput ci;
        ci.config = &inp;
        if (inp.kind == ControlInputKind::kSource) {
            ci.signal_id = ensure_signal_id(inp.source.source);
            ci.curve_id = find_curve_id(inp.source.curve);
        } else if (inp.kind == ControlInputKind::kConditionalValue) {
            ci.when = compile_condition(inp.when);
        }
        cc.inputs.push_back(std::move(ci));
    }
    if (all_candidates_scratch_.capacity() < cc.inputs.size()) {
        all_candidates_scratch_.reserve(cc.inputs.size());
        active_candidates_scratch_.reserve(cc.inputs.size());
    }
    control_eval_order_.push_back(std::move(cc));
}

void InputMapper::visit_condition_dependencies(
    const ConditionConfig &condition,
    std::vector<uint8_t> &state)
{
    if (condition.kind == "pressed" || condition.kind == "released" ||
        condition.kind == "equals" || condition.kind == "range") {
        visit_control_order(find_control_id(condition.control), state);
    }
    for (const auto &child : condition.children) {
        visit_condition_dependencies(child, state);
    }
}

void InputMapper::refresh_controls()
{
    for (const auto &entry : control_eval_order_) {
        evaluate_control(entry);
    }
}

void InputMapper::evaluate_control(const CompiledControl &compiled)
{
    const ControlConfig &control = *compiled.config;
    ControlValue &slot_val = control_values_[static_cast<std::size_t>(compiled.control_id)];
    const double prev_analog = slot_val.analog;
    const bool prev_pressed = slot_val.pressed;

    all_candidates_scratch_.clear();
    active_candidates_scratch_.clear();
    int selected_priority = std::numeric_limits<int>::min();
    for (const auto &input : compiled.inputs) {
        all_candidates_scratch_.push_back(evaluate_input(compiled, input, slot_val));
        const InputCandidate &stored = all_candidates_scratch_.back();
        if (stored.active && input.config->priority > selected_priority) {
            selected_priority = input.config->priority;
        }
    }
    if (selected_priority != std::numeric_limits<int>::min()) {
        for (const auto &candidate : all_candidates_scratch_) {
            if (candidate.config->priority != selected_priority) {
                continue;
            }
            if (candidate.active ||
                (compiled.kind == ControlKind::kBool && compiled.mix == MixKind::kAll &&
                 candidate.config->kind == ControlInputKind::kSource)) {
                active_candidates_scratch_.push_back(candidate);
            }
        }
    }

    const bool emit_debug = debug_enabled_ && compiled.has_value_rule;
    std::ostringstream trace;
    if (emit_debug) {
        trace << control.name << " priority=";
        if (active_candidates_scratch_.empty()) {
            trace << "default";
        } else {
            trace << selected_priority;
        }
        trace << " active=[";
        for (std::size_t index = 0; index < active_candidates_scratch_.size(); ++index) {
            if (index > 0) {
                trace << ", ";
            }
            trace << active_candidates_scratch_[index].config->name << "=";
            if (compiled.kind == ControlKind::kAnalog) {
                trace << active_candidates_scratch_[index].analog;
            } else if (compiled.kind == ControlKind::kBool) {
                trace << (active_candidates_scratch_[index].boolean ? "true" : "false");
            } else {
                trace << active_candidates_scratch_[index].enumeration;
            }
        }
        trace << "] ";
    }

    auto commit_debug = [&](const std::string &new_trace) {
        if (slot_val.debug_trace != new_trace) {
            slot_val.debug_trace = new_trace;
            debug_messages_.push_back("控制规则调试 " + slot_val.debug_trace);
        }
    };

    if (compiled.kind == ControlKind::kAnalog) {
        double analog = control.default_analog;
        if (!active_candidates_scratch_.empty()) {
            analog = 0.0;
            if (compiled.mix == MixKind::kSum) {
                for (const auto &candidate : active_candidates_scratch_) {
                    analog += candidate.analog;
                }
            } else if (compiled.mix == MixKind::kFirstActive) {
                analog = active_candidates_scratch_.front().analog;
            } else {
                for (const auto &candidate : active_candidates_scratch_) {
                    if (std::fabs(candidate.analog) > std::fabs(analog)) {
                        analog = candidate.analog;
                    }
                }
            }
        }
        if (control.invert) {
            analog = -analog;
        }
        analog = apply_curve_by_id(analog, compiled.curve_id);
        analog = apply_expo(analog, control.expo);
        if (std::fabs(analog) <= control.deadzone) {
            analog = 0.0;
        }
        analog = std::max(control.min_value, std::min(control.max_value, analog));
        double filtered = analog * control.alpha + prev_analog * (1.0 - control.alpha);
        if (analog == 0.0 && std::fabs(filtered) <= control.deadzone) {
            filtered = 0.0;
        }
        slot_val.analog = filtered;
        slot_val.pressed = std::fabs(filtered) > 0.0;
        if (emit_debug) {
            trace << "value=" << slot_val.analog;
            commit_debug(trace.str());
        }
        return;
    }

    if (compiled.kind == ControlKind::kEnum) {
        if (!active_candidates_scratch_.empty()) {
            slot_val.value = active_candidates_scratch_.front().enumeration;
            slot_val.analog = active_candidates_scratch_.front().analog;
        } else {
            slot_val.value = control.default_enum;
            slot_val.analog = 0.0;
        }
        slot_val.pressed = !active_candidates_scratch_.empty() && slot_val.value != control.default_enum;
        if (emit_debug) {
            trace << "value=" << slot_val.value;
            commit_debug(trace.str());
        }
        return;
    }

    (void)prev_pressed;
    bool pressed = control.default_bool;
    if (!active_candidates_scratch_.empty()) {
        if (compiled.mix == MixKind::kAll) {
            pressed = true;
            for (const auto &candidate : active_candidates_scratch_) {
                pressed = pressed && candidate.boolean;
            }
        } else if (compiled.mix == MixKind::kFirstActive) {
            pressed = active_candidates_scratch_.front().boolean;
        } else {
            pressed = false;
            for (const auto &candidate : active_candidates_scratch_) {
                pressed = pressed || candidate.boolean;
            }
        }
    }
    slot_val.pressed = pressed;
    slot_val.analog = pressed ? 1.0 : 0.0;
    slot_val.value = pressed ? "true" : "false";
    if (emit_debug) {
        trace << "value=" << slot_val.value;
        commit_debug(trace.str());
    }
}

InputMapper::InputCandidate InputMapper::evaluate_input(
    const CompiledControl &control,
    const CompiledInput &input,
    const ControlValue &previous) const
{
    const ControlInputConfig &icfg = *input.config;
    const ControlConfig &ccfg = *control.config;
    InputCandidate candidate;
    candidate.config = &icfg;
    if (icfg.kind == ControlInputKind::kSource) {
        candidate.analog = read_source(input);
        candidate.active = std::fabs(candidate.analog) > 0.0;
        if (control.kind == ControlKind::kBool) {
            const double threshold = previous.pressed ?
                ccfg.threshold - ccfg.hysteresis :
                ccfg.threshold + ccfg.hysteresis;
            candidate.boolean = candidate.analog >= threshold;
        } else if (control.kind == ControlKind::kEnum) {
            candidate.enumeration = enum_from_raw(ccfg, candidate.analog, previous.value);
        }
        return candidate;
    }

    candidate.active = icfg.kind == ControlInputKind::kConstantValue ||
        condition_matches(input.when);
    if (control.kind == ControlKind::kAnalog) {
        candidate.analog = icfg.analog_value;
    } else if (control.kind == ControlKind::kBool) {
        candidate.boolean = icfg.bool_value;
    } else {
        candidate.enumeration = icfg.enum_value;
    }
    return candidate;
}

double InputMapper::read_source(const CompiledInput &input) const
{
    const SignalSourceConfig &source = input.config->source;
    double value = (input.signal_id >= 0 &&
                    static_cast<std::size_t>(input.signal_id) < signal_values_.size())
        ? signal_values_[static_cast<std::size_t>(input.signal_id)]
        : 0.0;
    value = value * source.direction * source.scale + source.offset;
    value = apply_curve_by_id(value, input.curve_id);
    if (std::fabs(value) <= source.deadzone) {
        value = 0.0;
    }
    return apply_expo(value, source.expo);
}

std::string InputMapper::enum_from_raw(
    const ControlConfig &control,
    double raw,
    const std::string &previous) const
{
    for (const auto &position : control.positions) {
        if (position.value == previous &&
            raw >= position.min - control.hysteresis &&
            raw <= position.max + control.hysteresis) {
            return position.value;
        }
    }
    for (const auto &position : control.positions) {
        if (raw >= position.min && raw <= position.max) {
            return position.value;
        }
    }
    return control.default_enum;
}

double InputMapper::apply_expo(double value, double expo) const
{
    if (expo <= 0.0) {
        return value;
    }
    if (expo > 1.0) {
        expo = 1.0;
    }
    const double curved = value * value * value;
    return value * (1.0 - expo) + curved * expo;
}

double InputMapper::apply_calibration(double value, const CalibrationConfig &calibration) const
{
    if (!calibration.enabled) {
        return value;
    }

    if (calibration.clamp) {
        value = std::max(calibration.input_min, std::min(calibration.input_max, value));
    }

    if (value <= calibration.input_center) {
        const double span = calibration.input_center - calibration.input_min;
        if (span <= 0.0) {
            return calibration.output_center;
        }
        const double t = (value - calibration.input_min) / span;
        return calibration.output_min + (calibration.output_center - calibration.output_min) * t;
    }

    const double span = calibration.input_max - calibration.input_center;
    if (span <= 0.0) {
        return calibration.output_center;
    }
    const double t = (value - calibration.input_center) / span;
    return calibration.output_center + (calibration.output_max - calibration.output_center) * t;
}

double InputMapper::apply_piecewise(double value, const std::vector<CurvePoint> &points) const
{
    if (points.empty()) {
        return value;
    }
    if (value <= points.front().input) {
        return points.front().output;
    }
    if (value >= points.back().input) {
        return points.back().output;
    }

    for (std::size_t index = 1; index < points.size(); ++index) {
        const CurvePoint &right = points[index];
        if (value > right.input) {
            continue;
        }
        const CurvePoint &left = points[index - 1];
        const double span = right.input - left.input;
        if (span <= 0.0) {
            return right.output;
        }
        const double t = (value - left.input) / span;
        return left.output + (right.output - left.output) * t;
    }
    return value;
}

double InputMapper::apply_curve_by_id(double value, int curve_id) const
{
    if (curve_id < 0 || static_cast<std::size_t>(curve_id) >= curves_flat_.size()) {
        return value;
    }
    const CurveConfig &curve = *curves_flat_[static_cast<std::size_t>(curve_id)];
    value = apply_calibration(value, curve.calibration);
    if (std::fabs(value) <= curve.deadzone) {
        value = 0.0;
    }
    if (curve.type == "piecewise") {
        value = apply_piecewise(value, curve.points);
    } else {
        value = apply_expo(value, curve.expo);
    }
    return std::max(curve.min_value, std::min(curve.max_value, value));
}

bool InputMapper::condition_matches(const CompiledCondition &condition) const
{
    switch (condition.kind) {
    case ConditionKind::kAll:
        for (const auto &child : condition.children) {
            if (!condition_matches(child)) {
                return false;
            }
        }
        return true;

    case ConditionKind::kAny:
        for (const auto &child : condition.children) {
            if (condition_matches(child)) {
                return true;
            }
        }
        return false;

    case ConditionKind::kNot:
        return condition.children.size() == 1 && !condition_matches(condition.children.front());

    case ConditionKind::kRawRange: {
        const double val =
            (condition.target_id >= 0 &&
             static_cast<std::size_t>(condition.target_id) < signal_values_.size())
                ? signal_values_[static_cast<std::size_t>(condition.target_id)]
                : 0.0;
        return val >= condition.min && val <= condition.max;
    }

    case ConditionKind::kPressed:
    case ConditionKind::kReleased:
    case ConditionKind::kEquals:
    case ConditionKind::kRange: {
        static const ControlValue kEmptyControlValue;
        const ControlValue &cv =
            (condition.target_id >= 0 &&
             static_cast<std::size_t>(condition.target_id) < control_values_.size())
                ? control_values_[static_cast<std::size_t>(condition.target_id)]
                : kEmptyControlValue;
        if (condition.kind == ConditionKind::kPressed) return cv.pressed;
        if (condition.kind == ConditionKind::kReleased) return !cv.pressed;
        if (condition.kind == ConditionKind::kEquals) return cv.value == condition.value;
        return cv.analog >= condition.min && cv.analog <= condition.max;
    }

    case ConditionKind::kInvalid:
        return false;
    }
    return false;
}

void InputMapper::apply_slot_output(int slot, int value, int *slots, const char *err_kind)
{
    if (slot < 1 || slot > kButtonSlotCount) {
        return;
    }
    if (slots[slot] != 0 && slots[slot] != value) {
        if (conflict_policy_ == ConflictPolicy::kFirstWins) {
            return;
        }
        if (conflict_policy_ == ConflictPolicy::kError) {
            throw std::runtime_error(
                std::string("conflicting ") + err_kind + " outputs for btn_" + std::to_string(slot));
        }
    }
    slots[slot] = value;
}

double InputMapper::read_analog_output(const CompiledAnalogOutput &output) const
{
    double value = 0.0;
    if (output.mix == MixKind::kSum) {
        for (int cid : output.control_ids) {
            value += control_values_[static_cast<std::size_t>(cid)].analog;
        }
    } else if (output.mix == MixKind::kFirstActive) {
        for (int cid : output.control_ids) {
            value = control_values_[static_cast<std::size_t>(cid)].analog;
            if (std::fabs(value) > 0.0) {
                break;
            }
        }
    } else {
        for (int cid : output.control_ids) {
            const double candidate = control_values_[static_cast<std::size_t>(cid)].analog;
            if (std::fabs(candidate) > std::fabs(value)) {
                value = candidate;
            }
        }
    }

    value = value * output.config->scale + output.config->offset;
    return std::max(output.config->min_value, std::min(output.config->max_value, value));
}

}  // namespace remote_controller
