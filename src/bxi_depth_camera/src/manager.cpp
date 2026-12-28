#include "bxi_depth_camera/manager.hpp"

#include <algorithm>
#include <cmath>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace bxi_depth_camera
{
namespace
{

const std::map<std::string, rclcpp::ParameterValue> &config_defaults()
{
    static const std::map<std::string, rclcpp::ParameterValue> values = {
        { "camera_namespace", rclcpp::ParameterValue("hardware") },
        { "device_timeout_sec", rclcpp::ParameterValue(3.0) },
        { "enable_depth", rclcpp::ParameterValue(true) },
        { "enable_color", rclcpp::ParameterValue(true) },
        { "enable_infra1", rclcpp::ParameterValue(false) },
        { "enable_infra2", rclcpp::ParameterValue(false) },
        { "enable_gyro", rclcpp::ParameterValue(false) },
        { "enable_accel", rclcpp::ParameterValue(false) },
        { "enable_sync", rclcpp::ParameterValue(false) },
        { "enable_rgbd", rclcpp::ParameterValue(false) },
        { "imu_sync_method", rclcpp::ParameterValue("NONE") },
        { "align_depth.enable", rclcpp::ParameterValue(false) },
        { "pointcloud.enable", rclcpp::ParameterValue(false) },
        { "pointcloud.ordered_pc", rclcpp::ParameterValue(false) },
        { "pointcloud.allow_no_texture_points", rclcpp::ParameterValue(false) },
        { "pointcloud.max_fps", rclcpp::ParameterValue(10.0) },
        { "depth_module.depth_profile", rclcpp::ParameterValue("0,0,0") },
        { "depth_module.rectification.enable", rclcpp::ParameterValue(false) },
        { "rgb_camera.color_profile", rclcpp::ParameterValue("0,0,0") },
        { "rgb_camera.rectification.enable", rclcpp::ParameterValue(false) },
        { "infra1.rectification.enable", rclcpp::ParameterValue(false) },
        { "infra2.rectification.enable", rclcpp::ParameterValue(false) },
        { "depth_qos", rclcpp::ParameterValue("SYSTEM_DEFAULT") },
        { "depth_info_qos", rclcpp::ParameterValue("DEFAULT") },
        { "color_qos", rclcpp::ParameterValue("SYSTEM_DEFAULT") },
        { "color_info_qos", rclcpp::ParameterValue("DEFAULT") },
        { "infra1_qos", rclcpp::ParameterValue("SYSTEM_DEFAULT") },
        { "infra1_info_qos", rclcpp::ParameterValue("DEFAULT") },
        { "infra2_qos", rclcpp::ParameterValue("SYSTEM_DEFAULT") },
        { "infra2_info_qos", rclcpp::ParameterValue("DEFAULT") },
        { "gyro_qos", rclcpp::ParameterValue("SENSOR_DATA") },
        { "accel_qos", rclcpp::ParameterValue("SENSOR_DATA") },
        { "pointcloud.pointcloud_qos", rclcpp::ParameterValue("DEFAULT") },
        { "rgbd_qos", rclcpp::ParameterValue("SYSTEM_DEFAULT") },
        { "linear_accel_cov", rclcpp::ParameterValue(0.01) },
        { "angular_velocity_cov", rclcpp::ParameterValue(0.01) },
        { "rgb_camera.enable_auto_exposure", rclcpp::ParameterValue(true) },
        { "rgb_camera.exposure", rclcpp::ParameterValue(-1.0) },
        { "rgb_camera.gain", rclcpp::ParameterValue(-1.0) },
        { "depth_module.enable_auto_exposure", rclcpp::ParameterValue(true) },
        { "depth_module.exposure", rclcpp::ParameterValue(-1.0) },
        { "depth_module.gain", rclcpp::ParameterValue(-1.0) },
        { "auto_exposure_roi.left", rclcpp::ParameterValue(-1) },
        { "auto_exposure_roi.top", rclcpp::ParameterValue(-1) },
        { "auto_exposure_roi.right", rclcpp::ParameterValue(-1) },
        { "auto_exposure_roi.bottom", rclcpp::ParameterValue(-1) },
        { "decimation_filter.enable", rclcpp::ParameterValue(false) },
        { "decimation_filter.filter_magnitude", rclcpp::ParameterValue(1) },
        { "spatial_filter.enable", rclcpp::ParameterValue(true) },
        { "spatial_filter.filter_smooth_alpha", rclcpp::ParameterValue(0.45) },
        { "spatial_filter.filter_smooth_delta", rclcpp::ParameterValue(20.0) },
        { "spatial_filter.holes_fill", rclcpp::ParameterValue(2) },
        { "temporal_filter.enable", rclcpp::ParameterValue(true) },
        { "temporal_filter.filter_smooth_alpha", rclcpp::ParameterValue(0.45) },
        { "temporal_filter.filter_smooth_delta", rclcpp::ParameterValue(20.0) },
        { "temporal_filter.holes_fill", rclcpp::ParameterValue(4) },
        { "hole_filling_filter.enable", rclcpp::ParameterValue(true) },
        { "hole_filling_filter.holes_fill", rclcpp::ParameterValue(1) },
        { "second_hole_filling_filter.enable", rclcpp::ParameterValue(true) },
        { "second_hole_filling_filter.holes_fill", rclcpp::ParameterValue(2) },
        { "threshold_filter.enable", rclcpp::ParameterValue(false) },
        { "threshold_filter.min_distance", rclcpp::ParameterValue(-1.0) },
        { "threshold_filter.max_distance", rclcpp::ParameterValue(-1.0) },
        { "orbbec.enable_sdk_filters", rclcpp::ParameterValue(true) },
        { "orbbec.fallback_hfov", rclcpp::ParameterValue(90.0) },
        { "orbbec.fallback_vfov", rclcpp::ParameterValue(65.0) },
    };
    return values;
}

const std::map<std::string, rclcpp::ParameterValue> &manager_defaults()
{
    static const std::map<std::string, rclcpp::ParameterValue> values = {
        { "discovery_interval_sec", rclcpp::ParameterValue(1.0) },
        { "retry_interval_sec", rclcpp::ParameterValue(2.0) },
        { "halt_on_error", rclcpp::ParameterValue(true) },
    };
    return values;
}

std::string json_escape(const std::string &input)
{
    std::string out;
    out.reserve(input.size() + 8);
    for (unsigned char ch : input) {
        switch (ch) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (ch < 0x20) {
                out += ' ';
            } else {
                out.push_back(static_cast<char>(ch));
            }
            break;
        }
    }
    return out;
}

double number(const rclcpp::Parameter &parameter)
{
    if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        return parameter.as_double();
    }
    if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        return static_cast<double>(parameter.as_int());
    }
    throw std::invalid_argument(parameter.get_name() + " must be a number");
}

double positive(const rclcpp::Parameter &parameter)
{
    const double value = number(parameter);
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(parameter.get_name() +
                                    " must be greater than zero");
    }
    return value;
}

int bounded_integer(const rclcpp::Parameter &parameter, int minimum,
                    int maximum)
{
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        throw std::invalid_argument(parameter.get_name() +
                                    " must be an integer");
    }
    const auto value = parameter.as_int();
    if (value < minimum || value > maximum) {
        throw std::invalid_argument(parameter.get_name() +
                                    " is outside the supported range");
    }
    return static_cast<int>(value);
}

bool boolean(const rclcpp::Parameter &parameter)
{
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        throw std::invalid_argument(parameter.get_name() +
                                    " must be a boolean");
    }
    return parameter.as_bool();
}

std::string text(const rclcpp::Parameter &parameter)
{
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        throw std::invalid_argument(parameter.get_name() + " must be a string");
    }
    return parameter.as_string();
}

} // namespace

CameraManager::CameraManager(const rclcpp::NodeOptions &options)
    : rclcpp::Node("depth_camera_manager",
                   rclcpp::NodeOptions(options)
                       .allow_undeclared_parameters(true)
                       .automatically_declare_parameters_from_overrides(true))
{
    declare_defaults();
    const auto root_cfg = read_config();
    root_cfg.validate();
    serial_mappings();
    auto status_qos = rclcpp::QoS(1).reliable().transient_local();
    const std::string status_topic =
        "/" + root_cfg.camera_namespace + "/camera_status";
    status_pub_ =
        create_publisher<std_msgs::msg::String>(status_topic, status_qos);
    parameter_callback_ = add_on_set_parameters_callback(
        std::bind(&CameraManager::on_parameters, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::milliseconds(100),
                               std::bind(&CameraManager::reconcile, this));
    publish_status();
    RCLCPP_INFO(
        get_logger(),
        "[RL] 深度相机管理器启动完成 providers=RealSense:librealsense2,Orbbec:OrbbecSDK_v2_2.9.3 status_topic=%s halt_on_error=%s",
        status_topic.c_str(),
        get_parameter("halt_on_error").as_bool() ? "true" : "false");
}

CameraManager::~CameraManager()
{
    close();
}

void CameraManager::declare_defaults()
{
    for (const auto &entry : manager_defaults()) {
        if (!has_parameter(entry.first)) {
            declare_parameter(entry.first, entry.second);
        }
    }
    for (const auto &entry : config_defaults()) {
        if (!has_parameter(entry.first)) {
            declare_parameter(entry.first, entry.second);
        }
    }
}

bool CameraManager::supported_config_parameter(const std::string &name)
{
    return config_defaults().count(name) != 0;
}

bool CameraManager::camera_parameter_parts(const std::string &name,
                                           std::string &logical_name,
                                           std::string &leaf)
{
    static const std::regex pattern(
        R"(^cameras\.([A-Za-z][A-Za-z0-9_]*)\.(.+)$)");
    std::smatch match;
    if (!std::regex_match(name, match, pattern)) {
        return false;
    }
    logical_name = match[1].str();
    leaf = match[2].str();
    return leaf == "serial_no" || supported_config_parameter(leaf);
}

rclcpp::Parameter CameraManager::effective_parameter(
    const std::string &leaf, const std::string &logical_name,
    const Proposed *proposed) const
{
    if (!logical_name.empty()) {
        const std::string specific = "cameras." + logical_name + "." + leaf;
        if (proposed) {
            const auto found = proposed->find(specific);
            if (found != proposed->end() &&
                found->second.get_type() !=
                    rclcpp::ParameterType::PARAMETER_NOT_SET) {
                return found->second;
            }
            if (found != proposed->end()) {
                return effective_parameter(leaf, {}, proposed);
            }
        }
        rclcpp::Parameter value;
        if (get_parameter(specific, value)) {
            return value;
        }
    }
    if (proposed) {
        const auto found = proposed->find(leaf);
        if (found != proposed->end() &&
            found->second.get_type() !=
                rclcpp::ParameterType::PARAMETER_NOT_SET) {
            return found->second;
        }
    }
    return get_parameter(leaf);
}

CameraConfig CameraManager::read_config(const std::string &logical_name,
                                        const Proposed *proposed) const
{
    auto value = [this, &logical_name, proposed](const std::string &name) {
        return effective_parameter(name, logical_name, proposed);
    };
    CameraConfig config;
    config.camera_namespace = text(value("camera_namespace"));
    config.depth_profile =
        parse_profile(text(value("depth_module.depth_profile")),
                      "depth_module.depth_profile");
    config.color_profile = parse_profile(
        text(value("rgb_camera.color_profile")), "rgb_camera.color_profile");
    config.enable_depth = boolean(value("enable_depth"));
    config.enable_color = boolean(value("enable_color"));
    config.enable_infra1 = boolean(value("enable_infra1"));
    config.enable_infra2 = boolean(value("enable_infra2"));
    config.enable_gyro = boolean(value("enable_gyro"));
    config.enable_accel = boolean(value("enable_accel"));
    config.enable_sync = boolean(value("enable_sync"));
    config.enable_rgbd = boolean(value("enable_rgbd"));
    config.imu_sync_method = text(value("imu_sync_method"));
    config.align_depth = boolean(value("align_depth.enable"));
    config.pointcloud_enabled = boolean(value("pointcloud.enable"));
    config.pointcloud_ordered = boolean(value("pointcloud.ordered_pc"));
    config.pointcloud_allow_no_texture_points =
        boolean(value("pointcloud.allow_no_texture_points"));
    config.pointcloud_max_fps = positive(value("pointcloud.max_fps"));
    config.rectify_depth = boolean(value("depth_module.rectification.enable"));
    config.rectify_color = boolean(value("rgb_camera.rectification.enable"));
    config.rectify_infra1 = boolean(value("infra1.rectification.enable"));
    config.rectify_infra2 = boolean(value("infra2.rectification.enable"));
    config.depth_qos = text(value("depth_qos"));
    config.depth_info_qos = text(value("depth_info_qos"));
    config.color_qos = text(value("color_qos"));
    config.color_info_qos = text(value("color_info_qos"));
    config.infra1_qos = text(value("infra1_qos"));
    config.infra1_info_qos = text(value("infra1_info_qos"));
    config.infra2_qos = text(value("infra2_qos"));
    config.infra2_info_qos = text(value("infra2_info_qos"));
    config.gyro_qos = text(value("gyro_qos"));
    config.accel_qos = text(value("accel_qos"));
    config.pointcloud_qos = text(value("pointcloud.pointcloud_qos"));
    config.rgbd_qos = text(value("rgbd_qos"));
    config.linear_accel_cov = number(value("linear_accel_cov"));
    config.angular_velocity_cov = number(value("angular_velocity_cov"));
    config.color_enable_auto_exposure =
        boolean(value("rgb_camera.enable_auto_exposure"));
    config.color_exposure = number(value("rgb_camera.exposure"));
    config.color_gain = number(value("rgb_camera.gain"));
    config.depth_enable_auto_exposure =
        boolean(value("depth_module.enable_auto_exposure"));
    config.depth_exposure = number(value("depth_module.exposure"));
    config.depth_gain = number(value("depth_module.gain"));
    config.auto_exposure_roi_left =
        bounded_integer(value("auto_exposure_roi.left"), -1, 32767);
    config.auto_exposure_roi_top =
        bounded_integer(value("auto_exposure_roi.top"), -1, 32767);
    config.auto_exposure_roi_right =
        bounded_integer(value("auto_exposure_roi.right"), -1, 32767);
    config.auto_exposure_roi_bottom =
        bounded_integer(value("auto_exposure_roi.bottom"), -1, 32767);
    config.device_timeout_sec = positive(value("device_timeout_sec"));
    config.decimation_enabled = boolean(value("decimation_filter.enable"));
    config.decimation_magnitude =
        bounded_integer(value("decimation_filter.filter_magnitude"), 1, 8);
    config.spatial_enabled = boolean(value("spatial_filter.enable"));
    config.spatial_alpha = number(value("spatial_filter.filter_smooth_alpha"));
    config.spatial_delta = number(value("spatial_filter.filter_smooth_delta"));
    config.spatial_holes_fill =
        bounded_integer(value("spatial_filter.holes_fill"), 0, 5);
    config.temporal_enabled = boolean(value("temporal_filter.enable"));
    config.temporal_alpha =
        number(value("temporal_filter.filter_smooth_alpha"));
    config.temporal_delta =
        number(value("temporal_filter.filter_smooth_delta"));
    config.temporal_holes_fill =
        bounded_integer(value("temporal_filter.holes_fill"), 0, 8);
    config.hole_filling_enabled = boolean(value("hole_filling_filter.enable"));
    config.hole_filling_mode =
        bounded_integer(value("hole_filling_filter.holes_fill"), 0, 2);
    config.second_hole_filling_enabled =
        boolean(value("second_hole_filling_filter.enable"));
    config.second_hole_filling_mode =
        bounded_integer(value("second_hole_filling_filter.holes_fill"), 0, 2);
    config.threshold_enabled = boolean(value("threshold_filter.enable"));
    config.threshold_min_distance = number(value("threshold_filter.min_distance"));
    config.threshold_max_distance = number(value("threshold_filter.max_distance"));
    config.orbbec_enable_sdk_filters =
        boolean(value("orbbec.enable_sdk_filters"));
    config.orbbec_fallback_hfov = number(value("orbbec.fallback_hfov"));
    config.orbbec_fallback_vfov = number(value("orbbec.fallback_vfov"));
    config.validate();
    return config;
}

std::set<std::string> CameraManager::camera_names(const Proposed *proposed) const
{
    std::set<std::string> names;
    const auto listed = list_parameters({ "cameras" }, 10);
    for (const auto &name : listed.names) {
        std::string logical;
        std::string leaf;
        if (!camera_parameter_parts(name, logical, leaf)) {
            throw std::invalid_argument("invalid per-camera parameter " + name);
        }
        names.insert(logical);
    }
    if (proposed) {
        for (const auto &entry : *proposed) {
            std::string logical;
            std::string leaf;
            if (camera_parameter_parts(entry.first, logical, leaf)) {
                names.insert(logical);
            }
        }
    }
    return names;
}

std::map<std::string, std::string>
CameraManager::serial_mappings(const Proposed *proposed) const
{
    std::map<std::string, std::string> result;
    for (const auto &logical : camera_names(proposed)) {
        const std::string parameter_name = "cameras." + logical + ".serial_no";
        rclcpp::Parameter parameter;
        if (proposed) {
            const auto found = proposed->find(parameter_name);
            if (found != proposed->end()) {
                if (found->second.get_type() ==
                    rclcpp::ParameterType::PARAMETER_NOT_SET) {
                    continue;
                }
                parameter = found->second;
            } else if (!get_parameter(parameter_name, parameter)) {
                continue;
            }
        } else if (!get_parameter(parameter_name, parameter)) {
            continue;
        }
        std::string serial;
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
            serial = parameter.as_string();
        } else if (parameter.get_type() ==
                   rclcpp::ParameterType::PARAMETER_INTEGER) {
            serial = std::to_string(parameter.as_int());
        } else {
            throw std::invalid_argument(parameter_name +
                                        " must be a string or integer");
        }
        if (serial.empty()) {
            continue;
        }
        const auto inserted = result.emplace(serial, logical);
        if (!inserted.second && inserted.first->second != logical) {
            throw std::invalid_argument("camera serial " + serial +
                                        " is assigned more than once");
        }
    }
    return result;
}

std::string CameraManager::logical_name_for(const std::string &serial) const
{
    const auto mappings = serial_mappings();
    const auto found = mappings.find(serial);
    if (found != mappings.end()) {
        return found->second;
    }
    return topic_token(serial);
}

std::vector<DeviceDescriptor> CameraManager::discover(bool refresh_realsense,
                                                      bool refresh_orbbec)
{
    if (refresh_realsense) {
        try {
            realsense_devices_ = discover_realsense();
        } catch (const std::exception &error) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), steady_clock_, 5000,
                "[RL] 深度相机枚举失败 backend=realsense err=%s", error.what());
        }
    }
    if (refresh_orbbec) {
        try {
            orbbec_devices_ = discover_orbbec();
        } catch (const std::exception &error) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), steady_clock_, 5000,
                "[RL] 深度相机枚举失败 backend=orbbec err=%s", error.what());
        }
    }
    std::vector<DeviceDescriptor> descriptors = realsense_devices_;
    descriptors.insert(descriptors.end(), orbbec_devices_.begin(),
                       orbbec_devices_.end());
    return descriptors;
}

void CameraManager::reconcile()
{
    const auto now = std::chrono::steady_clock::now();
    bool force_discovery = !initial_discovery_complete_;
    bool refresh_realsense = !initial_discovery_complete_;
    bool refresh_orbbec = !initial_discovery_complete_;
    if (!pending_restarts_.empty()) {
        std::vector<std::string> removals;
        for (const auto &entry : workers_) {
            if (pending_restarts_.count("*") != 0 ||
                pending_restarts_.count(entry.second->logical_name()) != 0) {
                removals.push_back(entry.first);
            }
        }
        for (const auto &key : removals) {
            remove_camera(key, "config_changed");
        }
        for (auto it = failures_.begin(); it != failures_.end();) {
            if (pending_restarts_.count("*") || pending_restarts_.count(it->second.logical_name)) {
                it = failures_.erase(it);
            } else {
                ++it;
            }
        }
        pending_restarts_.clear();
        next_discovery_ = std::chrono::steady_clock::time_point::min();
        force_discovery = true;
    }

    // SDK callbacks only increment atomic generations. This timer consumes the
    // event outside vendor callback threads, where stopping and starting ROS
    // publishers is safe. Merely checking generations performs no USB query.
    std::uint64_t realsense_generation = last_realsense_generation_;
    std::uint64_t orbbec_generation = last_orbbec_generation_;
    try {
        realsense_generation = realsense_device_generation();
        if (initial_discovery_complete_ &&
            realsense_generation != last_realsense_generation_) {
            force_discovery = true;
            refresh_realsense = true;
        }
    } catch (const std::exception &error) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), steady_clock_, 30000,
            "[RL] 深度相机热插拔监听初始化失败 backend=realsense err=%s",
            error.what());
    }
    try {
        orbbec_generation = orbbec_device_generation();
        if (initial_discovery_complete_ &&
            orbbec_generation != last_orbbec_generation_) {
            force_discovery = true;
            refresh_orbbec = true;
        }
    } catch (const std::exception &error) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), steady_clock_, 30000,
            "[RL] 深度相机热插拔监听初始化失败 backend=orbbec err=%s",
            error.what());
    }

    // Stream freshness is a backend-neutral safety net for a missed vendor
    // disconnect event. It is not the normal discovery mechanism.
    std::vector<std::string> stale_workers;
    for (const auto &entry : workers_) {
        if (entry.second->has_received_frame()) {
            if (failures_.erase(entry.first) > 0) {
                publish_status();
            }
        }
        if (entry.second->stale(now)) {
            stale_workers.push_back(entry.first);
            if (entry.second->descriptor().backend == "realsense") {
                refresh_realsense = true;
            } else if (entry.second->descriptor().backend == "orbbec") {
                refresh_orbbec = true;
            }
        }
    }
    bool any_retryable_stale = false;
    for (const auto &key : stale_workers) {
        const auto descriptor = workers_.at(key)->descriptor();
        remove_camera(key, "stream_timeout");
        record_failure(descriptor, "stream_timeout");
        const auto it = failures_.find(key);
        if (it == failures_.end() || !it->second.halted) {
            any_retryable_stale = true;
        }
    }
    if (any_retryable_stale || !stale_workers.empty()) {
        next_discovery_ = std::chrono::steady_clock::time_point::min();
        force_discovery = true;
    }

    // A device that was found but failed to start needs a timed retry. Outside
    // that failure path, healthy runtime discovery is strictly event-driven.
    const bool retry_due = std::any_of(
        failures_.begin(), failures_.end(), [&](const auto &entry) {
            return workers_.count(entry.first) == 0 && entry.second.retry.due(now);
        });
    const bool absence_retry = !force_discovery && failures_.empty() &&
                               workers_.empty() && now >= next_discovery_;
    if (absence_retry) {
        refresh_realsense = true;
        refresh_orbbec = true;
    }
    if (!force_discovery && !retry_due && !absence_retry) {
        return;
    }
    next_discovery_ =
        now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                  std::chrono::duration<double>(
                      positive(get_parameter("discovery_interval_sec"))));
    const auto descriptors = discover(refresh_realsense, refresh_orbbec);
    initial_discovery_complete_ = true;
    last_realsense_generation_ = realsense_generation;
    last_orbbec_generation_ = orbbec_generation;
    std::map<std::string, DeviceDescriptor> discovered;
    std::map<std::string, std::string> topic_owners;
    for (const auto &descriptor : descriptors) {
        const auto logical = logical_name_for(descriptor.serial);
        const auto owner = topic_owners.find(logical);
        if (owner != topic_owners.end() && owner->second != descriptor.key()) {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), steady_clock_, 5000,
                "[RL] 深度相机话题前缀冲突 logical=%s", logical.c_str());
            continue;
        }
        topic_owners[logical] = descriptor.key();
        discovered[descriptor.key()] = descriptor;
    }

    std::vector<std::pair<std::string, std::string>> removals;
    for (const auto &entry : workers_) {
        const auto found = discovered.find(entry.first);
        if (found == discovered.end()) {
            removals.emplace_back(entry.first, "disconnected");
        } else if (entry.second->logical_name() !=
                   logical_name_for(found->second.serial)) {
            removals.emplace_back(entry.first, "logical_name_changed");
            failures_.erase(entry.first);
        }
    }
    for (const auto &removal : removals) {
        remove_camera(removal.first, removal.second);
    }
    for (const auto &entry : discovered) {
        if (workers_.count(entry.first) != 0) {
            continue;
        }
        const auto failure = failures_.find(entry.first);
        if (failure != failures_.end()) {
            if (failure->second.halted && failure->second.seen_absent) {
                RCLCPP_INFO(
                    get_logger(),
                    "[RL] 检测到熔断相机已重新插回，清除熔断状态并自动恢复 backend=%s serial=%s logical=%s",
                    entry.second.backend.c_str(), entry.second.serial.c_str(),
                    logical_name_for(entry.second.serial).c_str());
                failures_.erase(failure);
            } else if (failure->second.halted || !failure->second.retry.due(now)) {
                continue;
            }
        }
        start_camera(entry.second);
    }
    for (auto iterator = failures_.begin(); iterator != failures_.end();) {
        if (discovered.count(iterator->first) == 0 &&
            workers_.count(iterator->first) == 0) {
            if (!iterator->second.halted) {
                iterator = failures_.erase(iterator);
                continue;
            }
            if (!iterator->second.seen_absent) {
                iterator->second.seen_absent = true;
                RCLCPP_INFO(
                    get_logger(),
                    "[RL] 熔断相机已从 USB 离线，等待重新插回自动恢复 backend=%s serial=%s logical=%s",
                    iterator->second.backend.c_str(),
                    iterator->second.serial.c_str(),
                    iterator->second.logical_name.c_str());
            }
        }
        ++iterator;
    }
}

void CameraManager::start_camera(const DeviceDescriptor &descriptor)
{
    try {
        const auto logical = logical_name_for(descriptor.serial);
        const auto config = read_config(logical);
        std::unique_ptr<CameraDevice> worker =
            descriptor.backend == "realsense" ?
                make_realsense_camera(*this, descriptor, logical, config) :
                make_orbbec_camera(*this, descriptor, logical, config);
        const std::string streams = worker->stream_summary();
        const std::string stream_part = streams.empty() ? "" : (" " + streams);
        const auto failed_it = failures_.find(descriptor.key());
        workers_[descriptor.key()] = std::move(worker);
        if (failed_it != failures_.end()) {
            RCLCPP_INFO(
                get_logger(),
                "[RL] 深度相机恢复上线 backend=%s device=%s serial=%s logical=%s topics=/%s/%s%s retries=%u",
                descriptor.backend.c_str(), descriptor.name.c_str(),
                descriptor.serial.c_str(), logical.c_str(),
                config.camera_namespace.c_str(), logical.c_str(),
                stream_part.c_str(), failed_it->second.retry.scheduled);
        } else {
            RCLCPP_INFO(
                get_logger(),
                "[RL] 深度相机上线 backend=%s device=%s serial=%s logical=%s topics=/%s/%s%s",
                descriptor.backend.c_str(), descriptor.name.c_str(),
                descriptor.serial.c_str(), logical.c_str(),
                config.camera_namespace.c_str(), logical.c_str(),
                stream_part.c_str());
        }
        publish_status();
    } catch (const std::exception &error) {
        record_failure(descriptor, error.what());
    }
}

void CameraManager::record_failure(const DeviceDescriptor &descriptor,
                                   const std::string &reason)
{
    auto &failure = failures_[descriptor.key()];
    failure.backend = descriptor.backend;
    failure.serial = descriptor.serial;
    failure.logical_name = logical_name_for(descriptor.serial);
    failure.reason = reason;

    const bool halt_on_error = get_parameter("halt_on_error").as_bool();
    const bool usb_fault = is_usb_or_hardware_fault(reason);
    if (halt_on_error || usb_fault) {
        failure.retry.halt();
        failure.halted = true;
        failure.seen_absent = false;
        RCLCPP_ERROR(
            get_logger(),
            "[RL] 深度相机发生故障，已立即停止并上报（保护 USB 总线） backend=%s serial=%s logical=%s usb_fault=%s halted=true reason=%s",
            descriptor.backend.c_str(), descriptor.serial.c_str(),
            failure.logical_name.c_str(), usb_fault ? "true" : "false",
            reason.c_str());
        publish_status();
        return;
    }

    const auto delay = failure.retry.schedule(
        CameraRetry::Clock::now(), positive(get_parameter("retry_interval_sec")));
    if (delay) {
        RCLCPP_WARN(
            get_logger(),
            "[RL] 深度相机启动或运行失败，等待重试 backend=%s serial=%s retry=%u/%u delay_s=%.2f reason=%s",
            descriptor.backend.c_str(), descriptor.serial.c_str(),
            failure.retry.scheduled, CameraRetry::max_retries, *delay,
            reason.c_str());
    } else {
        failure.halted = true;
        RCLCPP_ERROR(
            get_logger(),
            "[RL] 深度相机重试耗尽，已停止并上报 backend=%s serial=%s retries=%u halted=true reason=%s",
            descriptor.backend.c_str(), descriptor.serial.c_str(),
            CameraRetry::max_retries, reason.c_str());
    }
    publish_status();
}

void CameraManager::publish_status()
{
    if (!status_pub_ || !rclcpp::ok()) {
        return;
    }
    std::size_t halted_count = 0;
    for (const auto &entry : failures_) {
        if (entry.second.halted) {
            ++halted_count;
        }
    }
    const char *overall = "ok";
    if (halted_count > 0) {
        overall = workers_.empty() ? "fault" : "degraded";
    } else if (!failures_.empty()) {
        overall = "degraded";
    }

    std::ostringstream os;
    os << "{\"status\":\"" << overall << "\""
       << ",\"active_count\":" << workers_.size()
       << ",\"fault_count\":" << failures_.size()
       << ",\"halted_count\":" << halted_count
       << ",\"cameras\":[";
    bool first_cam = true;
    for (const auto &entry : workers_) {
        if (!first_cam) {
            os << ',';
        }
        first_cam = false;
        const auto &desc = entry.second->descriptor();
        os << "{\"backend\":\"" << json_escape(desc.backend) << "\""
           << ",\"serial\":\"" << json_escape(desc.serial) << "\""
           << ",\"logical\":\"" << json_escape(entry.second->logical_name()) << "\"}";
    }
    os << "],\"faults\":[";
    bool first_fault = true;
    for (const auto &entry : failures_) {
        if (!first_fault) {
            os << ',';
        }
        first_fault = false;
        const auto &f = entry.second;
        os << "{\"backend\":\"" << json_escape(f.backend) << "\""
           << ",\"serial\":\"" << json_escape(f.serial) << "\""
           << ",\"logical\":\"" << json_escape(f.logical_name) << "\""
           << ",\"halted\":" << (f.halted ? "true" : "false")
           << ",\"reason\":\"" << json_escape(f.reason) << "\"}";
    }
    os << "]}";

    std_msgs::msg::String msg;
    msg.data = os.str();
    status_pub_->publish(msg);
}

void CameraManager::remove_camera(const std::string &key,
                                  const std::string &reason)
{
    auto found = workers_.find(key);
    if (found == workers_.end()) {
        return;
    }
    const auto descriptor = found->second->descriptor();
    const auto logical = found->second->logical_name();
    found->second->stop();
    workers_.erase(found);
    if (rclcpp::ok()) {
        RCLCPP_WARN(
            get_logger(),
            "[RL] 深度相机离线 backend=%s serial=%s logical=%s reason=%s",
            descriptor.backend.c_str(), descriptor.serial.c_str(),
            logical.c_str(), reason.c_str());
        publish_status();
    }
}

void CameraManager::validate_parameter(const std::string &name,
                                       const rclcpp::Parameter &parameter)
{
    if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
        return;
    }
    if (name == "discovery_interval_sec" ||
        name == "retry_interval_sec" || name == "device_timeout_sec" ||
        name == "pointcloud.max_fps") {
        positive(parameter);
    } else if (name == "halt_on_error") {
        boolean(parameter);
    }
}

rcl_interfaces::msg::SetParametersResult
CameraManager::on_parameters(const std::vector<rclcpp::Parameter> &parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = false;
    Proposed proposed;
    std::set<std::string> affected;
    try {
        for (const auto &parameter : parameters) {
            const auto &name = parameter.get_name();
            if (name == "use_sim_time") {
                continue;
            }
            std::string logical;
            std::string leaf;
            if (supported_config_parameter(name)) {
                if (parameter.get_type() ==
                    rclcpp::ParameterType::PARAMETER_NOT_SET) {
                    throw std::invalid_argument("global parameter " + name +
                                                " cannot be unset");
                }
                proposed[name] = parameter;
                affected.insert("*");
            } else if (camera_parameter_parts(name, logical, leaf)) {
                proposed[name] = parameter;
                affected.insert(leaf == "serial_no" ? "*" : logical);
            } else if (manager_defaults().count(name) != 0) {
                if (parameter.get_type() ==
                    rclcpp::ParameterType::PARAMETER_NOT_SET) {
                    throw std::invalid_argument("manager parameter " + name +
                                                " cannot be unset");
                }
                proposed[name] = parameter;
            } else {
                throw std::invalid_argument("unsupported parameter: " + name);
            }
            validate_parameter(leaf.empty() ? name : leaf, parameter);
        }
        read_config({}, &proposed);
        for (const auto &logical : camera_names(&proposed)) {
            read_config(logical, &proposed);
        }
        serial_mappings(&proposed);
    } catch (const std::exception &error) {
        result.reason = error.what();
        return result;
    }
    pending_restarts_.insert(affected.begin(), affected.end());
    result.successful = true;
    return result;
}

void CameraManager::close() noexcept
{
    if (closed_) {
        return;
    }
    closed_ = true;
    timer_.reset();
    for (auto &entry : workers_) {
        entry.second->stop();
    }
    workers_.clear();
}

} // namespace bxi_depth_camera
