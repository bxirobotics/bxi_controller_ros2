#pragma once

#include "bxi_depth_camera/camera_worker.hpp"
#include "bxi_depth_camera/camera_retry.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace bxi_depth_camera
{

class CameraManager final : public rclcpp::Node {
public:
    explicit CameraManager(
        const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~CameraManager() override;

private:
    using Proposed = std::unordered_map<std::string, rclcpp::Parameter>;

    struct Failure {
        CameraRetry retry;
        std::string backend;
        std::string serial;
        std::string logical_name;
        std::string reason;
        bool halted{ false };
        bool seen_absent{ false };
    };

    void declare_defaults();
    void reconcile();
    std::vector<DeviceDescriptor> discover(bool refresh_realsense,
                                           bool refresh_orbbec);
    void start_camera(const DeviceDescriptor &descriptor);
    void record_failure(const DeviceDescriptor &descriptor, const std::string &reason);
    void remove_camera(const std::string &key, const std::string &reason);
    void publish_status();
    void close() noexcept;

    CameraConfig read_config(const std::string &logical_name = {},
                             const Proposed *proposed = nullptr) const;
    rclcpp::Parameter effective_parameter(const std::string &leaf,
                                          const std::string &logical_name,
                                          const Proposed *proposed) const;
    std::set<std::string> camera_names(const Proposed *proposed = nullptr) const;
    std::map<std::string, std::string>
    serial_mappings(const Proposed *proposed = nullptr) const;
    std::string logical_name_for(const std::string &serial) const;
    rcl_interfaces::msg::SetParametersResult
    on_parameters(const std::vector<rclcpp::Parameter> &parameters);

    static bool camera_parameter_parts(const std::string &name,
                                       std::string &logical_name,
                                       std::string &leaf);
    static bool supported_config_parameter(const std::string &name);
    static void validate_parameter(const std::string &name,
                                   const rclcpp::Parameter &parameter);

    rclcpp::Clock steady_clock_{ RCL_STEADY_TIME };
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
    std::unordered_map<std::string, std::unique_ptr<CameraDevice>> workers_;
    std::unordered_map<std::string, Failure> failures_;
    std::set<std::string> pending_restarts_;
    std::vector<DeviceDescriptor> realsense_devices_;
    std::vector<DeviceDescriptor> orbbec_devices_;
    std::chrono::steady_clock::time_point next_discovery_{};
    std::uint64_t last_realsense_generation_{ 0 };
    std::uint64_t last_orbbec_generation_{ 0 };
    bool initial_discovery_complete_{ false };
    bool closed_{ false };
};

} // namespace bxi_depth_camera
