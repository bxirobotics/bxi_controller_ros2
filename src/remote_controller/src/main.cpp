#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "remote_controller/config.hpp"
#include "remote_controller/input_device_manager.hpp"
#include "remote_controller/input_mapper.hpp"

using namespace std::chrono_literals;
using remote_controller::InputMapper;
using remote_controller::RemoteConfig;

class COMPublisher : public rclcpp::Node {
public:
    COMPublisher(
        const std::string &config_path,
        const std::string &driver_filter,
        bool driver_debug_enabled)
        : Node("remote_controller"),
          mapper_(remote_controller::load_remote_config(config_path))
    {
        if (driver_debug_enabled) {
            this->get_logger().set_level(rclcpp::Logger::Level::Debug);
        }
        print_config_diagnostics(mapper_.config());
        service_cb_group_ = this->create_callback_group(
            rclcpp::CallbackGroupType::Reentrant);
        for (const auto &item : mapper_.config().system_services) {
            const std::string &service_name = item.second.service;
            if (set_bool_clients_.count(service_name) == 0) {
                set_bool_clients_[service_name] =
                    this->create_client<std_srvs::srv::SetBool>(
                        service_name,
                        rmw_qos_profile_services_default,
                        service_cb_group_);
            }
        }
        com_pub_ = this->create_publisher<communication::msg::MotionCommands>(
            "motion_commands", 20);
        timer_ = this->create_wall_timer(10ms, std::bind(&COMPublisher::timer_callback, this));

        input_manager_.reset(new remote_controller::InputDeviceManager(
            mapper_.config(),
            mapper_,
            lock_,
            [this](const std::vector<std::string> &outputs) { dispatch_outputs(outputs); },
            [this](remote_controller::LogLevel level, const std::string &message) {
                switch (level) {
                case remote_controller::LogLevel::kDebug:
                    RCLCPP_DEBUG(this->get_logger(), "[RL] %s", message.c_str());
                    break;
                case remote_controller::LogLevel::kInfo:
                    RCLCPP_INFO(this->get_logger(), "[RL] %s", message.c_str());
                    break;
                case remote_controller::LogLevel::kWarn:
                    RCLCPP_WARN(this->get_logger(), "[RL] %s", message.c_str());
                    break;
                case remote_controller::LogLevel::kError:
                    RCLCPP_ERROR(this->get_logger(), "[RL] %s", message.c_str());
                    break;
                }
            },
            driver_debug_enabled,
            driver_filter));
        RCLCPP_INFO(
            this->get_logger(),
            "[RL] 遥控控制器启动完成 config=%s filter=%s debug=%s",
            config_path.c_str(),
            driver_filter.empty() ? "all" : driver_filter.c_str(),
            driver_debug_enabled ? "true" : "false");
        system_action_thread_ = std::thread(&COMPublisher::system_action_worker, this);
        stop_action_thread_ = std::thread(&COMPublisher::stop_action_worker, this);
    }

    ~COMPublisher()
    {
        if (input_manager_) {
            input_manager_->stop();
        }
        {
            const std::lock_guard<std::mutex> guard(system_queue_mutex_);
            system_worker_stopping_ = true;
            system_action_queue_.clear();
        }
        system_queue_cv_.notify_all();
        stop_queue_cv_.notify_all();
        if (system_action_thread_.joinable()) {
            system_action_thread_.join();
        }
        if (stop_action_thread_.joinable()) {
            stop_action_thread_.join();
        }
    }

private:
    struct PendingSystemAction {
        std::string action;
        remote_controller::SystemServiceActionConfig service_config;
        bool reset_motion_after = false;
    };

    static constexpr auto kSafeZeroBurstDuration = 500ms;
    static constexpr auto kSafeZeroBurstInterval = 50ms;
    static constexpr auto kActiveMotionKeepaliveInterval = 200ms;

    mutable std::mutex lock_;
    InputMapper mapper_;
    std::unique_ptr<remote_controller::InputDeviceManager> input_manager_;
    std::mutex system_queue_mutex_;
    std::condition_variable system_queue_cv_;
    std::deque<PendingSystemAction> system_action_queue_;
    bool system_worker_stopping_ = false;
    std::thread system_action_thread_;
    bool start_cancelled_ = false;
    bool start_pending_ = false;
    bool stop_pending_ = false;
    std::condition_variable stop_queue_cv_;
    std::deque<PendingSystemAction> stop_action_queue_;
    std::thread stop_action_thread_;
    bool has_last_published_payload_ = false;
    communication::msg::MotionCommands last_published_payload_;
    std::chrono::steady_clock::time_point safe_zero_burst_until_{};
    std::chrono::steady_clock::time_point last_safe_zero_sent_at_{};
    std::chrono::steady_clock::time_point last_motion_published_at_{};

    rclcpp::CallbackGroup::SharedPtr service_cb_group_;
    std::map<std::string, rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr> set_bool_clients_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<communication::msg::MotionCommands>::SharedPtr com_pub_;

    void print_config_diagnostics(const RemoteConfig &config)
    {
        for (const auto &diagnostic : config.diagnostics) {
            if (diagnostic.severity == "warning") {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[RL] 遥控配置告警 detail=%s",
                    diagnostic.message.c_str());
            } else {
                RCLCPP_INFO(
                    this->get_logger(),
                    "[RL] 遥控配置提示 detail=%s",
                    diagnostic.message.c_str());
            }
        }
    }

    void timer_callback()
    {
        const auto now = std::chrono::steady_clock::now();
        const bool must_publish_safe_command = input_manager_ && input_manager_->tick();
        if (must_publish_safe_command) {
            // 断连或切换输入源后，持续 500 ms 以 20 Hz 补发零速站立指令，
            // 避免 BestEffort 订阅丢失单帧零速导致机器人继续行走；绝不触发下电。
            safe_zero_burst_until_ = now + kSafeZeroBurstDuration;
            last_safe_zero_sent_at_ = std::chrono::steady_clock::time_point{};
        }
        auto message = communication::msg::MotionCommands();
        std::vector<std::string> outputs;
        bool publish_on_change = true;
        {
            const std::lock_guard<std::mutex> guard(lock_);
            outputs = mapper_.tick();
            mapper_.fill_message(message);
            publish_on_change = mapper_.config().publish_on_change;
        }
        dispatch_outputs(outputs);

        const bool in_safe_burst =
            safe_zero_burst_until_ != std::chrono::steady_clock::time_point{} &&
            now < safe_zero_burst_until_;
        const bool is_non_zero_velocity =
            message.vel_des.x != 0.0f || message.vel_des.y != 0.0f ||
            message.vel_des.z != 0.0f || message.yawdot_des != 0.0f;
        const bool is_non_zero_command =
            is_non_zero_velocity ||
            message.btn_1 != 0 || message.btn_2 != 0 || message.btn_3 != 0 ||
            message.btn_4 != 0 || message.btn_5 != 0 || message.btn_6 != 0 ||
            message.btn_7 != 0 || message.btn_8 != 0 || message.btn_9 != 0 ||
            message.btn_10 != 0;
        if (is_non_zero_command && !must_publish_safe_command) {
            safe_zero_burst_until_ = std::chrono::steady_clock::time_point{};
        }

        const bool force_safe_burst_publish =
            in_safe_burst && !is_non_zero_command &&
            (last_safe_zero_sent_at_ == std::chrono::steady_clock::time_point{} ||
             now - last_safe_zero_sent_at_ >= kSafeZeroBurstInterval);
        // 非零速度指令周期保活（200 ms），配合运控侧超时归零防止遥控进程崩溃后沿用旧速度。
        const bool force_active_keepalive =
            is_non_zero_velocity &&
            (last_motion_published_at_ == std::chrono::steady_clock::time_point{} ||
             now - last_motion_published_at_ >= kActiveMotionKeepaliveInterval);

        if (publish_on_change) {
            if (!must_publish_safe_command && !force_safe_burst_publish &&
                !force_active_keepalive &&
                has_last_published_payload_ && message == last_published_payload_) {
                return;
            }

            last_published_payload_ = message;
            has_last_published_payload_ = true;
        }

        message.header.stamp = this->now();
        message.header.frame_id = "remote_controller";
        com_pub_->publish(message);
        last_motion_published_at_ = now;
        if (must_publish_safe_command || force_safe_burst_publish) {
            last_safe_zero_sent_at_ = now;
        }
        if (must_publish_safe_command && input_manager_) {
            input_manager_->notify_safe_output_published();
        }
    }

    void dispatch_outputs(const std::vector<std::string> &outputs)
    {
        for (const auto &output : outputs) {
            if (remote_controller::starts_with(output, "system.")) {
                run_system_action(output.substr(std::string("system.").size()));
            } else if (!output.empty()) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[RL] 忽略未知绑定输出 output=%s",
                    output.c_str());
            }
        }
    }

    void run_system_action(const std::string &action)
    {
        PendingSystemAction task;
        task.action = action;
        {
            const std::lock_guard<std::mutex> guard(lock_);
            const auto &system_services = mapper_.config().system_services;
            const auto service_it = system_services.find(action);
            if (service_it == system_services.end()) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[RL] 忽略未知系统动作 action=system.%s",
                    action.c_str());
                return;
            }
            task.service_config = service_it->second;
            task.reset_motion_after = mapper_.config().reset_motion_after_system.count(action) > 0;
        }

        // 两个线程只在入队和发送时互斥，停止不等待启动 RPC 返回。
        const std::lock_guard<std::mutex> guard(system_queue_mutex_);
        if (system_worker_stopping_ || stop_pending_) {
            return;
        }
        if (!task.service_config.value) {
            stop_pending_ = true;
            start_cancelled_ = true;
            if (!system_action_queue_.empty()) {
                system_action_queue_.clear();
                start_pending_ = false;
            }
            stop_action_queue_.push_back(std::move(task));
            stop_queue_cv_.notify_one();
        } else if (!start_pending_) {
            start_pending_ = true;
            start_cancelled_ = false;
            system_action_queue_.push_back(std::move(task));
            system_queue_cv_.notify_one();
        }
    }

    void execute_system_action(const PendingSystemAction &task)
    {
        const auto action_started = std::chrono::steady_clock::now();
        const bool ok = run_service_action(task.action, task.service_config);
        {
            const std::lock_guard<std::mutex> guard(system_queue_mutex_);
            if (task.service_config.value) {
                start_pending_ = false;
            } else {
                stop_pending_ = false;
            }
        }
        const auto dur_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - action_started).count();

        const std::lock_guard<std::mutex> guard(lock_);
        if (ok) {
            RCLCPP_INFO(
                this->get_logger(),
                "[RL] 系统动作执行完成 action=system.%s service=%s enable=%s dur_ms=%lld",
                task.action.c_str(),
                task.service_config.service.c_str(),
                task.service_config.value ? "true" : "false",
                static_cast<long long>(dur_ms));
        } else {
            RCLCPP_ERROR(
                this->get_logger(),
                "[RL] 系统动作执行失败 action=system.%s service=%s enable=%s dur_ms=%lld",
                task.action.c_str(),
                task.service_config.service.c_str(),
                task.service_config.value ? "true" : "false",
                static_cast<long long>(dur_ms));
        }
        if (task.reset_motion_after) {
            mapper_.reset_motion();
        }
    }

    void stop_action_worker()
    {
        while (true) {
            PendingSystemAction task;
            {
                std::unique_lock<std::mutex> queue_lock(system_queue_mutex_);
                stop_queue_cv_.wait(queue_lock, [this]() {
                    return system_worker_stopping_ || !stop_action_queue_.empty();
                });
                if (system_worker_stopping_ && stop_action_queue_.empty()) {
                    return;
                }
                task = std::move(stop_action_queue_.front());
                stop_action_queue_.pop_front();
            }

            execute_system_action(task);
        }
    }

    void system_action_worker()
    {
        while (true) {
            PendingSystemAction task;
            {
                std::unique_lock<std::mutex> queue_lock(system_queue_mutex_);
                system_queue_cv_.wait(queue_lock, [this]() {
                    return system_worker_stopping_ || !system_action_queue_.empty();
                });
                if (system_worker_stopping_ && system_action_queue_.empty()) {
                    return;
                }
                task = std::move(system_action_queue_.front());
                system_action_queue_.pop_front();
            }

            execute_system_action(task);
        }
    }

    bool run_service_action(
        const std::string &action,
        const remote_controller::SystemServiceActionConfig &svc)
    {
        auto it = set_bool_clients_.find(svc.service);
        if (it == set_bool_clients_.end() || !it->second) {
            RCLCPP_ERROR(
                this->get_logger(),
                "[RL] 系统服务客户端未初始化 action=system.%s service=%s",
                action.c_str(),
                svc.service.c_str());
            return false;
        }
        auto client = it->second;
        const auto wait_limit = std::chrono::milliseconds(std::min(svc.timeout_ms, 3000));
        if (!client->wait_for_service(wait_limit)) {
            RCLCPP_ERROR(
                this->get_logger(),
                "[RL] 常驻 RL 管理服务不可用 action=system.%s service=%s",
                action.c_str(),
                svc.service.c_str());
            return false;
        }
        std::unique_lock<std::mutex> guard(system_queue_mutex_);
        if (svc.value && (stop_pending_ || system_worker_stopping_ || start_cancelled_)) {
            return false;
        }
        auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
        req->data = svc.value;
        RCLCPP_DEBUG(
            this->get_logger(),
            "[RL] 调用系统服务 action=system.%s service=%s enable=%s",
            action.c_str(),
            svc.service.c_str(),
            svc.value ? "true" : "false");
        auto future_and_id = client->async_send_request(req);
        guard.unlock();
        const auto timeout = std::chrono::milliseconds(svc.timeout_ms);
        if (future_and_id.wait_for(timeout) != std::future_status::ready) {
            client->remove_pending_request(future_and_id);
            RCLCPP_ERROR(
                this->get_logger(),
                "[RL] 系统服务调用超时 action=system.%s service=%s timeout_ms=%d",
                action.c_str(),
                svc.service.c_str(),
                svc.timeout_ms);
            return false;
        }
        const auto resp = future_and_id.get();
        if (!resp) {
            RCLCPP_ERROR(
                this->get_logger(),
                "[RL] 系统服务返回空响应 action=system.%s service=%s",
                action.c_str(),
                svc.service.c_str());
            return false;
        }
        if (!resp->success) {
            RCLCPP_ERROR(
                this->get_logger(),
                "[RL] 系统服务拒绝或失败 action=system.%s service=%s detail=%s",
                action.c_str(),
                svc.service.c_str(),
                resp->message.c_str());
            return false;
        }
        RCLCPP_DEBUG(
            this->get_logger(),
            "[RL] 系统服务调用成功 action=system.%s service=%s detail=%s",
            action.c_str(),
            svc.service.c_str(),
            resp->message.c_str());
        return true;
    }
};

int main(int argc, const char *argv[])
{
    std::string driver_filter;
    std::string config_path;
    bool driver_debug_enabled = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--keyboard") {
            driver_filter = "keyboard";
        } else if (arg == "--driver" && i + 1 < argc) {
            driver_filter = argv[++i];
        } else if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "--DEBUG" || arg == "--debug") {
            driver_debug_enabled = true;
        }
    }

    if (config_path.empty()) {
        const auto now = std::chrono::system_clock::now();
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()) % 1000;
        const std::time_t tt = std::chrono::system_clock::to_time_t(now);
        std::tm local_tm{};
        localtime_r(&tt, &local_tm);
        char ts_buf[32];
        std::strftime(ts_buf, sizeof(ts_buf), "%Y-%m-%d %H:%M:%S", &local_tm);
        std::fprintf(
            stderr,
            "%s.%03lld [ERROR] [remote_controller] [RL] 启动失败，缺少必需参数 --config <yaml_path>\n",
            ts_buf,
            static_cast<long long>(ms.count()));
        return 1;
    }

    rclcpp::init(argc, argv);
    auto node = std::make_shared<COMPublisher>(
        config_path,
        driver_filter,
        driver_debug_enabled);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();

    return 0;
}
