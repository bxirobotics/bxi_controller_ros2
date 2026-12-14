#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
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
            (void)rcutils_logging_set_logger_level(
                this->get_logger().get_name(),
                RCUTILS_LOG_SEVERITY_DEBUG);
        }
        print_config_diagnostics(mapper_.config());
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
    }

    ~COMPublisher()
    {
        if (input_manager_) {
            input_manager_->stop();
        }
        {
            const std::lock_guard<std::mutex> guard(system_queue_mutex_);
            system_worker_stopping_ = true;
        }
        system_queue_cv_.notify_all();
        if (system_action_thread_.joinable()) {
            system_action_thread_.join();
        }
    }

private:
    struct PendingSystemAction {
        std::string action;
        std::vector<std::string> commands;
        bool reset_motion_after = false;
    };

    mutable std::mutex lock_;
    InputMapper mapper_;
    std::unique_ptr<remote_controller::InputDeviceManager> input_manager_;
    std::map<std::string, bool> system_mutex_locked_;
    std::set<std::string> pending_acquire_mutexes_;
    std::mutex system_queue_mutex_;
    std::condition_variable system_queue_cv_;
    std::deque<PendingSystemAction> system_action_queue_;
    bool system_worker_stopping_ = false;
    std::thread system_action_thread_;
    bool has_last_published_payload_ = false;
    communication::msg::MotionCommands last_published_payload_;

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
        const bool must_publish_safe_command = input_manager_ && input_manager_->tick();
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
        if (publish_on_change) {
            if (!must_publish_safe_command &&
                has_last_published_payload_ && message == last_published_payload_) {
                return;
            }

            last_published_payload_ = message;
            has_last_published_payload_ = true;
        }

        message.header.stamp = this->now();
        message.header.frame_id = "remote_controller";
        com_pub_->publish(message);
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
            const std::string blocked_by = blocking_system_mutex_locked(action);
            if (!blocked_by.empty()) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[RL] 操作已在执行或目标已运行，忽略重复按键 action=system.%s group=%s",
                    action.c_str(),
                    blocked_by.c_str());
                return;
            }

            const auto &system_commands = mapper_.config().system_commands;
            const auto command_it = system_commands.find(action);
            if (command_it == system_commands.end()) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[RL] 忽略未知系统动作 action=system.%s",
                    action.c_str());
                return;
            }
            task.commands = command_it->second;
            task.reset_motion_after = mapper_.config().reset_motion_after_system.count(action) > 0;
            for (const auto &mutex : mapper_.config().system_mutexes) {
                if (mutex.acquire == action) {
                    pending_acquire_mutexes_.insert(mutex.name);
                }
            }
        }

        {
            const std::lock_guard<std::mutex> queue_guard(system_queue_mutex_);
            if (system_worker_stopping_) {
                return;
            }
            system_action_queue_.push_back(std::move(task));
        }
        system_queue_cv_.notify_one();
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

            const auto action_started = std::chrono::steady_clock::now();
            const bool ok = run_commands(task.action, task.commands);
            const auto dur_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - action_started).count();

            const std::lock_guard<std::mutex> guard(lock_);
            for (const auto &mutex : mapper_.config().system_mutexes) {
                if (mutex.acquire == task.action) {
                    pending_acquire_mutexes_.erase(mutex.name);
                }
            }
            if (ok) {
                update_system_mutexes_locked(task.action);
                RCLCPP_INFO(
                    this->get_logger(),
                    "[RL] 系统动作执行完成 action=system.%s dur_ms=%lld",
                    task.action.c_str(),
                    static_cast<long long>(dur_ms));
            } else {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "[RL] 系统动作执行失败，保留原状态 action=system.%s dur_ms=%lld",
                    task.action.c_str(),
                    static_cast<long long>(dur_ms));
            }
            if (task.reset_motion_after) {
                mapper_.reset_motion();
            }
        }
    }

    std::string blocking_system_mutex_locked(const std::string &action) const
    {
        for (const auto &mutex : mapper_.config().system_mutexes) {
            if (mutex.acquire != action) {
                continue;
            }
            if (pending_acquire_mutexes_.count(mutex.name) > 0) {
                return mutex.name;
            }
            const auto lock_it = system_mutex_locked_.find(mutex.name);
            if (lock_it != system_mutex_locked_.end() && lock_it->second) {
                return mutex.name;
            }
        }
        return "";
    }

    void update_system_mutexes_locked(const std::string &action)
    {
        for (const auto &mutex : mapper_.config().system_mutexes) {
            if (mutex.release == action) {
                system_mutex_locked_[mutex.name] = false;
            }
            if (mutex.acquire == action) {
                system_mutex_locked_[mutex.name] = true;
            }
        }
    }

    bool run_commands(const std::string &action, const std::vector<std::string> &commands)
    {
        for (const auto &command : commands) {
            const int ret = std::system(command.c_str());
            if (ret == -1 || !WIFEXITED(ret) || WEXITSTATUS(ret) != 0) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "[RL] 系统命令执行失败 action=system.%s status=%d cmd=%s",
                    action.c_str(),
                    ret,
                    command.c_str());
                return false;
            }
        }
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
        fprintf(stderr, "[ERROR] [RL] 启动失败，缺少必需参数 --config <yaml_path>\n");
        return 1;
    }

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<COMPublisher>(
        config_path,
        driver_filter,
        driver_debug_enabled));
    rclcpp::shutdown();

    return 0;
}
