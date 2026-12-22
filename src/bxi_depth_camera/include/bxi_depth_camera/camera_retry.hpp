#pragma once

#include <algorithm>
#include <cctype>
#include <chrono>
#include <optional>
#include <string>

namespace bxi_depth_camera
{

inline bool is_usb_or_hardware_fault(const std::string &reason)
{
    std::string lower;
    lower.reserve(reason.size());
    for (unsigned char ch : reason) {
        lower.push_back(static_cast<char>(std::tolower(ch)));
    }
    static constexpr const char *kPatterns[] = {
        "errno=110",
        "errno=71",
        "errno=5",
        "errno=19",
        "timed out",
        "protocol error",
        "input/output error",
        "no such device",
        "uvcioc_ctrl_query",
        "vidioc_s_ctrl",
        "xioctl",
        "set_xu",
        "stream_timeout",
        "no longer present",
        "failed to set power state",
    };
    for (const char *pattern : kPatterns) {
        if (lower.find(pattern) != std::string::npos) {
            return true;
        }
    }
    return false;
}

struct CameraRetry {
    using Clock = std::chrono::steady_clock;
    static constexpr unsigned max_retries = 5;
    unsigned scheduled = 0;
    bool halted = false;
    std::optional<Clock::time_point> deadline;

    void halt()
    {
        halted = true;
        deadline.reset();
    }

    std::optional<double> schedule(Clock::time_point now, double initial_seconds)
    {
        if (halted || scheduled == max_retries) {
            halted = true;
            deadline.reset();
            return std::nullopt;
        }
        const double seconds = std::min(initial_seconds * (1U << scheduled), 32.0);
        ++scheduled;
        deadline = now + std::chrono::duration_cast<Clock::duration>(
                             std::chrono::duration<double>(seconds));
        return seconds;
    }

    bool due(Clock::time_point now) const { return !halted && deadline && now >= *deadline; }
};

} // namespace bxi_depth_camera
