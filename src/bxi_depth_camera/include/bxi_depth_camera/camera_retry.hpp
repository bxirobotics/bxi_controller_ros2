#pragma once

#include <algorithm>
#include <chrono>
#include <optional>

namespace bxi_depth_camera
{

struct CameraRetry {
    using Clock = std::chrono::steady_clock;
    static constexpr unsigned max_retries = 5;
    unsigned scheduled = 0;
    std::optional<Clock::time_point> deadline;

    std::optional<double> schedule(Clock::time_point now, double initial_seconds)
    {
        if (scheduled == max_retries) {
            deadline.reset();
            return std::nullopt;
        }
        const double seconds = std::min(initial_seconds * (1U << scheduled), 32.0);
        ++scheduled;
        deadline = now + std::chrono::duration_cast<Clock::duration>(
                             std::chrono::duration<double>(seconds));
        return seconds;
    }

    bool due(Clock::time_point now) const { return deadline && now >= *deadline; }
};

} // namespace bxi_depth_camera
