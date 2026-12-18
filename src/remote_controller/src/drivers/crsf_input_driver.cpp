#include "remote_controller/drivers/input_driver.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fcntl.h>
#include <iomanip>
#include <mutex>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include "remote_controller/drivers/crsf_frame_parser.hpp"

namespace remote_controller {
namespace {

constexpr int kDefaultBaudRate = 460800;
constexpr int kDefaultChannelMin = 172;
constexpr int kDefaultChannelMax = 1811;
constexpr int kElrsHybridWideChannelMin = 172;
constexpr int kElrsHybridWideChannelMax = 1811;
constexpr std::chrono::milliseconds kRetryInterval(100);

struct XboxElrsState {
    std::uint16_t buttons = 0;
    std::uint8_t hat = 0;
    std::uint8_t left_x = 0;
    std::uint8_t left_y = 0;
    std::uint8_t right_x = 0;
    std::uint8_t right_y = 0;
};

enum XboxElrsButton : std::uint16_t {
    kXboxElrsButtonA = 1u << 0,
    kXboxElrsButtonB = 1u << 1,
    kXboxElrsButtonX = 1u << 3,
    kXboxElrsButtonY = 1u << 4,
    kXboxElrsButtonLb = 1u << 6,
    kXboxElrsButtonRb = 1u << 7,
    kXboxElrsButtonRStick = 1u << 10,
    kXboxElrsButtonBack = 1u << 11,
    kXboxElrsButtonLStick = 1u << 13,
    kXboxElrsButtonStart = 1u << 14,
};

speed_t baud_to_termios_speed(int baud_rate)
{
    switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
#ifdef B230400
    case 230400: return B230400;
#endif
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B500000
    case 500000: return B500000;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default:
        throw std::runtime_error("unsupported CRSF baud_rate: " + std::to_string(baud_rate));
    }
}

int option_int(
    const InputDeviceConfig &config,
    const std::string &name,
    int fallback,
    const std::string &legacy_name = "")
{
    const auto find_option = [&config](const std::string &option_name) {
        return config.options.find(option_name);
    };
    auto option = find_option(name);
    if (option == config.options.end() && !legacy_name.empty()) {
        option = find_option(legacy_name);
    }
    if (option == config.options.end()) {
        return fallback;
    }

    std::size_t parsed = 0;
    const int value = std::stoi(option->second, &parsed);
    if (parsed != option->second.size()) {
        throw std::runtime_error(
            "CRSF option '" + name + "' must be an integer: " + option->second);
    }
    return value;
}

std::int64_t steady_now_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::uint16_t crsf_to_elrs_uint10(std::uint16_t value)
{
    if (value < kElrsHybridWideChannelMin) {
        value = kElrsHybridWideChannelMin;
    } else if (value > kElrsHybridWideChannelMax) {
        value = kElrsHybridWideChannelMax;
    }

    const std::int32_t result =
        (((static_cast<std::int32_t>(value) - kElrsHybridWideChannelMin) *
          1023 * 2 / (kElrsHybridWideChannelMax - kElrsHybridWideChannelMin)) + 1) /
        2;
    return static_cast<std::uint16_t>(result);
}

XboxElrsState decode_xbox_elrs_state(const CrsfFrameParser::Channels &channels)
{
    const std::uint16_t word0 = crsf_to_elrs_uint10(channels[0]);
    const std::uint16_t word1 = crsf_to_elrs_uint10(channels[1]);
    const std::uint16_t word2 = crsf_to_elrs_uint10(channels[2]);
    const std::uint16_t word3 = crsf_to_elrs_uint10(channels[3]);

    XboxElrsState state;
    state.left_x = static_cast<std::uint8_t>(word0 & 0x1Fu);
    state.left_y = static_cast<std::uint8_t>((word0 >> 5) & 0x1Fu);
    state.right_x = static_cast<std::uint8_t>(word1 & 0x1Fu);
    state.right_y = static_cast<std::uint8_t>((word1 >> 5) & 0x1Fu);
    state.buttons = static_cast<std::uint16_t>(
        word2 | ((word3 & 0x3Fu) << 10));
    state.hat = static_cast<std::uint8_t>((word3 >> 6) & 0x0Fu);
    return state;
}

double normalize_quantized_axis(std::uint8_t value, std::uint8_t max_value)
{
    const double center = static_cast<double>(max_value + 1u) * 0.5;
    const double raw = static_cast<double>(value);
    const double normalized = raw >= center
        ? (raw - center) / (static_cast<double>(max_value) - center)
        : (raw - center) / center;
    return std::max(-1.0, std::min(1.0, normalized));
}

double button_value(std::uint16_t buttons, XboxElrsButton button)
{
    return (buttons & static_cast<std::uint16_t>(button)) != 0 ? 1.0 : 0.0;
}

double raw_button_value(std::uint16_t buttons, unsigned int bit)
{
    return (buttons & static_cast<std::uint16_t>(1u << bit)) != 0 ? 1.0 : 0.0;
}

double hat_direction_value(std::uint8_t hat, std::uint8_t first, std::uint8_t second,
                           std::uint8_t third)
{
    return (hat == first || hat == second || hat == third) ? 1.0 : 0.0;
}

double hat_x_value(std::uint8_t hat)
{
    if (hat == 6 || hat == 7 || hat == 8) {
        return -1.0;
    }
    if (hat == 2 || hat == 3 || hat == 4) {
        return 1.0;
    }
    return 0.0;
}

double hat_y_value(std::uint8_t hat)
{
    if (hat == 8 || hat == 1 || hat == 2) {
        return -1.0;
    }
    if (hat == 4 || hat == 5 || hat == 6) {
        return 1.0;
    }
    return 0.0;
}

class CrsfInputDriver : public InputDriverBase {
public:
    CrsfInputDriver(
        InputDeviceConfig config,
        InputMapper &mapper,
        std::mutex &mapper_lock,
        DriverOutputHandler output_handler,
        DriverLogHandler log_handler)
        : InputDriverBase(
              std::move(config),
              mapper,
              mapper_lock,
              std::move(output_handler),
              std::move(log_handler)),
          baud_rate_(option_int(config_, "baud_rate", kDefaultBaudRate, "baudrate")),
          channel_min_(option_int(config_, "channel_min", kDefaultChannelMin)),
          channel_max_(option_int(config_, "channel_max", kDefaultChannelMax)),
          probe_parser_(
              [this](const CrsfFrameParser::Channels &channels) {
                  handle_probe_frame(channels);
              },
              [this](const CrsfFrameParser::LinkStatistics &stats) {
                  handle_link_statistics(stats);
              }),
          active_parser_(
              [this](const CrsfFrameParser::Channels &channels) {
                  handle_active_frame(channels);
              },
              [this](const CrsfFrameParser::LinkStatistics &stats) {
                  handle_link_statistics(stats);
              })
    {
        if (config_.device.empty()) {
            throw std::runtime_error("CRSF input '" + config_.name + "' has no device path");
        }
        if (channel_min_ >= channel_max_) {
            throw std::runtime_error(
                "CRSF channel_min must be smaller than channel_max for input '" +
                config_.name + "'");
        }
        (void)baud_to_termios_speed(baud_rate_);
        compile_active_signals();
    }

    ~CrsfInputDriver() override
    {
        stop();
    }

    std::string name() const override
    {
        return config_.name;
    }

    bool is_available() override
    {
        if (started_) {
            return reader_open_ && has_recent_valid_frame();
        }

        refresh_probe();
        return probe_open_ && has_recent_valid_frame();
    }

    bool availability_handles_loss_timeout() const override
    {
        return true;
    }

    bool is_ready() const override
    {
        return ready_;
    }

    void debug() const override
    {
        std::array<double, CrsfFrameParser::kChannelCount> channels{};
        XboxElrsState xbox_state{};
        bool has_channels = false;
        {
            const std::lock_guard<std::mutex> guard(debug_lock_);
            has_channels = has_debug_channels_;
            channels = debug_channels_;
            xbox_state = debug_xbox_state_;
        }

        if (!has_channels) {
            log(LogLevel::kDebug, "CRSF 调试状态，尚未收到有效帧 device=" + config_.name);
            return;
        }

        std::ostringstream stream;
        stream << std::fixed << std::setprecision(3)
               << "CRSF 调试通道 device=" << config_.name;
        for (std::size_t index = 0; index < channels.size(); ++index) {
            stream << " ch" << (index + 1) << '=' << channels[index];
        }
        stream << " lx=" << normalize_quantized_axis(xbox_state.left_x, 31)
               << " ly=" << normalize_quantized_axis(xbox_state.left_y, 31)
               << " rx=" << normalize_quantized_axis(xbox_state.right_x, 31)
               << " ry=" << normalize_quantized_axis(xbox_state.right_y, 31)
               << " buttons=0x" << std::hex << std::setw(4) << std::setfill('0')
               << xbox_state.buttons << std::dec << std::setfill(' ')
               << " hat=" << static_cast<unsigned int>(xbox_state.hat);
        log(LogLevel::kDebug, stream.str());
    }

    void start() override
    {
        stop();
        int handoff_fd = -1;
        {
            const std::lock_guard<std::mutex> guard(io_lock_);
            handoff_fd = probe_fd_;
            probe_fd_ = -1;
            probe_open_ = false;
            probe_parser_.reset();
            active_fd_ = handoff_fd;
        }
        last_valid_frame_ns_ = 0;
        ready_ = false;
        reader_open_ = active_fd_ >= 0;
        clear_debug_channels();
        stop_flag_ = false;
        started_ = true;
        thread_ = std::thread(&CrsfInputDriver::run, this);
    }

    void stop() override
    {
        stop_flag_ = true;
        if (thread_.joinable()) {
            thread_.join();
        }
        started_ = false;
        reader_open_ = false;
        ready_ = false;
        last_valid_frame_ns_ = 0;
        clear_debug_channels();
        const std::lock_guard<std::mutex> guard(io_lock_);
        close_fd(active_fd_);
        close_fd(probe_fd_);
        probe_open_ = false;
        probe_parser_.reset();
        active_parser_.reset();
    }

private:
    const int baud_rate_;
    const int channel_min_;
    const int channel_max_;
    std::thread thread_;
    std::mutex io_lock_;
    mutable std::mutex debug_lock_;
    int probe_fd_ = -1;
    int active_fd_ = -1;
    CrsfFrameParser probe_parser_;
    CrsfFrameParser active_parser_;
    std::atomic<bool> started_{false};
    std::atomic<bool> reader_open_{false};
    std::atomic<bool> probe_open_{false};
    std::atomic<bool> ready_{false};
    std::atomic<std::int64_t> last_valid_frame_ns_{0};
    std::atomic<bool> link_lost_by_stats_{false};
    std::array<double, CrsfFrameParser::kChannelCount> debug_channels_{};
    XboxElrsState debug_xbox_state_{};
    bool has_debug_channels_ = false;

    void record_valid_frame()
    {
        last_valid_frame_ns_ = steady_now_ns();
    }

    bool has_recent_valid_frame() const
    {
        const std::int64_t last_valid_frame = last_valid_frame_ns_.load();
        if (last_valid_frame == 0) {
            return false;
        }
        const std::int64_t age_ns = steady_now_ns() - last_valid_frame;
        const std::int64_t timeout_ns =
            static_cast<std::int64_t>(config_.loss_timeout_ms) * 1000000LL;
        return age_ns >= 0 && age_ns <= timeout_ns;
    }

    void clear_debug_channels()
    {
        const std::lock_guard<std::mutex> guard(debug_lock_);
        debug_channels_.fill(0.0);
        debug_xbox_state_ = XboxElrsState();
        has_debug_channels_ = false;
    }

    enum class SignalKind {
        kChannel,
        kLeftX,
        kLeftY,
        kRightX,
        kRightY,
        kTriggerLeft,
        kTriggerRight,
        kNamedButtonMask,
        kRawButtonBit,
        kDpadUp,
        kDpadDown,
        kDpadLeft,
        kDpadRight,
        kHatX,
        kHatY,
        kHat,
        kConnected,
    };

    struct ActiveSignalSpec {
        SignalKind kind;
        std::uint32_t param = 0;
    };

    std::vector<ActiveSignalSpec> active_signals_;
    std::vector<std::pair<std::string, double>> frame_signals_;

    void compile_active_signals()
    {
        active_signals_.clear();
        frame_signals_.clear();
        auto register_if_used = [this](const std::string &name, SignalKind kind, std::uint32_t param = 0) {
            if (config_.raw_sources.count(name) > 0) {
                active_signals_.push_back({kind, param});
                frame_signals_.emplace_back(name, 0.0);
            }
        };
        for (std::uint32_t index = 0; index < CrsfFrameParser::kChannelCount; ++index) {
            register_if_used("crsf.channel." + std::to_string(index + 1), SignalKind::kChannel, index);
        }
        register_if_used("crsf.xbox.left_x", SignalKind::kLeftX);
        register_if_used("crsf.xbox.left_y", SignalKind::kLeftY);
        register_if_used("crsf.xbox.right_x", SignalKind::kRightX);
        register_if_used("crsf.xbox.right_y", SignalKind::kRightY);
        register_if_used("crsf.xbox.trigger_left", SignalKind::kTriggerLeft);
        register_if_used("crsf.xbox.trigger_right", SignalKind::kTriggerRight);
        register_if_used("crsf.xbox.button.a", SignalKind::kNamedButtonMask, kXboxElrsButtonA);
        register_if_used("crsf.xbox.button.b", SignalKind::kNamedButtonMask, kXboxElrsButtonB);
        register_if_used("crsf.xbox.button.x", SignalKind::kNamedButtonMask, kXboxElrsButtonX);
        register_if_used("crsf.xbox.button.y", SignalKind::kNamedButtonMask, kXboxElrsButtonY);
        register_if_used("crsf.xbox.button.lb", SignalKind::kNamedButtonMask, kXboxElrsButtonLb);
        register_if_used("crsf.xbox.button.rb", SignalKind::kNamedButtonMask, kXboxElrsButtonRb);
        register_if_used("crsf.xbox.button.back", SignalKind::kNamedButtonMask, kXboxElrsButtonBack);
        register_if_used("crsf.xbox.button.start", SignalKind::kNamedButtonMask, kXboxElrsButtonStart);
        register_if_used("crsf.xbox.button.lstick", SignalKind::kNamedButtonMask, kXboxElrsButtonLStick);
        register_if_used("crsf.xbox.button.rstick", SignalKind::kNamedButtonMask, kXboxElrsButtonRStick);
        register_if_used("crsf.xbox.button.dpad_up", SignalKind::kDpadUp);
        register_if_used("crsf.xbox.button.dpad_down", SignalKind::kDpadDown);
        register_if_used("crsf.xbox.button.dpad_left", SignalKind::kDpadLeft);
        register_if_used("crsf.xbox.button.dpad_right", SignalKind::kDpadRight);
        register_if_used("crsf.xbox.hat_x", SignalKind::kHatX);
        register_if_used("crsf.xbox.hat_y", SignalKind::kHatY);
        register_if_used("crsf.xbox.hat", SignalKind::kHat);
        for (std::uint32_t bit = 0; bit < 16; ++bit) {
            register_if_used("crsf.xbox.button." + std::to_string(bit), SignalKind::kRawButtonBit, bit);
        }
        register_if_used("crsf.connected", SignalKind::kConnected);
    }

    void cache_debug_channels(
        const CrsfFrameParser::Channels &channels,
        const XboxElrsState &xbox_state)
    {
        const std::lock_guard<std::mutex> guard(debug_lock_);
        for (std::size_t index = 0; index < channels.size(); ++index) {
            debug_channels_[index] = normalize_channel(channels[index]);
        }
        debug_xbox_state_ = xbox_state;
        has_debug_channels_ = true;
    }

    int open_serial() const
    {
        const int fd = open(config_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            return -1;
        }
        if (!configure_serial(fd)) {
            close(fd);
            return -1;
        }
        return fd;
    }

    bool configure_serial(int fd) const
    {
        struct termios settings {};
        if (tcgetattr(fd, &settings) != 0) {
            return false;
        }
        cfmakeraw(&settings);
        settings.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
        settings.c_cflag &= static_cast<tcflag_t>(~PARENB);
        settings.c_cflag &= static_cast<tcflag_t>(~CSTOPB);
        settings.c_cflag &= static_cast<tcflag_t>(~CSIZE);
        settings.c_cflag |= CS8;
#ifdef CRTSCTS
        settings.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
#endif
        settings.c_iflag &= static_cast<tcflag_t>(~(IXON | IXOFF | IXANY));
        settings.c_cc[VMIN] = 0;
        settings.c_cc[VTIME] = 0;

        const speed_t speed = baud_to_termios_speed(baud_rate_);
        if (cfsetispeed(&settings, speed) != 0 || cfsetospeed(&settings, speed) != 0) {
            return false;
        }
        if (tcsetattr(fd, TCSANOW, &settings) != 0) {
            return false;
        }
        tcflush(fd, TCIFLUSH);
        return true;
    }

    static void close_fd(int &fd)
    {
        if (fd >= 0) {
            close(fd);
            fd = -1;
        }
    }

    bool read_available(int fd, CrsfFrameParser &parser)
    {
        std::array<std::uint8_t, 512> bytes{};
        while (true) {
            const ssize_t count = read(fd, bytes.data(), bytes.size());
            if (count > 0) {
                parser.push(bytes.data(), static_cast<std::size_t>(count));
                continue;
            }
            // With VMIN=0/VTIME=0 a non-blocking tty can report a normal
            // no-data condition as a zero-length read.  Keep the descriptor
            // open so the next availability scan can receive the next CRSF
            // frame; valid-frame freshness remains the disconnect guard.
            if (count == 0) {
                return true;
            }
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                return true;
            }
            return false;
        }
    }

    void refresh_probe()
    {
        const std::lock_guard<std::mutex> guard(io_lock_);
        if (probe_fd_ < 0) {
            probe_parser_.reset();
            last_valid_frame_ns_ = 0;
            probe_fd_ = open_serial();
            probe_open_ = probe_fd_ >= 0;
            if (probe_fd_ < 0) {
                return;
            }
        }

        if (!read_available(probe_fd_, probe_parser_)) {
            close_fd(probe_fd_);
            probe_open_ = false;
            last_valid_frame_ns_ = 0;
            probe_parser_.reset();
        }
    }

    void run()
    {
        while (!stop_flag_) {
            if (active_fd_ < 0) {
                active_parser_.reset();
                last_valid_frame_ns_ = 0;
                active_fd_ = open_serial();
                reader_open_ = active_fd_ >= 0;
                if (active_fd_ < 0) {
                    std::this_thread::sleep_for(kRetryInterval);
                    continue;
                }
                log(
                    LogLevel::kDebug,
                    "已打开 CRSF 串口 device=" + config_.name +
                    " path=" + config_.device + " baud=" + std::to_string(baud_rate_));
            }

            struct pollfd pfd {};
            pfd.fd = active_fd_;
            pfd.events = POLLIN;
            const int ready = poll(&pfd, 1, 100);
            if (stop_flag_) {
                break;
            }
            if (ready == 0) {
                continue;
            }
            if (ready < 0) {
                if (errno == EINTR) {
                    continue;
                }
                log(
                    LogLevel::kError,
                    "CRSF 串口轮询失败 device=" + config_.name +
                    " path=" + config_.device + " errno=" + std::to_string(errno));
                close_fd(active_fd_);
                reader_open_ = false;
                ready_ = false;
                continue;
            }
            if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 ||
                !read_available(active_fd_, active_parser_)) {
                log(
                    LogLevel::kError,
                    "CRSF 串口连接断开 device=" + config_.name + " path=" + config_.device);
                close_fd(active_fd_);
                reader_open_ = false;
                ready_ = false;
            }
        }

        close_fd(active_fd_);
        reader_open_ = false;
        ready_ = false;
    }

    double normalize_channel(std::uint16_t value) const
    {
        const double midpoint = (static_cast<double>(channel_min_) + channel_max_) * 0.5;
        const double half_range = (static_cast<double>(channel_max_) - channel_min_) * 0.5;
        const double normalized = (static_cast<double>(value) - midpoint) / half_range;
        return std::max(-1.0, std::min(1.0, normalized));
    }

    void handle_link_statistics(const CrsfFrameParser::LinkStatistics &stats)
    {
        const bool lost = stats.uplink_link_quality == 0;
        const bool prev_lost = link_lost_by_stats_.exchange(lost);
        if (lost && !prev_lost) {
            last_valid_frame_ns_ = 0;
            log(
                LogLevel::kWarn,
                "CRSF 射频链路质量归零，屏蔽接收机 Failsafe 通道帧并等待归零站立 device=" +
                config_.name);
        } else if (!lost && prev_lost) {
            log(
                LogLevel::kInfo,
                "CRSF 射频链路质量恢复 device=" + config_.name +
                " lq=" + std::to_string(static_cast<unsigned int>(stats.uplink_link_quality)));
        }
    }

    void handle_active_frame(const CrsfFrameParser::Channels &channels)
    {
        if (link_lost_by_stats_.load()) {
            // 链路质量为 0 时接收机可能持续输出 Failsafe 通道值；丢弃不消费，
            // 让上层触发断连安全零速保持站立，防止误触按键导致下电或零力矩摔倒。
            return;
        }
        record_valid_frame();
        const XboxElrsState xbox_state = decode_xbox_elrs_state(channels);
        cache_debug_channels(channels, xbox_state);

        for (std::size_t i = 0; i < active_signals_.size(); ++i) {
            const ActiveSignalSpec &spec = active_signals_[i];
            double &out = frame_signals_[i].second;
            switch (spec.kind) {
            case SignalKind::kChannel:
                out = normalize_channel(channels[spec.param]);
                break;
            case SignalKind::kLeftX:
                out = normalize_quantized_axis(xbox_state.left_x, 31);
                break;
            case SignalKind::kLeftY:
                out = normalize_quantized_axis(xbox_state.left_y, 31);
                break;
            case SignalKind::kRightX:
                out = normalize_quantized_axis(xbox_state.right_x, 31);
                break;
            case SignalKind::kRightY:
                out = normalize_quantized_axis(xbox_state.right_y, 31);
                break;
            case SignalKind::kTriggerLeft:
                out = normalize_trigger(channels[5]);
                break;
            case SignalKind::kTriggerRight:
                out = normalize_trigger(channels[6]);
                break;
            case SignalKind::kNamedButtonMask:
                out = button_value(xbox_state.buttons, static_cast<XboxElrsButton>(spec.param));
                break;
            case SignalKind::kRawButtonBit:
                out = raw_button_value(xbox_state.buttons, spec.param);
                break;
            case SignalKind::kDpadUp:
                out = hat_direction_value(xbox_state.hat, 1, 2, 8);
                break;
            case SignalKind::kDpadDown:
                out = hat_direction_value(xbox_state.hat, 4, 5, 6);
                break;
            case SignalKind::kDpadLeft:
                out = hat_direction_value(xbox_state.hat, 6, 7, 8);
                break;
            case SignalKind::kDpadRight:
                out = hat_direction_value(xbox_state.hat, 2, 3, 4);
                break;
            case SignalKind::kHatX:
                out = hat_x_value(xbox_state.hat);
                break;
            case SignalKind::kHatY:
                out = hat_y_value(xbox_state.hat);
                break;
            case SignalKind::kHat:
                out = static_cast<double>(xbox_state.hat);
                break;
            case SignalKind::kConnected:
                out = 1.0;
                break;
            }
        }
        set_signals(frame_signals_);
        ready_ = true;
    }

    void handle_probe_frame(const CrsfFrameParser::Channels &channels)
    {
        if (link_lost_by_stats_.load()) {
            return;
        }
        record_valid_frame();
        cache_debug_channels(channels, decode_xbox_elrs_state(channels));
    }

    double normalize_trigger(std::uint16_t value) const
    {
        const double zero_to_one =
            (static_cast<double>(value) - kElrsHybridWideChannelMin) /
            static_cast<double>(kElrsHybridWideChannelMax - kElrsHybridWideChannelMin);
        const double normalized = zero_to_one * 2.0 - 1.0;
        return std::max(-1.0, std::min(1.0, normalized));
    }
};

}  // namespace

std::unique_ptr<InputDriver> create_crsf_input_driver(
    const InputDeviceConfig &config,
    InputMapper &mapper,
    std::mutex &mapper_lock,
    DriverOutputHandler output_handler,
    DriverLogHandler log_handler)
{
    return std::unique_ptr<InputDriver>(new CrsfInputDriver(
        config,
        mapper,
        mapper_lock,
        std::move(output_handler),
        std::move(log_handler)));
}

}  // namespace remote_controller
