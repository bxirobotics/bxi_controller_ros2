#include "bxi_depth_camera/camera_retry.hpp"
#include "bxi_depth_camera/types.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace bxi_depth_camera
{
namespace
{

TEST(CameraRetry, WaitsFromEachFailureAndStopsAfterFiveRetries)
{
    using namespace std::chrono_literals;
    CameraRetry retry;
    CameraRetry::Clock::time_point now{};
    for (const int seconds : { 2, 4, 8, 16, 32 }) {
        const auto delay = std::chrono::seconds(seconds);
        EXPECT_EQ(retry.schedule(now, 2.0), seconds);
        EXPECT_FALSE(retry.due(now + delay - 1ms));
        EXPECT_TRUE(retry.due(now + delay));
        now += delay + 3s; // The next start attempt itself took time.
    }
    EXPECT_FALSE(retry.schedule(now, 2.0));
    EXPECT_FALSE(retry.due(now + 24h));
}

TEST(CameraRetry, KeepsTheConfiguredInitialIntervalAndCapsTheDelay)
{
    CameraRetry retry;
    for (const double seconds : { 5.0, 10.0, 20.0, 32.0, 32.0 }) {
        EXPECT_EQ(retry.schedule({}, 5.0), seconds);
    }
}

TEST(ProfileParsing, AcceptsCommaAndCrossForms)
{
    const auto comma = parse_profile("640,480,30", "profile");
    EXPECT_EQ(comma.width, 640);
    EXPECT_EQ(comma.height, 480);
    EXPECT_EQ(comma.fps, 30);

    const auto cross = parse_profile("848x480x60", "profile");
    EXPECT_EQ(cross.width, 848);
    EXPECT_EQ(cross.height, 480);
    EXPECT_EQ(cross.fps, 60);
}

TEST(ProfileParsing, SupportsOnlyCompleteAutomaticProfile)
{
    EXPECT_TRUE(parse_profile("0,0,0", "profile").automatic());
    EXPECT_THROW(parse_profile("0,480,30", "profile"), std::invalid_argument);
    EXPECT_THROW(parse_profile("640,480", "profile"), std::invalid_argument);
}

TEST(NameValidation, ProducesStableTopicAndNodeTokens)
{
    EXPECT_EQ(camera_name_token("head_depth_camera"), "head_depth_camera");
    EXPECT_EQ(topic_token("CP0F4630000L"), "SN_CP0F4630000L");
    EXPECT_EQ(node_token("349422070502"), "camera_SN_349422070502");
    EXPECT_THROW(camera_name_token("head-depth-camera"), std::invalid_argument);
    EXPECT_THROW(topic_token("serial/with/slash"), std::invalid_argument);
}

TEST(ConfigValidation, EnforcesDependentStreams)
{
    CameraConfig config;
    config.enable_color = false;
    config.align_depth = true;
    EXPECT_THROW(config.validate(), std::invalid_argument);

    config.align_depth = false;
    config.enable_depth = false;
    config.pointcloud_enabled = true;
    EXPECT_THROW(config.validate(), std::invalid_argument);
}

TEST(ConfigValidation, RejectsInvalidRatesAndTimeouts)
{
    CameraConfig config;
    config.pointcloud_max_fps = 0.0;
    EXPECT_THROW(config.validate(), std::invalid_argument);
    config.pointcloud_max_fps = 10.0;
    config.device_timeout_sec = -1.0;
    EXPECT_THROW(config.validate(), std::invalid_argument);
}

TEST(ConfigValidation, RejectsUnknownQos)
{
    CameraConfig config;
    config.color_qos = "FAST_BUT_FAKE";
    EXPECT_THROW(config.validate(), std::invalid_argument);
}

TEST(ConfigValidation, EnforcesRgbdDependencies)
{
    CameraConfig config;
    config.enable_rgbd = true;
    EXPECT_THROW(config.validate(), std::invalid_argument);

    config.enable_sync = true;
    config.align_depth = true;
#if BXI_DEPTH_CAMERA_HAS_RGBD_MSG
    EXPECT_NO_THROW(config.validate());
#else
    EXPECT_THROW(config.validate(), std::invalid_argument);
#endif
}

TEST(ConfigValidation, EnforcesImuSyncDependencies)
{
    CameraConfig config;
    config.imu_sync_method = "COPY";
    EXPECT_THROW(config.validate(), std::invalid_argument);

    config.enable_gyro = true;
    config.enable_accel = true;
    EXPECT_NO_THROW(config.validate());

    config.imu_sync_method = "BAD_SYNC";
    EXPECT_THROW(config.validate(), std::invalid_argument);
}

} // namespace
} // namespace bxi_depth_camera
