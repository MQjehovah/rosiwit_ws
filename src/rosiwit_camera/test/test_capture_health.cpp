#include <gtest/gtest.h>

#include "rosiwit_camera/capture_health.h"

TEST(CaptureHealth, ReopenAfterConsecutiveFailures) {
    rosiwit_camera::ReadFailurePolicy policy;
    policy.reopen_threshold = 5;
    for (int i = 0; i < 4; ++i) {
        EXPECT_FALSE(policy.onFailure());
    }
    EXPECT_TRUE(policy.onFailure());
    policy.onSuccess();
    EXPECT_FALSE(policy.onFailure());
}

TEST(CaptureHealth, Fourcc) {
    const int mjpg = ('M') | ('J' << 8) | ('P' << 16) | ('G' << 24);
    EXPECT_EQ(rosiwit_camera::fourccToString(mjpg), "MJPG");
    EXPECT_TRUE(rosiwit_camera::isMjpgFourcc(mjpg));

    const int yuyv = ('Y') | ('U' << 8) | ('Y' << 16) | ('V' << 24);
    EXPECT_EQ(rosiwit_camera::fourccToString(yuyv), "YUYV");
    EXPECT_FALSE(rosiwit_camera::isMjpgFourcc(yuyv));
}
