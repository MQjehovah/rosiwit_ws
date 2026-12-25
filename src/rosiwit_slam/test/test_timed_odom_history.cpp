// test/test_timed_odom_history.cpp
//
// 带时间戳的平面里程计队列 (include/algorithms/localization/timed_odom_history.h, 2026-12-25 E06).
//
// 背景: 2D 定位 (AMCL/NDT) 的运动预测以前直接取"最新一帧轮速位姿", 而扫描是几十~几百毫秒前
// 采的; 车在动时先验就带着 v·延迟 的误差, 匹配器每帧都得把它当成修正量修回来 (既浪费修正
// 额度, 也污染"相对里程计预测的修正量"这类收敛判据). 这里验证把里程计插值到扫描时刻的规则:
// 静止 / 匀速 / 倒车转弯 (航向走最短弧) / 延迟 / 乱序 / 未来时间戳 / 采样断档 / 里程计复位.
#include <gtest/gtest.h>
#include <cmath>
#include <cstdint>

#include "algorithms/localization/timed_odom_history.h"

using namespace rosiwit_slam;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kGap = 0.5;       // 允许的最大采样间隔 (s)
constexpr double kFuture = 0.05;   // 允许略超最新样本的时间 (s)
}  // namespace

TEST(TimedOdomHistory, StationaryInterpolatesExactly) {
    TimedOdomHistory h;
    h.push(0.0, 1.0, 1.0, 0.0);
    h.push(0.4, 1.0, 1.0, 0.0);
    double x = 0.0, y = 0.0, yaw = 0.0;
    ASSERT_TRUE(h.at(0.2, kGap, kFuture, x, y, yaw));
    EXPECT_DOUBLE_EQ(x, 1.0);
    EXPECT_DOUBLE_EQ(y, 1.0);
    EXPECT_DOUBLE_EQ(yaw, 0.0);
}

TEST(TimedOdomHistory, ConstantVelocityInterpolatesLinearly) {
    TimedOdomHistory h;
    h.push(1.0, 0.40, 0.0, 0.0);
    h.push(1.1, 0.44, 0.0, 0.0);   // 0.4 m/s
    double x = 0.0, y = 0.0, yaw = 0.0;
    ASSERT_TRUE(h.at(1.05, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 0.42, 1e-12);
    EXPECT_DOUBLE_EQ(y, 0.0);
}

// 倒车 (x 减小) 同时航向从 +3.0 经过 π 转到 -3.0: 插值必须走最短弧 (≈ ±π), 不能取算术平均 0.
TEST(TimedOdomHistory, ReverseAndTurnUseShortestArc) {
    TimedOdomHistory h;
    h.push(0.0, 0.0, 0.0, 3.0);
    h.push(0.1, -0.04, 0.0, -3.0);
    double x = 0.0, y = 0.0, yaw = 0.0;
    ASSERT_TRUE(h.at(0.05, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, -0.02, 1e-12);
    EXPECT_NEAR(std::fabs(yaw), kPi, 1e-9) << "yaw=" << yaw;
}

// 扫描时间戳比最新里程计早 0.2s (处理/传输延迟): 用它两侧的样本插值, 不拿最新值.
TEST(TimedOdomHistory, DelayedScanStampUsesPastSamples) {
    TimedOdomHistory h;
    h.push(1.0, 0.40, 0.0, 0.0);
    h.push(1.2, 0.48, 0.0, 0.0);
    h.push(1.30, 0.52, 0.0, 0.0);
    double x = 0.0, y = 0.0, yaw = 0.0;
    ASSERT_TRUE(h.at(1.10, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 0.44, 1e-12);
    // 介于最后一个区间内也一样
    ASSERT_TRUE(h.at(1.25, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 0.50, 1e-12);
}

// 乱序到达的旧样本 (比队尾还早) 直接丢弃, 不污染插值.
TEST(TimedOdomHistory, OutOfOrderSamplesAreDropped) {
    TimedOdomHistory h;
    h.push(1.0, 0.40, 0.0, 0.0);
    h.push(0.9, 99.0, 99.0, 1.0);   // 迟到的旧样本
    EXPECT_EQ(1u, h.size());
    h.push(1.1, 0.44, 0.0, 0.0);
    double x = 0.0, y = 0.0, yaw = 0.0;
    ASSERT_TRUE(h.at(1.05, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 0.42, 1e-12);
    EXPECT_DOUBLE_EQ(y, 0.0);
}

// 扫描时间戳来自"未来": 只容许 max_future 以内 (取最新样本); 更远的拒绝, 不外推.
TEST(TimedOdomHistory, FutureStampBeyondToleranceFails) {
    TimedOdomHistory h;
    h.push(1.0, 0.40, 0.0, 0.0);
    h.push(1.3, 0.52, 0.0, 0.0);
    double x = 0.0, y = 0.0, yaw = 0.0;
    EXPECT_FALSE(h.at(1.36, kGap, kFuture, x, y, yaw));
    ASSERT_TRUE(h.at(1.32, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 0.52, 1e-12);
}

// 两个样本之间断档太久: 中间的插值没有依据.
TEST(TimedOdomHistory, GapGreaterThanMaxGapFails) {
    TimedOdomHistory h;
    h.push(0.0, 0.0, 0.0, 0.0);
    h.push(1.0, 0.4, 0.0, 0.0);
    double x = 0.0, y = 0.0, yaw = 0.0;
    EXPECT_FALSE(h.at(0.5, kGap, kFuture, x, y, yaw));
    ASSERT_TRUE(h.at(1.0, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 0.4, 1e-12);
}

// 里程计复位/换坐标系 (一帧跳 15m): 断点两侧不能插值, 历史清掉后从新样本重新起算.
TEST(TimedOdomHistory, OdomJumpClearsHistory) {
    TimedOdomHistory h;
    h.push(0.0, 0.0, 0.0, 0.0);
    h.push(0.1, 15.0, 0.0, 0.0);
    ASSERT_EQ(1u, h.size());
    double x = 0.0, y = 0.0, yaw = 0.0;
    EXPECT_FALSE(h.at(0.05, kGap, kFuture, x, y, yaw));
    ASSERT_TRUE(h.at(0.1, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 15.0, 1e-12);
    h.push(0.2, 15.04, 0.0, 0.0);
    ASSERT_TRUE(h.at(0.15, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 15.02, 1e-12);
}

TEST(TimedOdomHistory, EmptyOrNonFiniteSamplesAreIgnored) {
    TimedOdomHistory h;
    double x = 0.0, y = 0.0, yaw = 0.0;
    EXPECT_FALSE(h.at(1.0, kGap, kFuture, x, y, yaw));
    h.push(1.0, std::nan(""), 0.0, 0.0);
    h.push(std::nan(""), 0.0, 0.0, 0.0);
    EXPECT_TRUE(h.empty());
    EXPECT_FALSE(h.at(1.0, kGap, kFuture, x, y, yaw));
}

// 队列有上限 (只保留最近一段): 旧样本被挤出后, 更早的时刻查不到.
TEST(TimedOdomHistory, CapsHistorySize) {
    TimedOdomHistory h;
    for (int i = 0; i < 300; ++i) h.push(0.01 * i, 0.01 * i, 0.0, 0.0);
    EXPECT_LE(h.size(), 200u);
    double x = 0.0, y = 0.0, yaw = 0.0;
    EXPECT_FALSE(h.at(0.5, kGap, kFuture, x, y, yaw)) << "最早 0.5s 的样本应已被挤出";
    ASSERT_TRUE(h.at(2.905, kGap, kFuture, x, y, yaw));
    EXPECT_NEAR(x, 2.905, 1e-9);
}

// 早于队首的时刻 (缓冲已裁掉): 拒绝.
TEST(TimedOdomHistory, TooOldStampFails) {
    TimedOdomHistory h;
    h.push(10.0, 0.0, 0.0, 0.0);
    h.push(10.1, 0.04, 0.0, 0.0);
    double x = 0.0, y = 0.0, yaw = 0.0;
    EXPECT_FALSE(h.at(9.9, kGap, kFuture, x, y, yaw));
}

// 插值不到时的回退 (ROS 层): 里程计延迟大/断档/时间戳来自未来时, 用最新样本继续推进滤波器,
// 而不是让 2D 定位静默失去运动模型. 空队列返回 false.
TEST(TimedOdomHistory, LatestReturnsNewestSample) {
    TimedOdomHistory h;
    double x = 0.0, y = 0.0, yaw = 0.0;
    EXPECT_FALSE(h.latest(x, y, yaw));
    h.push(1.0, 0.40, 0.0, 0.0);
    h.push(1.1, 0.44, 0.0, 0.1);
    ASSERT_TRUE(h.latest(x, y, yaw));
    EXPECT_NEAR(x, 0.44, 1e-12);
    EXPECT_DOUBLE_EQ(y, 0.0);
    EXPECT_DOUBLE_EQ(yaw, 0.1);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
