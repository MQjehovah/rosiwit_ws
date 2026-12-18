// 建图会话的物理合理性判据 (纯计算)
//
// 背景 (2026-12-05, 14004361): 扩展建图时跟踪线程被打爆 -> IMU 断流 -> 激光-惯性里程计发散
// (末端速度 -1500 m/s、位姿跑到 24 km 外)。保存流程不检查会话是否正常, 把这段会话
// 并进了旧图并覆盖写盘。已有的"关键帧发散门"只拦相邻关键帧 >5 m 的跳变, 拦不住
// 速度先慢慢漂、最后才爆的过程。这里给两个通用判据:
//   1) 里程计: 前端估计速度超过机器人可能的上限 -> 发散 (锁存到会话结束);
//   2) 轨迹: 关键帧在 >= 窗口时长上的平均速度超限, 或含非有限值 -> 走不出来。
#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "slam_core/mapping_sanity.h"

using namespace rosiwit_slam;

namespace {

PoseStamped odomAt(double t, double x, double y, double vx) {
    PoseStamped p;
    p.time = t;
    p.trans = V3D(x, y, 0.0);
    p.rot = Eigen::Matrix3d::Identity();
    p.vel = V3D(vx, 0.0, 0.0);
    return p;
}

}  // namespace

// ---------------- 里程计发散锁存 ----------------

TEST(DivergenceLatch, NormalSpeedIsFine) {
    DivergenceLatch latch(5.0);
    for (int i = 0; i < 100; ++i) {
        EXPECT_FALSE(latch.feed(odomAt(0.1 * i, 0.1 * i, 0.0, 1.5)));    // 1.5 m/s 机器人正常速度
    }
    EXPECT_FALSE(latch.diverged());
}

TEST(DivergenceLatch, SpeedJustBelowLimitIsFine) {
    DivergenceLatch latch(5.0);
    EXPECT_FALSE(latch.feed(odomAt(0.0, 0.0, 0.0, 4.9)));
    EXPECT_FALSE(latch.diverged());
}

TEST(DivergenceLatch, ImpossibleSpeedLatches) {
    DivergenceLatch latch(5.0);
    // 连续 3 帧超限才锁存: 单帧尖峰 (手持甩动/一次 IMU 缺口) 不应永久丢弃整段会话.
    EXPECT_FALSE(latch.feed(odomAt(1.0, 0.0, 0.0, 1500.0)));             // 现场末端速度
    EXPECT_FALSE(latch.feed(odomAt(1.1, 0.0, 0.0, 1500.0)));
    EXPECT_TRUE(latch.feed(odomAt(1.2, 0.0, 0.0, 1500.0)));
    EXPECT_TRUE(latch.diverged());
    EXPECT_DOUBLE_EQ(latch.speed(), 1500.0);
    EXPECT_DOUBLE_EQ(latch.time(), 1.2);
}

TEST(DivergenceLatch, SingleSpeedSpikeDoesNotLatch) {
    DivergenceLatch latch(5.0);
    EXPECT_FALSE(latch.feed(odomAt(1.0, 0.0, 0.0, 9.0)));
    EXPECT_FALSE(latch.feed(odomAt(1.1, 0.1, 0.0, 1.0)));                // 恢复正常, 计数器清零
    EXPECT_FALSE(latch.feed(odomAt(1.2, 0.2, 0.0, 9.0)));
    EXPECT_FALSE(latch.feed(odomAt(1.3, 0.3, 0.0, 9.0)));
    EXPECT_FALSE(latch.feed(odomAt(1.4, 0.4, 0.0, 1.0)));
    EXPECT_FALSE(latch.diverged());
}

TEST(DivergenceLatch, LatchStaysAfterSpeedLooksNormalAgain) {
    DivergenceLatch latch(5.0);
    latch.feed(odomAt(1.0, 0.0, 0.0, 1500.0));
    latch.feed(odomAt(1.1, 0.0, 0.0, 1500.0));
    latch.feed(odomAt(1.2, 0.0, 0.0, 1500.0));
    EXPECT_FALSE(latch.feed(odomAt(1.3, 24000.0, 16000.0, 0.0)));        // 之后速度回落也不算恢复
    EXPECT_TRUE(latch.diverged());
}

TEST(DivergenceLatch, OnlyFirstTripIsReported) {
    DivergenceLatch latch(5.0);
    EXPECT_FALSE(latch.feed(odomAt(1.0, 0.0, 0.0, 9.0)));
    EXPECT_FALSE(latch.feed(odomAt(1.1, 0.0, 0.0, 9.0)));
    EXPECT_TRUE(latch.feed(odomAt(1.2, 0.0, 0.0, 9.0)));
    EXPECT_FALSE(latch.feed(odomAt(1.3, 9.0, 0.0, 99.0)));               // 日志只打一次
    EXPECT_DOUBLE_EQ(latch.speed(), 9.0);                                // 记的是触发时的速度
}

TEST(DivergenceLatch, NonFiniteLatches) {
    DivergenceLatch latch(5.0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    PoseStamped p = odomAt(1.0, nan, 0.0, 0.0);
    EXPECT_TRUE(latch.feed(p));
    EXPECT_TRUE(latch.diverged());
    PoseStamped q = odomAt(2.0, 0.0, 0.0, 0.0);
    q.rot(0, 0) = std::numeric_limits<double>::infinity();
    DivergenceLatch latch2(5.0);
    EXPECT_TRUE(latch2.feed(q));
}

TEST(DivergenceLatch, ResetClearsForTheNextSession) {
    DivergenceLatch latch(5.0);
    latch.feed(odomAt(1.0, 0.0, 0.0, 1500.0));
    latch.feed(odomAt(1.1, 0.0, 0.0, 1500.0));
    latch.feed(odomAt(1.2, 0.0, 0.0, 1500.0));
    latch.reset();
    EXPECT_FALSE(latch.diverged());
    EXPECT_FALSE(latch.feed(odomAt(0.0, 0.0, 0.0, 1.0)));
}

// ---------------- 关键帧轨迹 ----------------

TEST(TrajectoryPlausibility, WalkingTrajectoryIsPlausible) {
    std::vector<PoseStamped> kfs;
    for (int i = 0; i < 60; ++i) kfs.push_back(odomAt(0.5 * i, 0.5 * i, 0.0, 0.0));   // 1 m/s
    EXPECT_TRUE(trajectoryIsPlausible(kfs, MappingSanityConfig{}, nullptr));
}

TEST(TrajectoryPlausibility, FarKeyframesWithinASecondIsImplausible) {
    std::vector<PoseStamped> kfs;
    for (int i = 0; i < 30; ++i) kfs.push_back(odomAt(0.5 * i, 0.5 * i, 0.0, 0.0));
    kfs.push_back(odomAt(0.5 * 30, 500.0, 0.0, 0.0));            // 半秒"走"了 485 m
    kfs.push_back(odomAt(0.5 * 31, 520.0, 0.0, 0.0));            // 1 s 窗口内 ~970 m/s
    std::string why;
    EXPECT_FALSE(trajectoryIsPlausible(kfs, MappingSanityConfig{}, &why));
    EXPECT_NE(why.find("speed"), std::string::npos) << why;
}

TEST(TrajectoryPlausibility, SingleLoopCorrectionIsNotDivergence) {
    // 相邻关键帧只有 0.1 s, 回环把后一个拉了 1.5 m (15 m/s 的"瞬时速度"), 但 1 s 窗口内正常
    std::vector<PoseStamped> kfs;
    double x = 0.0;
    for (int i = 0; i <= 20; ++i) {
        if (i == 10) x += 1.5;
        kfs.push_back(odomAt(0.1 * i, x, 0.0, 0.0));
        x += 0.15;
    }
    EXPECT_TRUE(trajectoryIsPlausible(kfs, MappingSanityConfig{}, nullptr));
}

TEST(TrajectoryPlausibility, UnorderedInputIsJudgedByTime) {
    std::vector<PoseStamped> kfs;                                // 乱的顺序: 按时间排完再判
    kfs.push_back(odomAt(10.0, 0.0, 0.0, 0.0));
    kfs.push_back(odomAt(12.0, 2000.0, 0.0, 0.0));
    kfs.push_back(odomAt(11.0, 1000.0, 0.0, 0.0));
    std::string why;
    EXPECT_FALSE(trajectoryIsPlausible(kfs, MappingSanityConfig{}, &why));
    EXPECT_NE(why.find("1000"), std::string::npos) << why;       // 报出超限的平均速度
}

TEST(TrajectoryPlausibility, NonFiniteKeyframeIsImplausible) {
    std::vector<PoseStamped> kfs;
    kfs.push_back(odomAt(0.0, 0.0, 0.0, 0.0));
    kfs.push_back(odomAt(1.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0));
    EXPECT_FALSE(trajectoryIsPlausible(kfs, MappingSanityConfig{}, nullptr));
}

TEST(TrajectoryPlausibility, TooShortToJudgeIsPlausible) {
    std::vector<PoseStamped> kfs;                                // 没动 / 只有一两个关键帧
    EXPECT_TRUE(trajectoryIsPlausible(kfs, MappingSanityConfig{}, nullptr));
    kfs.push_back(odomAt(0.0, 0.0, 0.0, 0.0));
    kfs.push_back(odomAt(0.1, 0.15, 0.0, 0.0));
    EXPECT_TRUE(trajectoryIsPlausible(kfs, MappingSanityConfig{}, nullptr));
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
