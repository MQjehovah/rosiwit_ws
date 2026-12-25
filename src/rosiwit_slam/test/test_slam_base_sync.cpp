// test/test_slam_base_sync.cpp
#include <gtest/gtest.h>
#include "slam_core/slam_base.h"

using namespace rosiwit_slam;

namespace {
// 最小桩:记录被同步的包
class CountingAlgo : public SlamBase {
public:
    SyncPackage last;
    void imu(double t) {
        IMUSample sample;
        sample.time = t;
        sample.acc.x() = t;
        sample.gyro.z() = -t;
        onImu(sample);
    }
    void scan(double begin, double end) {
        LidarFrame f;
        f.start_time = begin;
        f.end_time = end;
        onLidar(f);
    }
    int synced_count = 0;
    double last_end_time = -1.0;
    bool init(const std::string&) override { return true; }      // 桩:使类可实例化
    std::string name() const override { return "counting"; }     // 桩:使类可实例化
protected:
    bool onSyncedPackage(const SyncPackage& pkg, SlamOutput& out) override {
        last = pkg;
        ++synced_count;
        last_end_time = pkg.frame.end_time;
        out.has_new_pose = true;
        return true;
    }
};
}

TEST(SlamBaseSync, NoDataNoSync) {
    CountingAlgo a;
    EXPECT_EQ(a.synced_count, 0);
    EXPECT_FALSE(a.tryPopAndProcess());   // 无数据
}

TEST(SlamBaseSync, SyncsWhenImuCoversLidarSpan) {
    CountingAlgo a;
    // lidar 帧 [10.0, 10.1]
    LidarFrame f; f.start_time = 10.0; f.end_time = 10.1;
    f.cloud.reset(new CloudType);
    f.cloud->push_back(PointType{});
    a.onLidar(f);
    EXPECT_EQ(a.synced_count, 0);         // 还没有覆盖到 end_time 的 IMU

    // IMU 序列覆盖 [9.9 .. 10.1]
    for (int i = 0; i <= 5; ++i) {
        IMUSample s; s.time = 9.9 + i * 0.04; a.onImu(s);
    }
    a.tryPopAndProcess();                 // fix(b): 显式驱动同步
    EXPECT_GE(a.synced_count, 1);
    EXPECT_NEAR(a.last_end_time, 10.1, 1e-9);
}

TEST(SlamBaseSync, ForwardsOutputViaCallback) {
    CountingAlgo a;
    SlamOutput captured;
    bool got = false;
    a.setOutputCallback([&](const SlamOutput& o){ captured = o; got = true; });

    LidarFrame f; f.start_time = 1.0; f.end_time = 1.05;
    f.cloud.reset(new CloudType); f.cloud->push_back(PointType{});
    a.onLidar(f);
    for (int i = 0; i < 4; ++i) { IMUSample s; s.time = 1.0 + i*0.02; a.onImu(s); }
    a.tryPopAndProcess();                 // fix(b): 显式驱动同步
    EXPECT_TRUE(got);
    EXPECT_TRUE(captured.has_new_pose);
}

TEST(SlamBaseSync, ShortGapInterpolationKeepsBothEndpoints) {
    CountingAlgo a;
    a.imu(10.0);
    a.imu(10.1);
    a.scan(10.0, 10.1);
    ASSERT_TRUE(a.tryPopAndProcess());
    EXPECT_FALSE(a.last.frame.imu_gap);
    ASSERT_GT(a.last.imus.size(), 2u);
    EXPECT_DOUBLE_EQ(a.last.imus.front().time, 10.0);
    EXPECT_DOUBLE_EQ(a.last.imus.back().time, 10.1);
    for (const auto& imu : a.last.imus) {
        EXPECT_NEAR(imu.acc.x(), imu.time, 1e-10);
        EXPECT_NEAR(imu.gyro.z(), -imu.time, 1e-10);
    }
}

TEST(SlamBaseSync, LongGapSpansSeveralFramesAndRecovers) {
    CountingAlgo a;
    a.imu(10.0);
    a.imu(10.4);
    a.scan(10.0, 10.1);
    a.scan(10.1, 10.2);
    a.scan(10.3, 10.4);
    for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(a.tryPopAndProcess());
        EXPECT_TRUE(a.last.frame.imu_gap);
        EXPECT_LE(a.last.imus.size(), 2u);
        EXPECT_DOUBLE_EQ(a.last.imus.back().time, 10.4);
    }
    a.imu(10.5);
    a.scan(10.4, 10.5);
    ASSERT_TRUE(a.tryPopAndProcess());
    EXPECT_FALSE(a.last.frame.imu_gap);
    EXPECT_DOUBLE_EQ(a.last.imus.front().time, 10.4);
}

TEST(SlamBaseSync, AfterDropWaitsForNextEndWithoutConsumingImu) {
    CountingAlgo a;
    a.setDropOnImuGap(true);
    a.scan(10.0, 10.1);
    a.scan(10.1, 10.2);
    for (int i = 0; i <= 16; ++i) a.imu(10.1 + i * 0.005);
    EXPECT_FALSE(a.tryPopAndProcess());
    EXPECT_EQ(a.syncStats().drop_gap, 1u);
    EXPECT_EQ(a.syncStats().imu_buf, 17u);
    EXPECT_EQ(a.syncStats().lidar_buf, 1u);
    a.imu(10.2);
    ASSERT_TRUE(a.tryPopAndProcess());
    EXPECT_DOUBLE_EQ(a.last_end_time, 10.2);
    EXPECT_DOUBLE_EQ(a.last.imus.back().time, 10.2);
}

TEST(SlamBaseSync, DropCountsLastFrameAndResetForgetsPreviousSession) {
    CountingAlgo a;
    a.setDropOnImuGap(true);
    a.imu(10.0);
    a.imu(10.4);
    a.scan(10.1, 10.2);
    EXPECT_FALSE(a.tryPopAndProcess());
    EXPECT_EQ(a.syncStats().drop_gap, 1u);
    a.clearBuffers();
    a.imu(1.0);
    a.imu(1.1);
    a.scan(1.0, 1.1);
    ASSERT_TRUE(a.tryPopAndProcess());
    EXPECT_FALSE(a.last.frame.imu_gap);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
