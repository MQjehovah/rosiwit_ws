// 跟踪线程健康度 (纯计算, 无 ROS)
//
// 背景 (2026-12-05, 14004361): 扩展建图一动车, 跑激光-惯性里程计的跟踪线程被别的线程
// 拿着它的锁拖住, 输入队列打满、IMU 成百地丢, 里程计发散。当时只有一行 INFO 统计,
// 没有任何告警; 也没有数据能区分"等锁"和"自己慢"。
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <string>
#include <thread>

#include "engine/tracking_health.h"

using namespace rosiwit_slam_ros1;

TEST(TrackingHealth, HealthyWindowIsNotOverloaded) {
    TrackingWindow w;                     // 不丢帧, 积压个位数
    w.peak = 7;
    w.pending = 2;
    EXPECT_FALSE(trackingOverloaded(w, 512));
}

TEST(TrackingHealth, DroppedFramesMeanOverloaded) {
    TrackingWindow w;
    w.dropped = 1;                        // 丢一帧就是被打爆: IMU 断了积分就错
    EXPECT_TRUE(trackingOverloaded(w, 512));
    w.dropped = 0;
    w.cleared = 0;
    w.peak = 0;
    EXPECT_FALSE(trackingOverloaded(w, 512));
}

TEST(TrackingHealth, BacklogAtQuarterCapacityMeansOverloaded) {
    TrackingWindow w;
    w.peak = 128;                         // 512 的 1/4: 再不恢复马上就丢
    EXPECT_TRUE(trackingOverloaded(w, 512));
}

TEST(TrackingHealth, BacklogJustBelowQuarterIsNotOverloaded) {
    TrackingWindow w;
    w.peak = 127;
    EXPECT_FALSE(trackingOverloaded(w, 512));
}

TEST(TrackingHealth, AlarmLevelScalesWithCapacity) {
    EXPECT_EQ(trackingBacklogAlarmLevel(512), 128u);
    EXPECT_EQ(trackingBacklogAlarmLevel(64), 16u);
    EXPECT_EQ(trackingBacklogAlarmLevel(3), 1u);    // 容量太小也要有个下限
}

TEST(TrackingHealth, ExplicitClearIsNotOverload) {
    TrackingWindow w;
    w.cleared = 300;                      // 切模式/重建时主动丢掉的积压, 是有意为之
    w.pending = 0;
    w.peak = 0;
    EXPECT_FALSE(trackingOverloaded(w, 512));
}

TEST(TrackingHealth, MeterAccumulatesWaitAndBusyPerWindow) {
    TrackingMeter m;
    m.addWait(3.0);
    m.addWait(7.0);
    m.addBusy(1.0);
    m.addBusy(4.0);
    m.addBusy(0.5);
    m.addImu();
    m.addImu();
    m.addLidar();
    const TrackingWindow w = m.take(/*pending=*/5, /*dropped=*/2, /*cleared=*/1);
    EXPECT_DOUBLE_EQ(w.wait_ms_sum, 10.0);
    EXPECT_DOUBLE_EQ(w.wait_ms_max, 7.0);
    EXPECT_DOUBLE_EQ(w.busy_ms_sum, 5.5);
    EXPECT_DOUBLE_EQ(w.busy_ms_max, 4.0);
    EXPECT_EQ(w.pending, 5u);
    EXPECT_EQ(w.dropped, 2u);
    EXPECT_EQ(w.cleared, 1u);
    EXPECT_EQ(w.imu, 2u);
    EXPECT_EQ(w.lidar, 1u);

    const TrackingWindow w2 = m.take(0, 0, 0);   // 新窗口从零开始
    EXPECT_DOUBLE_EQ(w2.wait_ms_sum, 0.0);
    EXPECT_DOUBLE_EQ(w2.wait_ms_max, 0.0);
    EXPECT_DOUBLE_EQ(w2.busy_ms_sum, 0.0);
    EXPECT_DOUBLE_EQ(w2.busy_ms_max, 0.0);
    EXPECT_EQ(w2.imu, 0u);
}

TEST(TrackingHealth, MeterTracksBacklogPeak) {
    TrackingMeter m;
    m.noteQueueSize(3);
    m.noteQueueSize(10);
    m.noteQueueSize(2);
    EXPECT_EQ(m.take(2, 0, 0).peak, 10u);
    EXPECT_EQ(m.take(0, 0, 0).peak, 0u);        // 峰值也是按窗口算的
}

TEST(TrackingHealth, MeterMeasuresOwnCpuAndWallTime) {
    TrackingMeter m;
    m.take(0, 0, 0);                            // 从这里开始计
    volatile double x = 0.0;
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(30);
    for (int i = 0; std::chrono::steady_clock::now() < until; ++i) {
        x = x + std::sin(static_cast<double>(i)) * 0.5;   // 纯 CPU 空转
    }
    const TrackingWindow w = m.take(0, 0, 0);
    EXPECT_GE(w.window_ms, 25.0);               // 墙钟
    EXPECT_GT(w.cpu_ms, 5.0);                   // 自己真用到的 CPU
    EXPECT_LT(w.cpu_ms, 400.0);
}

TEST(TrackingHealth, AlarmLineCarriesTheFacts) {
    TrackingWindow w;
    w.dropped = 12;
    w.pending = 512;
    w.peak = 512;
    w.wait_ms_max = 610.5;
    w.wait_ms_sum = 802.26;                     // 避开舍入中点 (802.25 会按偶舍入成 802.2)
    w.busy_ms_max = 18.0;
    w.busy_ms_sum = 220.0;
    w.cpu_ms = 95.5;
    w.window_ms = 6492.0;
    w.imu = 28;
    w.lidar = 1;
    const std::string s = describeTracking(w, 512);
    const char* parts[] = {
        "dropped=12", "pending=512/512", "peak=512",
        "core_lock_wait_ms=610.5/802.3", "busy_ms=18.0/220.0", "cpu_ms=95.5",
        "window_ms=6492.0", "imu+28", "lidar+1",
    };
    for (const char* p : parts) {
        EXPECT_NE(s.find(p), std::string::npos) << "告警行缺: " << p << "\n实际: " << s;
    }
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
