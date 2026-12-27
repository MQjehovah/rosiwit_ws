// test/test_beam_extract.cpp
// 写图用的光束表的输入侧 (2026-12-27, 任务书 4.3 第 1 条): 在抽稀和过滤之前, 从整帧 PointCloud2 里取
// 每个点的坐标、线号和采样时间, 交给核心的 buildBeamTable。接口层只做字段提取; 这里的点云是手拼的。
#include <gtest/gtest.h>

#include <sensor_msgs/PointCloud2.h>

#include <cmath>
#include <cstring>
#include <functional>
#include <vector>

#include "engine/beam_extract.h"

namespace {

struct P {
    float x, y, z, intensity;
    uint16_t ring;
    double t;
};

sensor_msgs::PointCloud2 makeCloud(const std::vector<P>& pts, bool with_ring, bool with_time) {
    sensor_msgs::PointCloud2 msg;
    msg.header.frame_id = "lidar";
    msg.height = 1;
    msg.width = static_cast<uint32_t>(pts.size());
    msg.is_bigendian = false;
    msg.is_dense = false;
    msg.point_step = 0;
    const auto add = [&](const char* name, uint8_t dt) {
        sensor_msgs::PointField f;
        f.name = name;
        f.datatype = dt;
        f.count = 1;
        f.offset = msg.point_step;
        msg.fields.push_back(f);
        msg.point_step += (dt == sensor_msgs::PointField::FLOAT64) ? 8 : (dt == sensor_msgs::PointField::FLOAT32) ? 4 : 2;
    };
    add("x", sensor_msgs::PointField::FLOAT32);
    add("y", sensor_msgs::PointField::FLOAT32);
    add("z", sensor_msgs::PointField::FLOAT32);
    add("intensity", sensor_msgs::PointField::FLOAT32);
    const int ring_off = static_cast<int>(msg.point_step);
    if (with_ring) add("ring", sensor_msgs::PointField::UINT16);
    const int time_off = static_cast<int>(msg.point_step);
    if (with_time) add("timestamp", sensor_msgs::PointField::FLOAT64);
    msg.row_step = msg.point_step * msg.width;
    msg.data.resize(msg.row_step * msg.height);
    for (size_t i = 0; i < pts.size(); ++i) {
        uint8_t* base = msg.data.data() + i * msg.point_step;
        std::memcpy(base + 0, &pts[i].x, 4);
        std::memcpy(base + 4, &pts[i].y, 4);
        std::memcpy(base + 8, &pts[i].z, 4);
        std::memcpy(base + 12, &pts[i].intensity, 4);
        if (with_ring) std::memcpy(base + ring_off, &pts[i].ring, 2);
        if (with_time) std::memcpy(base + time_off, &pts[i].t, 8);
    }
    return msg;
}

float rangeOf(const rosiwit_slam::Beam& b) { return std::sqrt(b.x * b.x + b.y * b.y + b.z * b.z); }

const std::function<bool(const rosiwit_slam::RawPoint&)> kKeepAll = [](const rosiwit_slam::RawPoint&) { return false; };

// 万集式的点云: x,y,z,intensity,ring,timestamp(FLOAT64, 相对帧首的秒)。
TEST(BeamExtract, ReadsRingAndTimeBeforeThinning) {
    const float a = 0.3f;
    const std::vector<P> pts = {
        {3.f * std::cos(a), 3.f * std::sin(a), 0.f, 1.f, 7, 0.010},
        {8.f * std::cos(a), 8.f * std::sin(a), 0.f, 2.f, 7, 0.010},    // 同一束的远回波
        {5.f, 0.f, 0.f, 3.f, 8, 0.020}};
    const sensor_msgs::PointCloud2 msg = makeCloud(pts, true, true);
    std::vector<rosiwit_slam::RawPoint> raw;
    ASSERT_TRUE(rosiwit_slam_ros1::extractRawPoints(msg, 100.0, raw));
    ASSERT_EQ(raw.size(), 3u);
    EXPECT_EQ(raw[0].ring, 7u);
    EXPECT_EQ(raw[2].ring, 8u);
    EXPECT_NEAR(raw[0].t_ms, 10.0, 1e-3);
    EXPECT_NEAR(raw[2].t_ms, 20.0, 1e-3);
    const rosiwit_slam::BeamTable table = rosiwit_slam::buildBeamTable(raw.data(), raw.size(), kKeepAll);
    ASSERT_EQ(table.beams.size(), 2u);                                   // 同线同方位的两个回波归成一束
    EXPECT_NEAR(rangeOf(table.beams[0]), 3.0, 1e-4);                    // 取最近回波
    EXPECT_EQ(table.carveable, 2u);
}

// 没有 ring: 无法证明首回波, 每个点自成一束, 只支持命中。没有时间字段也不给扫描周期: 时间未知。
TEST(BeamExtract, MissingRingOrTimeIsReportedNotInvented) {
    const std::vector<P> pts = {{3.f, 0.f, 0.f, 1.f, 7, 0.010}, {0.f, 4.f, 0.f, 2.f, 8, 0.020}};
    std::vector<rosiwit_slam::RawPoint> raw;
    ASSERT_TRUE(rosiwit_slam_ros1::extractRawPoints(makeCloud(pts, false, true), 100.0, raw));
    rosiwit_slam::BeamTable table = rosiwit_slam::buildBeamTable(raw.data(), raw.size(), kKeepAll);
    ASSERT_EQ(table.beams.size(), 2u);
    for (const auto& b : table.beams) {
        EXPECT_TRUE(b.flags & rosiwit_slam::kBeamNoRing);
        EXPECT_FALSE(rosiwit_slam::beamCanCarve(b.flags));
    }
    ASSERT_TRUE(rosiwit_slam_ros1::extractRawPoints(makeCloud(pts, true, false), 0.0, raw));
    EXPECT_TRUE(std::isnan(raw[0].t_ms));
    table = rosiwit_slam::buildBeamTable(raw.data(), raw.size(), kKeepAll);
    ASSERT_EQ(table.beams.size(), 2u);
    for (const auto& b : table.beams) EXPECT_TRUE(b.flags & rosiwit_slam::kBeamNoTime);
    EXPECT_EQ(table.carveable, 0u);
}

// 没有 timestamp 时不推导逐点时间, 即使给了扫描周期 (2026-12-27 评审: 回到前半的裁定 —— 驱动没有填
// 逐点时间 → 不出自由证据)。束带 kBeamNoTime, 只支持命中; 跟踪点云的去畸变不受影响 (它自己按方位角推导)。
// 旧行为: 按方位角和周期推导出时间, 这样的束也能出自由证据。
TEST(BeamExtract, MissingTimeIsNotSynthesizedEvenWithScanPeriod) {
    const std::vector<P> pts = {{1.f, 0.f, 0.f, 1.f, 0, 0.0}, {0.f, 1.f, 0.f, 2.f, 0, 0.0}};
    std::vector<rosiwit_slam::RawPoint> raw;
    ASSERT_TRUE(rosiwit_slam_ros1::extractRawPoints(makeCloud(pts, true, false), 100.0, raw));
    ASSERT_EQ(raw.size(), 2u);
    EXPECT_TRUE(std::isnan(raw[0].t_ms));
    EXPECT_TRUE(std::isnan(raw[1].t_ms));
    const rosiwit_slam::BeamTable table = rosiwit_slam::buildBeamTable(raw.data(), raw.size(), kKeepAll);
    ASSERT_EQ(table.beams.size(), 2u);
    for (const auto& b : table.beams) EXPECT_TRUE((b.flags & rosiwit_slam::kBeamNoTime) && (b.flags & rosiwit_slam::kBeamValid));
    EXPECT_EQ(table.carveable, 0u);
}

// 坐标不是标准的 FLOAT32 x/y/z: 取不了 (返回 false), 调用方就不带光束表。
TEST(BeamExtract, NonStandardLayoutIsRefused) {
    const std::vector<P> pts = {{3.f, 0.f, 0.f, 1.f, 7, 0.010}};
    sensor_msgs::PointCloud2 msg = makeCloud(pts, true, true);
    msg.fields[0].datatype = sensor_msgs::PointField::FLOAT64;
    std::vector<rosiwit_slam::RawPoint> raw;
    EXPECT_FALSE(rosiwit_slam_ros1::extractRawPoints(msg, 100.0, raw));
}

}  // namespace

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
