// test/test_beam_extract.cpp
// 写图用的光束表的输入侧 (2026-12-27, 任务书 4.3 第 1 条): RosUtils::buildBeams 在抽稀之前从整帧
// PointCloud2 里取每束光的最近回波, 交给核心的 buildBeamTable。量程判据与 ros2PCL 相同。
#include <gtest/gtest.h>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <cmath>
#include <cstring>
#include <functional>
#include <vector>

#include "ros_interface/ros_utils.h"

namespace {

using F = sensor_msgs::msg::PointField;   // ROS2: 常量是消息结构体的静态成员

struct P {
    float x, y, z, intensity;
    uint16_t ring;
    float t;
};

sensor_msgs::msg::PointCloud2 makeCloud(const std::vector<P>& pts, bool with_time = true) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = "lidar";
    msg.height = 1;
    msg.width = static_cast<uint32_t>(pts.size());
    msg.is_bigendian = false;
    msg.is_dense = false;
    msg.point_step = 0;
    const auto add = [&](const char* name, uint8_t dt, uint32_t bytes) {
        sensor_msgs::msg::PointField f;
        f.name = name;
        f.datatype = dt;
        f.count = 1;
        f.offset = msg.point_step;
        msg.fields.push_back(f);
        msg.point_step += bytes;
    };
    add("x", F::FLOAT32, 4);
    add("y", F::FLOAT32, 4);
    add("z", F::FLOAT32, 4);
    add("intensity", F::FLOAT32, 4);
    const uint32_t ring_off = msg.point_step;
    add("ring", F::UINT16, 2);
    const uint32_t time_off = msg.point_step;
    if (with_time) add("timestamp", F::FLOAT32, 4);      // 相对帧首的秒
    msg.row_step = msg.point_step * msg.width;
    msg.data.resize(msg.row_step * msg.height);
    for (size_t i = 0; i < pts.size(); ++i) {
        uint8_t* base = msg.data.data() + i * msg.point_step;
        std::memcpy(base + 0, &pts[i].x, 4);
        std::memcpy(base + 4, &pts[i].y, 4);
        std::memcpy(base + 8, &pts[i].z, 4);
        std::memcpy(base + 12, &pts[i].intensity, 4);
        std::memcpy(base + ring_off, &pts[i].ring, 2);
        if (with_time) std::memcpy(base + time_off, &pts[i].t, 4);
    }
    return msg;
}

float rangeOf(const rosiwit_slam::Beam& b) { return std::sqrt(b.x * b.x + b.y * b.y + b.z * b.z); }

const float a = 0.3f;
// 逐点时间跨大半个周期 (100 ms): ros2PCL 的有效性检查要求跨度在扫描周期的 0.2~5 倍之内
const std::vector<P> kPts = {
    {3.f * std::cos(a), 3.f * std::sin(a), 0.f, 1.f, 7, 0.000f},
    {8.f * std::cos(a), 8.f * std::sin(a), 0.f, 2.f, 7, 0.000f},    // 同一束的远回波
    {5.f, 0.f, 0.f, 3.f, 8, 0.099f}};

TEST(BeamExtract, BuildsBeamsBeforeThinning) {
    const rosiwit_slam::BeamTable table = RosUtils::buildBeams(makeCloud(kPts), 0.5, 100.0, 100.0f, nullptr);
    ASSERT_EQ(table.beams.size(), 2u);                 // 同线同方位的两个回波归成一束
    EXPECT_NEAR(rangeOf(table.beams[0]), 3.0, 1e-4);  // 取最近回波
    EXPECT_EQ(table.carveable, 2u);
    // 时间与 ros2PCL 写进 curvature 的是同一个值: 相对帧内第一个点 (ms)
    EXPECT_NEAR(table.beams[0].t_ms, 0.0, 0.05);
    EXPECT_NEAR(table.beams[1].t_ms, 99.0, 0.05);
}

// 调用方的过滤 (例如自车盒) 删掉了最近回波: 这束光整束作废, 远处的第二个回波不能顶替成首回波。
TEST(BeamExtract, ExtraFilterInvalidatesTheBeamInsteadOfPromotingTheFarReturn) {
    const rosiwit_slam::BeamTable table = RosUtils::buildBeams(
        makeCloud(kPts), 0.5, 100.0, 100.0f,
        [](const rosiwit_slam::RawPoint& p) { return std::sqrt(p.x * p.x + p.y * p.y) < 4.0; });
    ASSERT_EQ(table.beams.size(), 2u);
    EXPECT_TRUE(table.beams[0].flags & rosiwit_slam::kBeamFiltered);
    EXPECT_FALSE(rosiwit_slam::beamHasEndpoint(table.beams[0].flags));
    EXPECT_NEAR(rangeOf(table.beams[0]), 3.0, 1e-4);  // 记的仍是被删掉的近回波
    EXPECT_EQ(table.carveable, 1u);
}

// 量程判据与 ros2PCL 相同: 裁掉的束作废。
TEST(BeamExtract, RangeFilterMatchesRos2PCL) {
    const rosiwit_slam::BeamTable table = RosUtils::buildBeams(makeCloud(kPts), 4.0, 6.0, 100.0f, nullptr);
    ASSERT_EQ(table.beams.size(), 2u);
    EXPECT_TRUE(table.beams[0].flags & rosiwit_slam::kBeamFiltered);     // 3 m 太近, 8 m 的又替不了
    EXPECT_TRUE(rosiwit_slam::beamCanCarve(table.beams[1].flags));       // 5 m
    EXPECT_EQ(table.carveable, 1u);
}

// 没有逐点时间字段时不推导 (2026-12-27 评审: 回到前半的裁定 —— 驱动没有填逐点时间 → 不出自由证据)。
// 旧行为: 按点序线性推导出时间, 这些束也能出自由证据。
TEST(BeamExtract, MissingTimeIsNotInvented) {
    const rosiwit_slam::BeamTable table = RosUtils::buildBeams(makeCloud(kPts, false), 0.5, 100.0, 100.0f, nullptr);
    ASSERT_EQ(table.beams.size(), 2u);
    for (const auto& b : table.beams) {
        EXPECT_TRUE(b.flags & rosiwit_slam::kBeamNoTime);
        EXPECT_TRUE(b.flags & rosiwit_slam::kBeamValid);       // 命中照常
    }
    EXPECT_EQ(table.carveable, 0u);
}

}  // namespace
