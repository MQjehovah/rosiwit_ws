// test/test_lidar_beams.cpp
//
// 光束表的契约（任务书 4.3 第 1 条；设计决议 5.8）：
//   接口层在抽稀、过滤之前从整帧点里取每束光的最近回波；不可靠的束（没有线号、没有采样时间、
//   最近回波被过滤删掉）不能出自由证据；光心与端点走同一条去畸变路径。这里不需要 PCL 点云。
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <random>
#include <vector>

#include <Eigen/Geometry>

#include "slam_core/lidar_beams.h"

using namespace rosiwit_slam;

namespace {
RawPoint pt(float x, float y, float z, float t, uint16_t ring) { RawPoint p; p.x = x; p.y = y; p.z = z; p.t_ms = t; p.ring = ring; return p; }
float rangeOf(const Beam& b) { return std::sqrt(b.x * b.x + b.y * b.y + b.z * b.z); }
const std::function<bool(const RawPoint&)> kKeepAll = [](const RawPoint&) { return false; };
}

// 同一条线、同一方位的两个回波只留近的那个。
TEST(LidarBeams, NearestReturnWinsWithinABeam) {
    const float a = 0.3f;
    const std::vector<RawPoint> pts = {
        pt(3.f * std::cos(a), 3.f * std::sin(a), 0.f, 10.f, 7),     // 近回波
        pt(8.f * std::cos(a), 8.f * std::sin(a), 0.f, 10.f, 7),     // 同一束的远回波
        pt(5.f, 0.f, 0.f, 20.f, 7)};                                 // 另一束
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 2u);
    std::vector<float> r = {rangeOf(t.beams[0]), rangeOf(t.beams[1])};
    std::sort(r.begin(), r.end());
    EXPECT_FLOAT_EQ(r[0], 3.f);
    EXPECT_FLOAT_EQ(r[1], 5.f);
    EXPECT_EQ(t.raw_points, 3u);
    EXPECT_EQ(t.carveable, 2u);
}

// 最近回波被过滤删掉: 整束作废, 远处的第二个回波不能顶替成首回波。
TEST(LidarBeams, FilteredFirstReturnInvalidatesTheBeam) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, 10.f, 7), pt(8.f, 0.f, 0.f, 10.f, 7), pt(5.f, 1.f, 0.f, 10.f, 7)};
    const auto removed = [](const RawPoint& p) { return std::sqrt(p.x * p.x + p.y * p.y) < 4.f; };
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), removed);
    ASSERT_EQ(t.beams.size(), 2u);
    const Beam& dead = t.beams[0].y == 0.f ? t.beams[0] : t.beams[1];
    EXPECT_FLOAT_EQ(rangeOf(dead), 3.f);            // 记的仍是近回波
    EXPECT_FALSE(beamHasEndpoint(dead.flags));
    EXPECT_FALSE(beamCanCarve(dead.flags));
    EXPECT_TRUE(dead.flags & kBeamFiltered);
    EXPECT_EQ(t.carveable, 1u);                      // 只有 (5,1) 那束可雕刻
}

TEST(LidarBeams, NoRingFrameIsHitsOnly) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, 10.f, kNoRing), pt(0.f, 4.f, 0.f, 20.f, kNoRing)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 2u);
    for (const auto& b : t.beams) {
        EXPECT_TRUE(beamHasEndpoint(b.flags));
        EXPECT_TRUE(b.flags & kBeamNoRing);
        EXPECT_FALSE(beamCanCarve(b.flags));
    }
    EXPECT_EQ(t.carveable, 0u);
}

TEST(LidarBeams, MissingTimeDisablesCarving) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, NAN, 7)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 1u);
    EXPECT_TRUE(beamHasEndpoint(t.beams[0].flags));
    EXPECT_TRUE(t.beams[0].flags & kBeamNoTime);
    EXPECT_FALSE(beamCanCarve(t.beams[0].flags));
}

TEST(LidarBeams, RingAndTimeMakeTheBeamCarveable) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, 10.f, 7)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    EXPECT_TRUE(beamCanCarve(t.beams[0].flags));
    EXPECT_EQ(t.carveable, 1u);
}

// 跨越 ±π 的两个回波属于同一束。
TEST(LidarBeams, RingWraparoundIsOneBeam) {
    std::vector<RawPoint> pts;
    const double step = 2.0 * M_PI / 360.0;
    for (int k = 0; k < 360; ++k) {
        const double az = -M_PI + k * step;
        pts.push_back(pt(5.f * float(std::cos(az)), 5.f * float(std::sin(az)), 0.f, float(k), 3));
    }
    pts.push_back(pt(-9.f, 0.f, 0.f, 0.f, 3));       // 与第一束同方位的远回波
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 360u);
    for (const auto& b : t.beams) EXPECT_FLOAT_EQ(rangeOf(b), 5.f);
}

// 首尾相接的线 (末尾的点与第一个点同一方位) 且别处有一个更近的回波: 接缝那束只多看第一个点。
// 旧行为 (2026-12-27 评审): 把最后一束的区间起点改成第一个点, 等于把整条线并进最后一束,
// 接缝处的真实首回波被别处的近点顶替, 得到 358 个 5 m + 2 个 2 m。
TEST(LidarBeams, SeamGroupWithUnequalRangesKeepsTheSeamReturn) {
    std::vector<RawPoint> pts;
    const double step = 2.0 * M_PI / 360.0;
    for (int k = 0; k < 360; ++k) {
        const double az = -M_PI + k * step;
        pts.push_back(pt(5.f * float(std::cos(az)), 5.f * float(std::sin(az)), 0.f, float(k), 3));
    }
    pts.push_back(pt(-5.f, 0.f, 0.f, 360.f, 3));     // 方位角 +π: 与第一束 (−π) 是同一束, 首尾相接
    pts.push_back(pt(-9.f, 0.f, 0.f, 0.f, 3));       // 与第一束同方位的远回波
    const double az90 = -M_PI + 90 * step;
    pts.push_back(pt(2.f * float(std::cos(az90)), 2.f * float(std::sin(az90)), 0.f, 90.f, 3));   // 别处的近回波
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 360u);
    size_t near = 0;
    for (const auto& b : t.beams) {
        const float r = rangeOf(b);
        if (std::fabs(r - 2.f) < 1e-3f) {
            ++near;
            continue;
        }
        EXPECT_FLOAT_EQ(r, 5.f);
    }
    EXPECT_EQ(near, 1u);
    for (const auto& b : t.beams) {
        if (b.x < 0.f && std::fabs(b.y) < 0.1f) EXPECT_FLOAT_EQ(rangeOf(b), 5.f);   // 接缝那束
    }
}

// 光心 = 同一个变换作用在 (0,0,0) 上; 端点与扫描点走同一条路; 范围在刚体变换下不变。
TEST(LidarBeams, TransformKeepsRangeAndPutsOriginOnTheSensorPath) {
    const std::vector<RawPoint> pts = {pt(3.f, 4.f, 0.f, 50.f, 0)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    const BeamPoseAt at = [](double alpha) {             // 雷达每帧沿 x 移动 0.5 m
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.translation() = Eigen::Vector3d(0.5 * alpha, 0.0, 0.0);
        return T;
    };
    const BeamRays r = transformBeams(t, 100.0, at);
    ASSERT_EQ(r.rays.size(), 1u);
    EXPECT_NEAR(r.rays[0].origin.x(), 0.25, 1e-6);
    EXPECT_NEAR(r.rays[0].dir.x(), 0.6, 1e-6);
    EXPECT_NEAR(r.rays[0].dir.y(), 0.8, 1e-6);
    EXPECT_NEAR(r.rays[0].range, 5.0, 1e-5);
    EXPECT_NEAR((r.rays[0].origin + r.rays[0].range * r.rays[0].dir).x(), 3.25, 1e-5);
}

TEST(LidarBeams, NoTimeBeamUsesTheEndOfFrame) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, NAN, 0)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    int calls = 0;
    const BeamPoseAt at = [&calls](double alpha) {
        ++calls;
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.translation() = Eigen::Vector3d(alpha, 0.0, 0.0);
        return T;
    };
    const BeamRays r = transformBeams(t, 100.0, at);
    EXPECT_EQ(calls, 1);
    EXPECT_NEAR(r.rays[0].origin.x(), 1.0, 1e-6);
    EXPECT_FLOAT_EQ(r.rays[0].range, 3.f);
}

TEST(LidarBeams, ToWorldAppliesThePose) {
    BeamRays b;
    BeamRay ray;
    ray.origin = Eigen::Vector3f(0.25f, 0.f, 0.f);
    ray.dir = Eigen::Vector3f(0.6f, 0.8f, 0.f);
    ray.range = 5.f;
    b.rays.push_back(ray);
    const BeamRays w = toWorld(b, Eigen::Matrix3d(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ())), Eigen::Vector3d(10.0, 0.0, 0.0));
    EXPECT_NEAR(w.rays[0].dir.x(), -0.8, 1e-6);
    EXPECT_NEAR(w.rays[0].dir.y(), 0.6, 1e-6);
    EXPECT_NEAR(w.rays[0].origin.x(), 10.0, 1e-6);
    EXPECT_NEAR(w.rays[0].origin.y(), 0.25, 1e-6);
    EXPECT_FLOAT_EQ(w.rays[0].range, 5.f);
}

TEST(LidarBeams, InterleavedSparseRingsAndScrambledScansPreserveFirstReturns) {
    std::vector<RawPoint> points;
    for (int i = 0; i < 181; ++i) {
        const double angle = 2 * M_PI * i / 181;
        const float x = float(std::cos(angle)), y = float(std::sin(angle));
        for (const uint16_t ring : {0, 5, 65534}) {
            points.push_back(pt(x, y, 0.f, float(i), ring));
            if (i % 3 == 0) points.push_back(pt(2*x, 2*y, 0.f, float(i+1), ring));
        }
    }
    points.push_back(pt(NAN, 0, 0, 0, kNoRing));
    const auto filter = [](const RawPoint& p) { return p.t_ms == 10.f; };
    std::mt19937 rng(3588);
    for (int mode = 0; mode < 3; ++mode) {
        if (mode == 1) std::reverse(points.begin(), points.end());
        if (mode == 2) std::shuffle(points.begin(), points.end(), rng);
        const BeamTable table = buildBeamTable(points.data(), points.size(), filter);
        ASSERT_EQ(3u * 181, table.beams.size());
        EXPECT_EQ(3u * 180, table.carveable);
        size_t k = 0;
        for (const uint16_t ring : {0, 5, 65534}) {
            for (int j = 0; j < 181; ++j) {
                const int i = (j + 91) % 181;
                const Beam& b = table.beams[k++];
                EXPECT_EQ(ring, b.ring);
                EXPECT_EQ(float(i), b.t_ms);
                EXPECT_NEAR(1.f, rangeOf(b), 1e-6);
                EXPECT_EQ(i == 10 ? kBeamFiltered : kBeamValid | kBeamCarve, b.flags);
            }
        }
    }
}

TEST(LidarBeams, EqualAngleAndRangePreferOriginalIndex) {
    const RawPoint points[] = {pt(0, -1, 0, 2, 7), pt(1, 0, 0, 9, 7),
                               pt(1, 0, 0, 5, 7), pt(0, 1, 0, 3, 7)};
    auto table = buildBeamTable(points, 4, kKeepAll);
    ASSERT_EQ(3u, table.beams.size());
    EXPECT_EQ(9.f, table.beams[1].t_ms);
}

// 合成帧上的耗时 (x86, WSL; 不代表设备)。只防退化成平方级。
TEST(LidarBeams, BuildTimeOnSyntheticFrames) {
    std::vector<RawPoint> pts;
    for (int ring = 0; ring < 32; ++ring)
        for (int k = 0; k < 1800; ++k) {
            const double az = 2.0 * M_PI * k / 1800.0;
            pts.push_back(pt(12.f * float(std::cos(az)), 12.f * float(std::sin(az)), 0.3f * float(ring), float(k % 100), uint16_t(ring)));
        }
    const auto t0 = std::chrono::steady_clock::now();
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "[beams] " << pts.size() << " points, " << t.beams.size() << " beams: " << ms << " ms" << std::endl;
    EXPECT_EQ(t.beams.size(), pts.size());
    EXPECT_LT(ms, 300.0);
}

// catkin_add_gtest (melodic) 不链 gtest_main: 自带 main, 与其它在 catkin 下登记的核心测试一致。
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
