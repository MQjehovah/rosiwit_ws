// test/test_ray_surface.cpp
//
// 射线与表面分类的契约（任务书 4.3 第 2、3 条；持久工作图设计 4.2；T02 的射线部分、T09、T10 的几何部分）：
//   一束光对一个代表点的关系只用光束到点的精确距离判定，没有采样步进，结果不随沿束位置变化。
//   命中只给端点所在的那一层；回波之后的点是被遮挡，不扣分；只有可靠的束才能出自由证据。
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <Eigen/Core>

#include "slam_core/lidar_beams.h"
#include "algorithms/localization/maintainer/ray_surface.h"

using namespace rosiwit_slam;
using namespace rosiwit_slam::ray_surface;

namespace {
using V3f = Eigen::Vector3f;
BeamRay ray(float range, uint8_t flags = kBeamValid | kBeamCarve) {   // 光心在原点, 沿 +x
    BeamRay r;
    r.range = range;
    r.flags = flags;
    return r;
}
Relation one(const BeamRay& r, const V3f& q) {
    return classifyBeam(r, {q}, Params{}).front();
}
}

// T02 的射线部分。
TEST(RaySurface, LateralDistanceGivesSixFourTwoOneZeroTicks) {
    const double d[] = {0.02, 0.03, 0.04, 0.05, 0.058};
    const int want[] = {6, 4, 2, 1, 0};
    for (int i = 0; i < 5; ++i) {
        const Relation r = one(ray(5.f), V3f(3.f, float(d[i]), 0.f));
        EXPECT_NEAR(r.lateral, d[i], 1e-6) << "d=" << d[i];
        EXPECT_EQ(r.ticks, want[i]) << "d=" << d[i];
        EXPECT_EQ(r.label, want[i] > 0 ? Label::Free : Label::None) << "d=" << d[i];
    }
    EXPECT_EQ(one(ray(5.f), V3f(3.f, 0.07f, 0.f)).label, Label::None);   // 离线太远: 不是证据
}

// T09 第一例: 3 m 的货挡住 8 m 的墙。
TEST(RaySurface, PointBehindTheReturnIsOccludedNotFree) {
    const Relation pallet = one(ray(3.f), V3f(3.f, 0.f, 0.f));
    const Relation wall = one(ray(3.f), V3f(8.f, 0.f, 0.f));
    EXPECT_EQ(pallet.label, Label::Hit);
    EXPECT_EQ(pallet.ticks, 8);
    EXPECT_EQ(wall.label, Label::Occluded);
    EXPECT_EQ(wall.ticks, 0);
    // 货搬走, 首回波变成 8 m
    const Relation oldPallet = one(ray(8.f), V3f(3.f, 0.f, 0.f));      // 旧货得 FREE
    EXPECT_EQ(oldPallet.label, Label::Free);
    EXPECT_EQ(oldPallet.ticks, 8);
    EXPECT_EQ(one(ray(8.f), V3f(8.f, 0.f, 0.f)).label, Label::Hit);
}

// T09 第二例: 2 m、4 m 两处旧面, 首回波 7 m, 另有 9 m 旧面。
TEST(RaySurface, EveryVanishedLayerBeforeTheReturnGetsFree) {
    const std::vector<V3f> q = {V3f(2.f, 0.f, 0.f), V3f(4.f, 0.f, 0.f), V3f(9.f, 0.f, 0.f)};
    const auto r = classifyBeam(ray(7.f), q, Params{});
    ASSERT_EQ(r.size(), 3u);
    EXPECT_EQ(r[0].label, Label::Free);
    EXPECT_EQ(r[0].ticks, 8);
    EXPECT_EQ(r[1].label, Label::Free);
    EXPECT_EQ(r[1].ticks, 8);
    EXPECT_NE(r[2].label, Label::Free);
    EXPECT_EQ(r[2].ticks, 0);
}

// W04: 端点附近的两层表面, 只有端点所在的那一层得命中。
TEST(RaySurface, HitGoesOnlyToTheNearestDepthLayer) {
    const std::vector<V3f> q = {V3f(5.2f, 0.f, 0.f), V3f(5.f, 0.f, 0.f), V3f(5.05f, 0.1f, 0.f)};
    const auto r = classifyBeam(ray(5.f), q, Params{});
    ASSERT_EQ(r.size(), 3u);
    EXPECT_EQ(r[0].label, Label::Unknown);     // 后面 0.2 m 的那一层
    EXPECT_EQ(r[0].ticks, 0);
    EXPECT_EQ(r[1].label, Label::Hit);
    EXPECT_EQ(r[1].ticks, 8);
    EXPECT_EQ(r[2].label, Label::Hit);         // 同一层的邻点
    EXPECT_GT(r[2].ticks, 0);
}

TEST(RaySurface, GuardBandIsUnknown) {
    const Relation r = one(ray(5.f), V3f(4.75f, 0.2f, 0.f));   // |Δ| = 0.25, 离端点 0.32
    EXPECT_EQ(r.label, Label::Unknown);
    EXPECT_EQ(r.ticks, 0);
}

TEST(RaySurface, HitStrengthDecaysWithEndpointDistance) {
    const float d[] = {0.f, 0.05f, 0.125f, 0.25f};
    const int want[] = {8, 7, 5, 1};
    for (int i = 0; i < 4; ++i) {
        const Relation r = one(ray(5.f), V3f(5.f + d[i], 0.f, 0.f));
        EXPECT_EQ(r.label, Label::Hit);
        EXPECT_EQ(r.ticks, want[i]) << "d=" << d[i];
    }
    const Relation weak = one(ray(5.f), V3f(5.29f, 0.f, 0.f));
    EXPECT_EQ(weak.label, Label::Hit);      // 可靠的同面命中, 即使量化为 0
    EXPECT_EQ(weak.ticks, 0);
}

TEST(RaySurface, FilteredBeamContributesNothing) {
    const BeamRay r = ray(5.f, kBeamFiltered);
    EXPECT_EQ(one(r, V3f(5.f, 0.f, 0.f)).label, Label::None);
    EXPECT_EQ(one(r, V3f(3.f, 0.f, 0.f)).label, Label::None);
}

TEST(RaySurface, BeamThatCannotCarveGivesNoFree) {
    const BeamRay r = ray(5.f, kBeamValid);
    EXPECT_EQ(one(r, V3f(3.f, 0.f, 0.f)).label, Label::None);
    EXPECT_EQ(one(r, V3f(5.f, 0.f, 0.f)).label, Label::Hit);
}

// 持久工作图设计第 9 节: 垂距 4 cm 的旧点, 不随沿束位置变化, 都是 4 cm、2 格。
TEST(RaySurface, ExactDistanceDoesNotDependOnSamplingOrVoxelEdges) {
    const float along[] = {2.90f, 2.95f, 3.00f, 3.05f, 3.10f, 3.15f};
    for (const float a : along) {
        const Relation r = one(ray(5.f), V3f(a, 0.04f, 0.f));
        EXPECT_NEAR(r.lateral, 0.04, 1e-6) << "along=" << a;
        EXPECT_EQ(r.ticks, 2) << "along=" << a;
    }
}

// T10: 墙前移只遮挡旧面, 后移有穿透才退旧面。
TEST(RaySurface, WallShiftForwardOnlyOccludes) {
    EXPECT_EQ(one(ray(3.f), V3f(3.4f, 0.f, 0.f)).label, Label::Occluded);
    EXPECT_EQ(one(ray(3.f), V3f(3.4f, 0.f, 0.f)).ticks, 0);
    EXPECT_EQ(one(ray(3.4f), V3f(3.f, 0.f, 0.f)).label, Label::Free);
}

TEST(RaySurface, OcclusionNeedsLateralCloseness) {
    EXPECT_EQ(one(ray(3.f), V3f(8.f, 0.2f, 0.f)).label, Label::Occluded);
    EXPECT_EQ(one(ray(3.f), V3f(8.f, 0.5f, 0.f)).label, Label::None);
}

TEST(RaySurface, DegenerateRayAndPointsBehindTheSensorGiveNone) {
    EXPECT_EQ(one(ray(0.f), V3f(0.f, 0.f, 0.f)).label, Label::None);
    EXPECT_EQ(one(ray(5.f), V3f(-1.f, 0.f, 0.f)).label, Label::None);
}

TEST(RaySurface, StatsCountEveryLabel) {
    Stats st;
    classifyBeam(ray(3.f), {V3f(3.f, 0.f, 0.f), V3f(8.f, 0.f, 0.f), V3f(1.f, 0.f, 0.f), V3f(2.8f, 0.f, 0.f)}, Params{}, &st);
    EXPECT_EQ(st.beams, 1u);
    EXPECT_EQ(st.carveable, 1u);
    EXPECT_EQ(st.candidates, 4u);
    EXPECT_EQ(st.hit, 1u);
    EXPECT_EQ(st.free, 1u);
    EXPECT_EQ(st.occluded, 1u);
    EXPECT_EQ(st.unknown, 1u);
}

// catkin_add_gtest (melodic) 不链 gtest_main: 自带 main, 与其它在 catkin 下登记的核心测试一致。
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
