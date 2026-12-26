// test/test_unit_settlement.cpp
//
// 按单位聚合的契约（任务书 4.2、4.3 第 5 条；持久工作图设计 5.2；W07）：
//   一个计票单位内，同一表面的最强同面命中与最强穿透先聚合，单位封存时才合成一个净结果。
//   可信同面命中优先，即使量化为 0 也阻止这个单位扣分；所以结果不依赖帧内和单位内的处理顺序。
//   证据不完整的单位（有观测被丢弃）不接受孤立的负票。
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "algorithms/localization/maintainer/ray_surface.h"
#include "algorithms/localization/maintainer/view_voting.h"

using namespace rosiwit_slam::ray_surface;
using namespace rosiwit_slam::view_voting;

namespace {
using V3f = Eigen::Vector3f;
Relation rel(Label l, int ticks) { Relation r; r.label = l; r.ticks = ticks; return r; }
std::vector<UnitResult> sealAll(UnitAggregator& a, const UnitKey& u) {
    std::vector<UnitResult> out;
    a.seal(u, [&](const UnitResult& r) { out.push_back(r); });
    return out;
}
const UnitResult* find(const std::vector<UnitResult>& v, uint64_t s) {
    for (const auto& r : v) if (r.surface == s) return &r;
    return nullptr;
}
const V3f kOrigin = V3f(0.f, 0.f, 0.f);
}

// W07、T11: 单位内先穿透后命中、先命中后穿透, 结果相同。
TEST(UnitSettlement, OrderInsideAUnitDoesNotMatter) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a, b;
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    a.add(u, 7, rel(Label::Hit, 6), kOrigin);
    b.add(u, 7, rel(Label::Hit, 6), kOrigin);
    b.add(u, 7, rel(Label::Free, 8), kOrigin);
    const auto ra = sealAll(a, u), rb = sealAll(b, u);
    ASSERT_EQ(ra.size(), 1u);
    ASSERT_EQ(rb.size(), 1u);
    EXPECT_EQ(ra[0].kind, UnitResult::Kind::Hit);
    EXPECT_EQ(ra[0].net_ticks, 6);
    EXPECT_EQ(rb[0].kind, ra[0].kind);
    EXPECT_EQ(rb[0].net_ticks, ra[0].net_ticks);
}

TEST(UnitSettlement, ZeroTickHitStillBlocksFree) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Hit, 0), kOrigin);
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 1u);
    EXPECT_EQ(r[0].net_ticks, 0);
    EXPECT_EQ(r[0].kind, UnitResult::Kind::Hit);
}

TEST(UnitSettlement, StrongestEvidenceWins) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Hit, 3), kOrigin);
    a.add(u, 7, rel(Label::Hit, 6), kOrigin);
    a.add(u, 7, rel(Label::Free, 2), kOrigin);
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 1u);
    EXPECT_EQ(r[0].net_ticks, 6);
}

TEST(UnitSettlement, FreeOnlyUnitDeducts) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    a.add(u, 7, rel(Label::Free, 2), kOrigin);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 1u);
    EXPECT_EQ(r[0].kind, UnitResult::Kind::Free);
    EXPECT_EQ(r[0].net_ticks, -8);
}

// 任务书 4.2: 缺帧的单位不接受孤立的负票; 命中保留。
TEST(UnitSettlement, IncompleteUnitDropsFreeKeepsHit) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 1, rel(Label::Free, 8), kOrigin);
    a.add(u, 2, rel(Label::Hit, 5), kOrigin);
    a.noteIncomplete(u);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 2u);
    EXPECT_EQ(find(r, 1)->net_ticks, 0);
    EXPECT_EQ(find(r, 1)->kind, UnitResult::Kind::None);
    EXPECT_EQ(find(r, 2)->net_ticks, 5);
}

TEST(UnitSettlement, SealedUnitRejectsLateEvidence) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    EXPECT_EQ(sealAll(a, u).size(), 1u);
    EXPECT_EQ(a.openSurfaces(), 0u);
    EXPECT_EQ(a.openUnits(), 0u);
    EXPECT_TRUE(a.sealed(u));
    a.add(u, 7, rel(Label::Hit, 8), kOrigin);      // 迟到
    EXPECT_EQ(a.openSurfaces(), 0u);
    EXPECT_EQ(sealAll(a, u).size(), 0u);
}

TEST(UnitSettlement, UnitOlderThanASealedOneIsRefused) {
    UnitAggregator a;
    const UnitKey u2{VoteUnit::View, 2}, u1{VoteUnit::View, 1};
    a.add(u2, 7, rel(Label::Hit, 8), kOrigin);
    sealAll(a, u2);
    a.add(u1, 7, rel(Label::Free, 8), kOrigin);
    EXPECT_TRUE(a.sealed(u1));
    EXPECT_EQ(a.openSurfaces(), 0u);
}

TEST(UnitSettlement, OccludedAndUnknownAreNoEvidence) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Occluded, 0), kOrigin);
    a.add(u, 7, rel(Label::Unknown, 0), kOrigin);
    a.add(u, 7, rel(Label::None, 0), kOrigin);
    const auto r = sealAll(a, u);
    EXPECT_TRUE(r.empty());
}

TEST(UnitSettlement, SurfacesAreIndependent) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 1, rel(Label::Hit, 5), kOrigin);
    a.add(u, 2, rel(Label::Free, 8), kOrigin);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 2u);
    EXPECT_EQ(find(r, 1)->net_ticks, 5);
    EXPECT_EQ(find(r, 2)->net_ticks, -8);
}

TEST(UnitSettlement, IndependentUnitNeedsBaselineOrNewBearing) {
    const V3f surface(10.f, 0.f, 0.f);
    const V3f straight = bearingTo(kOrigin, surface);
    EXPECT_FALSE(unitIsIndependent(kOrigin, straight, V3f(0.f, 0.f, 0.f), surface, 2.0));     // 原地: 同光心同方向
    EXPECT_FALSE(unitIsIndependent(kOrigin, straight, V3f(0.5f, 0.f, 0.f), surface, 2.0));    // 挪了 0.5 m, 方向没变
    EXPECT_TRUE(unitIsIndependent(kOrigin, straight, V3f(2.f, 0.f, 0.f), surface, 2.0));      // 基线 2 m
    // 视线方向差约 16.7°: 原地旋转出的新视角, 对这个面是新的独立观测
    EXPECT_TRUE(unitIsIndependent(kOrigin, straight, kOrigin, V3f(10.f, 3.f, 0.f), 2.0));
    EXPECT_FALSE(unitIsIndependent(kOrigin, straight, kOrigin, V3f(10.f, 1.f, 0.f), 2.0));    // 只差 5.7°
}

// catkin_add_gtest (melodic) 不链 gtest_main: 自带 main, 与其它在 catkin 下登记的核心测试一致。
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
