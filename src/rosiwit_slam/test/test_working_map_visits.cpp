// test/test_working_map_visits.cpp
//
// 访问跟踪的契约（任务书 4.1；T07 的场景部分）：访问在首次可靠观测时开启，只有离开并再行驶一段才关闭；
// 抖动、静止、掉帧不关；丢弃的访问不算空闲；重启时所在的块没有离开证明；一个结论要两个独立单位。
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "algorithms/localization/maintainer/visit_tracker.h"

using namespace rosiwit_slam::visit_tracker;
using rosiwit_slam::map_evidence::OccState;

namespace {

constexpr BlockKey kB0 = 0;   // 块 (0, 0)：x、y 都在 [0, 5)

// 沿给定路径走的机器人：每个位置先 update（里程、离开判定）再 noteObservation（开访问）。
struct Robot {
    VisitTracker& v;
    double t = 0.0;
    uint32_t seq = 0;
    void at(double x, double y, double dt = 0.1) {
        t += dt;
        v.update(x, y, t);
        v.noteObservation(x, y, ++seq);
    }
    void drive(double x0, double y0, double x1, double y1, double step = 0.5) {
        const int n = static_cast<int>(std::ceil(std::hypot(x1 - x0, y1 - y0) / step));
        for (int i = 1; i <= n; ++i) at(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n);
    }
};

// 这一拍到期要关的块里有没有它 (周围一起打开的块也会陆续到期, 所以只看目标块)。
bool closingHas(VisitTracker& vt, BlockKey key) {
    const auto closing = vt.takeClosing();
    return std::find(closing.begin(), closing.end(), key) != closing.end();
}

}  // namespace

// 离开判定：到块边界的平面距离 > R + 2 m（这里 17 m），且之后沿连续里程再走 >= 2 m。
TEST(WorkingMapVisits, ClosesOnlyAfterLeavingAndDrivingOn) {
    VisitTracker vt;
    vt.configure(15.0, 2.0);
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    EXPECT_TRUE(vt.isOpen(kB0));
    r.drive(2.5, 2.5, 22.5, 2.5);           // 到块边界 17.5 m：刚超过
    EXPECT_FALSE(closingHas(vt, kB0));      // 还没走够 2 m
    r.drive(22.5, 2.5, 24.0, 2.5);           // 1.5 m
    EXPECT_FALSE(closingHas(vt, kB0));
    r.drive(24.0, 2.5, 24.6, 2.5);           // 2.1 m
    EXPECT_TRUE(closingHas(vt, kB0));

    // 中途回到 R + 2 m 以内：重新计。
    VisitTracker v2;
    v2.configure(15.0, 2.0);
    v2.restart(2.5, 2.5);
    Robot r2{v2};
    r2.at(2.5, 2.5);
    r2.drive(2.5, 2.5, 22.5, 2.5);
    r2.drive(22.5, 2.5, 20.0, 2.5);          // 15 m：回来了
    r2.drive(20.0, 2.5, 22.5, 2.5);
    r2.drive(22.5, 2.5, 23.5, 2.5);          // 1 m
    EXPECT_FALSE(closingHas(v2, kB0));
    r2.drive(23.5, 2.5, 24.8, 2.5);          // 2.3 m
    EXPECT_TRUE(closingHas(v2, kB0));
}

// 边界来回抖动、原地不动、观测之间隔很久但没动：都不关，也不当作跟踪中断。
TEST(WorkingMapVisits, JitterDropsAndStillnessDoNotClose) {
    VisitTracker vt;
    vt.restart(5.0, 2.5);
    Robot r{vt};
    r.at(5.0, 2.5);
    for (int i = 0; i < 1000; ++i) r.at(i % 2 ? 4.9 : 5.1, 2.5);
    for (int i = 0; i < 1000; ++i) r.at(4.9, 2.5);
    EXPECT_TRUE(vt.isOpen(kB0));
    EXPECT_FALSE(closingHas(vt, kB0));
    for (int i = 0; i < 50; ++i) r.at(4.9 + 0.001 * i, 2.5, 3.0);   // 每 3 s 一个观测
    EXPECT_TRUE(vt.isOpen(kB0));
    EXPECT_EQ(vt.interrupts(), 0u);
}

// 重启时在块里：第一次访问没有离开证明；在块外重启后驶入：有。
TEST(WorkingMapVisits, RestartInsideHasNoLeaveProof) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    EXPECT_FALSE(vt.trustedEntry(kB0));
    r.drive(2.5, 2.5, 25.0, 2.5);
    EXPECT_TRUE(closingHas(vt, kB0));
    const ClosedBlock first = vt.close(kB0);
    EXPECT_FALSE(first.trusted_entry);
    r.drive(25.0, 2.5, 2.5, 2.5);            // 第二次进来：上一次是被离开规则关掉的
    EXPECT_TRUE(vt.isOpen(kB0));
    EXPECT_TRUE(vt.trustedEntry(kB0));

    VisitTracker v2;
    v2.restart(40.5, 2.5);                    // 在块 0 之外重启
    Robot r2{v2};
    r2.at(40.5, 2.5);
    r2.drive(40.5, 2.5, 2.5, 2.5);            // 连续位移驶入
    EXPECT_TRUE(v2.isOpen(kB0));
    EXPECT_TRUE(v2.trustedEntry(kB0));
}

// 丢弃的访问不产出结论（不能当作确认空闲），下一次访问没有离开证明。
TEST(WorkingMapVisits, DiscardedVisitIsNotAnEmptyConclusion) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    vt.add(kB0, SurfaceKey{7, 1}, true, {2.5f, 2.5f});
    vt.add(kB0, SurfaceKey{7, 1}, true, {4.5f, 2.5f});
    vt.discardOpen();
    EXPECT_EQ(vt.openBlocks(), 0u);
    EXPECT_GE(vt.dropped(), 1u);              // 周围一起打开的块也算丢弃
    EXPECT_TRUE(vt.close(kB0).conclusions.empty());
    r.at(2.5, 2.5);
    EXPECT_FALSE(vt.trustedEntry(kB0));
}

TEST(WorkingMapVisits, CapacityIsBounded) {
    VisitTracker vt;
    vt.configure(1.0, 2.0);
    vt.restart(-2.5, 2.5);
    Robot r{vt};
    for (int i = 0; i < 300; ++i) r.at(5.0 * i + 2.5, 2.5, 5.0);   // 300 个不同的块，1 m/s
    EXPECT_LE(vt.openBlocks(), vt.capacity());
    EXPECT_GE(vt.dropped(), 300u - vt.capacity());
    EXPECT_LE(vt.capacity(), 2u * kMaxOpenBlocks);
}

// 一个结论要 >= 2 个独立单位（基线 >= indep_min_trans）支持同一结果。
TEST(WorkingMapVisits, ConclusionNeedsTwoIndependentUnits) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    const SurfaceKey s{7, 1};
    vt.add(kB0, s, true, {2.5f, 2.5f});
    EXPECT_TRUE(vt.close(kB0).conclusions.empty());               // 只有一个单位

    r.at(2.5, 2.5);
    vt.add(kB0, s, true, {2.5f, 2.5f});
    vt.add(kB0, s, true, {2.6f, 2.5f});                           // 没有基线
    EXPECT_TRUE(vt.close(kB0).conclusions.empty());

    r.at(2.5, 2.5);
    vt.add(kB0, s, true, {2.5f, 2.5f});
    vt.add(kB0, s, true, {4.5f, 2.5f});                           // 2 m 基线
    const ClosedBlock cb = vt.close(kB0);
    ASSERT_EQ(cb.conclusions.size(), 1u);
    EXPECT_EQ(cb.conclusions[0].observed, OccState::Occupied);
    EXPECT_EQ(cb.conclusions[0].support, 2u);
    EXPECT_FALSE(cb.conclusions[0].conflict);
    EXPECT_EQ(cb.conclusions[0].surface, s);
}

// T07 的场景：长期遮挡（没有证据）不产出结论；同一次访问内反复开合是冲突；一个被挡的视角不否决另两个方向的证据。
TEST(WorkingMapVisits, OcclusionOnlyIsUnobserved) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    vt.add(kB0, SurfaceKey{7, 1}, false, {2.5f, 2.5f});          // 一张孤立的穿透
    const ClosedBlock cb = vt.close(kB0);
    EXPECT_TRUE(cb.conclusions.empty());
}

TEST(WorkingMapVisits, ToggleInsideOneVisitIsConflict) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    const SurfaceKey s{7, 1};
    vt.add(kB0, s, true, {2.5f, 2.5f});
    vt.add(kB0, s, true, {4.5f, 2.5f});
    vt.add(kB0, s, false, {6.5f, 2.5f});
    vt.add(kB0, s, false, {8.5f, 2.5f});
    const ClosedBlock cb = vt.close(kB0);
    ASSERT_EQ(cb.conclusions.size(), 1u);
    EXPECT_TRUE(cb.conclusions[0].conflict);
    EXPECT_EQ(cb.conclusions[0].observed, OccState::Unknown);
}

TEST(WorkingMapVisits, OneOccludedViewDoesNotVetoTwoTrusted) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    const SurfaceKey s{7, 1};
    vt.add(kB0, s, true, {2.5f, 2.5f});
    vt.add(kB0, s, true, {4.5f, 2.5f});
    vt.add(kB0, s, false, {6.5f, 2.5f});                          // 一个方向说空
    const ClosedBlock cb = vt.close(kB0);
    ASSERT_EQ(cb.conclusions.size(), 1u);
    EXPECT_FALSE(cb.conclusions[0].conflict);
    EXPECT_EQ(cb.conclusions[0].observed, OccState::Occupied);
}

TEST(WorkingMapVisits, EvidenceOutOfRangeIsIgnored) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    vt.add(kB0, SurfaceKey{7, 1}, true, {30.0f, 2.5f});           // 离块 25 m > 15 m
    EXPECT_EQ(vt.surfaces(kB0), 0u);
    const BlockKey far = blockOf(100.0, 100.0);
    vt.add(far, SurfaceKey{9, 1}, true, {100.0f, 100.0f});        // 没打开的块
    EXPECT_EQ(vt.surfaces(far), 0u);
}

// 提出关闭之后调用方没有关 (水位没到): 下一帧 update 会再提出来, 不丢; 关了之后就不再提。
TEST(WorkingMapVisits, ClosingIsReofferedUntilClosed) {
    VisitTracker vt;
    vt.configure(15.0, 2.0);
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    r.drive(2.5, 2.5, 24.8, 2.5);          // 离开已证
    EXPECT_TRUE(closingHas(vt, kB0));      // 取走了, 但没人 close
    r.at(24.9, 2.5);
    EXPECT_TRUE(vt.isOpen(kB0));
    EXPECT_TRUE(closingHas(vt, kB0)) << "下一帧再提出来";
    const ClosedBlock cb = vt.close(kB0);  // 水位到了: 关
    EXPECT_TRUE(cb.conclusions.empty());
    EXPECT_FALSE(vt.isOpen(kB0));
    r.at(25.0, 2.5);
    EXPECT_FALSE(closingHas(vt, kB0)) << "关了就不再提";
}

// 迟到的观测 (比上一个旧) 不动"上一个位置": 否则下一个正常观测的里程会从旧关键帧的位置算起, 一次虚增,
// 已经离开的块会提前满足"再行驶 2 m"而关闭。
TEST(WorkingMapVisits, LateObservationDoesNotMoveTheReference) {
    VisitTracker vt;
    vt.configure(1.0, 2.0);                  // 离开: 到块边界 > 3 m, 再走 2 m
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    r.drive(2.5, 2.5, 8.1, 2.5, 0.1);        // 到块边界 3.1 m: 开始计里程
    vt.update(9.0, 2.5, r.t - 0.05);         // 迟到的观测 (在 9.0): 不计里程, 不动参照
    r.drive(8.1, 2.5, 9.5, 2.5, 0.1);        // 再走 1.4 m: 还没到 2 m
    EXPECT_FALSE(closingHas(vt, kB0)) << "参照若被挪到 9.0, 第一步就虚增 0.8 m, 这里已经关了";
    EXPECT_EQ(vt.interrupts(), 0u);
    r.drive(9.5, 2.5, 10.2, 2.5, 0.1);       // 2.1 m
    EXPECT_TRUE(closingHas(vt, kB0));
}

// 相邻两个可信观测之间快得不合理：按跟踪中断处理，打开的访问丢弃。
TEST(WorkingMapVisits, JumpIsAnInterrupt) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    r.at(30.0, 2.5, 0.1);
    EXPECT_EQ(vt.interrupts(), 1u);
    EXPECT_FALSE(vt.isOpen(kB0));
    // 迟到的观测（比上一个旧）不当中断
    r.at(30.5, 2.5, 0.1);
    vt.update(30.4, 2.5, r.t - 0.05);
    EXPECT_EQ(vt.interrupts(), 1u);
}

TEST(WorkingMapVisits, SurfacesPerBlockAreBounded) {
    VisitTracker vt;
    vt.restart(2.5, 2.5);
    Robot r{vt};
    r.at(2.5, 2.5);
    for (uint32_t i = 0; i < 5000; ++i) vt.add(kB0, SurfaceKey{static_cast<int64_t>(i), 1}, true, {2.5f, 2.5f});
    EXPECT_EQ(vt.surfaces(kB0), kMaxSurfacesPerBlock);
}

TEST(WorkingMapVisits, BlockKeysHandleNegativeCoordinates) {
    const BlockKey neg = blockOf(-2.5, -2.5);
    EXPECT_NE(neg, kB0);
    VisitTracker vt;
    vt.configure(1.0, 2.0);
    vt.restart(-2.5, -2.5);
    Robot r{vt};
    r.at(-2.5, -2.5);
    EXPECT_TRUE(vt.isOpen(neg));
    EXPECT_FALSE(vt.isOpen(blockOf(-2.5, 2.5)));
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
