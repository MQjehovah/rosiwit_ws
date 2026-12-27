// test/test_change_learning.cpp
//
// 变化学习的契约（任务书 5.1、5.2）：三档模式各做什么；没有离开证明的访问怎么处理；冲突只撤锚资格；
// 已删位置的记录只被同层复现继承，而且有界。这里不构造维护器。
#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/maintainer/change_learning.h"

using namespace rosiwit_slam::change_learning;
using rosiwit_slam::map_evidence::OccState;
using rosiwit_slam::visit_tracker::Conclusion;
using rosiwit_slam::visit_tracker::SurfaceKey;

namespace {

const SurfaceKey kS{7, 1};

Conclusion occ(uint32_t support = 2) {
    Conclusion c;
    c.surface = kS;
    c.observed = OccState::Occupied;
    c.support = support;
    return c;
}
Conclusion emp(uint32_t support = 2) {
    Conclusion c;
    c.surface = kS;
    c.observed = OccState::Empty;
    c.support = support;
    return c;
}
Conclusion conflict() {
    Conclusion c;
    c.surface = kS;
    c.conflict = true;
    return c;
}

}  // namespace

TEST(ChangeLearning, ParseMode) {
    Mode m = Mode::Off;
    EXPECT_TRUE(parseMode("off", m));
    EXPECT_EQ(m, Mode::Off);
    EXPECT_TRUE(parseMode("observe", m));
    EXPECT_EQ(m, Mode::Observe);
    EXPECT_TRUE(parseMode("apply", m));
    EXPECT_EQ(m, Mode::Apply);
    EXPECT_FALSE(parseMode("sometimes", m));
    EXPECT_FALSE(parseMode("", m));
    EXPECT_FALSE(parseMode("APPLY", m));
    EXPECT_STREQ(modeName(Mode::Observe), "observe");
    EXPECT_STREQ(modeName(Mode::Apply), "apply");
    EXPECT_STREQ(modeName(Mode::Off), "off");
}

// off：保留已存的 V，不学习。
TEST(ChangeLearning, OffNeverChangesAnything) {
    Learner l;
    l.configure(Mode::Off, {});
    SurfaceState io;
    const SurfaceState before = io;
    EXPECT_FALSE(l.commit(kS, occ(), true, io));
    EXPECT_FALSE(l.commit(kS, conflict(), true, io));
    EXPECT_EQ(io, before);
    EXPECT_EQ(l.stats().learned, 0u);
    EXPECT_FALSE(l.stats().tentative);
}

// apply：发布 V、状态与易变位。
TEST(ChangeLearning, ApplyWritesVStateAndFlag) {
    Learner l;
    l.configure(Mode::Apply, {});
    SurfaceState io;
    EXPECT_TRUE(l.commit(kS, occ(), true, io));                 // 首次结论：建立参照
    EXPECT_FLOAT_EQ(io.v, 0.5f);
    EXPECT_EQ(io.state, OccState::Occupied);
    for (int i = 0; i < 8; ++i) l.commit(kS, occ(), true, io);
    EXPECT_NEAR(io.v, 0.25, 1e-6);
    EXPECT_EQ(io.state, OccState::Confirmed);
    for (int i = 0; i < 8; ++i) l.commit(kS, i % 2 ? occ() : emp(), true, io);   // 从 0.25 起 8 次翻转 → 0.625
    EXPECT_NEAR(io.v, 0.625, 1e-6);
    EXPECT_TRUE(io.volatile_flag);                                              // >= 0.6: 确认易变
    EXPECT_EQ(l.stats().learned, 1u);
    EXPECT_EQ(l.stats().volatile_n, 1u);
    EXPECT_FALSE(l.stats().tentative);
}

// observe：在内存里旁算，提交版一个字节不动，诊断能看到旁算结果。
TEST(ChangeLearning, ObserveKeepsCommittedAndReportsTentative) {
    Learner l;
    l.configure(Mode::Observe, {});
    SurfaceState io;
    const SurfaceState committed = io;
    EXPECT_TRUE(l.commit(kS, occ(), true, io));
    for (int i = 0; i < 8; ++i) EXPECT_TRUE(l.commit(kS, occ(), true, io));
    EXPECT_EQ(io, committed);
    const SurfaceState v = l.view(kS, io);
    EXPECT_NEAR(v.v, 0.25, 1e-6);
    EXPECT_EQ(v.state, OccState::Confirmed);
    EXPECT_TRUE(l.stats().tentative);
    EXPECT_EQ(l.stats().learned, 1u);
}

// 切换模式时作废旁算结果，恢复已提交版本。
TEST(ChangeLearning, SwitchingModeDiscardsTentative) {
    Learner l;
    l.configure(Mode::Observe, {});
    SurfaceState io;
    l.commit(kS, occ(), true, io);
    l.commit(kS, occ(), true, io);
    EXPECT_EQ(l.stats().learned, 1u);
    EXPECT_TRUE(l.setMode(Mode::Apply));
    EXPECT_EQ(l.stats().learned, 0u);
    EXPECT_EQ(l.view(kS, io), io);                              // 旁算的没了，只剩提交版（未知）
    EXPECT_FALSE(l.setMode(Mode::Apply));
    EXPECT_TRUE(l.commit(kS, occ(), true, io));                 // 从提交版重新建立参照
    EXPECT_EQ(io.state, OccState::Occupied);
    EXPECT_FLOAT_EQ(io.v, 0.5f);
}

// 没有离开证明的访问：已建立参照的表面不比较（不改 V 和上次状态），未知的表面只建立参照。
TEST(ChangeLearning, UnprovenVisitSkipsHistoryButSetsTheReferenceForUnknown) {
    Learner l;
    l.configure(Mode::Apply, {});
    SurfaceState io;
    EXPECT_TRUE(l.commit(kS, occ(), false, io));
    EXPECT_EQ(io.state, OccState::Occupied);
    EXPECT_FALSE(l.commit(kS, emp(), false, io));
    EXPECT_FLOAT_EQ(io.v, 0.5f);
    EXPECT_EQ(io.state, OccState::Occupied);
    EXPECT_TRUE(l.commit(kS, emp(), true, io));                 // 有离开证明：这是一次翻转
    const double r = std::exp2(-1.0 / 8.0);
    EXPECT_NEAR(io.v, 0.5 * r + (1.0 - r), 1e-6);
    EXPECT_EQ(io.state, OccState::Empty);
}

// 冲突：暂时撤下锚资格，不改 V 和上次状态；下一次不矛盾的结论清掉。
TEST(ChangeLearning, ConflictClearsOnNextCleanConclusion) {
    Learner l;
    l.configure(Mode::Apply, {});
    SurfaceState io;
    l.commit(kS, occ(), true, io);
    for (int i = 0; i < 3; ++i) l.commit(kS, occ(), true, io);
    const float v_before = io.v;
    EXPECT_TRUE(l.commit(kS, conflict(), true, io));
    EXPECT_TRUE(io.conflict);
    EXPECT_FLOAT_EQ(io.v, v_before);
    EXPECT_EQ(io.state, OccState::Confirmed);
    EXPECT_EQ(l.stats().conflicts, 1u);
    EXPECT_TRUE(l.commit(kS, occ(), true, io));
    EXPECT_FALSE(io.conflict);
    EXPECT_EQ(l.stats().conflicts, 0u);
}

// 已删位置的记录：同体素且离旧代表点 <= 0.15 m 才算同层；取走即删；冲突不继承。
TEST(ChangeLearning, TombstoneIsInheritedOnlyByTheSameLayer) {
    Learner l;
    l.configure(Mode::Apply, {});
    SurfaceState st;
    st.v = 0.3f;
    st.state = OccState::Occupied;
    st.volatile_flag = true;
    st.conflict = true;
    l.remember(kS, st, {1.f, 2.f, 3.f});
    SurfaceState out;
    EXPECT_FALSE(l.recall(8, {1.f, 2.f, 3.f}, out));           // 别的体素
    EXPECT_FALSE(l.recall(7, {1.2f, 2.f, 3.f}, out));          // 0.2 m：另一层，不继承
    EXPECT_EQ(l.stats().tombstones, 1u);                        // 记录留着
    EXPECT_TRUE(l.recall(7, {1.1f, 2.f, 3.f}, out));           // 0.1 m：同层
    EXPECT_FLOAT_EQ(out.v, 0.3f);
    EXPECT_TRUE(out.volatile_flag);
    EXPECT_FALSE(out.conflict);
    EXPECT_EQ(l.stats().tombstones, 0u);
    SurfaceState again;
    EXPECT_FALSE(l.recall(7, {1.1f, 2.f, 3.f}, again));        // 取走即删
}

TEST(ChangeLearning, TombstonesAreBounded) {
    Learner l;
    for (size_t i = 0; i < 2 * kMaxTombstones; ++i)
        l.remember(SurfaceKey{static_cast<int64_t>(i), 1}, SurfaceState{}, {0.f, 0.f, 0.f});
    EXPECT_EQ(l.stats().tombstones, kMaxTombstones);
    SurfaceState out;
    EXPECT_FALSE(l.recall(0, {0.f, 0.f, 0.f}, out));                                  // 最早的被淘汰
    EXPECT_TRUE(l.recall(static_cast<int64_t>(2 * kMaxTombstones - 1), {0.f, 0.f, 0.f}, out));
    l.clearTombstones();
    EXPECT_EQ(l.stats().tombstones, 0u);
}

TEST(ChangeLearning, InvalidParamsFallBackToDefaults) {
    Learner l;
    rosiwit_slam::map_evidence::VParams p;
    p.half_life = 0.0;
    l.configure(Mode::Apply, p);
    EXPECT_DOUBLE_EQ(l.params().half_life, 8.0);
    EXPECT_EQ(l.mode(), Mode::Apply);
}

TEST(ChangeLearning, ForgetRemovesDiagnosticContributions) {
    Learner l;
    l.configure(Mode::Apply, {});
    SurfaceState io;
    io.volatile_flag = true;
    l.commit(kS, conflict(), true, io);
    ASSERT_EQ(l.stats().conflicts, 1u);
    ASSERT_EQ(l.stats().volatile_n, 1u);
    l.forget(kS);
    EXPECT_EQ(l.stats().learned, 0u);
    EXPECT_EQ(l.stats().conflicts, 0u);
    EXPECT_EQ(l.stats().volatile_n, 0u);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
