#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/corridor_monitor.h"

using namespace rosiwit_slam;

namespace {
CorridorInput makeIn(double ratio, double x, double y = 0.0, double t = 0.0) {
    CorridorInput in;
    in.converged = true;
    in.trans_ratio = ratio;
    in.trans_valid = true;
    in.time = t;
    in.pos = Eigen::Vector3d(x, y, 0.0);
    in.weak_dir = Eigen::Vector3d(1.0, 0.0, 0.0);
    return in;
}
CorridorConfig makeCfg() {
    CorridorConfig c;
    c.enabled = true;
    c.ratio_enter = 0.06;
    c.suspect_frames = 3;
    c.enter_travel_m = 0.5;
    c.ratio_exit = 0.15;
    c.exit_frames = 3;
    return c;
}
}  // namespace

// 退化帧连续出现后才进 Suspect；沿弱轴走够距离才进 Corridor。
TEST(CorridorMonitor, EntersAfterSuspectFramesAndTravel) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    // 第 1 帧只建立参考点, 不累计
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    EXPECT_EQ(m.state(), CorridorState::Normal);

    CorridorOutput out;
    bool ever_entered = false;
    for (int i = 1; i <= 5; ++i) {
        out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
        ever_entered = ever_entered || out.entered;
    }
    EXPECT_EQ(out.state, CorridorState::Corridor);
    EXPECT_TRUE(ever_entered);
    EXPECT_NEAR(out.axis_travel, 1.0, 1e-9);
}

// 退化但不沿弱轴移动: 只到 Suspect, 不进 Corridor。
TEST(CorridorMonitor, StaticDegenerateStaysSuspect) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    CorridorOutput out;
    for (int i = 0; i <= 20; ++i) out = m.update(makeIn(0.02, 0.0, 0.0, 0.1 * i));
    EXPECT_EQ(out.state, CorridorState::Suspect);
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);
}

// 退出滞回: 连续足够多帧非退化才回 Normal, 并清掉累计量。
TEST(CorridorMonitor, ExitNeedsConsecutiveGoodFrames) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Corridor);

    out = m.update(makeIn(0.50, 1.0, 0.0, 1.0));
    EXPECT_EQ(out.state, CorridorState::Corridor);   // 1 帧不够
    m.update(makeIn(0.50, 1.1, 0.0, 1.1));
    out = m.update(makeIn(0.50, 1.2, 0.0, 1.2));
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_TRUE(out.exited);
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);
    EXPECT_NEAR(out.since_anchor_m, 0.0, 1e-12);
}

// 中间地带 (ratio 在 enter 与 exit 之间): 既不累计退化位移, 也不算恢复,
// 状态保持不变 —— 避免在阈值附近抖动。
TEST(CorridorMonitor, MidRatioHoldsStateWithoutAccumulating) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Corridor);
    const double travel = out.axis_travel;

    for (int i = 0; i < 10; ++i) {
        out = m.update(makeIn(0.10, 1.0 + 0.1 * i, 0.0, 2.0 + 0.1 * i));
    }
    EXPECT_EQ(out.state, CorridorState::Corridor);
    EXPECT_NEAR(out.axis_travel, travel, 1e-12);
}

// 绝对锚 (反光板/重定位): 累计量清零。
TEST(CorridorMonitor, AbsoluteAnchorResetsTravel) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_GT(out.axis_travel, 0.5);

    auto in = makeIn(0.02, 1.0, 0.0, 0.6);
    in.abs_anchor = true;
    out = m.update(in);
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);
    EXPECT_NEAR(out.since_anchor_m, 0.0, 1e-12);
}

// 位姿跳变 (重定位/换图): 不把跳变量当成"走了这么远", 且旧累计作废 (清零)。
TEST(CorridorMonitor, TeleportDoesNotAccumulateTravel) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    m.update(makeIn(0.02, 0.2, 0.0, 0.1));
    ASSERT_GT(m.axisTravel(), 0.0);
    CorridorOutput out = m.update(makeIn(0.02, 5.0, 0.0, 0.2));   // 4.8 m 跳变
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);
    EXPECT_NEAR(out.since_anchor_m, 0.0, 1e-12);
}

// 弱方向退化 (z 分量占优/无效): 保持上一次有效的地面方向。
TEST(CorridorMonitor, WeakDirProjectsToGroundAndHolds) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    auto in = makeIn(0.02, 0.0, 0.0, 0.0);
    in.weak_dir = Eigen::Vector3d(0.0, 1.0, 0.0);
    m.update(in);

    auto in2 = makeIn(0.02, 0.0, 0.3, 0.1);
    in2.weak_dir = Eigen::Vector3d(0.0, 0.0, 1.0);   // 纯竖直, 不可用
    CorridorOutput out = m.update(in2);
    EXPECT_NEAR(out.dir_y, 1.0, 1e-9);
    EXPECT_NEAR(out.axis_travel, 0.3, 1e-9);         // 仍按 y 累计
}

// 关闭时: 永远 Normal, 不累计。
TEST(CorridorMonitor, DisabledStaysNormal) {
    CorridorMonitor m;
    auto c = makeCfg();
    c.enabled = false;
    m.configure(c);
    m.reset();
    CorridorOutput out;
    for (int i = 0; i <= 10; ++i) out = m.update(makeIn(0.01, 0.5 * i, 0.0, 0.1 * i));
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);
}

// 非有限输入: 不改状态、不累计、不崩。
TEST(CorridorMonitor, NonFiniteInputIsIgnored) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    auto bad = makeIn(0.02, 0.2, 0.0, 0.1);
    bad.pos.x() = std::numeric_limits<double>::quiet_NaN();
    CorridorOutput out = m.update(bad);
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);
}

// 绝对不确定度门: ratio 低但 sigma_axis 很小 (墙很密) 不算退化;
// sigma 未知 (-1) 时回退到只看 ratio。
TEST(CorridorMonitor, SigmaAxisGateSuppressesFalseCorridor) {
    auto c = makeCfg();
    c.sigma_axis_enter = 0.15;

    CorridorMonitor m;
    m.configure(c);
    m.reset();
    CorridorOutput out;
    for (int i = 0; i <= 10; ++i) {
        auto in = makeIn(0.02, 0.5 * i, 0.0, 0.1 * i);
        in.sigma_axis = 0.05;   // 很确定
        out = m.update(in);
    }
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);

    CorridorMonitor m2;
    m2.configure(c);
    m2.reset();
    m2.update(makeIn(0.02, 0.0, 0.0, 0.0));
    for (int i = 1; i <= 5; ++i) {
        auto in = makeIn(0.02, 0.2 * i, 0.0, 0.1 * i);
        in.sigma_axis = -1.0;   // 未计算 -> 只看 ratio
        out = m2.update(in);
    }
    EXPECT_EQ(out.state, CorridorState::Corridor);
}

// onAnchor 只清累计, 保留 Corridor (避免重锁后重新打开写图)。
TEST(CorridorMonitor, OnAnchorKeepsCorridorState) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Corridor);

    m.onAnchor();
    EXPECT_EQ(m.state(), CorridorState::Corridor);
    EXPECT_NEAR(m.axisTravel(), 0.0, 1e-12);

    // 下一帧重新建立参考点: 重锁那一下的位移不算累计。
    out = m.update(makeIn(0.02, 1.0, 0.0, 1.0));
    EXPECT_EQ(out.state, CorridorState::Corridor);
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);
}

// 未测得平移可观测性 (trans_valid=false) 不能把默认 ratio=1 当成恢复.
TEST(CorridorMonitor, UnknownTransObservabilityDoesNotExit) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Corridor);

    for (int i = 0; i < 20; ++i) {
        auto in = makeIn(1.0, 1.0, 0.0, 1.0 + 0.1 * i);
        in.trans_valid = false;
        out = m.update(in);
    }
    EXPECT_EQ(out.state, CorridorState::Corridor);
    EXPECT_EQ(out.degenerate_frames, 0);
}

TEST(CorridorMonitor, ValidIsotropicFramesExit) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Corridor);
    for (int i = 0; i < 3; ++i)
        out = m.update(makeIn(0.50, 1.0 + 0.1 * i, 0.0, 1.0 + 0.1 * i));
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_TRUE(out.exited);
}

TEST(CorridorMonitor, NormalRecoveryClearsPreviousTravel) {
    CorridorMonitor m;
    m.configure(makeCfg());
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Corridor);
    for (int i = 0; i < 3; ++i)
        out = m.update(makeIn(0.50, 1.0 + 0.1 * i, 0.0, 1.0 + 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Normal);
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-12);
    for (int i = 0; i < 11; ++i)
        out = m.update(makeIn(0.02, 1.3, 0.0, 2.0 + 0.1 * i));
    EXPECT_EQ(out.state, CorridorState::Suspect);
    EXPECT_LT(out.axis_travel, 0.2) << "旧段 1m 里程不能跨正常路段保留";
}

TEST(CorridorMonitor, UnconvergedBreaksRecoveryStreak) {
    auto c = makeCfg();
    c.exit_frames = 10;   // 确保坏帧前还没退出
    CorridorMonitor m;
    m.configure(c);
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Corridor);
    for (int i = 0; i < 9; ++i)
        out = m.update(makeIn(0.50, 1.0 + 0.1 * i, 0.0, 1.0 + 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Corridor);
    auto bad = makeIn(0.50, 2.0, 0.0, 2.0);
    bad.converged = false;
    out = m.update(bad);
    out = m.update(makeIn(0.50, 2.1, 0.0, 2.1));
    EXPECT_EQ(out.state, CorridorState::Corridor) << "未收敛帧应打断恢复计数";
}

// 退化帧必须连续：中间插入一个中间地带/未收敛/未知可观测性帧就打断计数，不能凑满 suspect_frames。
TEST(CorridorMonitor, DegenerateFramesMustBeConsecutive) {
    auto c = makeCfg();
    c.suspect_frames = 3;
    c.enter_travel_m = 10.0;
    CorridorMonitor m;
    m.configure(c);
    m.reset();
    // 首帧也参与退化计数，先用可观测帧建立位置参考。
    m.update(makeIn(0.20, 0.0, 0.0, 0.0));
    CorridorOutput out;
    // 2 帧退化 (差 1 帧到 Suspect)
    out = m.update(makeIn(0.02, 0.1, 0.0, 0.1));
    out = m.update(makeIn(0.02, 0.2, 0.0, 0.2));
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_EQ(out.degenerate_frames, 2);
    // 中间地带打断计数
    out = m.update(makeIn(0.10, 0.3, 0.0, 0.3));
    EXPECT_EQ(out.degenerate_frames, 0);
    out = m.update(makeIn(0.02, 0.4, 0.0, 0.4));
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_EQ(out.degenerate_frames, 1);
    // 未知可观测性同样打断
    auto unknown = makeIn(0.02, 0.5, 0.0, 0.5);
    unknown.trans_valid = false;
    out = m.update(unknown);
    EXPECT_EQ(out.degenerate_frames, 0);
    out = m.update(makeIn(0.02, 0.6, 0.0, 0.6));
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_EQ(out.degenerate_frames, 1);
    // 未收敛也打断
    auto unconv = makeIn(0.02, 0.7, 0.0, 0.7);
    unconv.converged = false;
    out = m.update(unconv);
    EXPECT_EQ(out.degenerate_frames, 0);
    out = m.update(makeIn(0.02, 0.8, 0.0, 0.8));
    EXPECT_EQ(out.state, CorridorState::Normal);
    EXPECT_EQ(out.degenerate_frames, 1);
}

// 新退化序列从当前帧重新起算原点和累计量，不沿用上一段退化序列的旧原点/旧里程。
TEST(CorridorMonitor, NewDegenerateSegmentResetsOrigin) {
    auto c = makeCfg();
    c.suspect_frames = 5;
    c.enter_travel_m = 100.0;
    CorridorMonitor m;
    m.configure(c);
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 3; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_NEAR(out.axis_travel, 0.6, 1e-9);
    // 中间帧移动 1.9 m，不触发 3 m 跳变清零。新序列从 x=2.5 开始。
    out = m.update(makeIn(0.10, 2.5, 0.0, 0.5));
    out = m.update(makeIn(0.02, 2.5, 0.0, 0.6));
    EXPECT_NEAR(out.axis_travel, 0.0, 1e-9);
    EXPECT_EQ(out.degenerate_frames, 1);
}

TEST(CorridorMonitor, SuspectNeedsCurrentDegenerateFrameToEnter) {
    auto c = makeCfg();
    c.enter_travel_m = 10.0;
    CorridorMonitor m;
    m.configure(c);
    m.reset();
    m.update(makeIn(0.02, 0.0, 0.0, 0.0));
    CorridorOutput out;
    for (int i = 1; i <= 5; ++i) out = m.update(makeIn(0.02, 0.2 * i, 0.0, 0.1 * i));
    ASSERT_EQ(out.state, CorridorState::Suspect);
    out = m.update(makeIn(0.50, 1.0, 0.0, 1.0));
    EXPECT_EQ(out.state, CorridorState::Suspect);
}
