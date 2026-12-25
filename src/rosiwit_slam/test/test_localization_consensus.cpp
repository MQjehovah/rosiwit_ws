// test/test_localization_consensus.cpp
//
// 回归: 长走廊/转弯退化方向上的匹配↔融合平移新息不能算"分歧判丢".
// 实车 14004361 走廊转弯处每次丢定位: 3D 匹配沿廊(弱方向)偏 1.5~2m 但 fitness 0.98,
// 融合按 trans_update_mode=1 故意不修弱轴, 旧 consensus 用总平移新息 >1.0m 连续 30 帧 -> LOST.
#include <gtest/gtest.h>
#include <cmath>
#include "algorithms/localization/localization_consensus.h"

using namespace rosiwit_slam;

TEST(LocalizationConsensus, IgnoresUnobservableWeakAxisInnovation) {
    // 弱轴沿走廊方向 (U≈(-0.848,-0.531)); 匹配位姿沿弱轴偏 1.5m, 垂直方向只偏 0.1m.
    const double wx = -0.84752158, wy = -0.53076093;
    const double px = -wy, py = wx;   // 与弱轴垂直的可观测方向
    const double dx = wx * 1.5 + px * 0.1, dy = wy * 1.5 + py * 0.1;
    const double eff = consensusTranslationInnovation(dx, dy, wx, wy, /*ignore_weak=*/true);
    EXPECT_NEAR(eff, 0.1, 1e-6);
    // 不可退化/未忽略时必须保留完整新息, 真实位姿分歧仍能判丢.
    EXPECT_NEAR(consensusTranslationInnovation(dx, dy, wx, wy, false), std::hypot(dx, dy), 1e-6);
}

TEST(LocalizationConsensus, PreservesPerpendicularInnovation) {
    const double wx = -0.84752158, wy = -0.53076093;
    // 垂直方向偏 1.5m + 弱轴方向偏 2.0m: 忽略弱轴后仍应看到 1.5m 的可观测分歧.
    const double px = -wy, py = wx;
    const double dx = wx * 2.0 + px * 1.5;
    const double dy = wy * 2.0 + py * 1.5;
    const double eff = consensusTranslationInnovation(dx, dy, wx, wy, true);
    EXPECT_NEAR(eff, 1.5, 1e-6);
}

TEST(LocalizationConsensus, HandlesInvalidOrZeroWeakDir) {
    EXPECT_NEAR(consensusTranslationInnovation(0.3, -0.4, 0.0, 0.0, true), 0.5, 1e-9);
    EXPECT_NEAR(consensusTranslationInnovation(0.3, -0.4, 0.0, 0.0, false), 0.5, 1e-9);
}

TEST(AbsoluteCorridorGate, NonCorridorWeakAbsoluteIsIgnored) {
    // 普通区域: 不可信 2D (AMCL) 绝对观测必须忽略
    EXPECT_EQ(absoluteObservationGate(false, false, false, false), AbsoluteGateMode::kIgnore);
    // 即使 2D 自行报告"强锚"(协方差很小), 普通区域也不能重锚核心
    EXPECT_EQ(absoluteObservationGate(true, false, false, false), AbsoluteGateMode::kIgnore);
    // 长走廊退化模式: 不可信 2D 只允许沿弱轴的平移分量
    EXPECT_EQ(absoluteObservationGate(false, false, true, false), AbsoluteGateMode::kWeakAxisOnly);
    EXPECT_EQ(absoluteObservationGate(true, false, true, false), AbsoluteGateMode::kWeakAxisOnly);
    // 可信绝对观测 (反光贴): 普通区域也可只沿弱轴拉回; 强锚则完整观测
    EXPECT_EQ(absoluteObservationGate(false, false, false, true), AbsoluteGateMode::kWeakAxisOnly);
    EXPECT_EQ(absoluteObservationGate(true, false, false, true), AbsoluteGateMode::kFull);
    // 电梯 2D 主模式保持原有完整行为
    EXPECT_EQ(absoluteObservationGate(false, true, false, false), AbsoluteGateMode::kFull);
    EXPECT_EQ(absoluteObservationGate(true, true, false, true), AbsoluteGateMode::kFull);
}

TEST(AbsoluteCorridorGate, ProjectsDeltaOntoCorridorWeakAxis) {
    double ox = 0.0, oy = 0.0;
    const double wx = -0.84752158, wy = -0.53076093;
    // 沿弱轴 0.8m + 横向 0.6m -> 只保留沿弱轴 0.8m
    const double dx = wx * 0.8 + (-wy) * 0.6;
    const double dy = wy * 0.8 + (wx) * 0.6;
    ASSERT_TRUE(projectTranslationOntoAxis(dx, dy, wx, wy, ox, oy));
    EXPECT_NEAR(ox, wx * 0.8, 1e-6);
    EXPECT_NEAR(oy, wy * 0.8, 1e-6);
    // 弱轴无效 -> 不采纳任何平移
    EXPECT_FALSE(projectTranslationOntoAxis(1.0, 2.0, 0.0, 0.0, ox, oy));
    EXPECT_NEAR(ox, 0.0, 1e-9);
    EXPECT_NEAR(oy, 0.0, 1e-9);
}

TEST(MatchConsensus, AlternatingTwoSolutionsDoesNotOscillate) {
    PlanarMatchConsensus c;
    double ox = 0.0, oy = 0.0;
    // 两个沿廊竞争解 A/B 交替出现; guess 在原点.
    c.update(0.0, 0.0, 0.0, 1.0, 0.0, ox, oy);
    EXPECT_NEAR(ox, 1.0, 1e-9);
    for (int i = 1; i <= 10; ++i) {
        const double cx = (i % 2 == 1) ? -0.8 : 1.0;
        c.update(i * 0.1, 0.0, 0.0, cx, 0.0, ox, oy);
        EXPECT_NEAR(ox, 1.0, 1e-9) << "单帧/交替的另一解不能拉动输出";
    }
}

TEST(MatchConsensus, ConfirmedNewSolutionSwitchesAfterWindow) {
    PlanarMatchConsensus c;
    double ox = 0.0, oy = 0.0;
    c.update(0.0, 0.0, 0.0, 1.0, 0.0, ox, oy);     // 确认解 A=1.0
    c.update(0.1, 0.0, 0.0, -0.8, 0.0, ox, oy);    // 候选1 -> 保持 A
    EXPECT_NEAR(ox, 1.0, 1e-9);
    c.update(0.2, 0.0, 0.0, -0.8, 0.0, ox, oy);    // 候选2 -> 保持 A
    EXPECT_NEAR(ox, 1.0, 1e-9);
    c.update(0.3, 0.0, 0.0, -0.8, 0.0, ox, oy);    // 候选3 -> 确认切换
    EXPECT_NEAR(ox, -0.8, 1e-9);
}

TEST(MatchConsensus, FollowsGuessMotionAndSlowDrift) {
    PlanarMatchConsensus c;
    double ox = 0.0, oy = 0.0;
    c.update(0.0, 0.0, 0.0, 0.05, 0.0, ox, oy);
    // guess 前进 0.5m, 匹配残差缓慢变化 0.05m -> 直接跟随
    c.update(0.1, 0.5, 0.0, 0.55 + 0.05, 0.0, ox, oy);
    EXPECT_NEAR(ox, 0.60, 1e-9);
    EXPECT_NEAR(oy, 0.0, 1e-9);
}

TEST(MatchConsensus, ResetsAfterLongGap) {
    PlanarMatchConsensus c;
    double ox = 0.0, oy = 0.0;
    c.update(0.0, 0.0, 0.0, 1.0, 0.0, ox, oy);
    c.update(2.0, 0.0, 0.0, -0.8, 0.0, ox, oy);   // 断帧 >0.5s: 重新起算
    EXPECT_NEAR(ox, -0.8, 1e-9);
}

TEST(AbsoluteCorridorGate, Corridor2dAssistSwitch) {
    // 长走廊独立开关只关不可信 2D; 可信反光贴仍可按弱轴注入
    EXPECT_EQ(absoluteObservationGate(false, false, true, false, false),
              AbsoluteGateMode::kIgnore);
    EXPECT_EQ(absoluteObservationGate(true, false, true, false, false),
              AbsoluteGateMode::kIgnore);
    EXPECT_EQ(absoluteObservationGate(false, false, true, true, false),
              AbsoluteGateMode::kWeakAxisOnly);
    EXPECT_EQ(absoluteObservationGate(false, false, true, false, true),
              AbsoluteGateMode::kWeakAxisOnly);
    // 电梯模式不受走廊开关影响
    EXPECT_EQ(absoluteObservationGate(false, true, false, false, false),
              AbsoluteGateMode::kFull);
}

TEST(LocalizationConsensus, EvidenceGateUsesObservableComponentInCorridor) {
    // 走廊 mode1: 3D 匹配与先验沿弱轴差 1.8m、横向只差 0.15m.
    // 大修正证据门必须只看可观分量 (0.15 < 0.8), 不能判 ambiguous_no_evidence 触发 Escape.
    const double wx = 1.0, wy = 0.0;
    EXPECT_NEAR(consensusTranslationInnovation(-1.8, 0.15, wx, wy, true), 0.15, 1e-9);
    // 非走廊/可观时保留完整 1.8m, 正常的大跳变仍能被拦下.
    EXPECT_NEAR(consensusTranslationInnovation(-1.8, 0.15, wx, wy, false),
                std::hypot(1.8, 0.15), 1e-9);
    // 走廊里横向真的大漂移 (0.9m) 仍要触发证据检查.
    EXPECT_NEAR(consensusTranslationInnovation(-1.8, 0.9, wx, wy, true), 0.9, 1e-9);
}

TEST(WeakAxisLongitudinal, ConfirmsConsistentOffsetAndBoundsStepSigma) {
    WeakAxisLongitudinalFilter f;
    WeakAxisLongitudinalConfig cfg;
    cfg.confirm_frames = 2;
    cfg.confirm_timeout_s = 2.5;
    cfg.consistency_m = 0.5;
    cfg.max_offset_m = 2.0;
    cfg.min_sigma_m = 0.15;
    cfg.max_step_m = 0.25;
    auto r1 = f.update(0.0, 5.80, 1.5, 5.0, 1.5, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(r1.update);
    EXPECT_EQ(1, r1.streak);
    auto r2 = f.update(1.0, 5.75, 1.5, 5.0, 1.5, 1.0, 0.0, 0.04, cfg);
    EXPECT_TRUE(r2.update);
    EXPECT_EQ(2, r2.streak);
    EXPECT_NEAR(r2.along, 0.75, 1e-9);
    EXPECT_NEAR(r2.max_step, 0.25, 1e-9);
    // 时序确认后的观测不再被 Cauchy 方差放大压没: sigma 由观测协方差/下限决定.
    EXPECT_NEAR(r2.sigma, 0.20, 1e-9);
}

TEST(WeakAxisLongitudinal, RejectsAlternatingSignNoise) {
    WeakAxisLongitudinalFilter f;
    WeakAxisLongitudinalConfig cfg;
    cfg.confirm_frames = 2;
    cfg.consistency_m = 0.5;
    double t = 0.0;
    for (int i = 0; i < 10; ++i, t += 1.0) {
        const double along = (i % 2 == 0) ? 0.8 : -0.8;
        auto r = f.update(t, 5.0 + along, 1.5, 5.0, 1.5, 1.0, 0.0, 0.04, cfg);
        EXPECT_FALSE(r.update) << "交替符号噪声不能确认注入 i=" << i;
    }
}

TEST(WeakAxisLongitudinal, RejectsGrossOffsetOutlier) {
    WeakAxisLongitudinalFilter f;
    WeakAxisLongitudinalConfig cfg;
    cfg.confirm_frames = 2;
    cfg.max_offset_m = 2.0;
    auto r1 = f.update(0.0, 8.0, 1.5, 5.0, 1.5, 1.0, 0.0, 0.04, cfg);  // +3m 匹配失败/2D 漂
    EXPECT_FALSE(r1.update);
    EXPECT_TRUE(r1.offset_reject);
    auto r2 = f.update(1.0, 8.0, 1.5, 5.0, 1.5, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(r2.update);
    EXPECT_TRUE(r2.offset_reject);
}

TEST(WeakAxisLongitudinal, RejectsStaleAbsoluteWhileMoving) {
    WeakAxisLongitudinalFilter f;
    WeakAxisLongitudinalConfig cfg;
    cfg.confirm_frames = 2;
    cfg.consistency_m = 0.5;
    cfg.motion_slack_m = 0.35;
    cfg.motion_ratio = 0.25;
    // 2D 绝对位置在 t=0 和 t=1 基本不动 (冻结/迟滞), 而 3D 估计前进了 0.8m -> 拒收.
    auto r0 = f.update(0.0, 0.0, 1.5, 0.0, 1.5, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(r0.update);
    auto r1 = f.update(1.0, 0.1, 1.5, 0.8, 1.5, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(r1.update);
    EXPECT_TRUE(r1.motion_reject);
    EXPECT_EQ(0, r1.streak);
    // 2D 追上来的一帧位移突变先作为新基准 (仍拒收), 之后 2D 与 3D 同步移动的两帧才允许确认.
    auto r2 = f.update(2.0, 1.7, 1.5, 1.6, 1.5, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(r2.update);
    EXPECT_TRUE(r2.motion_reject);
    auto r3 = f.update(3.0, 2.5, 1.5, 2.4, 1.5, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(r3.update);
    EXPECT_EQ(1, r3.streak);
    auto r4 = f.update(4.0, 3.3, 1.5, 3.2, 1.5, 1.0, 0.0, 0.04, cfg);
    EXPECT_TRUE(r4.update);
    EXPECT_NEAR(r4.along, 0.1, 1e-9);
}

TEST(WeakAxisLongitudinal, ResetsOnWeakAxisDirectionChangeOrTimeout) {
    WeakAxisLongitudinalFilter f;
    WeakAxisLongitudinalConfig cfg;
    cfg.confirm_frames = 2;
    cfg.confirm_timeout_s = 2.5;
    cfg.consistency_m = 0.5;
    EXPECT_FALSE(f.update(0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.04, cfg).update);
    // 弱轴改到 y 方向: 旧 streak 清掉
    auto ry = f.update(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.04, cfg);
    EXPECT_FALSE(ry.update);
    EXPECT_EQ(1, ry.streak);
    // 间隔超过 timeout -> 重新计数
    auto rt = f.update(5.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.04, cfg);
    EXPECT_FALSE(rt.update);
    EXPECT_EQ(1, rt.streak);
}

TEST(RobustAbsCov, CovarianceFloorLimitsWeakAxisGain) {
    // 无论先验沿轴方差 P 多大, 注入增益 K=P/(P+R) 不超过 gain_max.
    for (double p : {0.05, 0.2, 1.0, 5.0}) {
        const double r = weakAxisCovarianceFloor(p, 0.10);
        const double k = p / (p + r);
        EXPECT_NEAR(k, 0.10, 1e-9);
    }
    EXPECT_DOUBLE_EQ(weakAxisCovarianceFloor(0.0, 0.10), 0.0);
    EXPECT_DOUBLE_EQ(weakAxisCovarianceFloor(1.0, 0.0), 0.0);
    EXPECT_DOUBLE_EQ(weakAxisCovarianceFloor(-1.0, 0.10), 0.0);
}

TEST(RobustAbsCov, CovarianceGrowsWithInnovationInsteadOfHardGate) {
    // 小新息保持原协方差; 新息越大方差按 Cauchy 平滑放大 (无二元拒绝门限)
    EXPECT_NEAR(robustAbsCovScale(0.0, 0.25), 1.0, 1e-12);
    EXPECT_NEAR(robustAbsCovScale(0.25, 0.25), 2.0, 1e-9);
    EXPECT_NEAR(robustAbsCovScale(-0.50, 0.25), 5.0, 1e-9);
    EXPECT_GT(robustAbsCovScale(300.0, 0.25), 1.0e5);
    // 尺度 <=0 时关闭放大
    EXPECT_NEAR(robustAbsCovScale(10.0, 0.0), 1.0, 1e-12);
}

TEST(WeakAxisLongitudinal, AxisSignFlipDoesNotRestartConfirmation) {
    WeakAxisLongitudinalFilter f;
    WeakAxisLongitudinalConfig cfg;
    cfg.confirm_frames = 2;
    cfg.consistency_m = 0.5;
    // 世界系残差固定 +0.4m; 第二帧弱轴特征向量反号.
    auto r1 = f.update(0.0, 0.4, 0.0, 0.0, 0.0, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(r1.update);
    EXPECT_EQ(1, r1.streak);
    auto r2 = f.update(1.0, 0.4, 0.0, 0.0, 0.0, -1.0, 0.0, 0.04, cfg);
    EXPECT_TRUE(r2.update) << "反号弱轴不应清空确认历史";
    EXPECT_NEAR(r2.along, 0.4, 1e-9);
    EXPECT_NEAR(r2.axis_x, 1.0, 1e-9) << "注入必须使用对齐后的轴";
}

TEST(WeakAxisLongitudinal, DuplicateTimestampDoesNotCountTwice) {
    WeakAxisLongitudinalFilter f;
    WeakAxisLongitudinalConfig cfg;
    cfg.confirm_frames = 2;
    cfg.consistency_m = 0.5;
    auto r1 = f.update(1.0, 0.4, 0.0, 0.0, 0.0, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(r1.update);
    auto dup = f.update(1.0, 0.4, 0.0, 0.0, 0.0, 1.0, 0.0, 0.04, cfg);
    EXPECT_FALSE(dup.update);
    EXPECT_TRUE(dup.duplicate_or_stale);
    // 下一条真实新观测应能确认 (streak 从 1 到 2).
    auto r2 = f.update(2.0, 0.4, 0.0, 0.0, 0.0, 1.0, 0.0, 0.04, cfg);
    EXPECT_TRUE(r2.update);
    EXPECT_EQ(2, r2.streak);
}

TEST(AbsoluteStrongAnchor, WeakAxisOnlyDoesNotCountAsStrongAnchor) {
    EXPECT_FALSE(absoluteStrongAnchorApplies(false, AbsoluteGateMode::kWeakAxisOnly));
    EXPECT_FALSE(absoluteStrongAnchorApplies(true, AbsoluteGateMode::kWeakAxisOnly));
    EXPECT_TRUE(absoluteStrongAnchorApplies(true, AbsoluteGateMode::kFull));
    EXPECT_FALSE(absoluteStrongAnchorApplies(false, AbsoluteGateMode::kFull));
}

// ---- 不可信 2D 大创新的连续确认 (2026-12-25 E05/E09) ----
// 电梯里 NDT/AMCL 的大修正 (> reset_trans) 不能只凭小协方差就触发全姿态重锚:
// 需要连续 confirm_frames 份**独立**观测残差一致, 且 2D 与 3D 的同期位移一致 (排除冻结/滞后的源).

TEST(AbsBigCorrection, NeedsConsecutiveConsistentObservations) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;   // confirm_frames=2
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.x = 4.2; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0; a.t = 0.0;
    EXPECT_FALSE(tr.update(a, cfg));
    EXPECT_EQ(1, tr.streak());
    a.t = 0.1;
    EXPECT_TRUE(tr.update(a, cfg));
    EXPECT_EQ(2, tr.streak());
}

TEST(AbsBigCorrection, NonStrongNeverConfirms) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = true;
    a.strong = false;                 // 有不可信方向 / 解释度低: 跟踪级, 不能重锚
    a.x = 4.2; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    for (int i = 0; i < 5; ++i) {
        a.t = 0.1 * i;
        EXPECT_FALSE(tr.update(a, cfg)) << i;
    }
    EXPECT_EQ(0, tr.streak());
}

TEST(AbsBigCorrection, InconsistentResidualRestarts) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.t = 0.0; a.x = 4.2; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    EXPECT_FALSE(tr.update(a, cfg));
    a.t = 0.1; a.x = 5.0;             // 残差从 1.2 跳到 2.0 (> consistency 0.5)
    EXPECT_FALSE(tr.update(a, cfg));
    EXPECT_EQ(1, tr.streak());
}

TEST(AbsBigCorrection, FrozenSourceFailsMotionGate) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.t = 0.0; a.x = 4.0; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    EXPECT_FALSE(tr.update(a, cfg));
    // 观测没动, 估计走了 0.9m: 残差仍是 1.0 (一致), 但运动不一致 -> 不能确认
    a.t = 0.1; a.est_x = 3.9;
    EXPECT_FALSE(tr.update(a, cfg));
    EXPECT_EQ(1, tr.streak());
}

// 估计与观测一起动 (同步良好): 运动门通过, 正常确认.
TEST(AbsBigCorrection, ConsistentMotionPassesMotionGate) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.t = 0.0; a.x = 4.0; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    EXPECT_FALSE(tr.update(a, cfg));
    a.t = 0.1; a.x = 4.4; a.est_x = 3.4;
    EXPECT_TRUE(tr.update(a, cfg));
    EXPECT_EQ(2, tr.streak());
}

// 真实故障形态 (评审 I-4): 10 Hz 观测, 车以 1 m/s 走, 2D 源卡在原地. 容差必须按观测间隔归一
// (motion_slack_m 是走廊 1 Hz 场景标定的"每秒"容差): 旧的固定 0.35m 在相隔 0.1s 的两份观测之间
// 形同虚设 —— 车要在一帧里挪 0.35m 以上才会被拒.
TEST(AbsBigCorrection, FrozenSourceAtOneMeterPerSecondIsRejected) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.t = 0.0; a.x = 4.0; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    EXPECT_FALSE(tr.update(a, cfg));
    a.t = 0.1; a.est_x = 3.1;   // 估计走了 0.1m (1 m/s), 观测没动
    EXPECT_FALSE(tr.update(a, cfg)) << "冻结的 2D 源在 1 m/s 下必须被运动门拦住";
    EXPECT_EQ(1, tr.streak());
}

// 正常同步: 观测与估计一起走 0.035m/帧 (0.35 m/s 进梯), 两份即确认.
TEST(AbsBigCorrection, ConsistentMotionAtElevatorSpeedIsConfirmed) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.t = 0.0; a.x = 4.0; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    EXPECT_FALSE(tr.update(a, cfg));
    a.t = 0.1; a.x = 4.035; a.est_x = 3.035;
    EXPECT_TRUE(tr.update(a, cfg));
    EXPECT_EQ(2, tr.streak());
}

TEST(AbsBigCorrection, DuplicateTimestampDoesNotCount) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.t = 0.1; a.x = 4.2; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    EXPECT_FALSE(tr.update(a, cfg));
    EXPECT_FALSE(tr.update(a, cfg)) << "同一时间戳的重复观测不是独立证据";
    EXPECT_EQ(1, tr.streak());
    a.t = 0.2;
    EXPECT_TRUE(tr.update(a, cfg));
}

TEST(AbsBigCorrection, GapRestarts) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.t = 0.0; a.x = 4.2; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    EXPECT_FALSE(tr.update(a, cfg));
    a.t = 3.0;                        // > confirm_timeout_s (2.5)
    EXPECT_FALSE(tr.update(a, cfg));
    EXPECT_EQ(1, tr.streak());
}

TEST(AbsBigCorrection, InvalidOrResetClearsStreak) {
    AbsBigCorrectionTracker tr;
    WeakAxisLongitudinalConfig cfg;
    AbsBigCorrectionInput a;
    a.valid = a.strong = true;
    a.t = 0.0; a.x = 4.2; a.y = 3.0; a.est_x = 3.0; a.est_y = 3.0;
    tr.update(a, cfg);
    a.t = 0.1;
    EXPECT_TRUE(tr.update(a, cfg));
    AbsBigCorrectionInput none;       // 本帧没有大修正: 连续性断开
    EXPECT_FALSE(tr.update(none, cfg));
    EXPECT_EQ(0, tr.streak());
    tr.reset();
    EXPECT_EQ(0, tr.streak());
    a.t = 0.3;
    EXPECT_FALSE(tr.update(a, cfg)) << "reset 后重新从 1 起算";
    EXPECT_EQ(1, tr.streak());
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
