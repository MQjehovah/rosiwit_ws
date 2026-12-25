#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "algorithms/localization/corridor_longitudinal_belief.h"
#include "algorithms/localization/fusion/ekf_pose_fusion.h"

using namespace rosiwit_slam;

namespace {
PoseStamped makePose(double x, double y, double t) {
    PoseStamped p;
    p.time = t;
    p.trans = Eigen::Vector3d(x, y, 0.0);
    p.rot = Eigen::Matrix3d::Identity();
    return p;
}

CorridorLongitudinalBeliefConfig smallCfg() {
    CorridorLongitudinalBeliefConfig c;
    c.range_m = 4.0;
    c.step_m = 0.1;
    c.init_sigma_m = 0.5;
    c.motion_sigma_m = 0.06;
    c.motion_sigma_ratio = 0.05;
    c.min_meas_sigma_m = 0.15;
    c.outlier_prob = 0.08;
    c.mode_radius_m = 0.4;
    c.min_mode_mass = 0.75;
    return c;
}
}  // namespace

TEST(CorridorLongitudinalBelief, ParsesModeAndDefaultsToLegacy) {
    EXPECT_EQ(parseCorridorLongitudinalMode("legacy"), CorridorLongitudinalMode::Legacy);
    EXPECT_EQ(parseCorridorLongitudinalMode("multi_hypothesis"),
              CorridorLongitudinalMode::MultiHypothesis);
    EXPECT_EQ(parseCorridorLongitudinalMode(""), CorridorLongitudinalMode::Legacy);
    EXPECT_EQ(parseCorridorLongitudinalMode("unknown"), CorridorLongitudinalMode::Legacy);
    EXPECT_STREQ(corridorLongitudinalModeName(CorridorLongitudinalMode::Legacy), "legacy");
    EXPECT_STREQ(corridorLongitudinalModeName(CorridorLongitudinalMode::MultiHypothesis),
                 "multi_hypothesis");
}

TEST(CorridorLongitudinalBelief, LocalProjectionIsTranslationAndJitterRobust) {
    // 地图坐标偏置 ~(-23,-55); 局部原点取激活位姿, 测量点只在前方 1.5m 处.
    // 轴抖动 0.6°: 世界投影 p·axis 会平移 ~0.6m, 但局部投影 (p-origin)·axis
    // 只变化 ~1.5m * 0.0105 = 0.016m —— 坐标表示与地图绝对原点无关.
    const double ox = -23.0, oy = -55.0;
    const double ax0 = -0.998333, ay0 = -0.057712;
    // 与 ax0/ay0 夹角 ~0.6° 的轴
    const double th = 0.0105;
    const double ax1 = ax0 * std::cos(th) - ay0 * std::sin(th);
    const double ay1 = ax0 * std::sin(th) + ay0 * std::cos(th);
    const double px = ox + ax0 * 1.5;
    const double py = oy + ay0 * 1.5;
    const double s0 = corridorLocalProjection(px, py, ox, oy, ax0, ay0);
    const double s1 = corridorLocalProjection(px, py, ox, oy, ax1, ay1);
    EXPECT_NEAR(s0, 1.5, 1e-6);
    EXPECT_NEAR(s1, s0, 0.03);
    // 对照: 世界坐标投影受原点偏置放大, 同一轴抖动会跳变 ~0.6m.
    const double w0 = px * ax0 + py * ay0;
    const double w1 = px * ax1 + py * ay1;
    EXPECT_GT(std::fabs(w1 - w0), 0.4);
}

TEST(CorridorLongitudinalBelief, ActivateIsUncertainUntilMeasurementsConverge) {
    CorridorLongitudinalBelief b;
    b.configure(smallCfg());
    b.activate(0.0, 1.0, 0.0);
    ASSERT_TRUE(b.active());
    // 初始化 sigma=0.5 时，±0.4m 窗口内的质量不到 75%，不允许直接把位姿拉过去。
    EXPECT_FALSE(b.confident());

    for (int i = 0; i < 6; ++i) b.updateGaussian(0.8, 0.15);
    EXPECT_TRUE(b.confident());
    EXPECT_NEAR(b.mean(), 0.8, 0.12);
    EXPECT_GT(b.peakMass(), 0.75);
    EXPECT_LT(b.sigma(), 0.35);
}

TEST(CorridorLongitudinalBelief, SingleContradictoryMeasurementDoesNotJump) {
    CorridorLongitudinalBelief b;
    b.configure(smallCfg());
    b.activate(0.0, 1.0, 0.0);
    for (int i = 0; i < 5; ++i) b.updateGaussian(0.0, 0.15);
    ASSERT_TRUE(b.confident());
    const double before = b.mean();

    // 单帧 2.5m 跳变（坏 2D/3D 观测）：后验应保留原假设，不被单帧拉走。
    b.updateGaussian(2.5, 0.15);
    EXPECT_NEAR(b.mean(), before, 0.10);
    EXPECT_TRUE(b.confident());
}

TEST(CorridorLongitudinalBelief, AlternatingContradictoryModesStayUnconfident) {
    auto cfg = smallCfg();
    cfg.outlier_prob = 0.05;
    cfg.birth_prob = 0.15;
    CorridorLongitudinalBelief b;
    b.configure(cfg);
    b.activate(0.0, 1.0, 0.0);
    // 两个相隔 1.6m 的矛盾模式交替出现: 多假设应同时保留, 不能单峰自信地左右跳.
    for (int i = 0; i < 8; ++i) {
        b.updateGaussian((i % 2 == 0) ? -0.8 : 0.8, 0.15);
    }
    EXPECT_FALSE(b.confident());
    EXPECT_LT(b.peakMass(), cfg.min_mode_mass);
}

TEST(CorridorLongitudinalBelief, MotionPredictionMovesBeliefAndGrowsSigma) {
    CorridorLongitudinalBelief b;
    b.configure(smallCfg());
    b.activate(0.0, 1.0, 0.0);
    for (int i = 0; i < 5; ++i) b.updateGaussian(0.0, 0.15);
    const double s0 = b.sigma();

    b.predict(1.2);
    EXPECT_NEAR(b.mean(), 1.2, 0.03);
    EXPECT_GT(b.sigma(), s0);
}

TEST(CorridorLongitudinalBelief, AxisSignIsCanonicalizedAndTurnResets) {
    CorridorLongitudinalBelief b;
    b.configure(smallCfg());
    b.activate(0.0, 1.0, 0.0);
    EXPECT_TRUE(b.updateAxis(-1.0, 0.0, 0.98));
    EXPECT_NEAR(b.axisX(), 1.0, 1e-9);
    EXPECT_NEAR(b.axisY(), 0.0, 1e-9);
    // 走廊拐 90°：轴不再兼容，需要上层重置/重新激活。
    EXPECT_FALSE(b.updateAxis(0.0, 1.0, 0.98));
}

// 复现走廊尽头掉头场景的核心链路: 3D 匹配掉进 +1.04m 的稳定错峰, 且在掉头/出口处
// 自报 trans_ratio 恢复, 2D 正确观测保持在 0 附近. belief 管理纵向 + ESKF 显式 hold
// 走廊轴 -> 错峰只能提供横向/航向, 不能把位姿沿廊拉进禁行区.
TEST(CorridorLongitudinalBelief, Wrong3dModeAtCorridorEndCannotMoveHeldAxis) {
    auto cfg = smallCfg();
    cfg.outlier_prob = 0.05;
    cfg.max_step_m = 0.25;
    CorridorLongitudinalBelief b;
    b.configure(cfg);
    b.activate(0.0, 1.0, 0.0);
    for (int i = 0; i < 10; ++i) b.updateGaussian(0.0, 0.15);
    ASSERT_TRUE(b.confident());

    PoseFusionConfig fc;
    fc.trans_update_mode = 1;
    fc.gain_trans = 0.6;
    fc.chi2_gate = 50.0;
    fc.reject_in_place_trans = false;
    fc.trans_cov_floor = 1e-4;
    fc.degenerate_trans_ratio = 0.06;
    fc.up_body = Eigen::Vector3d::UnitZ();
    fc.up_body_valid = true;

    EkfPoseFusion f;
    f.configure(fc);
    f.reset(makePose(0.0, 0.0, 0.0));
    MatchResult res;
    res.converged = true;
    res.fitness = 0.74;
    res.trans_ratio = 0.30;   // 匹配自报"已恢复可观", 实为走廊尽头另一个稳定局部峰
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity();
    cov.block<3, 3>(0, 0) *= 1e-4;
    cov.block<3, 3>(3, 3) *= 1e-2;

    for (int k = 1; k <= 30; ++k) {
        const double t = 0.1 * k;
        f.setAlongAxisHold(true);
        f.setAlongAxisHoldAxis(Eigen::Vector3d(1.0, 0.0, 0.0));
        f.onMatch(makePose(1.04, 0.0, t), cov, res);

        // 2D 观测持续指向真实位置 (走廊尽头目标点 0), 且 belief 始终单峰.
        b.predict(0.0);
        b.updateGaussian(0.0, 0.15);
        const PoseStamped fp = f.predict(t);
        const double off = b.mean() - fp.trans.x();
        const double sig = std::max(cfg.min_meas_sigma_m, b.sigma());
        f.onAxisObservation(Eigen::Vector3d(1.0, 0.0, 0.0), off, sig, cfg.max_step_m);
    }
    const PoseStamped out = f.predict(3.0);
    EXPECT_NEAR(out.trans.x(), 0.0, 0.08) << "3D 稳定错峰不能沿走廊轴把位姿拉走";
    EXPECT_NEAR(out.trans.y(), 0.0, 0.08);
}

TEST(CorridorLongitudinalBelief, OutOfRangeAndNonFiniteInputsAreSafe) {
    CorridorLongitudinalBelief b;
    b.configure(smallCfg());
    b.activate(0.0, 1.0, 0.0);
    for (int i = 0; i < 4; ++i) b.updateGaussian(0.0, 0.15);
    const double before = b.mean();
    b.updateGaussian(1e9, 0.15);
    b.updateGaussian(NAN, 0.15);
    b.predict(NAN);
    EXPECT_TRUE(b.active());
    EXPECT_TRUE(std::isfinite(b.mean()));
    EXPECT_NEAR(b.mean(), before, 0.15);
}

TEST(CorridorLongitudinalBelief, InjectionOffsetUsesLocalOrigin) {
    // 原点 (-350,0), 当前位姿 (-349,0), 后验均值 1m: 正确残差为 0.
    // 世界坐标投影 p·axis 会算成 350m (M01 复现).
    const double off = corridorBeliefInjectionOffset(
        1.0, -349.0, 0.0, -350.0, 0.0, 1.0, 0.0);
    EXPECT_NEAR(off, 0.0, 1e-12);
    const double off2 = corridorBeliefInjectionOffset(
        1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    EXPECT_NEAR(off2, 0.0, 1e-12);
    const double ax = 0.6, ay = 0.8;
    const double px = -350.0 + 2.0 * ax, py = 10.0 + 2.0 * ay;
    const double off3 = corridorBeliefInjectionOffset(2.0, px, py, -350.0, 10.0, ax, ay);
    EXPECT_NEAR(off3, 0.0, 1e-12);
}

TEST(CorridorLongitudinalBelief, EvidenceRequiresTwoValidResiduals) {
    CorridorLongitudinalBeliefConfig cfg;
    cfg.discrim_trans_m = 0.8;
    cfg.discrim_residual_ratio = 0.8;
    EXPECT_TRUE(corridorBeliefResidualEvidenceOk(0.2, -1.0, -1.0, cfg));
    EXPECT_TRUE(corridorBeliefResidualEvidenceOk(1.2, 0.10, 0.04, cfg));
    EXPECT_FALSE(corridorBeliefResidualEvidenceOk(1.2, -1.0, 0.04, cfg));
    EXPECT_FALSE(corridorBeliefResidualEvidenceOk(1.2, 0.10, -1.0, cfg));
    EXPECT_FALSE(corridorBeliefResidualEvidenceOk(1.2, 0.10, NAN, cfg));
    EXPECT_FALSE(corridorBeliefResidualEvidenceOk(1.2, 0.10, 0.09, cfg));
}

TEST(CorridorLongitudinalBelief, InvalidAxisVarianceIsRejected) {
    EXPECT_TRUE(corridorBeliefAxisVarianceValid(0.0));
    EXPECT_TRUE(corridorBeliefAxisVarianceValid(0.04));
    EXPECT_FALSE(corridorBeliefAxisVarianceValid(-0.01));
    EXPECT_FALSE(corridorBeliefAxisVarianceValid(NAN));
    EXPECT_FALSE(corridorBeliefAxisVarianceValid(INFINITY));
}

TEST(CorridorLongitudinalBelief, ReleaseRequiresAcceptedConsistentConfidentNormal) {
    EXPECT_TRUE(corridorBeliefReleaseReady(true, true, true, true, true, 10, 10));
    EXPECT_FALSE(corridorBeliefReleaseReady(false, true, true, true, true, 10, 10));
    EXPECT_FALSE(corridorBeliefReleaseReady(true, false, true, true, true, 10, 10));
    EXPECT_FALSE(corridorBeliefReleaseReady(true, true, false, true, true, 10, 10));
    EXPECT_FALSE(corridorBeliefReleaseReady(true, true, true, false, true, 10, 10));
    EXPECT_FALSE(corridorBeliefReleaseReady(true, true, true, true, false, 10, 10));
    EXPECT_FALSE(corridorBeliefReleaseReady(true, true, true, true, true, 9, 10));
}
