#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/fusion/ekf_pose_fusion.h"

using namespace rosiwit_slam;

namespace {
PoseStamped makePose(double x, double y, double yaw, double t) {
    PoseStamped p;
    p.time = t;
    p.trans = Eigen::Vector3d(x, y, 0.0);
    p.rot = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return p;
}

PoseFusionConfig makeCfg(int mode) {
    PoseFusionConfig c;
    c.trans_update_mode = mode;
    c.gain_trans = 0.6;
    c.chi2_gate = 50.0;
    c.reject_in_place_trans = false;
    c.trans_cov_floor = 1e-4;
    c.up_body = Eigen::Vector3d::UnitZ();
    c.up_body_valid = true;
    return c;
}

// 45° 斜走廊: 弱方向 (1,1)/√2, 方差比横向大 4 个数量级。
Eigen::Matrix<double, 6, 6> makeRotatedCov(Eigen::Vector3d* weak_out = nullptr,
                                           Eigen::Vector3d* strong_out = nullptr) {
    const double a = M_PI / 4.0;
    Eigen::Matrix3d V;
    V << std::cos(a), -std::sin(a), 0.0,
         std::sin(a),  std::cos(a), 0.0,
         0.0,          0.0,         1.0;
    const Eigen::Matrix3d R = V * Eigen::Vector3d(100.0, 0.01, 0.01).asDiagonal() * V.transpose();
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity();
    for (int i = 0; i < 3; ++i) cov(i, i) = 1e-4;   // 旋转: 可信
    cov.block<3, 3>(3, 3) = R;
    if (weak_out) *weak_out = V.col(0);
    if (strong_out) *strong_out = V.col(1);
    return cov;
}
}  // namespace

// 方向性更新: 沿弱方向的新息不跟, 沿横向照常修正 (斜走廊不再两轴一起降权)。
TEST(EkfFusionDirectional, WeakAxisIsNotFollowed) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCov(&weak, &strong);
    // 新息: 横向 0.1 m + 沿廊 0.5 m
    const Eigen::Vector3d e = 0.1 * strong + 0.5 * weak;

    EkfPoseFusion f;
    f.configure(makeCfg(1));
    f.reset(makePose(0, 0, 0, 0));
    f.onMatch(makePose(e.x(), e.y(), 0.0, 0.1), cov, MatchResult{});

    const FusionDiag d = f.diag();
    ASSERT_EQ(d.accepted, 1);
    EXPECT_LT(d.dir_gain_weak, 0.05);
    EXPECT_GT(d.dir_gain_strong, 0.5);

    const PoseStamped out = f.predict(0.1);
    const Eigen::Vector3d delta = out.trans;
    EXPECT_LT(std::fabs(delta.dot(weak)), 0.01);      // 弱方向几乎不动
    EXPECT_GT(delta.dot(strong), 0.04);               // 横向修正保留 (0.1*0.6)
}

// legacy 模式 (按世界轴取对角线) 在斜走廊里把弱方向方差摊到两个轴,
// 结果横向修正也被一起压掉 —— 这就是"走廊里横向也修不动"的老问题。
TEST(EkfFusionDirectional, LegacyUnderCorrectsTransverseInRotatedCorridor) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCov(&weak, &strong);
    const Eigen::Vector3d e = 0.1 * strong + 0.5 * weak;

    EkfPoseFusion f;
    f.configure(makeCfg(0));
    f.reset(makePose(0, 0, 0, 0));
    f.onMatch(makePose(e.x(), e.y(), 0.0, 0.1), cov, MatchResult{});

    const PoseStamped out = f.predict(0.1);
    EXPECT_LT(out.trans.norm(), 0.01);   // 两个方向都被压掉
}

// shadow: 实际仍走 legacy, 但诊断能量化"方向性方案会多修多少"。
TEST(EkfFusionDirectional, ShadowAppliesLegacyButReportsDiff) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCov(&weak, &strong);
    const Eigen::Vector3d e = 0.1 * strong + 0.5 * weak;

    EkfPoseFusion f;
    f.configure(makeCfg(2));
    f.reset(makePose(0, 0, 0, 0));
    f.onMatch(makePose(e.x(), e.y(), 0.0, 0.1), cov, MatchResult{});

    const FusionDiag d = f.diag();
    ASSERT_EQ(d.accepted, 1);
    EXPECT_GT(d.shadow_trans_diff, 0.03);
    EXPECT_GT(d.dir_gain_strong, 0.5);
    EXPECT_LT(d.dir_gain_weak, 0.05);
    EXPECT_LT(f.predict(0.1).trans.norm(), 0.01);   // legacy 行为
}

// 弱方向的大方差必须把新息吃掉: 沿廊漂 2 m 也不能被 chi2 拒收
// (拒收了就再也没有机会用后续端墙把它拉回来)。
TEST(EkfFusionDirectional, LargeWeakAxisInnovationIsNotRejected) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCov(&weak, &strong);
    const Eigen::Vector3d drift = 2.0 * weak;

    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.chi2_gate = 20.0;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));
    f.onMatch(makePose(0, 0, 0, 0.05), cov, MatchResult{});
    f.onMatch(makePose(drift.x(), drift.y(), 0.0, 0.1), cov, MatchResult{});

    const FusionDiag d = f.diag();
    EXPECT_EQ(d.rejected_chi2, 0);
    EXPECT_EQ(d.accepted, 2);
    // 也不会被"拉过去": 一帧限幅 0.15 m 以内, 且弱方向增益≈0
    EXPECT_LT(f.predict(0.1).trans.dot(weak), 0.01);
}

// 原地旋转帧: 平移观测被丢弃, 平移协方差也不能跟着收缩。
TEST(EkfFusionDirectional, InPlaceDoesNotShrinkTranslationCov) {
    auto cfg = makeCfg(1);
    cfg.reject_in_place_trans = true;
    cfg.in_place_yaw_step_deg = 1.0;
    cfg.chi2_gate = 1e9;
    EkfPoseFusion f;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));

    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
    cov.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * 1e-4;
    cov.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * 0.1;

    f.onMatch(makePose(0, 0, 0, 0.0), cov, MatchResult{});
    Eigen::Matrix<double, 6, 6> before;
    ASSERT_TRUE(f.getCov(before));

    // 静止 + yaw 转 5° -> in_place
    f.onMatch(makePose(0, 0, 5.0 * M_PI / 180.0, 0.1), cov, MatchResult{});
    Eigen::Matrix<double, 6, 6> after;
    ASSERT_TRUE(f.getCov(after));
    for (int i = 3; i < 6; ++i) {
        EXPECT_NEAR(after(i, i), before(i, i), 1e-12);
    }
}

// 沿轴观测: 只动 axis 方向, 单帧有上限, 不重锚 (不重置状态)。
TEST(EkfFusionDirectional, AxisObservationIsBoundedAndOnlyMovesAxis) {
    EkfPoseFusion f;
    f.configure(makeCfg(1));
    f.reset(makePose(10.0, 20.0, 0, 0));

    f.onAxisObservation(Eigen::Vector3d::UnitX(), /*offset=*/0.5,
                        /*sigma=*/0.05, /*max_step=*/0.15);
    const FusionDiag d = f.diag();
    ASSERT_EQ(d.axis_updates, 1);
    EXPECT_GT(d.last_axis_applied, 0.0);
    EXPECT_LE(d.last_axis_applied, 0.15 + 1e-9);

    const PoseStamped out = f.predict(0.0);
    EXPECT_NEAR(out.trans.y(), 20.0, 1e-9);
    EXPECT_NEAR(out.trans.z(), 0.0, 1e-9);
    EXPECT_NEAR(out.trans.x(), 10.0 + d.last_axis_applied, 1e-9);
}
