#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/fusion/ekf_pose_fusion.h"
#include "algorithms/localization/motion_prior/ekf_motion_prior.h"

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

// 同上, 但弱方向方差可调 (默认 100; 现场走廊里约 0.2~0.3)。
Eigen::Matrix<double, 6, 6> makeRotatedCovVar(double weak_var,
                                             Eigen::Vector3d* weak_out = nullptr,
                                             Eigen::Vector3d* strong_out = nullptr) {
    const double a = M_PI / 4.0;
    Eigen::Matrix3d V;
    V << std::cos(a), -std::sin(a), 0.0,
         std::sin(a),  std::cos(a), 0.0,
         0.0,          0.0,         1.0;
    const Eigen::Matrix3d R = V * Eigen::Vector3d(weak_var, 0.01, 0.01).asDiagonal() * V.transpose();
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity();
    for (int i = 0; i < 3; ++i) cov(i, i) = 1e-4;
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
TEST(EkfFusionDirectional, Chi2OutlierCannotTriggerInPlaceOnNextStraightFix) {
    auto cfg = makeCfg(1);
    cfg.reject_in_place_trans = true;
    cfg.in_place_yaw_step_deg = 1.0;
    EkfPoseFusion f;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 1.0));
    const Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * .001;
    f.onMatch(makePose(0, 0, 0, 1.0), cov, MatchResult{});
    f.onMatch(makePose(10, 0, .2, 1.1), cov, MatchResult{});
    ASSERT_EQ(1, f.diag().rejected_chi2);
    f.onMatch(makePose(.02, 0, 0, 1.2), cov, MatchResult{});
    EXPECT_EQ(2, f.diag().accepted);
    EXPECT_EQ(0, f.diag().rejected_in_place);
    EXPECT_GT(f.predict(1.2).trans.x(), .005);
}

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

// ---- 退化/走廊: 沿轴不修 (2026-12-03, degeneracy-aware) ----
// 走廊态下弱方向增益必须为 0: 车静止时匹配给出持续的沿轴新息, 位姿不能跟着爬。
// 这就是现场"车不动、位姿后撤 2.6 m"的机制。
TEST(EkfFusionDirectional, AxisHoldDoesNotDragStationaryPose) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCovVar(0.30, &weak, &strong);   // sigma_weak≈0.55 m
    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.degenerate_trans_ratio = 0.06;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));
    f.setAlongAxisHold(true);

    MatchResult res;
    res.converged = true;
    res.trans_ratio = 0.10;   // 走廊实测区间: 不算退化, 但沿轴匹配不可信
    res.fitness = 0.9;
    const Eigen::Vector3d target = 1.5 * weak;
    for (int k = 1; k <= 80; ++k) {
        f.onMatch(makePose(target.x(), target.y(), 0.0, 0.1 * k), cov, res);
    }
    EXPECT_LT(std::fabs(f.predict(8.0).trans.dot(weak)), 0.05)
        << "走廊态沿轴不修, 静止位姿不能被匹配拖走";

    // 对照: 关掉 hold, 同样的匹配会把位姿拉走 (现场后撤的机制)
    EkfPoseFusion g;
    g.configure(cfg);
    g.reset(makePose(0, 0, 0, 0));
    for (int k = 1; k <= 80; ++k) {
        g.onMatch(makePose(target.x(), target.y(), 0.0, 0.1 * k), cov, res);
    }
    EXPECT_GT(std::fabs(g.predict(8.0).trans.dot(weak)), 0.3)
        << "没有 hold 时弱方向增益会把位姿拉向匹配";
}

// 显式指定保持轴: 纵向 belief 管理走廊轴时, 即使匹配协方差的弱特征方向不同,
// 也必须沿 belief 轴保持; 不能让 3D 匹配沿该轴的错位解落进位姿。
TEST(EkfFusionDirectional, ExplicitReplacementInDefaultMode) {
    EkfPoseFusion f;
    f.configure(makeCfg(0));
    f.reset(makePose(0,0,0,0));
    f.setAlongAxisHold(true);
    f.setAlongAxisHoldAxis(Eigen::Vector3d::UnitX());
    MatchResult r;
    r.converged=true;
    r.trans_ratio=.5;
    r.fitness=.9;
    const auto cov=makeRotatedCovVar(.03);
    f.onMatch(makePose(.30,.08,0,.1),cov,r);
    const auto before=f.predict(.1);
    EXPECT_NEAR(before.trans.x(),0.,1e-7);
    EXPECT_GT(before.trans.y(),0.);
    f.onAxisObservation(Eigen::Vector3d::UnitX(),-.8,.15,.1);
    const auto after=f.predict(.1);
    EXPECT_LT(after.trans.x(),0.);
    EXPECT_GE(after.trans.x(),-.100001);
    f.setAlongAxisHold(false);
    f.setAlongAxisHoldAxis(Eigen::Vector3d::Zero());
    f.onMatch(makePose(.1,.08,0,.2),cov,r);
    EXPECT_GT(f.predict(.2).trans.x(),after.trans.x());
}

TEST(EkfFusionDirectional, ExplicitAxisHoldOverridesCovWeakDir) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCovVar(0.30, &weak, &strong);   // weak=(1,1)/sqrt2
    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.degenerate_trans_ratio = 0.06;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));
    f.setAlongAxisHold(true);
    f.setAlongAxisHoldAxis(Eigen::Vector3d(1.0, 0.0, 0.0));

    MatchResult res;
    res.converged = true;
    res.trans_ratio = 0.30;   // 匹配自报良好态, 但 belief 仍要求沿 x 保持
    res.fitness = 0.9;
    for (int k = 1; k <= 60; ++k) {
        f.onMatch(makePose(1.5, 0.0, 0.0, 0.1 * k), cov, res);
    }
    const PoseStamped out = f.predict(6.0);
    EXPECT_LT(std::fabs(out.trans.x()), 0.05) << "显式 hold 轴 x 不应跟随匹配";
    // 清掉显式轴后恢复按匹配协方差弱方向 hold 的行为
    f.setAlongAxisHoldAxis(Eigen::Vector3d::Zero());
    f.setAlongAxisHold(false);
    EXPECT_TRUE(std::isfinite(out.trans.x()));
}

// 逐帧退化 (trans_ratio < 阈值) 也要 hold, 不依赖走廊状态。
TEST(EkfFusionDirectional, DegenerateFrameHoldsAxis) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCovVar(0.30, &weak, &strong);
    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.degenerate_trans_ratio = 0.06;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));

    MatchResult res;
    res.converged = true;
    res.trans_ratio = 0.01;
    res.fitness = 0.9;
    const Eigen::Vector3d target = 1.5 * weak;
    for (int k = 1; k <= 80; ++k) {
        f.onMatch(makePose(target.x(), target.y(), 0.0, 0.1 * k), cov, res);
    }
    EXPECT_LT(std::fabs(f.predict(8.0).trans.dot(weak)), 0.05);
}

// 走廊里不收缩弱方向协方差; 出走廊后正常增益把累计漂移锚回来。
TEST(EkfFusionDirectional, AxisHoldGrowsCovThenAnchors) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCovVar(0.30, &weak, &strong);
    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.degenerate_trans_ratio = 0.06;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));
    f.setAlongAxisHold(true);

    MatchResult res;
    res.converged = true;
    res.trans_ratio = 0.10;
    res.fitness = 0.9;
    Eigen::Matrix<double, 6, 6> P0, P1;
    ASSERT_TRUE(f.getCov(P0));
    const double var0 = (weak.transpose() * P0.block<3, 3>(3, 3) * weak)(0, 0);
    for (int k = 1; k <= 40; ++k) {
        f.onMatch(makePose(0.0, 0.0, 0.0, 0.1 * k), cov, res);
    }
    ASSERT_TRUE(f.getCov(P1));
    const double var1 = (weak.transpose() * P1.block<3, 3>(3, 3) * weak)(0, 0);
    EXPECT_GE(var1, var0 * 0.9) << "hold 期间弱方向协方差不能被收缩";

    // 出走廊: 匹配在沿轴 1 m 处 (累计漂移), 一帧就应开始往回修
    f.setAlongAxisHold(false);
    res.trans_ratio = 0.5;   // 特征恢复, 沿轴可观
    f.onMatch(makePose(weak.x(), weak.y(), 0.0, 5.0), cov, res);
    EXPECT_GT(std::fabs(f.predict(5.0).trans.dot(weak)), 0.05)
        << "锚回: 释放 hold 后沿轴修正要生效";
}

// ================= 绝对观测 (反光板 / 2D 激光): 估计器里的一次观测更新 =================
// 绝对位姿是"带协方差的平面位置 + 航向观测", 增益 K = P/(P+R) 由**它自己的协方差**决定,
// 不借扫描匹配的可观测性.
// 抓的错 (2026-12-05 长走廊反光贴): 旧实现把绝对修正先混进输出位姿, 再把它当作扫描匹配
// 结果喂给融合层 (带的是匹配的协方差). 走廊里匹配沿廊增益为 0, 混进去的那份沿廊修正
// 就被当成"不可观"一起丢掉 —— 1 m 以内的沿廊偏差永远修不掉.

namespace {
// 绝对观测的协方差: 旋转 [roll, pitch, yaw], 平移 [x, y, z]. 平面 / 航向 sigma 由参数给;
// 没观测的自由度 (z / roll / pitch) 填 1.0 (不可信).
Eigen::Matrix<double, 6, 6> makeAbsCov(double xy_sigma, double yaw_sigma) {
    Eigen::Matrix<double, 6, 6> C = Eigen::Matrix<double, 6, 6>::Identity();
    C(2, 2) = yaw_sigma * yaw_sigma;
    C(3, 3) = C(4, 4) = xy_sigma * xy_sigma;
    return C;
}

Eigen::Vector3d rpyDeg(const Eigen::Matrix3d& R) {
    return Eigen::Vector3d(std::atan2(R(2, 1), R(2, 2)),
                           std::asin(std::max(-1.0, std::min(1.0, -R(2, 0)))),
                           std::atan2(R(1, 0), R(0, 0))) * 180.0 / M_PI;
}
}  // namespace

// 走廊态 (沿弱轴 hold): 扫描匹配的沿廊新息被丢弃, 而反光贴观测说车沿廊偏了 0.8 m.
// 沿弱轴的绝对修正要落到位姿上 (增益来自它自己的 σ=5 cm); 横向 (新息为 0) 不动.
TEST(EkfFusionAbsolute, CorrectsHeldAxisWithItsOwnCovariance) {
    Eigen::Vector3d weak, strong;
    const auto scan_cov = makeRotatedCovVar(0.30, &weak, &strong);
    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.degenerate_trans_ratio = 0.06;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));
    f.setAlongAxisHold(true);

    MatchResult res;
    res.converged = true;
    res.trans_ratio = 0.01;      // 沿廊退化
    res.fitness = 0.9;
    const Eigen::Vector3d truth = 0.8 * weak;
    const auto abs_cov = makeAbsCov(0.05, 0.02);
    for (int k = 1; k <= 20; ++k) {
        const PoseStamped s = f.predict(0.1 * k);   // 匹配沿廊看不见: 返回的就是猜测位姿
        f.onMatch(s, scan_cov, res);
        f.onAbsolute(makePose(truth.x(), truth.y(), 0.0, 0.1 * k), abs_cov);
    }
    EXPECT_EQ(f.diag().absolute_updates, 20);
    const PoseStamped out = f.predict(2.0);
    EXPECT_NEAR(out.trans.dot(weak), 0.8, 0.02) << "沿弱轴的绝对修正要落到位姿上";
    EXPECT_NEAR(out.trans.dot(strong), 0.0, 1e-6) << "横向新息为 0, 不能动";
}

// 2D 观测 (反光板 / AMCL) 只观测平面位置和航向. z / roll / pitch 有的节点填大方差, 有的填 0
// (反光板节点就是 0) —— 无论怎么填, 这三个自由度都不能被它改动.
TEST(EkfFusionAbsolute, LeavesUnobservedDofAlone) {
    EkfPoseFusion f;
    f.configure(makeCfg(1));
    PoseStamped p0 = makePose(1.0, 2.0, 0.0, 0.0);
    p0.trans.z() = 0.9;                       // 雷达离地高度
    p0.rot = Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitX()).toRotationMatrix();
    f.reset(p0);
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();   // z / roll / pitch 填 0
    cov(2, 2) = 0.02 * 0.02;
    cov(3, 3) = cov(4, 4) = 0.05 * 0.05;

    // 观测: 位置 +0.3 m, 航向 +5deg; z 填 0、姿态水平 (2D 节点的典型填法)
    f.onAbsolute(makePose(1.3, 2.0, 5.0 * M_PI / 180.0, 0.1), cov);
    const PoseStamped out = f.predict(0.1);
    EXPECT_GT(out.trans.x(), 1.1) << "平面位置按协方差增益采纳";
    EXPECT_NEAR(out.trans.z(), 0.9, 1e-9) << "2D 观测不观测 z, 即使它把 z 方差填成 0";
    const Eigen::Vector3d rpy = rpyDeg(out.rot);
    EXPECT_NEAR(rpy.x(), 3.0, 1e-6) << "roll 不动";
    EXPECT_NEAR(rpy.y(), 0.0, 1e-6) << "pitch 不动";
    EXPECT_GT(rpy.z(), 2.0) << "航向按协方差增益采纳 (K = P/(P+R) = 0.8 -> 4deg)";
    EXPECT_LT(rpy.z(), 5.0);
}

// 观测更新后协方差只在被观测的方向上收缩 (平面 x/y、航向), z / roll / pitch 原样 ——
// 下一次观测的增益才算得对.
TEST(EkfFusionAbsolute, ShrinksCovarianceOnlyInObservedDirections) {
    EkfPoseFusion f;
    f.configure(makeCfg(1));
    f.reset(makePose(1.0, 2.0, 0.0, 0.0));
    Eigen::Matrix<double, 6, 6> P0, P1;
    ASSERT_TRUE(f.getCov(P0));
    f.onAbsolute(makePose(1.0, 2.0, 0.0, 0.1), makeAbsCov(0.05, 0.02));
    ASSERT_TRUE(f.getCov(P1));
    EXPECT_LT(P1(3, 3), 0.6 * P0(3, 3)) << "x 被观测, 收缩";
    EXPECT_LT(P1(4, 4), 0.6 * P0(4, 4)) << "y 被观测, 收缩";
    EXPECT_LT(P1(2, 2), 0.5 * P0(2, 2)) << "航向被观测, 收缩";
    EXPECT_NEAR(P1(5, 5), P0(5, 5), 1e-12) << "z 没被观测";
    EXPECT_NEAR(P1(0, 0), P0(0, 0), 1e-12) << "roll 没被观测";
    EXPECT_NEAR(P1(1, 1), P0(1, 1), 1e-12) << "pitch 没被观测";
}

// ================= 平移协方差: 完整的平面 2x2 (2026-12-05) =================
// 对角 P 表达不了"沿廊不准、横向准": 走廊里沿弱轴不可观, 横向每帧都被观测. 旧实现只能整个
// 平移协方差都不收缩 ("对角 P 无法只保住弱方向"), 于是 P 不随走廊变长, 也给不出方向性 ——
// 出走廊后估计器不知道"沿廊不确定", 下游 (accept 的 Mahalanobis 门) 也看不到各向异性.

namespace {
// 斜走廊匹配协方差, 弱/强方向的方差都可调 (makeRotatedCovVar 的强方向固定 0.01).
Eigen::Matrix<double, 6, 6> makeRotatedCovBoth(double weak_var, double strong_var,
                                               Eigen::Vector3d* weak_out = nullptr,
                                               Eigen::Vector3d* strong_out = nullptr) {
    const double a = M_PI / 4.0;
    Eigen::Matrix3d V;
    V << std::cos(a), -std::sin(a), 0.0,
         std::sin(a),  std::cos(a), 0.0,
         0.0,          0.0,         1.0;
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity();
    for (int i = 0; i < 3; ++i) cov(i, i) = 1e-4;
    cov.block<3, 3>(3, 3) = V * Eigen::Vector3d(weak_var, strong_var, strong_var).asDiagonal() * V.transpose();
    if (weak_out) *weak_out = V.col(0);
    if (strong_out) *strong_out = V.col(1);
    return cov;
}
}  // namespace

// hold 帧: 横向 (强方向) 每帧都被观测, 协方差收缩; 沿廊 (弱方向) 没被观测, 保持不变.
TEST(EkfFusionPlanarCov, HoldShrinksOnlyTheObservedDirection) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCovVar(0.30, &weak, &strong);   // 弱方向 sigma≈0.55 m, 在 45° 上
    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.degenerate_trans_ratio = 0.06;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));
    f.setAlongAxisHold(true);
    MatchResult res;
    res.converged = true;
    res.trans_ratio = 0.10;
    res.fitness = 0.9;
    Eigen::Matrix<double, 6, 6> P0, P1;
    ASSERT_TRUE(f.getCov(P0));
    for (int k = 1; k <= 10; ++k) f.onMatch(makePose(0.0, 0.0, 0.0, 0.1 * k), cov, res);
    ASSERT_TRUE(f.getCov(P1));
    const double s0 = strong.dot(P0.block<3, 3>(3, 3) * strong);
    const double s1 = strong.dot(P1.block<3, 3>(3, 3) * strong);
    const double w0 = weak.dot(P0.block<3, 3>(3, 3) * weak);
    const double w1 = weak.dot(P1.block<3, 3>(3, 3) * weak);
    EXPECT_LT(s1, 0.8 * s0) << "横向每帧都被观测: 要收缩";
    EXPECT_GE(w1, 0.9 * w0) << "沿廊没被观测: 不收缩";
}

// 平面块是完整的: 斜走廊 (弱方向 45°) 下沿廊与横向的方差不同, 世界 x/y 之间必须有交叉项.
TEST(EkfFusionPlanarCov, PlanarBlockCarriesCrossTermsInDiagonalCorridor) {
    Eigen::Vector3d weak, strong;
    const auto cov = makeRotatedCovVar(0.30, &weak, &strong);
    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.degenerate_trans_ratio = 0.06;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));
    f.setAlongAxisHold(true);
    MatchResult res;
    res.converged = true;
    res.trans_ratio = 0.10;
    res.fitness = 0.9;
    for (int k = 1; k <= 10; ++k) f.onMatch(makePose(0.0, 0.0, 0.0, 0.1 * k), cov, res);
    Eigen::Matrix<double, 6, 6> P;
    ASSERT_TRUE(f.getCov(P));
    EXPECT_GT(std::fabs(P(3, 4)), 0.2 * P(3, 3)) << "弱方向在 45° 上: x/y 交叉项不能丢";
    const double s = strong.dot(P.block<3, 3>(3, 3) * strong);
    const double w = weak.dot(P.block<3, 3>(3, 3) * weak);
    EXPECT_GT(w, 10.0 * s) << "沿廊方差远大于横向";
    // 合法性: 平面块对称、正定
    EXPECT_NEAR(P(3, 4), P(4, 3), 1e-15);
    EXPECT_GT(P(3, 3) * P(4, 4) - P(3, 4) * P(4, 3), 0.0);
    EXPECT_GT(P(3, 3), 0.0);
}

// 出走廊后, 各向同性的绝对观测沿 (刚才不可观的) 弱轴的增益大于横向 —— P 如实记录了
// "沿廊不确定". 对角近似在这里失效: 观测的基与 P 的轴不对齐时它给两个世界轴同样的增益.
// Escape 后的强匹配渐进锚回: 跳过 chi2 门控, 但仍受 ESKF 单帧修正上限约束,
// 不能一帧跳到匹配位姿 (实机 1.9m Escape 瞬移导致导航离路径点过远).
TEST(EkfFusionDirectional, Chi2BypassConvergesGraduallyInsteadOfJumping) {
    EkfPoseFusion f;
    auto cfg = makeCfg(1);
    cfg.gain_trans = 0.6;
    cfg.chi2_gate = 1.0;
    cfg.max_correction_trans = 0.15;
    cfg.reject_in_place_trans = false;
    f.configure(cfg);
    f.reset(makePose(0, 0, 0, 0));
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity();
    cov.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * 1e-4;
    cov.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * 0.01;
    MatchResult res;
    res.converged = true;
    res.trans_ratio = 1.0;
    res.fitness = 0.95;
    // 先验证正常情况下大新息被 chi2 拒收.
    f.onMatch(makePose(1.0, 0.0, 0.0, 0.1), cov, res);
    EXPECT_EQ(1, f.diag().rejected_chi2);
    EXPECT_NEAR(f.predict(0.1).trans.x(), 0.0, 1e-9);
    // Escape 放行后: 第一帧只走单帧限幅 0.15m, 不能瞬移 1m.
    f.setChi2Bypass(3);
    f.onMatch(makePose(1.0, 0.0, 0.0, 0.2), cov, res);
    const PoseStamped p1 = f.predict(0.2);
    EXPECT_GT(p1.trans.x(), 0.10);
    EXPECT_LE(p1.trans.x(), 0.15 + 1e-6);
    // 后续继续渐进接近 1m.
    f.onMatch(makePose(1.0, 0.0, 0.0, 0.3), cov, res);
    const PoseStamped p2 = f.predict(0.3);
    EXPECT_GT(p2.trans.x(), p1.trans.x() + 0.05);
    EXPECT_LT(p2.trans.x(), 0.5);
}

TEST(EkfFusionPlanarCov, AbsoluteGainIsLargerAlongTheUnobservedAxis) {
    Eigen::Vector3d weak, strong;
    // hold 期间横向匹配很准 (sigma 1cm): 10 帧后横向先验收敛到协方差下限; 沿廊一直没被观测.
    // (横向匹配 sigma 取 10cm 时对比是 2 倍: 0.6 对 0.29 —— 对比度取决于横向被观测得多准.)
    const auto cov = makeRotatedCovBoth(0.30, 1e-4, &weak, &strong);
    const auto abs_cov = makeAbsCov(0.05, 0.02);
    // 同样的走廊历史, 两个滤波器实例: 一个给沿廊 0.8 m 的绝对观测, 一个给横向 0.8 m.
    Eigen::Vector3d along = Eigen::Vector3d::Zero(), across = Eigen::Vector3d::Zero();
    for (int which = 0; which < 2; ++which) {
        EkfPoseFusion f;
        auto cfg = makeCfg(1);
        cfg.degenerate_trans_ratio = 0.06;
        f.configure(cfg);
        f.reset(makePose(0, 0, 0, 0));
        f.setAlongAxisHold(true);
        MatchResult res;
        res.converged = true;
        res.trans_ratio = 0.10;
        res.fitness = 0.9;
        for (int k = 1; k <= 10; ++k) f.onMatch(makePose(0.0, 0.0, 0.0, 0.1 * k), cov, res);
        f.setAlongAxisHold(false);                      // 出走廊
        const Eigen::Vector3d target = 0.8 * (which == 0 ? weak : strong);
        f.onAbsolute(makePose(target.x(), target.y(), 0.0, 2.0), abs_cov);
        const PoseStamped out = f.predict(2.0);
        if (which == 0) along = out.trans;
        else across = out.trans;
    }
    const double ga = along.dot(weak) / 0.8;
    const double gs = across.dot(strong) / 0.8;
    EXPECT_GT(ga, 0.3) << "沿廊刚才不可观 (P 大): 绝对观测基本采纳";
    EXPECT_LT(gs, 0.5 * ga) << "横向刚被匹配观测过 (P 小): 增益明显更低";
}

TEST(MotionQuality, SignedDisplacementAndGaps) {
    for (const double v : {-.6, .0, .3, .54, .57, .6, .72}) {
        MotionQuality q;
        q.setMount(V3D::Zero(),M3D::Identity(),V3D::UnitZ());
        using Cov = Eigen::Matrix<double,6,6>;
        for (int i=0;i<=30;++i) {
            const double t = .02*i;
            IMUSample s;
            s.time=t;
            q.onImu(s);
            q.onWheel(makePose(.6*t,0,0,t));
            q.onGround(makePose(100+v*t,0,0,t),Cov::Identity()*.001);
        }
        auto e=q.at(.6,true);
        ASSERT_TRUE(e.vo_ok);
        EXPECT_NEAR(e.ground,.4*v,1e-6);
        EXPECT_EQ(e.longitudinal_slip,std::abs(v-.6)>.1);
        EXPECT_EQ(e.aid(true).weight,e.longitudinal_slip ? .05 : 1.);
        EXPECT_FALSE(q.at(.6,false).vo_ok);
        EXPECT_FALSE(q.at(.25,true).vo_ok);
        EXPECT_FALSE(q.at(.9,true).wheel_ok);
        q.onGround(makePose(0,0,0,.62),Cov::Zero());
        EXPECT_FALSE(q.at(.62,true).vo_ok);
        EXPECT_TRUE(q.at(.6,true).vo_ok);  // no future sample in past query
        q.reset();
        EXPECT_FALSE(q.at(.6,true).wheel_ok);
    }
}

TEST(MotionQuality, AxlePivotGyroAndLockedWheel) {
    MotionQuality q;
    const V3D r(.45,.12,0);
    q.setMount(r,M3D::Identity(),V3D::UnitZ());
    for (int i=0;i<=40;++i) {
        const double t=.02*i;
        IMUSample s;
        s.time=t;
        s.gyro.z()=1.;
        q.onImu(s);
        auto p=makePose(0,0,t,t);
        p.trans=p.rot*r;
        q.onWheel(p);
        q.onGround(makePose(0,0,t,t),Eigen::Matrix<double,6,6>::Identity()*.001);
    }
    auto e=q.at(.8,true);
    ASSERT_TRUE(e.vo_ok);
    EXPECT_NEAR(e.wheel,0,1e-9);
    EXPECT_FALSE(e.yaw_slip);
    EXPECT_FALSE(e.longitudinal_slip);
    q.reset();
    for (int i=0;i<=40;++i) {
        const double t=.02*i;
        IMUSample s;
        s.time=t;
        q.onImu(s);
        q.onWheel(makePose(0,0,0,t));
        q.onGround(makePose(t*.5,0,0,t),Eigen::Matrix<double,6,6>::Identity()*.001);
    }
    e=q.at(.8,true);
    ASSERT_TRUE(e.vo_ok);
    EXPECT_TRUE(e.longitudinal_slip);
    EXPECT_NEAR(e.aid(true).vo_speed,.5,1e-6);
}

TEST(MotionQuality, UnknownEvenAtRestAndHysteresis) {
    SlipBudget b;
    MotionEvidence e;
    e.wheel_ok=e.gyro_ok=true;
    SlipStatus s;
    for (int i=1;i<=35;++i) {
        e.end=i; e.start=i-.4;
        s=b.update(i,e,false,.5);
    }
    EXPECT_TRUE(s.blocked);
    EXPECT_GT(s.uncertainty,.5);
    EXPECT_EQ(b.update(35,e,true,.5).recovery,0);
    for (int i=36;i<=45;++i) {
        e.end=i; e.start=i-.4;
        s=b.update(i,e,true,.5,V3D(i==45 ? .2 : 0,0,0));
        if (i<45) EXPECT_TRUE(s.blocked);
    }
    EXPECT_FALSE(s.blocked);
    e.yaw_slip=true;
    e.end=46;
    EXPECT_TRUE(b.update(46,e,true,.5).blocked);
    e.gyro_ok=false;
    EXPECT_TRUE(b.update(47,e,true,.5).blocked);
}

TEST(EkfFusionDirectional, FreezeDoesNotTrainSlipAndSpikeAdvancesYaw) {
    for (bool spike : {false,true}) {
        EkfPoseFusion f;
        f.configure(makeCfg(1));
        f.reset(makePose(0,0,0,1));
        for (int i=0;i<3;++i) {
            const double t=1+.1*i;
            IMUSample imu;
            imu.time=t; imu.gyro.z()=.5;
            f.onImu(imu);
            f.onOdom(makePose(spike && i==1 ? .32 : i*.05,0,.05*i,t));
            if (i==1 && spike) EXPECT_DOUBLE_EQ(f.diag().odom_weight,0);
            if (i<2 && !spike) {
                MatchResult m;
                m.trans_observability_valid=true;
                m.trans_ratio=.02;
                m.trans_weak_dir=V3D::UnitX();
                m.converged=true;
                f.onMatch(makePose(0,0,.05*i,t),Eigen::Matrix<double,6,6>::Identity(),m);
            }
        }
        EXPECT_DOUBLE_EQ(f.diag().odom_weight,1);
    }
}

TEST(MotionQuality, PureMapDisagreementIsCausalAndExpires) {
    MotionQuality q;
    q.setMount(V3D::Zero(), M3D::Identity(), V3D::UnitZ());
    for (int i=0;i<=60;++i) {
        const double t=.02*i;
        IMUSample s;
        s.time=t;
        q.onImu(s);
        q.onWheel(makePose(.6*t,0,0,t));
        if (i%5==0 && i<=40) q.onStructure(makePose(-.6*t,0,0,t),true);
    }
    EXPECT_FALSE(q.at(.4,false).structure_ok);
    EXPECT_FALSE(q.at(.42,false).structure_slip);
    auto e=q.at(.82,false);
    EXPECT_TRUE(e.structure_ok);
    EXPECT_TRUE(e.structure_slip);
    EXPECT_LT(e.aid(false).weight,.5);
    EXPECT_FALSE(q.at(1.2,false).structure_ok);
    q.onStructure(makePose(-.54,0,0,.9),false);
    EXPECT_FALSE(q.at(.92,false).structure_ok);
}

TEST(MotionQuality, CleanColdStartDoesNotRequireNavigationToMove) {
    SlipBudget budget;
    MotionEvidence e;
    EXPECT_TRUE(budget.update(1,e,false,.5).blocked);
    e.wheel_ok=e.gyro_ok=true;
    for (int i=1;i<=3;++i) {
        e.end=1+.1*i; e.start=e.end-.4;
        const auto s=budget.update(e.end,e,true,.5);
        EXPECT_EQ(s.blocked,i<3);
    }
}

TEST(MotionQuality, YawSlipAndImuGapAffectBothConsumers) {
    MotionQuality q;
    q.setMount(V3D::Zero(),M3D::Identity(),V3D::UnitZ());
    for (int i=0; i<=35; ++i) {
        const double t = i*.02;
        IMUSample s;
        s.time=t;
        if (i<=20) q.onImu(s);
        q.onWheel(makePose(0,0,t,t));
    }
    const auto e = q.at(.4,false);
    EXPECT_TRUE(e.yaw_slip);
    EXPECT_FALSE(q.at(.7,false).gyro_ok);
    const auto aid=e.aid(false);
    EXPECT_DOUBLE_EQ(aid.weight,.2);
    EkfPoseFusion fusion;
    fusion.configure(makeCfg(1));
    fusion.reset(makePose(0,0,0,1));
    EkfMotionPrior prior;
    MotionPriorConfig cfg;
    cfg.use_odom=true;
    prior.configure(cfg);
    prior.reset(makePose(0,0,0,1));
    for (int i=0; i<=20; ++i) {
        const auto p=makePose(i*.004,0,0,1+.02*i);
        fusion.onWheel(p,aid);
        prior.onWheel(p,aid);
    }
    EXPECT_DOUBLE_EQ(fusion.diag().odom_weight,aid.weight);
    EXPECT_GT(prior.velocityCov()(0,0),prior.velocityCov()(1,1));
    const auto v=prior.velocity();
    prior.onWeakMatch(makePose(0,0,0,1.4));
    prior.onOdom(makePose(10,0,0,1.1));
    EXPECT_TRUE(prior.velocity().isApprox(v));
    prior.onOdom(makePose(.084,0,0,1.42));
    EXPECT_EQ(prior.odomRejected(),0);
}

TEST(EkfFusionDirectional, RelativeDisplacementDoesNotCollapseAbsolutePosition) {
    EkfPoseFusion f;
    f.configure(makeCfg(0));
    f.reset(makePose(0, 0, 0, 1));
    for (int i = 0; i <= 25; ++i) {
        IMUSample imu;
        imu.time = 1. + .02 * i;
        imu.gyro.setZero();
        f.onImu(imu);
        f.onOdom(makePose(i * .01, 0., 0., imu.time));
    }
    const auto start = f.predict(1.);
    const auto view = f.predict(1.4);
    const auto tail = f.predict(1.5);
    Eigen::Matrix<double, 6, 6> before, after;
    ASSERT_TRUE(f.getCov(before));
    ASSERT_TRUE(f.onAxisDisplacement(1., 1.4, V3D::UnitX(), -.22, .5, .08, true));
    EXPECT_TRUE(f.getCov(after));
    EXPECT_TRUE(before.isApprox(after, 1e-12));
    EXPECT_NEAR(f.predict(1.).trans.x(), start.trans.x(), 1e-8);
    EXPECT_NEAR(f.predict(1.4).trans.x() - view.trans.x(), -.08, 1e-8);
    EXPECT_NEAR(f.predict(1.5).trans.x() - tail.trans.x(), -.08, 1e-8);
    EXPECT_LT(f.predict(1.5).vel.x(), tail.vel.x());
    EXPECT_GE(f.predict(1.5).vel.x(), 0.);
    EXPECT_FALSE(f.onAxisDisplacement(1., 1.4, V3D::UnitX(), -.22, .5, .08, true));
    EXPECT_FALSE(f.onAxisDisplacement(1.4, 2.5, V3D::UnitX(), -.22, .5, .08, true));
}

TEST(MotionQuality, AsynchronousStripWindowUsesInterpolatedWheelEndpoints) {
    MotionQuality q;
    q.setMount(V3D::Zero(), M3D::Identity(), V3D::UnitZ());
    for (int i = 0; i <= 10; ++i) q.onWheel(makePose(.05 * i, 0, 0, .1 * i));
    double d = 0.;
    EXPECT_TRUE(q.wheelProjection(makePose(0, 0, 0, .08), .51, V3D::UnitX(), d));
    EXPECT_NEAR(d, .215, 1e-8);
    EXPECT_FALSE(q.wheelProjection(makePose(0, 0, 0, .7), 1.11, V3D::UnitX(), d));
}

TEST(EkfFusionDirectional, ConfirmedReanchorPreservesMotionOnBothSidesOfScan) {
    for (const double stamp : {1.15, 1.34}) {
        EkfPoseFusion f;
        f.configure(makeCfg(1));
        f.reset(makePose(2., -5., 0., 1.));
        for (int i = 0; i <= 30; ++i) {
            IMUSample imu;
            imu.time = 1. + .01*i;
            imu.gyro.z() = .4;
            f.onImu(imu);
            if (i % 5 == 0) f.onOdom(makePose(.005*i, 0., .004*i, imu.time));
        }
        const auto old = f.predict(stamp);
        const auto tail = f.predict(1.30);
        const auto early = f.predict(1.10);
        const auto anchor = makePose(4., 7., -.5, stamp);
        const M3D D = anchor.rot * old.rot.transpose();
        f.reanchorPose(anchor);
        EXPECT_TRUE(f.predict(stamp).trans.isApprox(anchor.trans, 1e-8));
        EXPECT_TRUE(f.predict(stamp).rot.isApprox(anchor.rot, 1e-8));
        for (const auto& p : {early, tail}) {
            const auto shifted = f.predict(p.time);
            EXPECT_TRUE(shifted.trans.isApprox(anchor.trans + D * (p.trans - old.trans), 1e-8));
            EXPECT_TRUE(shifted.rot.isApprox(D * p.rot, 1e-8));
        }
        f.reanchorPose(old);
        EXPECT_TRUE(f.predict(1.30).trans.isApprox(tail.trans, 1e-8));
        EXPECT_TRUE(f.predict(1.30).rot.isApprox(tail.rot, 1e-8));
    }
}
