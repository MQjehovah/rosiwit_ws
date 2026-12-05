// test/test_trans_cov_update.cpp
//
// 平移观测的 Kalman 更新 (完整协方差, trans_cov_update.h).
//
// 覆盖三件事:
//   1. P 为对角时与旧的逐方向标量增益 (directional_update.h) 数值一致 —— 现场已验证的行为不变;
//   2. "沿轴不修": 弱方向增益为 0, 后验方差在该方向精确不变, 其余方向照常收缩;
//   3. P 已沿走廊变长而观测的基不与它对齐 (对角近似失效的情形): 结果仍正确且正定.
#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/fusion/directional_update.h"
#include "algorithms/localization/fusion/trans_cov_update.h"

using namespace rosiwit_slam;

namespace {

Eigen::Matrix3d rotZ(double deg) {
    const double a = deg * M_PI / 180.0;
    Eigen::Matrix3d R;
    R << std::cos(a), -std::sin(a), 0.0,
         std::sin(a),  std::cos(a), 0.0,
         0.0,          0.0,         1.0;
    return R;
}

Eigen::Matrix3d diag3(double a, double b, double c) {
    return Eigen::Vector3d(a, b, c).asDiagonal();
}

}  // namespace

// P、R 同为世界轴对角: d_i = min(cap, p_i/(p_i+r_i))·e_i, P⁺ = (1-k_i)·p_i, χ² = Σ e_i²/(p_i+r_i).
TEST(TransCovUpdate, DiagonalCaseMatchesPerAxisScalarGain) {
    const Eigen::Matrix3d P = diag3(0.05, 0.20, 0.05);
    const Eigen::Matrix3d R = diag3(0.01, 0.30, 0.01);
    const Eigen::Vector3d e(0.10, 1.0, 0.05);
    const TransUpdateResult r = transCovUpdate(P, R, e, 0.6, 1e-4);
    ASSERT_TRUE(r.ok);
    const Eigen::Vector3d d = r.K * e;
    EXPECT_NEAR(d.x(), 0.6 * 0.10, 1e-9);      // 0.05/0.06 = 0.83 -> 限幅 0.6
    EXPECT_NEAR(d.y(), 0.4 * 1.0, 1e-9);       // 0.20/0.50 = 0.40 (不限幅)
    EXPECT_NEAR(d.z(), 0.6 * 0.05, 1e-9);
    EXPECT_NEAR(r.cov_post(0, 0), 0.4 * 0.05, 1e-9);
    EXPECT_NEAR(r.cov_post(1, 1), 0.6 * 0.20, 1e-9);
    EXPECT_NEAR(r.cov_post(0, 1), 0.0, 1e-12);
    EXPECT_NEAR(r.chi2, 0.01 / 0.06 + 1.0 / 0.50 + 0.0025 / 0.06, 1e-9);
}

// 斜走廊 (45°), 对角 P: 与旧的逐方向标量增益 (directional_update.h, 它的单测覆盖的情形) 一致.
TEST(TransCovUpdate, RotatedMeasurementBasisMatchesLegacyDirectionalGains) {
    const Eigen::Matrix3d V = rotZ(45.0);
    const Eigen::Matrix3d R = V * diag3(100.0, 0.01, 0.01) * V.transpose();
    const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() * 0.05;
    const Eigen::Vector3d e = 0.1 * V.col(1) + 0.5 * V.col(0);
    const TransUpdateResult r = transCovUpdate(P, R, e, 0.6, 1e-4);
    ASSERT_TRUE(r.ok);
    Eigen::Matrix<double, 6, 1> P6 = Eigen::Matrix<double, 6, 1>::Constant(0.05);
    const DirectionalTransResult old = directionalTransUpdate(e, P6, R, 0.6, 1e-4, false);
    ASSERT_TRUE(old.ok);
    EXPECT_NEAR((r.K * e - old.delta).norm(), 0.0, 1e-9);
    EXPECT_NEAR(r.chi2, old.chi2, 1e-9);
    EXPECT_NEAR(r.gain.maxCoeff() - old.gain.maxCoeff(), 0.0, 1e-9);
    EXPECT_NEAR(r.gain.minCoeff() - old.gain.minCoeff(), 0.0, 1e-9);
}

// "沿轴不修": 弱方向增益为 0, 后验方差在该方向精确不变; 强方向照常收缩.
TEST(TransCovUpdate, HoldKeepsWeakDirectionExactly) {
    const Eigen::Matrix3d V = rotZ(45.0);
    const Eigen::Vector3d weak = V.col(0), strong = V.col(1);
    const Eigen::Matrix3d R = V * diag3(0.30, 0.01, 0.01) * V.transpose();
    const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() * 0.05;
    const Eigen::Vector3d e = 0.5 * weak + 0.1 * strong;
    const TransUpdateResult r = transCovUpdate(P, R, e, 0.6, 1e-4, true, weak);
    ASSERT_TRUE(r.ok);
    EXPECT_NEAR(weak.dot(r.K * e), 0.0, 1e-12) << "沿廊修正为 0";
    EXPECT_NEAR(strong.dot(r.K * e), 0.6 * 0.1, 1e-9) << "横向照常修正";
    EXPECT_NEAR(weak.dot(r.cov_post * weak), 0.05, 1e-12) << "沿廊没被观测: 方差精确不变";
    EXPECT_LT(strong.dot(r.cov_post * strong), 0.8 * 0.05) << "横向被观测: 方差收缩";
}

// 关键情形: P 已经沿走廊 (45°) 变长, 观测却是各向同性的 (反光板 / 出走廊后的匹配).
// 对角近似按世界轴各给同样的增益, 看不出"沿廊不确定"; 完整形式给出正确的方向性与后验.
TEST(TransCovUpdate, ElongatedPriorWithIsotropicMeasurementKeepsDirectionality) {
    const Eigen::Matrix3d V = rotZ(45.0);
    const Eigen::Vector3d weak = V.col(0), strong = V.col(1);
    const Eigen::Matrix3d P = V * diag3(0.05, 1e-4, 1e-4) * V.transpose();   // 沿廊 sigma 22cm, 横向 1cm
    const Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * 0.0025;         // sigma 5cm 各向同性
    const Eigen::Vector3d e = 0.8 * weak + 0.3 * strong;
    const TransUpdateResult r = transCovUpdate(P, R, e, 0.6, 1e-4);
    ASSERT_TRUE(r.ok);
    // 沿廊: 0.05/0.0525 = 0.95 -> 限幅 0.6; 横向: 1e-4/(1e-4+0.0025) = 0.038
    EXPECT_NEAR(weak.dot(r.K * e), 0.6 * 0.8, 1e-6);
    EXPECT_NEAR(strong.dot(r.K * e), (1e-4 / 2.6e-3) * 0.3, 1e-6);
    EXPECT_NEAR(weak.dot(r.K * strong), 0.0, 1e-6)
        << "增益与走廊轴同轴: 横向的新息不会挪动沿廊位置";
    // 后验: 沿廊 = (1-0.6)·0.05 (限幅规则下与对角情形同一口径), 正定
    EXPECT_NEAR(weak.dot(r.cov_post * weak), 0.4 * 0.05, 1e-9);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(r.cov_post);
    ASSERT_EQ(es.info(), Eigen::Success);
    EXPECT_GT(es.eigenvalues().minCoeff(), 0.0);
    EXPECT_GE(es.eigenvalues().minCoeff(), 0.5 * 1e-4) << "特征值不低于下限";
}

// 多次更新后仍然正定、对称; 后验方差单调不增.
TEST(TransCovUpdate, RepeatedUpdatesStaySymmetricPositiveDefinite) {
    const Eigen::Matrix3d V = rotZ(23.0);
    Eigen::Matrix3d P = Eigen::Matrix3d::Identity() * 0.05;
    const Eigen::Matrix3d R = rotZ(70.0) * diag3(0.4, 0.01, 0.02) * rotZ(70.0).transpose();
    double prev_trace = P.trace();
    for (int k = 0; k < 50; ++k) {
        const Eigen::Vector3d e = V * Eigen::Vector3d(0.2, 0.05, 0.01);
        const TransUpdateResult r = transCovUpdate(P, R, e, 0.6, 1e-4);
        ASSERT_TRUE(r.ok) << "k=" << k;
        EXPECT_NEAR(r.cov_post(0, 1), r.cov_post(1, 0), 1e-15);
        EXPECT_NEAR(r.cov_post(0, 2), r.cov_post(2, 0), 1e-15);
        EXPECT_NEAR(r.cov_post(1, 2), r.cov_post(2, 1), 1e-15);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(r.cov_post);
        ASSERT_EQ(es.info(), Eigen::Success);
        EXPECT_GT(es.eigenvalues().minCoeff(), 0.0) << "k=" << k;
        EXPECT_LE(r.cov_post.trace(), prev_trace + 1e-12) << "k=" << k;
        prev_trace = r.cov_post.trace();
        P = r.cov_post;
    }
}
