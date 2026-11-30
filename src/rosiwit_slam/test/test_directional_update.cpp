#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/fusion/directional_update.h"

using namespace rosiwit_slam;

namespace {
Eigen::Matrix<double, 6, 1> makeP(double rot, double tx, double ty, double tz) {
    Eigen::Matrix<double, 6, 1> P;
    P << rot, rot, rot, tx, ty, tz;
    return P;
}
}  // namespace

// 各向同性（对角、互不相同）: 逐方向增益必须等于标量公式 min(gmax, P/(P+R))。
TEST(DirectionalTransUpdate, IsotropicMatchesScalarGain) {
    const auto P = makeP(0.5, 0.5, 1.0, 2.0);
    const Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * 0.5;
    const Eigen::Vector3d e(0.2, -0.1, 0.05);

    const auto r = directionalTransUpdate(e, P, R, 0.6, 0.02, false);
    ASSERT_TRUE(r.ok);
    EXPECT_NEAR(r.delta.x(), 0.5 / (0.5 + 0.5) * 0.2, 1e-9);
    EXPECT_NEAR(r.delta.y(), 0.6 * -0.1, 1e-9);   // 增益被 gmax 截断
    EXPECT_NEAR(r.delta.z(), 0.6 * 0.05, 1e-9);
}

// 世界轴退化: 沿 x 的观测方差极大 -> 修正几乎为 0, 其余两轴照常。
TEST(DirectionalTransUpdate, DegenerateAxisIsNotFollowed) {
    const auto P = makeP(0.5, 1.0, 1.0, 1.0);
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * 0.01;
    R(0, 0) = 100.0;
    const Eigen::Vector3d e(1.0, 1.0, 1.0);

    const auto r = directionalTransUpdate(e, P, R, 0.6, 1e-6, false);
    ASSERT_TRUE(r.ok);
    EXPECT_LT(std::fabs(r.delta.x()), 0.02);
    EXPECT_NEAR(r.delta.y(), 0.6, 1e-6);
    EXPECT_NEAR(r.delta.z(), 0.6, 1e-6);
    int iw = 0;
    r.eigvals.maxCoeff(&iw);   // 弱方向 = 方差最大的特征方向
    EXPECT_LT(r.gain(iw), 0.01);
}

// 斜走廊（45°）: 弱方向是 x/y 的混合。沿弱方向的修正必须≈0,
// 垂直方向的修正必须接近满增益 —— 这是"按世界轴取对角线"做不到的。
TEST(DirectionalTransUpdate, RotatedWeakDirectionIsRespected) {
    const auto P = makeP(0.5, 1.0, 1.0, 1.0);
    const double a = M_PI / 4.0;
    Eigen::Matrix3d V;
    V << std::cos(a), -std::sin(a), 0.0,
         std::sin(a),  std::cos(a), 0.0,
         0.0,          0.0,         1.0;
    Eigen::Vector3d r(100.0, 0.01, 0.01);   // 第一主方向弱
    const Eigen::Matrix3d R = V * r.asDiagonal() * V.transpose();

    const Eigen::Vector3d weak = V.col(0);
    const Eigen::Vector3d strong = V.col(1);

    const auto along = directionalTransUpdate(weak, P, R, 0.6, 1e-6, false);
    ASSERT_TRUE(along.ok);
    EXPECT_LT(along.delta.norm(), 0.02);
    EXPECT_LT(along.delta.dot(weak), 0.02);

    const auto across = directionalTransUpdate(strong, P, R, 0.6, 1e-6, false);
    ASSERT_TRUE(across.ok);
    EXPECT_NEAR(across.delta.dot(strong), 0.6, 1e-6);
    EXPECT_LT(across.delta.dot(weak), 1e-6);   // 不能把修正漏到弱方向
}

// 卡方: 与逐方向方差一致；弱方向的大方差要吃掉新息。
TEST(DirectionalTransUpdate, Chi2UsesDirectionalVariance) {
    const auto P = makeP(0.5, 1.0, 1.0, 1.0);
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * 0.01;
    R(0, 0) = 100.0;
    const Eigen::Vector3d e(1.0, 1.0, 1.0);
    const auto r = directionalTransUpdate(e, P, R, 0.6, 1e-6, false);
    ASSERT_TRUE(r.ok);
    const double expect = 1.0 / (1.0 + 100.0) + 1.0 / (1.0 + 0.01) + 1.0 / (1.0 + 0.01);
    EXPECT_NEAR(r.chi2, expect, 1e-6);
}

// 非有限协方差: 明确报告失败, 让调用方回退 legacy。
TEST(DirectionalTransUpdate, NonFiniteCovarianceRejected) {
    const auto P = makeP(0.5, 1.0, 1.0, 1.0);
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    R(1, 1) = std::numeric_limits<double>::quiet_NaN();
    const auto r = directionalTransUpdate(Eigen::Vector3d(1, 0, 0), P, R, 0.6, 0.02, false);
    EXPECT_FALSE(r.ok);
    EXPECT_TRUE(r.delta.allFinite());
    EXPECT_EQ(r.delta, Eigen::Vector3d::Zero());
}

// 原地旋转: 平移分量必须被丢弃, 但增益/卡方仍可用于诊断。
TEST(DirectionalTransUpdate, InPlaceZeroesTranslation) {
    const auto P = makeP(0.5, 1.0, 1.0, 1.0);
    const Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * 0.01;
    const auto r = directionalTransUpdate(Eigen::Vector3d(1, 2, 3), P, R, 0.6, 1e-6, true);
    ASSERT_TRUE(r.ok);
    EXPECT_EQ(r.delta, Eigen::Vector3d::Zero());
}

// 协方差收缩: 增益为 1 的方向降到 floor, 增益为 0 的方向保持不变。
TEST(DirectionalTransCovUpdate, ShrinksOnlyObservedDirections) {
    const auto P = makeP(0.5, 2.0, 2.0, 2.0);
    Eigen::Vector3d gain(1.0, 0.0, 0.0);
    Eigen::Matrix3d V = Eigen::Matrix3d::Identity();
    const auto Pn = directionalTransCovUpdate(P, gain, V, 0.02);
    EXPECT_NEAR(Pn(3), 0.02, 1e-12);
    EXPECT_NEAR(Pn(4), 2.0, 1e-12);
    EXPECT_NEAR(Pn(5), 2.0, 1e-12);
    // 旋转块不动
    EXPECT_NEAR(Pn(0), 0.5, 1e-12);
}

// 斜特征基 + 各向异性 P: 后验方差必须用"投影到该特征方向的先验方差"。
// 旧实现误用 P(3+i), 45° 时会把结果算成 4.75 (正确 3.85)。
TEST(DirectionalTransCovUpdate, RotatedBasisUsesProjectedPriorVariance) {
    const double a = M_PI / 4.0;
    Eigen::Matrix3d V;
    V << std::cos(a), -std::sin(a), 0.0,
         std::sin(a),  std::cos(a), 0.0,
         0.0,          0.0,         1.0;
    const auto P = makeP(0.5, 10.0, 1.0, 1.0);
    const Eigen::Vector3d gain(0.1, 0.5, 0.5);
    const auto Pn = directionalTransCovUpdate(P, gain, V, 0.02);
    // q0=q1=(10+1)/2=5.5 -> 后验 4.95 / 2.75 -> 世界轴 3.85。
    EXPECT_NEAR(Pn(3), 3.85, 1e-9);
    EXPECT_NEAR(Pn(4), 3.85, 1e-9);
    EXPECT_NEAR(Pn(5), 0.5, 1e-9);
}

// 方差下限要保留各向异性比例, 不能把强弱方向一起抬到 floor。
TEST(DirectionalTransUpdate, FloorPreservesAnisotropy) {
    const auto P = makeP(0.5, 1.0, 1.0, 1.0);
    Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
    R(0, 0) = 1e-6;
    R(1, 1) = 1e-6;
    R(2, 2) = 0.01;   // 强各向异性
    const auto r = directionalTransUpdate(Eigen::Vector3d(1, 1, 1), P, R, 0.6, 0.02, false);
    ASSERT_TRUE(r.ok);
    // 只抬最小方差: 弱方向仍应比地板大一个数量级以上。
    EXPECT_GT(r.eigvals.maxCoeff(), 10.0 * r.eigvals.minCoeff());
    EXPECT_NEAR(r.eigvals.minCoeff(), 0.02, 1e-9);
}
