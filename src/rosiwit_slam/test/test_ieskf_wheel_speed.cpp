// test/test_ieskf_wheel_speed.cpp
//
// IESKF::updateSpeedAlong: 速度在给定方向 (IMU 系单位向量) 上的投影 = 轮速 的标量量测更新.
// 建图前端的轮速量测 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D1):
//   z = speed,  h(x) = (R_wi * dir_imu)^T * v_w,  H = [ (R_wi^T (a_w x v_w))^T | 0_9 | a_w^T | 0_6 ]
#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/fast_lio2/map_builder/ieskf.h"

// ieskf.h 的类型 (State / IESKF / V3D / M21D) 在全局命名空间
namespace {

M3D Rz(double deg) {
    return Eigen::AngleAxisd(deg * M_PI / 180.0, V3D::UnitZ()).toRotationMatrix();
}

double h(const M3D& r, const V3D& v, const V3D& dir_imu) {
    return (r * dir_imu).dot(v);
}

void setup(IESKF& kf, const M3D& r_wi, const V3D& v, double rot_var, double vel_var) {
    kf.P().setZero();
    for (int i = 0; i < 3; ++i) {
        kf.P()(i, i) = rot_var;
        kf.P()(12 + i, 12 + i) = vel_var;
    }
    kf.x().r_wi = r_wi;
    kf.x().v = v;
}

// 参考解: 旋转块用中心有限差分雅可比 (按本 IESKF 的误差约定 r_wi <- r_wi * Exp(dtheta)),
// 速度块用解析导数, 其余状态块为 0; 标准 Joseph 形式.
void referenceUpdate(IESKF& kf, const V3D& dir_imu, double speed, double sigma) {
    const M3D R = kf.x().r_wi;
    const V3D v = kf.x().v;
    Eigen::Matrix<double, 1, 21> H = Eigen::Matrix<double, 1, 21>::Zero();
    const double eps = 1e-6;
    for (int i = 0; i < 3; ++i) {
        V3D d = V3D::Zero();
        d(i) = eps;
        H(i) = (h(R * Sophus::SO3d::exp(d).matrix(), v, dir_imu) -
                h(R * Sophus::SO3d::exp(-d).matrix(), v, dir_imu)) / (2 * eps);
    }
    H.segment<3>(12) = R * dir_imu;
    const double r = speed - h(R, v, dir_imu);
    const double S = (H * kf.P() * H.transpose())(0, 0) + sigma * sigma;
    const Eigen::Matrix<double, 21, 1> K = kf.P() * H.transpose() / S;
    kf.x() += K * r;
    const M21D IKA = M21D::Identity() - K * H;
    kf.P() = IKA * kf.P() * IKA.transpose() + K * (sigma * sigma) * K.transpose();
}

}  // namespace

// 量测只沿给定方向拉速度: 增益 0.04/(0.04+0.01)=0.8, 正交分量不动, 姿态不动 (姿态方差为 0).
TEST(IeskfSpeedAlong, PullsVelocityAlongDirectionOnly) {
    IESKF kf;
    setup(kf, Rz(90.0), V3D(0.3, 0, 0), 0.0, 0.04);
    const V3D dir_imu(0, 1, 0);                       // a_w = Rz(90)*(0,1,0) = (-1,0,0), 当前投影 -0.3
    kf.updateSpeedAlong(dir_imu, 1.0, 0.1);
    EXPECT_NEAR(h(kf.x().r_wi, kf.x().v, dir_imu), -0.3 + 0.8 * 1.3, 1e-12);   // 0.74
    EXPECT_TRUE(kf.x().v.isApprox(V3D(-0.74, 0, 0), 1e-12));
    EXPECT_TRUE(kf.x().r_wi.isApprox(Rz(90.0), 1e-12));
}

// 姿态块雅可比与有限差分一致: 姿态不确定时, 量测同时轻微修正姿态, 结果与参考解一致.
TEST(IeskfSpeedAlong, RotationJacobianMatchesFiniteDifference) {
    IESKF kf;
    IESKF ref;
    const M3D r_wi = Rz(30.0);
    const V3D v(0.5, 0, 0);
    const V3D dir_imu(0, 1, 0);
    setup(kf, r_wi, v, 0.01, 0.04);
    setup(ref, r_wi, v, 0.01, 0.04);
    kf.updateSpeedAlong(dir_imu, 1.0, 0.1);
    referenceUpdate(ref, dir_imu, 1.0, 0.1);
    EXPECT_TRUE(kf.x().v.isApprox(ref.x().v, 1e-9)) << kf.x().v.transpose() << " vs " << ref.x().v.transpose();
    EXPECT_TRUE(kf.x().r_wi.isApprox(ref.x().r_wi, 1e-9));
    EXPECT_TRUE(kf.P().isApprox(ref.P(), 1e-12));
    // 姿态不确定 + 速度不与量测方向共线时, 姿态确实被修正了 (雅可比不是 0)
    EXPECT_FALSE(kf.x().r_wi.isApprox(r_wi, 1e-6));
}

// 后验方差 = 两个独立估计的合并: 0.04*0.01/(0.04+0.01) = 0.008; P 对称.
TEST(IeskfSpeedAlong, PosteriorVarianceAlongDirectionIsMerged) {
    IESKF kf;
    setup(kf, M3D::Identity(), V3D::Zero(), 0.0, 0.04);
    const V3D dir_imu = V3D(1, 2, -2).normalized();
    kf.updateSpeedAlong(dir_imu, 0.5, 0.1);
    EXPECT_NEAR(dir_imu.dot(kf.P().block<3, 3>(12, 12) * dir_imu), 0.008, 1e-12);
    EXPECT_TRUE(kf.P().isApprox(kf.P().transpose(), 1e-15));
    // 正交方向速度方差不变
    const V3D perp = V3D(2, -1, 0).normalized();
    EXPECT_NEAR(perp.dot(kf.P().block<3, 3>(12, 12) * perp), 0.04, 1e-12);
}

// 停车零速 (复用已有更新): 世界系水平速度按增益 0.8 拉向 0, 竖直分量不动.
TEST(IeskfSpeedAlong, ZeroVelocityUpdateClearsHorizontalVelocity) {
    IESKF kf;
    setup(kf, M3D::Identity(), V3D(0.3, -0.2, 0.1), 0.0, 0.04);
    kf.updateHorizontalVelocityZero(0.1);
    EXPECT_TRUE(kf.x().v.isApprox(V3D(0.06, -0.04, 0.1), 1e-12));
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
