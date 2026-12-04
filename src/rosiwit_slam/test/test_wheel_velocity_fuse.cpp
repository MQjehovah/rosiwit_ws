// test/test_wheel_velocity_fuse.cpp
//
// 轮速里程计 -> 建图 ESKF 的水平速度观测 (2026-12-04).
//
// 背景 (remap_20261203 离线回放, 建图前端逐帧日志 [MAPTR]): 电梯里建图前端的速度状态错了
// 0.5~2.7 m/s (轮速里程计显示车没动), 但没有任何量测约束速度 —— 激光只观测位姿, 轮速融合
// (updateOdomPos/updateYawDelta) 只约束位置/转角增量, 速度全靠加速度计积分. 结果车静止 4 s
// 位姿滑了 1.0 m, 点云去畸变用了错的速度, 轿厢在图里被抹糊.
//
// 两部分:
//   WheelVelocityObs: 里程计位姿序列 -> 世界系水平速度观测. 复用定位侧的 OdomVelWindow 做
//     窗口差分 (车停时给零速); 车体系速度按"车体 x 轴在世界系的 yaw"旋到世界系, 与位置融合
//     d_meas = R(yaw_ekf - yaw_odom)·d_raw 是同一个对齐.
//   IESKF::updateHorizontalVelocity: 2 维速度量测. 过程噪声很小 (acc_noise 0.002), P_vv 稳态
//     ~1e-9, 必须像 updateOdomPos 一样先把速度协方差抬到 p_floor^2, 否则增益 ~1e-7 等于没加.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "algorithms/fast_lio2/map_builder/ieskf.h"
#include "algorithms/fast_lio2/map_builder/wheel_velocity_obs.h"

using namespace rosiwit_slam;

namespace {

WheelVelocityObs::Config obsCfg() {
    WheelVelocityObs::Config cfg;
    cfg.sigma_move = 0.10;
    cfg.sigma_stop = 0.03;
    cfg.stop_thresh = 0.05;
    cfg.dist_scale = 1.0;
    return cfg;
}

struct Obs {
    bool ok;
    Eigen::Vector2d v;
    double sigma;
};

// 匀速运动, 里程计 10 Hz: 按车体系速度 v_body 和车体 x 轴 yaw (odom 系) 生成位姿序列并逐个压入.
std::vector<Obs> feed(WheelVelocityObs& obs, const Eigen::Vector2d& v_body, double yaw_odom,
                      double yaw_world, int n, double dt = 0.1) {
    const double c = std::cos(yaw_odom), s = std::sin(yaw_odom);
    std::vector<Obs> out;
    for (int k = 0; k < n; ++k) {
        const double t = k * dt;
        const Eigen::Vector2d p(c * v_body.x() * t - s * v_body.y() * t,
                                s * v_body.x() * t + c * v_body.y() * t);
        Obs o;
        o.v = Eigen::Vector2d::Constant(-99.0);
        o.sigma = -1.0;
        o.ok = obs.push(100.0 + t, p, yaw_odom, yaw_world, o.v, o.sigma);
        out.push_back(o);
    }
    return out;
}

// 第一个观测出现的下标; 之后的每个样本都应出观测.
int firstObservation(const std::vector<Obs>& r) {
    for (std::size_t k = 0; k < r.size(); ++k) {
        if (!r[k].ok) continue;
        for (std::size_t j = k; j < r.size(); ++j) EXPECT_TRUE(r[j].ok) << "样本 " << j << " 窗口已满却没出观测";
        return static_cast<int>(k);
    }
    return -1;
}

// 被上千个点到面约束压到极小的协方差 (走廊稳态), 带一个错误的速度.
void tinyCovFilter(IESKF& kf, const V3D& v) {
    kf.P().setIdentity();
    for (int i = 0; i < 21; ++i) kf.P()(i, i) = 1e-9;
    kf.x().v = v;
}

}  // namespace

// 车停着不动 (这个包里在电梯内约 50 s 的状态): 窗口攒够后每帧都应给出零速观测, 噪声用静止档.
// 抓的错: 停车时不出观测 / 出非零速度 / 噪声档选错 -> 速度没人管, 车静止位姿漂移 (实测 1.0 m).
TEST(WheelVelocityObs, StationaryOdomYieldsZeroVelocityWithStopSigma) {
    WheelVelocityObs obs;
    obs.configure(obsCfg());
    const std::vector<Obs> r = feed(obs, Eigen::Vector2d::Zero(), 0.5, 1.0, 20);
    EXPECT_FALSE(r[0].ok) << "第一个样本没有历史, 不可能是观测";
    const int first = firstObservation(r);
    ASSERT_GE(first, 1);
    EXPECT_LE(first, 5) << "停车后 0.5 s 内必须开始出零速观测, 实际第 " << first << " 个样本才出";
    for (int k = first; k < 20; ++k) {
        ASSERT_TRUE(r[k].ok) << "k=" << k;
        EXPECT_NEAR(r[k].v.x(), 0.0, 1e-12) << "k=" << k;
        EXPECT_NEAR(r[k].v.y(), 0.0, 1e-12) << "k=" << k;
        EXPECT_DOUBLE_EQ(r[k].sigma, 0.03) << "k=" << k;
    }
}

// 沿车体 x 轴 0.6 m/s 行驶, 车体 x 轴在世界系 yaw = 90deg: 世界系速度 = R(90deg)·(0.6, 0) = (0, 0.6),
// 噪声用行驶档. 抓的错: 车体系/世界系搞混、旋转方向反了、行驶时误用静止档噪声.
TEST(WheelVelocityObs, ForwardMotionIsRotatedIntoWorldByHeading) {
    WheelVelocityObs obs;
    obs.configure(obsCfg());
    const std::vector<Obs> r = feed(obs, Eigen::Vector2d(0.6, 0.0), 0.0, M_PI / 2, 30);
    const int first = firstObservation(r);
    ASSERT_GE(first, 1);
    EXPECT_LE(first, 5);
    for (int k = first; k < 30; ++k) {
        ASSERT_TRUE(r[k].ok) << "k=" << k;
        EXPECT_NEAR(r[k].v.x(), 0.0, 1e-9) << "k=" << k;
        EXPECT_NEAR(r[k].v.y(), 0.6, 1e-9) << "k=" << k;
        EXPECT_DOUBLE_EQ(r[k].sigma, 0.10) << "k=" << k;
    }
}

// 侧移 (本车进电梯是沿车体 -y 侧移 2 m): 车体系 (0, -0.5) m/s, 轮距尺度 1.1, 车体 x 轴在世界系
// yaw = 0.3 rad -> 世界系速度 = 1.1·(0.5·sin0.3, -0.5·cos0.3) = (0.162536, -0.525435).
// 抓的错: 把差分位移当成已经是世界系 (不转)、漏乘距离尺度.
TEST(WheelVelocityObs, SidewaysMotionUsesBodyFrameAndDistanceScale) {
    WheelVelocityObs obs;
    WheelVelocityObs::Config cfg = obsCfg();
    cfg.dist_scale = 1.1;
    obs.configure(cfg);
    const std::vector<Obs> r = feed(obs, Eigen::Vector2d(0.0, -0.5), 2.0, 0.3, 30);
    const int first = firstObservation(r);
    ASSERT_GE(first, 1);
    for (int k = first; k < 30; ++k) {
        ASSERT_TRUE(r[k].ok) << "k=" << k;
        EXPECT_NEAR(r[k].v.x(), 0.162536, 1e-6) << "k=" << k;
        EXPECT_NEAR(r[k].v.y(), -0.525435, 1e-6) << "k=" << k;
    }
}

// 零速收紧关闭 (stop_thresh=0): 静止时照样出零速观测, 但噪声用行驶档.
// 抓的错: 把"关闭"实现成"静止时不出观测".
TEST(WheelVelocityObs, WithoutStopThresholdStationaryStillObservedWithMoveSigma) {
    WheelVelocityObs obs;
    WheelVelocityObs::Config cfg = obsCfg();
    cfg.stop_thresh = 0.0;
    obs.configure(cfg);
    const std::vector<Obs> r = feed(obs, Eigen::Vector2d::Zero(), 0.0, 0.0, 20);
    const int first = firstObservation(r);
    ASSERT_GE(first, 1);
    for (int k = first; k < 20; ++k) {
        EXPECT_NEAR(r[k].v.norm(), 0.0, 1e-12) << "k=" << k;
        EXPECT_DOUBLE_EQ(r[k].sigma, 0.10) << "k=" << k;
    }
}

// 低于停车阈值 (0.05 m/s) 的蠕动按停车处理: 观测为 0, 用静止档噪声.
TEST(WheelVelocityObs, CreepBelowStopThresholdIsTreatedAsStopped) {
    WheelVelocityObs obs;
    obs.configure(obsCfg());
    const std::vector<Obs> r = feed(obs, Eigen::Vector2d(0.03, 0.0), 0.0, 0.0, 20);
    const int first = firstObservation(r);
    ASSERT_GE(first, 1);
    for (int k = first; k < 20; ++k) {
        EXPECT_NEAR(r[k].v.norm(), 0.0, 1e-12) << "k=" << k;
        EXPECT_DOUBLE_EQ(r[k].sigma, 0.03) << "k=" << k;
    }
}

// 反复施加后水平速度收敛到量测值 (每步误差 ×0.5), v.z / 位置 / 姿态 / 零偏一步都不动.
// 抓的错: 量测写错状态分量 (比如写进位置)、符号反了.
TEST(IeskfOdomVelocity, ConvergesToMeasurementWithoutTouchingOtherStates) {
    IESKF kf;
    kf.P().setIdentity();
    State& s = kf.x();
    s.t_wi = V3D(1.0, -2.0, 0.5);
    s.v = V3D(1.0, 0.5, 0.2);
    s.bg = V3D(0.001, -0.002, 0.003);
    s.ba = V3D(0.01, 0.02, -0.01);
    const M3D R0 = Eigen::AngleAxisd(0.7, V3D::UnitZ()).toRotationMatrix();
    s.r_wi = R0;
    const V3D t0 = s.t_wi, bg0 = s.bg, ba0 = s.ba;

    for (int i = 0; i < 40; ++i) kf.updateHorizontalVelocity(V2D(0.2, -0.1), 0.1, 0.1);

    EXPECT_NEAR(s.v.x(), 0.2, 1e-9);
    EXPECT_NEAR(s.v.y(), -0.1, 1e-9);
    EXPECT_DOUBLE_EQ(s.v.z(), 0.2);
    EXPECT_TRUE(s.t_wi.isApprox(t0, 1e-15));
    EXPECT_TRUE(s.r_wi.isApprox(R0, 1e-15));
    EXPECT_TRUE(s.bg.isApprox(bg0, 1e-15));
    EXPECT_TRUE(s.ba.isApprox(ba0, 1e-15));
    EXPECT_LE(kf.P()(12, 12), 0.01 + 1e-12);
    EXPECT_LE(kf.P()(13, 13), 0.01 + 1e-12);
}

// 实测形态: 协方差已被压到 1e-9, 速度错成 (0.15, 1.14) m/s 而车静止. 零速观测 (sigma 0.03,
// 下限 0.1 m/s -> 每步增益 0.917, 误差 ×0.0826) 三帧内应降到 1e-3 以下.
// 抓的错: 忘了协方差下限 (见下一个测试)、增益算错.
TEST(IeskfOdomVelocity, ZeroVelocityKillsRampInThreeFrames) {
    IESKF kf;
    tinyCovFilter(kf, V3D(0.15, 1.14, 0.0));
    for (int i = 0; i < 3; ++i) kf.updateHorizontalVelocity(V2D(0.0, 0.0), 0.03, 0.1);
    EXPECT_LT(std::hypot(kf.x().v.x(), kf.x().v.y()), 1e-3);
}

// 不给下限 (p_floor=0) 且协方差极小时, 量测几乎不起作用: 增益 1e-9/(1e-9+0.03^2) ~ 1e-6.
// 这说明"速度观测生效"依赖调用方给下限; p_floor=0 必须真的是不抬高.
TEST(IeskfOdomVelocity, WithoutFloorTinyCovarianceMakesMeasurementIneffective) {
    IESKF kf;
    tinyCovFilter(kf, V3D(0.0, 1.14, 0.0));
    for (int i = 0; i < 3; ++i) kf.updateHorizontalVelocity(V2D(0.0, 0.0), 0.03, 0.0);
    EXPECT_GT(std::fabs(kf.x().v.y()), 1.13);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
