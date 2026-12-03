// test/test_odom_vel_window.cpp
//
// odom 速度观测的窗口差分 (2026-12-03)。
// 背景: 14004361 的 odom 位姿"一帧不动、下一帧走双倍", 单帧差分 z 在 0 / 2v 之间交替,
// 卡方门控把它挡在外面, EKF 速度状态只能靠偶尔过门的样本更新 (当天 6.2 万次拒收)。
// 沿走廊方向 (fusion.trans_update_mode=1) 匹配不修沿轴, 位姿全靠这个速度 —— 实机
// 12:34 位姿自己沿走廊"走"了十几米。
#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/motion_prior/ekf_motion_prior.h"
#include "algorithms/localization/motion_prior/odom_vel_window.h"

using namespace rosiwit_slam;

namespace {

IMUSample imuAt(double t) {
    IMUSample s;
    s.time = t;
    s.gyro = V3D::Zero();
    s.acc = V3D(0, 0, 9.81);
    return s;
}

PoseStamped odomAt(double t, double x) {
    PoseStamped p;
    p.time = t;
    p.trans = V3D(x, 0, 0);
    p.rot = Eigen::Matrix3d::Identity();
    return p;
}

MotionPriorConfig ekfCfg() {
    MotionPriorConfig cfg;
    cfg.use_odom = true;
    cfg.max_odom_speed = 3.0;
    cfg.slip_yaw_thresh = 0.3;
    cfg.ekf_q_v = 1.0;
    cfg.ekf_r_odom = 0.15;
    cfg.ekf_r_match = 0.8;
    cfg.ekf_chi2 = 5.99;
    cfg.use_gravity = false;
    return cfg;
}

// "一帧不动、下一帧走双倍"的里程计: 位置每两帧更新一次, 每次走 2 个刻度。
// 真实速度 v (m/s), odom 50 Hz。
double quantizedPos(double v, int k) {
    const double tick = v * 0.02;
    return 2.0 * tick * std::floor(k / 2.0);
}

}  // namespace

// 单帧差分: 0, 2v, 0, 2v ...; 只在"位置更新时刻"之间差分: 回到真实速度, 没有相位误差。
TEST(OdomVelWindow, AlternatingStillAndDoubleGivesTrueSpeed)
{
    const double v = 0.9;
    // 单帧差分确实在 0 / 1.8 之间交替 (这就是实机 [odom] z=(0.0000) / z=(1.8480) 的来源)
    for (int k = 1; k <= 6; ++k) {
        const double z1 = (quantizedPos(v, k) - quantizedPos(v, k - 1)) / 0.02;
        EXPECT_NEAR(z1, (k % 2 == 1) ? 0.0 : 2.0 * v, 1e-9);
    }

    OdomVelWindow w;
    w.configure(0.08, 0.15);
    int produced = 0;
    for (int k = 0; k < 40; ++k) {
        Eigen::Vector2d vb;
        double span = 0.0;
        const bool ok = w.push(k * 0.02, Eigen::Vector2d(quantizedPos(v, k), 0.0), 0.0, vb, span);
        if (!ok) continue;
        ++produced;
        EXPECT_GE(span, 0.08 - 1e-9);
        EXPECT_NEAR(vb.x(), v, 1e-9) << "k=" << k << " span=" << span;
        EXPECT_NEAR(vb.y(), 0.0, 1e-9);
    }
    // 位置在 k=2,4,6,... 更新; 第 2 个更新时刻 (k=4) 距第 1 个只有 0.04 s, 不够 min_span;
    // k=6 起每个样本都有 >= 0.08 s 的更新间隔可用
    EXPECT_EQ(produced, 40 - 6) << "k=0..5 窗口未满, 之后每个样本都应产生观测";
}

// 窗口不够长时不产生观测 (而不是产生一个错的)。平滑里程计 (每帧更新): 第 2 个样本起
// 都是更新时刻, 跨度达到 min_span 才出观测。
TEST(OdomVelWindow, NoObservationUntilWindowFull)
{
    OdomVelWindow w;
    w.configure(0.08, 0.15);
    Eigen::Vector2d vb = Eigen::Vector2d::Constant(-1.0);
    double span = 0.0;
    for (int k = 0; k <= 4; ++k) {
        EXPECT_FALSE(w.push(k * 0.02, Eigen::Vector2d(k * 0.02, 0.0), 0.0, vb, span)) << "k=" << k;
    }
    EXPECT_TRUE(w.push(0.10, Eigen::Vector2d(0.10, 0.0), 0.0, vb, span));
    EXPECT_NEAR(vb.x(), 1.0, 1e-9);
    EXPECT_NEAR(span, 0.08, 1e-9);
}

// 同一时刻的重复样本不产生 0 速度观测, 也不破坏窗口。
TEST(OdomVelWindow, RepeatedTimestampIsIgnored)
{
    OdomVelWindow w;
    w.configure(0.08, 0.15);
    Eigen::Vector2d vb;
    double span = 0.0;
    for (int k = 0; k < 10; ++k) {
        EXPECT_TRUE(w.push(k * 0.02, Eigen::Vector2d(0.5 * k * 0.02, 0.0), 0.0, vb, span) || k < 5)
            << "k=" << k;
        EXPECT_FALSE(w.push(k * 0.02, Eigen::Vector2d(9.0, 9.0), 0.0, vb, span));
    }
    EXPECT_NEAR(vb.x(), 0.5, 1e-9);
}

// 数据流中断 ( > max_span) 之后窗口清空, 重新攒够才再出观测; 不会拿中断前的旧位置算速度。
TEST(OdomVelWindow, GapLongerThanMaxSpanRestarts)
{
    OdomVelWindow w;
    w.configure(0.08, 0.15);
    Eigen::Vector2d vb;
    double span = 0.0;
    for (int k = 0; k < 10; ++k) w.push(k * 0.02, Eigen::Vector2d(0.3 * k * 0.02, 0.0), 0.0, vb, span);
    // 中断 0.5 s, 期间车又走了 0.2 m
    const double t0 = 10 * 0.02 + 0.5;
    const double p0 = 0.3 * 10 * 0.02 + 0.2;
    for (int k = 0; k < 6; ++k) {
        const bool ok = w.push(t0 + k * 0.02, Eigen::Vector2d(p0 + 0.3 * k * 0.02, 0.0), 0.0, vb, span);
        if (k < 5) EXPECT_FALSE(ok) << "k=" << k;   // 新窗口: 第 1 个样本不是更新时刻, 凑够 0.08 s 要到第 6 个
        else EXPECT_TRUE(ok);
    }
    EXPECT_NEAR(vb.x(), 0.3, 1e-9) << "只按中断之后的样本算, 不掺中断前的位移";
    EXPECT_NEAR(span, 0.08, 1e-9);
}

// 停车: 最新两个样本位置都不再变化 -> 观测为 0 (而不是一直沿用最后的速度)。
// 阶梯里程计里"一帧不动"是常态 (每隔一帧就有), 所以要连续两帧不动才算停。
TEST(OdomVelWindow, StoppedRobotYieldsZeroVelocity)
{
    OdomVelWindow w;
    w.configure(0.08, 0.15);
    Eigen::Vector2d vb;
    double span = 0.0;
    for (int k = 0; k < 10; ++k) w.push(k * 0.02, Eigen::Vector2d(0.4 * k * 0.02, 0.0), 0.0, vb, span);
    int zeros = 0;
    int nonzero_after_stop = 0;
    for (int k = 10; k < 30; ++k) {
        if (!w.push(k * 0.02, Eigen::Vector2d(0.4 * 10 * 0.02, 0.0), 0.0, vb, span)) continue;
        if (vb.norm() < 1e-12) ++zeros;
        else if (k >= 12) ++nonzero_after_stop;
    }
    EXPECT_EQ(nonzero_after_stop, 0) << "停车两帧后不该再报非零速度";
    EXPECT_GE(zeros, 15) << "停车后应持续给出 0 观测, 得到 " << zeros;
}

// 10/15 Hz 平滑里程计: 旧实现 max_span=0.15 只留 2 个样本, 永远不出观测
// (test_ekf_prior 就是 10 Hz 喂的)。
TEST(OdomVelWindow, LowRateSmoothOdomProducesVelocity) {
    for (const double hz : {10.0, 15.0}) {
        OdomVelWindow w;
        w.configure(0.08, 0.15);
        int produced = 0;
        double last_v = -1.0;
        for (int k = 0; k < 20; ++k) {
            Eigen::Vector2d v;
            double span = 0.0;
            if (w.push(k / hz, Eigen::Vector2d(1.0 * k / hz, 0.0), 0.0, v, span)) {
                ++produced;
                last_v = v.x();
            }
        }
        EXPECT_GT(produced, 10) << "hz=" << hz;
        EXPECT_NEAR(last_v, 1.0, 0.05) << "hz=" << hz;
    }
}

// 3:1 阶梯里程计 (50 Hz 发布, 位置每 3 帧更新): 旧实现把"还没更新"误判成停车 ->
// 行驶中报零速度, 其余样本是 1.5v 的垃圾。
TEST(OdomVelWindow, ThreeToOneQuantizedOdomNoZeroWhileMoving) {
    OdomVelWindow w;
    w.configure(0.08, 0.15);
    int zeros = 0, produced = 0;
    double maxerr = 0.0;
    for (int k = 0; k < 60; ++k) {
        const double p = 3.0 * 0.02 * std::floor(k / 3.0);   // 1 m/s
        Eigen::Vector2d v;
        double span = 0.0;
        if (w.push(k * 0.02, Eigen::Vector2d(p, 0.0), 0.0, v, span)) {
            ++produced;
            if (v.norm() < 1e-9) ++zeros;
            maxerr = std::max(maxerr, std::fabs(v.x() - 1.0));
        }
    }
    EXPECT_EQ(zeros, 0) << "行驶中不能报零速度";
    EXPECT_LT(maxerr, 0.2) << "maxerr=" << maxerr;
    EXPECT_GT(produced, 30);
}

// 端到端: 这种里程计喂给 EKF 先验, 速度状态应收敛到真实速度, 而不是被 0/双倍观测带偏、
// 并被卡方门控大量拒收。 (修复前: 一半样本被拒, 速度在 1.6~1.8 徘徊)
TEST(EkfPriorOdomWindow, QuantizedOdomConvergesToTrueSpeedWithFewRejections)
{
    const double v = 0.9;
    EkfMotionPrior prior;
    prior.configure(ekfCfg());
    PoseStamped m0;
    m0.time = 0.0;
    prior.reset(m0);

    const double dt_imu = 0.005;          // 200 Hz IMU
    int odom_samples = 0;
    double t = 0.0;
    double vx_1s = 0.0;
    for (int k = 0; k < 100; ++k) {       // 2 s, odom 50 Hz
        t = k * 0.02;
        for (int j = 0; j < 4; ++j) prior.onImu(imuAt(t - 0.02 + (j + 1) * dt_imu));
        prior.onOdom(odomAt(t, quantizedPos(v, k)));
        ++odom_samples;
        if (k == 50) vx_1s = prior.velocity().x();
    }
    EXPECT_NEAR(prior.velocity().x(), v, 0.15) << "速度状态应收敛到真实速度";
    EXPECT_NEAR(vx_1s, v, 0.2) << "1 s 时就应已收敛";
    // 窗口差分后观测干净, 卡方门控不该再大量拒收 (修复前约一半样本被拒)
    EXPECT_LT(prior.odomRejected(), odom_samples / 10) << "拒收=" << prior.odomRejected();
}
