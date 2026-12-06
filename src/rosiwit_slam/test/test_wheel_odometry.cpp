// test/test_wheel_odometry.cpp
//
// 轮式里程计位姿序列 -> "沿行进方向的速度标量 / 停车零速" 观测 (建图前端的轮速量测, 见
// docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D1).
//
// 里程计是阶梯状的: 编码器 ~33 Hz 更新, 里程计 ~50 Hz 发布, 所以约 2/3 的样本位置没变.
// 只在"位置真的变了"的更新事件之间差分, 速度才没有相位误差 (逐样本差分会在 0 与 1.5v 之间跳).
#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/fast_lio2/map_builder/wheel_odometry.h"

using namespace rosiwit_slam;
using Kind = WheelOdometry::Kind;

namespace {

constexpr double kDt = 0.02;   // 里程计 50 Hz
constexpr double kT0 = 100.0;

M3D Rz(double deg) {
    return Eigen::AngleAxisd(deg * M_PI / 180.0, V3D::UnitZ()).toRotationMatrix();
}

// 阶梯里程计: 从 (t0, p0) 起, 每 period 个样本位置沿 dir 前进 step, 其余样本位置重复.
// 返回最后一个样本的时刻.
double feedStairStep(WheelOdometry& obs, int n, const V3D& p0, double step, int period,
                     const V3D& dir_odom, const M3D& rot_odom_imu = M3D::Identity(),
                     double t0 = kT0) {
    V3D p = p0;
    for (int k = 0; k < n; ++k) {
        if (k > 0 && k % period == 0) p += step * dir_odom;
        obs.push(t0 + k * kDt, p, rot_odom_imu);
    }
    return t0 + (n - 1) * kDt;
}

}  // namespace

// 每 3 个样本前进 0.03 m = 真速 0.5 m/s. 逐样本差分给的是 0 / 1.5 m/s, 事件差分必须给准确的 0.5.
TEST(WheelOdometry, StairStepOdomGivesExactSpeed) {
    WheelOdometry obs;
    const double t = feedStairStep(obs, 20, V3D::Zero(), 0.03, 3, V3D(1, 0, 0));
    const WheelOdometry::Observation o = obs.at(t);
    EXPECT_EQ(o.kind, Kind::Speed);
    EXPECT_NEAR(o.speed, 0.5, 1e-9);
    EXPECT_TRUE(o.dir_imu.isApprox(V3D(1, 0, 0), 1e-9));
}

// 行进方向要表达在 IMU 系里: 里程计位姿是 IMU 系在 odom 系的位姿, dir_imu = R_odom_imu^T * dir_odom.
TEST(WheelOdometry, DirectionIsExpressedInImuFrame) {
    WheelOdometry obs;
    const double t = feedStairStep(obs, 20, V3D::Zero(), 0.03, 3, V3D(1, 0, 0), Rz(90.0));
    const WheelOdometry::Observation o = obs.at(t);
    EXPECT_EQ(o.kind, Kind::Speed);
    EXPECT_NEAR(o.speed, 0.5, 1e-9);
    EXPECT_TRUE(o.dir_imu.isApprox(V3D(0, -1, 0), 1e-9));
}

// 斜装的 IMU (本机 rpy 45/0/90): 方向是三维单位向量, 不被压成水平.
TEST(WheelOdometry, TiltedImuFrameKeepsThreeDimensionalDirection) {
    WheelOdometry obs;
    const M3D rot = Rz(90.0) * Eigen::AngleAxisd(M_PI / 4, V3D::UnitX()).toRotationMatrix();
    const double t = feedStairStep(obs, 20, V3D::Zero(), 0.03, 3, V3D(1, 0, 0), rot);
    const WheelOdometry::Observation o = obs.at(t);
    EXPECT_EQ(o.kind, Kind::Speed);
    EXPECT_TRUE(o.dir_imu.isApprox(rot.transpose() * V3D(1, 0, 0), 1e-9));
    EXPECT_NEAR(o.dir_imu.norm(), 1.0, 1e-12);
}

// 启动起就没动过: 攒满停车驻留时间后给零速.
TEST(WheelOdometry, ConstantPositionIsStoppedAfterDwell) {
    WheelOdometry still;
    for (int k = 0; k < 20; ++k) still.push(kT0 + k * kDt, V3D(5, 6, 0), Rz(30.0));
    EXPECT_EQ(still.at(kT0 + 0.20).kind, Kind::None);
    EXPECT_EQ(still.at(kT0 + 0.25).kind, Kind::Stopped);
    EXPECT_EQ(still.at(kT0 + 0.38).kind, Kind::Stopped);
}

// 起步: 事件之间的时距不够 min_span 之前不出速度 (不能拿停车前的位置摊薄起步速度).
TEST(WheelOdometry, NoSpeedUntilWindowSpansMinSpan) {
    WheelOdometry obs;
    feedStairStep(obs, 10, V3D::Zero(), 0.03, 3, V3D(1, 0, 0));   // 事件在 +0.06, +0.12, +0.18
    EXPECT_EQ(obs.at(kT0 + 0.12).kind, Kind::None);
    const WheelOdometry::Observation o = obs.at(kT0 + 0.18);
    EXPECT_EQ(o.kind, Kind::Speed);
    EXPECT_NEAR(o.speed, 0.5, 1e-9);
}

// 行驶中停下: 停车驻留时间之内还按最后一段事件报速度, 满了才判停车.
TEST(WheelOdometry, StopIsDetectedAfterDwellWithoutUpdates) {
    WheelOdometry obs;
    V3D p = V3D::Zero();
    for (int k = 0; k < 30; ++k) {                   // 0.6 s, 每 3 个样本前进 0.03 m
        if (k > 0 && k % 3 == 0) p += V3D(0.03, 0, 0);
        obs.push(kT0 + k * kDt, p, M3D::Identity());
    }
    const double t_stop = kT0 + 27 * kDt;            // 最后一次位置更新 (+0.54 s)
    const WheelOdometry::Observation o = obs.at(t_stop + 0.10);
    EXPECT_EQ(o.kind, Kind::Speed);
    EXPECT_NEAR(o.speed, 0.5, 1e-9);
    for (int k = 30; k < 60; ++k) obs.push(kT0 + k * kDt, p, M3D::Identity());
    EXPECT_EQ(obs.at(t_stop + 0.30).kind, Kind::Stopped);
}

// 数据流中断 (> gap_reset) 后再出现: 不能拿中断前的位置差分出一个巨大速度.
TEST(WheelOdometry, GapClearsHistory) {
    WheelOdometry obs;
    feedStairStep(obs, 30, V3D::Zero(), 0.03, 3, V3D(1, 0, 0));   // 到 +0.58 s, 约 0.29 m
    const double t_gap = kT0 + 58 * kDt + 1.5;
    obs.push(t_gap, V3D(0.29, 0, 0), M3D::Identity());             // 中断 1.5 s 后原地再出现
    EXPECT_EQ(obs.at(t_gap).kind, Kind::None);
    const double t = feedStairStep(obs, 10, V3D(0.29, 0, 0), 0.03, 3, V3D(1, 0, 0),
                                  M3D::Identity(), t_gap + kDt);
    EXPECT_EQ(obs.at(t_gap + kDt + 0.08).kind, Kind::None);       // 只有一个事件
    const WheelOdometry::Observation o = obs.at(t);
    EXPECT_EQ(o.kind, Kind::Speed);
    EXPECT_NEAR(o.speed, 0.5, 1e-9);
}

// 数据流在行驶中断掉 (CAN 掉线 / 驱动重启): 没有新样本就分不清"停车"还是"没数据". 中断期间既不能
// 出速度, 也不能当成停车发零速 —— 行驶中的假零速会把滤波器速度往 0 拖 (走廊里就是停滞).
// 只有数据流还在 (最近一条样本距查询时刻不超过 stop_span) 时才允许判停车.
TEST(WheelOdometry, StreamGapWhileMovingGivesNoMeasurement) {
    WheelOdometry obs;
    const double t = feedStairStep(obs, 20, V3D::Zero(), 0.03, 3, V3D(1, 0, 0));   // 行驶到 t, 样本也到 t
    EXPECT_EQ(obs.at(t + 0.10).kind, Kind::Speed);     // 停车驻留时间之内沿用最后一段事件
    EXPECT_EQ(obs.at(t + 0.30).kind, Kind::None);      // 数据流断了: 不是停车, 不出量测
    EXPECT_EQ(obs.at(t + 5.0).kind, Kind::None);
}

// 倒车: 行进方向指向后, 速度大小非负.
TEST(WheelOdometry, BackwardMotionGivesBackwardDirection) {
    WheelOdometry obs;
    const double t = feedStairStep(obs, 20, V3D::Zero(), 0.03, 3, V3D(-1, 0, 0));
    const WheelOdometry::Observation o = obs.at(t);
    EXPECT_EQ(o.kind, Kind::Speed);
    EXPECT_GT(o.speed, 0.0);
    EXPECT_TRUE(o.dir_imu.isApprox(V3D(-1, 0, 0), 1e-9));
}

// 速度太低时行进方向没有意义: 既不出速度, 也不判停车 (事件还在继续).
TEST(WheelOdometry, BelowMinSpeedGivesNoSpeed) {
    WheelOdometry obs;
    const double t = feedStairStep(obs, 20, V3D::Zero(), 0.0012, 3, V3D(1, 0, 0));   // 0.02 m/s
    EXPECT_EQ(obs.at(t).kind, Kind::None);
}

// 查询过去时刻: 只能用那个时刻之前的事件 (窗口够长之前不出速度, 哪怕更晚的事件已经存在).
TEST(WheelOdometry, QueryUsesOnlyEventsBeforeQueryTime) {
    WheelOdometry obs;
    feedStairStep(obs, 10, V3D::Zero(), 0.03, 3, V3D(1, 0, 0));   // 事件在 +0.06, +0.12, +0.18
    EXPECT_EQ(obs.at(kT0 + 0.08).kind, Kind::None);           // 那时只有一个事件
    const WheelOdometry::Observation o = obs.at(kT0 + 0.18);
    EXPECT_EQ(o.kind, Kind::Speed);
    EXPECT_NEAR(o.speed, 0.5, 1e-9);
}

// 时间不前进的样本 (同一时刻重复发布 / 倒退) 被忽略, 不会产生事件.
TEST(WheelOdometry, NonMonotonicSamplesAreIgnored) {
    WheelOdometry obs;
    obs.push(kT0, V3D::Zero(), M3D::Identity());
    obs.push(kT0, V3D(1, 0, 0), M3D::Identity());
    obs.push(kT0 - 1.0, V3D(2, 0, 0), M3D::Identity());
    for (int k = 1; k < 20; ++k) obs.push(kT0 + k * kDt, V3D::Zero(), M3D::Identity());
    EXPECT_EQ(obs.at(kT0 + 0.38).kind, Kind::Stopped);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
