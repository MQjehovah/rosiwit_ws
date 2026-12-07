#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "rosiwit_navigation/nav_core/pose_ekf.hpp"

namespace
{
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::PoseBuffer;
using rosiwit_navigation::core::PoseEkf;
using rosiwit_navigation::core::PoseEkfConfig;
using rosiwit_navigation::core::VelocityCommand;

constexpr double kPi = 3.14159265358979323846;

/// 测试自用的角度归一化, 不依赖被测文件的内部实现.
double wrap(double a)
{
  while (a > kPi) { a -= 2.0 * kPi; }
  while (a < -kPi) { a += 2.0 * kPi; }
  return a;
}

/// 匀速直行: 1s / 10Hz, 测量加 1cm 噪声, 位置误差 < 5cm, v 在 0.8±0.1.
/// 会失败的情形:
///   * predict 把 v 用错 (比如忘了乘 dt / 用了旧航向) -> 位置持续偏
///   * update 的 H/R 维度或残差符号写错 -> 越修越偏
///   * 速度状态没有通道被修正 (P 速度方差为 0) -> v 估计卡在初值 0
TEST(PoseEkf, ConstantVelocityTracksPosition)
{
  PoseEkf ekf;
  const VelocityCommand cmd(0.8, 0.0, 0.0);
  ekf.reset(Pose2D(0.0, 0.0, 0.0), 0.0, cmd);

  std::mt19937 rng(42);
  std::normal_distribution<double> noise_xy(0.0, 0.01);   // 1cm
  std::normal_distribution<double> noise_yaw(0.0, 0.005);

  const double dt = 0.1;
  const int steps = 10;  // 1s
  for (int k = 1; k <= steps; ++k) {
    const double t = k * dt;
    const Pose2D truth(0.8 * t, 0.0, 0.0);
    ekf.predict(cmd, dt);
    const Pose2D meas(
      truth.x + noise_xy(rng),
      truth.y + noise_xy(rng),
      truth.theta + noise_yaw(rng));
    ekf.update(meas, t);
  }

  const Pose2D est = ekf.pose();
  const double err = std::hypot(est.x - 0.8, est.y - 0.0);
  EXPECT_LT(err, 0.05) << "pos err = " << err;
  EXPECT_NEAR(ekf.velocity().linear_x, 0.8, 0.1);
  EXPECT_NEAR(ekf.velocity().angular_z, 0.0, 0.1);
  EXPECT_NEAR(ekf.stamp(), 1.0, 1e-9);
  EXPECT_TRUE(ekf.initialized());
}

/// 原地转 1s, ω=0.5: 航向误差 < 0.05rad.
TEST(PoseEkf, InPlaceRotationTracksHeading)
{
  PoseEkf ekf;
  const VelocityCommand cmd(0.0, 0.0, 0.5);
  ekf.reset(Pose2D(0.0, 0.0, 0.0), 0.0, cmd);

  std::mt19937 rng(7);
  std::normal_distribution<double> noise_xy(0.0, 0.01);
  std::normal_distribution<double> noise_yaw(0.0, 0.005);

  const double dt = 0.1;
  for (int k = 1; k <= 10; ++k) {
    const double t = k * dt;
    const double truth = 0.5 * t;
    ekf.predict(cmd, dt);
    ekf.update(
      Pose2D(noise_xy(rng), noise_xy(rng), truth + noise_yaw(rng)), t);
  }

  const double err = std::abs(wrap(ekf.pose().theta - 0.5));
  EXPECT_LT(err, 0.05) << "heading err = " << err;
  EXPECT_NEAR(ekf.velocity().angular_z, 0.5, 0.15);
}

/// 测量跳变 +5m: 按设计应 reset 到测量附近而不是被慢慢拽 / 震荡.
/// 这里 R 给得很小 (1e-4), 如果实现用常规 K 修正, 5m 残差下会明显偏离
/// 测量; 协方差是否有限则用后续 predict/update 不产生 NaN/Inf 来验证.
TEST(PoseEkf, FiveMeterJumpResetsInsteadOfDiverging)
{
  PoseEkf ekf;
  PoseEkfConfig cfg;
  cfg.var_pose = 1e-4;
  cfg.var_yaw = 1e-4;
  ekf.setConfig(cfg);

  const VelocityCommand cmd(0.8, 0.0, 0.0);
  ekf.reset(Pose2D(0.0, 0.0, 0.0), 0.0, cmd);
  for (int k = 1; k <= 10; ++k) {
    const double t = k * 0.1;
    ekf.predict(cmd, 0.1);
    ekf.update(Pose2D(0.8 * t, 0.0, 0.0), t);
  }

  const Pose2D jumped(ekf.pose().x + 5.0, ekf.pose().y, ekf.pose().theta);
  ekf.update(jumped, 1.0);

  EXPECT_NEAR(ekf.pose().x, jumped.x, 0.05);
  EXPECT_NEAR(ekf.pose().y, jumped.y, 0.05);
  EXPECT_NEAR(ekf.pose().theta, jumped.theta, 0.05);

  // 跳变后继续跑, 状态应仍然有限且跟着新轨迹走 (协方差没有炸).
  ekf.predict(cmd, 0.1);
  ekf.update(Pose2D(jumped.x + 0.08, jumped.y, jumped.theta), 1.1);
  const Pose2D after = ekf.pose();
  EXPECT_TRUE(std::isfinite(after.x));
  EXPECT_TRUE(std::isfinite(after.y));
  EXPECT_TRUE(std::isfinite(after.theta));
  EXPECT_TRUE(std::isfinite(ekf.velocity().linear_x));
  EXPECT_NEAR(after.x, jumped.x + 0.08, 0.5);
}

/// predict 必须把 v/ω 夹到 ±max_v/±max_w.
TEST(PoseEkf, PredictClampsVelocity)
{
  PoseEkf ekf;
  PoseEkfConfig cfg;
  cfg.max_v = 0.5;
  cfg.max_w = 0.5;
  ekf.setConfig(cfg);
  ekf.reset(Pose2D(0.0, 0.0, 0.0), 0.0, VelocityCommand(0.0, 0.0, 0.0));

  ekf.predict(VelocityCommand(10.0, 0.0, 10.0), 0.2);
  EXPECT_NEAR(ekf.velocity().linear_x, 0.5, 1e-12);
  EXPECT_NEAR(ekf.velocity().angular_z, 0.5, 1e-12);
  // 中点积分: x = v*dt*cos(0.5*ω*dt) = 0.5*0.2*cos(0.05) = 0.099875.
  // 注意不是 0.1: 0.2s 内转 0.1rad, 位移方向取中点航向.
  EXPECT_NEAR(ekf.pose().x, 0.099875, 1e-6);
  EXPECT_NEAR(ekf.pose().theta, 0.1, 1e-9);
}

/// 插值: (0,0)-(1,1), t=0.5 -> (0.5,0.5); 角度跨 ±pi 走最短弧.
TEST(PoseBuffer, InterpolatesPoseAndWrapsHeading)
{
  PoseBuffer buffer;
  buffer.push(0.0, Pose2D(0.0, 0.0, 0.0));
  buffer.push(1.0, Pose2D(1.0, 1.0, 0.0));

  Pose2D out;
  ASSERT_TRUE(buffer.at(0.5, out));
  EXPECT_NEAR(out.x, 0.5, 1e-12);
  EXPECT_NEAR(out.y, 0.5, 1e-12);
  EXPECT_NEAR(out.theta, 0.0, 1e-12);

  // 3.0 -> -3.0 的短弧经过 ±pi, t=0.5 应该在 ±pi 附近, 不能是 0.
  PoseBuffer wrap_buffer;
  wrap_buffer.push(0.0, Pose2D(0.0, 0.0, 3.0));
  wrap_buffer.push(1.0, Pose2D(0.0, 0.0, -3.0));
  ASSERT_TRUE(wrap_buffer.at(0.5, out));
  EXPECT_LT(std::abs(wrap(out.theta - kPi)), 1e-6);
  EXPECT_GT(std::abs(out.theta), 3.0);

  // 早于最旧样本 / 空 buffer -> false.
  EXPECT_FALSE(wrap_buffer.at(-0.1, out));
  PoseBuffer empty_buffer;
  EXPECT_FALSE(empty_buffer.at(0.0, out));
}

/// 乱序 push 也要按时间可用 (at 的插值区间不能是负 span).
TEST(PoseBuffer, OutOfOrderPushIsSorted)
{
  PoseBuffer buffer;
  buffer.push(1.0, Pose2D(1.0, 0.0, 0.0));
  buffer.push(0.0, Pose2D(0.0, 0.0, 0.0));
  buffer.push(0.5, Pose2D(0.5, 0.0, 0.0));

  ASSERT_EQ(buffer.size(), 3u);
  Pose2D out;
  ASSERT_TRUE(buffer.at(0.25, out));
  EXPECT_NEAR(out.x, 0.25, 1e-12);
  ASSERT_TRUE(buffer.at(0.75, out));
  EXPECT_NEAR(out.x, 0.75, 1e-12);
}

/// 外推: 最新 (0,0,0), v=1, ω=0.2, dt=0.1 -> 圆弧解.
///   x = (v/ω)(sin(ωdt))            = 0.09999
///   y = (v/ω)(1-cos(ωdt))          = 0.00100
///   θ = ωdt                        = 0.02
TEST(PoseBuffer, ExtrapolatesWithDifferentialDriveModel)
{
  PoseBuffer buffer;
  buffer.push(0.0, Pose2D(0.0, 0.0, 0.0));

  const Pose2D out = buffer.extrapolate(0.1, VelocityCommand(1.0, 0.0, 0.2));
  EXPECT_NEAR(out.x, 0.0993, 2e-3);
  EXPECT_NEAR(out.y, 0.001, 2e-3);
  EXPECT_NEAR(out.theta, 0.02, 1e-6);
}

/// 外推边界: 目标时刻早于最新样本直接返回最新, 空 buffer 返回原点.
TEST(PoseBuffer, ExtrapolationBoundariesAreSafe)
{
  PoseBuffer empty_buffer;
  const Pose2D empty_out = empty_buffer.extrapolate(10.0, VelocityCommand(1.0, 0.0, 0.1));
  EXPECT_DOUBLE_EQ(empty_out.x, 0.0);
  EXPECT_DOUBLE_EQ(empty_out.y, 0.0);
  EXPECT_DOUBLE_EQ(empty_out.theta, 0.0);

  PoseBuffer buffer;
  buffer.push(1.0, Pose2D(2.0, 3.0, 0.4));
  const Pose2D past = buffer.extrapolate(0.5, VelocityCommand(1.0, 0.0, 0.1));
  EXPECT_DOUBLE_EQ(past.x, 2.0);
  EXPECT_DOUBLE_EQ(past.y, 3.0);
  EXPECT_DOUBLE_EQ(past.theta, 0.4);
}

/// prune: 只保留窗口内的样本, 但永远至少留一帧 (外推锚点).
TEST(PoseBuffer, PruneKeepsNewestSample)
{
  PoseBuffer buffer;
  for (int k = 0; k <= 5; ++k) {
    buffer.push(static_cast<double>(k), Pose2D(k, 0.0, 0.0));
  }
  buffer.prune(5.0, 2.0);
  ASSERT_EQ(buffer.size(), 3u);  // t = 3,4,5
  Pose2D out;
  EXPECT_FALSE(buffer.at(2.9, out));
  ASSERT_TRUE(buffer.at(4.0, out));
  EXPECT_NEAR(out.x, 4.0, 1e-12);

  // 全部过期时也保留最新一帧.
  buffer.prune(100.0, 3.0);
  ASSERT_EQ(buffer.size(), 1u);
  ASSERT_TRUE(buffer.at(5.0, out));
  EXPECT_NEAR(out.x, 5.0, 1e-12);
}

/// dt=0 / 未初始化 / 空 buffer 都不能产生 NaN 或改状态.
TEST(PoseEkf, ZeroDtAndEmptyStatesDoNotProduceNan)
{
  PoseEkf ekf;
  // 未初始化时 predict 应为 no-op, pose/velocity 返回安全默认值.
  ekf.predict(VelocityCommand(1.0, 0.0, 1.0), 0.1);
  EXPECT_FALSE(ekf.initialized());
  EXPECT_DOUBLE_EQ(ekf.pose().x, 0.0);
  EXPECT_DOUBLE_EQ(ekf.velocity().linear_x, 0.0);

  ekf.reset(Pose2D(0.0, 0.0, 0.0), 2.0, VelocityCommand(0.8, 0.0, 0.0));
  const Pose2D before = ekf.pose();
  ekf.predict(VelocityCommand(0.8, 0.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(ekf.stamp(), 2.0);
  EXPECT_DOUBLE_EQ(ekf.pose().x, before.x);
  EXPECT_DOUBLE_EQ(ekf.pose().y, before.y);
  EXPECT_DOUBLE_EQ(ekf.pose().theta, before.theta);

  PoseBuffer buffer;
  buffer.prune(1.0, 3.0);  // 空 buffer prune 不能崩
  EXPECT_TRUE(buffer.empty());
  EXPECT_EQ(buffer.size(), 0u);
}

}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
