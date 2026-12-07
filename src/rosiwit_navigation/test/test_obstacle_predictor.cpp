// 动态障碍预测器单测: 恒速直线 / 圆弧转弯 / 静止退化
// (另加 TrackedObstacle 转换、按时刻取圆、距离过滤的回归)
#include <gtest/gtest.h>

#include <cmath>

#include "rosiwit_navigation/nav_core/obstacle_predictor.hpp"

using namespace rosiwit_navigation::core;

namespace
{
constexpr double kTol = 1e-6;

ObstaclePredictorConfig defaultConfig()
{
  ObstaclePredictorConfig cfg;
  cfg.horizon = 1.5;
  cfg.sample_times = {0.0, 0.5, 1.0, 1.5};
  cfg.max_range = 0.0;  // 本测试不关心距离过滤, 除非用例自己开
  return cfg;
}
}  // namespace

// ---- 1. 恒速直线: p(t) = p0 + v*t ----
TEST(ObstaclePredictor, ConstantVelocityStraight)
{
  ObstaclePredictor predictor(defaultConfig());

  ObstacleMotion m;
  m.id = 7;
  m.x = 1.0;
  m.y = 2.0;
  m.vx = 0.5;
  m.vy = -0.5;
  m.radius = 0.3;

  const PredictionFrame frame = predictor.predict({m}, Pose2D(0.0, 0.0, 0.0), 100.0);
  ASSERT_EQ(frame.tracks.size(), 1u);
  EXPECT_DOUBLE_EQ(frame.stamp, 100.0);
  EXPECT_DOUBLE_EQ(frame.horizon, 1.5);

  const PredictedTrack & tr = frame.tracks.front();
  EXPECT_EQ(tr.id, 7);
  ASSERT_EQ(tr.points.size(), 4u);
  EXPECT_TRUE(tr.moving);
  EXPECT_NEAR(tr.speed, std::hypot(0.5, -0.5), kTol);
  // 障碍在 (1,2), 速度 (0.5,-0.5) 朝机器人靠拢 -> 接近速度为正.
  EXPECT_GT(tr.closing_speed, 0.0);

  const double ts[4] = {0.0, 0.5, 1.0, 1.5};
  for (int i = 0; i < 4; ++i) {
    const double t = ts[i];
    const PredictedPoint & p = tr.points[static_cast<size_t>(i)];
    EXPECT_NEAR(p.t, t, kTol);
    EXPECT_NEAR(p.x, 1.0 + 0.5 * t, kTol);
    EXPECT_NEAR(p.y, 2.0 - 0.5 * t, kTol);
    EXPECT_NEAR(p.vx, 0.5, kTol);
    EXPECT_NEAR(p.vy, -0.5, kTol);
  }
}

// ---- 2. 简单转弯: 恒定 v + omega 的圆弧 ----
TEST(ObstaclePredictor, TurningArc)
{
  ObstaclePredictor predictor(defaultConfig());

  // 半径 r = v/omega = 0.3/0.8 = 0.375 的左转圆弧
  const double v = 0.3;
  const double omega = 0.8;
  const double r = v / omega;

  ObstacleMotion with_yaw;
  with_yaw.id = 1;
  with_yaw.x = 0.0;
  with_yaw.y = 0.0;
  with_yaw.vx = v;
  with_yaw.vy = 0.0;
  with_yaw.yaw = 0.0;
  with_yaw.omega = omega;
  with_yaw.has_yaw = true;
  with_yaw.has_omega = true;
  with_yaw.radius = 0.2;

  // 同一个运动, 但不给 yaw: 用速度方向推出 yaw=0, 结果应一致.
  ObstacleMotion no_yaw = with_yaw;
  no_yaw.id = 2;
  no_yaw.has_yaw = false;

  const PredictionFrame frame =
    predictor.predict({with_yaw, no_yaw}, Pose2D(0.0, -3.0, 0.0), 0.0);
  ASSERT_EQ(frame.tracks.size(), 2u);

  for (const auto & tr : frame.tracks) {
    ASSERT_EQ(tr.points.size(), 4u);
    EXPECT_TRUE(tr.moving);
    for (const auto & p : tr.points) {
      const double th = omega * p.t;
      EXPECT_NEAR(p.x, r * std::sin(th), 1e-9);
      EXPECT_NEAR(p.y, r * (1.0 - std::cos(th)), 1e-9);
      // 圆周运动速度大小保持为 v, 方向为 yaw + omega*t.
      EXPECT_NEAR(std::hypot(p.vx, p.vy), v, 1e-9);
      const double yaw_err = std::atan2(std::sin(p.yaw - th), std::cos(p.yaw - th));
      EXPECT_NEAR(yaw_err, 0.0, 1e-9);
    }
    // 0.5s 处的具体值, 防止上面的恒等式在 r=0 时也成立.
    const PredictedPoint * p05 = tr.at(0.5);
    ASSERT_NE(p05, nullptr);
    EXPECT_NEAR(p05->x, r * std::sin(0.8 * 0.5), 1e-9);
    EXPECT_NEAR(p05->y, r * (1.0 - std::cos(0.8 * 0.5)), 1e-9);
  }
}

// ---- 3. 无速度 -> 退化为静止 (即使给了 omega) ----
TEST(ObstaclePredictor, StaticWhenNoVelocity)
{
  ObstaclePredictor predictor(defaultConfig());

  ObstacleMotion m;
  m.id = 42;
  m.x = 3.0;
  m.y = -1.0;
  m.vx = 0.0;
  m.vy = 0.0;
  m.yaw = 0.5;
  m.omega = 1.2;
  m.has_yaw = true;
  m.has_omega = true;
  m.radius = 0.25;

  const PredictionFrame frame = predictor.predict({m}, Pose2D(0.0, 0.0, 0.0), 0.0);
  ASSERT_EQ(frame.tracks.size(), 1u);
  const PredictedTrack & tr = frame.tracks.front();
  EXPECT_FALSE(tr.moving);
  EXPECT_DOUBLE_EQ(tr.speed, 0.0);
  ASSERT_EQ(tr.points.size(), 4u);
  for (const auto & p : tr.points) {
    EXPECT_NEAR(p.x, 3.0, kTol);
    EXPECT_NEAR(p.y, -1.0, kTol);
    EXPECT_NEAR(p.vx, 0.0, kTol);
    EXPECT_NEAR(p.vy, 0.0, kTol);
  }
}

// 速度低于死区也按静止处理 (跟踪抖动不会放大成"走廊").
TEST(ObstaclePredictor, StaticBelowMinSpeed)
{
  ObstaclePredictorConfig cfg = defaultConfig();
  ObstaclePredictor predictor(cfg);

  ObstacleMotion m;
  m.id = 5;
  m.x = 1.0;
  m.y = 1.0;
  m.vx = 0.02;
  m.vy = 0.01;
  m.omega = 2.0;
  m.has_omega = true;

  const PredictionFrame frame = predictor.predict({m}, Pose2D(0.0, 0.0, 0.0), 0.0);
  ASSERT_EQ(frame.tracks.size(), 1u);
  EXPECT_FALSE(frame.tracks.front().moving);
  for (const auto & p : frame.tracks.front().points) {
    EXPECT_NEAR(p.x, 1.0, kTol) << "t=" << p.t;
    EXPECT_NEAR(p.y, 1.0, kTol) << "t=" << p.t;
  }
}

// ---- 附: TrackedObstacle 转换 + 按时刻取 ObstacleArray ----
TEST(ObstaclePredictor, FromTrackedAndObstaclesAt)
{
  ObstaclePredictor predictor(defaultConfig());

  TrackedObstacle t;
  t.id = 3;
  t.x = 1.0;
  t.y = 1.0;
  t.vx = 1.0;
  t.vy = 0.0;
  t.radius = 0.4;
  t.confirmed = true;

  const auto motions = ObstaclePredictor::fromTracked({t});
  ASSERT_EQ(motions.size(), 1u);
  EXPECT_EQ(motions.front().id, 3);
  EXPECT_FALSE(motions.front().has_yaw);
  EXPECT_FALSE(motions.front().has_omega);

  const PredictionFrame frame = predictor.predict(motions, Pose2D(0.0, 0.0, 0.0), 0.0);
  // t=1.0s: x = 2.0
  const ObstacleArray at1 = frame.obstaclesAt(1.0);
  ASSERT_EQ(at1.size(), 1u);
  EXPECT_NEAR(at1.front().x, 2.0, kTol);
  EXPECT_NEAR(at1.front().y, 1.0, kTol);
  EXPECT_NEAR(at1.front().radius, 0.4, kTol);

  // 非采样时刻取最近采样点 (0.7 -> 0.5s, x=1.5)
  const ObstacleArray at07 = frame.obstaclesAt(0.7);
  ASSERT_EQ(at07.size(), 1u);
  EXPECT_NEAR(at07.front().x, 1.5, kTol);
}

// ---- 附: 距离过滤 / 数量上限 ----
TEST(ObstaclePredictor, RangeFilterAndMaxTracks)
{
  ObstaclePredictorConfig cfg = defaultConfig();
  cfg.max_range = 5.0;
  cfg.max_tracks = 2;
  ObstaclePredictor predictor(cfg);

  ObstacleMotion far_away;  // 5m 以外 -> 丢弃
  far_away.id = 1;
  far_away.x = 20.0;
  far_away.y = 0.0;
  far_away.vx = 0.5;

  ObstacleMotion near;
  near.id = 2;
  near.x = 1.0;
  near.y = 0.0;
  near.vx = 0.5;

  ObstacleMotion mid;
  mid.id = 3;
  mid.x = 3.0;
  mid.y = 0.0;
  mid.vx = 0.5;

  const PredictionFrame frame =
    predictor.predict({far_away, mid, near}, Pose2D(0.0, 0.0, 0.0), 0.0);
  ASSERT_EQ(frame.tracks.size(), 2u);
  // 最近的排在前面
  EXPECT_EQ(frame.tracks[0].id, 2);
  EXPECT_EQ(frame.tracks[1].id, 3);
}
