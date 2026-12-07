#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

#include "rosiwit_navigation/nav_core/motion_metrics.hpp"

namespace
{
using rosiwit_navigation::core::MotionMetrics;
using rosiwit_navigation::core::MotionMetricsSummary;
using rosiwit_navigation::core::MotionSample;
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::PathPoint;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::VelocityCommand;

MotionSample MakeSample(double t, double x, double y, double theta, double v, double w)
{
  MotionSample s;
  s.t = t;
  s.pose = Pose2D(x, y, theta);
  s.cmd = VelocityCommand(v, 0.0, w);
  return s;
}

bool AllFinite(const MotionMetricsSummary & s)
{
  return std::isfinite(s.duration) && std::isfinite(s.distance) &&
         std::isfinite(s.mean_v) && std::isfinite(s.max_v) &&
         std::isfinite(s.mean_abs_w) && std::isfinite(s.max_abs_w) &&
         std::isfinite(s.lat_accel_rms) && std::isfinite(s.lat_accel_max) &&
         std::isfinite(s.jerk_rms) && std::isfinite(s.jerk_max) &&
         std::isfinite(s.track_err_mean) && std::isfinite(s.track_err_p95) &&
         std::isfinite(s.track_err_max) && std::isfinite(s.v_err_rms);
}

/// 直线路径: 沿 x 轴, 每 0.1 m 一个点, 共 0~10 m。
Path MakeStraightPath()
{
  Path path;
  for (int i = 0; i <= 100; ++i) {
    path.points.emplace_back(Pose2D(0.1 * i, 0.0, 0.0));
  }
  return path;
}

}  // namespace

// 1) 匀速直线: 1 m/s, 10 Hz, 100 拍。
TEST(MotionMetrics, ConstantStraightLine)
{
  MotionMetrics metrics;
  const double dt = 0.1;
  for (int i = 0; i < 100; ++i) {
    const double t = dt * i;
    metrics.add(MakeSample(t, 1.0 * t, 0.0, 0.0, 1.0, 0.0));
  }

  const MotionMetricsSummary s = metrics.summary();
  EXPECT_EQ(s.samples, 100);
  EXPECT_NEAR(s.duration, 9.9, 1e-9);
  EXPECT_LT(s.jerk_rms, 1e-6);
  EXPECT_LT(s.jerk_max, 1e-6);
  EXPECT_NEAR(s.lat_accel_rms, 0.0, 1e-12);
  EXPECT_NEAR(s.lat_accel_max, 0.0, 1e-12);
  // 99 段 * 0.1 m; 100 拍只覆盖 9.9 s 的行程。
  EXPECT_NEAR(s.distance, 9.9, 0.2);
  EXPECT_NEAR(s.mean_v, 1.0, 1e-12);
  EXPECT_NEAR(s.max_v, 1.0, 1e-12);
  EXPECT_EQ(s.stops, 0);
  EXPECT_EQ(s.reversals, 0);
}

// 2) 正弦转向: 横向加速度 > 0, jerk > 0, 无 NaN。
// 注意: jerk 定义为 dv/dt 的导数, 恒定 v 时数学上恒为 0, 因此这里让 v 也带
// 小幅正弦变化, 才能在保持"正弦转向"场景的同时验证 jerk 计算链路。
TEST(MotionMetrics, SinusoidalSteering)
{
  MotionMetrics metrics;
  const double dt = 0.1;
  for (int i = 0; i < 200; ++i) {
    const double t = dt * i;
    const double v = 0.5 + 0.1 * std::sin(2.0 * t);
    const double w = 0.5 * std::sin(t);
    metrics.add(MakeSample(t, 0.0, 0.0, 0.0, v, w));
  }

  const MotionMetricsSummary s = metrics.summary();
  EXPECT_GT(s.lat_accel_rms, 0.0);
  EXPECT_GT(s.lat_accel_max, 0.0);
  EXPECT_GT(s.jerk_max, 0.0);
  EXPECT_GT(s.jerk_rms, 0.0);
  EXPECT_TRUE(AllFinite(s));
}

// 3) 停车 + 反向: 先运动, 静止保持 5 拍 -> stops=1; 再反向 -> reversals=1。
TEST(MotionMetrics, StopsAndReversals)
{
  MotionMetrics metrics;
  const double dt = 0.1;
  double t = 0.0;
  for (int i = 0; i < 10; ++i, t += dt) {
    metrics.add(MakeSample(t, 0.0, 0.0, 0.0, 0.5, 0.0));
  }
  for (int i = 0; i < 5; ++i, t += dt) {
    metrics.add(MakeSample(t, 0.0, 0.0, 0.0, 0.0, 0.0));
  }
  for (int i = 0; i < 5; ++i, t += dt) {
    metrics.add(MakeSample(t, 0.0, 0.0, 0.0, -0.5, 0.0));
  }

  const MotionMetricsSummary s = metrics.summary();
  EXPECT_EQ(s.stops, 1);
  EXPECT_EQ(s.reversals, 1);
  EXPECT_TRUE(AllFinite(s));
}

// 4) 路径跟踪误差: 偏离直线 0.1 m。
TEST(MotionMetrics, TrackErrorOffset)
{
  MotionMetrics metrics;
  metrics.setPath(MakeStraightPath());
  const double dt = 0.1;
  for (int i = 0; i < 50; ++i) {
    const double t = dt * i;
    metrics.add(MakeSample(t, 0.1 * i, 0.1, 0.0, 1.0, 0.0));
  }

  const MotionMetricsSummary s = metrics.summary();
  EXPECT_NEAR(s.track_err_mean, 0.1, 1e-3);
  EXPECT_NEAR(s.track_err_max, 0.1, 1e-3);
  EXPECT_NEAR(s.track_err_p95, 0.1, 1e-3);
  EXPECT_TRUE(AllFinite(s));
}

// 5) dt=0 重复样本不产生 NaN/Inf。
TEST(MotionMetrics, ZeroDtNoNaN)
{
  MotionMetrics metrics;
  metrics.setPath(MakeStraightPath());
  const double t = 1.0;
  for (int i = 0; i < 5; ++i) {
    metrics.add(MakeSample(t, 0.5, 0.0, 0.0, 0.4, 0.2));
  }
  // 中间再插一个相同时间戳、不同速度的样本, 走 dt<=1e-6 跳过分支。
  metrics.add(MakeSample(t, 0.5, 0.0, 0.0, 0.8, -0.2));
  metrics.add(MakeSample(t + 0.1, 0.5, 0.0, 0.0, 0.4, 0.2));

  const MotionMetricsSummary s = metrics.summary();
  EXPECT_TRUE(AllFinite(s));
  const std::string json = metrics.toJson();
  EXPECT_EQ(json.find("nan"), std::string::npos);
  EXPECT_EQ(json.find("inf"), std::string::npos);
}

// 6) toJson 字段 + writeCsv 行数。
TEST(MotionMetrics, JsonAndCsv)
{
  MotionMetrics metrics;
  const double dt = 0.1;
  const int n = 20;
  for (int i = 0; i < n; ++i) {
    const double t = dt * i;
    MotionSample s = MakeSample(t, 0.1 * i, 0.0, 0.0, 1.0, 0.1);
    s.ref_v = 1.0;
    s.has_ref = true;
    metrics.add(s);
  }

  const std::string json = metrics.toJson();
  EXPECT_NE(json.find("\"jerk_rms\""), std::string::npos);
  EXPECT_NE(json.find("\"samples\""), std::string::npos);
  EXPECT_EQ(json.front(), '{');
  EXPECT_EQ(json.back(), '}');
  EXPECT_EQ(json.find('\n'), std::string::npos);

  const std::string path = "motion_metrics_test.csv";
  ASSERT_TRUE(metrics.writeCsv(path));
  std::ifstream in(path);
  ASSERT_TRUE(in.is_open());
  int lines = 0;
  std::string line;
  while (std::getline(in, line)) {
    ++lines;
  }
  in.close();
  std::remove(path.c_str());
  EXPECT_EQ(lines, metrics.summary().samples + 1);
}
