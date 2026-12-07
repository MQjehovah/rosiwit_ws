#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "rosiwit_navigation/nav_core/speed_profile.hpp"

namespace
{
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::PathPoint;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::SpeedProfileLimits;
using rosiwit_navigation::core::SpeedProfileResult;

PathPoint MakePoint(double x, double y, double theta, double vx)
{
  PathPoint p;
  p.pose = Pose2D(x, y, theta);
  p.velocity_x = vx;
  p.velocity_theta = 0.0;
  return p;
}

double MaxAbsJerk(const SpeedProfileResult & result)
{
  double max_jerk = 0.0;
  double prev_acc = 0.0;
  bool have_prev_acc = false;
  for (size_t i = 1; i < result.points.size(); ++i) {
    const double dt = result.points[i].t - result.points[i - 1].t;
    if (dt <= 1e-9) continue;
    const double acc = (result.points[i].v - result.points[i - 1].v) / dt;
    if (have_prev_acc) {
      max_jerk = std::max(max_jerk, std::fabs((acc - prev_acc) / dt));
    }
    prev_acc = acc;
    have_prev_acc = true;
  }
  return max_jerk;
}

bool AllFinite(const SpeedProfileResult & result)
{
  for (const auto & p : result.points) {
    if (!std::isfinite(p.s) || !std::isfinite(p.v) || !std::isfinite(p.a) ||
      !std::isfinite(p.t) || !std::isfinite(p.kappa) || !std::isfinite(p.w))
    {
      return false;
    }
  }
  return std::isfinite(result.duration);
}

SpeedProfileLimits BaseLimits()
{
  SpeedProfileLimits limits;
  limits.max_v = 0.8;
  limits.max_accel = 0.6;
  limits.max_decel = 0.6;
  limits.max_jerk = 2.0;
  limits.max_lat_accel = 0.8;
  limits.max_w = 1.2;
  limits.curvature_window_m = 0.25;
  return limits;
}

Path StraightPath(double length, double step, double vx)
{
  Path path;
  const int count = static_cast<int>(std::ceil(length / step)) + 1;
  for (int i = 0; i < count; ++i) {
    const double x = std::min(length, i * step);
    path.points.push_back(MakePoint(x, 0.0, 0.0, vx));
  }
  return path;
}

}  // namespace

// 1) 直线 10 m: 末速 0, 最大速度≈1.0, duration 合理, max|jerk| <= 5.1
TEST(SpeedProfile, StraightLineLimitsAndJerk)
{
  Path path = StraightPath(10.0, 0.02, 1.0);
  SpeedProfileLimits limits = BaseLimits();
  limits.max_v = 1.0;
  limits.max_accel = 1.0;
  limits.max_decel = 1.0;
  limits.max_jerk = 5.0;

  const auto result = rosiwit_navigation::core::computeSpeedProfile(path, limits);

  ASSERT_TRUE(result.valid) << result.error;
  ASSERT_EQ(result.points.size(), path.points.size());

  double max_v = 0.0;
  for (const auto & p : result.points) {
    max_v = std::max(max_v, std::fabs(p.v));
  }
  EXPECT_NEAR(result.points.back().v, 0.0, 1e-9);
  EXPECT_NEAR(max_v, 1.0, 0.02);
  EXPECT_GE(result.duration, 10.0 / 1.0 * 0.9);
  EXPECT_LE(result.duration, 10.0 / 0.2);
  EXPECT_LE(MaxAbsJerk(result), 5.1);
}

// 2) 半径 0.4 m 半圆: 曲率 2.5, 弯中 |v| 受侧向加速度约束, 无 NaN
TEST(SpeedProfile, HalfCircleLateralAcceleration)
{
  const double radius = 0.4;
  const double step = 0.02;
  const double arc = M_PI * radius;
  const int count = static_cast<int>(std::ceil(1.5 * arc / step)) + 1;

  Path path;
  for (int i = 0; i < count; ++i) {
    const double a = M_PI * static_cast<double>(i) / static_cast<double>(count - 1);
    const double x = radius * std::cos(a);
    const double y = radius * std::sin(a);
    // 切线角 = a + 90deg
    const double theta = a + M_PI / 2.0;
    path.points.push_back(MakePoint(x, y, theta, 1.0));
  }

  SpeedProfileLimits limits = BaseLimits();
  limits.max_lat_accel = 0.8;
  limits.max_w = 1.2;
  const auto result = rosiwit_navigation::core::computeSpeedProfile(path, limits);

  ASSERT_TRUE(result.valid) << result.error;
  ASSERT_EQ(result.points.size(), path.points.size());
  ASSERT_TRUE(AllFinite(result));

  const double bound = std::sqrt(limits.max_lat_accel * radius) + 0.02;
  for (size_t i = 1; i + 1 < result.points.size(); ++i) {
    EXPECT_LE(std::fabs(result.points[i].v), bound) << "i=" << i;
  }
}

// 3) 90 度折线: 转角前减速, 转角后恢复
TEST(SpeedProfile, CornerSlowDownAndRecover)
{
  Path path;
  const double step = 0.02;
  const int leg = static_cast<int>(std::lround(2.0 / step));
  for (int i = 0; i <= leg; ++i) {
    path.points.push_back(MakePoint(i * step, 0.0, 0.0, 1.0));
  }
  const size_t corner_index = path.points.size() - 1;
  for (int i = 1; i <= leg; ++i) {
    path.points.push_back(MakePoint(2.0, i * step, M_PI / 2.0, 1.0));
  }

  SpeedProfileLimits limits = BaseLimits();
  limits.max_v = 0.8;
  const auto result = rosiwit_navigation::core::computeSpeedProfile(path, limits);
  ASSERT_TRUE(result.valid) << result.error;
  ASSERT_EQ(result.points.size(), path.points.size());
  ASSERT_TRUE(AllFinite(result));

  const double v_far = std::fabs(result.points[corner_index - 50].v);  // 转角前 1 m
  const double v_corner = std::fabs(result.points[corner_index].v);
  const size_t after = std::min(result.points.size() - 1, corner_index + 30);  // 转角后 0.6 m
  const double v_after = std::fabs(result.points[after].v);

  EXPECT_LT(v_corner, v_far) << "corner should be slower than straight";
  EXPECT_LT(v_corner, 0.5 * v_far) << "corner speed should drop clearly";
  EXPECT_GT(v_after, v_corner) << "speed should recover after corner";
}

// 4) 倒车路径: velocity_x=-1 -> v<0, |v| <= max_v
TEST(SpeedProfile, ReversePathKeepsSign)
{
  Path path = StraightPath(3.0, 0.02, -1.0);
  SpeedProfileLimits limits = BaseLimits();
  limits.max_v = 0.5;

  const auto result = rosiwit_navigation::core::computeSpeedProfile(path, limits);
  ASSERT_TRUE(result.valid) << result.error;
  ASSERT_EQ(result.points.size(), path.points.size());
  ASSERT_TRUE(AllFinite(result));

  bool saw_negative = false;
  for (const auto & p : result.points) {
    EXPECT_LE(p.v, 1e-9);
    EXPECT_LE(std::fabs(p.v), limits.max_v + 1e-9);
    if (p.v < -1e-6) saw_negative = true;
  }
  EXPECT_TRUE(saw_negative);
  EXPECT_NEAR(result.points.back().v, 0.0, 1e-9);
}

// 4b) 混合前进/倒车: 符号逐点判断, 切换处速度归零, 全程有限
TEST(SpeedProfile, MixedForwardReverse)
{
  Path path;
  const double step = 0.02;
  for (int i = 0; i <= 100; ++i) {
    path.points.push_back(MakePoint(i * step, 0.0, 0.0, 1.0));
  }
  for (int i = 1; i <= 100; ++i) {
    path.points.push_back(MakePoint(2.0 - i * step, 0.0, M_PI, -1.0));
  }

  SpeedProfileLimits limits = BaseLimits();
  const auto result = rosiwit_navigation::core::computeSpeedProfile(path, limits);
  ASSERT_TRUE(result.valid) << result.error;
  ASSERT_EQ(result.points.size(), path.points.size());
  ASSERT_TRUE(AllFinite(result));

  bool saw_forward = false;
  bool saw_reverse = false;
  for (size_t i = 0; i < result.points.size(); ++i) {
    EXPECT_LE(std::fabs(result.points[i].v), limits.max_v + 1e-9);
    if (result.points[i].v > 1e-6) saw_forward = true;
    if (result.points[i].v < -1e-6) saw_reverse = true;
    if (i > 0) {
      EXPECT_GE(result.points[i].s, result.points[i - 1].s);
      EXPECT_GE(result.points[i].t, result.points[i - 1].t);
    }
  }
  EXPECT_TRUE(saw_forward);
  EXPECT_TRUE(saw_reverse);
}

// 5) 重复点 / dt=0: 不产生 Inf/NaN; 全重复的退化路径明确失败
TEST(SpeedProfile, DuplicatePointsStayFinite)
{
  Path path;
  path.points.push_back(MakePoint(0.0, 0.0, 0.0, 1.0));
  path.points.push_back(MakePoint(0.0, 0.0, 0.0, 1.0));
  path.points.push_back(MakePoint(0.5, 0.0, 0.0, 1.0));
  path.points.push_back(MakePoint(0.5, 0.0, 0.0, 1.0));
  path.points.push_back(MakePoint(1.0, 0.0, 0.0, 1.0));
  path.points.push_back(MakePoint(1.0, 0.0, 0.0, 1.0));

  SpeedProfileLimits limits = BaseLimits();
  const auto result = rosiwit_navigation::core::computeSpeedProfile(path, limits);

  ASSERT_EQ(result.points.size(), path.points.size());
  ASSERT_TRUE(AllFinite(result));
  if (result.valid) {
    for (size_t i = 1; i < result.points.size(); ++i) {
      EXPECT_GE(result.points[i].s, result.points[i - 1].s);
      EXPECT_GE(result.points[i].t, result.points[i - 1].t);
    }
  }

  Path degenerate;
  for (int i = 0; i < 5; ++i) {
    degenerate.points.push_back(MakePoint(1.0, 1.0, 0.0, 1.0));
  }
  const auto bad = rosiwit_navigation::core::computeSpeedProfile(degenerate, limits);
  EXPECT_FALSE(bad.valid);
  EXPECT_FALSE(bad.error.empty());
}

// 6) 点数一致, s/t 单调
TEST(SpeedProfile, SizesAndMonotonicity)
{
  Path path;
  const int count = 200;
  for (int i = 0; i < count; ++i) {
    const double a = 0.8 * static_cast<double>(i) / static_cast<double>(count - 1);
    path.points.push_back(MakePoint(
      2.0 * std::cos(a), 2.0 * std::sin(a), a + M_PI / 2.0, 1.0));
  }

  SpeedProfileLimits limits = BaseLimits();
  const auto result = rosiwit_navigation::core::computeSpeedProfile(path, limits);

  ASSERT_TRUE(result.valid) << result.error;
  ASSERT_EQ(result.points.size(), path.points.size());
  for (size_t i = 1; i < result.points.size(); ++i) {
    EXPECT_GT(result.points[i].s, result.points[i - 1].s);
    EXPECT_GE(result.points[i].t, result.points[i - 1].t);
  }
  EXPECT_NEAR(result.points.back().t, result.duration, 1e-12);
}

// 额外退化输入: <2 点 / NaN
TEST(SpeedProfile, InvalidInputsReportError)
{
  SpeedProfileLimits limits = BaseLimits();

  Path one;
  one.points.push_back(MakePoint(0.0, 0.0, 0.0, 1.0));
  EXPECT_FALSE(rosiwit_navigation::core::computeSpeedProfile(one, limits).valid);

  Path nan_path = StraightPath(2.0, 0.1, 1.0);
  nan_path.points[3].pose.x = std::numeric_limits<double>::quiet_NaN();
  const auto nan_result = rosiwit_navigation::core::computeSpeedProfile(nan_path, limits);
  EXPECT_FALSE(nan_result.valid);
  EXPECT_FALSE(nan_result.error.empty());
}

// 回归: 真实 5L 路径里有 7cm 级跳点 (换行/旋转标记). 时域 jerk 投影如果
// 把这个跳点当普通路段, 会把前后速度越拉越低, 出现长时间"停住".
TEST(SpeedProfile, PathJumpDoesNotStall)
{
  Path path;
  double x = 0.0;
  double y = 0.0;
  for (int i = 0; i < 200; ++i) {
    path.points.push_back(MakePoint(x, y, 0.0, 0.8));
    x += 0.02;
  }
  y += 0.075;  // 跳点
  for (int i = 0; i < 200; ++i) {
    path.points.push_back(MakePoint(x, y, M_PI / 2.0, 0.8));
    y += 0.02;
  }

  SpeedProfileLimits limits = BaseLimits();
  const auto result = rosiwit_navigation::core::computeSpeedProfile(path, limits);
  ASSERT_TRUE(result.valid) << result.error;
  ASSERT_EQ(result.points.size(), path.points.size());

  double stop_time = 0.0;
  const double total = result.points.back().s;
  for (size_t i = 1; i < result.points.size(); ++i) {
    const double dt = result.points[i].t - result.points[i - 1].t;
    if (result.points[i].s > 0.5 && result.points[i].s < total - 0.5 &&
        std::fabs(result.points[i].v) < 0.1) {
      stop_time += dt;
    }
  }
  EXPECT_LT(stop_time, 1.0) << "profile stalled around path jump";
  EXPECT_LT(result.duration, 20.0);
  EXPECT_GT(std::fabs(result.points[100].v), 0.3);
}
