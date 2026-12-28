#include <gtest/gtest.h>

#include <cmath>

#include "pure_pursuit_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace
{
using rosiwit_navigation::controllers::PurePursuitController;
using rosiwit_navigation::core::ControllerConfig;
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::PathPoint;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::VelocityCommand;

ControllerConfig makeConfig()
{
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.5;
  cfg.max_angular_velocity = 1.0;
  cfg.xy_goal_tolerance = 0.10;
  cfg.slow_down_distance = 0.0;  // 旧实现会除零, 必须容忍
  cfg.lookahead_distance = 0.4;
  cfg.min_lookahead_distance = 0.2;
  cfg.max_lookahead_distance = 0.8;
  return cfg;
}

Path straightPath(double length, double step = 0.1)
{
  Path p;
  for (double x = 0.0; x <= length + 1e-9; x += step) {
    PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.5;
    p.points.push_back(pp);
  }
  return p;
}

TEST(PurePursuit, ClosedLoopDoesNotStopAtStart)
{
  PurePursuitController c;
  ASSERT_TRUE(c.initialize(makeConfig()));
  Path loop;
  auto add = [&](double x, double y, double th) {
    PathPoint p;
    p.pose = Pose2D(x, y, th);
    p.velocity_x = 0.5;
    loop.points.push_back(p);
  };
  for (int i = 0; i <= 20; ++i) add(0.1 * i, 0.0, 0.0);
  for (int i = 1; i <= 20; ++i) add(2.0, 0.1 * i, M_PI / 2.0);
  for (int i = 19; i >= 0; --i) add(0.1 * i, 2.0, M_PI);
  for (int i = 19; i >= 1; --i) add(0.0, 0.1 * i, -M_PI / 2.0);
  c.setPath(loop);
  const auto cmd = c.computeVelocityCommand(
    Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_GT(std::fabs(cmd.linear_x), 0.0);
  EXPECT_FALSE(c.isGoalReached(Pose2D(0.0, 0.0, 0.0)));
}

TEST(PurePursuit, GoalNeedsProgressAndZeroSlowdownDoesNotDivide)
{
  PurePursuitController c;
  ASSERT_TRUE(c.initialize(makeConfig()));
  c.setPath(straightPath(2.0));
  // 起点就判 false (不能因为闭环/终点距离小)
  EXPECT_FALSE(c.isGoalReached(Pose2D(0.0, 0.0, 0.0)));
  // slow_down_distance=0 不应产生 NaN/Inf
  c.computeVelocityCommand(Pose2D(1.9, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  const auto cmd = c.computeVelocityCommand(
    Pose2D(2.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_TRUE(std::isfinite(cmd.linear_x));
  EXPECT_TRUE(std::isfinite(cmd.angular_z));
  EXPECT_TRUE(c.isGoalReached(Pose2D(2.0, 0.0, 0.0)));
}

TEST(PurePursuit, CurvatureSpeedScalingIsContinuousAcrossOldThreshold)
{
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.4;
  cfg.max_angular_velocity = 1.0;
  cfg.xy_goal_tolerance = 0.15;
  cfg.slow_down_distance = 1.0;
  cfg.min_lookahead_distance = 0.3;
  cfg.max_lookahead_distance = 0.9;
  PurePursuitController a, b;
  a.initialize(cfg); b.initialize(cfg);
  const double L = 1.2;
  auto make = [&](double kappa) {
    const double theta = std::asin(kappa * L * 0.5);
    Path p;
    p.points.push_back(PathPoint(Pose2D(0.0, 0.0, 0.0)));
    p.points.push_back(PathPoint(Pose2D(L * std::cos(theta), L * std::sin(theta), theta)));
    return p;
  };
  a.setPath(make(0.099));
  b.setPath(make(0.101));
  const auto ca = a.computeVelocityCommand(Pose2D(0,0,0), VelocityCommand());
  const auto cb = b.computeVelocityCommand(Pose2D(0,0,0), VelocityCommand());
  EXPECT_GT(ca.linear_x, 0.0);
  EXPECT_LT(std::fabs(ca.linear_x - cb.linear_x), 0.05);
}

TEST(PurePursuit, HeadingSwitchIsContinuousAroundOldThreshold)
{
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.4;
  cfg.max_angular_velocity = 1.0;
  cfg.xy_goal_tolerance = 0.15;
  cfg.slow_down_distance = 1.0;
  cfg.min_lookahead_distance = 0.3;
  cfg.max_lookahead_distance = 0.9;
  PurePursuitController a, b;
  a.initialize(cfg); b.initialize(cfg);
  const double L = 1.2;
  auto make = [&](double theta) {
    Path p;
    p.points.push_back(PathPoint(Pose2D(0.0, 0.0, 0.0)));
    p.points.push_back(PathPoint(Pose2D(L * std::cos(theta), L * std::sin(theta), theta)));
    return p;
  };
  a.setPath(make(0.899));
  b.setPath(make(0.901));
  const auto ca = a.computeVelocityCommand(Pose2D(0,0,0), VelocityCommand());
  const auto cb = b.computeVelocityCommand(Pose2D(0,0,0), VelocityCommand());
  EXPECT_GT(ca.linear_x, 0.0);
  EXPECT_GT(cb.linear_x, 0.0);
  EXPECT_LT(std::fabs(ca.linear_x - cb.linear_x), 0.02);
  EXPECT_LT(std::fabs(ca.angular_z - cb.angular_z), 0.02);
}

TEST(PurePursuit, ReprojectsAfterBackwardDisplacementBeyondTwoPoints)
{
  PurePursuitController c;
  ControllerConfig cfg = makeConfig();
  cfg.slow_down_distance = 1.0;
  ASSERT_TRUE(c.initialize(cfg));
  c.setPath(straightPath(4.0, 0.05));

  c.computeVelocityCommand(Pose2D(2.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_NEAR(c.getProgress(), 0.5, 0.03);

  // Recovery/backoff can move the robot backwards much farther than two
  // control ticks; projection must still find the real nearest segment.
  c.computeVelocityCommand(Pose2D(1.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_NEAR(c.getProgress(), 0.25, 0.03);
}

TEST(PurePursuit, TerminalSlowdownPreservesCurvature)
{
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.4;
  cfg.max_angular_velocity = 1.0;
  cfg.xy_goal_tolerance = 0.15;
  cfg.slow_down_distance = 1.0;
  cfg.min_lookahead_distance = 0.3;
  cfg.max_lookahead_distance = 0.9;
  PurePursuitController a, b;
  a.initialize(cfg); b.initialize(cfg);
  auto make = [](double L) {
    const double kappa = 0.5;
    const double theta = std::asin(kappa * L * 0.5);
    Path p;
    p.points.push_back(PathPoint(Pose2D(0.0, 0.0, 0.0)));
    p.points.push_back(PathPoint(Pose2D(L * std::cos(theta), L * std::sin(theta), theta)));
    return p;
  };
  a.setPath(make(1.2));
  b.setPath(make(0.5));
  const auto ca = a.computeVelocityCommand(Pose2D(0,0,0), VelocityCommand());
  const auto cb = b.computeVelocityCommand(Pose2D(0,0,0), VelocityCommand());
  ASSERT_GT(std::fabs(ca.linear_x), 1e-3);
  ASSERT_GT(std::fabs(cb.linear_x), 1e-3);
  const double ka = std::fabs(ca.angular_z / ca.linear_x);
  const double kb = std::fabs(cb.angular_z / cb.linear_x);
  EXPECT_NEAR(ka, 0.5, 0.02);
  EXPECT_NEAR(kb, 0.5, 0.02);
}

}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
