#include <gtest/gtest.h>

#include <cmath>

#include "pure_pursuit_controller.hpp"
#include "rosiwit_navigation/nav_core/cleaning_motion.hpp"
#include "rosiwit_navigation/nav_core/angular_braking.hpp"
#include "rosiwit_navigation/nav_core/speed_profile.hpp"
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

TEST(PurePursuit, GoalProgressUsesMetresNotSampleCount)
{
  PurePursuitController c;
  ASSERT_TRUE(c.initialize(makeConfig()));
  Path loop = straightPath(1.0, 1.0);
  loop.points.push_back(loop.points.front());
  c.setPath(loop);
  c.computeVelocityCommand(Pose2D(), {});
  EXPECT_FALSE(c.isGoalReached(Pose2D()));

  c.setPath(straightPath(1.0, 0.01));
  Pose2D near_goal(0.94, 0, 0);
  EXPECT_DOUBLE_EQ(c.computeVelocityCommand(near_goal, {}).linear_x, 0.0);
  EXPECT_TRUE(c.isGoalReached(near_goal));
}

TEST(PurePursuit, AlignmentDoesNotStallAtHeadingThreshold)
{
  PurePursuitController c;
  ASSERT_TRUE(c.initialize(makeConfig()));
  c.setPath(straightPath(2.0));
  auto cmd = c.computeVelocityCommand(Pose2D(0, 0, -1.2), {});
  EXPECT_GT(cmd.angular_z, 0.1);
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  cmd = c.computeVelocityCommand(Pose2D(0, 0, -0.9), {});
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_GT(cmd.angular_z, 0.1);
  EXPECT_GT(c.computeVelocityCommand(Pose2D(0, 0, -0.1), {}).linear_x, 0.0);
}

TEST(PurePursuit, PivotReleaseCannotReacquireIncomingRow)
{
  namespace core = rosiwit_navigation::core;
  PurePursuitController c;
  auto cfg = makeConfig();
  cfg.max_accel_x = 0.4;
  ASSERT_TRUE(c.initialize(cfg));
  Path path = straightPath(1.0);
  for (int i = 0; i <= 10; ++i)
    path.points.emplace_back(Pose2D(1.0, i/10.0, M_PI/2));
  core::TimedTrajectory ref;
  ref.valid = true;
  ref.duration = 8.0;
  ref.points.resize(path.size());
  for (size_t i = 0; i < path.size(); ++i) {
    ref.points[i].s = i <= 10 ? i/10.0 : (i-1)/10.0;
    ref.points[i].v = (i == 10 || i == 11) ? 0.0 : 0.3;
  }
  c.setPath(path);
  c.setTrajectory(ref);
  ASSERT_EQ(core::coverageLegEnd(path, 0), 10u);
  c.setCoverageLeg(0, 10);
  c.computeVelocityCommand(Pose2D(1, 0.6, 0), {});
  EXPECT_LE(c.getCurrentWaypointIndex(), 10u);
  EXPECT_FALSE(c.isGoalReached(path.points.back().pose));
  const auto braking = c.computeVelocityCommand(Pose2D(0.96, 0, 0), {});
  EXPECT_GT(braking.linear_x, 0.0);
  EXPECT_LT(braking.linear_x, 0.12);
  const Pose2D turned(0.985, 0.0, M_PI/2);
  EXPECT_DOUBLE_EQ(c.computeVelocityCommand(turned, {}).linear_x, 0.0);
  c.setCoverageLeg(11, core::coverageLegEnd(path, 11));
  for (int i = 0; i < 5; ++i) {
    const auto cmd = c.computeVelocityCommand(turned, {});
    EXPECT_GT(cmd.linear_x, 0.0);
    EXPECT_LT(std::fabs(cmd.angular_z), 0.2);
    EXPECT_GE(c.getCurrentWaypointIndex(), 11u);
  }
  c.computeVelocityCommand(Pose2D(0.2, 0, 0), {});
  EXPECT_GE(c.getCurrentWaypointIndex(), 11u);
  // A replacement route must discard both the old bounds and profile.
  c.setPath(straightPath(0.5));
  EXPECT_GT(c.computeVelocityCommand(Pose2D(), {}).linear_x, 0.0);
  EXPECT_EQ(c.getCurrentWaypointIndex(), 0u);
}

TEST(PurePursuit, DuplicateWithoutHeadingChangeDoesNotBlockCoverage)
{
  namespace core = rosiwit_navigation::core;
  PurePursuitController c;
  ASSERT_TRUE(c.initialize(makeConfig()));
  Path path = straightPath(1.0);
  path.points.insert(path.points.begin() + 6, PathPoint(Pose2D(0.5, 0, 0)));
  c.setPath(path);
  c.setCoverageLeg(0, core::coverageLegEnd(path, 0));
  EXPECT_GT(c.computeVelocityCommand(Pose2D(0.49, 0, 0), {}).linear_x, 0.);
}

TEST(PurePursuit, InitialTurnAndDenseRows)
{
  namespace core = rosiwit_navigation::core;
  PurePursuitController c;
  ASSERT_TRUE(c.initialize(makeConfig()));
  Path path = straightPath(1.0, 0.005);
  path.points.insert(path.points.begin(), PathPoint(Pose2D(0, 0, M_PI)));
  path.points.emplace_back(Pose2D(1, 0, M_PI/2));
  c.setPath(path);
  EXPECT_EQ(core::coverageLegEnd(path, 0), 0u);
  c.setCoverageLeg(0, 0);
  EXPECT_DOUBLE_EQ(c.computeVelocityCommand(Pose2D(), {}).linear_x, 0.0);
  c.setCoverageLeg(1, core::coverageLegEnd(path, 1));
  EXPECT_GT(c.computeVelocityCommand(Pose2D(), {}).linear_x, 0.0);
  c.computeVelocityCommand(Pose2D(0.92, 0, 0), {});
  EXPECT_NEAR(c.remainingLegDistance(), 0.08, 1e-6);
  EXPECT_FALSE(c.isGoalReached(Pose2D(1, 0, 0)));
  c.setCoverageLeg(path.size()-1, path.size()-1);
  EXPECT_TRUE(c.isGoalReached(Pose2D(1, 0, M_PI/2)));
}

TEST(PurePursuit, PivotHoldsDirectionAcrossPiAndSettlesBeforeRelease)
{
  using rosiwit_navigation::core::coverageTurnStep;
  EXPECT_EQ(coverageTurnStep(-M_PI+0.01, 0.5, 1).direction, 1);
  EXPECT_EQ(coverageTurnStep(M_PI-0.01, -0.5, -1).direction, -1);
  EXPECT_FALSE(coverageTurnStep(-0.02, 0.3, 1).settled);
  EXPECT_EQ(coverageTurnStep(-0.15, 0.3, 1).direction, 0);
  EXPECT_FALSE(coverageTurnStep(-0.15, 0.0, 1).settled);
  EXPECT_EQ(coverageTurnStep(-0.15, 0.0, 1).direction, -1);
  EXPECT_TRUE(coverageTurnStep(-0.02, 0.02, -1).settled);
}

TEST(PurePursuit, SharpCornerWithoutCoLocatedPivotIsLegBoundary)
{
  namespace core = rosiwit_navigation::core;
  Path path;
  auto add = [&](double x, double y, double th) {
    PathPoint pp;
    pp.pose = Pose2D(x, y, th);
    pp.velocity_x = 0.5;
    path.points.push_back(pp);
  };
  for (int i = 0; i <= 20; ++i) { add(0.05 * i, 0.0, 0.0); }
  for (int i = 0; i < 20; ++i) { add(0.95 - 0.05 * i, 0.0, M_PI); }
  EXPECT_TRUE(core::turnEvent(Pose2D(1.0, 0.0, 0.0), Pose2D(0.95, 0.0, M_PI)));
  EXPECT_TRUE(core::turnEvent(Pose2D(0.0, 0.0, -M_PI / 2),
                              Pose2D(0.05, 0.0, 0.0)));
  EXPECT_FALSE(core::turnEvent(Pose2D(0.0, 0.0, 0.0),
                               Pose2D(0.05 * std::cos(0.14), 0.05 * std::sin(0.14), 0.14)));
  ASSERT_EQ(core::coverageLegEnd(path, 0), 20u);
  ASSERT_EQ(core::coverageLegEnd(path, 21), 40u);
}

TEST(PurePursuit, SharpReverseCornerCompletesWithOffsetAxle)
{
  namespace core = rosiwit_navigation::core;
  auto cfg = makeConfig();
  cfg.max_accel_theta = cfg.max_accel_x = 0.8;
  cfg.max_linear_velocity = 0.4;
  cfg.min_lookahead_distance = 0.3;
  cfg.control_dt = 0.1;
  cfg.xy_goal_tolerance = 0.15;
  Path path;
  auto add = [&](double x, double y, double th) {
    PathPoint pp;
    pp.pose = Pose2D(x, y, th);
    pp.velocity_x = 0.5;
    path.points.push_back(pp);
  };
  for (int i = 0; i <= 20; ++i) { add(0.05 * i, 0.0, 0.0); }
  for (int i = 0; i < 20; ++i) { add(0.95 - 0.05 * i, 0.0, M_PI); }
  PurePursuitController c;
  ASSERT_TRUE(c.initialize(cfg));
  c.setPath(path);
  size_t last = core::coverageLegEnd(path, 0);
  c.setCoverageLeg(0, last);
  // Axle offset: base origin circles around the fixed axle while rotating.
  const double axle_offset = 0.13;
  Pose2D pose(0.0, 0.0, 0.0);
  auto circle_center = [&](const Pose2D & p) {
    return std::make_pair(p.x - axle_offset * std::cos(p.theta),
                          p.y - axle_offset * std::sin(p.theta));
  };
  VelocityCommand actual{}, delayed{};
  int hold = 0, direction = 0, turns = 0;
  bool rotating = false;
  double rotated = 0.0;
  for (int tick = 0; tick < 500 && !c.isGoalReached(pose); ++tick) {
    VelocityCommand cmd{};
    if (hold > 0) {
      --hold;
    } else if (rotating || (last + 1 < path.size() &&
               c.remainingLegDistance() <= 0.10 &&
               pose.distanceTo(path.points[last].pose) <= 0.10 &&
               actual.linear_x < 0.12)) {
      rotating = true;
      const double err = std::remainder(path.points[last + 1].pose.theta - pose.theta,
                                        2 * M_PI);
      const auto step = core::coverageTurnStep(err, actual.angular_z, direction);
      if (step.settled) {
        size_t first = last + 1;
        last = core::coverageLegEnd(path, first);
        c.setCoverageLeg(first, last);
        ++turns;
        rotating = false;
        direction = 0;
        hold = 2;
      } else {
        if (step.direction) direction = step.direction;
        cmd.angular_z = step.direction * std::min({1.0, 2 * std::fabs(err),
          core::angularBrakeLimit(err, cfg.max_accel_theta, cfg.control_dt)});
      }
    } else {
      cmd = c.computeVelocityCommand(pose, actual);
    }
    actual.linear_x += std::clamp(delayed.linear_x - actual.linear_x, -0.08, 0.08);
    actual.angular_z += std::clamp(delayed.angular_z - actual.angular_z, -0.08, 0.08);
    delayed = cmd;
    const auto center = circle_center(pose);
    const double nx = center.first + actual.linear_x * std::cos(pose.theta) * 0.1;
    const double ny = center.second + actual.linear_x * std::sin(pose.theta) * 0.1;
    pose.theta += 0.1 * actual.angular_z;
    rotated += std::fabs(actual.angular_z) * 0.1;
    pose.x = nx + axle_offset * std::cos(pose.theta);
    pose.y = ny + axle_offset * std::sin(pose.theta);
  }
  EXPECT_EQ(turns, 1);
  EXPECT_TRUE(c.isGoalReached(pose))
      << pose.x << " " << pose.y << " " << pose.theta << " " << c.getDiagnostics();
  EXPECT_LT(rotated, 2.5 * M_PI);
}

TEST(PurePursuit, SerpentineWithDelayedDifferentialDrive)
{
  namespace core = rosiwit_navigation::core;
  auto cfg = makeConfig();
  cfg.max_accel_theta = cfg.max_accel_x = 0.8;
  cfg.max_linear_velocity = 0.4;
  cfg.min_lookahead_distance = 0.3;
  cfg.control_dt = 0.1;
  cfg.xy_goal_tolerance = 0.15;
  Path path = straightPath(1.5, 0.05);
  for (int i = 0; i <= 10; ++i)
    path.points.emplace_back(Pose2D(1.5, i*0.05, M_PI/2));
  for (int i = 0; i <= 30; ++i)
    path.points.emplace_back(Pose2D(1.5-i*0.05, 0.5, M_PI));
  core::SpeedProfileLimits limits;
  limits.max_v = cfg.max_linear_velocity;
  auto profile = core::computeSpeedProfile(path, limits);
  ASSERT_TRUE(profile.valid);
  core::TimedTrajectory ref;
  ref.valid = true;
  ref.duration = profile.duration;
  for (size_t i = 0; i < path.size(); ++i) {
    const auto & p = profile.points[i];
    core::TimedPoint tp;
    tp.s = p.s;
    if (i && !core::turnEvent(path.points[i-1].pose, path.points[i].pose)) {
      tp.v = p.v;
      tp.w = p.w;
    }
    ref.points.push_back(tp);
  }
  PurePursuitController c;
  ASSERT_TRUE(c.initialize(cfg));
  c.setPath(path);
  c.setTrajectory(ref);
  size_t last = core::coverageLegEnd(path, 0);
  c.setCoverageLeg(0, last);
  Pose2D pose(0.0, 0.02, 0.03);
  VelocityCommand actual{}, delayed{};
  int turns = 0, hold = 0, direction = 0;
  bool rotating = false;
  for (int tick = 0; tick < 400 && !c.isGoalReached(pose); ++tick) {
    VelocityCommand cmd{};
    if (hold > 0) {
      --hold;
    } else if (rotating || (last+1 < path.size() && c.remainingLegDistance() <= 0.10 &&
               pose.distanceTo(path.points[last].pose) <= 0.10 && actual.linear_x < 0.12)) {
      rotating = true;
      const double err = std::remainder(path.points[last+1].pose.theta-pose.theta, 2*M_PI);
      const auto step = core::coverageTurnStep(err, actual.angular_z, direction);
      if (step.settled) {
        size_t first = last+1;
        last = core::coverageLegEnd(path, first);
        c.setCoverageLeg(first, last);
        ++turns;
        rotating = false;
        direction = 0;
        hold = 2;
      } else {
        if (step.direction) direction = step.direction;
        cmd.angular_z = step.direction * std::min({1.0, 2*std::fabs(err),
          core::angularBrakeLimit(err, cfg.max_accel_theta, cfg.control_dt)});
      }
    } else {
      cmd = c.computeVelocityCommand(pose, actual);
    }
    // One command in flight and finite wheel acceleration, at 10 Hz.
    actual.linear_x += std::clamp(delayed.linear_x-actual.linear_x, -0.08, 0.08);
    actual.angular_z += std::clamp(delayed.angular_z-actual.angular_z, -0.08, 0.08);
    delayed = cmd;
    pose.theta += 0.1*actual.angular_z;
    pose.x += 0.1*actual.linear_x*std::cos(pose.theta);
    pose.y += 0.1*actual.linear_x*std::sin(pose.theta);
    ASSERT_LT(pose.x, 1.60);
    ASSERT_LT(pose.y, 0.60);
  }
  EXPECT_EQ(turns, 2);
  EXPECT_TRUE(c.isGoalReached(pose)) << pose.x << " " << pose.y << " " << c.getDiagnostics();
}

}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
