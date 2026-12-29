#include <gtest/gtest.h>
#include "rosiwit_navigation/nav_core/motion_guard.hpp"
#include "rosiwit_navigation/nav_core/safety_monitor.hpp"

using namespace rosiwit_navigation::core;

TEST(MotionResponseGuard, StationaryWithCommandAbortsBeforeRecovery)
{
  MotionResponseGuard guard;
  const VelocityCommand drive(.15, 0, -.30);
  for (int ms = 0; ms < 800; ms += 100) EXPECT_FALSE(guard.blocked(ms, .8, drive, {}));
  EXPECT_TRUE(guard.blocked(800, .8, drive, {}));
  EXPECT_FALSE(guard.blocked(900, .8, {}, {}));
  EXPECT_FALSE(guard.blocked(1000, .8, drive, {}));
  EXPECT_FALSE(guard.blocked(1800, .8, drive, {.12, 0, 0}));
  EXPECT_FALSE(guard.blocked(1900, .8, drive, {}));
  EXPECT_FALSE(guard.blocked(2700, .8, drive, {0, 0, -.3}));
  EXPECT_FALSE(guard.blocked(3700, 0, drive, {}));
}

TEST(MotionResponseGuard, CreepRequiresAnActualResponse)
{
  MotionResponseGuard guard;
  const VelocityCommand creep(.02, 0, 0);
  for (int ms = 0; ms < 2000; ms += 100)
    EXPECT_FALSE(guard.blocked(ms, .8, creep, {.012, 0, 0}));
  EXPECT_FALSE(guard.blocked(2000, .8, creep, {}));
  EXPECT_TRUE(guard.blocked(2800, .8, creep, {}));
}

TEST(PathRotationTracker, OvershootCorrectsAndCompletedPivotCannotRetrigger)
{
  Path path;
  path.points.emplace_back(Pose2D(0,0,0));
  path.points.emplace_back(Pose2D(0,0,1));
  path.points.emplace_back(Pose2D(.02,.02,1));
  path.points.emplace_back(Pose2D(.04,.04,1));
  PathRotationTracker tracker;
  double w = 0;
  EXPECT_TRUE(tracker.step(path, {0,0,0}, .05, 1, 1, w));
  EXPECT_GT(w, 0);
  EXPECT_TRUE(tracker.step(path, {0,0,1.12}, .05, 1, 1, w));
  EXPECT_LT(w, 0);
  EXPECT_TRUE(tracker.step(path, {0,0,1.01}, .05, 1, 1, w));
  EXPECT_EQ(w, 0);
  for (int i = 0; i < 100; ++i) EXPECT_FALSE(tracker.step(path, {0,0,.6}, .05, 1, 1, w));
  tracker.reset();
  EXPECT_TRUE(tracker.step(path, {0,0,.6}, .05, 1, 1, w));
}

TEST(PathRotationTracker, DampsOvershootUsingMeasuredYawRate)
{
  Path path;
  path.points.emplace_back(Pose2D(0,0,0));
  path.points.emplace_back(Pose2D(0,0,1));
  path.points.emplace_back(Pose2D(.02,.02,1));
  PathRotationTracker tracker;
  double w = 0;
  ASSERT_TRUE(tracker.step(path, {0,0,0}, .05, 1, 1, w));
  double cold = 0.0;
  double damped = 0.0;
  ASSERT_TRUE(tracker.step(path, {0,0,1.12}, .05, 1, 1, cold, 0.0));
  ASSERT_TRUE(tracker.step(path, {0,0,1.12}, .05, 1, 1, damped, 0.8));
  EXPECT_LT(damped, cold);
  EXPECT_LE(std::fabs(damped), 1.0);
}

TEST(PathRotationTracker, DenseTranslationIsNotAPivot)
{
  Path path;
  for (int i = 0; i < 20; ++i) path.points.emplace_back(Pose2D(.02*i,0,1));
  PathRotationTracker tracker;
  double w = 0;
  EXPECT_FALSE(tracker.step(path, {0,0,0}, .05, 1, 1, w));
}

TEST(NearObstacle, ThinObjectInsideFormerBodyMaskStopsOnFirstScan)
{
  SafetyMonitorConfig cfg;
  cfg.enabled = cfg.dynamic_geometry = true;
  cfg.footprint = {{-.262,-.338},{.644,-.338},{.644,.338},{-.262,.338}};
  cfg.body_polygon = {{-.282,-.358},{.664,-.358},{.664,.358},{-.282,.358}};
  cfg.stop_margin = .15;
  cfg.stop_trigger_frames = 1;
  cfg.stop_max_points = 0;
  cfg.stop_release_frames = 3;
  SafetyMonitor monitor;
  monitor.configure(cfg);
  const VelocityCommand drive(.15, 0, 0);
  EXPECT_GT(monitor.filterWithObservation(drive, {{.64,0}}, 1).scale, 0);
  EXPECT_EQ(monitor.filterWithObservation(drive, {{.70,0}}, 2).state, "STOP");
  EXPECT_EQ(monitor.filterWithObservation(drive, {}, 3).state, "STOP");
  EXPECT_EQ(monitor.filterWithObservation(drive, {}, 4).state, "STOP");
  EXPECT_GT(monitor.filterWithObservation(drive, {}, 5).scale, 0);
}
