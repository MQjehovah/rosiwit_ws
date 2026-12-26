#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "rosiwit_navigation/nav_core/rpp_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace
{
using rosiwit_navigation::controllers::RppController;
using rosiwit_navigation::core::ControllerConfig;
using rosiwit_navigation::core::CostmapGrid;
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::PathPoint;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::VelocityCommand;

constexpr double kRes = 0.05;

ControllerConfig makeConfig()
{
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.5;
  cfg.max_angular_velocity = 1.0;
  cfg.max_accel_x = 0.8;
  cfg.max_accel_theta = 1.0;
  cfg.xy_goal_tolerance = 0.12;
  cfg.control_dt = 0.1;
  cfg.lookahead_distance = 0.55;
  cfg.min_lookahead_distance = 0.25;
  cfg.max_lookahead_distance = 0.9;
  cfg.use_velocity_scaled_lookahead_dist = true;
  cfg.lookahead_time = 1.2;
  cfg.path_avoidance = true;
  cfg.avoid_max_offset = 0.70;
  cfg.avoid_trigger_dist = 1.50;
  cfg.avoid_rate = 0.50;
  cfg.footprint = {{0.45, -0.30}, {0.45, 0.30}, {-0.45, 0.30}, {-0.45, -0.30}};
  cfg.footprint_sample_spacing = 0.08;
  cfg.path_resample_step = 0.05;
  return cfg;
}

Path straightPath(double length)
{
  Path p;
  for (double x = 0.0; x <= length + 1e-9; x += 0.05) {
    PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.4;
    p.points.push_back(pp);
  }
  return p;
}

CostmapGrid makeGrid()
{
  CostmapGrid g;
  g.info.width = 240;
  g.info.height = 160;
  g.info.resolution = kRes;
  g.info.origin.position.x = -1.0;
  g.info.origin.position.y = -4.0;
  g.data.assign(g.info.width * g.info.height, 0);
  return g;
}

void addObstacle(CostmapGrid & g, double cx, double cy, double r)
{
  const int w = static_cast<int>(g.info.width);
  const int h = static_cast<int>(g.info.height);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const double wx = g.info.origin.position.x + (x + 0.5) * kRes;
      const double wy = g.info.origin.position.y + (y + 0.5) * kRes;
      if (std::hypot(wx - cx, wy - cy) <= r) {
        g.data[static_cast<size_t>(y) * w + x] = 100;
      }
    }
  }
}

TEST(RppAvoidance, PassesTwoAlternatingObstacles)
{
  RppController c;
  ASSERT_TRUE(c.initialize(makeConfig()));
  Path path = straightPath(8.0);
  c.setPath(path);

  CostmapGrid grid = makeGrid();
  addObstacle(grid, 3.0, 0.45, 0.32);   // 右前方 -> 应从左侧绕
  addObstacle(grid, 6.0, -0.45, 0.32);  // 左前方 -> 应换到右侧绕
  c.setLocalCostmap(grid);

  Pose2D pose(0.0, 0.0, 0.0);
  VelocityCommand cmd(0.0, 0.0, 0.0);
  double y_at_3 = 0.0;
  double y_at_6 = 0.0;
  for (int k = 0; k < 2000; ++k) {
    cmd = c.computeVelocityCommand(pose, cmd);
    const double dt = 0.1;
    pose.x += cmd.linear_x * dt * std::cos(pose.theta + 0.5 * cmd.angular_z * dt);
    pose.y += cmd.linear_x * dt * std::sin(pose.theta + 0.5 * cmd.angular_z * dt);
    pose.theta += cmd.angular_z * dt;
    if (std::fabs(pose.x - 3.0) < 0.15) y_at_3 = pose.y;
    if (std::fabs(pose.x - 6.0) < 0.15) y_at_6 = pose.y;
    if (c.isGoalReached(pose)) break;
  }
  EXPECT_GT(pose.x, 7.5) << "blocked before goal, pose=(" << pose.x << "," << pose.y << ")";
  EXPECT_LT(y_at_3, -0.15) << "did not swerve left for first obstacle";
  EXPECT_GT(y_at_6, 0.15) << "did not switch to right for second obstacle";
}

TEST(RppAvoidance, FirstStepCollisionHardStopsWithoutMinimumSpeed)
{
  ControllerConfig cfg = makeConfig();
  cfg.path_avoidance = false;
  cfg.use_collision_detection = true;
  cfg.regulated_linear_scaling_min_speed = 0.20;
  cfg.footprint = {{-0.30, -0.30}, {0.30, -0.30}, {0.30, 0.30}, {-0.30, 0.30}};
  RppController c;
  ASSERT_TRUE(c.initialize(cfg));
  c.setPath(straightPath(4.0));
  CostmapGrid grid = makeGrid();
  addObstacle(grid, 0.52, 0.0, 0.20);
  c.setLocalCostmap(grid);
  const auto cmd = c.computeVelocityCommand(Pose2D(0, 0, 0), VelocityCommand(0, 0, 0));
  EXPECT_TRUE(c.hardStopRequested());
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular_z, 0.0);
}

}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
