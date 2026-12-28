#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "rosiwit_navigation/nav_core/rgbd_obstacle_filter.hpp"

using namespace rosiwit_navigation::core;

namespace
{

RgbdObstacleConfig ImmediateConfig()
{
  RgbdObstacleConfig cfg;
  cfg.min_range = 0.3;
  cfg.max_range = 3.0;
  cfg.min_height = 0.10;
  cfg.max_height = 1.20;
  cfg.voxel_size = 0.05;
  cfg.min_cell_points = 1;
  cfg.confirm_hits = 1;
  cfg.confirm_window = 1;
  cfg.self_margin = 0.05;
  cfg.max_points = 2000;
  return cfg;
}

RgbdRobotPose Origin()
{
  RgbdRobotPose pose;
  pose.x = 0.0;
  pose.y = 0.0;
  pose.z = 0.0;
  pose.yaw = 0.0;
  return pose;
}

Point3D P(double x, double y, double z)
{
  Point3D p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

}  // namespace

TEST(RgbdObstacleFilter, PassThroughFiltersRangeAndHeight)
{
  RgbdObstacleFilter filter(ImmediateConfig());
  const std::vector<Point3D> input = {
    P(1.0, 0.0, 0.5),                        // 保留
    P(0.1, 0.0, 0.5),                        // 过近
    P(3.5, 0.0, 0.5),                        // 过远
    P(1.0, 0.0, 0.05),                       // 过低
    P(1.5, 0.0, 1.5),                        // 过高
    P(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.5),
    P(1.0, std::numeric_limits<double>::infinity(), 0.5),
  };
  const auto out = filter.process(input, P(0.0, 0.0, 0.5), Origin());
  ASSERT_EQ(out.size(), 1u);
  EXPECT_NEAR(out[0].x, 1.025, 1e-6);
  EXPECT_NEAR(out[0].y, 0.025, 1e-6);
  EXPECT_NEAR(out[0].z, 0.5, 1e-6);
}

TEST(RgbdObstacleFilter, HeightRelativeToRobotZ)
{
  RgbdObstacleFilter filter(ImmediateConfig());
  RgbdRobotPose pose = Origin();
  pose.z = 0.26;
  const auto keep = filter.process({P(1.0, 0.0, 0.50)}, P(0.0, 0.0, 0.76), pose);
  EXPECT_EQ(keep.size(), 1u);
  const auto drop = filter.process({P(1.0, 0.0, 0.30)}, P(0.0, 0.0, 0.76), pose);
  EXPECT_TRUE(drop.empty());
}

TEST(RgbdObstacleFilter, VoxelCellMinPoints)
{
  RgbdObstacleConfig cfg = ImmediateConfig();
  cfg.min_cell_points = 2;
  RgbdObstacleFilter filter(cfg);
  const auto two = filter.process({P(1.00, 1.00, 0.5), P(1.02, 1.03, 0.5)},
                                  P(0.0, 0.0, 0.5), Origin());
  ASSERT_EQ(two.size(), 1u);
  EXPECT_NEAR(two[0].x, 1.025, 1e-6);
  EXPECT_NEAR(two[0].y, 1.025, 1e-6);

  RgbdObstacleFilter single(cfg);
  const auto one = single.process({P(1.00, 1.00, 0.5)}, P(0.0, 0.0, 0.5), Origin());
  EXPECT_TRUE(one.empty());
}

TEST(RgbdObstacleFilter, SelfFootprintExcludedWithYawAndMargin)
{
  RgbdObstacleConfig cfg = ImmediateConfig();
  cfg.footprint = {{-0.25, -0.35}, {0.55, -0.35}, {0.55, 0.35}, {-0.25, 0.35}};
  cfg.self_margin = 0.05;
  RgbdObstacleFilter filter(cfg);

  RgbdRobotPose pose;
  pose.x = 2.0;
  pose.y = 3.0;
  pose.z = 0.26;
  pose.yaw = M_PI / 2.0;

  // yaw=90deg: world = robot + (-local_y, local_x)
  const auto inside = filter.process({P(2.0, 3.3, 0.5)}, P(2.0, 2.0, 0.8), pose);
  EXPECT_TRUE(inside.empty());
  const auto margin = filter.process({P(2.0, 3.58, 0.5)}, P(2.0, 2.0, 0.8), pose);
  EXPECT_TRUE(margin.empty());
  const auto outside = filter.process({P(2.0, 3.62, 0.5)}, P(2.0, 2.0, 0.8), pose);
  ASSERT_EQ(outside.size(), 1u);
  EXPECT_NEAR(outside[0].x, 2.025, 1e-6);
  EXPECT_NEAR(outside[0].y, 3.625, 1e-6);
}

TEST(RgbdObstacleFilter, TemporalConfirmTwoOfThree)
{
  RgbdObstacleConfig cfg = ImmediateConfig();
  cfg.confirm_hits = 2;
  cfg.confirm_window = 3;
  RgbdObstacleFilter filter(cfg);
  const Point3D origin = P(0.0, 0.0, 0.5);
  const Point3D obstacle = P(1.0, 0.0, 0.5);

  EXPECT_TRUE(filter.process({obstacle}, origin, Origin()).empty());
  EXPECT_EQ(filter.process({obstacle}, origin, Origin()).size(), 1u);
  EXPECT_EQ(filter.process({}, origin, Origin()).size(), 1u);  // 窗口内还有 2 次命中
  EXPECT_TRUE(filter.process({}, origin, Origin()).empty());   // 漏两帧后清除
}

TEST(RgbdObstacleFilter, TemporalNonConsecutiveHit)
{
  RgbdObstacleConfig cfg = ImmediateConfig();
  cfg.confirm_hits = 2;
  cfg.confirm_window = 3;
  RgbdObstacleFilter filter(cfg);
  const Point3D origin = P(0.0, 0.0, 0.5);
  const Point3D obstacle = P(1.0, 0.0, 0.5);

  EXPECT_TRUE(filter.process({obstacle}, origin, Origin()).empty());
  EXPECT_TRUE(filter.process({}, origin, Origin()).empty());
  EXPECT_EQ(filter.process({obstacle}, origin, Origin()).size(), 1u);
}

TEST(RgbdObstacleFilter, MaxPointsKeepsNearestToRobot)
{
  RgbdObstacleConfig cfg = ImmediateConfig();
  cfg.max_points = 2;
  RgbdObstacleFilter filter(cfg);
  const Point3D origin = P(0.0, 0.0, 0.5);
  const auto out = filter.process(
    {P(2.0, 0.0, 0.5), P(1.0, 0.0, 0.5), P(3.0, 0.0, 0.5)}, origin, Origin());
  ASSERT_EQ(out.size(), 2u);
  EXPECT_NEAR(out[0].x, 1.025, 1e-6);
  EXPECT_NEAR(out[1].x, 2.025, 1e-6);
}

TEST(RgbdObstacleFilter, ResetClearsPendingHits)
{
  RgbdObstacleConfig cfg = ImmediateConfig();
  cfg.confirm_hits = 2;
  cfg.confirm_window = 3;
  RgbdObstacleFilter filter(cfg);
  const Point3D origin = P(0.0, 0.0, 0.5);
  const Point3D obstacle = P(1.0, 0.0, 0.5);

  EXPECT_TRUE(filter.process({obstacle}, origin, Origin()).empty());
  filter.reset();
  EXPECT_TRUE(filter.process({obstacle}, origin, Origin()).empty());
  EXPECT_EQ(filter.process({obstacle}, origin, Origin()).size(), 1u);
}

TEST(RgbdObstacleFilter, ConfigIsSanitized)
{
  RgbdObstacleConfig cfg;
  cfg.voxel_size = 0.0;
  cfg.min_height = 1.0;
  cfg.max_height = 0.2;
  cfg.confirm_window = 2;
  cfg.confirm_hits = 9;
  cfg.min_range = 2.0;
  cfg.max_range = 1.0;
  RgbdObstacleFilter filter(cfg);
  EXPECT_DOUBLE_EQ(filter.config().voxel_size, 0.01);
  EXPECT_DOUBLE_EQ(filter.config().min_height, 0.2);
  EXPECT_DOUBLE_EQ(filter.config().max_height, 1.0);
  EXPECT_EQ(filter.config().confirm_window, 2);
  EXPECT_EQ(filter.config().confirm_hits, 2);
  EXPECT_DOUBLE_EQ(filter.config().min_range, 2.0);
  EXPECT_DOUBLE_EQ(filter.config().max_range, 2.0);
}

#ifdef ROSIWIT_TEST_OWN_MAIN
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
#endif
