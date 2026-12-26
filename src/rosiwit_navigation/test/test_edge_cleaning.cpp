#include <gtest/gtest.h>

#include <vector>

#include "rosiwit_navigation/nav_core/edge_cleaning.hpp"

using rosiwit_navigation::core::EdgeCleaningConfig;
using rosiwit_navigation::core::EdgeCleaningState;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::computeEdgeCommand;
using rosiwit_navigation::core::fitEdgeLine;

namespace
{
std::vector<std::pair<double, double>> wall(double y, double x0 = -0.5, double x1 = 0.8)
{
  std::vector<std::pair<double, double>> pts;
  for (double x = x0; x <= x1 + 1e-9; x += 0.05) pts.emplace_back(x, y);
  return pts;
}
}  // namespace

TEST(EdgeCleaning, LeftRightMirrorGapSteering)
{
  EdgeCleaningConfig cfg;
  cfg.target_gap = 0.05;
  EdgeCleaningState left_state, right_state;
  const auto left_pts = wall(0.45);
  const auto right_pts = wall(-0.45);
  const auto lc = computeEdgeCommand(Pose2D(0, 0, 0), +1, left_pts, 1.0, cfg, left_state);
  const auto rc = computeEdgeCommand(Pose2D(0, 0, 0), -1, right_pts, 1.0, cfg, right_state);
  EXPECT_TRUE(lc.tracking);
  EXPECT_TRUE(rc.tracking);
  EXPECT_GT(lc.command.angular_z, 0.0);   // left wall too far -> steer left
  EXPECT_LT(rc.command.angular_z, 0.0);   // right wall too far -> steer right
  EXPECT_NEAR(lc.gap, 0.45, 1e-6);
  EXPECT_NEAR(rc.gap, 0.45, 1e-6);
  EXPECT_NEAR(lc.command.angular_z, -rc.command.angular_z, 1e-6);
}

TEST(EdgeCleaning, AlignedZeroGapErrorHasZeroAngularCommand)
{
  EdgeCleaningConfig cfg;
  cfg.target_gap = 0.50;
  EdgeCleaningState state;
  const auto c = computeEdgeCommand(Pose2D(0, 0, 0), +1, wall(0.50), 1.0, cfg, state);
  EXPECT_TRUE(c.tracking);
  EXPECT_NEAR(c.command.angular_z, 0.0, 1e-9);
}

TEST(EdgeCleaning, NonZeroGlobalHeadingKeepsSteeringSign)
{
  EdgeCleaningConfig cfg;
  EdgeCleaningState state;
  const auto c = computeEdgeCommand(Pose2D(0, 0, 0.6), +1, wall(0.45), 1.0, cfg, state);
  EXPECT_TRUE(c.tracking);
  EXPECT_GT(c.command.angular_z, 0.0);
}

TEST(EdgeCleaning, LostWallFreezesInsteadOfDrivingIntoGap)
{
  EdgeCleaningConfig cfg;
  cfg.lost_timeout = 0.2;
  EdgeCleaningState state;
  const auto ok = computeEdgeCommand(Pose2D(0, 0, 0), +1, wall(0.45), 1.0, cfg, state);
  ASSERT_TRUE(ok.tracking);
  const auto lost = computeEdgeCommand(Pose2D(0, 0, 0), +1, {}, 2.0, cfg, state);
  EXPECT_TRUE(lost.lost);
  EXPECT_DOUBLE_EQ(lost.command.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(lost.command.angular_z, 0.0);
}

TEST(EdgeCleaning, RejectsWallOnWrongSide)
{
  EdgeCleaningConfig cfg;
  rosiwit_navigation::core::EdgeLine line;
  EXPECT_FALSE(fitEdgeLine(wall(0.45), -1, cfg, line));
  EXPECT_FALSE(fitEdgeLine(wall(-0.45), +1, cfg, line));
}

TEST(EdgeCleaning, PlaneFitRejectsNoisyOrShortData)
{
  EdgeCleaningConfig cfg;
  rosiwit_navigation::core::EdgeLine line;
  std::vector<std::pair<double, double>> short_pts{{0.0, 0.4}, {0.05, 0.4}, {0.1, 0.4}};
  EXPECT_FALSE(fitEdgeLine(short_pts, +1, cfg, line));
  std::vector<std::pair<double, double>> noisy;
  for (int i = 0; i < 20; ++i) noisy.emplace_back(i * 0.05, 0.4 + (i % 2 ? 0.2 : -0.2));
  EXPECT_FALSE(fitEdgeLine(noisy, +1, cfg, line));
}
