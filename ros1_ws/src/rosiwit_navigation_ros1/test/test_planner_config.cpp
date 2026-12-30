#include <gtest/gtest.h>

#include "planner_config.hpp"

namespace {

TEST(PlannerConfig, PropagatesWeightedSearchAndTurnParameters) {
  const auto cfg = rosiwit_navigation_ros1::makePlannerConfig(
      "hybrid_astar", false, 200000, 2.5, 1.0, 0.0, 30.0, 0.5, 2.0);
  EXPECT_EQ(cfg.name, "hybrid_astar");
  EXPECT_DOUBLE_EQ(cfg.resolution, 0.05);
  EXPECT_EQ(cfg.max_iterations, 200000);
  EXPECT_DOUBLE_EQ(cfg.timeout, 2.5);
  EXPECT_FALSE(cfg.allow_reverse);
  EXPECT_FALSE(cfg.reverse_only);
  EXPECT_DOUBLE_EQ(cfg.max_reverse_distance, 1.0);
  EXPECT_DOUBLE_EQ(cfg.start_relax_radius, 0.0);
  EXPECT_DOUBLE_EQ(cfg.turn_step_deg, 30.0);
  EXPECT_DOUBLE_EQ(cfg.goal_tolerance, 0.5);
  EXPECT_DOUBLE_EQ(cfg.heuristic_weight, 2.0);

  const auto recovery = rosiwit_navigation_ros1::makePlannerConfig(
      "hybrid_astar", true, 200000, 2.0, 1.0, 1.0, 15.0, 0.5, 2.0, true);
  EXPECT_TRUE(recovery.allow_reverse);
  EXPECT_TRUE(recovery.reverse_only);
  EXPECT_DOUBLE_EQ(recovery.start_relax_radius, 1.0);
  EXPECT_DOUBLE_EQ(recovery.turn_step_deg, 15.0);
  EXPECT_DOUBLE_EQ(recovery.heuristic_weight, 2.0);
}

}  // namespace
