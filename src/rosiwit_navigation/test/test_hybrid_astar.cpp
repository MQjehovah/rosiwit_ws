#include <gtest/gtest.h>

#include "rosiwit_navigation/nav_core/navigation_factory.hpp"
#include "rosiwit_navigation/nav_core/footprint.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

using namespace rosiwit_navigation;

namespace
{
core::Footprint realFootprint()
{
  return {
    {-0.25, -0.33}, {0.45, -0.33}, {0.55, -0.20},
    {0.55, 0.20}, {0.45, 0.33}, {-0.25, 0.33}};
}
core::Costmap makeMap(int w, int h, double res)
{
  core::Costmap cm;
  cm.grid = std::make_shared<core::CostmapGrid>();
  cm.grid->info.width = w;
  cm.grid->info.height = h;
  cm.grid->info.resolution = res;
  cm.grid->info.origin.position.x = 0.0;
  cm.grid->info.origin.position.y = 0.0;
  cm.grid->data.assign(static_cast<size_t>(w) * h, 0);
  cm.width = w;
  cm.height = h;
  cm.resolution = res;
  cm.origin_x = 0.0;
  cm.origin_y = 0.0;
  cm.data.assign(static_cast<size_t>(w) * h, 0);
  return cm;
}

TEST(HybridAStar, ShortForwardGoalsBehindRobotHaveExecutableConnectors)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  cfg.allow_reverse = false;
  cfg.goal_tolerance = 0.50;
  cfg.turn_step_deg = 30;
  ASSERT_TRUE(planner->initialize(cfg));
  auto cm = makeMap(400, 400, .05);
  cm.origin_x = cm.origin_y = cm.grid->info.origin.position.x = cm.grid->info.origin.position.y = -10;
  planner->setRobotRadius(.262);
  planner->setInflationRadius(.32);
  planner->setRobotFootprint({{-.262,-.338},{.644,-.338},{.644,.338},{-.262,.338}});
  planner->setCostmap(cm);
  const core::Pose2D goal{-3.4919,-3.0005,-1.486};
  for (const auto start : {core::Pose2D{-3.4249,-3.1628,-.626},core::Pose2D{-3.4355,-3.0734,3.118}}) {
    auto result = planner->plan(start, goal);
    ASSERT_TRUE(result.is_ok());
    const auto & pts = result.value().points;
    ASSERT_GE(pts.size(), 3u);
    EXPECT_NEAR(pts.back().pose.distanceTo(goal), 0, 1e-8);
    EXPECT_NEAR(pts.back().pose.theta, goal.theta, 1e-8);
    for (size_t i = 1; i < pts.size(); ++i) {
      const auto & a = pts[i-1].pose;
      const auto & b = pts[i].pose;
      if (a.distanceTo(b) < 1e-8) {
        EXPECT_EQ(pts[i].velocity_x, 0);
      } else {
        EXPECT_GT(pts[i].velocity_x, 0);
        EXPECT_NEAR((b.x-a.x)*std::cos(a.theta)+(b.y-a.y)*std::sin(a.theta), a.distanceTo(b), 1e-7);
      }
    }
  }
}

TEST(HybridAStar, BlockedPivotCannotBeSkippedByNearGoalTolerance)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = .05;
  cfg.allow_reverse = false;
  cfg.max_iterations = 1;  // Only the direct connector is available.
  cfg.goal_tolerance = 0;
  ASSERT_TRUE(planner->initialize(cfg));
  auto cm = makeMap(200, 200, .05);
  // Both endpoints clear. The front overhang hits an obstacle halfway
  // through either possible half-turn to face the goal.
  for (int y : {89, 110}) cm.grid->data[200*y+100] = cm.data[200*y+100] = 100;
  planner->setRobotRadius(.262);
  planner->setInflationRadius(.32);
  planner->setRobotFootprint({{-.262,-.338},{.644,-.338},{.644,.338},{-.262,.338}});
  planner->setCostmap(cm);
  EXPECT_FALSE(planner->plan({5.,5.,0}, {4.84,5.,0}).is_ok());
}

TEST(HybridAStar, ThinWallRejectsGoalShiftedByOneCentimeter)
{
  for (double gx : {4.50, 4.51}) {
    auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
    ASSERT_NE(planner, nullptr);
    core::PlannerConfig cfg;
    cfg.name = "hybrid_astar";
    cfg.resolution = 0.05;
    cfg.max_iterations = 50000;
    cfg.timeout = 2.0;
    cfg.goal_tolerance = 0.0;
    ASSERT_TRUE(planner->initialize(cfg));
    auto cm = makeMap(200, 200, 0.05);
    const int wall_x = 100;
    for (int y = 0; y < 200; ++y) {
      cm.grid->data[static_cast<size_t>(y) * 200 + wall_x] = 100;
      cm.data[static_cast<size_t>(y) * 200 + wall_x] = 100;
    }
    planner->setCostmap(cm);
    planner->setRobotRadius(0.20);
    planner->setRobotFootprint(realFootprint());
    const auto result = planner->plan({1.0, 5.0, 0.0}, {gx, 5.0, 0.0});
    EXPECT_TRUE(result.is_error()) << "goal_x=" << gx;
    if (result.is_error()) {
      EXPECT_EQ(result.error_code(), core::ErrorCode::GOAL_IN_OBSTACLE) << "goal_x=" << gx;
    }
  }
}


TEST(HybridAStar, MalformedMapIsRejectedNotTreatedAsFree)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  ASSERT_TRUE(planner->initialize(cfg));
  auto cm = makeMap(50, 50, 0.05);
  cm.grid->data.resize(10);  // short array
  planner->setCostmap(cm);
  const auto result = planner->plan({0.5, 0.5, 0.0}, {1.5, 1.5, 0.0});
  EXPECT_TRUE(result.is_error());
}

}  // namespace

TEST(HybridAStar, OpenSpacePlan)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  cfg.max_iterations = 100000;
  cfg.timeout = 2.0;
  ASSERT_TRUE(planner->initialize(cfg));

  auto cm = makeMap(200, 200, 0.05);
  planner->setCostmap(cm);
  planner->setRobotRadius(0.20);
  const auto result = planner->plan({0.5, 0.5, 0.0}, {7.5, 7.5, 1.0});
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  EXPECT_GE(result.value().points.size(), 2u);
  EXPECT_NEAR(result.value().points.front().pose.x, 0.5, 0.2);
  EXPECT_NEAR(result.value().points.back().pose.x, 7.5, 0.2);
}

TEST(HybridAStar, AvoidsWallThroughGap)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  cfg.max_iterations = 200000;
  cfg.timeout = 15.0;
  ASSERT_TRUE(planner->initialize(cfg));

  auto cm = makeMap(240, 200, 0.05);
  // 竖墙 x=6m，上方留 6m 通道；通道足够宽，测试关注算法本身而不是极限掉头。
  const int wall_x = 120;
  for (int y = 0; y < 80; ++y) {
    cm.grid->data[static_cast<size_t>(y) * 240 + wall_x] = 100;
    cm.data[static_cast<size_t>(y) * 240 + wall_x] = 255;
  }
  planner->setCostmap(cm);
  planner->setRobotRadius(0.18);

  const auto result = planner->plan({0.5, 0.5, 0.0}, {7.0, 5.0, 0.0});
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  bool crossed = false;
  for (const auto & pt : result.value().points) {
    if (pt.pose.x > 6.0) crossed = true;
  }
  EXPECT_TRUE(crossed);
}

TEST(HybridAStar, RejectsGoalInObstacle)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  cfg.goal_tolerance = 0.0;   // 关闭容错, 验证"目标在障碍里且不容错"仍失败
  ASSERT_TRUE(planner->initialize(cfg));
  auto cm = makeMap(100, 100, 0.05);
  cm.grid->data[50 * 100 + 50] = 100;
  cm.data[50 * 100 + 50] = 255;
  planner->setCostmap(cm);
  const auto result = planner->plan({0.5, 0.5, 0.0}, {2.5, 2.5, 0.0});
  EXPECT_TRUE(result.is_error());
}

TEST(HybridAStar, SnapsGoalOutOfObstacle)
{
  // nav2_navfn_planner 的 tolerance 语义: 目标格被占 -> 在 0.5m 内吸附到
  // 最近的 footprint-free 格, 而不是整条规划直接失败.
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  cfg.max_iterations = 100000;
  cfg.timeout = 3.0;
  cfg.goal_tolerance = 0.5;
  ASSERT_TRUE(planner->initialize(cfg));

  auto cm = makeMap(200, 200, 0.05);
  // 2x2 的障碍块, 目标点正好落在里面
  for (int y = 98; y <= 100; ++y)
    for (int x = 98; x <= 100; ++x) {
      cm.grid->data[static_cast<size_t>(y) * 200 + x] = 100;
      cm.data[static_cast<size_t>(y) * 200 + x] = 100;
    }
  planner->setCostmap(cm);
  planner->setRobotRadius(0.20);

  const core::Pose2D goal{4.95, 4.95, 0.0};
  const auto result = planner->plan({0.5, 0.5, 0.0}, goal);
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  const auto & end = result.value().points.back().pose;
  const double d = std::hypot(end.x - goal.x, end.y - goal.y);
  EXPECT_LE(d, 0.5 + 0.06);          // 吸附距离不超过 tolerance (+1 格)
  EXPECT_GT(d, 0.05);                // 确实挪开了
  EXPECT_NEAR(end.theta, goal.theta, 1e-6);   // 保持目标朝向
}

TEST(HybridAStar, ReverseOnlyPathMarksReverseVelocity)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  cfg.max_iterations = 50000;
  cfg.timeout = 2.0;
  cfg.allow_reverse = true;
  cfg.reverse_only = true;
  ASSERT_TRUE(planner->initialize(cfg));

  auto cm = makeMap(200, 200, 0.05);
  planner->setCostmap(cm);
  planner->setRobotRadius(0.20);

  const auto result = planner->plan({3.0, 5.0, 0.0}, {2.0, 5.0, 0.0});
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  ASSERT_GE(result.value().points.size(), 3u);
  bool saw_reverse = false;
  for (size_t i = 1; i + 1 < result.value().points.size(); ++i) {
    if (result.value().points[i].velocity_x < -0.1) saw_reverse = true;
  }
  EXPECT_TRUE(saw_reverse);
}

TEST(HybridAStar, RecoveryStartClearanceAllowsEscapingFootprintOverlap)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  cfg.max_iterations = 50000;
  cfg.timeout = 2.0;
  cfg.allow_reverse = true;
  cfg.reverse_only = true;
  cfg.start_relax_radius = 0.65;
  ASSERT_TRUE(planner->initialize(cfg));

  auto cm = makeMap(200, 200, 0.05);
  // Start center is free; the front-right footprint corner overlaps this cell.
  const int ox = 52;
  const int oy = 44;
  cm.grid->data[static_cast<size_t>(oy) * 200 + ox] = 100;
  cm.data[static_cast<size_t>(oy) * 200 + ox] = 255;
  planner->setCostmap(cm);
  planner->setRobotRadius(0.20);
  planner->setRobotFootprint(realFootprint());

  const auto result = planner->plan({2.0, 2.0, 0.0}, {1.4, 2.0, 0.0});
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  EXPECT_GE(result.value().points.size(), 3u);
}

TEST(HybridAStar, FootprintCapabilityIsExplicit)
{
  auto astar = nav_core::NavigationFactory::createPlanner("astar");
  auto hybrid = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(astar, nullptr);
  ASSERT_NE(hybrid, nullptr);
  EXPECT_FALSE(astar->supportsFootprint());
  EXPECT_TRUE(hybrid->supportsFootprint());
}

TEST(HybridAStar, FootprintRejectsGoalTooCloseToWall)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.resolution = 0.05;
  cfg.max_iterations = 50000;
  cfg.timeout = 2.0;
  cfg.goal_tolerance = 0.0;   // 本用例验证"不容错时足迹压墙必须拒绝"
  ASSERT_TRUE(planner->initialize(cfg));

  auto cm = makeMap(200, 200, 0.05);
  // wall at x=5m; goal center 4.5m => front footprint (0.55m) hits wall.
  const int wall_x = 100;
  for (int y = 0; y < 200; ++y) {
    cm.grid->data[static_cast<size_t>(y) * 200 + wall_x] = 100;
    cm.data[static_cast<size_t>(y) * 200 + wall_x] = 255;
  }
  planner->setCostmap(cm);
  planner->setRobotRadius(0.20);
  planner->setRobotFootprint(realFootprint());

  const auto result = planner->plan({1.0, 5.0, 0.0}, {4.5, 5.0, 0.0});
  EXPECT_TRUE(result.is_error());
  if (result.is_error()) {
    EXPECT_EQ(result.error_code(), core::ErrorCode::GOAL_IN_OBSTACLE);
  }
}

TEST(HybridAStar, CachedInflationObservesBothSourcesAndOrigin)
{
  auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
  ASSERT_NE(planner, nullptr);
  core::PlannerConfig cfg;
  cfg.name = "hybrid_astar";
  cfg.goal_tolerance = 0.0;
  ASSERT_TRUE(planner->initialize(cfg));
  auto cm = makeMap(160, 160, 0.05);
  const core::Pose2D start{1.025, 1.025, 0}, goal{3.025, 1.025, 0};
  planner->setCostmap(cm);
  for (auto * source : {&cm.grid->data, &cm.data}) {
    planner->setCostmap(cm);
    ASSERT_TRUE(planner->plan(start, goal).is_ok());
    (*source)[20 * 160 + 60] = 100;
    planner->setCostmap(cm);
    const auto blocked = planner->plan(start, goal);
    ASSERT_TRUE(blocked.is_error());
    EXPECT_EQ(blocked.error_code(), core::ErrorCode::GOAL_IN_OBSTACLE);
    (*source)[20 * 160 + 60] = 0;
    planner->setCostmap(cm);
    ASSERT_TRUE(planner->plan(start, goal).is_ok());
  }
  cm.grid->info.origin.position.x = 10.0;
  planner->setCostmap(cm);
  EXPECT_TRUE(planner->plan(start, goal).is_error());
}
