#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "astar_planner.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace
{
using rosiwit_navigation::core::Costmap;
using rosiwit_navigation::core::CostmapGrid;
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::planners::AStarPlanner;

Costmap makeCostmap(
  unsigned int width, unsigned int height, double resolution,
  const std::vector<unsigned char> & cells)
{
  auto grid = std::make_shared<CostmapGrid>();
  grid->info.width = width;
  grid->info.height = height;
  grid->info.resolution = resolution;
  grid->info.origin.position.x = 0.0;
  grid->info.origin.position.y = 0.0;
  grid->data.assign(cells.begin(), cells.end());

  Costmap costmap;
  costmap.grid = grid;
  costmap.width = width;
  costmap.height = height;
  costmap.resolution = resolution;
  costmap.origin_x = 0.0;
  costmap.origin_y = 0.0;
  costmap.data.assign(cells.begin(), cells.end());
  return costmap;
}

int costAt(const Costmap & costmap, double x, double y)
{
  const int mx = static_cast<int>((x - costmap.origin_x) / costmap.resolution);
  const int my = static_cast<int>((y - costmap.origin_y) / costmap.resolution);
  if (mx < 0 || mx >= static_cast<int>(costmap.width) ||
      my < 0 || my >= static_cast<int>(costmap.height)) {
    return 255;
  }
  return costmap.data[static_cast<size_t>(my) * costmap.width + mx];
}

bool pathTouchesLethal(const Costmap & costmap, const Path & path)
{
  for (const auto & point : path.points) {
    if (costAt(costmap, point.pose.x, point.pose.y) >= 254) {
      return true;
    }
  }
  for (size_t i = 1; i < path.points.size(); ++i) {
    const auto & a = path.points[i - 1].pose;
    const auto & b = path.points[i].pose;
    const double distance = std::hypot(b.x - a.x, b.y - a.y);
    const int steps = std::max(1, static_cast<int>(
      std::ceil(distance / (costmap.resolution * 0.5))));
    for (int step = 0; step <= steps; ++step) {
      const double t = static_cast<double>(step) / steps;
      if (costAt(costmap, a.x + (b.x - a.x) * t,
          a.y + (b.y - a.y) * t) >= 254) {
        return true;
      }
    }
  }
  return false;
}

int maxCostOnPath(const Costmap & costmap, const Path & path)
{
  int max_cost = 0;
  for (const auto & point : path.points) {
    max_cost = std::max(max_cost, costAt(costmap, point.pose.x, point.pose.y));
  }
  for (size_t i = 1; i < path.points.size(); ++i) {
    const auto & a = path.points[i - 1].pose;
    const auto & b = path.points[i].pose;
    const double distance = std::hypot(b.x - a.x, b.y - a.y);
    const int steps = std::max(1, static_cast<int>(
      std::ceil(distance / (costmap.resolution * 0.5))));
    for (int step = 0; step <= steps; ++step) {
      const double t = static_cast<double>(step) / steps;
      max_cost = std::max(max_cost, costAt(costmap,
        a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t));
    }
  }
  return max_cost;
}

std::unique_ptr<AStarPlanner> makePlanner(const Costmap & costmap)
{
  auto planner = std::make_unique<AStarPlanner>();
  rosiwit_navigation::core::PlannerConfig config;
  config.name = "astar_test";
  config.resolution = costmap.resolution;
  config.max_iterations = 50000;
  config.timeout = 2.0;
  EXPECT_TRUE(planner->initialize(config));
  planner->setInflationRadius(0.0);
  planner->setRobotRadius(0.0);
  planner->setCostmap(costmap);
  return planner;
}

TEST(AStarPlanner, AvoidsLethalCellsAndUsesGap)
{
  const unsigned int width = 40;
  const unsigned int height = 40;
  std::vector<unsigned char> cells(width * height, 0);
  for (unsigned int y = 0; y <= 30; ++y) {
    cells[y * width + 20] = 255;
  }
  const Costmap costmap = makeCostmap(width, height, 0.1, cells);
  auto planner = makePlanner(costmap);

  const auto result = planner->plan(Pose2D(0.5, 0.5, 0.0), Pose2D(3.5, 0.5, 0.0));
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  EXPECT_FALSE(pathTouchesLethal(costmap, result.value()));
}

TEST(AStarPlanner, PrefersZeroCostOverBlueDetour)
{
  const unsigned int width = 60;
  const unsigned int height = 40;
  std::vector<unsigned char> cells(width * height, 0);

  // 27*16 的蓝色软障碍, 直线会穿过它; 上方有完整自由空间.
  for (unsigned int y = 0; y <= 15; ++y) {
    for (unsigned int x = 20; x <= 40; ++x) {
      cells[y * width + x] = 128;
    }
  }
  const Costmap costmap = makeCostmap(width, height, 0.1, cells);
  auto planner = makePlanner(costmap);

  const auto result = planner->plan(Pose2D(0.5, 0.5, 0.0), Pose2D(5.5, 0.5, 0.0));
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  ASSERT_FALSE(result.value().points.empty());

  for (const auto & point : result.value().points) {
    EXPECT_EQ(costAt(costmap, point.pose.x, point.pose.y), 0)
      << "path point entered blue inflation at "
      << point.pose.x << ", " << point.pose.y;
  }
}

TEST(AStarPlanner, PlansThroughOneCellGap)
{
  const unsigned int width = 40;
  const unsigned int height = 40;
  std::vector<unsigned char> cells(width * height, 0);
  for (unsigned int y = 0; y < height; ++y) {
    cells[y * width + 20] = 255;
  }
  cells[20 * width + 20] = 0;
  const Costmap costmap = makeCostmap(width, height, 0.1, cells);
  auto planner = makePlanner(costmap);

  const auto result = planner->plan(Pose2D(0.5, 0.5, 0.0), Pose2D(3.5, 0.5, 0.0));
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  EXPECT_FALSE(pathTouchesLethal(costmap, result.value()));
}

TEST(AStarPlanner, BlueIsTraversableWhenNoFreeRouteExists)
{
  const unsigned int width = 40;
  const unsigned int height = 20;
  std::vector<unsigned char> cells(width * height, 0);
  for (unsigned int y = 0; y < height; ++y) {
    for (unsigned int x = 10; x <= 30; ++x) {
      cells[y * width + x] = 50;
    }
  }
  const Costmap costmap = makeCostmap(width, height, 0.1, cells);
  auto planner = makePlanner(costmap);

  const auto result = planner->plan(Pose2D(0.5, 0.5, 0.0), Pose2D(3.5, 0.5, 0.0));
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  ASSERT_FALSE(result.value().points.empty());
  EXPECT_GT(maxCostOnPath(costmap, result.value()), 0);
  EXPECT_FALSE(pathTouchesLethal(costmap, result.value()));
}

TEST(AStarPlanner, StartInLethalFailsInsteadOfCarving)
{
  const unsigned int width = 20;
  const unsigned int height = 20;
  std::vector<unsigned char> cells(width * height, 0);
  // 起点格本身致命; 规划器不应把它临时改成自由格.
  cells[2 * width + 2] = 255;
  const Costmap costmap = makeCostmap(width, height, 0.1, cells);
  auto planner = makePlanner(costmap);

  const auto result = planner->plan(
    Pose2D(0.25, 0.25, 0.0), Pose2D(1.5, 1.5, 0.0));
  EXPECT_FALSE(result.is_ok());
  EXPECT_EQ(result.error_code(),
            rosiwit_navigation::core::ErrorCode::START_IN_OBSTACLE);
}

TEST(AStarPlanner, AppliesConfiguredIterationLimit)
{
  const unsigned int width = 40;
  const unsigned int height = 40;
  std::vector<unsigned char> cells(width * height, 0);
  const Costmap costmap = makeCostmap(width, height, 0.1, cells);

  AStarPlanner planner;
  rosiwit_navigation::core::PlannerConfig config;
  config.name = "astar_iteration_test";
  config.resolution = 0.1;
  config.max_iterations = 1;
  config.timeout = 2.0;
  ASSERT_TRUE(planner.initialize(config));
  planner.setInflationRadius(0.0);
  planner.setRobotRadius(0.0);
  planner.setCostmap(costmap);

  const auto limited = planner.plan(
    Pose2D(0.5, 0.5, 0.0), Pose2D(3.5, 3.5, 0.0));
  EXPECT_FALSE(limited.is_ok());
  EXPECT_EQ(limited.error_code(),
            rosiwit_navigation::core::ErrorCode::TIMEOUT);

  // 同一个 planner 用正常上限重新初始化, 应能恢复并完成规划;
  // 这也覆盖失败/超时后搜索状态必须被清理.
  config.max_iterations = 50000;
  ASSERT_TRUE(planner.initialize(config));
  const auto normal = planner.plan(
    Pose2D(0.5, 0.5, 0.0), Pose2D(3.5, 3.5, 0.0));
  ASSERT_TRUE(normal.is_ok()) << normal.error_message();
}

TEST(AStarPlanner, SnapsGoalOutOfObstacleWithinTolerance)
{
  // nav2_navfn_planner 的 tolerance 语义: 目标格被占时在 0.5m 内吸附,
  // 而不是整条规划直接失败.
  const unsigned int width = 200;
  const unsigned int height = 200;
  std::vector<unsigned char> cells(width * height, 0);
  for (int y = 98; y <= 100; ++y)
    for (int x = 98; x <= 100; ++x) cells[y * width + x] = 100;
  const Costmap costmap = makeCostmap(width, height, 0.05, cells);

  AStarPlanner planner;
  rosiwit_navigation::core::PlannerConfig config;
  config.name = "astar_snap_test";
  config.resolution = 0.05;
  config.max_iterations = 100000;
  config.timeout = 4.0;
  config.goal_tolerance = 0.5;
  ASSERT_TRUE(planner.initialize(config));
  planner.setInflationRadius(0.0);
  planner.setRobotRadius(0.0);
  planner.setCostmap(costmap);

  const auto result = planner.plan(
    Pose2D(0.5, 0.5, 0.0), Pose2D(4.95, 4.95, 0.0));
  ASSERT_TRUE(result.is_ok()) << result.error_message();
  const auto & end = result.value().points.back().pose;
  EXPECT_LE(std::hypot(end.x - 4.95, end.y - 4.95), 0.5 + 0.06);
}

TEST(AStarPlanner, GoalInObstacleFailsWhenToleranceDisabled)
{
  const unsigned int width = 100;
  const unsigned int height = 100;
  std::vector<unsigned char> cells(width * height, 0);
  // 2.5/0.05 在浮点下可能落在 49 或 50, 两个格都堵上
  cells[49 * width + 49] = 100;
  cells[49 * width + 50] = 100;
  cells[50 * width + 49] = 100;
  cells[50 * width + 50] = 100;
  const Costmap costmap = makeCostmap(width, height, 0.05, cells);

  AStarPlanner planner;
  rosiwit_navigation::core::PlannerConfig config;
  config.name = "astar_no_snap_test";
  config.resolution = 0.05;
  config.max_iterations = 50000;
  config.timeout = 2.0;
  config.goal_tolerance = 0.0;
  ASSERT_TRUE(planner.initialize(config));
  planner.setInflationRadius(0.0);
  planner.setRobotRadius(0.0);
  planner.setCostmap(costmap);

  const auto result = planner.plan(
    Pose2D(0.5, 0.5, 0.0), Pose2D(2.5, 2.5, 0.0));
  EXPECT_FALSE(result.is_ok());
  EXPECT_EQ(result.error_code(),
            rosiwit_navigation::core::ErrorCode::GOAL_IN_OBSTACLE);
}

TEST(AStarPlanner, RepeatedPlansMatchColdSearchAfterMapChanges)
{
  auto planner = makePlanner(makeCostmap(3, 3, 1., std::vector<unsigned char>(9, 0)));
  for (int w : {55, 40, 7, 55}) {
    const int h = 2200 / w;
    for (int gap : {-1, h - 2, 1}) {
      std::vector<unsigned char> cells(w * h, 0);
      for (int y = 0; y < h; ++y) {
        if (y != gap) { cells[y*w + w/2] = 100; }
      }
      const auto map = makeCostmap(w, h, 1., cells);
      planner->setCostmap(map);
      for (int i = 0; i < 3; ++i) {
        const Pose2D start(1.5, 1.5 + i, 0), goal(w - 1.5, h - 1.5 - i, 0);
        const auto expected = makePlanner(map)->plan(start, goal);
        const auto actual = planner->plan(start, goal);
        ASSERT_EQ(expected.is_ok(), actual.is_ok());
        if (gap < 0) {
          EXPECT_TRUE(actual.is_error());
          continue;
        }
        ASSERT_TRUE(actual.is_ok());
        const auto & a = actual.value().points;
        const auto & b = expected.value().points;
        ASSERT_EQ(b.size(), a.size());
        for (size_t j = 0; j < a.size(); ++j) {
          EXPECT_EQ(b[j].pose.x, a[j].pose.x);
          EXPECT_EQ(b[j].pose.y, a[j].pose.y);
        }
      }
    }
    planner->reset();
  }
}

TEST(AStarPlanner, TruncatedMapCannotReusePreviousCells)
{
  auto map = makeCostmap(20, 20, 1., std::vector<unsigned char>(400, 0));
  auto planner = makePlanner(map);
  map.grid->data.resize(3);
  map.data.clear();
  planner->setCostmap(map);
  EXPECT_TRUE(planner->plan({1.5, 1.5, 0}, {18.5, 18.5, 0}).is_error());
}

TEST(AStarPlanner, ReusedMapObservesInPlaceGridEditsAndOrigin)
{
  auto map = makeCostmap(40, 40, 0.1, std::vector<unsigned char>(1600, 0));
  map.data.clear();
  auto planner = makePlanner(map);
  const Pose2D start{1.05, 1.05, 0}, goal{3.05, 1.05, 0};
  planner->setCostmap(map);
  ASSERT_TRUE(planner->plan(start, goal).is_ok());
  map.grid->data[10 * 40 + 10] = 100;
  planner->setCostmap(map);
  EXPECT_TRUE(planner->plan(start, goal).is_error());
  map.grid->data[10 * 40 + 10] = 0;
  planner->setCostmap(map);
  ASSERT_TRUE(planner->plan(start, goal).is_ok());
  map.grid->info.origin.position.x = 10.0;
  planner->setCostmap(map);
  EXPECT_TRUE(planner->plan(start, goal).is_error());
}

TEST(AStarPlanner, RadiusChangesMatchFreshInflationEvenWithoutNewMap)
{
  auto map = makeCostmap(80, 60, 0.05, std::vector<unsigned char>(4800, 0));
  for (int x = 25; x < 55; ++x) {
    map.data[28 * 80 + x] = map.grid->data[28 * 80 + x] = 100;
  }
  const Pose2D start{0.525, 1.525, 0}, goal{3.525, 1.525, 0};
  auto planner = makePlanner(map);
  for (double radius : {0.25, 0.05, 0.0}) {
    auto fresh = makePlanner(map);
    fresh->setInflationRadius(0.45);
    fresh->setRobotRadius(radius);
    fresh->setCostmap(map);
    planner->setInflationRadius(0.45);
    planner->setRobotRadius(radius);
    auto expected = fresh->plan(start, goal);
    auto actual = planner->plan(start, goal);
    ASSERT_TRUE(expected.is_ok());
    ASSERT_TRUE(actual.is_ok());
    const auto & a = actual.value().points;
    const auto & b = expected.value().points;
    ASSERT_EQ(b.size(), a.size());
    for (size_t i = 0; i < a.size(); ++i) {
      EXPECT_EQ(b[i].pose.x, a[i].pose.x);
      EXPECT_EQ(b[i].pose.y, a[i].pose.y);
    }
    planner->setCostmap(map);
  }
  planner->setInflationRadius(0.0);
  planner->setCostmap(map);
  auto straight = planner->plan(start, goal);
  ASSERT_TRUE(straight.is_ok());
  for (const auto & p : straight.value().points) {
    EXPECT_NEAR(p.pose.y, start.y, 0.05);
  }
}

}  // namespace
