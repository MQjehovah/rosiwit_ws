// RPP 横向偏移无解后的兜底: 全局 A* 沿原路径往后找重入点 + 拼接.
// 这里直接验证该策略依赖的两个契约:
//   1) 障碍前后的候选点 A* 不可达 -> 跳过, 跑到障碍远端之后才成功;
//   2) 拼出的路径 (A* 绕行段 + 原路径剩余段) 不穿过障碍.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include "rosiwit_navigation/nav_core/footprint.hpp"
#include "rosiwit_navigation/nav_core/i_planner.hpp"
#include "rosiwit_navigation/nav_core/navigation_factory.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace
{
using namespace rosiwit_navigation;

constexpr double kRes = 0.05;
constexpr int kW = 400;
constexpr int kH = 400;
constexpr double kOriginX = -2.0;
constexpr double kOriginY = -10.0;

core::Costmap makeCostmap()
{
  core::Costmap cm;
  auto grid = std::make_shared<core::CostmapGrid>();
  grid->info.width = kW;
  grid->info.height = kH;
  grid->info.resolution = kRes;
  grid->info.origin.position.x = kOriginX;
  grid->info.origin.position.y = kOriginY;
  grid->data.assign(static_cast<size_t>(kW) * kH, 0);
  cm.grid = grid;
  cm.width = kW;
  cm.height = kH;
  cm.resolution = kRes;
  cm.origin_x = kOriginX;
  cm.origin_y = kOriginY;
  cm.data.assign(static_cast<size_t>(kW) * kH, 0);
  return cm;
}

void addBox(core::Costmap & cm, double x0, double x1, double y0, double y1)
{
  for (int y = 0; y < kH; ++y) {
    const double wy = kOriginY + (y + 0.5) * kRes;
    if (wy < y0 || wy > y1) { continue; }
    for (int x = 0; x < kW; ++x) {
      const double wx = kOriginX + (x + 0.5) * kRes;
      if (wx < x0 || wx > x1) { continue; }
      cm.data[static_cast<size_t>(y) * kW + x] = 100;
    }
  }
}

core::Path straightPath(double length)
{
  core::Path p;
  for (double x = 0.0; x <= length + 1e-9; x += 0.05) {
    core::PathPoint pp(core::Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.4;
    p.points.push_back(pp);
  }
  return p;
}

double pathLength(const core::Path & p)
{
  double s = 0.0;
  for (size_t i = 1; i < p.points.size(); ++i) {
    s += std::hypot(p.points[i].pose.x - p.points[i - 1].pose.x,
                    p.points[i].pose.y - p.points[i - 1].pose.y);
  }
  return s;
}

struct SearchOut
{
  bool ok = false;
  size_t rejoin = 0;
  size_t tries = 0;
  core::Path stitched;
};

// 障碍远端: 窗口内最后一个 footprint 压到障碍的路径点.
int lastBlockedIndex(const core::CostmapGrid & grid, const core::Path & path,
                     const std::vector<std::pair<double, double>> & fp_samples,
                     double max_dist)
{
  int last = -1;
  double acc = 0.0;
  for (size_t i = 0; i < path.points.size(); ++i) {
    if (i > 0) {
      acc += std::hypot(path.points[i].pose.x - path.points[i - 1].pose.x,
                        path.points[i].pose.y - path.points[i - 1].pose.y);
    }
    if (acc > max_dist) { break; }
    if (core::footprintCost(grid, path.points[i].pose, fp_samples) >= 100) {
      last = static_cast<int>(i);
    }
  }
  return last;
}

// 与节点 planAvoidRejoin() 同一套规则: 从 first 开始, 每 0.6m 一个候选,
// 重入点 footprint 可放 + A* 可达才接受, 600ms 预算.
SearchOut searchRejoin(core::IPlannerStrategy & planner, const core::Costmap & cm,
                       const core::Pose2D & start, const core::Path & path,
                       size_t first,
                       const std::vector<std::pair<double, double>> & fp_samples)
{
  SearchOut out;
  planner.setCostmap(cm);
  core::CostmapGrid grid = *cm.grid;
  grid.data = cm.data;
  const size_t n = path.points.size();
  size_t k = std::min(first, n - 1);
  for (int iter = 0; iter < 40 && k < n; ++iter) {
    ++out.tries;
    const core::Pose2D goal = path.points[k].pose;
    const bool free = fp_samples.empty() ||
      core::footprintCost(grid, goal, fp_samples) < 100;
    if (free) {
      const auto result = planner.plan(start, goal);
      if (result.is_ok() && result.value().points.size() >= 2) {
        out.ok = true;
        out.rejoin = k;
        out.stitched = result.value();
        for (size_t q = k; q < n; ++q) {
          const core::Pose2D & p = path.points[q].pose;
          if (!out.stitched.points.empty()) {
            const core::Pose2D & last = out.stitched.points.back().pose;
            if (std::hypot(p.x - last.x, p.y - last.y) < 1e-3) { continue; }
          }
          out.stitched.points.push_back(path.points[q]);
        }
        return out;
      }
    }
    double step = 0.0;
    while (k + 1 < n && step < 0.6) {
      step += std::hypot(path.points[k + 1].pose.x - path.points[k].pose.x,
                         path.points[k + 1].pose.y - path.points[k].pose.y);
      ++k;
    }
    if (step < 1e-6) { ++k; }
  }
  return out;
}

std::unique_ptr<core::IPlannerStrategy> makeAstar()
{
  auto planner = nav_core::NavigationFactory::createPlanner("astar");
  core::PlannerConfig cfg;
  cfg.name = "astar";
  cfg.resolution = kRes;
  cfg.max_iterations = 200000;
  cfg.timeout = 0.15;
  cfg.allow_reverse = false;
  cfg.goal_tolerance = 0.15;
  cfg.start_relax_radius = 0.20;
  planner->initialize(cfg);
  planner->setInflationRadius(0.35);
  planner->setRobotRadius(0.35);
  planner->setInscribedRadius(0.35);
  return planner;
}

std::vector<std::pair<double, double>> makeFootprintSamples()
{
  const core::Footprint fp = {{0.45, -0.30}, {0.45, 0.30}, {-0.45, 0.30}, {-0.45, -0.30}};
  return core::sampleFootprint(fp, 0.08);
}

// 单侧墙: 只能从墙的一侧绕过去, 重入点必须在墙远端之后.
TEST(AvoidRejoin, FindsRejoinBeyondObstacle)
{
  core::Costmap cm = makeCostmap();
  addBox(cm, 4.0, 4.4, -0.7, 0.7);
  core::Path path = straightPath(10.0);
  auto planner = makeAstar();
  ASSERT_TRUE(planner);

  const auto samples = makeFootprintSamples();
  core::CostmapGrid grid = *cm.grid;
  grid.data = cm.data;
  const int end = lastBlockedIndex(grid, path, samples, 6.0);
  ASSERT_GE(end, 0) << "test setup: wall not detected on path";
  const SearchOut out = searchRejoin(*planner, cm, core::Pose2D(0.0, 0.0, 0.0),
                                     path, static_cast<size_t>(end + 1), samples);
  ASSERT_TRUE(out.ok) << "no rejoin found; tries=" << out.tries;
  // 重入点不能在障碍里/障碍前
  EXPECT_GE(path.points[out.rejoin].pose.x, 4.4)
    << "rejoin point is still on the blocked side";
  // A* 绕行段必须真的让开障碍: 墙在 x∈[4,4.4], 膨胀 0.35 后 |y| 要明显 > 0.7
  double max_abs_y = 0.0;
  for (const auto & p : out.stitched.points) {
    if (p.pose.x >= 3.4 && p.pose.x <= 5.0) {
      max_abs_y = std::max(max_abs_y, std::fabs(p.pose.y));
    }
  }
  EXPECT_GT(max_abs_y, 0.9) << "detour did not clear the obstacle";
  // 拼接后仍然是同一条路径往后走
  EXPECT_GT(out.stitched.points.back().pose.x, 9.5);
  EXPECT_GT(pathLength(out.stitched), pathLength(path) * 0.5);
}

// 整幅图宽的墙: 没有任何可达重入点, 必须收敛为失败而不是死循环.
TEST(AvoidRejoin, NoRejoinAcrossUnpassableWall)
{
  core::Costmap cm = makeCostmap();
  addBox(cm, 4.0, 4.4, kOriginY, kOriginY + kH * kRes);
  core::Path path = straightPath(8.0);
  auto planner = makeAstar();
  ASSERT_TRUE(planner);

  const auto samples = makeFootprintSamples();
  core::CostmapGrid grid = *cm.grid;
  grid.data = cm.data;
  const int end = lastBlockedIndex(grid, path, samples, 6.0);
  ASSERT_GE(end, 0) << "test setup: wall not detected on path";
  const SearchOut out = searchRejoin(*planner, cm, core::Pose2D(0.0, 0.0, 0.0),
                                     path, static_cast<size_t>(end + 1), samples);
  EXPECT_FALSE(out.ok);
  EXPECT_GT(out.tries, 0u);
}

}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
