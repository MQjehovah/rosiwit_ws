// Copyright (c) 2026. All rights reserved.
// Licensed under the Apache-2.0 license.
//
// PolygonCoveragePlanner 单元测试:
//   * 矩形: 覆盖率 (sweep_width 带状) / 不越界 / 行距
//   * 凹区域 + 矩形孔洞: 不穿障碍 / 覆盖完整
//   * 与朴素 bbox 弓字对比: 路径长度 / 转弯次数
//   * 5L roomA (5.55 x 2.85, 见 src/rosiwit_navigation/tools/regions/reg_roomA.txt)
//   * 可选权重优先级 (脏污/人流)

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <vector>

#include "coverage_planner/polygon_coverage_planner.hpp"

namespace coverage_planner
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

PolygonRegion rectRegion(double x0, double y0, double x1, double y1)
{
  PolygonRegion r;
  r.outer = {Vec2(x0, y0), Vec2(x1, y0), Vec2(x1, y1), Vec2(x0, y1)};
  return r;
}

std::vector<Vec2> rectHole(double x0, double y0, double x1, double y1)
{
  return {Vec2(x0, y0), Vec2(x1, y0), Vec2(x1, y1), Vec2(x0, y1)};
}

double pathLength(const std::vector<Vec2> & path)
{
  double len = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    len += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  }
  return len;
}

int sharpTurns(const std::vector<Vec2> & path, double threshold = kPi / 6.0)
{
  int turns = 0;
  std::vector<double> headings;
  Vec2 prev = path.empty() ? Vec2() : path.front();
  for (size_t i = 1; i < path.size(); ++i) {
    if (std::hypot(path[i].x - prev.x, path[i].y - prev.y) <= 1e-7) {
      continue;
    }
    const double h = std::atan2(path[i].y - prev.y, path[i].x - prev.x);
    if (!headings.empty()) {
      const double dh = std::fabs(
        std::remainder(h - headings.back(), 2.0 * kPi));
      if (dh > threshold) { ++turns; }
    }
    headings.push_back(h);
    prev = path[i];
  }
  return turns;
}

double coverageOf(const PolygonRegion & region, const std::vector<Vec2> & path,
                  double sweep)
{
  double rate = 0.0;
  double strict = 0.0;
  double covered = 0.0;
  double coverable = 0.0;
  PolygonCoveragePlanner::evaluateCoverage(
    region, path, sweep, std::min(0.05, sweep / 10.0), rate, strict, covered,
    coverable);
  return rate;
}

struct Baseline
{
  std::vector<Vec2> path;
  double length = 0.0;
  int turns = 0;
  double coverage = 0.0;
  bool inside = false;
};

// 现网/旧版"bbox 弓字"的离线代理: 沿 x 扫 bbox, 每条 lane 取外多边形内的
// 连续区间, 行间用"停-转 + 直线"连接; 不处理孔洞 (会横穿孔洞)。
Baseline naiveBboxZigzag(
  const PolygonRegion & region, double sweep, double angle_deg = 0.0)
{
  const double a = -angle_deg * kPi / 180.0;
  const double ca = std::cos(a);
  const double sa = std::sin(a);
  auto rot = [&](const Vec2 & p) {
    return Vec2(ca * p.x - sa * p.y, sa * p.x + ca * p.y);
  };
  PolygonRegion r = region;
  for (auto & p : r.outer) { p = rot(p); }
  for (auto & h : r.holes) { for (auto & p : h) { p = rot(p); } }

  double minx = r.outer[0].x;
  double maxx = r.outer[0].x;
  double miny = r.outer[0].y;
  double maxy = r.outer[0].y;
  for (const auto & p : r.outer) {
    minx = std::min(minx, p.x);
    maxx = std::max(maxx, p.x);
    miny = std::min(miny, p.y);
    maxy = std::max(maxy, p.y);
  }
  const int lanes = std::max(1, static_cast<int>(
    std::ceil((maxy - miny) / sweep - 1e-9)));
  const double dy = (maxy - miny) / lanes;

  Baseline out;
  Vec2 cur(minx, miny);
  bool have = false;
  double heading = 0.0;
  auto push = [&](const Vec2 & p, double h) {
    if (!out.path.empty() &&
        std::hypot(p.x - out.path.back().x, p.y - out.path.back().y) <= 1e-7 &&
        std::fabs(std::remainder(h - heading, 2.0 * kPi)) <= 1e-6)
    {
      return;
    }
    out.path.push_back(p);
    heading = h;
    cur = p;
    have = true;
  };
  auto moveTo = [&](const Vec2 & p, double h) {
    if (have) {
      const double d = std::hypot(p.x - cur.x, p.y - cur.y);
      if (d > 1e-7) {
        const double b = std::atan2(p.y - cur.y, p.x - cur.x);
        if (std::fabs(std::remainder(b - heading, 2.0 * kPi)) > kPi / 6.0) {
          push(cur, b);
        }
        const int n = std::max(1, static_cast<int>(std::ceil(d / 0.05)));
        for (int i = 1; i <= n; ++i) {
          const double t = static_cast<double>(i) / n;
          push(Vec2(cur.x + t * (p.x - cur.x), cur.y + t * (p.y - cur.y)), b);
        }
      }
    } else {
      push(p, h);
    }
    if (std::fabs(std::remainder(h - heading, 2.0 * kPi)) > kPi / 6.0) {
      push(cur, h);
    }
  };

  const double sample = std::min(0.02, sweep / 10.0);
  for (int li = 0; li < lanes; ++li) {
    const double y = miny + (li + 0.5) * dy;
    std::vector<std::pair<double, double>> runs;
    bool inside = false;
    double start = 0.0;
    for (double x = minx; x <= maxx + sample; x += sample) {
      const bool ok = (x <= maxx) &&
        PolygonCoveragePlanner::pointInPolygon(r.outer, Vec2(x, y));
      if (ok && !inside) {
        inside = true;
        start = x;
      } else if (!ok && inside) {
        runs.emplace_back(start, std::min(maxx, x - sample));
        inside = false;
      }
    }
    if (inside) { runs.emplace_back(start, maxx); }
    if (runs.empty()) { continue; }
    if (li % 2 == 1) { std::reverse(runs.begin(), runs.end()); }
    for (const auto & run : runs) {
      Vec2 a(run.first, y);
      Vec2 b(run.second, y);
      if (li % 2 == 1) { std::swap(a, b); }
      const double h = std::atan2(b.y - a.y, b.x - a.x);
      moveTo(a, h);
      const double d = std::hypot(b.x - a.x, b.y - a.y);
      const int n = std::max(1, static_cast<int>(std::ceil(d / 0.05)));
      for (int i = 1; i <= n; ++i) {
        const double t = static_cast<double>(i) / n;
        push(Vec2(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)), h);
      }
    }
  }

  // 转回世界坐标
  const double cb = std::cos(-a);
  const double sb = std::sin(-a);
  for (auto & p : out.path) { p = Vec2(cb * p.x - sb * p.y, sb * p.x + cb * p.y); }
  out.length = pathLength(out.path);
  out.turns = sharpTurns(out.path);
  out.coverage = coverageOf(region, out.path, sweep);
  out.inside = PolygonCoveragePlanner::pathInsideRegion(
    region, out.path, 0.02);
  return out;
}

PolygonCoverageConfig baseConfig(double sweep = 0.5)
{
  PolygonCoverageConfig c;
  c.sweep_width = sweep;
  c.resolution = 0.05;
  c.auto_sweep_angle = false;
  c.sweep_angle_deg = 0.0;
  c.verbose = false;
  return c;
}

}  // namespace

// 1) 矩形 + headland: sweep_width 带状覆盖率应为 100%, 路径不越界。
TEST(PolygonCoveragePlanner, RectangleWithHeadlandFullCoverage)
{
  PolygonCoveragePlanner planner;
  auto c = baseConfig(0.5);
  c.headland_laps = 1;
  c.turn_radius = 0.25;

  const auto r = planner.planRectangle(0.0, 0.0, 4.0, 3.0, {}, c);

  EXPECT_TRUE(r.success) << r.error;
  EXPECT_TRUE(r.path_inside_region);
  EXPECT_GE(r.coverage_rate, 0.999);
  EXPECT_GE(r.coverage_rate_strict, 0.99);
  EXPECT_GE(r.headland_loops, 1);
  EXPECT_GE(r.swath_count, 4);
  EXPECT_LT(r.path_length, 35.0);
  EXPECT_GE(r.coverable_area, 11.9);
  EXPECT_LE(r.coverable_area, 12.1);
}

// 2) 同一矩形, 不跑 headland, 纯 boustrophedon: 行距按 sweep_width,
//    6 条 0.5m 行距的行应完整覆盖 3m 高; 路径长度接近理论值。
TEST(PolygonCoveragePlanner, RectangleBoustrophedonSweepSpacing)
{
  PolygonCoveragePlanner planner;
  auto c = baseConfig(0.5);
  c.headland_laps = 0;
  c.path_overlap = 0.0;
  c.turn_radius = 0.0;

  const auto r = planner.planRectangle(0.0, 0.0, 4.0, 3.0, {}, c);

  EXPECT_TRUE(r.success) << r.error;
  EXPECT_TRUE(r.path_inside_region);
  EXPECT_GE(r.coverage_rate, 0.999);
  EXPECT_GE(r.coverage_rate_strict, 0.999);
  EXPECT_EQ(r.swath_count, 6);                 // 3.0m / 0.5m
  EXPECT_GE(r.turn_count, 10);                  // 5 次掉头 × 2 个 90°
  EXPECT_GT(r.path_length, 25.0);
  EXPECT_LT(r.path_length, 32.0);
}

// 3) 凹区域 + 矩形孔洞: 不穿孔洞, 覆盖完整。
TEST(PolygonCoveragePlanner, ConcaveRegionWithRectObstacle)
{
  PolygonCoveragePlanner planner;
  auto c = baseConfig(0.5);
  c.headland_laps = 1;
  c.turn_radius = 0.25;

  const auto hole = rectHole(2.5, 1.5, 3.5, 2.5);
  const auto r = planner.planRectangle(0.0, 0.0, 6.0, 4.0, {hole}, c);

  EXPECT_TRUE(r.success) << r.error;
  EXPECT_TRUE(r.path_inside_region);
  EXPECT_GE(r.coverage_rate, 0.999);
  EXPECT_GE(r.coverage_rate_strict, 0.99);
  EXPECT_GE(r.cell_count, 2);

  // 显式再查一次: 任何路径点/线段采样都不能落到孔洞里。
  for (const auto & p : r.points) {
    EXPECT_FALSE(PolygonCoveragePlanner::pointInPolygon(hole, p))
      << "path point inside obstacle at " << p.x << "," << p.y;
  }
  Vec2 bad;
  PolygonRegion full;
  full.outer = rectRegion(0.0, 0.0, 6.0, 4.0).outer;
  full.holes.push_back(hole);
  EXPECT_TRUE(PolygonCoveragePlanner::pathInsideRegion(
    full, r.points, 0.02, &bad))
    << "bad point " << bad.x << "," << bad.y;
}

// 3b) 凹外轮廓 (L 形, 5L 的 reg_L): 不跑出区域, 覆盖完整。
TEST(PolygonCoveragePlanner, ConcaveLShapeCoverage)
{
  PolygonCoveragePlanner planner;
  auto c = baseConfig(0.5);
  c.headland_laps = 1;
  c.turn_radius = 0.25;
  c.auto_sweep_angle = true;   // L 形沿 y 扫更优 (行数更少)
  PolygonRegion region;
  // src/rosiwit_navigation/tools/regions/reg_L.txt
  region.outer = {
    Vec2(-1.85, -3.20), Vec2(1.40, -3.20), Vec2(1.40, 2.60),
    Vec2(3.70, 2.60), Vec2(3.70, 5.15), Vec2(-1.85, 5.15)};

  const auto r = planner.plan(region, c);
  std::printf(
    "[L-shape] cov=%.4f strict=%.4f len=%.2f turns=%d arcs=%d swaths=%d "
    "cells=%d inside=%d area=%.2f\n",
    r.coverage_rate, r.coverage_rate_strict, r.path_length, r.turn_count,
    r.arc_turn_count, r.swath_count, r.cell_count,
    (int)r.path_inside_region, r.coverable_area);

  EXPECT_TRUE(r.success) << r.error;
  EXPECT_TRUE(r.path_inside_region);
  EXPECT_GE(r.coverage_rate, 0.999);
  EXPECT_GE(r.coverage_rate_strict, 0.99);
  EXPECT_NEAR(r.coverable_area, 33.0, 0.5);
  EXPECT_LT(r.path_length, 80.0);
}

// 4) 与朴素 bbox 弓字对比: 5L roomA 矩形, 同样 0.5m 行距。
//    目标: 急转次数明显下降, 路径长度不显著增加, 覆盖率不下降。
TEST(PolygonCoveragePlanner, CompareWithNaiveZigzagOn5L)
{
  PolygonCoveragePlanner planner;
  // 5L roomA: src/rosiwit_navigation/tools/regions/reg_roomA.txt
  const PolygonRegion region = rectRegion(-1.85, 2.30, 3.70, 5.15);

  auto c = baseConfig(0.5);
  c.headland_laps = 0;
  c.path_overlap = 0.0;
  c.turn_radius = 0.25;
  const auto ours = planner.plan(region, c);

  const auto baseline = naiveBboxZigzag(region, 0.5, 0.0);

  std::printf(
    "[compare 5L] ours len=%.2f turns=%d arcs=%d cov=%.4f | "
    "naive len=%.2f turns=%d cov=%.4f\n",
    ours.path_length, ours.turn_count, ours.arc_turn_count,
    ours.coverage_rate, baseline.length, baseline.turns, baseline.coverage);

  EXPECT_TRUE(ours.success) << ours.error;
  EXPECT_TRUE(ours.path_inside_region);
  EXPECT_GE(ours.coverage_rate, baseline.coverage - 0.005);
  EXPECT_LT(ours.turn_count, baseline.turns);
  EXPECT_LE(ours.path_length, baseline.length * 1.10);
}

// 5) 5L 区域离线指标 (离线对比的固定基准)。
TEST(PolygonCoveragePlanner, FiveLRoomOfflineMetrics)
{
  PolygonCoveragePlanner planner;
  const PolygonRegion region = rectRegion(-1.85, 2.30, 3.70, 5.15);

  auto c = baseConfig(0.5);
  c.headland_laps = 0;
  c.turn_radius = 0.25;
  const auto r = planner.plan(region, c);

  std::printf(
    "[5L roomA] cov=%.4f strict=%.4f len=%.2f turns=%d uturns=%d "
    "arcs=%d swaths=%d loops=%d area=%.2f inside=%d\n",
    r.coverage_rate, r.coverage_rate_strict, r.path_length, r.turn_count,
    r.uturn_count, r.arc_turn_count, r.swath_count, r.headland_loops,
    r.coverable_area, (int)r.path_inside_region);

  EXPECT_TRUE(r.success) << r.error;
  EXPECT_TRUE(r.path_inside_region);
  ASSERT_EQ(r.poses.size(), r.points.size());
  ASSERT_EQ(r.poses.size(), r.headings.size());
  EXPECT_DOUBLE_EQ(r.poses[0].theta, r.headings[0]);
  EXPECT_GE(r.coverage_rate, 0.999);
  EXPECT_GE(r.coverage_rate_strict, 0.99);
  EXPECT_EQ(r.swath_count, 6);          // 2.85m / 0.5m
  EXPECT_EQ(r.arc_turn_count, 5);       // 6 行 -> 5 次掉头
  EXPECT_LE(r.turn_count, 2);
  EXPECT_GT(r.path_length, 35.0);
  EXPECT_LT(r.path_length, 38.0);
  EXPECT_NEAR(r.coverable_area, 5.55 * 2.85, 0.15);
}

// 6) 可选权重: 高权重行先扫, 覆盖率不受影响。
TEST(PolygonCoveragePlanner, WeightedPriorityCoversHotLaneFirst)
{
  PolygonCoveragePlanner planner;
  auto c = baseConfig(0.5);
  c.headland_laps = 0;
  c.turn_radius = 0.25;
  c.weighted_priority = true;
  c.priorities.push_back(
    WeightedZone{rectHole(0.0, 0.0, 8.0, 0.75), 5.0});

  const auto r = planner.planRectangle(0.0, 0.0, 8.0, 4.0, {}, c);
  ASSERT_TRUE(r.success) << r.error;
  EXPECT_GE(r.coverage_rate, 0.999);

  size_t hot_idx = r.points.size();
  size_t cold_idx = r.points.size();
  for (size_t i = 0; i < r.points.size(); ++i) {
    if (hot_idx == r.points.size() && r.points[i].y < 0.75) { hot_idx = i; }
    if (cold_idx == r.points.size() && r.points[i].y > 3.25) { cold_idx = i; }
  }
  ASSERT_LT(hot_idx, r.points.size());
  ASSERT_LT(cold_idx, r.points.size());
  EXPECT_LT(hot_idx, cold_idx);
}

}  // namespace coverage_planner
