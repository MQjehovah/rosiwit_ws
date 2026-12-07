// ============================================================================
// polygon_coverage_dump — 离线覆盖规划工具 (ROS 无关)
//
// 用法:
//   polygon_coverage_dump <outer.txt> <out.csv> [sweep=0.5] [headland=0]
//                         [turn_radius=0] [hole1.txt ...]
//
// outer.txt / hole*.txt: 每行 "x,y" (米), 任意凸/凹多边形。
// out.csv: x,y,theta; 位置连续相同的两行 = 在该点原地转到后一个朝向。
//
// 例 (5L roomA):
//   ./polygon_coverage_dump \
//     src/rosiwit_navigation/tools/regions/reg_roomA.txt /tmp/5l.csv 0.5 0 0.25
// ============================================================================
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "coverage_planner/polygon_coverage_planner.hpp"

using coverage_planner::PolygonCoverageConfig;
using coverage_planner::PolygonCoveragePlanner;
using coverage_planner::PolygonRegion;
using coverage_planner::Vec2;

namespace
{

bool loadPolygon(const std::string & path, std::vector<Vec2> & poly)
{
  std::ifstream f(path);
  if (!f) {
    std::cerr << "cannot open " << path << "\n";
    return false;
  }
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') { continue; }
    Vec2 p;
    if (std::sscanf(line.c_str(), "%lf,%lf", &p.x, &p.y) == 2) {
      poly.push_back(p);
    }
  }
  return poly.size() >= 3;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::printf(
      "usage: %s <outer.txt> <out.csv> [sweep=0.5] [headland=0] "
      "[turn_radius=0] [hole1.txt ...]\n", argv[0]);
    return 2;
  }

  PolygonRegion region;
  if (!loadPolygon(argv[1], region.outer)) { return 2; }

  const double sweep = (argc > 3) ? std::atof(argv[3]) : 0.5;
  const double headland = (argc > 4) ? std::atof(argv[4]) : 0.0;
  const double turn_radius = (argc > 5) ? std::atof(argv[5]) : 0.0;
  for (int i = 6; i < argc; ++i) {
    std::vector<Vec2> hole;
    if (!loadPolygon(argv[i], hole)) { return 2; }
    region.holes.push_back(std::move(hole));
  }

  PolygonCoverageConfig config;
  config.sweep_width = sweep;
  config.headland_width = headland;
  config.turn_radius = turn_radius;

  PolygonCoveragePlanner planner;
  const auto result = planner.plan(region, config);

  std::printf(
    "success=%d coverage=%.4f strict=%.4f path_length=%.2f turns=%d "
    "uturns=%d arcs=%d swaths=%d cells=%d loops=%d area=%.2f "
    "planning_ms=%.1f angle=%.1f inside=%d\n",
    static_cast<int>(result.success), result.coverage_rate,
    result.coverage_rate_strict, result.path_length, result.turn_count,
    result.uturn_count, result.arc_turn_count, result.swath_count,
    result.cell_count, result.headland_loops, result.coverable_area,
    result.planning_time_ms, result.sweep_angle_deg,
    static_cast<int>(result.path_inside_region));
  if (!result.success) {
    std::cerr << "error: " << result.error << "\n";
    return 1;
  }

  std::ofstream out(argv[2]);
  if (!out) {
    std::cerr << "cannot write " << argv[2] << "\n";
    return 2;
  }
  out << "x,y,theta\n";
  out.setf(std::ios::fixed);
  out.precision(4);
  for (size_t i = 0; i < result.points.size(); ++i) {
    out << result.points[i].x << "," << result.points[i].y << ","
        << result.headings[i] << "\n";
  }
  return 0;
}
