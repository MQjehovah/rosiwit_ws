// Copyright (c) 2026. All rights reserved.
// Licensed under the Apache-2.0 license.
//
// PolygonCoveragePlanner 实现。见 polygon_coverage_planner.hpp 的设计说明。

#include "coverage_planner/polygon_coverage_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <queue>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace coverage_planner
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kEps = 1e-9;

double clampd(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

double distance(const Vec2 & a, const Vec2 & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

Vec2 lerp(const Vec2 & a, const Vec2 & b, double t)
{
  return Vec2(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
}

double normAngle(double a)
{
  return std::remainder(a, 2.0 * kPi);
}

double angleDiff(double a, double b)
{
  return normAngle(a - b);
}

Vec2 rotate(const Vec2 & p, double c, double s)
{
  return Vec2(c * p.x - s * p.y, s * p.x + c * p.y);
}

double signedPolygonArea(const std::vector<Vec2> & poly)
{
  if (poly.size() < 3) { return 0.0; }
  double area = 0.0;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    area += poly[j].x * poly[i].y - poly[i].x * poly[j].y;
  }
  return 0.5 * area;
}

bool pointOnSegment(const Vec2 & p, const Vec2 & a, const Vec2 & b, double eps = 1e-9)
{
  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double len2 = vx * vx + vy * vy;
  if (len2 <= eps) { return distance(p, a) <= eps; }
  const double cross = vx * (p.y - a.y) - vy * (p.x - a.x);
  if (std::fabs(cross) > eps * (1.0 + std::sqrt(len2))) { return false; }
  const double dot = (p.x - a.x) * vx + (p.y - a.y) * vy;
  return dot >= -eps && dot <= len2 + eps;
}

bool pointInRegion(const PolygonRegion & region, const Vec2 & p)
{
  if (!PolygonCoveragePlanner::pointInPolygon(region.outer, p)) { return false; }
  for (const auto & hole : region.holes) {
    if (PolygonCoveragePlanner::pointInPolygon(hole, p)) { return false; }
  }
  return true;
}

bool segmentInsideRegion(
  const PolygonRegion & region, const Vec2 & a, const Vec2 & b, double step)
{
  const double len = distance(a, b);
  if (len <= kEps) { return pointInRegion(region, a); }
  const double h = std::max(1e-3, step);
  const int n = std::max(1, static_cast<int>(std::ceil(len / h)));
  for (int i = 0; i <= n; ++i) {
    if (!pointInRegion(region, lerp(a, b, static_cast<double>(i) / n))) {
      return false;
    }
  }
  return true;
}

double polygonCentroidX(const std::vector<Vec2> & poly)
{
  if (poly.empty()) { return 0.0; }
  double x = 0.0;
  for (const auto & p : poly) { x += p.x; }
  return x / static_cast<double>(poly.size());
}

double polygonCentroidY(const std::vector<Vec2> & poly)
{
  if (poly.empty()) { return 0.0; }
  double y = 0.0;
  for (const auto & p : poly) { y += p.y; }
  return y / static_cast<double>(poly.size());
}

void bboxOfRegion(const PolygonRegion & region, double & minx, double & miny,
                  double & maxx, double & maxy)
{
  minx = miny = std::numeric_limits<double>::max();
  maxx = maxy = -std::numeric_limits<double>::max();
  auto add = [&](const std::vector<Vec2> & poly) {
    for (const auto & p : poly) {
      minx = std::min(minx, p.x);
      miny = std::min(miny, p.y);
      maxx = std::max(maxx, p.x);
      maxy = std::max(maxy, p.y);
    }
  };
  add(region.outer);
  for (const auto & hole : region.holes) { add(hole); }
  if (!(maxx > minx) || !(maxy > miny)) {
    minx = miny = -1.0;
    maxx = maxy = 1.0;
  }
}

// ---------------------------------------------------------------------------
// 栅格
// ---------------------------------------------------------------------------

struct Grid
{
  int w = 0;
  int h = 0;
  double res = 0.05;
  double ox = 0.0;
  double oy = 0.0;
  cv::Mat valid;       // CV_8U: 255 = 区域内, 0 = 区域外/孔洞
  cv::Mat clearance;    // CV_32F: 到最近无效格的近似距离 (m)

  bool inside(int x, int y) const
  {
    return x >= 0 && y >= 0 && x < w && y < h;
  }

  int index(int x, int y) const { return y * w + x; }

  Vec2 center(int x, int y) const
  {
    return Vec2(ox + (x + 0.5) * res, oy + (y + 0.5) * res);
  }

  bool worldToCell(const Vec2 & p, int & x, int & y) const
  {
    if (res <= kEps) { return false; }
    x = static_cast<int>(std::floor((p.x - ox) / res));
    y = static_cast<int>(std::floor((p.y - oy) / res));
    return inside(x, y);
  }

  bool validCell(int x, int y) const
  {
    return inside(x, y) && valid.at<uchar>(y, x) != 0;
  }

  float clearanceAt(int x, int y) const
  {
    return clearance.at<float>(y, x);
  }
};

bool rasterizeRegion(const PolygonRegion & region, double res, double pad,
                     int & w, int & h, double & ox, double & oy, cv::Mat & valid,
                     std::string & error)
{
  double minx = 0.0, miny = 0.0, maxx = 0.0, maxy = 0.0;
  bboxOfRegion(region, minx, miny, maxx, maxy);
  ox = minx - pad;
  oy = miny - pad;
  w = static_cast<int>(std::ceil((maxx + pad - ox) / res));
  h = static_cast<int>(std::ceil((maxy + pad - oy) / res));
  if (w < 3 || h < 3) {
    error = "region is too small for the requested resolution";
    return false;
  }
  const size_t cells = static_cast<size_t>(w) * static_cast<size_t>(h);
  if (cells > 40u * 1000u * 1000u) {
    error = "raster grid too large; increase resolution";
    return false;
  }

  valid = cv::Mat::zeros(h, w, CV_8U);
  auto toPixels = [&](const std::vector<Vec2> & poly) {
    std::vector<cv::Point> pts;
    pts.reserve(poly.size());
    for (const auto & p : poly) {
      pts.emplace_back(
        static_cast<int>(std::lround((p.x - ox) / res - 0.5)),
        static_cast<int>(std::lround((p.y - oy) / res - 0.5)));
    }
    return pts;
  };

  std::vector<std::vector<cv::Point>> outer_polys;
  outer_polys.push_back(toPixels(region.outer));
  cv::fillPoly(valid, outer_polys, cv::Scalar(255));

  for (const auto & hole : region.holes) {
    if (hole.size() < 3) { continue; }
    std::vector<std::vector<cv::Point>> hole_polys;
    hole_polys.push_back(toPixels(hole));
    cv::fillPoly(valid, hole_polys, cv::Scalar(0));
  }

  // fillPoly 会把边界像素也算进去, 其中一些像素中心其实在区域外。
  // 用多边形精确判断再裁一次, 否则路径端点会落在边界外半个栅格,
  // 表现为"路径不越界"检查失败 (例如 x=-0.025 的端点)。
  for (int y = 0; y < h; ++y) {
    uchar * row = valid.ptr<uchar>(y);
    for (int x = 0; x < w; ++x) {
      if (row[x] == 0) { continue; }
      const Vec2 c(ox + (x + 0.5) * res, oy + (y + 0.5) * res);
      if (!pointInRegion(region, c)) { row[x] = 0; }
    }
  }
  return true;
}

bool buildGrid(
  const PolygonRegion & region, double res, double sweep, Grid & grid,
  std::string & error)
{
  const double pad = std::max(1.0, 2.0 * sweep + 4.0 * res);
  if (!rasterizeRegion(
      region, res, pad, grid.w, grid.h, grid.ox, grid.oy, grid.valid, error))
  {
    return false;
  }
  grid.res = res;

  cv::Mat dist;
  cv::distanceTransform(grid.valid, dist, CV_DIST_L2, 5);
  grid.clearance = cv::Mat(grid.h, grid.w, CV_32F);
  for (int y = 0; y < grid.h; ++y) {
    const float * src = dist.ptr<float>(y);
    float * dst = grid.clearance.ptr<float>(y);
    for (int x = 0; x < grid.w; ++x) {
      // 栅格中心到边的距离约等于 (像素距离 - 0.5) * res。
      dst[x] = std::max(0.0f, (src[x] - 0.5f) * static_cast<float>(res));
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// 轮廓 / headland
// ---------------------------------------------------------------------------

std::vector<Vec2> resampleClosed(const std::vector<Vec2> & poly, double step)
{
  std::vector<Vec2> p;
  p.reserve(poly.size());
  for (const auto & v : poly) {
    if (p.empty() || distance(v, p.back()) > 1e-9) { p.push_back(v); }
  }
  if (p.size() > 1 && distance(p.front(), p.back()) < 1e-9) { p.pop_back(); }
  if (p.size() < 3) { return {}; }

  const size_t n = p.size();
  std::vector<double> cum(n + 1, 0.0);
  for (size_t i = 0; i < n; ++i) {
    cum[i + 1] = cum[i] + distance(p[i], p[(i + 1) % n]);
  }
  const double perimeter = cum[n];
  if (perimeter < 2.0 * step) { return {}; }

  const int samples = std::max(8, static_cast<int>(std::ceil(perimeter / step)));
  std::vector<Vec2> out;
  out.reserve(static_cast<size_t>(samples) + 1);
  size_t seg = 0;
  for (int k = 0; k < samples; ++k) {
    const double s = perimeter * static_cast<double>(k) / samples;
    while (seg + 1 < n && cum[seg + 1] < s) { ++seg; }
    const double seg_len = cum[seg + 1] - cum[seg];
    const double t = (seg_len > kEps) ? (s - cum[seg]) / seg_len : 0.0;
    const Vec2 & a = p[seg];
    const Vec2 & b = p[(seg + 1) % n];
    out.push_back(lerp(a, b, clampd(t, 0.0, 1.0)));
  }
  out.push_back(out.front());
  return out;
}

std::vector<std::vector<Vec2>> extractHeadlandLoops(
  const Grid & grid, double offset, double step)
{
  std::vector<std::vector<Vec2>> loops;
  if (offset <= 0.0) { return loops; }

  cv::Mat ge, inside, mask;
  cv::compare(grid.clearance, offset, ge, cv::CMP_GE);
  cv::compare(grid.valid, 0, inside, cv::CMP_GT);
  cv::bitwise_and(ge, inside, mask);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(
    mask.clone(), contours, cv::RETR_LIST, cv::CHAIN_APPROX_NONE);

  const double approx_eps = std::max(1.0, 0.02 / std::max(grid.res, 1e-3));
  for (const auto & contour : contours) {
    if (contour.size() < 8) { continue; }
    const double perimeter_px = cv::arcLength(contour, true);
    if (perimeter_px < std::max(8.0, 2.0 * step / std::max(grid.res, 1e-3))) {
      continue;
    }
    std::vector<cv::Point> approx;
    cv::approxPolyDP(contour, approx, approx_eps, true);
    std::vector<Vec2> poly;
    poly.reserve(approx.size());
    for (const auto & pt : approx) {
      poly.push_back(grid.center(pt.x, pt.y));
    }
    auto closed = resampleClosed(poly, step);
    if (closed.size() >= 4) { loops.push_back(std::move(closed)); }
  }
  return loops;
}

// ---------------------------------------------------------------------------
// x-monotone 单元分解 (Choset / boustrophedon)
// ---------------------------------------------------------------------------

struct Interval
{
  int lo = 0;
  int hi = -1;
  int width() const { return hi - lo + 1; }
};

struct DecompCell
{
  int x0 = 0;
  std::vector<Interval> iv;   // 与 x0..x0+iv.size()-1 对齐
};

std::vector<DecompCell> decomposeInterior(
  const Grid & grid, const cv::Mat & interior, double doorway_width)
{
  std::vector<DecompCell> cells;
  std::vector<Interval> prev;
  std::vector<int> prev_owner;

  const int doorway_cells = (doorway_width > 0.0)
    ? std::max(1, static_cast<int>(std::lround(doorway_width / grid.res)))
    : 0;

  for (int x = 0; x < grid.w; ++x) {
    std::vector<Interval> cur;
    int run = -1;
    for (int y = 0; y < grid.h; ++y) {
      const bool ok = interior.at<uchar>(y, x) != 0;
      if (ok && run < 0) { run = y; }
      if (!ok && run >= 0) {
        cur.push_back(Interval{run, y - 1});
        run = -1;
      }
    }
    if (run >= 0) { cur.push_back(Interval{run, grid.h - 1}); }

    std::vector<int> cur_owner(cur.size(), -1);
    std::vector<int> cur_hits(cur.size(), 0);
    std::vector<int> prev_hits(prev.size(), 0);
    std::vector<int> pair_prev(cur.size(), -1);
    for (size_t ci = 0; ci < cur.size(); ++ci) {
      for (size_t pi = 0; pi < prev.size(); ++pi) {
        if (cur[ci].lo <= prev[pi].hi && prev[pi].lo <= cur[ci].hi) {
          ++cur_hits[ci];
          ++prev_hits[pi];
          pair_prev[ci] = static_cast<int>(pi);
        }
      }
    }

    for (size_t ci = 0; ci < cur.size(); ++ci) {
      const int pi = pair_prev[ci];
      bool cont = (pi >= 0) && (cur_hits[ci] == 1) &&
        (prev_hits[static_cast<size_t>(pi)] == 1) &&
        (prev_owner[static_cast<size_t>(pi)] >= 0);
      // 门洞: 这一片可通行宽度很窄 -> 在门洞处切单元, 让两侧房间各自成单元。
      if (cont && doorway_cells > 0 && cur[ci].width() <= doorway_cells) {
        cont = false;
      }
      int id = -1;
      if (cont) {
        id = prev_owner[static_cast<size_t>(pi)];
        cells[static_cast<size_t>(id)].iv.push_back(cur[ci]);
      } else {
        DecompCell cell;
        cell.x0 = x;
        cell.iv.push_back(cur[ci]);
        cells.push_back(cell);
        id = static_cast<int>(cells.size()) - 1;
      }
      cur_owner[ci] = id;
    }
    prev = cur;
    prev_owner = cur_owner;
  }
  return cells;
}

// ---------------------------------------------------------------------------
// 行 / 单元路径
// ---------------------------------------------------------------------------

struct Swath
{
  Vec2 a;
  Vec2 b;
  double weight = 1.0;
};

struct Lane
{
  int y = 0;
  std::vector<Swath> runs;
  double weight = 1.0;
};

struct CellPlan
{
  std::vector<Lane> lanes;
  std::vector<Swath> strokes;
  double weight = 1.0;
  Vec2 centroid;
  int area_cells = 0;
};

double sampleWeight(
  const Vec2 & p, const std::vector<WeightedZone> & zones, double base)
{
  double w = base;
  for (const auto & z : zones) {
    if (z.polygon.size() >= 3 && z.weight > w &&
        PolygonCoveragePlanner::pointInPolygon(z.polygon, p))
    {
      w = z.weight;
    }
  }
  return w;
}

std::vector<CellPlan> buildCellPlans(
  const std::vector<DecompCell> & cells, const Grid & grid,
  const PolygonCoverageConfig & config, double lane_spacing,
  double end_margin)
{
  std::vector<CellPlan> plans;
  plans.reserve(cells.size());

  const double res = grid.res;
  const int end_margin_cells = std::max(
    0, static_cast<int>(std::lround(end_margin / res)));

  for (const auto & cell : cells) {
    if (cell.iv.empty()) { continue; }
    int ymin = std::numeric_limits<int>::max();
    int ymax = std::numeric_limits<int>::min();
    for (const auto & iv : cell.iv) {
      ymin = std::min(ymin, iv.lo);
      ymax = std::max(ymax, iv.hi);
    }
    if (ymax < ymin) { continue; }
    const int height = ymax - ymin + 1;
    const double height_m = static_cast<double>(height) * res;
    const int lane_count = std::max(
      1, static_cast<int>(std::ceil(height_m / lane_spacing - 1e-9)));
    const double dy = static_cast<double>(height) / lane_count;

    CellPlan plan;
    plan.centroid = Vec2(0.0, 0.0);
    int centroid_n = 0;
    plan.area_cells = 0;
    for (const auto & iv : cell.iv) { plan.area_cells += iv.width(); }

    for (int li = 0; li < lane_count; ++li) {
      int y = ymin + static_cast<int>(std::lround((li + 0.5) * dy));
      y = std::max(ymin, std::min(ymax, y));

      Lane lane;
      lane.y = y;
      int run_start = -1;
      const int x0 = cell.x0;
      const int x1 = cell.x0 + static_cast<int>(cell.iv.size()) - 1;
      for (int x = x0; x <= x1 + 1; ++x) {
        bool ok = false;
        if (x <= x1) {
          const Interval & iv = cell.iv[static_cast<size_t>(x - x0)];
          ok = (y >= iv.lo && y <= iv.hi);
        }
        if (ok && run_start < 0) { run_start = x; }
        if (!ok && run_start >= 0) {
          int a = run_start;
          int b = x - 1;
          // 行端留给半圆弧的余量; 圆盘半径 >= 余量, 不吃覆盖。
          if (end_margin_cells > 0 && (b - a + 1) > 2 * end_margin_cells + 1) {
            a += end_margin_cells;
            b -= end_margin_cells;
          }
          Swath sw;
          sw.a = grid.center(a, y);
          sw.b = grid.center(b, y);
          const Vec2 mid = lerp(sw.a, sw.b, 0.5);
          sw.weight = std::max(
            sampleWeight(sw.a, config.priorities, 1.0),
            std::max(sampleWeight(mid, config.priorities, 1.0),
                     sampleWeight(sw.b, config.priorities, 1.0)));
          lane.weight = std::max(lane.weight, sw.weight);
          lane.runs.push_back(sw);
          plan.centroid.x += mid.x;
          plan.centroid.y += mid.y;
          ++centroid_n;
          run_start = -1;
        }
      }
      if (!lane.runs.empty()) { plan.lanes.push_back(lane); }
    }

    if (centroid_n > 0) {
      plan.centroid.x /= centroid_n;
      plan.centroid.y /= centroid_n;
    }
    for (const auto & lane : plan.lanes) {
      plan.weight = std::max(plan.weight, lane.weight);
    }

    // 权重优先: 高权重行提前 (仍按索引交替方向, 避免整段倒退)。
    if (config.weighted_priority && !config.priorities.empty()) {
      std::stable_sort(
        plan.lanes.begin(), plan.lanes.end(),
        [](const Lane & a, const Lane & b) { return a.weight > b.weight; });
    }

    for (size_t li = 0; li < plan.lanes.size(); ++li) {
      Lane & lane = plan.lanes[li];
      std::sort(
        lane.runs.begin(), lane.runs.end(),
        [](const Swath & a, const Swath & b) { return a.a.x < b.a.x; });
      const bool forward = (li % 2 == 0);
      if (forward) {
        for (const auto & sw : lane.runs) { plan.strokes.push_back(sw); }
      } else {
        for (auto it = lane.runs.rbegin(); it != lane.runs.rend(); ++it) {
          Swath sw = *it;
          std::swap(sw.a, sw.b);
          plan.strokes.push_back(sw);
        }
      }
    }
    if (!plan.strokes.empty()) { plans.push_back(std::move(plan)); }
  }
  return plans;
}

// ---------------------------------------------------------------------------
// BFS 连接
// ---------------------------------------------------------------------------

bool nearestPassableCell(
  const Grid & grid, const cv::Mat & passable, const Vec2 & p,
  int & out_x, int & out_y)
{
  int x = 0;
  int y = 0;
  if (grid.worldToCell(p, x, y) && passable.at<uchar>(y, x) != 0) {
    out_x = x;
    out_y = y;
    return true;
  }
  double best = std::numeric_limits<double>::max();
  int bx = -1;
  int by = -1;
  for (int yy = 0; yy < grid.h; ++yy) {
    for (int xx = 0; xx < grid.w; ++xx) {
      if (passable.at<uchar>(yy, xx) == 0) { continue; }
      const double d = distance(p, grid.center(xx, yy));
      if (d < best) {
        best = d;
        bx = xx;
        by = yy;
      }
    }
  }
  if (bx < 0) { return false; }
  out_x = bx;
  out_y = by;
  return true;
}

bool bfsConnection(
  const Grid & grid, const cv::Mat & passable, const PolygonRegion & region,
  const Vec2 & a, const Vec2 & b, double res, std::vector<Vec2> & out)
{
  int sx = 0;
  int sy = 0;
  int gx = 0;
  int gy = 0;
  if (!nearestPassableCell(grid, passable, a, sx, sy) ||
      !nearestPassableCell(grid, passable, b, gx, gy))
  {
    return false;
  }
  if (sx == gx && sy == gy) {
    out = {a, b};
    return true;
  }

  const size_t n = static_cast<size_t>(grid.w) * grid.h;
  std::vector<int> parent(n, -1);
  std::queue<int> queue;
  const int start = grid.index(sx, sy);
  const int goal = grid.index(gx, gy);
  parent[start] = start;
  queue.push(start);
  const int dx[4] = {-1, 1, 0, 0};
  const int dy[4] = {0, 0, -1, 1};
  bool found = false;
  while (!queue.empty() && !found) {
    const int cur = queue.front();
    queue.pop();
    const int cx = cur % grid.w;
    const int cy = cur / grid.w;
    for (int k = 0; k < 4; ++k) {
      const int nx = cx + dx[k];
      const int ny = cy + dy[k];
      if (!grid.inside(nx, ny)) { continue; }
      const int ni = grid.index(nx, ny);
      if (parent[ni] >= 0) { continue; }
      if (passable.at<uchar>(ny, nx) == 0) { continue; }
      parent[ni] = cur;
      if (ni == goal) {
        found = true;
        break;
      }
      queue.push(ni);
    }
  }
  if (!found) { return false; }

  std::vector<Vec2> raw;
  for (int c = goal; c != start; c = parent[c]) {
    raw.push_back(grid.center(c % grid.w, c / grid.w));
  }
  raw.push_back(grid.center(sx, sy));
  std::reverse(raw.begin(), raw.end());
  raw.front() = a;
  raw.back() = b;

  // 视线捷径: 只保留能直连的折点。
  out.clear();
  out.push_back(raw.front());
  size_t i = 0;
  while (i + 1 < raw.size()) {
    size_t j = raw.size() - 1;
    while (j > i + 1) {
      if (segmentInsideRegion(region, raw[i], raw[j], 0.5 * res)) { break; }
      --j;
    }
    if (j <= i + 1) { j = i + 1; }
    out.push_back(raw[j]);
    i = j;
  }
  return out.size() >= 2;
}

// ---------------------------------------------------------------------------
// 路径构造
// ---------------------------------------------------------------------------

struct RouteBuilder
{
  const PolygonRegion & region;
  const Grid & grid;
  const cv::Mat & passable;
  double step = 0.05;
  double turn_threshold = 0.60;   // >34° 时插"原地转"标记

  std::vector<Vec2> points;
  std::vector<double> headings;
  Vec2 cur;
  double heading = 0.0;
  bool started = false;
  int arc_turns = 0;

  RouteBuilder(
    const PolygonRegion & region_in, const Grid & grid_in,
    const cv::Mat & passable_in, double step_in)
  : region(region_in), grid(grid_in), passable(passable_in), step(step_in) {}

  void start(const Vec2 & p, double h)
  {
    points.clear();
    headings.clear();
    points.push_back(p);
    headings.push_back(h);
    cur = p;
    heading = h;
    started = true;
  }

  void push(const Vec2 & p, double h)
  {
    if (!started) {
      start(p, h);
      return;
    }
    if (distance(p, points.back()) <= 1e-9 &&
        std::fabs(angleDiff(h, headings.back())) <= 1e-6)
    {
      return;
    }
    points.push_back(p);
    headings.push_back(h);
    cur = p;
    heading = h;
  }

  void line(const Vec2 & a, const Vec2 & b, double h)
  {
    const double len = distance(a, b);
    if (len <= 1e-9) { return; }
    const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
    for (int i = 1; i <= n; ++i) {
      push(lerp(a, b, static_cast<double>(i) / n), h);
    }
  }

  void moveTo(const Vec2 & target, double target_heading)
  {
    const double d = distance(cur, target);
    if (d > 1e-6) {
      if (segmentInsideRegion(region, cur, target, 0.5 * grid.res)) {
        const double bearing = std::atan2(target.y - cur.y, target.x - cur.x);
        if (std::fabs(angleDiff(bearing, heading)) > turn_threshold) {
          push(cur, bearing);
        }
        line(cur, target, bearing);
      } else {
        std::vector<Vec2> path;
        if (bfsConnection(grid, passable, region, cur, target, grid.res, path) &&
            path.size() >= 2)
        {
          for (size_t i = 1; i < path.size(); ++i) {
            const double bearing = std::atan2(
              path[i].y - cur.y, path[i].x - cur.x);
            if (std::fabs(angleDiff(bearing, heading)) > turn_threshold) {
              push(cur, bearing);
            }
            line(cur, path[i], bearing);
          }
        } else {
          const double bearing = std::atan2(target.y - cur.y, target.x - cur.x);
          if (std::fabs(angleDiff(bearing, heading)) > turn_threshold) {
            push(cur, bearing);
          }
          line(cur, target, bearing);
        }
      }
    }
    if (std::fabs(angleDiff(target_heading, heading)) > turn_threshold) {
      push(cur, target_heading);
    }
  }

  void polyline(const std::vector<Vec2> & poly, bool closed)
  {
    if (poly.size() < 2) { return; }
    std::vector<Vec2> pts = poly;
    if (closed && distance(pts.front(), pts.back()) > 1e-6) {
      pts.push_back(pts.front());
    }
    const double h0 = std::atan2(
      pts[1].y - pts[0].y, pts[1].x - pts[0].x);
    moveTo(pts[0], h0);
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
      const Vec2 & a = pts[i];
      const Vec2 & b = pts[i + 1];
      const double h = std::atan2(b.y - a.y, b.x - a.x);
      if (std::fabs(angleDiff(h, heading)) > turn_threshold) {
        push(cur, h);
      }
      line(a, b, h);
    }
  }

  bool arcTurn(const Vec2 & target, double target_heading, double rmax)
  {
    if (rmax <= 0.0 || !started) { return false; }
    const double dx = target.x - cur.x;
    const double dy = target.y - cur.y;
    const double c = std::cos(heading);
    const double s = std::sin(heading);
    const double along = dx * c + dy * s;
    const double lat = -dx * s + dy * c;
    const double abs_lat = std::fabs(lat);
    if (abs_lat < 0.12) { return false; }
    if (std::fabs(along) > 0.20 * abs_lat + 0.05) { return false; }
    const double radius = 0.5 * abs_lat;
    if (radius < 0.08 || radius > rmax + 1e-6) { return false; }
    const double dh = normAngle(target_heading - heading);
    if (std::fabs(std::fabs(dh) - kPi) > 0.60) { return false; }

    const double sign = (lat > 0.0) ? 1.0 : -1.0;
    const double nx = -s;
    const double ny = c;
    const Vec2 center(
      cur.x + sign * radius * nx, cur.y + sign * radius * ny);
    const double a0 = std::atan2(cur.y - center.y, cur.x - center.x);
    const double sweep = sign * kPi;
    const int steps = std::max(
      8, static_cast<int>(std::ceil(std::fabs(sweep) * radius / step)));

    std::vector<Vec2> arc;
    std::vector<double> arc_heading;
    arc.reserve(static_cast<size_t>(steps) + 1);
    for (int i = 0; i <= steps; ++i) {
      const double a = a0 + sweep * static_cast<double>(i) / steps;
      const Vec2 q(
        center.x + radius * std::cos(a), center.y + radius * std::sin(a));
      if (!pointInRegion(region, q)) { return false; }
      if (i > 0) {
        const Vec2 mid = lerp(arc.back(), q, 0.5);
        if (!pointInRegion(region, mid)) { return false; }
      }
      arc.push_back(q);
      arc_heading.push_back(normAngle(a + sign * kPi * 0.5));
    }
    if (distance(arc.back(), target) > 0.15) { return false; }
    arc.back() = target;
    arc_heading.back() = target_heading;

    for (size_t i = 1; i < arc.size(); ++i) {
      push(arc[i], arc_heading[i]);
    }
    arc_turns++;
    return true;
  }
};

double principalAngleDeg(const std::vector<Vec2> & poly)
{
  if (poly.size() < 3) { return 0.0; }
  const double cx = polygonCentroidX(poly);
  const double cy = polygonCentroidY(poly);
  double sxx = 0.0;
  double syy = 0.0;
  double sxy = 0.0;
  double wsum = 0.0;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const double w = distance(poly[i], poly[j]);
    const double mx = 0.5 * (poly[i].x + poly[j].x) - cx;
    const double my = 0.5 * (poly[i].y + poly[j].y) - cy;
    sxx += w * mx * mx;
    syy += w * my * my;
    sxy += w * mx * my;
    wsum += w;
  }
  if (wsum <= kEps) { return 0.0; }
  const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  return theta * 180.0 / kPi;
}

double normalizeDeg180(double a)
{
  a = std::fmod(a, 180.0);
  if (a < 0.0) { a += 180.0; }
  return a;
}

double chooseResolution(
  const PolygonRegion & region, const PolygonCoverageConfig & config)
{
  double res = (config.resolution > 0.0)
    ? config.resolution
    : std::min(0.05, config.sweep_width / 8.0);
  res = std::max(0.01, res);
  double minx = 0.0, miny = 0.0, maxx = 0.0, maxy = 0.0;
  bboxOfRegion(region, minx, miny, maxx, maxy);
  const double w = maxx - minx + 2.0 * std::max(1.0, 2.0 * config.sweep_width);
  const double h = maxy - miny + 2.0 * std::max(1.0, 2.0 * config.sweep_width);
  const double max_cells = 8.0 * 1000.0 * 1000.0;
  if (w * h / (res * res) > max_cells) {
    res = std::sqrt(w * h / max_cells);
  }
  return res;
}

PolygonCoverageResult planAtAngle(
  const PolygonRegion & region, const PolygonCoverageConfig & config,
  double res, double angle_deg)
{
  const double angle = angle_deg * kPi / 180.0;
  const double c = std::cos(-angle);
  const double s = std::sin(-angle);

  PolygonRegion r;
  r.outer.reserve(region.outer.size());
  for (const auto & p : region.outer) { r.outer.push_back(rotate(p, c, s)); }
  for (const auto & hole : region.holes) {
    std::vector<Vec2> h;
    h.reserve(hole.size());
    for (const auto & p : hole) { h.push_back(rotate(p, c, s)); }
    r.holes.push_back(std::move(h));
  }

  PolygonCoverageResult result;
  result.sweep_angle_deg = normalizeDeg180(angle_deg);
  const auto t0 = std::chrono::high_resolution_clock::now();

  if (r.outer.size() < 3) {
    result.error = "outer polygon needs at least 3 vertices";
    return result;
  }
  if (!(config.sweep_width > 0.0)) {
    result.error = "sweep_width must be > 0";
    return result;
  }

  const double sweep = config.sweep_width;
  const double overlap = clampd(config.path_overlap, 0.0, 0.80);
  const double lane_spacing = std::max(0.02, sweep * (1.0 - overlap));
  const double step = (config.connect_step > 0.0)
    ? config.connect_step
    : std::max(res, 0.05);

  Grid grid;
  std::string error;
  if (!buildGrid(r, res, sweep, grid, error)) {
    result.error = error;
    return result;
  }

  // ---- headland ----
  double first_loop = std::max(0.5 * sweep, config.center_clearance);
  int laps = config.headland_laps;
  if (laps <= 0 && config.headland_width > 0.0) {
    laps = static_cast<int>(std::ceil(config.headland_width / sweep - 1e-9));
  }
  laps = std::max(0, laps);
  // 第 k 圈中心在 first_loop + k*sweep, 覆盖到 first_loop + (k+0.5)*sweep。
  // 最后一圈覆盖上界 = first_loop + (laps-0.5)*sweep, 内部从这里开始。
  const double interior_offset = (laps > 0)
    ? (first_loop + (laps - 0.5) * sweep)
    : std::max(0.0, config.center_clearance);

  std::vector<std::vector<Vec2>> loops;
  for (int k = 0; k < laps; ++k) {
    auto ls = extractHeadlandLoops(grid, first_loop + k * sweep, step);
    for (auto & l : ls) { loops.push_back(std::move(l)); }
  }
  result.headland_loops = static_cast<int>(loops.size());

  cv::Mat ge, inside_mask, interior;
  cv::compare(grid.clearance, interior_offset, ge, cv::CMP_GE);
  cv::compare(grid.valid, 0, inside_mask, cv::CMP_GT);
  cv::bitwise_and(ge, inside_mask, interior);

  // ---- 单元分解 + 行 ----
  auto decomp = decomposeInterior(grid, interior, config.doorway_width);
  result.cell_count = static_cast<int>(decomp.size());

  const double end_margin = (config.turn_radius > 0.0)
    ? std::min(config.turn_radius, 0.5 * sweep)
    : 0.0;
  auto cell_plans = buildCellPlans(
    decomp, grid, config, lane_spacing, end_margin);

  // ---- 起点 ----
  Vec2 start;
  double start_theta = config.start_theta * kPi / 180.0;
  if (config.use_start_pose) {
    start = Vec2(config.start_x, config.start_y);
    start = rotate(start, c, s);
  } else {
    start = Vec2(polygonCentroidX(r.outer), polygonCentroidY(r.outer));
  }
  {
    int sx = 0;
    int sy = 0;
    const double min_clear = std::max(0.0, config.center_clearance);
    bool ok = grid.worldToCell(start, sx, sy) &&
      grid.validCell(sx, sy) && grid.clearanceAt(sx, sy) >= min_clear;
    if (!ok) {
      double best = std::numeric_limits<double>::max();
      int bx = -1;
      int by = -1;
      for (int y = 0; y < grid.h; ++y) {
        for (int x = 0; x < grid.w; ++x) {
          if (!grid.validCell(x, y)) { continue; }
          if (grid.clearanceAt(x, y) < min_clear) { continue; }
          const double d = distance(start, grid.center(x, y));
          if (d < best) { best = d; bx = x; by = y; }
        }
      }
      if (bx < 0) {
        result.error = "no valid start cell";
        return result;
      }
      start = grid.center(bx, by);
    }
  }

  // ---- 可通行图 (连接用) ----
  cv::Mat passable;
  {
    cv::Mat ge2;
    cv::compare(
      grid.clearance, std::max(0.0, config.center_clearance), ge2, cv::CMP_GE);
    cv::bitwise_and(ge2, inside_mask, passable);
  }

  RouteBuilder route(r, grid, passable, step);
  route.start(start, start_theta);

  // ---- headland 环: 最近邻 + 从最近顶点起环 ----
  {
    std::vector<size_t> rem(loops.size());
    std::iota(rem.begin(), rem.end(), 0);
    while (!rem.empty()) {
      size_t pick = rem.size();
      double best = std::numeric_limits<double>::max();
      double best_angle = 0.0;
      for (size_t k = 0; k < rem.size(); ++k) {
        const auto & loop = loops[rem[k]];
        const size_t n = loop.size() > 1 ? loop.size() - 1 : loop.size();
        for (size_t i = 0; i < n; ++i) {
          const double d = distance(route.cur, loop[i]);
          if (d < best) {
            best = d;
            pick = k;
            best_angle = std::atan2(
              loop[(i + 1) % n].y - loop[i].y,
              loop[(i + 1) % n].x - loop[i].x);
          }
        }
      }
      if (pick >= rem.size()) { break; }
      const size_t id = rem[pick];
      rem.erase(rem.begin() + static_cast<long>(pick));

      // 从最近顶点起环。
      const auto & loop = loops[id];
      const size_t n = loop.size() > 1 ? loop.size() - 1 : loop.size();
      size_t best_i = 0;
      double best_d = std::numeric_limits<double>::max();
      for (size_t i = 0; i < n; ++i) {
        const double d = distance(route.cur, loop[i]);
        if (d < best_d) { best_d = d; best_i = i; }
      }
      std::vector<Vec2> rotated;
      rotated.reserve(n + 1);
      for (size_t k = 0; k < n; ++k) { rotated.push_back(loop[(best_i + k) % n]); }
      rotated.push_back(rotated.front());
      route.polyline(rotated, true);
      (void)best_angle;
    }
  }

  // ---- 单元顺序: 权重高的先, 其余最近邻 ----
  {
    std::vector<size_t> hot;
    std::vector<size_t> normal;
    for (size_t i = 0; i < cell_plans.size(); ++i) {
      if (config.weighted_priority && cell_plans[i].weight > 1.001) {
        hot.push_back(i);
      } else {
        normal.push_back(i);
      }
    }
    auto run_group = [&](std::vector<size_t> & group) {
      while (!group.empty()) {
        size_t pick = group.size();
        double best = std::numeric_limits<double>::max();
        bool reverse = false;
        for (size_t k = 0; k < group.size(); ++k) {
          auto & cell = cell_plans[group[k]];
          if (cell.strokes.empty()) { continue; }
          const double df = distance(route.cur, cell.strokes.front().a);
          const double db = distance(route.cur, cell.strokes.back().b);
          const double d = std::min(df, db);
          if (d < best) {
            best = d;
            pick = k;
            reverse = (db < df);
          }
        }
        if (pick >= group.size()) { break; }
        auto & cell = cell_plans[group[pick]];
        group.erase(group.begin() + static_cast<long>(pick));
        if (reverse) {
          std::reverse(cell.strokes.begin(), cell.strokes.end());
          for (auto & sw : cell.strokes) { std::swap(sw.a, sw.b); }
        }
        for (size_t si = 0; si < cell.strokes.size(); ++si) {
          const auto & sw = cell.strokes[si];
          const double h = std::atan2(sw.b.y - sw.a.y, sw.b.x - sw.a.x);
          bool arc = false;
          if (si > 0 && config.turn_radius > 0.0) {
            arc = route.arcTurn(sw.a, h, config.turn_radius);
          }
          if (!arc) { route.moveTo(sw.a, h); }
          route.line(sw.a, sw.b, h);
          ++result.swath_count;
        }
      }
    };
    run_group(hot);
    run_group(normal);
  }

  result.arc_turn_count = route.arc_turns;
  result.points.resize(route.points.size());
  result.headings.resize(route.headings.size());
  const double c_world = std::cos(angle);
  const double s_world = std::sin(angle);
  for (size_t i = 0; i < route.points.size(); ++i) {
    result.points[i] = rotate(route.points[i], c_world, s_world);
    result.headings[i] = normAngle(route.headings[i] + angle);
  }
  result.poses.resize(result.points.size());
  for (size_t i = 0; i < result.points.size(); ++i) {
    result.poses[i] = Pose2D(
      result.points[i].x, result.points[i].y, result.headings[i]);
  }

  // ---- 指标 (在旋转后的坐标系里算, 面积/长度/角度不变) ----
  result.path_length = 0.0;
  for (size_t i = 1; i < route.points.size(); ++i) {
    result.path_length += distance(route.points[i - 1], route.points[i]);
  }

  // 转弯统计: 位置重复点之间的朝向变化, 以及圆弧掉头。
  {
    int turns = 0;
    int uturns = 0;
    std::vector<Vec2> unique;
    std::vector<double> seg_heading;
    for (size_t i = 0; i < route.points.size(); ++i) {
      if (i == 0) {
        unique.push_back(route.points[i]);
        continue;
      }
      if (distance(route.points[i], route.points[i - 1]) <= 1e-7) {
        continue;
      }
      const Vec2 & prev = unique.back();
      const Vec2 & cur = route.points[i];
      const double h = std::atan2(cur.y - prev.y, cur.x - prev.x);
      if (!seg_heading.empty()) {
        const double dh = std::fabs(angleDiff(h, seg_heading.back()));
        if (dh > kPi / 6.0) { ++turns; }
        if (dh > 5.0 * kPi / 6.0) { ++uturns; }
      }
      seg_heading.push_back(h);
      unique.push_back(cur);
    }
    result.turn_count = turns;
    result.uturn_count = uturns + result.arc_turn_count;
    result.turn_events = result.turn_count + result.arc_turn_count;
  }

  const double cov_res = std::max(
    0.01, std::min(res, std::max(0.02, sweep / 10.0)));
  PolygonCoveragePlanner::evaluateCoverage(
    r, route.points, sweep, cov_res, result.coverage_rate,
    result.coverage_rate_strict, result.covered_area, result.coverable_area);
  result.overlap_ratio = (result.covered_area > 1e-9)
    ? std::max(0.0, result.path_length * sweep / result.covered_area - 1.0)
    : 0.0;
  result.path_inside_region = PolygonCoveragePlanner::pathInsideRegion(
    r, route.points, std::max(0.01, 0.25 * res));
  if (!result.path_inside_region && config.verbose) {
    Vec2 bad;
    PolygonCoveragePlanner::pathInsideRegion(
      r, route.points, std::max(0.01, 0.25 * res), &bad);
    std::printf("[PolygonCoverage] path leaves region at (%.4f, %.4f)\n",
                bad.x, bad.y);
  }

  // ---- 转成 PoseStamped ----
  result.path.clear();
  result.path.reserve(result.points.size());
  for (size_t i = 0; i < result.points.size(); ++i) {
    PoseStamped ps;
    ps.header.frame_id = "map";
    ps.pose.position.x = result.points[i].x;
    ps.pose.position.y = result.points[i].y;
    ps.pose.position.z = 0.0;
    ps.pose.orientation = quaternionFromYaw(result.headings[i]);
    result.path.push_back(ps);
  }

  const auto t1 = std::chrono::high_resolution_clock::now();
  result.planning_time_ms =
    std::chrono::duration<double, std::milli>(t1 - t0).count();
  result.success = !result.path.empty() &&
    (result.path_inside_region || !config.require_inside_region);
  if (!result.success && result.error.empty()) {
    result.error = result.path_inside_region
      ? "empty path" : "path leaves the region";
  }
  if (config.verbose) {
    std::printf(
      "[PolygonCoverage] angle=%.1f laps=%d cells=%d swaths=%d "
      "cov=%.3f strict=%.3f len=%.2f turns=%d arcs=%d ms=%.1f\n",
      result.sweep_angle_deg, result.headland_loops, result.cell_count,
      result.swath_count, result.coverage_rate, result.coverage_rate_strict,
      result.path_length, result.turn_events, result.arc_turn_count,
      result.planning_time_ms);
  }
  return result;
}

}  // namespace

// ===========================================================================
// 公共接口
// ===========================================================================

PolygonCoverageResult PolygonCoveragePlanner::plan(
  const PolygonRegion & region, const PolygonCoverageConfig & config) const
{
  PolygonCoverageResult best;
  best.success = false;
  if (region.outer.size() < 3) {
    best.error = "outer polygon needs at least 3 vertices";
    return best;
  }
  if (!(config.sweep_width > 0.0)) {
    best.error = "sweep_width must be > 0";
    return best;
  }

  const double res = chooseResolution(region, config);
  std::vector<double> candidates;
  if (config.auto_sweep_angle) {
    candidates.push_back(0.0);
    candidates.push_back(90.0);
    const double pca = principalAngleDeg(region.outer);
    candidates.push_back(pca);
    candidates.push_back(pca + 90.0);
  } else {
    candidates.push_back(config.sweep_angle_deg);
  }

  std::vector<double> unique;
  for (double a : candidates) {
    a = normalizeDeg180(a);
    bool dup = false;
    for (double u : unique) {
      if (std::fabs(angleDiff(a * kPi / 180.0, u * kPi / 180.0)) <
          2.0 * kPi / 180.0)
      {
        dup = true;
        break;
      }
    }
    if (!dup) { unique.push_back(a); }
  }

  double best_score = std::numeric_limits<double>::max();
  for (double angle : unique) {
    auto result = planAtAngle(region, config, res, angle);
    if (!result.success) { continue; }
    const double score = result.path_length + 0.5 * result.turn_events +
      20.0 * (1.0 - result.coverage_rate);
    if (score < best_score) {
      best_score = score;
      best = std::move(result);
    }
  }
  if (!best.success && best.error.empty()) {
    best.error = "all sweep angles failed";
  }
  return best;
}

PolygonCoverageResult PolygonCoveragePlanner::planRectangle(
  double x0, double y0, double x1, double y1,
  const std::vector<std::vector<Vec2>> & holes,
  const PolygonCoverageConfig & config) const
{
  PolygonRegion region;
  region.outer = {Vec2(x0, y0), Vec2(x1, y0), Vec2(x1, y1), Vec2(x0, y1)};
  region.holes = holes;
  return plan(region, config);
}

bool PolygonCoveragePlanner::evaluateCoverage(
  const PolygonRegion & region, const std::vector<Vec2> & path,
  double sweep_width, double resolution, double & coverage_rate,
  double & coverage_rate_strict, double & covered_area,
  double & coverable_area)
{
  coverage_rate = 0.0;
  coverage_rate_strict = 0.0;
  covered_area = 0.0;
  coverable_area = 0.0;
  if (region.outer.size() < 3 || !(sweep_width > 0.0) || !(resolution > 0.0)) {
    return false;
  }

  int w = 0;
  int h = 0;
  double ox = 0.0;
  double oy = 0.0;
  cv::Mat valid;
  std::string error;
  const double pad = std::max(1.0, sweep_width);
  if (!rasterizeRegion(
      region, resolution, pad, w, h, ox, oy, valid, error))
  {
    return false;
  }
  const int coverable = cv::countNonZero(valid);
  if (coverable <= 0) { return false; }
  coverable_area = static_cast<double>(coverable) * resolution * resolution;
  if (path.size() < 1) { return true; }

  cv::Mat path_mask = cv::Mat::zeros(h, w, CV_8U);
  auto toPixel = [&](const Vec2 & p) {
    const int x = static_cast<int>(std::lround((p.x - ox) / resolution - 0.5));
    const int y = static_cast<int>(std::lround((p.y - oy) / resolution - 0.5));
    return cv::Point(
      std::max(0, std::min(w - 1, x)),
      std::max(0, std::min(h - 1, y)));
  };

  // 主指标: 清扫头按 sweep_width 的带状扫掠 (沿路径方向的矩形 + 方端帽)。
  // 对清扫机器人来说, 这比圆盘更贴近"刷盘宽度"; 圆盘作为保守下界另算。
  cv::Mat swept_mask = cv::Mat::zeros(h, w, CV_8U);
  const double radius = 0.5 * sweep_width;
  auto addSweptSegment = [&](const Vec2 & a, const Vec2 & b) {
    const double len = distance(a, b);
    Vec2 u(1.0, 0.0);
    if (len > 1e-9) {
      u = Vec2((b.x - a.x) / len, (b.y - a.y) / len);
    }
    const Vec2 n(-u.y, u.x);
    const Vec2 p0(a.x - u.x * radius - n.x * radius,
                  a.y - u.y * radius - n.y * radius);
    const Vec2 p1(a.x + u.x * radius - n.x * radius,
                  a.y + u.y * radius - n.y * radius);
    const Vec2 p2(b.x + u.x * radius + n.x * radius,
                  b.y + u.y * radius + n.y * radius);
    const Vec2 p3(b.x - u.x * radius + n.x * radius,
                  b.y - u.y * radius + n.y * radius);
    std::vector<cv::Point> poly = {
      toPixel(p0), toPixel(p1), toPixel(p2), toPixel(p3)};
    cv::fillConvexPoly(swept_mask, poly, cv::Scalar(255));
  };
  for (size_t i = 1; i < path.size(); ++i) {
    if (distance(path[i - 1], path[i]) <= 1e-9) { continue; }
    addSweptSegment(path[i - 1], path[i]);
    cv::line(
      path_mask, toPixel(path[i - 1]), toPixel(path[i]),
      cv::Scalar(255), 1, cv::LINE_8);
  }
  if (path.size() == 1) {
    addSweptSegment(path[0], path[0]);
    path_mask.at<uchar>(toPixel(path[0])) = 255;
  }

  int covered = 0;
  for (int y = 0; y < h; ++y) {
    const uchar * v = valid.ptr<uchar>(y);
    const uchar * c = swept_mask.ptr<uchar>(y);
    for (int x = 0; x < w; ++x) {
      if (v[x] != 0 && c[x] != 0) { ++covered; }
    }
  }
  coverage_rate = static_cast<double>(covered) / coverable;
  covered_area = static_cast<double>(covered) * resolution * resolution;

  // 保守指标: 半径 sweep/2 的圆盘扫过 (孔洞/凹角处比方端帽更严格)。
  cv::Mat inverted;
  cv::bitwise_not(path_mask, inverted);
  cv::Mat dist;
  cv::distanceTransform(inverted, dist, CV_DIST_L2, 5);
  int covered_strict = 0;
  for (int y = 0; y < h; ++y) {
    const uchar * v = valid.ptr<uchar>(y);
    const float * d = dist.ptr<float>(y);
    for (int x = 0; x < w; ++x) {
      if (v[x] == 0) { continue; }
      const double dm = static_cast<double>(d[x]) * resolution;
      if (dm <= radius) { ++covered_strict; }
    }
  }
  coverage_rate_strict = static_cast<double>(covered_strict) / coverable;
  return true;
}

bool PolygonCoveragePlanner::pathInsideRegion(
  const PolygonRegion & region, const std::vector<Vec2> & path,
  double sample_step, Vec2 * first_bad_point)
{
  if (region.outer.size() < 3) { return false; }
  for (const auto & p : path) {
    if (!pointInRegion(region, p)) {
      if (first_bad_point != nullptr) { *first_bad_point = p; }
      return false;
    }
  }
  const double step = std::max(0.005, sample_step);
  for (size_t i = 1; i < path.size(); ++i) {
    const double len = distance(path[i - 1], path[i]);
    const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
    for (int k = 1; k < n; ++k) {
      const Vec2 p = lerp(path[i - 1], path[i], static_cast<double>(k) / n);
      if (!pointInRegion(region, p)) {
        if (first_bad_point != nullptr) { *first_bad_point = p; }
        return false;
      }
    }
  }
  return true;
}

double PolygonCoveragePlanner::regionArea(const PolygonRegion & region)
{
  double area = std::fabs(signedPolygonArea(region.outer));
  for (const auto & hole : region.holes) {
    area -= std::fabs(signedPolygonArea(hole));
  }
  return std::max(0.0, area);
}

double PolygonCoveragePlanner::polygonArea(const std::vector<Vec2> & polygon)
{
  return std::fabs(signedPolygonArea(polygon));
}

bool PolygonCoveragePlanner::pointInPolygon(
  const std::vector<Vec2> & polygon, const Vec2 & p)
{
  if (polygon.size() < 3) { return false; }
  const size_t n = polygon.size();
  for (size_t i = 0; i < n; ++i) {
    if (pointOnSegment(p, polygon[i], polygon[(i + 1) % n])) { return true; }
  }
  bool inside = false;
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const Vec2 & a = polygon[i];
    const Vec2 & b = polygon[j];
    if (((a.y > p.y) != (b.y > p.y)) &&
        (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x))
    {
      inside = !inside;
    }
  }
  return inside;
}

}  // namespace coverage_planner
