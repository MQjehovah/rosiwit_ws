// ============================================================================
// map_coverage_plan — 从 ROS 栅格地图 (PGM) 自动提取可通行区域并做全覆盖规划
//
// 流程 (默认 rows = 房间分割 + 整房间弓字):
//   1. PGM -> 自由空间 (>=250), 形态学开运算去掉激光细射线伪自由
//   2. 连通域, 取面积最大的若干块 (默认 1 块)
//   3. 按机器人半宽腐蚀 -> 车心可达区域
//   4a. rows: 按门洞分割房间, 每个房间单一方向弓字, 房间最近邻连接
//   4b. poly: 提取外轮廓 + 内部孔洞, 走 PolygonCoveragePlanner (单元分解)
//   5. 输出 CSV + 叠加图 + 覆盖率/长度/转弯统计
//
// 环境变量:
//   MAPCOV_METHOD=rows|poly        规划方法 (默认 rows)
//   MAPCOV_ROOM_SPLIT=0.25         门洞分割腐蚀半径 m (rows)
//   MAPCOV_EPS=0.15                轮廓简化 m (poly)
//   MAPCOV_MIN_HOLE=0.3            忽略孔洞面积 m2 (poly)
//   MAPCOV_MIN_PIECE=2.0           子块最小面积 m2 (poly)
//   MAPCOV_HEADLAND=0              边带圈数 (poly)
//   MAPCOV_UNKNOWN_CLEAR=0         未知区外扩裁剪 m (0=关闭)
//   MAPCOV_AUTO_ANGLE=1            自动扫掠角 (poly)
//   MAPCOV_STRICT_INSIDE=1         严格越界判定 (poly)
//
// 用法:
//   map_coverage_plan <map.pgm> <out_prefix>
//        [sweep=0.5] [half_width=0.31] [turn_radius=0.25]
//        [open_r_m=0.15] [min_area_m2=2.0] [max_regions=1]
//        [origin_x] [origin_y] [resolution=0.05]
//
// map.yaml 的 origin/resolution 直接传进来, 默认按 5L 的 mapB 值.
// ============================================================================
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <queue>
#include <string>
#include <vector>

#include "coverage_planner/polygon_coverage_planner.hpp"
#include "coverage_planner/zone_coverage_planner.hpp"
#include "coverage_planner/zone_partition.hpp"

using coverage_planner::PolygonCoverageConfig;
using coverage_planner::PolygonCoveragePlanner;
using coverage_planner::PolygonCoverageResult;
using coverage_planner::PolygonRegion;
using coverage_planner::Vec2;

namespace {

struct Pgm {
  int width = 0, height = 0;
  std::vector<unsigned char> raw;  // 原始像素, 行 0 = 图像顶部
};

bool loadPgm(const std::string & path, Pgm & out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::string magic;
  f >> magic;
  if (magic != "P5") { std::cerr << "only P5 pgm supported\n"; return false; }
  auto skip = [&f]() {
    while (true) {
      int c = f.peek();
      if (c == '#') { std::string line; std::getline(f, line); }
      else if (isspace(c)) f.get();
      else break;
    }
  };
  skip(); int w = 0; f >> w;
  skip(); int h = 0; f >> h;
  skip(); int maxv = 0; f >> maxv;
  f.get();
  if (w <= 0 || h <= 0) return false;
  out.width = w; out.height = h;
  out.raw.resize((size_t)w * h);
  f.read((char *)out.raw.data(), (std::streamsize)out.raw.size());
  return true;
}

// 图像坐标 (row 向下) -> 世界坐标 (map 系, 行 0 = 最高 y)
inline Vec2 pxToWorld(int col, int row, int height, double res, double ox, double oy) {
  return Vec2{ox + (col + 0.5) * res, oy + (height - 1 - row + 0.5) * res};
}

double polyLength(const std::vector<coverage_planner::Pose2D> & poses) {
  double len = 0.0;
  for (size_t i = 1; i < poses.size(); ++i) {
    len += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  }
  return len;
}

}  // namespace

int main(int argc, char ** argv) {
  if (argc < 3) {
    std::printf(
      "usage: %s map.pgm out_prefix [sweep=0.5] [half_width=0.31] "
      "[turn_radius=0.25] [open_r_m=0.15] [min_area_m2=2.0] [max_regions=1] "
      "[origin_x] [origin_y] [resolution=0.05]\n", argv[0]);
    return 2;
  }
  const std::string mapPath = argv[1];
  const std::string prefix = argv[2];
  const double sweep = argc > 3 ? std::atof(argv[3]) : 0.5;
  const double halfWidth = argc > 4 ? std::atof(argv[4]) : 0.31;
  double turnRadius = argc > 5 ? std::atof(argv[5]) : 0.25;
  const double openR = argc > 6 ? std::atof(argv[6]) : 0.15;
  const double minArea = argc > 7 ? std::atof(argv[7]) : 2.0;
  const int maxRegions = argc > 8 ? std::atoi(argv[8]) : 1;
  const double originX = argc > 9 ? std::atof(argv[9]) : -10.7551;
  const double originY = argc > 10 ? std::atof(argv[10]) : -15.629;
  const double res = argc > 11 ? std::atof(argv[11]) : 0.05;
  const std::string method =
    std::getenv("MAPCOV_METHOD") ? std::getenv("MAPCOV_METHOD") : "rows";
  const bool rowsMode = (method == "rows");

  Pgm map;
  if (!loadPgm(mapPath, map)) { std::cerr << "load pgm failed: " << mapPath << "\n"; return 2; }
  std::printf("map %dx%d res=%.3f origin=(%.3f,%.3f)\n",
              map.width, map.height, res, originX, originY);

  // 1) 自由空间
  cv::Mat freeMask(map.height, map.width, CV_8UC1, cv::Scalar(0));
  cv::Mat unknownMask(map.height, map.width, CV_8UC1, cv::Scalar(0));
  for (int y = 0; y < map.height; ++y) {
    for (int x = 0; x < map.width; ++x) {
      const unsigned char v = map.raw[(size_t)y * map.width + x];
      if (v >= 250) freeMask.at<uchar>(y, x) = 255;
      else if (v > 50) unknownMask.at<uchar>(y, x) = 255;  // 50 < v < 250 = 未知
    }
  }
  // SLAM 的激光射线会把墙外/窗外也标成 free, 形成细长"扇面"伪自由.
  // 从未知区膨胀一圈再扣掉, 可把这类未观测区域从覆盖范围里剔除.
  const double unknownClear =
    std::getenv("MAPCOV_UNKNOWN_CLEAR") ? std::atof(std::getenv("MAPCOV_UNKNOWN_CLEAR")) : 0.0;
  if (unknownClear > 0.0) {
    const int upx = std::max(1, (int)std::lround(unknownClear / res));
    cv::Mat kU = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * upx + 1, 2 * upx + 1));
    cv::Mat uk;
    cv::dilate(unknownMask, uk, kU);
    freeMask.setTo(0, uk);
  }
  const int openPx = (int)std::lround(openR / res);
  cv::Mat cleaned = freeMask.clone();
  if (openPx > 0) {
    cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * openPx + 1, 2 * openPx + 1));
    cv::morphologyEx(freeMask, cleaned, cv::MORPH_OPEN, k);
  }
  std::printf("free=%.1f m2  cleaned(open %.2fm)=%.1f m2\n",
              cv::countNonZero(freeMask) * res * res,
              openR, cv::countNonZero(cleaned) * res * res);

  // 2) 连通域 (8 连通)
  cv::Mat labels(map.height, map.width, CV_32SC1, cv::Scalar(0));
  struct Comp { int label; long area; int x0, y0, x1, y1; };
  std::vector<Comp> comps;
  const int dx[8] = {1,-1,0,0,1,1,-1,-1};
  const int dy[8] = {0,0,1,-1,1,-1,1,-1};
  int nextLabel = 0;
  for (int y = 0; y < map.height; ++y) for (int x = 0; x < map.width; ++x) {
    if (!cleaned.at<uchar>(y, x) || labels.at<int>(y, x)) continue;
    ++nextLabel;
    Comp c{nextLabel, 0, x, y, x, y};
    std::queue<cv::Point> q;
    q.push(cv::Point(x, y));
    labels.at<int>(y, x) = nextLabel;
    while (!q.empty()) {
      cv::Point p = q.front(); q.pop();
      ++c.area;
      c.x0 = std::min(c.x0, p.x); c.x1 = std::max(c.x1, p.x);
      c.y0 = std::min(c.y0, p.y); c.y1 = std::max(c.y1, p.y);
      for (int k = 0; k < 8; ++k) {
        int nx = p.x + dx[k], ny = p.y + dy[k];
        if (nx < 0 || ny < 0 || nx >= map.width || ny >= map.height) continue;
        if (!cleaned.at<uchar>(ny, nx) || labels.at<int>(ny, nx)) continue;
        labels.at<int>(ny, nx) = nextLabel;
        q.push(cv::Point(nx, ny));
      }
    }
    comps.push_back(c);
  }
  std::sort(comps.begin(), comps.end(), [](const Comp & a, const Comp & b) { return a.area > b.area; });
  int useRegions = 0;
  for (const auto & c : comps) {
    const double a = c.area * res * res;
    if (a < minArea) break;
    if (useRegions >= maxRegions) break;
    ++useRegions;
    std::printf("region #%d area=%.1f m2 bbox_px=(%d,%d)-(%d,%d)\n",
                useRegions, a, c.x0, c.y0, c.x1, c.y1);
  }
  if (useRegions == 0) { std::cerr << "no free region >= " << minArea << " m2\n"; return 1; }

  // 3) 腐蚀出车心可达区 + 轮廓
  const int rpx = std::max(1, (int)std::lround(halfWidth / res));
  cv::Mat kErode = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * rpx + 1, 2 * rpx + 1));

  PolygonCoveragePlanner planner;
  std::vector<coverage_planner::Pose2D> allPoses;
  std::vector<int> regionOfPose;
  cv::Mat covered(map.height, map.width, CV_8UC1, cv::Scalar(0));
  cv::Mat reachAll(map.height, map.width, CV_8UC1, cv::Scalar(0));
  cv::Mat overlay;
  cv::cvtColor(freeMask, overlay, cv::COLOR_GRAY2BGR);
  for (int y = 0; y < map.height; ++y) for (int x = 0; x < map.width; ++x) {
    if (!freeMask.at<uchar>(y, x)) { overlay.at<cv::Vec3b>(y, x) = cv::Vec3b(60, 60, 60); }
  }
  const cv::Scalar colors[6] = {
    cv::Scalar(0, 0, 255), cv::Scalar(0, 200, 255), cv::Scalar(0, 255, 0),
    cv::Scalar(255, 200, 0), cv::Scalar(255, 0, 200), cv::Scalar(255, 255, 0)};

  double totalLen = 0.0;
  long totalTurns = 0, totalUturns = 0, totalArcs = 0, totalSwaths = 0;
  int totalRooms = 0;
  double totalCoveredArea = 0.0;
  int pieceId = 0;

  for (int ri = 0; ri < useRegions; ++ri) {
    const Comp & c = comps[ri];
    cv::Mat compMask = (labels == c.label);
    cv::Mat reach;
    cv::erode(compMask, reach, kErode);
    reachAll.setTo(255, reach);

    if (rowsMode) {
      coverage_planner::GridGeometry geom{res, originX, originY, map.height};
      coverage_planner::ZoneConfig zcfg;
      zcfg.split_radius =
        std::getenv("MAPCOV_ROOM_SPLIT") ? std::atof(std::getenv("MAPCOV_ROOM_SPLIT")) : 0.25;
      coverage_planner::ZonePartitioner partitioner(geom);
      std::vector<coverage_planner::Zone> zones = partitioner.partition(reach, zcfg);

      coverage_planner::ZonePlanConfig pcfg;
      pcfg.sweep_width = sweep;
      pcfg.overlap = 0.05;
      coverage_planner::ZoneCoveragePlanner planner(geom);
      coverage_planner::ZonePlanResult plan = planner.planZones(zones, reach, pcfg);
      if (plan.poses.empty()) {
        std::printf("region #%d: rows planner empty\n", ri + 1);
        continue;
      }
      ++pieceId;
      const cv::Scalar col = colors[pieceId % 6];
      std::vector<cv::Point> polyline;
      for (const auto & q : plan.poses) {
        const int cx = (int)std::lround((q.x - originX) / res);
        const int cy = map.height - 1 - (int)std::lround((q.y - originY) / res);
        polyline.push_back(cv::Point(cx, cy));
        allPoses.push_back(q);
        regionOfPose.push_back(pieceId);
      }
      for (size_t i = 1; i < polyline.size(); ++i) {
        if (polyline[i] == polyline[i - 1]) continue;
        cv::line(overlay, polyline[i - 1], polyline[i], col, 2, cv::LINE_AA);
        cv::line(covered, polyline[i - 1], polyline[i], cv::Scalar(255),
                 std::max(1, (int)std::lround(sweep / res)), cv::LINE_8);
      }
      if (!polyline.empty()) {
        cv::circle(overlay, polyline.front(), 6, cv::Scalar(255, 0, 0), -1);
      }
      const double len = polyLength(plan.poses);
      totalLen += len;
      totalTurns += plan.stats.turns;
      totalSwaths += plan.stats.lanes;

      // 分区可视化: 每个分区一种颜色
      {
        totalRooms += (int)zones.size();
        const cv::Scalar roomColors[12] = {
          cv::Scalar(255, 120, 120), cv::Scalar(120, 255, 120), cv::Scalar(120, 120, 255),
          cv::Scalar(255, 255, 120), cv::Scalar(255, 120, 255), cv::Scalar(120, 255, 255),
          cv::Scalar(200, 150, 90), cv::Scalar(90, 200, 150), cv::Scalar(150, 90, 200),
          cv::Scalar(220, 180, 140), cv::Scalar(140, 220, 180), cv::Scalar(180, 140, 220)};
        for (size_t k = 0; k < zones.size(); ++k) {
          const cv::Scalar rc = roomColors[k % 12];
          const cv::Mat & zm = zones[k].mask;
          for (int y = 0; y < map.height; ++y) {
            for (int x = 0; x < map.width; ++x) {
              if (!zm.at<uchar>(y, x)) continue;
              cv::Vec3b & px = overlay.at<cv::Vec3b>(y, x);
              px = cv::Vec3b((uchar)((px[0] + rc[0]) / 2), (uchar)((px[1] + rc[1]) / 2),
                             (uchar)((px[2] + rc[2]) / 2));
            }
          }
          const cv::Point cc = geom.worldToCell(zones[k].centroid);
          cv::putText(overlay, std::to_string(k + 1), cc,
                      cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 0), 2);
          std::printf("  zone #%zu area=%.1f m2 neighbors=%zu\n",
                      k + 1, zones[k].area, zones[k].neighbors.size());
        }
        cv::imwrite(prefix + "_rooms.png", overlay);
      }

      std::printf("region #%d rows: zones=%zu poses=%zu len=%.1f lanes=%d intervals=%d"
                  " turns=%d rot=%d move=%d bfs=%d/%d\n",
                  ri + 1, zones.size(), plan.poses.size(), len, plan.stats.lanes,
                  plan.stats.intervals, plan.stats.turns, plan.stats.rotations,
                  plan.stats.moving_turns, plan.stats.bfs_calls, plan.stats.bfs_points);
      continue;
    }

    // 腐蚀后可能分成多块: 每块 >= minPiece 都单独规划 (走廊/房间被门洞分开时不能漏)
    const double minPiece = std::getenv("MAPCOV_MIN_PIECE") ? std::atof(std::getenv("MAPCOV_MIN_PIECE")) : 2.0;
    cv::Mat rlabels, rstats, rcent;
    int n = cv::connectedComponentsWithStats(reach, rlabels, rstats, rcent, 8);
    std::vector<int> pieces;
    for (int i = 1; i < n; ++i) {
      const int a = rstats.at<int>(i, cv::CC_STAT_AREA);
      if (a * res * res >= minPiece) pieces.push_back(i);
    }
    std::sort(pieces.begin(), pieces.end(), [&](int a, int b) {
      return rstats.at<int>(a, cv::CC_STAT_AREA) > rstats.at<int>(b, cv::CC_STAT_AREA);
    });
    if (pieces.empty()) {
      std::printf("region #%d: no reachable piece >= %.1f m2, skip\n", ri + 1, minPiece);
      continue;
    }
    std::printf("region #%d: reach pieces=%zu areas:", ri + 1, pieces.size());
    for (int p : pieces) std::printf(" %.1f", rstats.at<int>(p, cv::CC_STAT_AREA) * res * res);
    std::printf("\n");

    for (int p : pieces) {
    ++pieceId;
    cv::Mat piece = (rlabels == p);
    const double pieceArea = rstats.at<int>(p, cv::CC_STAT_AREA) * res * res;

    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(piece, contours, hierarchy, cv::RETR_CCOMP, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) continue;
    // 最大外轮廓为外边界
    int outerIdx = -1; double outerArea = 0;
    for (size_t i = 0; i < contours.size(); ++i) {
      if (hierarchy[i][3] != -1) continue;
      double a = std::fabs(cv::contourArea(contours[i]));
      if (a > outerArea) { outerArea = a; outerIdx = (int)i; }
    }
    if (outerIdx < 0) continue;

    auto toWorldPoly = [&](const std::vector<cv::Point> & px, double eps) {
      std::vector<cv::Point> approx;
      cv::approxPolyDP(px, approx, eps, true);
      std::vector<Vec2> poly;
      poly.reserve(approx.size());
      for (const auto & p : approx) poly.push_back(pxToWorld(p.x, p.y, map.height, res, originX, originY));
      return poly;
    };
    const double epsM = std::getenv("MAPCOV_EPS") ? std::atof(std::getenv("MAPCOV_EPS")) : 0.06;
    const double minHole = std::getenv("MAPCOV_MIN_HOLE") ? std::atof(std::getenv("MAPCOV_MIN_HOLE")) : 0.3;
    const double epsPx = std::max(1.0, epsM / res);
    PolygonRegion region;
    region.outer = toWorldPoly(contours[outerIdx], epsPx);
    for (size_t i = 0; i < contours.size(); ++i) {
      if ((int)i == outerIdx) continue;
      if (hierarchy[i][3] != outerIdx) continue;  // 只取直接孔洞
      double a = std::fabs(cv::contourArea(contours[i]));
      if (a * res * res < minHole) continue;     // 忽略小于阈值的孔
      auto hole = toWorldPoly(contours[i], epsPx);
      if (hole.size() >= 3) region.holes.push_back(hole);
    }
    std::printf("  piece #%d (region %d): outer pts=%zu holes=%zu reach=%.1f m2\n",
                pieceId, ri + 1, region.outer.size(), region.holes.size(), pieceArea);

    PolygonCoverageConfig cfg;
    cfg.sweep_width = sweep;
    cfg.path_overlap = 0.05;
    cfg.headland_laps = std::getenv("MAPCOV_HEADLAND") ? std::atoi(std::getenv("MAPCOV_HEADLAND")) : 0;
    cfg.turn_radius = turnRadius;
    cfg.auto_sweep_angle = (std::getenv("MAPCOV_AUTO_ANGLE") != nullptr);
    cfg.sweep_angle_deg = 0.0;
    cfg.center_clearance = 0.0;
    cfg.use_start_pose = false;
    cfg.require_inside_region =
      (std::getenv("MAPCOV_STRICT_INSIDE") != nullptr);
    cfg.verbose = true;

    PolygonCoverageResult result = planner.plan(region, cfg);
    if (!result.success) {
      std::printf("  piece #%d: planner failed: %s (coverage=%.3f)\n",
                  pieceId, result.error.c_str(), result.coverage_rate);
      continue;
    }
    std::printf("  piece #%d: poses=%zu len=%.1f m coverage=%.2f%% strict=%.2f%% "
                "turns=%d uturn=%d arc=%d swath=%d cells=%d inside=%d %.1fms\n",
                pieceId, result.poses.size(), result.path_length,
                result.coverage_rate * 100.0, result.coverage_rate_strict * 100.0,
                result.turn_count, result.uturn_count, result.arc_turn_count,
                result.swath_count, result.cell_count, (int)result.path_inside_region,
                result.planning_time_ms);

    // 画路径
    const cv::Scalar col = colors[pieceId % 6];
    std::vector<cv::Point> polyline;
    for (const auto & q : result.poses) {
      int col2 = (int)std::lround((q.x - originX) / res);
      int row = (int)std::lround(map.height - 1 - (q.y - originY) / res);
      polyline.push_back(cv::Point(col2, row));
      allPoses.push_back(q);
      regionOfPose.push_back(pieceId);
    }
    for (size_t i = 1; i < polyline.size(); ++i) {
      if (polyline[i] == polyline[i - 1]) continue;
      cv::line(overlay, polyline[i - 1], polyline[i], col, 2, cv::LINE_AA);
      cv::line(covered, polyline[i - 1], polyline[i], cv::Scalar(255),
               std::max(1, (int)std::lround(sweep / res)), cv::LINE_8);
    }
    if (!polyline.empty()) {
      cv::circle(overlay, polyline.front(), 6, cv::Scalar(255, 0, 0), -1);
      cv::putText(overlay, std::to_string(pieceId), polyline.front() + cv::Point(8, -8),
                  cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 0, 0), 2);
    }
    totalLen += result.path_length;
    totalTurns += result.turn_count;
    totalUturns += result.uturn_count;
    totalArcs += result.arc_turn_count;
    totalSwaths += result.swath_count;
    }  // pieces
  }

  if (allPoses.empty()) { std::cerr << "no coverage path generated\n"; return 1; }

  // 4) 指标: 用规划器自己的扫掠带 + 地图自由空间计算覆盖率
  auto coverRatio = [&](const cv::Mat & base) {
    const long b = cv::countNonZero(base);
    if (b <= 0) return 0.0;
    cv::Mat inter;
    cv::bitwise_and(base, covered, inter);
    return (double)cv::countNonZero(inter) / (double)b;
  };
  cv::Mat reachU;
  cv::bitwise_or(reachAll, cv::Mat::zeros(reachAll.size(), CV_8UC1), reachU);
  const double covReach = coverRatio(reachU);  cv::Mat cleanedAll(map.height, map.width, CV_8UC1, cv::Scalar(0));
  for (int ri = 0; ri < useRegions; ++ri) cleanedAll.setTo(255, labels == comps[ri].label);
  const double covCleaned = coverRatio(cleanedAll);
  const double covRaw = coverRatio(freeMask);

  // 路径自身是否落在自由空间里 (采样检查, 跨区域跳转不计)
  long pathSamples = 0, pathFree = 0;
  for (size_t i = 1; i < allPoses.size(); ++i) {
    if (regionOfPose[i] != regionOfPose[i - 1]) continue;
    const auto & a = allPoses[i - 1];
    const auto & b = allPoses[i];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    if (len < 1e-9 || len > 2.0) continue;
    const int n = std::max(1, (int)std::ceil(len / res));
    for (int k = 0; k <= n; ++k) {
      const double t = (double)k / n;
      const double x = a.x + (b.x - a.x) * t;
      const double y = a.y + (b.y - a.y) * t;
      const int col = (int)std::lround((x - originX) / res);
      const int row = (int)std::lround(map.height - 1 - (y - originY) / res);
      if (col < 0 || row < 0 || col >= map.width || row >= map.height) { ++pathSamples; continue; }
      ++pathSamples;
      if (cleaned.at<uchar>(row, col)) ++pathFree;
    }
  }
  const double pathInFree = pathSamples > 0 ? (double)pathFree / (double)pathSamples : 0.0;
  const int sharpTurns = coverage_planner::countSharpTurns(allPoses);

  // 更准确的带宽覆盖率: 每个可达格到最近路径点的距离 <= sweep/2
  double covBand = 0.0;
  {
    cv::Mat pathPix = cv::Mat::zeros(map.height, map.width, CV_8UC1);
    cv::Point prev(-1, -1);
    for (const auto & q : allPoses) {
      const cv::Point p(
        (int)std::lround((q.x - originX) / res),
        map.height - 1 - (int)std::lround((q.y - originY) / res));
      if (p.x < 0 || p.y < 0 || p.x >= map.width || p.y >= map.height) { prev = cv::Point(-1, -1); continue; }
      pathPix.at<uchar>(p.y, p.x) = 255;
      if (prev.x >= 0 && std::hypot(p.x - prev.x, p.y - prev.y) < 100) {
        cv::line(pathPix, prev, p, cv::Scalar(255), 1, cv::LINE_8);
      }
      prev = p;
    }
    cv::Mat dist;
    cv::distanceTransform(255 - pathPix, dist, cv::DIST_L2, 5);
    const double rad = 0.5 * sweep / res + 0.5;
    long reachCnt = 0, bandCnt = 0;
    for (int y = 0; y < map.height; ++y) {
      for (int x = 0; x < map.width; ++x) {
        if (!reachU.at<uchar>(y, x)) continue;
        ++reachCnt;
        if (dist.at<float>(y, x) <= rad) ++bandCnt;
      }
    }
    covBand = reachCnt > 0 ? (double)bandCnt / (double)reachCnt : 0.0;
  }

  cv::imwrite(prefix + "_plan.png", overlay);
  cv::imwrite(prefix + "_covered.png", covered);

  // CSV
  {
    std::ofstream out(prefix + "_plan.csv");
    out << "x,y,theta,piece\n";
    for (size_t i = 0; i < allPoses.size(); ++i) {
      out << allPoses[i].x << "," << allPoses[i].y << "," << allPoses[i].theta
          << "," << regionOfPose[i] << "\n";
    }
  }
  // 统计
  {
    std::ofstream out(prefix + "_summary.txt");
    out << "map=" << mapPath << "\n";
    out << "method=" << method << "\n";
    out << "resolution=" << res << "\n";
    out << "sweep_width=" << sweep << "\n";
    out << "half_width=" << halfWidth << "\n";
    out << "turn_radius=" << turnRadius << "\n";
    out << "regions=" << useRegions << "\n";
    out << "pieces=" << pieceId << "\n";
    out << "rooms=" << totalRooms << "\n";
    out << "path_length_m=" << totalLen << "\n";
    out << "poses=" << allPoses.size() << "\n";
    out << "turn_count=" << totalTurns << "\n";
    out << "uturn_count=" << totalUturns << "\n";
    out << "arc_turn_count=" << totalArcs << "\n";
    out << "swath_count=" << totalSwaths << "\n";
    out << "sharp_turns=" << sharpTurns << "\n";
    out << "coverage_reachable=" << covReach * 100.0 << "\n";
    out << "coverage_reachable_band=" << covBand * 100.0 << "\n";
    out << "coverage_cleaned_free=" << covCleaned * 100.0 << "\n";
    out << "coverage_raw_free=" << covRaw * 100.0 << "\n";
    out << "path_in_free=" << pathInFree * 100.0 << "\n";
  }

  std::printf("\n=== TOTAL (%s) ===\n", method.c_str());
  std::printf("regions=%d poses=%zu path=%.1f m sharp_turns=%d (turns=%ld) uturns=%ld arcs=%ld swaths=%ld\n",
              useRegions, allPoses.size(), totalLen, sharpTurns, totalTurns, totalUturns, totalArcs, totalSwaths);
  std::printf("coverage: reachable=%.2f%% band=%.2f%%  cleaned_free=%.2f%%  raw_free=%.2f%%  path_in_free=%.2f%%\n",
              covReach * 100.0, covBand * 100.0, covCleaned * 100.0, covRaw * 100.0, pathInFree * 100.0);
  std::printf("wrote %s_plan.csv %s_plan.png %s_covered.png %s_summary.txt\n", prefix.c_str(), prefix.c_str(), prefix.c_str(), prefix.c_str());
  return 0;
}
