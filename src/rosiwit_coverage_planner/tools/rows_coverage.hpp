// ============================================================================
// rows_coverage.hpp — 方法二: 房间分割 + 整房间弓字
//
// 目的: 多边形 x-monotone 单元分解会把真实地图切成很多小单元, 每个单元单独
// 扫掠, 产生大量 1m 以下的碎 swath 和掉头 (mapB 实测 640 段, 中位数 0.35m).
//
// 这里改成:
//   1. 车心可达区按"门洞"分割成房间 (腐蚀断开 + 多源 BFS 归属)
//   2. 每个房间只用一个扫掠方向 (0° / 90° 两种都算, 取短者)
//   3. 行内被障碍切开的段用最近端贪心连接, 段间用栅格 BFS 绕障
//   4. 房间之间最近邻排序, 用全局可达区连接
//
// 该头文件仅被离线工具包含, 不依赖 ROS.
// ============================================================================
#ifndef ROSIWIT_COVERAGE_TOOLS_ROWS_COVERAGE_HPP_
#define ROSIWIT_COVERAGE_TOOLS_ROWS_COVERAGE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <queue>
#include <utility>
#include <vector>

#include <opencv2/opencv.hpp>

#include "coverage_planner/polygon_coverage_planner.hpp"

namespace mapcov_rows {

using coverage_planner::Pose2D;
using coverage_planner::Vec2;

inline double angleDiff(double a, double b) {
  double d = a - b;
  while (d > M_PI) d -= 2 * M_PI;
  while (d < -M_PI) d += 2 * M_PI;
  return d;
}

// 与规划器无关的“急转”计数: 原地转 (>0.3rad) + 行进中航向突变 (>45°)
inline int countSharpTurns(const std::vector<Pose2D> & poses) {
  int turns = 0;
  for (size_t i = 1; i < poses.size(); ++i) {
    const double dx = poses[i].x - poses[i - 1].x;
    const double dy = poses[i].y - poses[i - 1].y;
    double dt = poses[i].theta - poses[i - 1].theta;
    while (dt > M_PI) dt -= 2 * M_PI;
    while (dt < -M_PI) dt += 2 * M_PI;
    if (std::hypot(dx, dy) < 1e-6) {
      if (std::fabs(dt) > 0.3) ++turns;
    } else if (std::fabs(dt) > M_PI / 4.0) {
      ++turns;
    }
  }
  return turns;
}

struct RowStats {
  double length = 0.0;
  int turns = 0;      // 原地转次数
  int lanes = 0;      // 行数
  int intervals = 0;  // 行内被障碍切开的段数
  int rot_move = 0;   // 连接段里的原地转
  int rot_sweep = 0;  // 行内/行首的原地转
  int bfs_calls = 0;  // 绕障 BFS 次数
  int bfs_points = 0; // BFS 路径拐点数
};

class RowRoute {
public:
  RowRoute(const cv::Mat * mask, double res, double ox, double oy,
           std::vector<Pose2D> * out, RowStats * stats)
  : mask_(mask), res_(res), ox_(ox), oy_(oy), out_(out), stats_(stats),
    W_(mask ? mask->cols : 0), H_(mask ? mask->rows : 0),
    par_(static_cast<size_t>(W_) * static_cast<size_t>(H_), -1),
    seen_(static_cast<size_t>(W_) * static_cast<size_t>(H_), 0) {}

  void setMask(const cv::Mat * m) { mask_ = m; }
  Vec2 cur() const { return cur_; }

  void reset(Vec2 p, double h) {
    started_ = true;
    cur_ = p;
    heading_ = h;
    push(p, h);
  }

  void moveTo(Vec2 target, double endHeading) {
    if (!started_) {
      reset(target, endHeading);
      return;
    }
    const double d = std::hypot(target.x - cur_.x, target.y - cur_.y);
    if (d < 1e-6) {
      rotateTo(endHeading, 1);
      return;
    }
    const double bearing = std::atan2(target.y - cur_.y, target.x - cur_.x);
    if (straightFree(cur_, target)) {
      // 小角度转向直接边走边转, 不插入原地转点; 只有接近反向才原地转
      if (std::fabs(angleDiff(bearing, heading_)) > 2.6) rotateTo(bearing, 1);
      lineTo(target, bearing);
    } else {
      std::vector<cv::Point> path;
      const cv::Point s = worldToCell(cur_);
      const cv::Point g = worldToCell(target);
      if (bfs(s, g, path)) {
        ++stats_->bfs_calls;
        stats_->bfs_points += static_cast<int>(path.size());
        for (size_t i = 1; i < path.size(); ++i) {
          const Vec2 wp = cellToWorld(path[i]);
          const double b = std::atan2(wp.y - cur_.y, wp.x - cur_.x);
          lineTo(wp, b);
        }
      } else {
        if (std::fabs(angleDiff(bearing, heading_)) > 2.6) rotateTo(bearing, 1);
        lineTo(target, bearing);
      }
    }
    rotateTo(endHeading, 1);
  }

  void sweepTo(Vec2 target, double heading) {
    rotateTo(heading);
    lineTo(target, heading);
  }

  void appendPlan(const std::vector<Pose2D> & plan) {
    if (plan.empty()) return;
    for (const auto & p : plan) {
      push(Vec2{p.x, p.y}, p.theta);
    }
    cur_ = Vec2{plan.back().x, plan.back().y};
    heading_ = plan.back().theta;
    started_ = true;
  }

private:
  cv::Point worldToCell(Vec2 p) const {
    return cv::Point(
      static_cast<int>(std::lround((p.x - ox_) / res_ - 0.5)),
      H_ - 1 - static_cast<int>(std::lround((p.y - oy_) / res_ - 0.5)));
  }

  Vec2 cellToWorld(cv::Point c) const {
    return Vec2{ox_ + (c.x + 0.5) * res_, oy_ + (H_ - 1 - c.y + 0.5) * res_};
  }

  bool freeAt(int x, int y) const {
    return mask_ != nullptr && x >= 0 && y >= 0 && x < W_ && y < H_ &&
           (*mask_).at<uchar>(y, x) != 0;
  }

  void push(Vec2 p, double h) {
    if (out_ == nullptr) return;
    if (out_->empty()) {
      out_->push_back(Pose2D{p.x, p.y, h});
      return;
    }
    const auto & last = out_->back();
    const double d = std::hypot(p.x - last.x, p.y - last.y);
    double dh = h - last.theta;
    while (dh > M_PI) dh -= 2 * M_PI;
    while (dh < -M_PI) dh += 2 * M_PI;
    if (d < 1e-9 && std::fabs(dh) < 1e-6) return;
    out_->push_back(Pose2D{p.x, p.y, h});
    stats_->length += d;
  }

  void rotateTo(double h, int kind = 0) {
    double dh = h - heading_;
    while (dh > M_PI) dh -= 2 * M_PI;
    while (dh < -M_PI) dh += 2 * M_PI;
    if (std::fabs(dh) > 0.5) {
      push(cur_, h);
      ++stats_->turns;
      if (kind == 1) ++stats_->rot_move; else ++stats_->rot_sweep;
      heading_ = h;
    }
  }

  void lineTo(Vec2 p, double h) {
    const double len = std::hypot(p.x - cur_.x, p.y - cur_.y);
    if (len < 1e-9) {
      heading_ = h;
      return;
    }
    const double step = std::max(res_ * 0.5, 0.02);
    const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      push(Vec2{cur_.x + (p.x - cur_.x) * t, cur_.y + (p.y - cur_.y) * t}, h);
    }
    cur_ = p;
    heading_ = h;
  }

  bool straightFree(Vec2 a, Vec2 b) const {
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const int n = std::max(1, static_cast<int>(std::ceil(len / (res_ * 0.5))));
    for (int k = 0; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      const cv::Point c = worldToCell(
        Vec2{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t});
      if (!freeAt(c.x, c.y)) return false;
    }
    return true;
  }

  bool bfs(cv::Point s, cv::Point g, std::vector<cv::Point> & out) {
    if (!freeAt(s.x, s.y) || !freeAt(g.x, g.y)) return false;
    ++stamp_;
    std::queue<cv::Point> q;
    q.push(s);
    seen_[static_cast<size_t>(s.y) * W_ + s.x] = stamp_;
    par_[static_cast<size_t>(s.y) * W_ + s.x] = -1;
    const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    bool found = false;
    while (!q.empty()) {
      const cv::Point c = q.front();
      q.pop();
      if (c == g) {
        found = true;
        break;
      }
      for (int k = 0; k < 8; ++k) {
        const int nx = c.x + dx[k];
        const int ny = c.y + dy[k];
        if (!freeAt(nx, ny)) continue;
        const size_t id = static_cast<size_t>(ny) * W_ + nx;
        if (seen_[id] == stamp_) continue;
        if (k >= 4 && (!freeAt(c.x + dx[k], c.y) || !freeAt(c.x, c.y + dy[k]))) {
          continue;  // 不允许对角穿角
        }
        seen_[id] = stamp_;
        par_[id] = static_cast<int>(static_cast<size_t>(c.y) * W_ + c.x);
        q.push(cv::Point(nx, ny));
      }
    }
    if (!found) return false;
    std::vector<cv::Point> rev;
    size_t id = static_cast<size_t>(g.y) * W_ + g.x;
    while (true) {
      rev.push_back(cv::Point(static_cast<int>(id % W_), static_cast<int>(id / W_)));
      const int p = par_[id];
      if (p < 0) break;
      id = static_cast<size_t>(p);
    }
    std::reverse(rev.begin(), rev.end());
    out.clear();
    out.push_back(rev.front());
    size_t i = 0;
    while (i + 1 < rev.size()) {
      size_t j = rev.size() - 1;
      while (j > i + 1 && !straightFree(cellToWorld(rev[i]), cellToWorld(rev[j]))) --j;
      out.push_back(rev[j]);
      i = j;
    }
    return true;
  }

  const cv::Mat * mask_;
  double res_;
  double ox_;
  double oy_;
  std::vector<Pose2D> * out_;
  RowStats * stats_;
  int W_;
  int H_;
  std::vector<int> par_;
  std::vector<int> seen_;
  int stamp_ = 0;
  Vec2 cur_{0.0, 0.0};
  double heading_ = 0.0;
  bool started_ = false;
};

struct RoomRowResult {
  std::vector<Pose2D> poses;
  RowStats stats;
  bool valid = false;
};

// 单房间、单一方向的弓字; 行内被障碍切开的段用最近端贪心连接
inline RoomRowResult planRoomRows(const cv::Mat & roomMask, bool horizontal,
                                 double sweep, double res, int H,
                                 double ox, double oy, Vec2 startHint) {
  RoomRowResult result;
  int x0 = roomMask.cols, x1 = -1, y0 = roomMask.rows, y1 = -1;
  for (int y = 0; y < roomMask.rows; ++y) {
    for (int x = 0; x < roomMask.cols; ++x) {
      if (!roomMask.at<uchar>(y, x)) continue;
      x0 = std::min(x0, x);
      x1 = std::max(x1, x);
      y0 = std::min(y0, y);
      y1 = std::max(y1, y);
    }
  }
  if (x1 < x0 || y1 < y0) return result;

  const int stepPx = std::max(1, static_cast<int>(std::lround(sweep * 0.95 / res)));
  std::vector<int> fixed;
  if (horizontal) {
    for (int y = y0; y <= y1; y += stepPx) fixed.push_back(y);
    if (fixed.empty() || (y1 - fixed.back()) > stepPx / 2) fixed.push_back(y1);
  } else {
    for (int x = x0; x <= x1; x += stepPx) fixed.push_back(x);
    if (fixed.empty() || (x1 - fixed.back()) > stepPx / 2) fixed.push_back(x1);
  }

  // 起点: 离 startHint 最近的房间格
  double best = 1e18;
  cv::Point entry(x0, y0);
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      if (!roomMask.at<uchar>(y, x)) continue;
      const Vec2 w{ox + (x + 0.5) * res, oy + (H - 1 - y + 0.5) * res};
      const double d = std::hypot(w.x - startHint.x, w.y - startHint.y);
      if (d < best) {
        best = d;
        entry = cv::Point(x, y);
      }
    }
  }

  std::vector<Pose2D> out;
  RowRoute route(&roomMask, res, ox, oy, &out, &result.stats);
  const Vec2 entryW{ox + (entry.x + 0.5) * res,
                    oy + (H - 1 - entry.y + 0.5) * res};
  route.reset(entryW, horizontal ? 0.0 : M_PI / 2.0);

  for (int fixedCoord : fixed) {
    std::vector<std::pair<int, int>> spans;
    if (horizontal) {
      int run = -1;
      for (int x = x0; x <= x1 + 1; ++x) {
        const bool ok = x <= x1 && roomMask.at<uchar>(fixedCoord, x) != 0;
        if (ok && run < 0) run = x;
        if (!ok && run >= 0) {
          spans.push_back({run, x - 1});
          run = -1;
        }
      }
    } else {
      int run = -1;
      for (int y = y0; y <= y1 + 1; ++y) {
        const bool ok = y <= y1 && roomMask.at<uchar>(y, fixedCoord) != 0;
        if (ok && run < 0) run = y;
        if (!ok && run >= 0) {
          spans.push_back({run, y - 1});
          run = -1;
        }
      }
    }

    std::vector<std::pair<int, int>> keep;
    for (const auto & s : spans) {
      if ((s.second - s.first + 1) * res >= 0.15) keep.push_back(s);
    }
    if (keep.empty()) continue;
    ++result.stats.lanes;
    result.stats.intervals += static_cast<int>(keep.size());

    std::vector<char> used(keep.size(), 0);
    for (size_t done = 0; done < keep.size(); ++done) {
      int pick = -1;
      bool enterLow = true;
      double bestD = 1e18;
      for (size_t i = 0; i < keep.size(); ++i) {
        if (used[i]) continue;
        Vec2 A, B;
        if (horizontal) {
          A = Vec2{ox + (keep[i].first + 0.5) * res,
                   oy + (H - 1 - fixedCoord + 0.5) * res};
          B = Vec2{ox + (keep[i].second + 0.5) * res,
                   oy + (H - 1 - fixedCoord + 0.5) * res};
        } else {
          A = Vec2{ox + (fixedCoord + 0.5) * res,
                   oy + (H - 1 - keep[i].first + 0.5) * res};
          B = Vec2{ox + (fixedCoord + 0.5) * res,
                   oy + (H - 1 - keep[i].second + 0.5) * res};
        }
        const double dA = std::hypot(route.cur().x - A.x, route.cur().y - A.y);
        const double dB = std::hypot(route.cur().x - B.x, route.cur().y - B.y);
        const double d = std::min(dA, dB);
        if (d < bestD) {
          bestD = d;
          pick = static_cast<int>(i);
          enterLow = (dA <= dB);
        }
      }
      if (pick < 0) break;
      used[pick] = 1;
      const auto & s = keep[pick];
      Vec2 A, B;
      if (horizontal) {
        A = Vec2{ox + (s.first + 0.5) * res, oy + (H - 1 - fixedCoord + 0.5) * res};
        B = Vec2{ox + (s.second + 0.5) * res, oy + (H - 1 - fixedCoord + 0.5) * res};
      } else {
        A = Vec2{ox + (fixedCoord + 0.5) * res, oy + (H - 1 - s.first + 0.5) * res};
        B = Vec2{ox + (fixedCoord + 0.5) * res, oy + (H - 1 - s.second + 0.5) * res};
      }
      const Vec2 enter = enterLow ? A : B;
      const Vec2 exit = enterLow ? B : A;
      const double heading = std::atan2(exit.y - enter.y, exit.x - enter.x);
      route.moveTo(enter, heading);
      route.sweepTo(exit, heading);
    }
  }
  result.poses = out;
  result.valid = !out.empty();
  return result;
}

struct RoomInfo {
  cv::Mat mask;
  double area = 0.0;
};

// 按门洞分割房间: 腐蚀断开 -> 多源 BFS 把可达区归属到最近种子
inline std::vector<RoomInfo> segmentRooms(const cv::Mat & reach, double splitR,
                                          double res) {
  std::vector<RoomInfo> rooms;
  const int splitPx = std::max(0, static_cast<int>(std::lround(splitR / res)));
  if (splitPx <= 0) {
    RoomInfo one;
    one.mask = reach.clone();
    one.area = cv::countNonZero(reach) * res * res;
    rooms.push_back(std::move(one));
    return rooms;
  }
  cv::Mat k = cv::getStructuringElement(
    cv::MORPH_ELLIPSE, cv::Size(2 * splitPx + 1, 2 * splitPx + 1));
  cv::Mat seed;
  cv::erode(reach, seed, k);
  cv::Mat sl, stats, cent;
  const int n = cv::connectedComponentsWithStats(seed, sl, stats, cent, 8);
  if (n <= 1) {
    RoomInfo one;
    one.mask = reach.clone();
    one.area = cv::countNonZero(reach) * res * res;
    rooms.push_back(std::move(one));
    return rooms;
  }

  cv::Mat labels(reach.rows, reach.cols, CV_32SC1, cv::Scalar(0));
  std::queue<cv::Point> q;
  for (int y = 0; y < reach.rows; ++y) {
    for (int x = 0; x < reach.cols; ++x) {
      if (seed.at<uchar>(y, x) && reach.at<uchar>(y, x)) {
        labels.at<int>(y, x) = sl.at<int>(y, x);
        q.push(cv::Point(x, y));
      }
    }
  }
  const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  while (!q.empty()) {
    const cv::Point c = q.front();
    q.pop();
    const int lab = labels.at<int>(c.y, c.x);
    for (int k2 = 0; k2 < 8; ++k2) {
      const int nx = c.x + dx[k2];
      const int ny = c.y + dy[k2];
      if (nx < 0 || ny < 0 || nx >= reach.cols || ny >= reach.rows) continue;
      if (!reach.at<uchar>(ny, nx) || labels.at<int>(ny, nx) != 0) continue;
      labels.at<int>(ny, nx) = lab;
      q.push(cv::Point(nx, ny));
    }
  }

  // 小房间 (门洞/边角碎块) 合并到相邻的大房间, 避免为 0.5m2 的碎块单独规划
  std::vector<int> parent(n);
  std::vector<double> area(n, 0.0);
  for (int i = 0; i < n; ++i) parent[i] = i;
  for (int y = 0; y < reach.rows; ++y) {
    for (int x = 0; x < reach.cols; ++x) {
      const int lab = labels.at<int>(y, x);
      if (lab > 0) area[lab] += res * res;
    }
  }
  auto find = [&](int a) {
    while (parent[a] != a) {
      parent[a] = parent[parent[a]];
      a = parent[a];
    }
    return a;
  };
  const double minRoom = 2.0;
  for (int lab = 1; lab < n; ++lab) {
    if (area[find(lab)] >= minRoom) continue;
    // 统计相邻标签
    std::vector<std::pair<int, int>> adj;  // label, count
    auto bump = [&](int other) {
      if (other <= 0) return;
      int ro = find(other);
      for (auto & a : adj) {
        if (a.first == ro) { ++a.second; return; }
      }
      adj.push_back({ro, 1});
    };
    for (int y = 0; y < reach.rows; ++y) {
      for (int x = 0; x < reach.cols; ++x) {
        if (labels.at<int>(y, x) != lab) continue;
        if (x > 0) bump(labels.at<int>(y, x - 1));
        if (x + 1 < reach.cols) bump(labels.at<int>(y, x + 1));
        if (y > 0) bump(labels.at<int>(y - 1, x));
        if (y + 1 < reach.rows) bump(labels.at<int>(y + 1, x));
      }
    }
    int bestLab = -1;
    int bestCnt = 0;
    for (const auto & a : adj) {
      if (a.first == find(lab)) continue;
      if (a.second > bestCnt) { bestCnt = a.second; bestLab = a.first; }
    }
    if (bestLab >= 0) {
      parent[find(lab)] = find(bestLab);
      area[find(bestLab)] += area[find(lab)];
    }
  }

  std::vector<int> rootToIndex(n, -1);
  for (int lab = 1; lab < n; ++lab) {
    const int root = find(lab);
    if (rootToIndex[root] < 0) {
      rootToIndex[root] = static_cast<int>(rooms.size());
      RoomInfo r;
      r.mask = cv::Mat::zeros(reach.rows, reach.cols, CV_8U);
      rooms.push_back(std::move(r));
    }
    RoomInfo & r = rooms[rootToIndex[root]];
    r.mask.setTo(255, labels == lab);
  }
  for (auto & r : rooms) {
    r.area = cv::countNonZero(r.mask) * res * res;
  }
  // 去掉合并后仍很小的碎块
  rooms.erase(std::remove_if(rooms.begin(), rooms.end(),
    [&](const RoomInfo & r) { return r.area < 1.0; }), rooms.end());
  return rooms;
}
// 房间最近邻排序 + 每房间两种扫掠方向取短者
inline std::vector<Pose2D> planRoomsRows(
  const cv::Mat & reach, double sweep, double res, int H, double ox, double oy,
  double splitR, RowStats * outStats, int * outRooms) {
  std::vector<Pose2D> all;
  std::vector<RoomInfo> rooms = segmentRooms(reach, splitR, res);
  if (outRooms) *outRooms = static_cast<int>(rooms.size());
  if (rooms.empty()) return all;

  RowStats stats;
  RowRoute route(&reach, res, ox, oy, &all, &stats);

  // 起点: 最大房间的质心附近
  size_t first = 0;
  for (size_t i = 1; i < rooms.size(); ++i) {
    if (rooms[i].area > rooms[first].area) first = i;
  }
  Vec2 cur{0.0, 0.0};
  {
    double sx = 0.0, sy = 0.0;
    int cnt = 0;
    for (int y = 0; y < reach.rows; ++y) {
      for (int x = 0; x < reach.cols; ++x) {
        if (rooms[first].mask.at<uchar>(y, x)) {
          sx += x;
          sy += y;
          ++cnt;
        }
      }
    }
    if (cnt > 0) {
      cur = Vec2{ox + (sx / cnt + 0.5) * res, oy + (H - 1 - sy / cnt + 0.5) * res};
    }
  }

  std::vector<char> used(rooms.size(), 0);
  bool firstMove = true;
  for (size_t done = 0; done < rooms.size(); ++done) {
    int pick = -1;
    double best = 1e18;
    for (size_t i = 0; i < rooms.size(); ++i) {
      if (used[i]) continue;
      double dmin = 1e18;
      for (int y = 0; y < reach.rows; ++y) {
        for (int x = 0; x < reach.cols; ++x) {
          if (!rooms[i].mask.at<uchar>(y, x)) continue;
          const Vec2 w{ox + (x + 0.5) * res, oy + (H - 1 - y + 0.5) * res};
          const double d = std::hypot(w.x - cur.x, w.y - cur.y);
          if (d < dmin) dmin = d;
        }
      }
      if (dmin < best) {
        best = dmin;
        pick = static_cast<int>(i);
      }
    }
    if (pick < 0) break;
    used[pick] = 1;

    RoomRowResult horiz = planRoomRows(rooms[pick].mask, true, sweep, res, H, ox, oy, cur);
    RoomRowResult vert = planRoomRows(rooms[pick].mask, false, sweep, res, H, ox, oy, cur);
    const double hs = horiz.valid ? horiz.stats.length + 0.4 * horiz.stats.turns : 1e18;
    const double vs = vert.valid ? vert.stats.length + 0.4 * vert.stats.turns : 1e18;
    const RoomRowResult & bestPlan = (hs <= vs) ? horiz : vert;
    if (!bestPlan.valid) continue;

    const Vec2 entry{bestPlan.poses.front().x, bestPlan.poses.front().y};
    route.setMask(&reach);
    if (firstMove) {
      route.reset(entry, bestPlan.poses.front().theta);
      firstMove = false;
    } else {
      route.moveTo(entry, bestPlan.poses.front().theta);
    }
    route.setMask(&rooms[pick].mask);
    route.appendPlan(bestPlan.poses);
    cur = Vec2{all.back().x, all.back().y};
    stats.turns += bestPlan.stats.turns;
    stats.lanes += bestPlan.stats.lanes;
    stats.intervals += bestPlan.stats.intervals;
    stats.rot_move += bestPlan.stats.rot_move;
    stats.rot_sweep += bestPlan.stats.rot_sweep;
    stats.bfs_calls += bestPlan.stats.bfs_calls;
    stats.bfs_points += bestPlan.stats.bfs_points;
  }
  if (outStats) *outStats = stats;
  return all;
}

}  // namespace mapcov_rows

#endif  // ROSIWIT_COVERAGE_TOOLS_ROWS_COVERAGE_HPP_
