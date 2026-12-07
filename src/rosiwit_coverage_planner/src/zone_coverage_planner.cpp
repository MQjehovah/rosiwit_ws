// ============================================================================
// zone_coverage_planner.cpp — 见 include/coverage_planner/zone_coverage_planner.hpp
// ============================================================================
#include "coverage_planner/zone_coverage_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace coverage_planner {

namespace {

constexpr double kPi = 3.14159265358979323846;

double angleDiff(double a, double b) {
  double d = a - b;
  while (d > kPi) d -= 2.0 * kPi;
  while (d < -kPi) d += 2.0 * kPi;
  return d;
}

double polyLength(const std::vector<Pose2D> & poses) {
  double len = 0.0;
  for (size_t i = 1; i < poses.size(); ++i) {
    len += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  }
  return len;
}

struct RowRouteStats {
  double length = 0.0;
  int rotations = 0;
  int bfs_calls = 0;
  int bfs_points = 0;
};

class RowRoute {
public:
  RowRoute(const GridGeometry & geom, const cv::Mat * mask,
           std::vector<Pose2D> * out, RowRouteStats * stats)
  : geom_(geom), mask_(mask), out_(out), stats_(stats),
    W_(mask ? mask->cols : 0), H_(mask ? mask->rows : 0),
    par_(static_cast<size_t>(W_) * static_cast<size_t>(H_), -1),
    seen_(static_cast<size_t>(W_) * static_cast<size_t>(H_), 0) {}

  void setMask(const cv::Mat * m) { mask_ = m; }
  Vec2 cur() const { return cur_; }

  void reset(const Vec2 & p, double h) {
    started_ = true;
    cur_ = p;
    heading_ = h;
    push(p, h);
  }

  void moveTo(const Vec2 & target, double end_heading) {
    if (!started_) {
      reset(target, end_heading);
      return;
    }
    const double d = std::hypot(target.x - cur_.x, target.y - cur_.y);
    if (d < 1e-6) {
      rotateTo(end_heading);
      return;
    }
    const double bearing = std::atan2(target.y - cur_.y, target.x - cur_.x);
    if (straightFree(cur_, target)) {
      if (std::fabs(angleDiff(bearing, heading_)) > 2.6) rotateTo(bearing);
      lineTo(target, bearing);
    } else {
      std::vector<cv::Point> path;
      if (bfs(geom_.worldToCell(cur_), geom_.worldToCell(target), path)) {
        ++stats_->bfs_calls;
        stats_->bfs_points += static_cast<int>(path.size());
        for (size_t i = 1; i < path.size(); ++i) {
          const Vec2 wp = geom_.cellToWorld(path[i].x, path[i].y);
          const double b = std::atan2(wp.y - cur_.y, wp.x - cur_.x);
          lineTo(wp, b);
        }
      } else {
        if (std::fabs(angleDiff(bearing, heading_)) > 2.6) rotateTo(bearing);
        lineTo(target, bearing);
      }
    }
    rotateTo(end_heading);
  }

  void sweepTo(const Vec2 & target, double heading) {
    rotateTo(heading);
    lineTo(target, heading);
  }

  void appendPlan(const std::vector<Pose2D> & plan) {
    if (plan.empty()) return;
    for (const auto & p : plan) push(Vec2{p.x, p.y}, p.theta);
    cur_ = Vec2{plan.back().x, plan.back().y};
    heading_ = plan.back().theta;
    started_ = true;
  }

private:
  bool freeAt(int x, int y) const {
    return mask_ != nullptr && x >= 0 && y >= 0 && x < W_ && y < H_ &&
           (*mask_).at<uchar>(y, x) != 0;
  }

  void push(const Vec2 & p, double h) {
    if (out_ == nullptr) return;
    if (out_->empty()) {
      out_->push_back(Pose2D{p.x, p.y, h});
      return;
    }
    const auto & last = out_->back();
    const double d = std::hypot(p.x - last.x, p.y - last.y);
    double dh = h - last.theta;
    while (dh > kPi) dh -= 2.0 * kPi;
    while (dh < -kPi) dh += 2.0 * kPi;
    if (d < 1e-9 && std::fabs(dh) < 1e-6) return;
    out_->push_back(Pose2D{p.x, p.y, h});
    stats_->length += d;
  }

  void rotateTo(double h) {
    double dh = h - heading_;
    while (dh > kPi) dh -= 2.0 * kPi;
    while (dh < -kPi) dh += 2.0 * kPi;
    if (std::fabs(dh) > 0.5) {
      push(cur_, h);
      ++stats_->rotations;
      heading_ = h;
    }
  }

  void lineTo(const Vec2 & p, double h) {
    const double len = std::hypot(p.x - cur_.x, p.y - cur_.y);
    if (len < 1e-9) {
      heading_ = h;
      return;
    }
    const double step = std::max(geom_.resolution * 0.5, 0.02);
    const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      push(Vec2{cur_.x + (p.x - cur_.x) * t, cur_.y + (p.y - cur_.y) * t}, h);
    }
    cur_ = p;
    heading_ = h;
  }

  bool straightFree(const Vec2 & a, const Vec2 & b) const {
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const int n = std::max(1, static_cast<int>(std::ceil(len / (geom_.resolution * 0.5))));
    for (int k = 0; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      const cv::Point c = geom_.worldToCell(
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
      while (j > i + 1 &&
             !straightFree(geom_.cellToWorld(rev[i].x, rev[i].y),
                           geom_.cellToWorld(rev[j].x, rev[j].y))) {
        --j;
      }
      out.push_back(rev[j]);
      i = j;
    }
    return true;
  }

  GridGeometry geom_;
  const cv::Mat * mask_;
  std::vector<Pose2D> * out_;
  RowRouteStats * stats_;
  int W_;
  int H_;
  std::vector<int> par_;
  std::vector<int> seen_;
  int stamp_ = 0;
  Vec2 cur_{0.0, 0.0};
  double heading_ = 0.0;
  bool started_ = false;
};

struct ZoneRowPlan {
  std::vector<Pose2D> poses;
  int lanes = 0;
  int intervals = 0;
  int rotations = 0;
  int bfs_calls = 0;
  int bfs_points = 0;
  bool valid = false;
};

ZoneRowPlan planZoneRows(const GridGeometry & geom, const Zone & zone, bool horizontal,
                         double sweep, double overlap, const Vec2 & start_hint) {
  ZoneRowPlan result;
  const cv::Mat & mask = zone.mask;
  if (mask.empty()) return result;
  int x0 = zone.x0, x1 = zone.x1, y0 = zone.y0, y1 = zone.y1;
  if (x1 < x0 || y1 < y0) return result;

  const int stepPx = std::max(1, geom.metersToCells(sweep * (1.0 - overlap)));
  std::vector<int> fixed;
  if (horizontal) {
    for (int y = y0; y <= y1; y += stepPx) fixed.push_back(y);
    if (fixed.empty() || (y1 - fixed.back()) > stepPx / 2) fixed.push_back(y1);
  } else {
    for (int x = x0; x <= x1; x += stepPx) fixed.push_back(x);
    if (fixed.empty() || (x1 - fixed.back()) > stepPx / 2) fixed.push_back(x1);
  }

  // 入口: 分区内离 start_hint 最近的格
  double best = std::numeric_limits<double>::max();
  cv::Point entry(x0, y0);
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      if (!mask.at<uchar>(y, x)) continue;
      const Vec2 w = geom.cellToWorld(x, y);
      const double d = std::hypot(w.x - start_hint.x, w.y - start_hint.y);
      if (d < best) {
        best = d;
        entry = cv::Point(x, y);
      }
    }
  }

  std::vector<Pose2D> out;
  RowRouteStats stats;
  RowRoute route(geom, &mask, &out, &stats);
  route.reset(geom.cellToWorld(entry.x, entry.y), horizontal ? 0.0 : kPi / 2.0);

  for (int fixed_coord : fixed) {
    std::vector<std::pair<int, int>> spans;
    if (horizontal) {
      int run = -1;
      for (int x = x0; x <= x1 + 1; ++x) {
        const bool ok = x <= x1 && mask.at<uchar>(fixed_coord, x) != 0;
        if (ok && run < 0) run = x;
        if (!ok && run >= 0) {
          spans.push_back({run, x - 1});
          run = -1;
        }
      }
    } else {
      int run = -1;
      for (int y = y0; y <= y1 + 1; ++y) {
        const bool ok = y <= y1 && mask.at<uchar>(y, fixed_coord) != 0;
        if (ok && run < 0) run = y;
        if (!ok && run >= 0) {
          spans.push_back({run, y - 1});
          run = -1;
        }
      }
    }

    std::vector<std::pair<int, int>> keep;
    for (const auto & s : spans) {
      if ((s.second - s.first + 1) * geom.resolution >= 0.15) keep.push_back(s);
    }
    if (keep.empty()) continue;
    ++result.lanes;
    result.intervals += static_cast<int>(keep.size());

    std::vector<char> used(keep.size(), 0);
    for (size_t done = 0; done < keep.size(); ++done) {
      int pick = -1;
      bool enter_low = true;
      double best_d = std::numeric_limits<double>::max();
      for (size_t i = 0; i < keep.size(); ++i) {
        if (used[i]) continue;
        Vec2 A, B;
        if (horizontal) {
          A = geom.cellToWorld(keep[i].first, fixed_coord);
          B = geom.cellToWorld(keep[i].second, fixed_coord);
        } else {
          A = geom.cellToWorld(fixed_coord, keep[i].first);
          B = geom.cellToWorld(fixed_coord, keep[i].second);
        }
        const double dA = std::hypot(route.cur().x - A.x, route.cur().y - A.y);
        const double dB = std::hypot(route.cur().x - B.x, route.cur().y - B.y);
        const double d = std::min(dA, dB);
        if (d < best_d) {
          best_d = d;
          pick = static_cast<int>(i);
          enter_low = (dA <= dB);
        }
      }
      if (pick < 0) break;
      used[pick] = 1;
      const auto & s = keep[pick];
      Vec2 A, B;
      if (horizontal) {
        A = geom.cellToWorld(s.first, fixed_coord);
        B = geom.cellToWorld(s.second, fixed_coord);
      } else {
        A = geom.cellToWorld(fixed_coord, s.first);
        B = geom.cellToWorld(fixed_coord, s.second);
      }
      const Vec2 enter = enter_low ? A : B;
      const Vec2 exit = enter_low ? B : A;
      const double heading = std::atan2(exit.y - enter.y, exit.x - enter.x);
      route.moveTo(enter, heading);
      route.sweepTo(exit, heading);
    }
  }

  result.poses = out;
  result.valid = !out.empty();
  result.rotations = stats.rotations;
  result.bfs_calls = stats.bfs_calls;
  result.bfs_points = stats.bfs_points;
  return result;
}

}  // namespace

void countPathTurns(const std::vector<Pose2D> & poses, int * rotations,
                    int * moving_turns) {
  int rot = 0;
  int mov = 0;
  for (size_t i = 1; i < poses.size(); ++i) {
    const double dx = poses[i].x - poses[i - 1].x;
    const double dy = poses[i].y - poses[i - 1].y;
    const double dt = std::fabs(angleDiff(poses[i].theta, poses[i - 1].theta));
    if (std::hypot(dx, dy) < 1e-6) {
      if (dt > 0.3) ++rot;
    } else if (dt > kPi / 4.0) {
      ++mov;
    }
  }
  if (rotations) *rotations = rot;
  if (moving_turns) *moving_turns = mov;
}

int countSharpTurns(const std::vector<Pose2D> & poses) {
  int rot = 0;
  int mov = 0;
  countPathTurns(poses, &rot, &mov);
  return rot + mov;
}

ZonePath ZoneCoveragePlanner::planZone(const Zone & zone,
                                       const ZonePlanConfig & config,
                                       const Vec2 & start_hint) const {
  ZonePath result;
  result.zone_id = zone.id;
  ZoneRowPlan h = planZoneRows(geom_, zone, true, config.sweep_width,
                               config.overlap, start_hint);
  ZoneRowPlan v = planZoneRows(geom_, zone, false, config.sweep_width,
                               config.overlap, start_hint);
  const double hs = h.valid
    ? polyLength(h.poses) + config.turn_penalty * countSharpTurns(h.poses)
    : std::numeric_limits<double>::max();
  const double vs = v.valid
    ? polyLength(v.poses) + config.turn_penalty * countSharpTurns(v.poses)
    : std::numeric_limits<double>::max();
  const ZoneRowPlan & best = (hs <= vs) ? h : v;
  if (!best.valid) return result;

  result.poses = best.poses;
  result.valid = true;
  result.stats.length = polyLength(best.poses);
  countPathTurns(best.poses, &result.stats.rotations, &result.stats.moving_turns);
  result.stats.turns = result.stats.rotations + result.stats.moving_turns;
  result.stats.lanes = best.lanes;
  result.stats.intervals = best.intervals;
  result.stats.bfs_calls = best.bfs_calls;
  result.stats.bfs_points = best.bfs_points;
  return result;
}

ZonePlanResult ZoneCoveragePlanner::planZones(const std::vector<Zone> & zones,
                                              const cv::Mat & reachable,
                                              const ZonePlanConfig & config) const {
  ZonePlanResult result;
  if (zones.empty()) return result;

  // 起点: 最大分区的质心附近
  size_t first = 0;
  for (size_t i = 1; i < zones.size(); ++i) {
    if (zones[i].area > zones[first].area) first = i;
  }

  std::vector<ZonePath> planned(zones.size());
  std::vector<char> used(zones.size(), 0);
  std::vector<Pose2D> all;
  RowRouteStats route_stats;
  RowRoute route(geom_, &reachable, &all, &route_stats);

  Vec2 cur = zones[first].centroid;
  bool first_move = true;

  for (size_t done = 0; done < zones.size(); ++done) {
    // 最近邻: 分区内离 cur 最近的格子
    int pick = -1;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < zones.size(); ++i) {
      if (used[i]) continue;
      double dmin = std::numeric_limits<double>::max();
      const cv::Mat & m = zones[i].mask;
      for (int y = zones[i].y0; y <= zones[i].y1; ++y) {
        for (int x = zones[i].x0; x <= zones[i].x1; ++x) {
          if (!m.at<uchar>(y, x)) continue;
          const Vec2 w = geom_.cellToWorld(x, y);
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

    ZonePath zp = planZone(zones[pick], config, cur);
    if (!zp.valid) continue;

    const Vec2 entry{zp.poses.front().x, zp.poses.front().y};
    if (config.connect_zones && !reachable.empty()) {
      route.setMask(&reachable);
      if (first_move) {
        route.reset(entry, zp.poses.front().theta);
        first_move = false;
      } else {
        route.moveTo(entry, zp.poses.front().theta);
      }
    }
    route.setMask(&zones[pick].mask);
    route.appendPlan(zp.poses);

    result.order.push_back(zones[pick].id);
    result.poses = all;
    cur = Vec2{all.back().x, all.back().y};
    planned[pick] = zp;
  }

  result.zones.clear();
  for (auto & zp : planned) {
    if (zp.valid) result.zones.push_back(zp);
  }
  if (!result.poses.empty()) {
    result.stats.length = polyLength(result.poses);
    countPathTurns(result.poses, &result.stats.rotations, &result.stats.moving_turns);
    result.stats.turns = result.stats.rotations + result.stats.moving_turns;
  }
  for (const auto & zp : result.zones) {
    result.stats.lanes += zp.stats.lanes;
    result.stats.intervals += zp.stats.intervals;
    result.stats.bfs_calls += zp.stats.bfs_calls;
    result.stats.bfs_points += zp.stats.bfs_points;
  }
  result.stats.bfs_calls += route_stats.bfs_calls;
  result.stats.bfs_points += route_stats.bfs_points;
  return result;
}

}  // namespace coverage_planner
