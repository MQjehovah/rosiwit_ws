// ============================================================================
// coverage_grid.cpp — 见 coverage_grid.hpp
// ============================================================================
#include "rosiwit_navigation/nav_core/coverage_grid.hpp"

#include <iostream>

#include <algorithm>
#include <cmath>
#include <limits>
#include <array>
#include <map>
#include <queue>
#include <utility>

namespace rosiwit_navigation
{
namespace core
{
namespace
{

constexpr double kEps = 1e-9;

double normAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

}  // namespace

bool CoverageGrid::initialize(const CostmapGridInfo & info,
                              const std::vector<Pose2D> & polygon,
                              const CoverageConfig & config)
{
  retries_ = 0;
  if (config.cleaning_routes && (!std::isfinite(config.route_budget_ms+config.planning_speed+
      config.planning_yaw_rate) || config.route_budget_ms<0 || config.planning_speed<=0 ||
      config.planning_yaw_rate<=0)) return ready_=false;
  if (!std::isfinite(info.resolution + config.recovery_arm + config.front +
                     config.rear + config.half_width + config.max_turn_curvature) ||
      config.front < 0 || config.rear < 0 || config.half_width < 0 ||
      config.recovery_arm < 0 || config.max_turn_curvature < 0) return ready_ = false;
  if (polygon.size() < 3 || info.width == 0 || info.height == 0 ||
      info.resolution <= 0.0) {
    ready_ = false;
    return false;
  }
  info_ = info;
  config_ = config;
  if (!(config_.sweep_width > 0.0)) { config_.sweep_width = 0.5; }
  if (!(config_.tool_width > 0.0)) { config_.tool_width = config_.sweep_width; }
  if (!std::isfinite(config_.tool_width) || !std::isfinite(config_.tool_offset_x) ||
      !std::isfinite(config_.tool_offset_y) || !std::isfinite(config_.overlap) ||
      config_.overlap < 0 || config_.overlap >= config_.tool_width ||
      !std::isfinite(config_.recovery_width) || config_.recovery_width < 0 ||
      !std::isfinite(config_.recovery_x) || !std::isfinite(config_.recovery_y)) {
    return ready_ = false;
  }
  if (!(config_.obstacle_dilation >= 0.0)) { config_.obstacle_dilation = 0.1; }
  polygon_ = polygon;
  const size_t n = static_cast<size_t>(info_.width) * info_.height;
  cells_.assign(n, CoverageCell::OUTSIDE);
  quality_.assign(config_.quality_feedback || config_.recovery_width > 0 ? n : 0, 0);
  if (config_.post_pass_inspection && !config_.quality_feedback) return ready_ = false;
  inspected_after_.assign(config_.post_pass_inspection ? n : 0,0.);
  first_clean_.clear();
  previous_tools_ = {};
  breakSweep();
  dynamic_.assign(n, 0);
  dynamic_hits_.assign(n, 0);
  inset_.assign(n, 0);
  obstacle_mask_.assign(n, 0);
  unknown_mask_.assign(n, 0);
  covered_history_.assign(n, 0);
  blocked_history_.assign(n, 0);
  blocked_until_.assign(n, 0.0);
  for (unsigned int my = 0; my < info_.height; ++my) {
    for (unsigned int mx = 0; mx < info_.width; ++mx) {
      const double x = info_.origin.position.x + (mx + 0.5) * info_.resolution;
      const double y = info_.origin.position.y + (my + 0.5) * info_.resolution;
      cells_[index(static_cast<int>(mx), static_cast<int>(my))] =
        pointInPolygon(x, y) ? CoverageCell::UNCOVERED : CoverageCell::OUTSIDE;
    }
  }
  // 扫描方向: 区域长边方向优先 (2x1 区域沿 x 扫).
  {
    double min_x = polygon_[0].x, max_x = polygon_[0].x;
    double min_y = polygon_[0].y, max_y = polygon_[0].y;
    for (const auto & p : polygon_) {
      min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
      min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
    }
    scan_vertical_ = (max_y - min_y) > (max_x - min_x);
  }

  // center_inset: 从区域边界做 BFS 距离场, 边界内 inset 米内的格子
  // 不参与目标选择/路径规划, 但仍算在覆盖统计里 (由清扫宽度覆盖).
  if (config_.center_inset > 0.0) {
    const int inset_cells = std::max(1, static_cast<int>(
      std::ceil(config_.center_inset / info_.resolution)));
    std::vector<int> dist(n, -1);
    std::queue<std::pair<int, int>> queue;
    for (unsigned int my = 0; my < info_.height; ++my) {
      for (unsigned int mx = 0; mx < info_.width; ++mx) {
        if (cells_[index(static_cast<int>(mx), static_cast<int>(my))] ==
            CoverageCell::OUTSIDE) {
          dist[index(static_cast<int>(mx), static_cast<int>(my))] = 0;
          queue.push({static_cast<int>(mx), static_cast<int>(my)});
        }
      }
    }
    const int dx[4] = {-1, 0, 1, 0};
    const int dy[4] = {0, -1, 0, 1};
    while (!queue.empty()) {
      const auto [cx, cy] = queue.front();
      queue.pop();
      const int d = dist[index(cx, cy)];
      if (d >= inset_cells) { continue; }
      for (int i = 0; i < 4; ++i) {
        const int nx = cx + dx[i];
        const int ny = cy + dy[i];
        if (!cellInBounds(nx, ny)) { continue; }
        const int nidx = index(nx, ny);
        if (dist[nidx] >= 0) { continue; }
        dist[nidx] = d + 1;
        queue.push({nx, ny});
      }
    }
    for (size_t i = 0; i < n; ++i) {
      if (cells_[i] != CoverageCell::OUTSIDE && dist[i] >= 0 &&
          dist[i] < inset_cells) {
        inset_[i] = 1;
      }
    }
  }
  has_last_pose_ = false;
  ready_ = true;
  return true;
}

bool CoverageGrid::cellInBounds(int mx, int my) const
{
  return mx >= 0 && my >= 0 &&
         mx < static_cast<int>(info_.width) && my < static_cast<int>(info_.height);
}

bool CoverageGrid::worldToCell(double x, double y, int & mx, int & my) const
{
  if (!(info_.resolution > 0.0)) return false;
  const double gx = (x-info_.origin.position.x)/info_.resolution;
  const double gy = (y-info_.origin.position.y)/info_.resolution;
  if (!(gx>=0 && gy>=0 && gx<info_.width && gy<info_.height)) return false;
  mx = static_cast<int>(gx);
  my = static_cast<int>(gy);
  return cellInBounds(mx, my);
}

Pose2D CoverageGrid::cellToWorld(int mx, int my) const
{
  Pose2D p;
  p.x = info_.origin.position.x + (mx + 0.5) * info_.resolution;
  p.y = info_.origin.position.y + (my + 0.5) * info_.resolution;
  return p;
}

bool CoverageGrid::pointInPolygon(double x, double y) const
{
  bool inside = false;
  const size_t n = polygon_.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = polygon_[i].x;
    const double yi = polygon_[i].y;
    const double xj = polygon_[j].x;
    const double yj = polygon_[j].y;
    const bool intersect = ((yi > y) != (yj > y)) &&
      (x < (xj - xi) * (y - yi) / (yj - yi + kEps) + xi);
    if (intersect) { inside = !inside; }
  }
  return inside;
}

void CoverageGrid::markDisk(double x, double y, double radius, CoverageCell state,
                            bool only_uncovered, bool skip_dynamic,
                            double blocked_until)
{
  if (!ready_ || radius <= 0.0) { return; }
  int cx = 0;
  int cy = 0;
  if (!worldToCell(x, y, cx, cy)) { return; }
  const double res = info_.resolution;
  const int cells = std::max(1, static_cast<int>(std::ceil(radius / res)));
  const int r2 = cells * cells;
  for (int dy = -cells; dy <= cells; ++dy) {
    for (int dx = -cells; dx <= cells; ++dx) {
      if (dx * dx + dy * dy > r2) { continue; }
      const int mx = cx + dx;
      const int my = cy + dy;
      if (!cellInBounds(mx, my)) { continue; }
      const int idx = index(mx, my);
      if (cells_[idx] == CoverageCell::OUTSIDE) { continue; }
      if (skip_dynamic && dynamic_[idx] != 0) { continue; }
      if (only_uncovered && cells_[idx] != CoverageCell::UNCOVERED) { continue; }
      if (state == CoverageCell::OBSTACLE &&
          cells_[idx] == CoverageCell::COVERED) {
        continue;
      }
      cells_[idx] = state;
      if (state == CoverageCell::COVERED) {
        covered_history_[idx] = 1;
        blocked_history_[idx] = 0;
        blocked_until_[idx] = 0.0;
      } else if (state == CoverageCell::BLOCKED) {
        // BLOCKED overwrites covered: otherwise updateStaticObstacles()
        // resurrects the cell as COVERED on the next map refresh.
        covered_history_[idx] = 0;
        blocked_history_[idx] = 1;
        blocked_until_[idx] = blocked_until;
      }
    }
  }
}

void CoverageGrid::updateStaticObstacles(const std::vector<int8_t> & map_data)
{
  if (!ready_ || map_data.size() < cells_.size()) { return; }
  obstacle_mask_.assign(cells_.size(), 0);
  unknown_mask_.assign(cells_.size(), 0);
  for (size_t i = 0; i < cells_.size(); ++i) {
    const int v = map_data[i];
    if (v >= 100) obstacle_mask_[i] = 1;
    else if (v < 0) unknown_mask_[i] = 1;
  }
  for (size_t i = 0; i < cells_.size(); ++i) {
    if (cells_[i] == CoverageCell::OUTSIDE) { continue; }
    if (obstacle_mask_[i] != 0) {
      cells_[i] = CoverageCell::OBSTACLE;
      blocked_history_[i] = 0;
      blocked_until_[i] = 0.0;
    } else if (unknown_mask_[i] != 0) {
      cells_[i] = CoverageCell::UNKNOWN;
      blocked_history_[i] = 0;
      blocked_until_[i] = 0.0;
    } else if (blocked_history_[i] != 0 && blocked_until_[i] > 0.0) {
      // Temporary block still active (expireBlocked() clears it).
      cells_[i] = CoverageCell::BLOCKED;
    } else if (covered_history_[i] != 0) {
      cells_[i] = CoverageCell::COVERED;
      blocked_history_[i] = 0;
      blocked_until_[i] = 0.0;
    } else if (blocked_history_[i] != 0) {
      cells_[i] = CoverageCell::BLOCKED;
    } else {
      cells_[i] = CoverageCell::UNCOVERED;
    }
  }
  halo_.clear();
  if (config_.robot_inset > 0.0) {
    halo_.assign(cells_.size(), 0);
    const int hcells = std::max(1, static_cast<int>(
      std::ceil(config_.robot_inset / info_.resolution)));
    std::vector<int> dist(cells_.size(), -1);
    std::queue<std::pair<int, int>> queue;
    for (unsigned int my = 0; my < info_.height; ++my) {
      for (unsigned int mx = 0; mx < info_.width; ++mx) {
        const int idx = index(static_cast<int>(mx), static_cast<int>(my));
        if (obstacle_mask_[idx] || unknown_mask_[idx]) {
          dist[idx] = 0;
          queue.push({static_cast<int>(mx), static_cast<int>(my)});
        }
      }
    }
    const int dx[4] = {-1, 0, 1, 0};
    const int dy[4] = {0, -1, 0, 1};
    while (!queue.empty()) {
      const auto [cx, cy] = queue.front();
      queue.pop();
      const int d = dist[index(cx, cy)];
      if (d >= hcells) { continue; }
      for (int i = 0; i < 4; ++i) {
        const int nx = cx + dx[i];
        const int ny = cy + dy[i];
        if (!cellInBounds(nx, ny)) { continue; }
        const int nidx = index(nx, ny);
        if (dist[nidx] >= 0) { continue; }
        dist[nidx] = d + 1;
        queue.push({nx, ny});
      }
    }
    for (size_t i = 0; i < cells_.size(); ++i) {
      if (cells_[i] != CoverageCell::OUTSIDE && dist[i] > 0 && dist[i] <= hcells) {
        halo_[i] = 1;
      }
    }
  }
}

void CoverageGrid::updateDynamicObstacles(const std::vector<Pose2D> & points,
                                          double inflation)
{
  if (!ready_) { return; }
  dynamic_.assign(cells_.size(), 0);
  dynamic_hits_.assign(cells_.size(), 0);
  const double dilation = inflation >= 0.0 ? inflation : config_.obstacle_dilation;
  if (dilation <= 0.0) { return; }
  const double res = info_.resolution;
  const int cells = std::max(1, static_cast<int>(std::ceil(dilation / res)));
  const int r2 = cells * cells;
  for (const auto & p : points) {
    int cx = 0;
    int cy = 0;
    if (!worldToCell(p.x, p.y, cx, cy)) { continue; }
    dynamic_hits_[index(cx,cy)] = 1;
    for (int dy = -cells; dy <= cells; ++dy) {
      for (int dx = -cells; dx <= cells; ++dx) {
        if (dx * dx + dy * dy > r2) { continue; }
        const int mx = cx + dx;
        const int my = cy + dy;
        if (!cellInBounds(mx, my)) { continue; }
        dynamic_[index(mx, my)] = 1;
      }
    }
  }
}

void CoverageGrid::clearDynamicAround(const Pose2D & pose, double radius)
{
  if (!ready_ || dynamic_.empty() || radius <= 0.0) { return; }
  int cx = 0, cy = 0;
  if (!worldToCell(pose.x, pose.y, cx, cy) || !dynamic_[index(cx,cy)]) return;
  const double res = info_.resolution;
  const int cells = std::max(1, static_cast<int>(std::ceil(radius / res)));
  const int r2 = cells * cells;
  // Relieve inflation only towards increasing clearance. A disk cleared in
  // every direction can send the first connector straight into the obstacle.
  const double body = std::hypot(std::max(config_.front,config_.rear),config_.half_width);
  const int span = cells + static_cast<int>(std::ceil((body + .30) / res));
  std::vector<Pose2D> nearby;
  for (int y=cy-span; y<=cy+span; ++y)
    for (int x=cx-span; x<=cx+span; ++x)
      if (cellInBounds(x,y) && dynamic_hits_[index(x,y)]) nearby.push_back(cellToWorld(x,y));
  for (int dy = -cells; dy <= cells; ++dy) {
    for (int dx = -cells; dx <= cells; ++dx) {
      if (dx * dx + dy * dy > r2) { continue; }
      const int mx = cx + dx;
      const int my = cy + dy;
      if (!cellInBounds(mx, my)) { continue; }
      if (dynamic_hits_[index(mx,my)]) continue;
      const Pose2D q = cellToWorld(mx,my);
      if ((dx || dy) && std::any_of(nearby.begin(),nearby.end(),[&](const Pose2D & hit) {
        return q.distanceTo(hit) < std::min(body + 2*res, pose.distanceTo(hit));
      })) continue;
      dynamic_[index(mx, my)] = 0;
    }
  }
}

void CoverageGrid::updateCovered(const Pose2D & pose)
{
  updateTools(pose, {true, true, false, false});
}

void CoverageGrid::stampTools(const Pose2D & p, const ToolFeedback & f)
{
  const double c = std::cos(p.theta), s = std::sin(p.theta);
  const double res = info_.resolution;
  const double cb = std::cos(p.theta+f.swing), sb = std::sin(p.theta+f.swing);
  const auto visit = [&](double x, double y, double r, bool bar) {
    const double wx = p.x + c*x - s*y, wy = p.y + s*x + c*y;
    const double span = r + res;
    const double gx = (wx - info_.origin.position.x) / res;
    const double gy = (wy - info_.origin.position.y) / res;
    const double pad = span / res;
    if (gx + pad < 0 || gy + pad < 0 || gx - pad > info_.width || gy - pad > info_.height) return;
    const int x0 = static_cast<int>(std::max(0., gx - pad));
    const int y0 = static_cast<int>(std::max(0., gy - pad));
    for (int my = y0; my < static_cast<int>(info_.height) && my <= gy + pad; ++my) {
      for (int mx = x0; mx < static_cast<int>(info_.width) && mx <= gx + pad; ++mx) {
        const double dx = (mx+0.5-gx)*res, dy = (my+0.5-gy)*res;
        if (bar ? (std::fabs(cb*dx+sb*dy) > res*0.5 || std::fabs(cb*dy-sb*dx) > r)
                : (dx*dx + dy*dy > r*r)) continue;
        const int i = index(mx, my);
        if (dynamic_[i] || (cells_[i] != CoverageCell::UNCOVERED &&
                            cells_[i] != CoverageCell::COVERED)) continue;
        if (!inspected_after_.empty()) {
          const double feedback = f.feedback_stamp == 0 ? f.stamp : f.feedback_stamp;
          if (!std::isfinite(f.stamp) || !std::isfinite(feedback) ||
              f.stamp <= 0 || feedback <= 0 || feedback > f.stamp) continue;
          if ((quality_[i] & (AwaitingBrush | Wet)) && feedback <= inspected_after_[i])
            continue;  // no stale tool state may acknowledge a newer defect
        }
        if (bar) {
          if (quality_[i] & Pending) {
            quality_[i] = (quality_[i] & ~Pending) | Collected;
            requireInspection(i,f.stamp);
          }
        } else {
          if (f.brushing) {
            if (!inspected_after_.empty() && (quality_[i] & AwaitingBrush)) {
              quality_[i] &= ~AwaitingBrush;
              requireInspection(i,f.stamp);
            } else if (cells_[i] == CoverageCell::UNCOVERED) {
              requireInspection(i,f.stamp);
            }
            cells_[i] = CoverageCell::COVERED;
            covered_history_[i] = 1;
          }
          if (f.spraying && config_.recovery_width > 0) {
            requireInspection(i,f.stamp);
            quality_[i] = (quality_[i] & ~Collected) | Pending;
          }
        }
      }
    }
  };
  // Collect first. Simultaneous new spray can never certify this cell as collected.
  if (f.collecting && config_.recovery_width > 0)
    visit(config_.recovery_x + config_.recovery_arm*(1-std::cos(f.swing)),
          config_.recovery_y - config_.recovery_arm*std::sin(f.swing),
          config_.recovery_width*0.5, true);
  if (f.brushing || f.spraying)
    visit(config_.tool_offset_x, config_.tool_offset_y, config_.tool_width*0.5, false);
}

void CoverageGrid::updateTools(const Pose2D & pose, const ToolFeedback & f)
{
  if (!ready_ || !f.valid || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
      !std::isfinite(pose.theta) || !std::isfinite(f.swing)) {
    breakSweep();
    return;
  }
  // Only interpolate channels known active at both ends.
  if (has_last_pose_) {
    ToolFeedback both{true, f.brushing && previous_tools_.brushing,
      f.spraying && previous_tools_.spraying, f.collecting && previous_tools_.collecting};
    both.stamp = f.stamp;
    both.feedback_stamp = f.feedback_stamp;
    const double radius = std::max(std::hypot(config_.tool_offset_x, config_.tool_offset_y),
        std::hypot(config_.recovery_x, config_.recovery_y) + config_.recovery_width*0.5);
    const double angle = std::remainder(pose.theta - last_pose_.theta, 2*M_PI);
    const double swing = std::remainder(f.swing-previous_tools_.swing,2*M_PI);
    const double travel = pose.distanceTo(last_pose_) +
      (radius+2*config_.recovery_arm)*std::fabs(angle) +
      (config_.recovery_arm+config_.recovery_width*.5)*std::fabs(swing);
    const double steps = std::ceil(2*travel/info_.resolution);
    if (steps > 1 && steps < 10000) {
      for (int k = 1; k < static_cast<int>(steps); ++k) {
        const double u = k/steps;
        both.swing = previous_tools_.swing + u*swing;
        stampTools({last_pose_.x + u*(pose.x-last_pose_.x),
                    last_pose_.y + u*(pose.y-last_pose_.y), last_pose_.theta+u*angle}, both);
      }
    }
  }
  stampTools(pose, f);
  last_pose_ = pose;
  previous_tools_ = f;
  has_last_pose_ = true;
}

void CoverageGrid::requireInspection(int i, double stamp)
{
  if (inspected_after_.empty()) return;
  quality_[i] = (quality_[i] & ~Verified) | NeedsInspection;
  first_clean_.erase(i);
  if (std::isfinite(stamp) && stamp>0)
    inspected_after_[i] = std::max(inspected_after_[i],stamp);
}

bool CoverageGrid::observeDefect(const Pose2D & point, bool water, double stamp)
{
  int x, y;
  if (!ready_ || !config_.quality_feedback || quality_.empty() ||
      !std::isfinite(point.x) || !std::isfinite(point.y) ||
      !worldToCell(point.x, point.y, x, y)) return false;
  const int i = index(x, y);
  if (dynamic_[i]) return false;
  auto & q = quality_[i];
  if (!inspected_after_.empty() &&
      (!std::isfinite(stamp) || stamp<=0 || stamp<inspected_after_[i])) return false;
  if (water && (q & Retried) && cells_[i] == CoverageCell::UNCOVERED) {
    // A later wet observation vetoes an already scheduled dirt retry.
    cells_[i] = CoverageCell::COVERED;
    covered_history_[i] = 1;
  }
  if (cells_[i] != CoverageCell::COVERED) return false;
  requireInspection(i,stamp);
  q &= ~Verified;
  if (water) {
    q = (q & ~Collected) | Wet | Pending;
    return false;
  }
  q |= Dirt;
  // A pair of clean frames cannot close an unserviced or over-budget defect.
  if (!inspected_after_.empty()) q |= AwaitingBrush;
  if (!config_.resweep_dirt || (q & (Retried | Pending | Wet))) return false;
  if (retries_ >= config_.retry_limit) return false;
  ++retries_;
  q |= Retried;
  cells_[i] = CoverageCell::UNCOVERED;
  covered_history_[i] = 0;
  return true;
}

bool CoverageGrid::confirmClean(const Pose2D & p, double stamp)
{
  int x, y;
  if (!ready_ || quality_.empty() || !std::isfinite(p.x+p.y) ||
      !worldToCell(p.x,p.y,x,y)) return false;
  const int i = index(x,y);
  auto & q = quality_[i];
  if (dynamic_[i] || cells_[i] != CoverageCell::COVERED || (q & Pending)) return false;
  if (!inspected_after_.empty()) {
    if (!(q & NeedsInspection) || (q & AwaitingBrush) || !std::isfinite(stamp) ||
        inspected_after_[i]<=0 ||
        stamp <= inspected_after_[i]) return false;
    auto & first=first_clean_[i];
    if (first==0 || stamp-first>1.) { first=stamp; return false; }
    if (stamp-first<.08) return false;
    first_clean_.erase(i);
    inspected_after_[i]=stamp;
  } else if (!(q & (Wet|Dirt))) return false;
  q = (q & ~(Wet|Dirt|NeedsInspection)) | Verified;
  return true;
}

CleaningStats CoverageGrid::cleaningStats() const
{
  CleaningStats stats;
  for (const auto bits : quality_) {
    stats.pending += !!(bits & Pending);
    stats.collected += !!(bits & Collected);
    stats.wet_alerts += !!(bits & Wet);
    stats.dirt_alerts += !!(bits & Dirt);
    stats.retries += !!(bits & Retried);
    stats.verified += !!(bits & Verified);
    stats.unresolved += !!(bits & (Wet|Dirt|NeedsInspection));
  }
  return stats;
}

void CoverageGrid::resetPose(const Pose2D & pose)
{
  last_pose_ = pose;
  has_last_pose_ = true;
  previous_tools_ = {true, true, false, false};
}

bool CoverageGrid::passable(int mx, int my, bool avoid_dynamic) const
{
  if (!cellInBounds(mx, my)) { return false; }
  const int idx = index(mx, my);
  if (inset_[idx] != 0) { return false; }
  if (!halo_.empty() && halo_[idx] != 0) { return false; }   // 车体半径内不进
  if (avoid_dynamic && dynamic_[idx] != 0) { return false; }
  const CoverageCell cell = cells_[idx];
  return cell == CoverageCell::UNCOVERED || cell == CoverageCell::COVERED;
}

bool CoverageGrid::bfsStartCell(const Pose2D & pose, int & mx, int & my) const
{
  if (!worldToCell(pose.x, pose.y, mx, my)) { return false; }
  if (passable(mx, my, false)) { return true; }
  // 起点在障碍/边界上时, 在附近找最近的可通行格.
  // 半径 2.5m: 车体偶尔冲出区域边界 (控制超调) 时还能把清扫拉回来,
  // 以前 1m 会直接判定"无路可走" -> 整个覆盖任务提前结束.
  const int radius = std::max(1, static_cast<int>(std::ceil(2.5 / info_.resolution)));
  double best = std::numeric_limits<double>::max();
  int best_x = -1;
  int best_y = -1;
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      const int nx = mx + dx;
      const int ny = my + dy;
      if (!passable(nx, ny, false)) { continue; }
      const double d = static_cast<double>(dx * dx + dy * dy);
      if (d < best) { best = d; best_x = nx; best_y = ny; }
    }
  }
  if (best_x < 0) { return false; }
  mx = best_x;
  my = best_y;
  return true;
}

bool CoverageGrid::bfsReach(const Pose2D & pose, bool avoid_dynamic,
                            std::vector<uint8_t> * visited) const
{
  if (!ready_) { return false; }
  int sx = 0;
  int sy = 0;
  if (!bfsStartCell(pose, sx, sy)) {
    int wx = 0;
    int wy = 0;
    const bool in_map = worldToCell(pose.x, pose.y, wx, wy);
    std::cout << "[CovGrid] bfsStartCell failed: pose=(" << pose.x << ","
              << pose.y << ") in_map=" << (in_map ? 1 : 0);
    if (in_map) {
      std::cout << " cell=(" << wx << "," << wy << ") state="
                << static_cast<int>(cells_[index(wx, wy)]);
    }
    std::cout << std::endl;
    return false;
  }
  const size_t n = cells_.size();
  std::vector<uint8_t> seen(n, 0);
  std::queue<std::pair<int, int>> queue;
  queue.push({sx, sy});
  seen[index(sx, sy)] = 1;
  bool found_uncovered = false;
  const int dx[4] = {-1, 0, 1, 0};
  const int dy[4] = {0, -1, 0, 1};
  while (!queue.empty()) {
    const auto [cx, cy] = queue.front();
    queue.pop();
    const int idx = index(cx, cy);
    if (cells_[idx] == CoverageCell::UNCOVERED) { found_uncovered = true; }
    for (int i = 0; i < 4; ++i) {
      const int nx = cx + dx[i];
      const int ny = cy + dy[i];
      if (!cellInBounds(nx, ny)) { continue; }
      const int nidx = index(nx, ny);
      if (seen[nidx] != 0) { continue; }
      if (!passable(nx, ny, avoid_dynamic)) { continue; }
      seen[nidx] = 1;
      queue.push({nx, ny});
    }
  }
  if (visited != nullptr) { *visited = std::move(seen); }
  return found_uncovered;
}

bool CoverageGrid::nearestUncovered(const Pose2D & pose, Pose2D & target,
                                    bool avoid_dynamic) const
{
  if (!ready_) { return false; }
  int sx = 0;
  int sy = 0;
  if (!bfsStartCell(pose, sx, sy)) { return false; }
  std::vector<uint8_t> seen(cells_.size(), 0);
  std::queue<std::pair<int, int>> queue;
  queue.push({sx, sy});
  seen[index(sx, sy)] = 1;
  const int dx[4] = {-1, 0, 1, 0};
  const int dy[4] = {0, -1, 0, 1};
  while (!queue.empty()) {
    const auto [cx, cy] = queue.front();
    queue.pop();
    const int idx = index(cx, cy);
    if (cells_[idx] == CoverageCell::UNCOVERED) {
      const Pose2D p = cellToWorld(cx, cy);
      target.x = p.x;
      target.y = p.y;
      target.theta = 0.0;
      return true;
    }
    for (int i = 0; i < 4; ++i) {
      const int nx = cx + dx[i];
      const int ny = cy + dy[i];
      if (!cellInBounds(nx, ny)) { continue; }
      const int nidx = index(nx, ny);
      if (seen[nidx] != 0) { continue; }
      if (!passable(nx, ny, avoid_dynamic)) { continue; }
      seen[nidx] = 1;
      queue.push({nx, ny});
    }
  }
  return false;
}

bool CoverageGrid::farthestUncovered(const Pose2D & pose, Pose2D & target,
                                     double max_distance, bool avoid_dynamic) const
{
  if (!ready_ || max_distance <= 0.0) {
    return nearestUncovered(pose, target, avoid_dynamic);
  }
  int sx = 0;
  int sy = 0;
  if (!bfsStartCell(pose, sx, sy)) { return false; }
  const int max_cells = std::max(1, static_cast<int>(
    std::ceil(max_distance / info_.resolution)));
  std::vector<int> depth(cells_.size(), -1);
  std::queue<std::pair<int, int>> queue;
  queue.push({sx, sy});
  depth[index(sx, sy)] = 0;
  int best_depth = -1;
  int best_x = -1;
  int best_y = -1;
  const int dx[4] = {-1, 0, 1, 0};
  const int dy[4] = {0, -1, 0, 1};
  while (!queue.empty()) {
    const auto [cx, cy] = queue.front();
    queue.pop();
    const int d = depth[index(cx, cy)];
    if (cells_[index(cx, cy)] == CoverageCell::UNCOVERED) {
      if (d <= max_cells && d > best_depth) {
        best_depth = d;
        best_x = cx;
        best_y = cy;
      }
    }
    if (d >= max_cells) { continue; }
    for (int i = 0; i < 4; ++i) {
      const int nx = cx + dx[i];
      const int ny = cy + dy[i];
      if (!cellInBounds(nx, ny)) { continue; }
      const int nidx = index(nx, ny);
      if (depth[nidx] >= 0) { continue; }
      if (!passable(nx, ny, avoid_dynamic)) { continue; }
      depth[nidx] = d + 1;
      queue.push({nx, ny});
    }
  }
  if (best_x < 0) { return false; }
  const Pose2D p = cellToWorld(best_x, best_y);
  target.x = p.x;
  target.y = p.y;
  target.theta = 0.0;
  return true;
}

// 按固定行距生成平行行 (boustrophedon), 在机器人可达集合里挑离它最近、
// 且长度够跟的一行; 端点按 passable 裁剪.
//
// 旧实现是"从最近的未覆盖格做 BFS 找种子再沿轴扩展": 在区域边缘会啃出
// 只有 3 个点的碎行 (row=(1.49,0.66)->(1.39,0.66)), approach 又判
// Goal in obstacle, 于是同一位置反复重试 -> 覆盖率卡在 10~30%.
bool CoverageGrid::nextCoverageSegment(const Pose2D & pose, double max_length,
                                       std::vector<Pose2D> & segment) const
{
  segment.clear();
  if (!ready_ || polygon_.size() < 3) { return false; }

  int sx = 0;
  int sy = 0;
  if (!bfsStartCell(pose, sx, sy)) { return false; }

  // ---- 1) 机器人可达格集合: 只在可达集合里选行, 避免"可行但到不了" ----
  const size_t n = cells_.size();
  std::vector<uint8_t> reach(n, 0);
  const int ddx[4] = {-1, 0, 1, 0};
  const int ddy[4] = {0, -1, 0, 1};
  {
    std::queue<std::pair<int, int>> queue;
    queue.push({sx, sy});
    reach[index(sx, sy)] = 1;
    while (!queue.empty()) {
      const auto [cx, cy] = queue.front();
      queue.pop();
      for (int i = 0; i < 4; ++i) {
        const int nx = cx + ddx[i];
        const int ny = cy + ddy[i];
        if (!cellInBounds(nx, ny)) { continue; }
        const int nidx = index(nx, ny);
        if (reach[nidx] != 0) { continue; }
        if (!passable(nx, ny, true)) { continue; }
        reach[nidx] = 1;
        queue.push({nx, ny});
      }
    }
  }

  // ---- 2) 区域 bbox ----
  int bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;
  if (!worldToCell(polygon_[0].x, polygon_[0].y, bx0, by0)) { return false; }
  bx1 = bx0;
  by1 = by0;
  for (const auto & p : polygon_) {
    int mx = 0, my = 0;
    if (!worldToCell(p.x, p.y, mx, my)) { continue; }
    bx0 = std::min(bx0, mx);
    bx1 = std::max(bx1, mx);
    by0 = std::min(by0, my);
    by1 = std::max(by1, my);
  }
  const int rows_lo = scan_vertical_ ? bx0 : by0;
  const int rows_hi = scan_vertical_ ? bx1 : by1;
  const int cols_lo = scan_vertical_ ? by0 : bx0;
  const int cols_hi = scan_vertical_ ? by1 : bx1;
  const int row_step = std::max(1, static_cast<int>(
    std::floor(config_.tool_width / info_.resolution + 1e-9)));
  // 行线不要贴着区域 bbox 边界: 贴边时机器人一路压线, 频繁触发"出界限速"
  // (实测平均速度只有 0.107 m/s, 预期 0.45). 内缩半个清扫宽度, 外圈由
  // sweep_width/2 的清扫盘覆盖, 不会漏.
  const int row_margin = std::max(1, static_cast<int>(
    std::lround(0.5 * config_.sweep_width / info_.resolution)));
  const int r_lo = rows_lo + row_margin;
  const int r_hi = rows_hi - row_margin;

  // ---- 3) 挑行: 有"可达且未覆盖"格子的行, 取离机器人最近的;
  //         优先长度够跟的 (>= 0.3m), 碎行只在没有别的选择时才用 ----
  const double kMinUsableLen = 0.30;
  int best_row = -1;
  double best_score = 0.0;
  bool best_long = false;
  const int anchor_row = scan_vertical_ ? sx : sy;
  int phase = (anchor_row - r_lo) % row_step;
  if (phase < 0) phase += row_step;
  for (int r = r_lo + phase; r <= r_hi; r += row_step) {
    int lo_c = -1;
    int hi_c = -1;
    for (int c = cols_lo; c <= cols_hi; ++c) {
      const int mx = scan_vertical_ ? r : c;
      const int my = scan_vertical_ ? c : r;
      const int idx = index(mx, my);
      if (cells_[idx] == CoverageCell::UNCOVERED && reach[idx] != 0) {
        if (lo_c < 0) { lo_c = c; }
        hi_c = c;
      }
    }
    if (lo_c < 0) { continue; }
    const double len = (hi_c - lo_c) * info_.resolution;
    const bool usable = (len >= kMinUsableLen);
    if (best_row >= 0 && best_long && !usable) { continue; }   // 已有的更好
    const double row_world = scan_vertical_
      ? cellToWorld(r, 0).x : cellToWorld(0, r).y;
    const double dist = std::fabs((scan_vertical_ ? pose.x : pose.y) - row_world);
    if (best_row < 0 || (usable && !best_long) ||
        (usable == best_long && dist < best_score)) {
      best_row = r;
      best_score = dist;
      best_long = usable;
    }
  }
  // 兜底: 固定行线之间可能残留条带 (行距 0.4m, 清扫盘刚好相切, 边缘会有
  // 几格漏掉 — 实测剩 0.23 m2 / 3%). 这时退回到"最近的可达未覆盖格"临时
  // 定一行, 保证整体能收尾, 而不是留下一条缝隙直到超时.
  if (best_row < 0) {
    int seed_x = -1;
    int seed_y = -1;
    double best_d2 = std::numeric_limits<double>::max();
    for (int my = by0; my <= by1; ++my) {
      for (int mx = bx0; mx <= bx1; ++mx) {
        const int idx = index(mx, my);
        if (cells_[idx] != CoverageCell::UNCOVERED || reach[idx] == 0) { continue; }
        const double ddx = mx - sx;
        const double ddy = my - sy;
        const double d2 = ddx * ddx + ddy * ddy;
        if (d2 < best_d2) { best_d2 = d2; seed_x = mx; seed_y = my; }
      }
    }
    if (seed_x >= 0) {
      best_row = scan_vertical_ ? seed_x : seed_y;
    }
  }

  if (best_row < 0) {
    // 诊断: 为什么没有可选的行 (可达集合被什么截断)
    size_t reach_n = 0;
    size_t unc_reach = 0;
    for (size_t i = 0; i < n; ++i) {
      if (reach[i] != 0) {
        ++reach_n;
        if (cells_[i] == CoverageCell::UNCOVERED) { ++unc_reach; }
      }
    }
    std::cout << "[CovGrid] no row: reach=" << reach_n
              << " uncovered_reachable=" << unc_reach
              << " dynamic=" << dynamicCount()
              << " rows=" << rows_lo << ".." << rows_hi
              << " step=" << row_step
              << " start=(" << sx << "," << sy << ")"
              << " state=" << static_cast<int>(cells_[index(sx, sy)]) << std::endl;
    return false;
  }

  // ---- 4) 该行上覆盖 [最左, 最右] 的未覆盖可达格, 端点按 passable 外扩 ----
  int lo = -1;
  int hi = -1;
  for (int c = cols_lo; c <= cols_hi; ++c) {
    const int mx = scan_vertical_ ? best_row : c;
    const int my = scan_vertical_ ? c : best_row;
    const int idx = index(mx, my);
    if (cells_[idx] == CoverageCell::UNCOVERED && reach[idx] != 0) {
      if (lo < 0) { lo = c; }
      hi = c;
    }
  }
  if (lo < 0) { return false; }

  // 外扩到清扫半径内 (让清扫盘盖住端点格), 但只能在 passable 上
  const int grow = std::max(0, static_cast<int>(
    std::lround(config_.sweep_width * 0.5 / info_.resolution)) - 1);
  for (int k = 1; k <= grow; ++k) {
    const int c = lo - k;
    if (c < cols_lo) { break; }
    const int mx = scan_vertical_ ? best_row : c;
    const int my = scan_vertical_ ? c : best_row;
    if (!passable(mx, my, true)) { break; }
    lo = c;
  }
  for (int k = 1; k <= grow; ++k) {
    const int c = hi + k;
    if (c > cols_hi) { break; }
    const int mx = scan_vertical_ ? best_row : c;
    const int my = scan_vertical_ ? c : best_row;
    if (!passable(mx, my, true)) { break; }
    hi = c;
  }

  const Pose2D a = cellToWorld(scan_vertical_ ? best_row : lo,
                               scan_vertical_ ? lo : best_row);
  const Pose2D b = cellToWorld(scan_vertical_ ? best_row : hi,
                               scan_vertical_ ? hi : best_row);
  const bool near_a = pose.distanceTo(a) <= pose.distanceTo(b);
  Pose2D from = near_a ? a : b;
  Pose2D to = near_a ? b : a;

  // 已经在这一行上时, 从投影点直接往远端扫, 不要先退回行端
  const double perp = scan_vertical_ ? std::fabs(pose.x - a.x) : std::fabs(pose.y - a.y);
  if (perp <= config_.sweep_width * 0.6) {
    const double lo_w = scan_vertical_ ? std::min(a.y, b.y) : std::min(a.x, b.x);
    const double hi_w = scan_vertical_ ? std::max(a.y, b.y) : std::max(a.x, b.x);
    const double along = scan_vertical_ ? pose.y : pose.x;
    if (along > lo_w - info_.resolution && along < hi_w + info_.resolution) {
      Pose2D projected;
      if (scan_vertical_) {
        projected = Pose2D(a.x, std::max(lo_w, std::min(hi_w, along)), 0.0);
      } else {
        projected = Pose2D(std::max(lo_w, std::min(hi_w, along)), a.y, 0.0);
      }
      const double da = projected.distanceTo(a);
      const double db = projected.distanceTo(b);
      if (std::max(da, db) > info_.resolution) {
        from = projected;
        to = db > da ? b : a;
      }
    }
  }
  from.theta = std::atan2(to.y - from.y, to.x - from.x);
  const double length = from.distanceTo(to);
  if (length < info_.resolution) { return false; }

  const int steps = std::max(1, static_cast<int>(std::ceil(length / info_.resolution)));
  const double limit = (max_length > 0.0) ? max_length : length;
  double traveled = 0.0;
  Pose2D prev = from;
  segment.push_back(from);
  for (int i = 1; i <= steps; ++i) {
    const double ratio = static_cast<double>(i) / static_cast<double>(steps);
    Pose2D p;
    p.x = from.x + ratio * (to.x - from.x);
    p.y = from.y + ratio * (to.y - from.y);
    p.theta = std::atan2(to.y - from.y, to.x - from.x);
    traveled += prev.distanceTo(p);
    prev = p;
    if (traveled > limit) {
      const double over = traveled - limit;
      const double seg = std::max(1e-6, prev.distanceTo(segment.back()));
      p.x -= (p.x - segment.back().x) * (over / std::max(seg, 1e-6));
      p.y -= (p.y - segment.back().y) * (over / std::max(seg, 1e-6));
      segment.push_back(p);
      break;
    }
    segment.push_back(p);
  }
  return segment.size() >= 2;
}


// ============================================================
// 一次生成剩余整条覆盖路线 (boustrophedon)
//   参考 fields2cover: SwathGenerator (headland 内缩的平行行) + Route (排序/连接)
//   参考 opennav_coverage: 一次出完整 route, 再交给控制器跟踪
// 点序即执行序; 位置与前一点相同的点 = "在该点原地转到该点朝向".
// ============================================================
bool CoverageGrid::centerLineClear(const Pose2D & a, const Pose2D & b) const
{
  int x, y, end_x, end_y;
  if (!ready_ || !std::isfinite(a.x+a.y+b.x+b.y) ||
      !worldToCell(a.x,a.y,x,y) || !worldToCell(b.x,b.y,end_x,end_y) ||
      !passable(x,y,true)) return false;
  // Traverse grid boundaries exactly. Uniform half-cell sampling can miss
  // an arbitrarily short crossing near a corner of an inflated obstacle.
  const int sx = end_x > x ? 1 : -1, sy = end_y > y ? 1 : -1;
  const double dx = std::fabs(b.x-a.x), dy = std::fabs(b.y-a.y);
  const double r = info_.resolution;
  double bx = std::fabs(info_.origin.position.x + (x+(sx>0))*r - a.x);
  double by = std::fabs(info_.origin.position.y + (y+(sy>0))*r - a.y);
  while (x != end_x || y != end_y) {
    const double diff = bx*dy - by*dx;
    if (x != end_x && y != end_y && std::fabs(diff) <= 1e-12) {
      if (!passable(x+sx,y,true) || !passable(x,y+sy,true)) return false;
      x += sx; bx += r;
      y += sy; by += r;
    } else if (y == end_y || (x != end_x && diff < 0)) {
      x += sx; bx += r;
    } else {
      y += sy; by += r;
    }
    if (!passable(x,y,true)) return false;
  }
  return true;
}

bool CoverageGrid::sweptClear(const Pose2D & a, const Pose2D & b) const
{
  if (!ready_ || !std::isfinite(a.x+a.y+a.theta+b.x+b.y+b.theta)) return false;
  const double r = info_.resolution;
  const double front = config_.front, rear = config_.rear, half = config_.half_width;
  const double radius = std::hypot(std::max(front,rear),half);
  if (radius == 0) return true;
  const double da = std::remainder(b.theta-a.theta,2*M_PI);
  const double travel = a.distanceTo(b)+radius*std::fabs(da);
  if (travel/r > 50000 || radius/r > 1000) return false;
  const int steps = std::max(1,static_cast<int>(std::ceil(2*travel/r)));
  // Every material point moves at most travel/(2*steps) to its closest
  // sample. Inflate by this plus the projected half-cell on both axes.
  for (int k=0; k<=steps; ++k) {
    const double u = double(k)/steps;
    const double x = a.x+u*(b.x-a.x), y = a.y+u*(b.y-a.y);
    int mx, my;
    if (!worldToCell(x,y,mx,my)) return false;
    const double c = std::cos(a.theta+u*da), s = std::sin(a.theta+u*da);
    const double pad = .5*r*(std::fabs(c)+std::fabs(s)) + travel/(2*steps);
    const int span = static_cast<int>(std::ceil((radius+2*pad)/r));
    for (int j=my-span; j<=my+span; ++j) {
      for (int i=mx-span; i<=mx+span; ++i) {
        if (cellInBounds(i,j)) {
          const int n = index(i,j);
          // 不把 OUTSIDE/inset/BLOCKED/dynamic 当硬障碍: 边环拐角/原地转向
          // 时矩形车角允许短暂扫出 App 区域; BLOCKED 与动态层是带足印余量
          // 的规划禁行包络, 路线中心已由 passable 避开, 车体扫到包络边缘
          // 不应让整条路线被判无效 (否则标记一条 blocked 后 buildRoute 恒失败).
          // Only actual returns are hard obstacles. The inflation already
          // includes the body radius and belongs to the centerline check.
          if (!obstacle_mask_[n] && !unknown_mask_[n] && !dynamic_hits_[n]) continue;
        }
        const double dx = info_.origin.position.x+(i+.5)*r-x;
        const double dy = info_.origin.position.y+(j+.5)*r-y;
        const double along = c*dx+s*dy;
        if (along >= -rear-pad && along <= front+pad && std::fabs(c*dy-s*dx) <= half+pad)
          return false;
      }
    }
  }
  return true;
}

bool CoverageGrid::buildRoute(const Pose2D & pose, std::vector<Pose2D> & route,
                              std::vector<CleaningLeg> * legs, OrderReport * report,
                              const WorkPreview & preview) const
{
  using Clock = std::chrono::steady_clock;
  const auto start=Clock::now();
  auto elapsed=[&] { return std::chrono::duration<double,std::milli>(Clock::now()-start).count(); };
  OrderReport best;
  route.clear();
  if (legs) legs->clear();
  const double budget=std::clamp(config_.route_budget_ms,0.,2000.);
  const double width=std::max(.001,config_.tool_width);
  int evaluated=0;
  bool expired=false;
  double best_cost=std::numeric_limits<double>::infinity();
  double baseline_area=0.;
  // bit 0: perpendicular sweep, bit 1: opposite entry, bit 2: longer
  // straight runouts in the headland. Always evaluate the legacy route.
  for (int variant : {0,4,1,5,2,3,6,7}) {
    if (variant && !config_.cleaning_routes) break;
    if ((variant&4) && (!preview || config_.headland_width<=0)) continue;
    if (variant && elapsed()>=budget) { expired=true; break; }
    OrderReport candidate;
    std::vector<Pose2D> path;
    std::vector<CleaningLeg> labels;
    bool ok=buildRouteImpl(pose,path,&labels,config_.joint_order && !(variant&2),candidate,variant);
    if (!ok && candidate.selected) {
      candidate.selected=false;
      candidate.fallback=true;
      ok=buildRouteImpl(pose,path,&labels,false,candidate,variant);
    }
    if (!ok) continue;
    if (config_.cleaning_routes && !estimateRoute(pose,path,labels,preview,candidate.cleaning))
      continue;
    ++evaluated;
    const auto & m=candidate.cleaning;
    // Never reduce the baseline productive area. Price small gains against
    // the time required to recover scattered misses (including approaches).
    // A few rim pixels must not double the number of pivots on a long strip.
    if (evaluated==1) baseline_area=m.new_area;
    if (m.new_area<baseline_area) continue;
    const double speed=std::max(.05,config_.planning_speed);
    const double recovered=(m.new_area-baseline_area)/(width*speed);
    const double cost=m.seconds + (.4*m.transit_m+.5*m.overlap_area/width)/speed +
      m.starts-12.*recovered;
    if (cost>=best_cost) continue;
    best_cost=cost;
    best=candidate;
    best.variant=variant;
    route.swap(path);
    if (legs) legs->swap(labels);
  }
  best.candidates=evaluated;
  best.planning_ms=elapsed();
  best.budget_reached=expired;
  if (report) *report=best;
  return !route.empty();
}

bool CoverageGrid::estimateRoute(const Pose2D & pose, const std::vector<Pose2D> & route,
    const std::vector<CleaningLeg> & legs, const WorkPreview & preview, CleaningEstimate & out) const
{
  if (legs.size()!=route.size() || route.empty()) return false;
  Path path;
  std::vector<bool> work;
  path.points.reserve(route.size()+1);
  work.reserve(route.size()+1);
  path.points.emplace_back(pose);
  work.push_back(false);
  for (size_t i=0;i<route.size();++i) {
    const double ds=route[i].distanceTo(path.points.back().pose);
    path.points.emplace_back(route[i]);
    path.points.back().velocity_x=ds<.001 ? 0. : 1.;
    work.push_back(ds>=.001 && (legs[i]==CleaningLeg::Sweep || legs[i]==CleaningLeg::Edge));
  }
  // Plugin returns permissions at stations rather than incoming edges.
  if (preview && (!preview(path,work,.15) || work.size()!=path.size())) return false;
  std::vector<size_t> seen(cells_.size());
  size_t added=0, repeated=0;
  const double res=info_.resolution, radius=.5*config_.tool_width;
  const double v=std::max(.05,config_.planning_speed), w=std::max(.05,config_.planning_yaw_rate);
  const double offset=std::hypot(config_.tool_offset_x,config_.tool_offset_y);
  bool active=false;
  for (size_t i=1;i<path.size();++i) {
    const auto & a=path.points[i-1].pose;
    const auto & b=path.points[i].pose;
    const double ds=a.distanceTo(b), angle=std::remainder(b.theta-a.theta,2*M_PI);
    const bool brush=ds>=.001 && (preview ? work[i-1] : work[i]);
    out.seconds+=std::max(ds/v,std::fabs(angle)/w);
    if (ds<.001 && std::fabs(angle)>.05) { ++out.pivots; out.seconds+=.5; }
    if (!brush) { active=false; out.transit_m+=ds; continue; }
    if (!active) { ++out.starts; active=true; }
    const int steps=std::max(1,static_cast<int>(std::ceil((ds+offset*std::fabs(angle))/res)));
    for (int k=0;k<=steps;++k) {
      const double t=double(k)/steps, h=a.theta+t*angle;
      const double x=a.x+t*(b.x-a.x)+config_.tool_offset_x*std::cos(h)-config_.tool_offset_y*std::sin(h);
      const double y=a.y+t*(b.y-a.y)+config_.tool_offset_x*std::sin(h)+config_.tool_offset_y*std::cos(h);
      const double cx=(x-info_.origin.position.x)/res-.5,cy=(y-info_.origin.position.y)/res-.5;
      const double r=radius/res;
      const int x0=std::max(0,int(std::ceil(cx-r))),x1=std::min(int(info_.width)-1,int(std::floor(cx+r)));
      const int y0=std::max(0,int(std::ceil(cy-r))),y1=std::min(int(info_.height)-1,int(std::floor(cy+r)));
      for (int my=y0;my<=y1;++my) for (int mx=x0;mx<=x1;++mx) {
        if ((mx-cx)*(mx-cx)+(my-cy)*(my-cy)>r*r) continue;
        const int n=index(mx,my);
        if (seen[n]==out.starts || dynamic_[n] ||
            (cells_[n]!=CoverageCell::UNCOVERED && cells_[n]!=CoverageCell::COVERED)) continue;
        if (cells_[n]==CoverageCell::UNCOVERED && !seen[n]) ++added;
        else if (cells_[n]==CoverageCell::COVERED || seen[n]) ++repeated;
        seen[n]=out.starts;
      }
    }
  }
  out.new_area=added*res*res;
  out.overlap_area=repeated*res*res;
  return added>0;
}

bool CoverageGrid::buildRouteImpl(const Pose2D & pose, std::vector<Pose2D> & route,
                                  std::vector<CleaningLeg> * legs, bool optimize,
                                  OrderReport & report, int variant) const
{
  route.clear();
  if (legs) legs->clear();
  auto labelUntil = [&](CleaningLeg leg) {
    if (legs) legs->resize(route.size(),leg);
  };
  if (!ready_ || polygon_.size() < 3) { return false; }

  int sx = 0;
  int sy = 0;
  if (!bfsStartCell(pose, sx, sy)) { return false; }

  const double res = std::max(1e-3, info_.resolution);
  const int W = static_cast<int>(info_.width);
  const int H = static_cast<int>(info_.height);

  // ---- 可达集合 (与 nextCoverageSegment 一致) ----
  std::vector<uint8_t> reach(cells_.size(), 0);
  {
    const int ddx[4] = {-1, 0, 1, 0};
    const int ddy[4] = {0, -1, 0, 1};
    std::queue<std::pair<int, int>> queue;
    queue.push({sx, sy});
    reach[index(sx, sy)] = 1;
    while (!queue.empty()) {
      const std::pair<int, int> cur = queue.front();
      queue.pop();
      for (int i = 0; i < 4; ++i) {
        const int nx = cur.first + ddx[i];
        const int ny = cur.second + ddy[i];
        if (!cellInBounds(nx, ny)) { continue; }
        const int nidx = index(nx, ny);
        if (reach[nidx] != 0) { continue; }
        if (!passable(nx, ny, true)) { continue; }
        reach[nidx] = 1;
        queue.push({nx, ny});
      }
    }
  }

  // ---- 区域 bbox (clamp 到栅格) ----
  double px0 = polygon_[0].x;
  double px1 = polygon_[0].x;
  double py0 = polygon_[0].y;
  double py1 = polygon_[0].y;
  for (const auto & p : polygon_) {
    px0 = std::min(px0, p.x);
    px1 = std::max(px1, p.x);
    py0 = std::min(py0, p.y);
    py1 = std::max(py1, p.y);
  }
  auto toCell = [&](double v, double origin) {
    return static_cast<int>(std::floor((v - origin) / res));
  };
  const int bx0 = std::max(0, toCell(px0, info_.origin.position.x));
  const int bx1 = std::min(W - 1, toCell(px1, info_.origin.position.x));
  const int by0 = std::max(0, toCell(py0, info_.origin.position.y));
  const int by1 = std::min(H - 1, toCell(py1, info_.origin.position.y));
  if (bx1 <= bx0 || by1 <= by0) { return false; }

  // ---- 1) 距离场: 每格到"区域外"的距离 (米) ----
  // headland 环与内部分界都靠它. 两遍 3-4 chamfer 近似欧氏距离.
  const float kInf = 1e6f;
  const float kDiag = 1.41421356f;
  std::vector<float> dist(cells_.size(), kInf);
  for (int y = by0; y <= by1; ++y) {
    for (int x = bx0; x <= bx1; ++x) {
      // When the polygon touches the map/bounding box, the first outside
      // pixel can be absent from this transform. Seed that virtual neighbour.
      if (cells_[index(x, y)] == CoverageCell::OUTSIDE) dist[index(x, y)] = 0.f;
      else if (x == bx0 || y == by0 || x == bx1 || y == by1) dist[index(x, y)] = 1.f;
    }
  }
  for (int y = by0; y <= by1; ++y) {
    for (int x = bx0; x <= bx1; ++x) {
      float & v = dist[index(x, y)];
      if (v <= 0.0f) { continue; }
      float best = v;
      if (x > bx0) { best = std::min(best, dist[index(x - 1, y)] + 1.0f); }
      if (y > by0) { best = std::min(best, dist[index(x, y - 1)] + 1.0f); }
      if (x > bx0 && y > by0) { best = std::min(best, dist[index(x - 1, y - 1)] + kDiag); }
      if (x < bx1 && y > by0) { best = std::min(best, dist[index(x + 1, y - 1)] + kDiag); }
      v = best;
    }
  }
  for (int y = by1; y >= by0; --y) {
    for (int x = bx1; x >= bx0; --x) {
      float & v = dist[index(x, y)];
      if (v <= 0.0f) { continue; }
      float best = v;
      if (x < bx1) { best = std::min(best, dist[index(x + 1, y)] + 1.0f); }
      if (y < by1) { best = std::min(best, dist[index(x, y + 1)] + 1.0f); }
      if (x < bx1 && y < by1) { best = std::min(best, dist[index(x + 1, y + 1)] + kDiag); }
      if (x > bx0 && y < by1) { best = std::min(best, dist[index(x - 1, y + 1)] + kDiag); }
      v = best;
    }
  }
  for (int y = by0; y <= by1; ++y) {
    for (int x = bx0; x <= bx1; ++x) {
      dist[index(x, y)] *= static_cast<float>(res);
    }
  }

  // ---- 2) headland 环: 沿边界内缩 headland_width/2 走一圈 ----
  // 与 fields2cover 的 generate_headland / path_coverage_ros2 的 border_drive 一致:
  // 先绕边界一圈把边带扫掉, 内部再按行扫, 这样行线不用贴边, 边带不会被漏.
  std::vector<std::vector<std::pair<int, int>>> ring_segs;
  const double headland = std::max(0.0, config_.headland_width);
  if (headland > 0.0) {
    const double target = 0.5 * headland;
    // 取"跨过 target 等值线"的那一层格子 (d>=target 且有一个 4 邻域 d<target).
    // 直接用 |d-target| < res/2 会同时命中相邻两层 (栅格中心到边界是 0.225/0.275),
    // 环变成两格厚, 贪心走位会在两格之间来回抖.
    std::vector<std::pair<int, int>> cand;
    cand.reserve(4096);
    for (int y = by0; y <= by1; ++y) {
      for (int x = bx0; x <= bx1; ++x) {
        const int i = index(x, y);
        if (dist[i] < target) { continue; }
        bool crossing = (x <= bx0 || x >= bx1 || y <= by0 || y >= by1);
        const int nbx[4] = {x - 1, x + 1, x, x};
        const int nby[4] = {y, y, y - 1, y + 1};
        for (int k = 0; k < 4 && !crossing; ++k) {
          if (nbx[k] < bx0 || nbx[k] > bx1 || nby[k] < by0 || nby[k] > by1) {
            crossing = true;
            break;
          }
          if (dist[index(nbx[k], nby[k])] < target) { crossing = true; }
        }
        if (!crossing) { continue; }
        if (!reach[i] || !passable(x, y, true)) { continue; }
        cand.push_back({x, y});
      }
    }
    // 贪心最近邻走环 (步长 <= 0.15m): 遇到障碍/断口就另起一段.
    std::vector<uint8_t> used(cand.size(), 0);
    size_t remaining = cand.size();
    while (remaining >= 8) {
      size_t cur = cand.size();
      double best = std::numeric_limits<double>::max();
      const Pose2D ref = ring_segs.empty() ? pose :
        cellToWorld(ring_segs.back().back().first, ring_segs.back().back().second);
      for (size_t i = 0; i < cand.size(); ++i) {
        if (used[i] != 0) { continue; }
        const double d = ref.distanceTo(cellToWorld(cand[i].first, cand[i].second));
        if (d < best) { best = d; cur = i; }
      }
      if (cur >= cand.size()) { break; }
      used[cur] = 1;
      --remaining;
      ring_segs.push_back({cand[cur]});
      while (true) {
        size_t nb = cand.size();
        double bd = 3.0 * res;
        for (size_t j = 0; j < cand.size(); ++j) {
          if (used[j] != 0) { continue; }
          const double dx = static_cast<double>(cand[j].first - cand[cur].first);
          const double dy = static_cast<double>(cand[j].second - cand[cur].second);
          const double d = std::hypot(dx, dy) * res;
          if (d < bd) { bd = d; nb = j; }
        }
        if (nb >= cand.size()) { break; }
        used[nb] = 1;
        --remaining;
        ring_segs.back().push_back(cand[nb]);
        cur = nb;
      }
    }
    // A disconnected headland arc can be walked from either end. The greedy
    // nearest-neighbour walk picks a direction locally and may turn the body
    // through a wall corner; pick the direction whose sharp turns satisfy the
    // same swept-footprint check used to validate the final route.
    const auto badSharpTurns = [&](const std::vector<std::pair<int, int>> & seg) {
      if (seg.size() < 3) { return size_t{0}; }
      const auto world = [&](size_t k) {
        return cellToWorld(seg[k].first, seg[k].second);
      };
      Pose2D p0 = world(0), p1 = world(1);
      double previous_heading = std::atan2(p1.y - p0.y, p1.x - p0.x);
      size_t bad = 0;
      for (size_t k = 2; k < seg.size(); ++k) {
        const Pose2D a = world(k - 1), b = world(k);
        const double heading = std::atan2(b.y - a.y, b.x - a.x);
        if (std::fabs(std::remainder(heading - previous_heading, 2.0 * M_PI)) > 0.2) {
          Pose2D from = a;
          Pose2D to = b;
          from.theta = previous_heading;
          to.theta = heading;
          if (!sweptClear(from, to)) { ++bad; }
        }
        previous_heading = heading;
      }
      return bad;
    };
    for (auto & seg : ring_segs) {
      const size_t forward_bad = badSharpTurns(seg);
      if (forward_bad == 0) { continue; }
      auto reversed = seg;
      std::reverse(reversed.begin(), reversed.end());
      if (badSharpTurns(reversed) < forward_bad) { seg.swap(reversed); }
    }
  }

  // ---- 3) 单元分解: x-monotone (Boustrophedon / Choset) ----
  // 沿扫掠方向切片; 可通行区间 1:1 延续 -> 同一单元; 分叉/合并/端点台阶 -> 切单元.
  // 每个单元内每条行线都是一整段, 这是"每行只取最长一段"那个 bug 的正解.
  const bool slice_along_x = !scan_vertical_;
  const int doorway_cells = (config_.doorway_width > 0.0)
    ? std::max(1, static_cast<int>(std::lround(config_.doorway_width / res)))
    : 0;
  const int s_lo = slice_along_x ? bx0 : by0;
  const int s_hi = slice_along_x ? bx1 : by1;
  const int a_lo = slice_along_x ? by0 : bx0;
  const int a_hi = slice_along_x ? by1 : bx1;
  auto cellOf = [&](int s, int a, int & mx, int & my) {
    if (slice_along_x) {
      mx = s;
      my = a;
    } else {
      mx = a;
      my = s;
    }
  };
  const float interior_thresh = static_cast<float>(headland) - 0.5f * static_cast<float>(res);
  auto interiorAt = [&](int s, int a) -> bool {
    int mx = 0;
    int my = 0;
    cellOf(s, a, mx, my);
    if (!cellInBounds(mx, my)) { return false; }
    const int i = index(mx, my);
    const double margin = std::hypot(std::max(config_.front,config_.rear),config_.half_width);
    if (margin > 0 && (std::min({mx,my,W-1-mx,H-1-my})*res < margin+.5*res)) return false;
    if (dist[i] < interior_thresh) { return false; }
    return passable(mx, my, true) && reach[i] != 0;
  };

  struct Iv { int lo; int hi; };
  struct DCell {
    int s0 = 0;
    std::vector<Iv> iv;   // 与切片 s0..s0+iv.size()-1 对齐
  };
  std::vector<DCell> cells;
  std::vector<int> label(cells_.size(), -1);   // 每格属于哪个单元 (-1 = 不是内部)
  {
    std::vector<Iv> prev;
    std::vector<int> prev_owner;
    for (int s = s_lo; s <= s_hi; ++s) {
      std::vector<Iv> cur;
      int run = -1;
      for (int a = a_lo; a <= a_hi; ++a) {
        const bool ok = interiorAt(s, a);
        if (ok && run < 0) { run = a; }
        if (!ok && run >= 0) {
          cur.push_back({run, a - 1});
          run = -1;
        }
      }
      if (run >= 0) { cur.push_back({run, a_hi}); }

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
        bool cont = (cur_hits[ci] == 1 && pi >= 0 &&
                     prev_hits[static_cast<size_t>(pi)] == 1 &&
                     prev_owner[static_cast<size_t>(pi)] >= 0);
        // 门洞: 这一片可通行宽度只有 doorway 那么窄 -> 在此切单元.
        // 该切片自己会成为一个小单元 (门洞本身仍会被覆盖), 两侧房间各自成单元.
        if (cont && doorway_cells > 0 &&
            (cur[ci].hi - cur[ci].lo) <= doorway_cells) {
          cont = false;
        }
        if (cont) {
          // 凹角/台阶: 区间端点突然跳变 (>2 格) 说明边界在这里拐了个直角.
          // 不切的话 L 形会被当成一个单元 (宽度从 3.25 突增到 5.55), 行长参差.
          const Iv & pv = prev[static_cast<size_t>(pi)];
          if (std::abs(cur[ci].lo - pv.lo) > 2 || std::abs(cur[ci].hi - pv.hi) > 2) {
            cont = false;
          }
        }
        int id = -1;
        if (cont) {
          id = prev_owner[static_cast<size_t>(pi)];
          cells[static_cast<size_t>(id)].iv.push_back(cur[ci]);
        } else {
          DCell c;
          c.s0 = s;
          c.iv.push_back(cur[ci]);
          cells.push_back(c);
          id = static_cast<int>(cells.size()) - 1;
        }
        cur_owner[ci] = id;
        for (int a = cur[ci].lo; a <= cur[ci].hi; ++a) {
          int mx = 0;
          int my = 0;
          cellOf(s, a, mx, my);
          label[index(mx, my)] = id;
        }
      }
      prev = cur;
      prev_owner = cur_owner;
    }
  }

  // ---- 4) 每个单元按**自己的长边**生成 swath ----
  // F2C 的 swath angle 目标是"行数最少", 对矩形单元就是沿长边走.
  // 行线首条内缩 sweep/2, 末条贴边 (与上一条重叠 <= sweep/2, F2C allow_overlap).
  struct Swath { int mx0; int my0; int mx1; int my1; };
  std::vector<std::vector<Swath>> cell_swaths(cells.size());
  for (size_t ci = 0; ci < cells.size(); ++ci) {
    const int want = static_cast<int>(ci);
    int x0 = W;
    int x1 = -1;
    int y0 = H;
    int y1 = -1;
    for (int y = by0; y <= by1; ++y) {
      for (int x = bx0; x <= bx1; ++x) {
        if (label[index(x, y)] != want) { continue; }
        x0 = std::min(x0, x);
        x1 = std::max(x1, x);
        y0 = std::min(y0, y);
        y1 = std::max(y1, y);
      }
    }
    if (x1 < x0 || y1 < y0) { continue; }
    const bool along_x = ((x1 - x0) >= (y1 - y0)) != bool(variant&1);
    // 车心留边: 行线/端点都要离区域边界留一点, 否则控制超调一步就出界
    // (实测 4x3 区域行末冲到 x=2.62, 边界 2.0, 每次行末都 OUT_OF_AREA 卡住).
    // 清扫盘半径 sweep/2 >= 留边, 所以留边不吃覆盖面积.
    const int margin = std::max(0, static_cast<int>(std::lround(
      std::min(0.5 * config_.sweep_width, 0.15) / res)));
    auto narrow = [&](int lo, int hi) {
      const int a = lo + margin;
      const int b = hi - margin;
      if (b - a < 2) {
        const int mid = (lo + hi) / 2;
        return std::make_pair(mid, mid);
      }
      return std::make_pair(a, b);
    };
    const auto row_range = narrow(along_x ? x0 : y0, along_x ? x1 : y1);
    const auto lane_range = narrow(along_x ? y0 : x0, along_x ? y1 : x1);
    const int row_lo = row_range.first;
    const int row_hi = row_range.second;
    const int lane_lo = lane_range.first;
    const int lane_hi = lane_range.second;

    std::vector<int> lanes;
    const int max_lane_step = std::max(1, static_cast<int>(
      std::floor((config_.tool_width - config_.overlap) / res + 1e-9)));
    const int lane_span = lane_hi - lane_lo;
    if (lane_span <= 0) {
      lanes.push_back(lane_lo);
    } else {
      const int intervals = std::max(1, static_cast<int>(
        std::ceil(static_cast<double>(lane_span) / static_cast<double>(max_lane_step))));
      for (int i = 0; i <= intervals; ++i) {
        lanes.push_back(static_cast<int>(std::lround(
          lane_lo + static_cast<double>(i) * lane_span / intervals)));
      }
    }

    std::vector<Swath> sws;
    for (size_t li = 0; li < lanes.size(); ++li) {
      const int a = lanes[li];
      std::vector<Swath> lane_sws;
      int run = -1;
      for (int s = row_lo; s <= row_hi + 1; ++s) {
        const bool ok = (s <= row_hi) &&
          (label[index(along_x ? s : a, along_x ? a : s)] == want);
        if (ok && run < 0) { run = s; }
        if (!ok && run >= 0) {
          Swath sw;
          if (along_x) {
            sw.mx0 = run; sw.my0 = a; sw.mx1 = s - 1; sw.my1 = a;
          } else {
            sw.mx0 = a; sw.my0 = run; sw.mx1 = a; sw.my1 = s - 1;
          }
          lane_sws.push_back(sw);
          run = -1;
        }
      }
      // 同一 lane 上可能有多段 (单元非凸): 先按蛇形定顺序, 再按蛇形定方向
      const bool flip = (li % 2 == 1);
      if (flip) { std::reverse(lane_sws.begin(), lane_sws.end()); }
      for (auto sw : lane_sws) {
        if (flip) {
          std::swap(sw.mx0, sw.mx1);
          std::swap(sw.my0, sw.my1);
        }
        // 还有没覆盖的格子才保留
        bool need = false;
        const int sx0 = std::min(sw.mx0, sw.mx1);
        const int sx1 = std::max(sw.mx0, sw.mx1);
        const int sy0 = std::min(sw.my0, sw.my1);
        const int sy1 = std::max(sw.my0, sw.my1);
        const int dx = (sx1 > sx0) ? 1 : 0;
        const int dy = (sy1 > sy0) ? 1 : 0;
        const int half = static_cast<int>(std::floor(0.5*config_.tool_width/res));
        for (int step = 0; step <= std::max(sx1-sx0,sy1-sy0) && !need; ++step) {
          const int x = sx0+step*dx, y = sy0+step*dy;
          if (cells_[index(x,y)] == CoverageCell::UNCOVERED) { need = true; break; }
          if (!config_.cleaning_routes && (!config_.resweep_dirt || quality_.empty())) continue;
          for (int offset = -half; offset <= half; ++offset) {
            const int xx = along_x ? x : x+offset, yy = along_x ? y+offset : y;
            if (!cellInBounds(xx,yy)) continue;
            const int ii = index(xx,yy);
            if ((config_.cleaning_routes || (quality_[ii]&Retried)) && reach[ii] &&
                cells_[ii] == CoverageCell::UNCOVERED) {
              need = true;
              break;
            }
          }
        }
        if (!need) { continue; }
        sws.push_back(sw);
      }
    }
    // 太碎的 swath (< 0.10m) 会让执行端原地抖, 单元里只剩碎段时才保留
    std::vector<Swath> keep;
    std::vector<Swath> tiny;
    for (const auto & sw : sws) {
      const double len = std::hypot(sw.mx1 - sw.mx0, sw.my1 - sw.my0) * res;
      if (len >= 0.10) { keep.push_back(sw); } else { tiny.push_back(sw); }
    }
    if (keep.empty()) { keep = tiny; }
    cell_swaths[ci] = keep;
  }

  // ---- 5) 组装: headland 环 -> 单元最近邻 -> 单元内蛇形 -> 圆弧/原地转连接 ----
  Pose2D prev = pose;
  double prev_heading = pose.theta;
  auto appendLine = [&](const Pose2D & from, const Pose2D & to) {
    const double len = std::hypot(to.x - from.x, to.y - from.y);
    const int steps = std::max(1, static_cast<int>(std::ceil(len / res)));
    const double theta = std::atan2(to.y - from.y, to.x - from.x);
    for (int i = 1; i <= steps; ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(steps);
      Pose2D p;
      p.x = from.x + t * (to.x - from.x);
      p.y = from.y + t * (to.y - from.y);
      p.theta = theta;
      route.push_back(p);
    }
  };
  auto appendTurnAndLine = [&](const Pose2D & target) {
    if (std::hypot(target.x - prev.x, target.y - prev.y) <= res) { return; }
    const double bearing = std::atan2(target.y - prev.y, target.x - prev.x);
    Pose2D turn = prev;
    turn.theta = bearing;
    route.push_back(turn);
    appendLine(prev, target);
    prev_heading = bearing;
    prev = target;
  };

  // ---- 转场: 直线能走就直走, 不能走就用栅格 BFS + 视线捷径绕开障碍 ----
  auto cellPassable = [&](int mx, int my) {
    return cellInBounds(mx, my) && passable(mx, my, true);
  };
  auto lineClear = [&](const Pose2D & a, const Pose2D & b) {
    return centerLineClear(a, b);
  };
  using Clock = std::chrono::steady_clock;
  Clock::time_point deadline;
  bool costing = false;
  auto expired = [&] { return costing && Clock::now() >= deadline; };
  // Query all destinations of a traversal from one incrementally expanded
  // BFS tree. Only one tree lives at a time, even for a large grid.
  std::vector<int> parent;
  std::queue<int> q;
  int tree_root = -1;
  auto gridPath = [&](const Pose2D & a, const Pose2D & b, std::vector<Pose2D> & out) {
    int ax = 0;
    int ay = 0;
    int bx = 0;
    int by = 0;
    if (!worldToCell(a.x, a.y, ax, ay) || !worldToCell(b.x, b.y, bx, by)) { return false; }
    if (!cellPassable(ax, ay) || !cellPassable(bx, by)) { return false; }
    const int start = index(ax, ay);
    const int goal = index(bx, by);
    if (!costing || tree_root != start) {
      parent.assign(cells_.size(),-1);
      q = {};
      tree_root = start;
      parent[start] = start;
      q.push(start);
    }
    const int ddx[4] = {-1, 1, 0, 0};
    const int ddy[4] = {0, 0, -1, 1};
    unsigned expanded = 0;
    while (!q.empty() && parent[goal]<0) {
      if (costing && !(expanded++ % 64) && expired()) return false;
      const int cur = q.front();
      q.pop();
      const int cx = cur % W;
      const int cy = cur / W;
      for (int k = 0; k < 4; ++k) {
        const int nx = cx + ddx[k];
        const int ny = cy + ddy[k];
        if (!cellInBounds(nx, ny)) { continue; }
        const int ni = index(nx, ny);
        if (parent[ni] >= 0) { continue; }
        if (!passable(nx, ny, true)) { continue; }
        parent[ni] = cur;
        q.push(ni);
      }
    }
    if (parent[goal]<0) { return false; }
    std::vector<Pose2D> raw;
    for (int c = goal; c != start; c = parent[c]) {
      raw.push_back(cellToWorld(c % W, c / W));
    }
    raw.push_back(cellToWorld(ax, ay));
    std::reverse(raw.begin(), raw.end());
    // 视线捷径: 只保留能直连的转折点 (BFS 4-邻接的锯齿会被吃掉)
    out.clear();
    out.push_back(raw.front());
    size_t i = 0;
    while (i + 1 < raw.size()) {
      if (expired()) return false;
      size_t j = i + 1;
      for (size_t k = raw.size() - 1; k > i + 1; --k) {
        if (lineClear(raw[i], raw[k])) {
          j = k;
          break;
        }
      }
      out.push_back(raw[j]);
      i = j;
    }
    return out.size() >= 2;
  };
  bool disconnected = false;
  auto appendTransit = [&](const Pose2D & target) {
    if (std::hypot(target.x - prev.x, target.y - prev.y) <= res) { return; }
    if (lineClear(prev, target)) {
      appendTurnAndLine(target);
      return;
    }
    std::vector<Pose2D> pts;
    if (!gridPath(prev, target, pts)) {
      // A failed connector must never become a straight line through the obstacle.
      disconnected = true;
      return;
    }
    // 起点原地对正, 其余折点直接走 (不插原地转标记, 否则每个折点都要停一下)
    const Pose2D p1 = pts[1];
    const double bearing = std::atan2(p1.y - prev.y, p1.x - prev.x);
    Pose2D turn = prev;
    turn.theta = bearing;
    route.push_back(turn);
    for (size_t i = 1; i < pts.size(); ++i) {
      const Pose2D p = pts[i];
      appendLine(prev, p);
      prev_heading = std::atan2(p.y - prev.y, p.x - prev.x);
      prev = p;
    }
  };

  for (const auto & seg : ring_segs) {
    if (seg.size() < 2) { continue; }
    const Pose2D r0 = cellToWorld(seg.front().first, seg.front().second);
    appendTransit(r0);
    if (disconnected) { route.clear(); return false; }
    Pose2D cur_p = r0;
    for (size_t k = 1; k < seg.size(); ++k) {
      Pose2D p = cellToWorld(seg[k].first, seg[k].second);
      if (!lineClear(cur_p,p)) {
        prev = cur_p;
        appendTransit(p);
        if (disconnected) { route.clear(); return false; }
        cur_p = p;
        continue;
      }
      prev_heading = std::atan2(p.y - cur_p.y, p.x - cur_p.x);
      p.theta = prev_heading;
      labelUntil(CleaningLeg::Transit);
      route.push_back(p);
      labelUntil(CleaningLeg::Edge);
      cur_p = p;
    }
    prev = cur_p;
  }

  auto appendArcTurn = [&](const Pose2D & from_pose, const Pose2D & to_pose,
                           double h0, bool probe = false) -> bool {
    const double r_max = config_.turn_radius;
    if (!(r_max > 0.0)) { return false; }
    const double dx = to_pose.x - from_pose.x;
    const double dy = to_pose.y - from_pose.y;
    const double along = dx * std::cos(h0) + dy * std::sin(h0);
    const double lat = -dx * std::sin(h0) + dy * std::cos(h0);   // 左正
    if (std::fabs(along) > 0.5*res) { return false; }
    const double R = 0.5 * std::fabs(lat);
    if (R < 0.10 || R > r_max + 1e-6) { return false; }
    const double s = (lat > 0.0) ? 1.0 : -1.0;   // +1 左转(逆时针) / -1 右转
    if (!config_.smooth_turns && config_.max_turn_curvature>0 &&
        1./R > config_.max_turn_curvature) return false;
    if (config_.smooth_turns) {
      // Integrate a raised-cosine curvature profile. Mirror symmetry gives
      // zero longitudinal displacement and zero curvature at both joins.
      if (std::fabs(along)>1e-5) return false;
      const int count = std::max(32,static_cast<int>(std::ceil(12*R/res)));
      auto angle = [](double u) { return M_PI*u-.5*std::sin(2*M_PI*u); };
      double sum = 0;
      for (int i=0; i<count; ++i) sum += std::sin(angle((i+.5)/count));
      const double ds = std::fabs(lat)/sum;
      const double peak = 2*M_PI/(count*ds);
      if (config_.max_turn_curvature > 0 && peak > config_.max_turn_curvature) return false;
      Pose2D p(from_pose.x,from_pose.y,h0);
      std::vector<Pose2D> turn;
      for (int i=0; i<count; ++i) {
        const double h = h0+s*angle((i+.5)/count);
        Pose2D q(p.x+ds*std::cos(h),p.y+ds*std::sin(h),
                 normAngle(h0+s*angle(double(i+1)/count)));
        int x,y;
        if (!worldToCell(q.x,q.y,x,y) || !passable(x,y,true) || !sweptClear(p,q)) return false;
        if (!probe) turn.push_back(q);
        p = q;
      }
      route.insert(route.end(),turn.begin(),turn.end());
      return true;
    }
    const double cx = from_pose.x + s * (-std::sin(h0)) * R;
    const double cy = from_pose.y + s * (std::cos(h0)) * R;
    const double a0 = std::atan2(from_pose.y - cy, from_pose.x - cx);
    const double sweep = s * M_PI;
    const int steps = std::max(6, static_cast<int>(
      std::ceil(std::fabs(sweep) * R / res)));
    // 弧线整段都必须在可通行区内, 否则说明行端没有转弯余量 (多边形贴墙),
    // 退回"原地转 + 直线" —— 不能让车头扫到区域外.
    for (int i = 0; i <= steps; ++i) {
      const double a = a0 + sweep * (static_cast<double>(i) / steps);
      int mx = 0;
      int my = 0;
      if (!worldToCell(cx + R * std::cos(a), cy + R * std::sin(a), mx, my)) { return false; }
      if (!passable(mx, my, true)) { return false; }
    }
    if (probe) return true;
    for (int i = 1; i <= steps; ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(steps);
      const double a = a0 + sweep * t;
      Pose2D p;
      p.x = cx + R * std::cos(a);
      p.y = cy + R * std::sin(a);
      p.theta = std::remainder(a + s * (M_PI / 2.0), 2.0 * M_PI);
      route.push_back(p);
    }
    return true;
  };

  std::vector<size_t> pending;
  for (size_t i = 0; i < cell_swaths.size(); ++i) {
    if (!cell_swaths[i].empty()) { pending.push_back(i); }
  }
  using Stroke = std::pair<Pose2D,Pose2D>;
  auto prepare = [&](Stroke row) {
    const double h = std::atan2(row.second.y-row.first.y,row.second.x-row.first.x);
    row.first.theta = row.second.theta = h;
    if (config_.compensate_tool) {
      const double c=std::cos(h), s=std::sin(h);
      auto shifted = row;
      for (auto * p : {&shifted.first,&shifted.second}) {
        p->x -= c*config_.tool_offset_x-s*config_.tool_offset_y;
        p->y -= s*config_.tool_offset_x+c*config_.tool_offset_y;
      }
      if (lineClear(shifted.first,shifted.second)) return shifted;
    }
    return row;
  };
  std::vector<Stroke> joint;
  if (optimize && !pending.empty()) {
    const auto start = Clock::now();
    report.partitions = pending.size();
    costing = true;
    const double ms = std::isfinite(config_.order_budget_ms)
      ? std::clamp(config_.order_budget_ms,0.,1000.) : 0.;
    deadline = start+std::chrono::microseconds(static_cast<int64_t>(1000*ms));
    const double inf = std::numeric_limits<double>::infinity();
    auto connectionCost = [&](const Pose2D & a, const Pose2D & b) {
      if (expired()) return inf;
      const double turn = std::fabs(std::remainder(b.theta-a.theta,2*M_PI));
      if (turn > M_PI-.05 && appendArcTurn(a,b,a.theta,true)) {
        const double r = .5*a.distanceTo(b);
        const double side = std::copysign(1.,(b.y-a.y)*std::cos(a.theta)-(b.x-a.x)*std::sin(a.theta));
        const double brush = std::hypot(config_.tool_offset_x,r-side*config_.tool_offset_y)+config_.tool_width/2;
        const double bar = std::hypot(config_.recovery_x,
          std::fabs(r-side*config_.recovery_y)+config_.recovery_width/2);
        const double miss = config_.recovery_width>0 ? std::max(0.,brush-bar) : 0.;
        return M_PI*(r+config_.tool_width*config_.tool_width/r+4*miss);
      }
      const double pivot = std::max(.1,config_.half_width) +
        std::hypot(config_.tool_offset_x,config_.tool_offset_y);
      if (a.distanceTo(b)<=res) return pivot*turn;
      std::vector<Pose2D> path;
      if (lineClear(a,b)) path = {a,b};
      else if (!gridPath(a,b,path)) return inf;
      double cost=0, yaw=a.theta;
      for (size_t k=1;k<path.size();++k) {
        const double h=std::atan2(path[k].y-path[k-1].y,path[k].x-path[k-1].x);
        cost += path[k-1].distanceTo(path[k])+pivot*std::fabs(std::remainder(h-yaw,2*M_PI));
        yaw=h;
      }
      return cost+pivot*std::fabs(std::remainder(b.theta-yaw,2*M_PI));
    };
    std::vector<Traversal> options;
    if (pending.size()<=9) {
      for (size_t g=0;g<pending.size() && !expired();++g) {
        const auto & sws=cell_swaths[pending[g]];
        const size_t n=sws.size();
        for (size_t stride=1;stride<=std::min<size_t>(3,n) && !expired();++stride) {
          std::vector<size_t> order;
          for (size_t k=0;k<stride;++k) {
            const size_t count=1+(n-1-k)/stride;
            for (size_t j=0;j<count;++j) order.push_back(k+stride*(k%2?count-1-j:j));
          }
          for (int mode=0;mode<(n==1?2:4) && !expired();++mode) {
            Traversal t{g,{},0};
            for (size_t i=0;i<n && !expired();++i) {
              const auto & sw=sws[order[(mode&2)?n-1-i:i]];
              Stroke row{cellToWorld(sw.mx0,sw.my0),cellToWorld(sw.mx1,sw.my1)};
              const bool reverse = i ? std::cos(t.rows.back().second.theta-
                std::atan2(row.second.y-row.first.y,row.second.x-row.first.x))>0 : (mode&1);
              if (reverse) std::swap(row.first,row.second);
              row=prepare(row);
              if (i) t.internal += connectionCost(t.rows.back().second,row.first);
              if (!std::isfinite(t.internal)) break;
              t.rows.push_back(row);
            }
            if (t.rows.size()==n) options.push_back(std::move(t));
          }
        }
      }
    }
    // Different strides can share directed endpoints. Reuse their BFS and
    // turn costs only for this immutable grid and this planning request.
    std::map<std::array<double,6>,double> cache;
    auto link = [&](const Pose2D & a, const Pose2D & b) {
      const std::array<double,6> key{a.x,a.y,a.theta,b.x,b.y,b.theta};
      auto entry = cache.emplace(key,inf);
      if (entry.second) entry.first->second = connectionCost(a,b);
      return entry.first->second;
    };
    const auto order=chooseTraversals(prev,pending.size(),options,link,expired,report.cost);
    for (auto i : order) joint.insert(joint.end(),options[i].rows.begin(),options[i].rows.end());
    report.timeout=expired();
    costing=false;
    report.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    if (report.timeout) joint.clear();
    report.selected=!joint.empty();
    report.fallback=!report.selected;
    if (report.selected) pending.clear();
  }
  while (!pending.empty() || !joint.empty()) {
    std::vector<Stroke> strokes;
    if (!joint.empty()) {
      strokes.swap(joint);
    } else {
      size_t pick = pending.size();
      double best = std::numeric_limits<double>::max();
      bool reversed = false;
      for (size_t k = 0; k < pending.size(); ++k) {
        const auto & sws = cell_swaths[pending[k]];
        const double d_forward = prev.distanceTo(
          cellToWorld(sws.front().mx0, sws.front().my0));
        const double d_backward = prev.distanceTo(
          cellToWorld(sws.back().mx1, sws.back().my1));
        if (std::min(d_forward, d_backward) < best) {
          best = std::min(d_forward, d_backward);
          pick = k;
          reversed = (d_backward < d_forward);
        }
      }
      if (pick >= pending.size()) { break; }
      const size_t cid = pending[pick];
      pending.erase(pending.begin() + static_cast<long>(pick));

      for (const auto & sw : cell_swaths[cid]) {
        strokes.push_back(std::make_pair(cellToWorld(sw.mx0, sw.my0),
                                         cellToWorld(sw.mx1, sw.my1)));
      }
      if (reversed != bool(variant&2)) {
        std::reverse(strokes.begin(), strokes.end());
        for (auto & st : strokes) { std::swap(st.first, st.second); }
      }
      // Compare only fully feasible, parallel half-circle connections. Never
      // discard a swath or exchange endpoints without restoring its direction.
      if ((config_.skip_rows || config_.optimize_order) &&
          config_.turn_radius > 0 && strokes.size() >= 3) {
        auto alternate = strokes;
        const size_t n = strokes.size();
        size_t j = 0;
        for (size_t i = 0; i < n; i += 2) alternate[j++] = strokes[i];
        for (size_t i = n; i-- > 0;) if (i%2) alternate[j++] = strokes[i];
        auto score = [&](auto & rows) {
          double cost = 0;
          for (size_t i = 1; i < n; ++i) {
            const auto & a = rows[i-1];
            auto & b = rows[i];
            const double yaw = std::atan2(a.second.y-a.first.y, a.second.x-a.first.x);
            if ((b.second.x-b.first.x)*std::cos(yaw) + (b.second.y-b.first.y)*std::sin(yaw) > 0)
              std::swap(b.first,b.second);
            if (!appendArcTurn(a.second,b.first,yaw,true)) return 1e12;
            const double r = a.second.distanceTo(b.first)*0.5;
            // Integrate curvature squared and add the outside strip missed by the bar.
            const double side = std::copysign(1., (b.first.y-a.second.y)*std::cos(yaw)
              - (b.first.x-a.second.x)*std::sin(yaw));
            const double outer = std::hypot(config_.tool_offset_x, r-side*config_.tool_offset_y)
              + config_.tool_width/2;
            const double recovered = std::hypot(config_.recovery_x,
              std::fabs(r-side*config_.recovery_y)+config_.recovery_width/2);
            const double miss = config_.recovery_width > 0 ? std::max(0., outer-recovered) : 0.;
            cost += M_PI*(r + config_.tool_width*config_.tool_width/r + 4*miss);
          }
          return cost;
        };
        auto adjacent = strokes;
        double best_cost = score(adjacent);
        if (config_.skip_rows) {
          const double cost = score(alternate);
          if (cost < best_cost) { best_cost = cost; strokes.swap(alternate); }
        }
        if (config_.optimize_order) {
          // Evaluate full traversals with different lane strides. Alternate
          // directions between groups so the last lane never wraps to row 0.
          const auto original = adjacent;
          for (size_t stride=2; stride<=std::min<size_t>(8,n-1); ++stride) {
            auto candidate = original;
            size_t pos = 0;
            for (size_t k=0; k<stride; ++k) {
              const size_t count = 1+(n-1-k)/stride;
              for (size_t j=0; j<count; ++j)
                candidate[pos++] = original[k+stride*(k%2 ? count-1-j : j)];
            }
            const double cost = score(candidate);
            if (cost < best_cost) { best_cost = cost; strokes.swap(candidate); }
          }
        }
      }
    }
    for (auto st : strokes) {
      if (!report.selected && config_.compensate_tool) st=prepare(st);
      if (variant&4) {
        // Use available headland for recovery before pivoting. The plugin
        // still determines the last permissible brush position on this leg.
        const double h=std::atan2(st.second.y-st.first.y,st.second.x-st.first.x);
        const double cap=std::min(headland,std::max(0.,config_.tool_offset_x-
          config_.recovery_x+.5*config_.tool_width+.10));
        const auto end=st.second;
        for (double d=res;d<=cap;d+=res) {
          Pose2D next(end.x+d*std::cos(h),end.y+d*std::sin(h),h);
          int x,y;
          if (!worldToCell(next.x,next.y,x,y) ||
              dist[index(x,y)]<std::max(.15,config_.front) ||
              !centerLineClear(st.second,next) || !sweptClear(st.second,next)) break;
          st.second=next;
        }
      }
      bool arc_done = false;
      if (std::hypot(st.first.x - prev.x, st.first.y - prev.y) > 0.5 * res) {
        arc_done = (!report.selected || std::cos(st.first.theta-prev_heading)<-.9988) && appendArcTurn(prev, st.first, prev_heading);
      }
      if (arc_done) {
        const Pose2D end = route.back();
        prev_heading = end.theta;
        prev = end;
        if (std::hypot(st.first.x - end.x, st.first.y - end.y) > 0.5 * res) {
          appendLine(end, st.first);
          prev = st.first;
          prev_heading = std::atan2(st.first.y - end.y, st.first.x - end.x);
        }
      } else {
        appendTransit(st.first);
      }
      // 行首朝向与进场方向差 > 80° 时必须显式"停-转": pure_pursuit 只跟位置,
      // 180° 掉头它会一边前进一边画大弧, 直接跑出行区域 (实测冲出 0.6m 后
      // 陷进家具区). 位置与前一点相同 = velocity_x=0 的旋转标记.
      {
        const double row_heading = std::atan2(st.second.y - st.first.y,
                                              st.second.x - st.first.x);
        if (std::fabs(std::remainder(row_heading - prev_heading, 2.0 * M_PI)) > 1.4) {
          const double at_row = std::hypot(st.first.x - prev.x, st.first.y - prev.y);
          if (at_row > 0.5 * res) appendTransit(st.first);
          if (std::fabs(std::remainder(row_heading - prev_heading, 2.0 * M_PI)) > 1.4) {
            Pose2D turn = st.first;
            turn.theta = row_heading;
            route.push_back(turn);
            prev_heading = row_heading;
          }
        }
      }
      if (disconnected) { route.clear(); return false; }
      labelUntil(arc_done ? CleaningLeg::Turn : CleaningLeg::Transit);
      appendLine(st.first, st.second);
      labelUntil(CleaningLeg::Sweep);
      prev = st.second;
      prev_heading = std::atan2(st.second.y - st.first.y, st.second.x - st.first.x);
    }
  }

  // 末尾补一个"原地转点", 朝向保持 (让最后一段能被 isGoalReached 正确判到)
  if (!route.empty()) {
    Pose2D end = prev;
    end.theta = route.back().theta;
    route.push_back(end);
  }
  Pose2D previous = pose;
  for (const auto & p : route) {
    if (!sweptClear(previous,p)) { route.clear(); return false; }
    previous = p;
  }
  labelUntil(CleaningLeg::Transit);
  return route.size() >= 2;
}
bool CoverageGrid::hasUncoveredReachable(const Pose2D & pose, bool avoid_dynamic) const
{
  return bfsReach(pose, avoid_dynamic, nullptr);
}

bool CoverageGrid::hasAnyUncovered() const
{
  for (const auto cell : cells_) {
    if (cell == CoverageCell::UNCOVERED) { return true; }
  }
  return false;
}

bool CoverageGrid::contains(const Pose2D & pose) const
{
  int mx = 0;
  int my = 0;
  if (!ready_ || !worldToCell(pose.x, pose.y, mx, my)) { return false; }
  const CoverageCell cell = cells_[index(mx, my)];
  return cell == CoverageCell::UNCOVERED || cell == CoverageCell::COVERED;
}

size_t CoverageGrid::uncoveredCount() const
{
  size_t count = 0;
  for (const auto cell : cells_) {
    if (cell == CoverageCell::UNCOVERED) { ++count; }
  }
  return count;
}

Pose2D CoverageGrid::centroid() const
{
  Pose2D c;
  if (polygon_.empty()) { return c; }
  for (const auto & p : polygon_) { c.x += p.x; c.y += p.y; }
  c.x /= static_cast<double>(polygon_.size());
  c.y /= static_cast<double>(polygon_.size());
  return c;
}

void CoverageGrid::markBlockedAround(const Pose2D & pose, double radius,
                                     double now, double retry_after_seconds)
{
  if (!ready_ || radius <= 0.0) { return; }
  // 必须把已覆盖格也标 BLOCKED: 旧实现 only_uncovered=true 时, 若卡住点
  // 落在已覆盖/已清扫条带上, 标记没有任何效果, 下一轮 buildRoute 仍生成
  // 相同路线 -> 每 10s "no progress -> mark strip blocked" 空循环.
  // 仅极小半径(默认 0.25m)的条带会转为 blocked, 对覆盖率影响可控.
  // now/retry_after 提供时使用临时 blocked, 避免临时障碍永久损失覆盖.
  const double until = (now > 0.0 && retry_after_seconds > 0.0)
    ? now + retry_after_seconds : 0.0;
  markDisk(pose.x, pose.y, radius, CoverageCell::BLOCKED, false, false, until);
}

void CoverageGrid::expireBlocked(double now)
{
  if (!ready_ || !std::isfinite(now)) { return; }
  for (size_t i = 0; i < cells_.size(); ++i) {
    if (cells_[i] == CoverageCell::BLOCKED && blocked_until_[i] > 0.0 &&
        now >= blocked_until_[i]) {
      cells_[i] = CoverageCell::UNCOVERED;
      covered_history_[i] = 0;
      blocked_history_[i] = 0;
      blocked_until_[i] = 0.0;
    }
  }
}

void CoverageGrid::markUnreachable(const Pose2D & pose)
{
  if (!ready_) { return; }
  std::vector<uint8_t> reachable;
  bfsReach(pose, false, &reachable);
  if (reachable.size() != cells_.size()) {
    // 起点完全不可用: 所有未覆盖都视为不可达.
    markAllUncoveredBlocked();
    return;
  }
  for (size_t i = 0; i < cells_.size(); ++i) {
    if (cells_[i] == CoverageCell::UNCOVERED && reachable[i] == 0) {
      cells_[i] = CoverageCell::BLOCKED;
    blocked_history_[i] = 1;
    }
  }
}

size_t CoverageGrid::markComponentBlocked(const Pose2D & seed)
{
  int sx = 0;
  int sy = 0;
  if (!ready_ || !worldToCell(seed.x, seed.y, sx, sy)) { return 0; }
  if (cells_[index(sx, sy)] != CoverageCell::UNCOVERED) { return 0; }
  std::queue<std::pair<int, int>> queue;
  queue.push({sx, sy});
  cells_[index(sx, sy)] = CoverageCell::BLOCKED;
    blocked_history_[index(sx, sy)] = 1;
  size_t count = 0;
  const int dx[4] = {-1, 0, 1, 0};
  const int dy[4] = {0, -1, 0, 1};
  while (!queue.empty()) {
    const auto [cx, cy] = queue.front();
    queue.pop();
    ++count;
    for (int i = 0; i < 4; ++i) {
      const int nx = cx + dx[i];
      const int ny = cy + dy[i];
      if (!cellInBounds(nx, ny)) { continue; }
      const int idx = index(nx, ny);
      if (cells_[idx] != CoverageCell::UNCOVERED) { continue; }
      cells_[idx] = CoverageCell::BLOCKED;
      blocked_history_[idx] = 1;
      queue.push({nx, ny});
    }
  }
  return count;
}

void CoverageGrid::markAllUncoveredBlocked()
{
  if (!ready_) { return; }
  for (auto & cell : cells_) {
    if (cell == CoverageCell::UNCOVERED) { cell = CoverageCell::BLOCKED; }
  }
}

std::vector<std::vector<Pose2D>> CoverageGrid::blockedRegions(size_t min_cells) const
{
  std::vector<std::vector<Pose2D>> regions;
  if (!ready_) { return regions; }
  std::vector<uint8_t> seen(cells_.size(), 0);
  const int dx[4] = {-1, 0, 1, 0};
  const int dy[4] = {0, -1, 0, 1};
  for (unsigned int my = 0; my < info_.height; ++my) {
    for (unsigned int mx = 0; mx < info_.width; ++mx) {
      const int start = index(static_cast<int>(mx), static_cast<int>(my));
      if (seen[start] != 0 || cells_[start] != CoverageCell::BLOCKED) { continue; }
      std::queue<std::pair<int, int>> queue;
      queue.push({static_cast<int>(mx), static_cast<int>(my)});
      seen[start] = 1;
      size_t count = 0;
      int min_x = static_cast<int>(mx);
      int max_x = static_cast<int>(mx);
      int min_y = static_cast<int>(my);
      int max_y = static_cast<int>(my);
      while (!queue.empty()) {
        const auto [cx, cy] = queue.front();
        queue.pop();
        ++count;
        min_x = std::min(min_x, cx);
        max_x = std::max(max_x, cx);
        min_y = std::min(min_y, cy);
        max_y = std::max(max_y, cy);
        for (int i = 0; i < 4; ++i) {
          const int nx = cx + dx[i];
          const int ny = cy + dy[i];
          if (!cellInBounds(nx, ny)) { continue; }
          const int nidx = index(nx, ny);
          if (seen[nidx] != 0 || cells_[nidx] != CoverageCell::BLOCKED) { continue; }
          seen[nidx] = 1;
          queue.push({nx, ny});
        }
      }
      if (count < min_cells) { continue; }
      const double x0 = info_.origin.position.x + min_x * info_.resolution;
      const double y0 = info_.origin.position.y + min_y * info_.resolution;
      const double x1 = info_.origin.position.x + (max_x + 1) * info_.resolution;
      const double y1 = info_.origin.position.y + (max_y + 1) * info_.resolution;
      std::vector<Pose2D> box;
      box.push_back({x0, y0, 0.0});
      box.push_back({x1, y0, 0.0});
      box.push_back({x1, y1, 0.0});
      box.push_back({x0, y1, 0.0});
      regions.push_back(std::move(box));
    }
  }
  return regions;
}

CoverageStats CoverageGrid::stats() const
{
  CoverageStats s;
  for (size_t i=0; i<cells_.size(); ++i) {
    const auto cell = cells_[i];
    if (!quality_.empty() && cell == CoverageCell::UNCOVERED && (quality_[i]&Retried))
      ++s.retry_uncovered;
    switch (cell) {
      case CoverageCell::COVERED: ++s.covered; break;
      case CoverageCell::UNCOVERED: ++s.uncovered; break;
      case CoverageCell::BLOCKED: ++s.blocked; break;
      case CoverageCell::OBSTACLE: ++s.obstacle; break;
      case CoverageCell::UNKNOWN: ++s.unknown; break;
      case CoverageCell::OUTSIDE: ++s.outside; break;
    }
  }
  s.total = s.covered + s.uncovered + s.blocked;
  return s;
}

size_t CoverageGrid::dynamicCount() const
{
  size_t count = 0;
  for (const auto v : dynamic_) {
    if (v != 0) { ++count; }
  }
  return count;
}

std::vector<int8_t> CoverageGrid::plannerCostmap(
  const std::vector<int8_t> & /*map_data*/) const
{
  std::vector<int8_t> out(cells_.size(), 100);
  for (size_t i = 0; i < cells_.size(); ++i) {
    if (dynamic_[i] != 0 || inset_[i] != 0) { continue; }
    switch (cells_[i]) {
      case CoverageCell::UNCOVERED:
      case CoverageCell::COVERED:
        out[i] = 0;
        break;
      case CoverageCell::OUTSIDE:
        out[i] = 100;  // 区域边界是车体中心的硬边界
        break;
      default:
        out[i] = 100;
        break;
    }
  }
  return out;
}

std::vector<int8_t> CoverageGrid::encode() const
{
  std::vector<int8_t> out(cells_.size(), -1);
  for (size_t i = 0; i < cells_.size(); ++i) {
    if (dynamic_[i] != 0) {
      out[i] = 100;
      continue;
    }
    switch (cells_[i]) {
      case CoverageCell::UNCOVERED: out[i] = 0; break;
      case CoverageCell::COVERED: out[i] = 50; break;
      case CoverageCell::BLOCKED: out[i] = 80; break;
      case CoverageCell::OBSTACLE: out[i] = 100; break;
      case CoverageCell::UNKNOWN:
      case CoverageCell::OUTSIDE: out[i] = -1; break;
    }
  }
  return out;
}

}  // namespace core
}  // namespace rosiwit_navigation
