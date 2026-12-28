#include "hybrid_astar_planner.hpp"
#include "rosiwit_navigation/nav_core/costmap_layer.hpp"
#include "rosiwit_navigation/nav_core/distance_field.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <thread>

namespace rosiwit_navigation
{
namespace planners
{
namespace
{
constexpr double kObstacleThreshold = 100.0;  // nav_msgs 语义: >=100 不可通行
constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double a)
{
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

bool pointInPoly(double x, double y, const core::Footprint & poly)
{
  if (poly.size() < 3) return false;
  bool inside = false;
  const size_t n = poly.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = poly[i].first, yi = poly[i].second;
    const double xj = poly[j].first, yj = poly[j].second;
    if (((yi > y) != (yj > y)) &&
        (x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi)) {
      inside = !inside;
    }
  }
  return inside;
}

bool segIntersect(double ax, double ay, double bx, double by,
                  double cx, double cy, double dx, double dy)
{
  auto cross = [](double ox, double oy, double px, double py, double qx, double qy) {
    return (px - ox) * (qy - oy) - (py - oy) * (qx - ox);
  };
  const double d1 = cross(ax, ay, bx, by, cx, cy);
  const double d2 = cross(ax, ay, bx, by, dx, dy);
  const double d3 = cross(cx, cy, dx, dy, ax, ay);
  const double d4 = cross(cx, cy, dx, dy, bx, by);
  if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
      ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return true;
  return false;
}

bool polygonIntersectsRect(const core::Footprint & poly,
                           double x0, double y0, double x1, double y1)
{
  if (poly.empty()) return false;
  if (pointInPoly(0.5 * (x0 + x1), 0.5 * (y0 + y1), poly)) return true;
  for (const auto & p : poly) {
    if (p.first >= x0 && p.first <= x1 && p.second >= y0 && p.second <= y1) {
      return true;
    }
  }
  const double rx[4] = {x0, x1, x1, x0};
  const double ry[4] = {y0, y0, y1, y1};
  for (size_t i = 0; i < poly.size(); ++i) {
    const auto & a = poly[i];
    const auto & b = poly[(i + 1) % poly.size()];
    for (int e = 0; e < 4; ++e) {
      if (segIntersect(a.first, a.second, b.first, b.second,
                       rx[e], ry[e], rx[(e + 1) % 4], ry[(e + 1) % 4])) {
        return true;
      }
    }
  }
  return false;
}
}  // namespace

HybridAStarPlanner::HybridAStarPlanner()
  : logger_("hybrid_astar_planner")
{
  buildPrimitives();
}

bool HybridAStarPlanner::initialize(const core::PlannerConfig & config)
{
  config_ = config;
  heuristic_weight_ = std::max(1.0, config_.heuristic_weight);
  if (!config_.name.empty()) planner_name_ = config_.name;
  if (config_.resolution > 0.0) resolution_ = config_.resolution;
  buildPrimitives();
  LOG_INFO(logger_, "Hybrid A* initialized (res=%.3f, step=%.3f, bins=%d)",
           resolution_, step_length_, heading_bins_);
  return true;
}

void HybridAStarPlanner::buildPrimitives()
{
  primitives_.clear();
  // 前进/后退各 3 种曲率，覆盖直线、左转、右转。
  const double forward[] = {0.35, 0.60};
  const double curvatures[] = {-1.2, 0.0, 1.2};
  if (!config_.reverse_only) {
    for (double d : forward) {
      for (double k : curvatures) primitives_.push_back({d, k, 0.0});
    }
  }
  if (config_.allow_reverse) {
    const double reverse = -std::min(
      std::fabs(0.35), config_.max_reverse_distance > 0.0
                           ? config_.max_reverse_distance : 0.35);
    for (double k : curvatures) primitives_.push_back({reverse, k, 0.0});
  }
  // 原地旋转基元 (distance=0): 前进-only 模式(清洁导航, 禁止倒车)下靠它
  // 掉头/对正航向, 是"不需要倒车也能走出窄空间"的关键.
  // 步长可配 (默认 30°)。窄处 30° 一步的扫掠面太大, 会被 footprint 检查整段否掉;
  // 15° 时同样的空间能"小步挪", 搜索成功率高得多。
  const double kTurn = std::max(1.0, config_.turn_step_deg) * M_PI / 180.0;
  primitives_.push_back({0.0, 0.0, kTurn});
  primitives_.push_back({0.0, 0.0, -kTurn});
}

void HybridAStarPlanner::setCostmap(const core::Costmap & costmap)
{
  const auto & info = costmap.grid ? costmap.grid->info : core::CostmapGridInfo{};
  const size_t nx = info.width, ny = info.height;
  const bool valid_geom = costmap.grid && nx > 0 && ny > 0 &&
    nx <= (std::numeric_limits<size_t>::max() / ny) &&
    std::isfinite(info.resolution) && info.resolution > 0.0 &&
    std::isfinite(info.origin.position.x) && std::isfinite(info.origin.position.y);
  const size_t cells = valid_geom ? nx * ny : 0;
  const bool valid_grid_data = valid_geom && costmap.grid->data.size() == cells;
  const bool data_ok = costmap.data.empty() || costmap.data.size() == cells;
  if (!valid_geom || !valid_grid_data || !data_ok) {
    LOG_ERROR(logger_, "Invalid costmap geometry/data");
    costmap_.reset();
    costmap_data_.clear();
    nx_ = ny_ = 0;
    return;
  }
  // The private merged grid cannot be mutated by a caller reusing its
  // input buffer. Compare both sources, including unknown and keepout cells.
  const bool same_geometry = costmap_ && nx_ == nx && ny_ == ny &&
    resolution_ == info.resolution && costmap_->grid->info.resolution == info.resolution &&
    origin_x_ == info.origin.position.x && origin_y_ == info.origin.position.y;
  if (same_geometry && costmap.grid->data == costmap_data_ &&
      (costmap.data.empty() || costmap.data == costmap_data_)) { return; }

  auto merged = std::make_shared<core::Costmap>(costmap);
  nx_ = info.width;
  ny_ = info.height;
  resolution_ = info.resolution;
  origin_x_ = info.origin.position.x;
  origin_y_ = info.origin.position.y;

  const bool use_data = !costmap.data.empty();
  merged->data.resize(cells);
  for (size_t i = 0; i < cells; ++i) {
    const int g = costmap.grid->data[i];
    const int d = use_data ? costmap.data[i] : g;
    if (g >= 100 || d >= 100) {
      merged->data[i] = 100;
    } else if (g < 0 || d < 0) {
      merged->data[i] = -1;
    } else {
      merged->data[i] = static_cast<int8_t>(std::max(g, d));
    }
  }
  if (same_geometry && merged->data == costmap_data_) { return; }
  costmap_data_ = merged->data;
  merged->grid = std::make_shared<core::CostmapGrid>();
  merged->grid->info = info;
  merged->grid->data = costmap_data_;
  costmap_ = std::move(merged);
  step_length_ = std::max(0.25, 8.0 * resolution_);
  buildInflationField();
  LOG_INFO(logger_, "Costmap set: %ux%u res=%.3f step=%.3f",
           nx_, ny_, resolution_, step_length_);
}

void HybridAStarPlanner::setInscribedRadius(double radius)
{
  const double value = std::max(0.0, radius);
  if (value == inscribed_radius_) { return; }
  inscribed_radius_ = value;
  if (costmap_) { buildInflationField(); }
}

void HybridAStarPlanner::setInflationRadius(double radius_meters)
{
  const double value = std::max(0.0, radius_meters);
  if (value == inflation_radius_) { return; }
  inflation_radius_ = value;
  if (costmap_ && costmap_data_.size() == static_cast<size_t>(nx_) * ny_)
    buildInflationField();
}

void HybridAStarPlanner::setCostScalingFactor(double factor)
{
  if (factor == cost_scaling_factor_) { return; }
  cost_scaling_factor_ = factor;
  if (costmap_ && costmap_data_.size() == static_cast<size_t>(nx_) * ny_)
    buildInflationField();
}

void HybridAStarPlanner::setRobotFootprint(const core::Footprint & footprint)
{
  footprint_ = footprint;
  footprint_samples_ = core::sampleFootprint(footprint_, footprint_sample_spacing_);
  coarse_footprint_samples_ = core::sampleFootprint(
    footprint_, std::max(0.20, footprint_sample_spacing_));
  // 外接圆 = 原点到最远顶点. 中心离障碍 >= 它 => **任何朝向**都无碰撞,
  // 可以跳过 footprint 采样 (保守充分, 与内切圆相反: 内切只能用来判"必然碰撞").
  circumscribed_radius_ = 0.0;
  for (const auto & v : footprint_) {
    circumscribed_radius_ = std::max(circumscribed_radius_, std::hypot(v.first, v.second));
  }
  LOG_INFO(logger_, "Robot footprint: %zu vertices, %zu samples (search %zu), circumscribed r=%.3f",
             footprint_.size(), footprint_samples_.size(), coarse_footprint_samples_.size(), circumscribed_radius_);
}

void HybridAStarPlanner::buildInflationField()
{
  const size_t n = static_cast<size_t>(nx_) * ny_;
  inflation_field_.assign(n, 0);
  obstacle_dist_m_.assign(n, 1e3f);
  if (n == 0 || costmap_data_.size() != n) return;

  const int radius_cells = std::max(1, static_cast<int>(
    std::ceil(inflation_radius_ / std::max(1e-6, resolution_))));
  // 精确欧氏距离 (单位=格). 以前是 4 邻域 BFS = 曼哈顿距离, 45° 方向偏大 √2,
  // 导致外接圆快速放行把 0.585m 的判据放宽到 0.41m, 且膨胀场是菱形。
  // unknown(-1) 是"阻断边界", 不是实体障碍; 只有真实占据(100)产生膨胀场.
  std::vector<uint8_t> lethal(n, 0);
  for (size_t i = 0; i < n; ++i) {
    if (costmap_data_[i] >= core::kCostLethal || costmap_data_[i] < 0) { lethal[i] = 1; }
  }
  const std::vector<float> dist = core::euclideanDistanceCells(
    lethal, static_cast<unsigned int>(nx_), static_cast<unsigned int>(ny_));
  for (size_t i = 0; i < n; ++i) {
    obstacle_dist_m_[i] = dist[i] * static_cast<float>(resolution_);
  }
  if (inflation_radius_ <= 0.0) return;   // 只建距离场 (外接圆快速接受用)

  // 膨胀代价: 对齐 nav2_cm2d inflation_layer.
  //   d < inscribed          -> 100 (贴死)
  //   d >= inscribed         -> 100*exp(-cost_scaling_factor*(d - inscribed))
  //   d > inflation_radius   -> 0
  // 旧的线性 1-d/r 在通道中段的梯度是常数, 规划器没有明显理由走中轴;
  // 指数势场在贴近障碍处涨得极快, 规划器就会主动挑"离两边都远"的位置。
  for (size_t i = 0; i < n; ++i) {
    const double d_m = static_cast<double>(dist[i]) * resolution_;
    if (d_m > inflation_radius_) continue;
    double cost = 0.0;
    if (d_m <= inscribed_radius_) {
      cost = 100.0;
    } else if (cost_scaling_factor_ > 0.0) {
      cost = 100.0 * std::exp(-cost_scaling_factor_ * (d_m - inscribed_radius_));
    } else {
      // 退回旧的线性势场 (兼容老配置)
      cost = 100.0 * (1.0 - d_m / std::max(1e-6, inflation_radius_));
    }
    inflation_field_[i] = static_cast<int8_t>(
      std::max(0.0, std::min(100.0, std::round(cost))));
  }
}

int8_t HybridAStarPlanner::inflationCostAt(int ix, int iy) const
{
  if (ix < 0 || iy < 0 || ix >= static_cast<int>(nx_) ||
      iy >= static_cast<int>(ny_) ||
      inflation_field_.size() != static_cast<size_t>(nx_) * ny_)
    return 0;
  return inflation_field_[static_cast<size_t>(iy) * nx_ + ix];
}

bool HybridAStarPlanner::worldToGrid(double x, double y, int & ix, int & iy) const
{
  ix = static_cast<int>(std::floor((x - origin_x_) / resolution_));
  iy = static_cast<int>(std::floor((y - origin_y_) / resolution_));
  return ix >= 0 && iy >= 0 &&
         ix < static_cast<int>(nx_) && iy < static_cast<int>(ny_);
}

int HybridAStarPlanner::headingIndex(double theta) const
{
  int idx = static_cast<int>(std::floor((normalizeAngle(theta) + kPi) /
                                        (2.0 * kPi) * heading_bins_));
  if (idx < 0) idx = 0;
  if (idx >= heading_bins_) idx = heading_bins_ - 1;
  return idx;
}

int HybridAStarPlanner::stateKey(int ix, int iy, int itheta) const
{
  return (iy * static_cast<int>(nx_) + ix) * heading_bins_ + itheta;
}

bool HybridAStarPlanner::snapGoalToFree(const core::Pose2D & goal,
                                        core::Pose2D & snapped) const
{
  const double tol = std::max(0.0, config_.goal_tolerance);
  if (tol <= 0.0) return false;
  int gx = 0, gy = 0;
  if (!worldToGrid(goal.x, goal.y, gx, gy)) return false;
  const int r = std::max(1, static_cast<int>(std::ceil(tol / resolution_)));
  const int r2 = r * r;
  double best_d2 = 1e9;
  int best_cost = 1000;
  bool found = false;
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      const int d2 = dx * dx + dy * dy;
      if (d2 > r2) continue;
      const int ix = gx + dx;
      const int iy = gy + dy;
      if (isObstacle(ix, iy)) continue;
      core::Pose2D p;
      p.x = origin_x_ + (static_cast<double>(ix) + 0.5) * resolution_;
      p.y = origin_y_ + (static_cast<double>(iy) + 0.5) * resolution_;
      p.theta = goal.theta;
      if (!checkPoseExact(p)) continue;
      const int c = static_cast<int>(costAt(ix, iy));
      // 最近优先; 同距离时优先代价更低 (free 优先于 unknown=99) 的格
      if (d2 < best_d2 || (d2 == best_d2 && c < best_cost)) {
        best_d2 = d2;
        best_cost = c;
        snapped = p;
        found = true;
      }
    }
  }
  if (found) {
    LOG_WARN(logger_,
             "Goal in obstacle (%.2f, %.2f); snapped %.2fm to free cell (%.2f, %.2f)",
             goal.x, goal.y, std::sqrt(best_d2) * resolution_,
             snapped.x, snapped.y);
  }
  return found;
}

bool HybridAStarPlanner::isObstacle(int ix, int iy) const
{
  if (ix < 0 || iy < 0 || ix >= static_cast<int>(nx_) || iy >= static_cast<int>(ny_)) {
    return true;
  }
  const int8_t c = costAt(ix, iy);
  return c < 0 || c >= kObstacleThreshold;   // -1 unknown: 阻断但不膨胀
}

int8_t HybridAStarPlanner::costAt(int ix, int iy) const
{
  if (ix < 0 || iy < 0 || ix >= static_cast<int>(nx_) || iy >= static_cast<int>(ny_) ||
      costmap_data_.empty()) {
    return -1;   // 界外 = 不可通行
  }
  return costmap_data_[static_cast<size_t>(iy) * nx_ + ix];
}

// footprint 覆盖区域内的最大膨胀代价 (0..100): 让规划代价真正考虑车体轮廓.
int8_t HybridAStarPlanner::footprintInflationCost(const core::Pose2D & pose) const
{
  if (footprint_samples_.empty() || inflation_field_.empty()) {
    int ix = 0, iy = 0;
    if (!worldToGrid(pose.x, pose.y, ix, iy)) return 100;
    return inflationCostAt(ix, iy);
  }
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  int8_t worst = 0;
  for (const auto & lp : footprint_samples_) {
    const double wx = pose.x + c * lp.first - s * lp.second;
    const double wy = pose.y + s * lp.first + c * lp.second;
    const int ix = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
    const int iy = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
    const int8_t v = inflationCostAt(ix, iy);
    if (v > worst) worst = v;
  }
  return worst;
}

bool HybridAStarPlanner::checkPose(const core::Pose2D & pose) const
{
  if (!costmap_ || !costmap_->grid) return false;
  int ix = 0, iy = 0;
  if (!worldToGrid(pose.x, pose.y, ix, iy)) return false;

  // 快速早退: 先查中心格 (单次查表). 大量候选在这一步就能否掉,
  // 不必为每个候选做 ~60 次 footprint 采样 (Hybrid A* 扩展成本的主因).
  if (isObstacle(ix, iy)) return false;

  // 外接圆快速接受 (保守充分): 中心到最近 lethal >= 外接圆半径 (0.585) 时,
  // 车体**任何朝向**都不可能碰 -> O(1) 放行, 省掉一次 footprint 采样.
  // 开阔区(绝大多数扩展)都命中; 走廊/门口(余量 0.40 < 0.585) 不命中,
  // 继续走精确采样, 所以不会放宽窄道判据.
  if (circumscribed_radius_ > 0.0 && !obstacle_dist_m_.empty()) {
    const size_t didx = static_cast<size_t>(iy) * nx_ + ix;
    if (didx < obstacle_dist_m_.size() &&
        obstacle_dist_m_[didx] >= static_cast<float>(circumscribed_radius_ + 0.75 * resolution_)) {
      return true;
    }
  }

  // Orientation-aware: check the actual polygon when supplied.  The radius
  // circle remains the fallback for callers that only know a robot radius.
  if (!footprint_samples_.empty()) {
    // 先做便宜的粗边界采样快速拒绝; 通过后再用精确 footprint 覆盖检查
    // (含 footprint 内部格心), 与执行前的 pathFootprintClear 判定对齐.
    // 只检查边界粗采样会漏掉穿过 footprint 内部的薄障碍 (1 格扫描墙/局部
    // costmap 障碍), 规划出不可执行路径后在执行前被拒 -> 反复恢复/卡死.
    if (core::footprintCost(*costmap_->grid, pose, coarse_footprint_samples_) < 100)
      return checkPoseExact(pose);
    // Recovery-only start clearance: the robot is already standing inside the
    // occupied cells (stale map / charger / self-projection).  Ignore both the
    // footprint and the centre cell inside start_relax_radius so a reverse path
    // can leave; outside that radius the normal costmap applies.  Normal
    // planning sets start_relax_radius=0 and never takes this branch.
    if (start_relaxed_ && config_.start_relax_radius > 0.0 &&
        std::hypot(pose.x - start_pose_.x, pose.y - start_pose_.y) <=
          config_.start_relax_radius) {
      return true;
    }
    return false;
  }

  const int r = std::max(1, static_cast<int>(std::ceil(robot_radius_ / resolution_)));
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      if (dx * dx + dy * dy > r * r) continue;
      if (isObstacle(ix + dx, iy + dy)) return false;
    }
  }
  return true;
}

bool HybridAStarPlanner::checkPoseExact(const core::Pose2D & pose) const
{
  if (!costmap_ || !costmap_->grid || costmap_data_.empty()) return false;
  if (footprint_.empty()) return checkPose(pose);
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  core::Footprint world;
  world.reserve(footprint_.size());
  for (const auto & p : footprint_) {
    const double wx = pose.x + c * p.first - s * p.second;
    const double wy = pose.y + s * p.first + c * p.second;
    world.emplace_back(wx, wy);
    min_x = std::min(min_x, wx); max_x = std::max(max_x, wx);
    min_y = std::min(min_y, wy); max_y = std::max(max_y, wy);
  }
  const double res = resolution_;
  const int x0 = std::max(0, static_cast<int>(std::floor((min_x - origin_x_) / res)));
  const int y0 = std::max(0, static_cast<int>(std::floor((min_y - origin_y_) / res)));
  const int x1 = std::min(static_cast<int>(nx_) - 1,
    static_cast<int>(std::floor((max_x - origin_x_) / res)));
  const int y1 = std::min(static_cast<int>(ny_) - 1,
    static_cast<int>(std::floor((max_y - origin_y_) / res)));
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const int8_t v = costAt(x, y);
      if (!(v >= core::kCostLethal || v < 0)) continue;
      const double cx0 = origin_x_ + x * res;
      const double cy0 = origin_y_ + y * res;
      if (polygonIntersectsRect(world, cx0, cy0, cx0 + res, cy0 + res)) {
        if (start_relaxed_ && config_.start_relax_radius > 0.0 &&
            std::hypot(pose.x - start_pose_.x, pose.y - start_pose_.y) <=
              config_.start_relax_radius) {
          return true;
        }
        return false;
      }
    }
  }
  return true;
}

bool HybridAStarPlanner::checkArc(
  const core::Pose2D & from, const MotionPrimitive & motion, core::Pose2D & to) const
{
  const double sign = motion.distance >= 0.0 ? 1.0 : -1.0;
  const double distance = std::fabs(motion.distance);

  // 原地旋转: 位置不变, 只转航向. 必须按中间姿态采样检查 —— 车头/车尾是绕着
  // 中心扫过去的, 只查终点会把"旋转过程中扫到墙"判成可行 (门洞/贴墙处 30° 旋转
  // 的中间姿态最危险, 安全层的旋转停障圆 r≈0.71 事后又会把这条路径否掉)。
  if (distance < 1e-9) {
    const double span = std::fabs(motion.dtheta);
    const int steps = std::max(2, static_cast<int>(
      std::ceil(span / (10.0 * M_PI / 180.0))));
    core::Pose2D p = from;
    for (int i = 1; i <= steps; ++i) {
      p.theta = normalizeAngle(
        from.theta + motion.dtheta * (static_cast<double>(i) / steps));
      if (!checkPose(p)) return false;
    }
    to = p;
    return true;
  }
  const int samples = std::max(2, static_cast<int>(std::ceil(distance / (resolution_ * 0.8))));
  const double ds = distance / samples;

  double x = from.x;
  double y = from.y;
  double th = from.theta;
  for (int i = 0; i < samples; ++i) {
    const double dtheta = motion.curvature * ds * sign;
    // 小步圆弧积分，比一次弦长更贴近真实车辆轨迹。
    const double mid_th = th + 0.5 * dtheta;
    x += std::cos(mid_th) * ds * sign;
    y += std::sin(mid_th) * ds * sign;
    th = normalizeAngle(th + dtheta);
  }
  // 碰撞检查只取弧中点和端点: footprint 检查是 Hybrid A* 的主要开销
  // (~50 采样点/次). 0.35~0.6m 的小弧用两点采样足够, 角点擦碰由控制器
  // 的 footprint 代价和 safety 层兜底.
  {
    const double half_th = from.theta;
    const double mid_dtheta = motion.curvature * (distance * 0.5) * sign;
    core::Pose2D mid;
    mid.x = from.x + std::cos(half_th + 0.5 * mid_dtheta) * (distance * 0.5) * sign;
    mid.y = from.y + std::sin(half_th + 0.5 * mid_dtheta) * (distance * 0.5) * sign;
    mid.theta = normalizeAngle(half_th + mid_dtheta);
    if (!checkPose(mid)) return false;
  }
  to = {x, y, th};
  return checkPose(to);
}

double HybridAStarPlanner::heuristic(
  const core::Pose2D & a, const core::Pose2D & b) const
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::hypot(dx, dy) + 0.25 * std::fabs(normalizeAngle(a.theta - b.theta));
}

core::Path HybridAStarPlanner::reconstruct(
  const std::vector<Node> & nodes, int goal_index) const
{
  // Reconstruct the actual arcs, not just the node centers.  A straight line
  // between two arc endpoints can cut a footprint corner even though both
  // endpoints are collision-free.
  std::vector<int> chain;
  for (int index = goal_index; index >= 0; index = nodes[index].parent)
    chain.push_back(index);
  std::reverse(chain.begin(), chain.end());

  core::Path path;
  if (chain.empty()) return path;
  auto add_pose = [&path](double x, double y, double theta, double direction) {
    core::PathPoint pt;
    pt.pose = core::Pose2D(x, y, theta);
    pt.velocity_x = direction;
    path.points.push_back(pt);
  };
  add_pose(nodes[chain.front()].x, nodes[chain.front()].y,
           nodes[chain.front()].theta, 0.0);

  for (size_t k = 1; k < chain.size(); ++k) {
    const Node & from = nodes[chain[k - 1]];
    const Node & to = nodes[chain[k]];
    const MotionPrimitive & m = to.motion;
    if (std::fabs(m.distance) < 1e-9) {
      // 原地旋转段: 位置不变, 朝向变化; velocity_x=0 供执行器识别
      add_pose(from.x, from.y, normalizeAngle(from.theta + m.dtheta), 0.0);
      continue;
    }
    const double sign = m.distance >= 0.0 ? 1.0 : -1.0;
    const double distance = std::fabs(m.distance);
    const int samples = std::max(2, static_cast<int>(
      std::ceil(distance / std::max(1e-6, resolution_ * 0.8))));
    const double ds = distance / static_cast<double>(samples);
    double x = from.x;
    double y = from.y;
    double th = from.theta;
    for (int i = 0; i < samples; ++i) {
      const double dtheta = m.curvature * ds * sign;
      const double mid_th = th + 0.5 * dtheta;
      x += std::cos(mid_th) * ds * sign;
      y += std::sin(mid_th) * ds * sign;
      th = normalizeAngle(th + dtheta);
      add_pose(x, y, th, sign);
    }
  }
  return path;
}

core::Result<core::Path> HybridAStarPlanner::plan(
  const core::Pose2D & start, const core::Pose2D & goal)
{
  if (!costmap_ || !costmap_->grid || costmap_data_.empty()) {
    return core::Result<core::Path>::error(
      core::ErrorCode::NOT_INITIALIZED, "Costmap not set");
  }

  const uint64_t my_token = ++request_token_;
  cancel_flag_.store(false);
  planning_active_ = true;
  const auto begin = std::chrono::steady_clock::now();
  const int max_iterations = config_.max_iterations > 0 ? config_.max_iterations : 200000;
  const double timeout = config_.timeout > 0.0 ? config_.timeout : 2.0;

  int sx = 0, sy = 0, gx = 0, gy = 0;
  if (!worldToGrid(start.x, start.y, sx, sy)) {
    planning_active_ = false;
    return core::Result<core::Path>::error(
      core::ErrorCode::START_IN_OBSTACLE, "Start outside costmap");
  }
  if (!worldToGrid(goal.x, goal.y, gx, gy)) {
    planning_active_ = false;
    return core::Result<core::Path>::error(
      core::ErrorCode::GOAL_IN_OBSTACLE, "Goal outside costmap");
  }
  if (isObstacle(sx, sy)) {
    planning_active_ = false;
    return core::Result<core::Path>::error(
      core::ErrorCode::START_IN_OBSTACLE, "Start in obstacle");
  }
  start_pose_ = start;
  // Recovery planner (start_relax_radius > 0) keeps footprint relaxation active
  // even when the start pose is free after the caller cleared the cells under
  // the current footprint.  As soon as the robot moves, its footprint sweeps
  // cells that were not under the original footprint; without this the reverse
  // escape would still be rejected a few centimetres from the start.
  // Normal planner sets start_relax_radius=0, so its behaviour is unchanged.
  start_relaxed_ = config_.start_relax_radius > 0.0;
  if (!checkPoseExact(start) && start_relaxed_) {
    LOG_WARN(logger_, "Start footprint overlaps costmap; recovery start clearance=%.2fm",
             config_.start_relax_radius);
  }
  if (!checkPoseExact(start)) {
    planning_active_ = false;
    return core::Result<core::Path>::error(
      core::ErrorCode::START_IN_OBSTACLE, "Start in obstacle");
  }
  core::Pose2D goal_used = goal;
  if (isObstacle(gx, gy) || !checkPoseExact(goal)) {
    // 目标点在障碍/膨胀区里: 与 nav2_navfn_planner 的 tolerance 一致,
    // 在 goal_tolerance 半径内找一个 footprint-free 的最近格作为实际目标.
    // 现场最常见的是清洁路径起点压在墙脚/未建图边上 -> 以前每帧都判
    // "Goal in obstacle", 只能掉到 A* 兜底, 走到完全不对的路径.
    core::Pose2D snapped;
    if (!snapGoalToFree(goal, snapped)) {
      planning_active_ = false;
      return core::Result<core::Path>::error(
        core::ErrorCode::GOAL_IN_OBSTACLE, "Goal in obstacle (no free cell within tolerance)");
    }
    goal_used = snapped;
    if (!worldToGrid(goal_used.x, goal_used.y, gx, gy)) {
      planning_active_ = false;
      return core::Result<core::Path>::error(
        core::ErrorCode::GOAL_IN_OBSTACLE, "Snapped goal outside costmap");
    }
  }

  std::vector<Node> nodes;
  nodes.reserve(4096);
  std::unordered_map<int, double> best_g;
  std::priority_queue<QueueItem> open;

  Node start_node;
  start_node.x = start.x;
  start_node.y = start.y;
  start_node.theta = start.theta;
  start_node.g = 0.0;
  start_node.f = heuristic(start, goal_used);
  start_node.ix = sx;
  start_node.iy = sy;
  start_node.itheta = headingIndex(start.theta);
  nodes.push_back(start_node);
  best_g[stateKey(sx, sy, start_node.itheta)] = 0.0;
  open.push({start_node.f, 0});

  // A nearby goal can be behind the last node. Validate the entire
  // turn / straight / turn connector, including the offset body sweep.
  core::Path connector;
  double reach = 0.1;
  for (const auto & p : footprint_) reach = std::max(reach, std::hypot(p.first, p.second));
  auto connect = [&](const Node & from, double distance, double heading, bool reverse) {
    connector.points.clear();
    const double step = std::max(1e-4, 0.5 * resolution_);
    core::Pose2D p{from.x, from.y, from.theta};
    auto append = [&](double direction) {
      core::PathPoint pt;
      pt.pose = p;
      pt.velocity_x = direction;
      connector.points.push_back(pt);
    };
    auto rotate = [&](double target) {
      const double initial = p.theta;
      const double delta = normalizeAngle(target - initial);
      if (std::fabs(delta) < 1e-8) return true;
      const int count = static_cast<int>(std::ceil(std::fabs(delta) / std::min(0.04, step / reach)));
      for (int i = 1; i <= count; ++i) {
        p.theta = normalizeAngle(initial + delta * i / count);
        if (!checkPoseExact(p)) return false;
      }
      append(0.0);
      return true;
    };
    if (distance > 1e-8) {
      if (!rotate(heading)) return false;
      const int n = static_cast<int>(std::ceil(distance / step));
      for (int i = 1; i <= n; ++i) {
        const double t = static_cast<double>(i) / n;
        p.x = from.x + t * (goal_used.x - from.x);
        p.y = from.y + t * (goal_used.y - from.y);
        if (!checkPoseExact(p)) return false;
        append(reverse ? -1.0 : 1.0);
      }
    }
    return rotate(goal_used.theta);
  };
  int goal_index = -1;
  int iterations = 0;
  while (!open.empty() && iterations++ < max_iterations) {
    if (cancel_flag_.load() || request_token_.load() != my_token) break;
    if ((iterations & 0x3f) == 0) {
      const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - begin).count();
      if (elapsed > timeout) break;
    }

    const QueueItem item = open.top();
    open.pop();
    const Node current = nodes[item.index];
    if (current.f > item.f + 1e-9) continue;

    const double dx = goal_used.x - current.x, dy = goal_used.y - current.y;
    const double distance = std::hypot(dx, dy);
    const double near = std::max(0.18, 3.0 * resolution_);
    if (distance <= std::max(near, 0.5)) {
      const double bearing = std::atan2(dy, dx);
      const bool backwards = std::cos(bearing - current.theta) < 0;
      for (bool reverse : {backwards, !backwards}) {
        if (reverse && (!config_.allow_reverse ||
            (config_.max_reverse_distance > 0 && distance > config_.max_reverse_distance))) continue;
        if (!reverse && config_.reverse_only) continue;
        const double heading = normalizeAngle(bearing + (reverse ? M_PI : 0.0));
        // Prefer an aligned straight finish before the next fixed-length primitive overshoots.
        if (distance > near && std::fabs(normalizeAngle(heading - current.theta)) > 0.12) continue;
        if (connect(current, distance, heading, reverse)) {
          goal_index = item.index;
          break;
        }
      }
      if (goal_index >= 0) break;
    }

    for (const auto & primitive : primitives_) {
      core::Pose2D next;
      if (!checkArc({current.x, current.y, current.theta}, primitive, next)) continue;
      const int ix = static_cast<int>(std::floor((next.x - origin_x_) / resolution_));
      const int iy = static_cast<int>(std::floor((next.y - origin_y_) / resolution_));
      const int ith = headingIndex(next.theta);
      const int key = stateKey(ix, iy, ith);

      double travel = std::fabs(primitive.distance);
      if (travel < 1e-9) travel = 0.08;   // 原地旋转的基础代价 (避免零代价循环)
      const double reversing_penalty = primitive.distance < 0.0 ? 1.35 : 1.0;
      const double heading_penalty = std::fabs(primitive.curvature) * 0.08 +
                                     std::fabs(primitive.dtheta) * 0.5;
      // 膨胀代价加权: 只查硬障碍会让路径贴墙 (0 余量), 控制器的 footprint +
      // 实时 scan 跟不进去 -> 卡死. 提高膨胀权重让路径在通道里自然居中,
      // 但窄口仍是"更贵"而不是"不可通行".
      // 代价必须按 footprint 算, 不能只看中心格: 否则车体一半悬在代价区也和
      // 居中一样便宜 (用户反馈"旁边有空地却贴着代价区走").
      const double fp_infl = footprintInflationCost(next);
      // 全部 0..100 刻度: costAt/100 与 fp_infl/100 都是 0..1 的归一化代价.
      // 膨胀权重 2.82 = 旧 8.0*(90/255), 保持已验证的贴边行为不变.
      // 膨胀代价封顶 60: 通道里 footprint 长期压在 80~100 的代价上, 不封顶会让
      // 每一小步都乘 3.8, 整片代价面被抹平 -> A* 退化成 Dijkstra (实测 12.8s).
      const double infl_capped = std::min<double>(60.0, static_cast<double>(fp_infl));
      const double cost_factor =
        1.0 + static_cast<double>(std::max<int8_t>(0, costAt(ix, iy))) / 100.0 * 1.5 +
        2.82 * infl_capped / 100.0;
      const double g = current.g + travel * cost_factor * reversing_penalty + heading_penalty;

      auto it = best_g.find(key);
      if (it != best_g.end() && it->second <= g) continue;
      best_g[key] = g;

      Node node;
      node.x = next.x;
      node.y = next.y;
      node.theta = next.theta;
      node.g = g;
      node.f = g + heuristic_weight_ * heuristic(next, goal_used);
      node.parent = item.index;
      node.ix = ix;
      node.iy = iy;
      node.itheta = ith;
      node.motion = primitive;
      nodes.push_back(node);
      open.push({node.f, static_cast<int>(nodes.size()) - 1});
    }

    if (iterations % 2000 == 0) {
    }
  }

  planning_active_ = false;
  if (goal_index < 0) {
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - begin).count();
    const bool cancelled = cancel_flag_.load() || request_token_.load() != my_token;
    const char * why = cancelled ? "cancelled"
        : (elapsed > timeout ? "timeout"
        : (iterations >= max_iterations ? "max_iterations" : "exhausted"));
    // 这三种原因的处置完全不同: timeout/迭代上限 -> 加预算或换基元;
    // exhausted -> 真的没解 (被障碍/轮廓判死)。以前统一报 "No valid path found"。
    LOG_WARN(logger_, "No goal: iter=%d nodes=%zu open=%zu elapsed=%.2fs why=%s",
             iterations, nodes.size(), open.size(), elapsed, why);
    const std::string msg = std::string("No valid path (") + why + ", iter=" +
        std::to_string(iterations) + ", nodes=" + std::to_string(nodes.size()) + ")";
    return core::Result<core::Path>::error(
      cancelled ? core::ErrorCode::PLANNING_FAILED : core::ErrorCode::NO_VALID_PATH,
      cancelled ? "Planning cancelled" : msg);
  }

  core::Path path = reconstruct(nodes, goal_index);
  path.points.insert(path.points.end(), connector.points.begin(), connector.points.end());
  if (path.points.size() < 2) path.points.push_back(path.points.front());
  path.points.back().pose = goal_used;
  LOG_INFO(logger_, "Hybrid A* path: %zu points, %d iterations", path.points.size(), iterations);
  {
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - begin).count();
    LOG_INFO(logger_, "Hybrid A* plan time: %.1f ms", ms);
  }
  return core::Result<core::Path>::ok(path);
}

void HybridAStarPlanner::planAsync(
  const core::Pose2D & start, const core::Pose2D & goal,
  std::function<void(const core::Result<core::Path> &)> callback)
{
  std::thread([this, start, goal, callback]() {
    callback(plan(start, goal));
  }).detach();
}

void HybridAStarPlanner::cancel()
{
  cancel_flag_.store(true);
  ++request_token_;
  planning_active_ = false;
}

void HybridAStarPlanner::reset()
{
  cancel_flag_.store(false);
  planning_active_ = false;
}

}  // namespace planners
}  // namespace rosiwit_navigation
