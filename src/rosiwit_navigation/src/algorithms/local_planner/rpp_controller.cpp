#include "rosiwit_navigation/nav_core/rpp_controller.hpp"
#include "rosiwit_navigation/nav_core/angular_braking.hpp"
#include "rosiwit_navigation/nav_core/straight_tracking.hpp"

#include "rosiwit_navigation/nav_core/costmap_layer.hpp"   // kCostLethal

#include <algorithm>
#include <cmath>
#include <limits>
#include <iostream>

namespace rosiwit_navigation
{
namespace controllers
{

namespace
{
double normAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
}  // namespace

namespace
{
bool insidePolygon(const std::vector<std::pair<double, double>> & poly, double x, double y)
{
  bool in = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const double yi = poly[i].second, yj = poly[j].second;
    if ((yi > y) != (yj > y)) {
      const double xi = poly[i].first, xj = poly[j].first;
      const double xc = xi + (y - yi) * (xj - xi) / (yj - yi + 1e-12);
      if (x < xc) in = !in;
    }
  }
  return in;
}
}  // namespace

void RppController::setLocalCostmap(const core::CostmapGrid & grid)
{
  if (!map_logged_) {
    map_logged_ = true;
    std::cout << "[RPP] footprint-aware costmap: " << grid.info.width << "x"
              << grid.info.height << " res=" << grid.info.resolution
              << " samples=" << fp_samples_.size() << std::endl;
  }
  auto next = std::make_shared<core::CostmapGrid>(grid);
  {
    std::lock_guard<std::mutex> lk(map_mu_);
    costmap_ptr_ = std::move(next);
  }
  // 新代价地图 -> 净宽可能变了, 重建车道标记
  updateLaneProfile();
}

bool RppController::initialize(const core::ControllerConfig & config)
{
  cfg_ = config;
  max_vx_ = config.max_linear_velocity > 0.0 ? config.max_linear_velocity : 0.4;
  max_vw_ = config.max_angular_velocity > 0.0 ? config.max_angular_velocity : 0.5;
  max_ax_ = config.max_accel_x > 0.0 ? config.max_accel_x : 0.5;
  max_aw_ = config.max_accel_theta > 0.0 ? config.max_accel_theta : 0.2;
  goal_tol_ = config.xy_goal_tolerance > 0.0 ? config.xy_goal_tolerance : 0.2;

  // footprint 采样点 (车体系): 边框按 footprint_sample_spacing 等分, 内部再打一层
  // 栅格 —— 只采样边框会漏掉"细杆/桌腿正好落在多边形内部"的情形。
  fp_samples_.clear();
  const auto & fp = config.footprint;
  if (fp.size() >= 3) {
    const double step = config.footprint_sample_spacing > 0.0
        ? std::max(0.02, config.footprint_sample_spacing) : 0.05;
    double minx = fp[0].first, maxx = fp[0].first;
    double miny = fp[0].second, maxy = fp[0].second;
    for (size_t i = 0; i < fp.size(); ++i) {
      const auto & a = fp[i];
      const auto & b = fp[(i + 1) % fp.size()];
      minx = std::min(minx, a.first);  maxx = std::max(maxx, a.first);
      miny = std::min(miny, a.second); maxy = std::max(maxy, a.second);
      const double len = std::hypot(b.first - a.first, b.second - a.second);
      const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
      for (int k = 0; k < n; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(n);
        fp_samples_.emplace_back(a.first + (b.first - a.first) * t,
                                 a.second + (b.second - a.second) * t);
      }
    }
    for (double x = minx + 0.5 * step; x < maxx; x += step) {
      for (double y = miny + 0.5 * step; y < maxy; y += step) {
        if (insidePolygon(fp, x, y)) fp_samples_.emplace_back(x, y);
      }
    }
  }
  // 现场可观测性: samples=0 表示节点没注入 footprint (会退化成纯跟踪, 检查不生效)。
  std::cout << "[RPP] footprint sweep check: samples=" << fp_samples_.size()
            << " step=" << (config.footprint_sample_spacing > 0.0
                             ? config.footprint_sample_spacing : 0.05)
            << " m" << std::endl;
  return true;
}

double RppController::arcClearanceScale(
    const core::Pose2D & pose, double v, double w, bool * blocked) const
{
  if (blocked) *blocked = false;
  std::shared_ptr<const core::CostmapGrid> map;
  {
    std::lock_guard<std::mutex> lk(map_mu_);
    map = costmap_ptr_;
  }
  if (!map || map->data.empty() || fp_samples_.empty()) return 1.0;
  const double res = map->info.resolution;
  const int gw = static_cast<int>(map->info.width);
  const int gh = static_cast<int>(map->info.height);
  const double speed = std::fabs(v);
  if (res <= 1e-6 || gw <= 0 || gh <= 0) return 1.0;
  if (speed < 1e-3) return 1.0;   // 原地旋转由安全层的旋转区负责

  const double ox = map->info.origin.position.x;
  const double oy = map->info.origin.position.y;
  // 预测口径与安全层一致: 前视 ~0.4m 的行程 (至少 0.35m, 最多 1.0s)
  const double horizon_dist = std::max(0.35, speed * 0.8);
  const double horizon_t = std::min(1.0, horizon_dist / speed);
  const int steps = std::max(2, static_cast<int>(std::ceil(horizon_t / 0.05)));
  const double dt = horizon_t / static_cast<double>(steps);

  double px = pose.x, py = pose.y, th = pose.theta;
  for (int s = 1; s <= steps; ++s) {
    px += v * std::cos(th) * dt;
    py += v * std::sin(th) * dt;
    th += w * dt;
    const double c = std::cos(th), sn = std::sin(th);
    for (const auto & p : fp_samples_) {
      const double wx = px + c * p.first - sn * p.second;
      const double wy = py + sn * p.first + c * p.second;
      const int gx = static_cast<int>(std::floor((wx - ox) / res));
      const int gy = static_cast<int>(std::floor((wy - oy) / res));
      if (gx < 0 || gy < 0 || gx >= gw || gy >= gh) continue;   // 窗口外由安全层兜底
      // 只认真实障碍 (kCostLethal). raw 层没有 99 膨胀环 —— 用膨胀环判定会让
      // 0.8m 门洞里 0.66m 的车体永远"被挡"。
      if (map->data[static_cast<size_t>(gy) * gw + gx] >= core::kCostLethal) {
        if (s <= 1) {
          if (blocked) *blocked = true;
          return 0.0;
        }
        return static_cast<double>(s - 1) / static_cast<double>(steps);
      }
    }
  }
  return 1.0;
}

int RppController::dirAt(size_t i) const
{
  return i < directions_.size() ? directions_[i] : 1;
}

// 前方 dist 米、带横向 offset(左正) 的路径, 车体沿路径扫掠是否压到 lethal.
bool RppController::pathBlockedAhead(double dist, double offset) const
{
  std::shared_ptr<const core::CostmapGrid> map;
  {
    std::lock_guard<std::mutex> lk(map_mu_);
    map = costmap_ptr_;
  }
  if (!map || map->data.empty() || fp_samples_.empty() || path_.points.size() < 2) {
    return false;
  }
  const double res = map->info.resolution;
  const int gw = static_cast<int>(map->info.width);
  const int gh = static_cast<int>(map->info.height);
  const double ox = map->info.origin.position.x;
  const double oy = map->info.origin.position.y;
  if (res <= 1e-6 || gw <= 0 || gh <= 0) return false;
  const size_t n = path_.points.size();
  const double s_end = s_cur_ + std::max(0.1, dist);
  size_t i = idx_;
  while (i < n && s_[i] <= s_end) {
    const size_t ia = (i == 0) ? 0 : i - 1;
    const size_t ib = (i + 1 < n) ? i + 1 : i;
    const double th = std::atan2(path_.points[ib].pose.y - path_.points[ia].pose.y,
                                 path_.points[ib].pose.x - path_.points[ia].pose.x);
    const double c = std::cos(th), sn = std::sin(th);
    const double wx = path_.points[i].pose.x - sn * offset;
    const double wy = path_.points[i].pose.y + c * offset;
    for (const auto & q : fp_samples_) {
      const double px = wx + c * q.first - sn * q.second;
      const double py = wy + sn * q.first + c * q.second;
      const int gx = static_cast<int>(std::floor((px - ox) / res));
      const int gy = static_cast<int>(std::floor((py - oy) / res));
      // 3x3 邻域 -> 约 5cm 安全裕量, 避免"理论能过、实际蹭到"
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          const int x = gx + dx, y = gy + dy;
          if (x < 0 || y < 0 || x >= gw || y >= gh) continue;
          if (map->data[static_cast<size_t>(y) * gw + x] >= core::kCostLethal) {
            return true;
          }
        }
      }
    }
    // 沿路径前进约 0.08m 采样一次
    size_t j = i + 1;
    while (j < n && s_[j] - s_[i] < 0.08) { ++j; }
    i = j;
  }
  return false;
}

double RppController::offsetClearance(double offset, double dist) const
{
  return pathBlockedAhead(dist, offset) ? 0.0 : 1.0;
}

void RppController::setPath(const core::Path & path)
{
  traj_ = core::TimedTrajectory();
  first_command_ = true;
  path_ = path;
  avoid_offset_ = 0.0;
  avoid_target_ = 0.0;
  avoid_side_ = 0;
  avoid_active_ = false;
  avoid_clear_cycles_ = 0;
  avoid_no_solution_ = false;
  rebuild();
  updateLaneProfile();
}

int RppController::laneZoneAt(size_t i) const
{
  if (!cfg_.door_lane_enabled || lane_zone_.size() != path_.points.size()) { return 0; }
  return (i < lane_zone_.size()) ? static_cast<int>(lane_zone_[i]) : 0;
}

// 窄口车道标记: 沿路径每个点向左右打短射线, 量净宽; 净宽 < lane_width 视为窄口。
//   1 = 窄口内   (冻结 ω, 限速)
//   2 = 窄口前的收敛段 (只限速, 正常转向: 偏差必须在这里修完)
void RppController::updateLaneProfile()
{
  lane_zone_.assign(path_.points.size(), 0);
  if (!cfg_.door_lane_enabled || path_.points.size() < 3) { return; }
  std::shared_ptr<const core::CostmapGrid> map;
  {
    std::lock_guard<std::mutex> lk(map_mu_);
    map = costmap_ptr_;
  }
  if (!map || map->data.empty()) { return; }
  const double res = map->info.resolution;
  const int gw = static_cast<int>(map->info.width);
  const int gh = static_cast<int>(map->info.height);
  const double ox = map->info.origin.position.x;
  const double oy = map->info.origin.position.y;
  if (res <= 1e-6 || gw <= 0 || gh <= 0) { return; }

  const size_t n = path_.points.size();
  // 每个点的"单侧净宽" (m), 打不到墙就记为 lane_width (即"不窄")
  std::vector<double> half_width(n, cfg_.lane_width);
  const double max_ray = std::max(0.3, cfg_.lane_width);
  for (size_t i = 0; i < n; ++i) {
    const auto & p = path_.points[i].pose;
    // 切线/法向
    const size_t ia = (i == 0) ? 0 : i - 1;
    const size_t ib = (i + 1 < n) ? i + 1 : i;
    double tx = path_.points[ib].pose.x - path_.points[ia].pose.x;
    double ty = path_.points[ib].pose.y - path_.points[ia].pose.y;
    const double tn = std::hypot(tx, ty);
    if (tn < 1e-6) { continue; }
    tx /= tn;
    ty /= tn;
    double worst = cfg_.lane_width;
    for (int side = -1; side <= 1; side += 2) {
      for (double d = 0.05; d <= max_ray + 1e-9; d += 0.02) {
        const double wx = p.x + side * d * (-ty);
        const double wy = p.y + side * d * tx;
        const int gx = static_cast<int>(std::floor((wx - ox) / res));
        const int gy = static_cast<int>(std::floor((wy - oy) / res));
        if (gx < 0 || gy < 0 || gx >= gw || gy >= gh) { break; }   // 窗口外: 不算窄
        if (map->data[static_cast<size_t>(gy) * gw + gx] >= core::kCostLethal) {
          worst = std::min(worst, d);
          break;
        }
      }
    }
    half_width[i] = worst;
  }

  // 窄段 = 两侧净宽之和 < lane_width
  std::vector<bool> narrow(n, false);
  for (size_t i = 0; i < n; ++i) { narrow[i] = (2.0 * half_width[i]) < cfg_.lane_width; }

  // 标记: 窄段本身 = 1; 窄段前 lane_engage_dist 内 = 2; 窄段后 lane_exit_dist 内 = 1
  size_t i = 0;
  while (i < n) {
    if (!narrow[i]) { ++i; continue; }
    size_t j = i;
    while (j + 1 < n && narrow[j + 1]) { ++j; }
    for (size_t k = i; k <= j; ++k) { lane_zone_[k] = 1; }
    // 之后
    double acc = 0.0;
    for (size_t k = j + 1; k < n && acc < cfg_.lane_exit_dist; ++k) {
      acc = std::hypot(path_.points[k].pose.x - path_.points[j].pose.x,
                       path_.points[k].pose.y - path_.points[j].pose.y);
      lane_zone_[k] = 1;
    }
    // 之前 (收敛段: 只限速)
    acc = 0.0;
    for (size_t k = i; k-- > 0 && acc < cfg_.lane_engage_dist;) {
      acc = std::hypot(path_.points[k].pose.x - path_.points[i].pose.x,
                       path_.points[k].pose.y - path_.points[i].pose.y);
      if (lane_zone_[k] == 0) { lane_zone_[k] = 2; }
    }
    i = j + 1;
  }
}

void RppController::rebuild()
{
  s_.clear();
  idx_ = 0;
  s_cur_ = 0.0;
  last_v_ = 0.0;
  last_w_ = 0.0;
  align_dir_ = 0;
  // A speed profile starts at zero and may crawl below 0.1 m/s. Direction
  // belongs to the leg, and only a co-located heading change is a pivot.
  directions_.assign(path_.size(),1);
  int direction = 1;
  for (const auto & point : path_.points) {
    if (std::fabs(point.velocity_x) > 1e-6) {
      direction = point.velocity_x < 0 ? -1 : 1;
      break;
    }
  }
  s_.reserve(path_.points.size());
  double acc = 0.0;
  for (size_t i = 0; i < path_.points.size(); ++i) {
    if (i > 0) {
      const auto & a = path_.points[i - 1].pose;
      const auto & b = path_.points[i].pose;
      acc += std::hypot(b.x - a.x, b.y - a.y);
    }
    s_.push_back(acc);
    const auto & point = path_.points[i];
    if (std::fabs(point.velocity_x) > 1e-6) direction = point.velocity_x < 0 ? -1 : 1;
    const bool pivot = i > 0 && std::fabs(point.velocity_x) < .1 &&
      s_[i]-s_[i-1] < 1e-3 &&
      std::fabs(normAngle(point.pose.theta-path_.points[i-1].pose.theta)) > 1e-3;
    directions_[i] = pivot ? 0 : direction;
  }
  computeSpeedLimits();
}

// 路径限速: 与 trajectory_parameterizer 同口径 (0.25m 弧长窗口的 Menger 曲率),
// 叠加 sqrt(a_lat/kappa) 与 w_max/kappa, 再做**向后的可达性积分**.
// 这样限速在弯前就下降; 控制器按 speedLimitAhead() 提前减速, 不依赖 idx 是否
// 已经走到弯里 (高速/时延下 idx 必然滞后, 只看当前点会带着 1.2m/s 冲进 0.4m 掉头).
void RppController::computeSpeedLimits()
{
  const size_t n = path_.points.size();
  v_lim_.assign(n, max_vx_);
  if (n < 3) return;
  const double a_lat = cfg_.lqr_lat_accel > 0.05 ? cfg_.lqr_lat_accel : 1.0;
  const double w_max = max_vw_ > 0.05 ? max_vw_ : 0.5;
  const double half = 0.25;
  for (size_t i = 0; i < n; ++i) {
    if (dirAt(i) == 0) { v_lim_[i] = 0.0; continue; }
    size_t a = i, c = i;
    double acc = 0.0;
    while (a > 0 && acc < half) {
      acc += std::hypot(path_.points[a].pose.x - path_.points[a - 1].pose.x,
                        path_.points[a].pose.y - path_.points[a - 1].pose.y);
      --a;
    }
    acc = 0.0;
    while (c + 1 < n && acc < half) {
      acc += std::hypot(path_.points[c + 1].pose.x - path_.points[c].pose.x,
                        path_.points[c + 1].pose.y - path_.points[c].pose.y);
      ++c;
    }
    const auto & pa = path_.points[a].pose;
    const auto & pb = path_.points[i].pose;
    const auto & pc = path_.points[c].pose;
    const double ab = std::hypot(pb.x - pa.x, pb.y - pa.y);
    const double bc = std::hypot(pc.x - pb.x, pc.y - pb.y);
    const double ca = std::hypot(pc.x - pa.x, pc.y - pa.y);
    const double area2 = std::fabs((pb.x - pa.x) * (pc.y - pa.y) -
                                   (pc.x - pa.x) * (pb.y - pa.y));
    double v = max_vx_;
    if (ab > 1e-6 && bc > 1e-6 && ca > 1e-6 && area2 > 1e-9) {
      const double kappa = 2.0 * area2 / (ab * bc * ca);
      if (kappa > 1e-6) {
        v = std::min(v, std::sqrt(a_lat / kappa));
        // 角速度留 15% 余量: v=w_max/kappa 时 w 已打满, 没有任何修正能力,
        // 实际会切内角; 取 0.85*w_max/kappa 时转弯半径仍等于路径半径, 但 w 有裕量.
        v = std::min(v, 0.85 * w_max / kappa);
      }
    }
    v_lim_[i] = v;
  }
  const double a_brake = std::max(0.1, max_ax_);
  for (size_t i = n - 1; i-- > 0;) {
    const double ds = s_[i + 1] - s_[i];
    if (ds < 1e-6) continue;
    const double reach = std::sqrt(v_lim_[i + 1] * v_lim_[i + 1] + 2.0 * a_brake * ds);
    v_lim_[i] = std::min(v_lim_[i], reach);
  }
  for (size_t i = 1; i < n; ++i) {
    const double ds = s_[i] - s_[i - 1];
    if (ds < 1e-6) continue;
    const double reach = std::sqrt(v_lim_[i - 1] * v_lim_[i - 1] + 2.0 * a_brake * ds);
    v_lim_[i] = std::min(v_lim_[i], reach);
  }
}

double RppController::speedLimitAhead(double brake_dist) const
{
  if (v_lim_.empty() || idx_ >= v_lim_.size()) return max_vx_;
  const double target_s = s_cur_ + std::max(0.0, brake_dist);
  double v = max_vx_;
  for (size_t i = idx_; i < v_lim_.size() && s_[i] <= target_s; ++i) {
    v = std::min(v, v_lim_[i]);
  }
  return v;
}

void RppController::reset()
{
  idx_ = 0;
  s_cur_ = 0.0;
  last_v_ = 0.0;
  last_w_ = 0.0;
  path_.points.clear();
  directions_.clear();
  align_dir_ = 0;
  s_.clear();
  v_lim_.clear();
  traj_ = core::TimedTrajectory();
  avoid_offset_ = 0.0;
  avoid_target_ = 0.0;
  avoid_side_ = 0;
  avoid_active_ = false;
  avoid_clear_cycles_ = 0;
  avoid_no_solution_ = false;
}

void RppController::setVelocityLimit(double linear_x, double angular_z)
{
  if (linear_x == max_vx_ && angular_z == max_vw_) return;
  max_vx_ = linear_x > 0.0 ? linear_x : max_vx_;
  max_vw_ = angular_z > 0.0 ? angular_z : max_vw_;
  // 限速变化后旧的速度剖面作废, 用新上限重建.
  if (!path_.points.empty()) {
    computeSpeedLimits();
  }
}

double RppController::getProgress() const
{
  if (s_.empty() || s_.back() < 1e-6) return 0.0;
  return std::min(1.0, s_cur_ / s_.back());
}

void RppController::updateProgress(const core::Pose2D & pose)
{
  // 把位姿投影到路径折线上 (不是"最近顶点"): 切内角时最近顶点会停在弯顶,
  // idx 滞后 2-3m, 后面的速度预瞄就会以为还在直道 -> 不减速 -> 越切越大.
  // 投影到线段能给出准确的沿路径弧长, 且天然单调前进.
  if (path_.points.empty() || dirAt(idx_) == 0) return;
  const size_t n = path_.points.size();
  size_t best_i = idx_;
  double best_d2 = std::numeric_limits<double>::max();
  double best_t = 0.0;
  for (size_t i = idx_; i + 1 < n; ++i) {
    if (s_[i] - s_[idx_] > 2.0 || dirAt(i+1) == 0) break;
    const auto & a = path_.points[i].pose;
    const auto & b = path_.points[i + 1].pose;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double l2 = dx * dx + dy * dy;
    if (l2 < 1e-12) continue;
    double t = ((pose.x - a.x) * dx + (pose.y - a.y) * dy) / l2;
    t = std::max(0.0, std::min(1.0, t));
    const double qx = a.x + t * dx, qy = a.y + t * dy;
    const double d2 = (pose.x - qx) * (pose.x - qx) + (pose.y - qy) * (pose.y - qy);
    if (d2 < best_d2) { best_d2 = d2; best_i = i; best_t = t; }
  }
  const double seg = s_[std::min(best_i + 1, n - 1)] - s_[best_i];
  const double s_new = s_[best_i] + best_t * seg;
  if (s_new > s_cur_) { s_cur_ = s_new; }
  while (idx_ + 1 < n && s_[idx_ + 1] <= s_cur_ + 1e-6) {
    if (dirAt(++idx_) == 0) break;
  }
  // Enter the pivot at low speed without demanding exact numerical equality.
  if (dirAt(idx_) != 0 && idx_ + 2 < n && dirAt(idx_+2) == 0 &&
      pose.distanceTo(path_.points[idx_+1].pose) < .05) {
    idx_ += 2;
    s_cur_ = s_[idx_];
  }
}

size_t RppController::lookaheadIndex(double s) const
{
  size_t i = idx_;
  while (i + 1 < s_.size() && s_[i] < s && dirAt(i+1) != 0) ++i;
  return i;
}

core::VelocityCommand RppController::computeVelocityCommand(
    const core::Pose2D & pose, const core::VelocityCommand & current_velocity)
{
  collision_blocked_ = false;
  if (path_.points.size() < 2) return {0.0, 0.0, 0.0};
  updateProgress(pose);
  if (isGoalReached(pose)) {
    last_v_ = last_w_ = 0.;
    return {};
  }
  // 重规划的非零起速由节点根据已下发速度生成，再用实测速度约束。
  // 只在换路首拍衔接，停车/避障后不能从旧的起速重新起步。
  if (first_command_ && cfg_.resume_replan_speed && traj_.valid &&
      traj_.points.size() == path_.size() && dirAt(idx_) > 0 &&
      traj_.points.front().v > 0.0 && current_velocity.linear_x > 0.0) {
    last_v_ = std::min({traj_.points.front().v, current_velocity.linear_x, max_vx_});
  }
  first_command_ = false;

  // ---- 原地旋转段 (velocity_x==0 且位置不变) ----
  if (dirAt(idx_) == 0) {
    size_t end = idx_;
    const auto & base = path_.points[idx_].pose;
    while (end + 1 < path_.points.size() && dirAt(end+1) == 0 &&
           std::hypot(path_.points[end + 1].pose.x - base.x,
                      path_.points[end + 1].pose.y - base.y) < 0.03) {
      ++end;
    }
    const double target = path_.points[end].pose.theta;
    const double err = normAngle(target - pose.theta);
    if (std::fabs(err) < 0.05) {
      idx_ = end;
      s_cur_ = s_[idx_];
      directions_[idx_] = end+1 < directions_.size() ? directions_[end+1] : 1;
      align_dir_ = 0;
      last_v_ = last_w_ = 0.0;
      return {0.0, 0.0, 0.0};
    }
    // Keep a consistent sign only at the +/-pi branch cut. A latched
    // direction after overshooting would command almost another full turn.
    if (align_dir_ == 0 || std::fabs(err) < M_PI - .1) align_dir_ = err > 0.0 ? 1 : -1;
    const double dt = cfg_.control_dt > 1e-4 ? cfg_.control_dt : .1;
    const double w = align_dir_ * std::min({max_vw_, 2.0*std::fabs(err),
                                           core::angularBrakeLimit(err,max_aw_,dt)});
    last_v_ = 0.0;
    last_w_ = w;
    return {0.0, 0.0, w};
  }

  // ---- TRACK: 对齐 nav2_regulated_pure_pursuit_controller ----
  // 时延补偿: 实测 "cmd_vel -> odom 响应" 约 0.16s, 1.2m/s 下就是 ~19cm 的位置差,
  // 在 0.4m 半径掉头处足以切弯. 用底盘当前 (v,w) 把控制参考位姿前推 0.12s.
  core::Pose2D cp = pose;
  {
    const double lag = 0.12;
    const double cv = current_velocity.linear_x;
    const double cw = current_velocity.angular_z;
    if (std::fabs(cv) < 1.5 && std::fabs(cw) < 2.0) {
      cp.x += cv * std::cos(cp.theta) * lag;
      cp.y += cv * std::sin(cp.theta) * lag;
      cp.theta = normAngle(cp.theta + cw * lag);
    }
  }
  // 前瞻: use_velocity_scaled_lookahead_dist -> L = v*lookahead_time, 夹在 [min,max]
  const double la_min = cfg_.min_lookahead_distance > 0.0 ? cfg_.min_lookahead_distance : 0.3;
  const double la_max = cfg_.max_lookahead_distance > 0.0
      ? std::max(cfg_.max_lookahead_distance, la_min) : 0.9;
  const double la_time = cfg_.lookahead_time > 0.0 ? cfg_.lookahead_time : 1.5;
  const double v_now = std::max(std::fabs(last_v_), 0.05);
  const double brake_dist = v_now * 0.20 +
      v_now * v_now / (2.0 * std::max(0.1, max_ax_)) + 0.20;
  const double v_preview = std::min(max_vx_, speedLimitAhead(brake_dist));
  double L = cfg_.lookahead_distance > 0.0 ? cfg_.lookahead_distance : 0.6;
  if (cfg_.use_velocity_scaled_lookahead_dist) { L = std::fabs(last_v_) * la_time; }
  // 起步横向偏离路径时，若仍用 v*lookahead_time 会得到很短的前瞻距离
  // (min=0.3m)，视线角接近 60°：先猛打方向贴上路径，再反向修正，表现为
  // 左右扭。按当前横向偏差把最小前瞻距离外推，等同主动把接近点放远。
  double lateral_for_la = 0.0;
  if (idx_ + 1 < path_.points.size()) {
    const auto & c0 = path_.points[idx_].pose;
    const auto & c1 = path_.points[idx_ + 1].pose;
    const size_t i0 = (idx_ == 0) ? 0 : idx_ - 1;
    const auto & cprev = path_.points[i0].pose;
    const double t0 = std::atan2(c1.y - cprev.y, c1.x - cprev.x);
    lateral_for_la = std::fabs(std::sin(t0) * (cp.x - c0.x) -
                               std::cos(t0) * (cp.y - c0.y));
  }
  L = std::max(L, la_min + lateral_for_la);
  L = std::min(std::max(L, la_min), la_max);
  const size_t la = lookaheadIndex(s_cur_ + L);
  const auto & ref = path_.points[la].pose;

  // ---- 路径避障 (可持续): 前方路径被挡 -> 按当前局部代价连续求左右可行偏移 ----
  // 旧实现只选 0.4/0.6/0.8 三档并锁死一侧, 遇到连续/交替障碍只能停.
  double avoid_dx = 0.0, avoid_dy = 0.0;
  if (cfg_.path_avoidance && cfg_.avoid_max_offset > 0.0) {
    const double trig = std::max(0.3, cfg_.avoid_trigger_dist);
    const double cdt = cfg_.control_dt > 1e-3 ? cfg_.control_dt : 0.1;
    const double rate = std::max(0.05, cfg_.avoid_rate) * cdt;
    const double max_off = cfg_.avoid_max_offset;
    const bool center_blocked = pathBlockedAhead(trig, 0.0);
    double target = 0.0;
    if (center_blocked) {
      // 每拍都重新扫描左右可行偏移; 目标=可行偏移里最小 |offset|,
      // 同时加"靠近当前偏移"的连续性权重, 避免左右来回跳.
      double best_score = 1e18;
      double best_off = 0.0;
      const double step = 0.05;
      for (double o = -max_off; o <= max_off + 1e-9; o += step) {
        if (pathBlockedAhead(trig, o)) { continue; }
        double score = std::fabs(o) + 0.8 * std::fabs(o - avoid_offset_);
        // 换边惩罚: 只有另一侧明显更小才换, 防止连续障碍时左右摆.
        if (avoid_side_ != 0 && o * avoid_side_ < 0.0) { score += 0.50; }
        if (score < best_score) { best_score = score; best_off = o; }
      }
      if (best_score < 1e17) {
        target = best_off;
        avoid_side_ = best_off > 1e-6 ? 1 : (best_off < -1e-6 ? -1 : 0);
        avoid_no_solution_ = false;
      } else {
        // 左右都被挡: 保持当前侧最大偏移, 由上层重规划/安全层兜底.
        const int side = avoid_side_ != 0 ? avoid_side_ : (avoid_offset_ >= 0.0 ? 1 : -1);
        target = side * max_off;
        avoid_no_solution_ = true;
      }
      avoid_clear_cycles_ = 0;
    } else {
      // 中心线恢复: 连续 3 拍都清空才回线, 避免门前一闪一回.
      if (avoid_clear_cycles_ < 1000) { ++avoid_clear_cycles_; }
      target = (avoid_clear_cycles_ >= 3) ? 0.0 : avoid_offset_;
      if (std::fabs(avoid_offset_) < 1e-3 && target == 0.0) {
        avoid_side_ = 0;
        avoid_no_solution_ = false;
      }
    }
    avoid_target_ = target;
    if (avoid_offset_ < target) {
      const double d = target - avoid_offset_;
      const double step = std::min(rate, std::sqrt(2.0 * 0.6 * d));
      avoid_offset_ = std::min(avoid_offset_ + step, target);
    } else if (avoid_offset_ > target) {
      const double d = avoid_offset_ - target;
      const double step = std::min(rate, std::sqrt(2.0 * 0.6 * d));
      avoid_offset_ = std::max(avoid_offset_ - step, target);
    }
    avoid_active_ = std::fabs(avoid_offset_) > 1e-3;
    if (cfg_.debug_probe && avoid_active_) {
      static int dn = 0;
      if (++dn % 20 == 0) {
        std::cerr << "[Avoid] off=" << avoid_offset_ << " target=" << avoid_target_
                  << " side=" << avoid_side_ << " blocked=" << (center_blocked ? 1 : 0)
                  << " no_sol=" << (avoid_no_solution_ ? 1 : 0) << std::endl;
      }
    }
    if (avoid_active_) {
      const size_t ia = (la == 0) ? 0 : la - 1;
      const size_t ib = (la + 1 < path_.points.size()) ? la + 1 : la;
      const double th_la = std::atan2(path_.points[ib].pose.y - path_.points[ia].pose.y,
                                      path_.points[ib].pose.x - path_.points[ia].pose.x);
      avoid_dx = -std::sin(th_la) * avoid_offset_;
      avoid_dy = std::cos(th_la) * avoid_offset_;
    }
  }

  const double dx = (ref.x + avoid_dx) - cp.x;
  const double dy = (ref.y + avoid_dy) - cp.y;
  const double dist = std::hypot(dx, dy);
  const int dir = dirAt(idx_);
  const double heading_ref = (dist > 1e-3) ? std::atan2(dy, dx) : ref.theta;
  double e_theta = normAngle(heading_ref - cp.theta);
  if (dir < 0) e_theta = normAngle(e_theta - M_PI);

  // 横向误差 (相对当前参考线; 绕障时相对偏移后的线)
  const auto & cur = path_.points[idx_].pose;
  const size_t iap = (idx_ == 0) ? 0 : idx_ - 1;
  const size_t ibp = (idx_ + 1 < path_.points.size()) ? idx_ + 1 : idx_;
  const double tang = std::atan2(path_.points[ibp].pose.y - path_.points[iap].pose.y,
                                 path_.points[ibp].pose.x - path_.points[iap].pose.x);
  const double cur_off_x = -std::sin(tang) * avoid_offset_;
  const double cur_off_y = std::cos(tang) * avoid_offset_;
  const double e_y = std::sin(tang) * (cp.x - (cur.x + cur_off_x)) -
                     std::cos(tang) * (cp.y - (cur.y + cur_off_y));

  // rotate_to_heading (等价 nav2 rotation_shim / RPP use_rotate_to_heading):
  // 起步偏离路径时，朝向前瞻点的视线角并不等于路径切线角；用视线角原地转
  // 会让车斜着切入路径甚至左右扭。这里按路径切线方向对齐（倒车段加 π）。
  const double rot_err = normAngle(tang + (dir < 0 ? M_PI : 0.0) - cp.theta);
  if (cfg_.use_rotate_to_heading && std::fabs(last_v_) < 0.05 &&
      std::fabs(rot_err) > cfg_.rotate_to_heading_min_angle) {
    if (align_dir_ == 0 || std::fabs(rot_err) < M_PI - .1) { align_dir_ = rot_err > 0.0 ? 1 : -1; }
    const double w_max = cfg_.rotate_to_heading_angular_vel > 0.0
        ? cfg_.rotate_to_heading_angular_vel : 1.8;
    const double w = align_dir_ * std::min({max_vw_, w_max, 2.0 * std::fabs(rot_err)});
    last_v_ = 0.0;
    last_w_ = w;
    return {0.0, 0.0, w};
  }
  align_dir_ = 0;

  // 速度: 路径几何限速 + 弯前制动预瞄 (v_preview) 为主.
  // "航向偏差调速"只在**直道** (v_preview 还没被曲率压低) 时叠加:
  // 弯里如果再用航向误差降到 0.2, 转弯半径变成 v/w=0.2m (路径是 0.4m),
  // 反而会切内角, 然后为了回线左右摆. 弯里让曲率限速说了算.
  double v_ref = v_preview;
  const double min_radius = cfg_.regulated_linear_scaling_min_radius > 0.0
      ? cfg_.regulated_linear_scaling_min_radius : 0.9;
  const double min_speed = std::max(0.05, cfg_.regulated_linear_scaling_min_speed);
  const double curvature = (L > 1e-3) ? 2.0 * std::sin(e_theta) / L : 0.0;
  const bool curvature_limited = v_preview < 0.95 * max_vx_;
  if (!curvature_limited && cfg_.use_regulated_linear_velocity_scaling &&
      std::fabs(curvature) > 1e-3) {
    const double radius = 1.0 / std::fabs(curvature);
    const double scale = std::min(1.0, std::max(min_speed / std::max(0.05, max_vx_),
                                                radius / min_radius));
    v_ref *= scale;
  }
  // The regulation floor only applies to curvature scaling. Applying it
  // after the following caps would override slow cleaning and stop profiles.
  v_ref = std::min(max_vx_, std::max(v_ref, min_speed));
  // 轨迹前馈 (若已参数化): 用同索引点的参考速度做上限
  if (traj_.valid && traj_.points.size() == path_.points.size()) {
    // A zero-speed start is a point constraint, not a speed cap for the
    // entire first segment. Interpolate squared speed in arc length, with
    // one control step of preview when accelerating from a sampled stop.
    double cap = std::fabs(traj_.points[idx_].v);
    if (idx_+1 < s_.size() && s_[idx_+1] > s_[idx_] + 1e-6) {
      const double ds = s_[idx_+1] - s_[idx_];
      const double next = std::fabs(traj_.points[idx_+1].v);
      const double dt = cfg_.control_dt > 1e-4 ? cfg_.control_dt : .1;
      const double offset = std::clamp(s_cur_-s_[idx_], 0., ds);
      const double preview = cap < .05 ? std::min(ds*.5, .5*max_ax_*dt*dt) : 0.;
      const double travel = std::min(ds, offset + preview);
      if (cap < 1e-6 && next < 1e-6) {
        // A sparse two-point leg may have a stop at each end.
        cap = std::sqrt(2*max_ax_*std::min(travel,ds-offset));
      } else {
        const double u = travel/ds;
        cap = std::sqrt((1-u)*cap*cap + u*next*next);
      }
    }
    v_ref = std::min(v_ref, std::max(.05,cap));
  }
  const double reach = std::max(s_.back()-s_cur_, cp.distanceTo(path_.points.back().pose));
  // 末段调速 (approach_velocity_scaling_dist / min_approach_linear_velocity)
  const double app_dist = cfg_.approach_velocity_scaling_dist > 0.0
      ? cfg_.approach_velocity_scaling_dist : 0.6;
  const double app_min = cfg_.min_approach_linear_velocity > 0.0
      ? cfg_.min_approach_linear_velocity : 0.05;
  if (reach < app_dist) {
    v_ref = std::min(v_ref, std::max(app_min, max_vx_ * reach / app_dist));
  }
  // 绕障时降速: 按当前横向偏移比例连续降速 (不是一激活就跳到 55%),
  // 偏移越大越慢, 回线后平滑恢复.
  if (avoid_active_ && cfg_.avoid_max_offset > 1e-6) {
    const double ratio = std::min(1.0, std::fabs(avoid_offset_) / cfg_.avoid_max_offset);
    const double scale = 1.0 - 0.45 * ratio;
    v_ref = std::min(v_ref, std::max(0.20, scale * max_vx_));
  }

  const double v_des = dir * v_ref;
  const double ctrl_dt = cfg_.control_dt > 1e-4 ? cfg_.control_dt : 0.1;
  double v = std::max(last_v_ - max_ax_ * ctrl_dt,
                      std::min(last_v_ + max_ax_ * ctrl_dt, v_des));

  // A reduced external limit also takes effect when the previously
  // commanded velocity is outside the new acceleration window.
  v = std::clamp(v,-max_vx_,max_vx_);
  // ---- 门区直穿 (窄口 lane) ----
  // 窄口前 lane_engage_dist: 只限速 (偏差要在这里收敛完)
  // 窄口内: 冻结横向修正 (|ω| <= lane_max_omega), 保持直穿
  //   * 窄口里横向余量只有几厘米, 边转边走必然把车体斜置撑宽
  //   * 高 ω 还会放大雷达点云与位姿的时间偏斜 (0.8rad/s * 120ms ≈ 5.5°),
  //     在 0.6m 处把门框点"转"进门洞 7cm -> 幻影障碍 -> 停车
  const int lane_zone = laneZoneAt(idx_);
  if (lane_zone != 0 && cfg_.lane_max_speed > 0.0) {
    v = std::copysign(std::min(std::fabs(v), std::max(cfg_.lane_max_speed, 0.05)), v);
  }

  if (cfg_.debug_probe) {
    static int probe_n = 0;
    if (++probe_n % 50 == 0) {
      std::cout << "[RPPProbe] pts=" << path_.points.size()
                << " idx=" << idx_ << " dir=" << dir
                << " e_theta_deg=" << e_theta * 57.2957795
                << " e_y=" << e_y
                << " L=" << L << " v_ref=" << v_ref << " v=" << v
                << " pose_yaw_deg=" << pose.theta * 57.2957795 << std::endl;
    }
  }

  // e_theta already uses the direction of travel for a reverse leg.
  // Applying the sign a second time drives away from the reference line.
  const double speed = std::fabs(v);
  const double w_ff = (L > 1e-3) ? 2.0 * speed * std::sin(e_theta) / L : 0.0;
  double w_des = std::max(-max_vw_, std::min(max_vw_, w_ff + 0.8 * e_y * speed));
  if (cfg_.straight_tracking && dir > 0 && lane_zone == 0 && !avoid_active_ &&
      !avoid_no_solution_ && std::fabs(avoid_offset_) < 1e-6) {
    const auto line = core::straightTrack(path_, idx_, cp, v);
    w_des = std::clamp(line.steer(w_des, last_w_, ctrl_dt), -max_vw_, max_vw_);
  }
  double w = std::max(last_w_ - max_aw_ * ctrl_dt,
                      std::min(last_w_ + max_aw_ * ctrl_dt, w_des));

  w = std::clamp(w,-max_vw_,max_vw_);
  // 窄口内冻结横向修正 (航向已经基本正了才冻结; 本来就歪的必须先转正)
  if (lane_zone == 1 && cfg_.lane_max_omega >= 0.0 &&
      std::fabs(e_theta) < cfg_.lane_freeze_max_heading) {
    const double wc = cfg_.lane_max_omega;
    w = std::max(-wc, std::min(wc, w));
  }

  // 碰撞检测调速 (nav2 use_collision_detection): 沿指令弧 max_allowed_time_to_collision
  // 内会撞到真实障碍就按"弧上可安全行程比例"减速。(v,w) 同时缩放 -> 曲率不变。
  bool hard_blocked = false;
  const double clr = arcClearanceScale(cp, v, w, &hard_blocked);
  if (cfg_.use_collision_detection && hard_blocked) {
    collision_blocked_ = true;
    last_v_ = 0.0;
    last_w_ = 0.0;
    return {0.0, 0.0, 0.0};
  }
  if (cfg_.use_collision_detection && clr < 1.0) {
    const double k = std::max(0.0, std::min(1.0, clr));
    v *= k;
    w *= k;
  }
  if (cfg_.debug_probe && clr < 1.0) {
    const int n = ++clr_probe_;
    if (n <= 5 || n % 20 == 0) {
      std::cout << "[RPPClr] arc tight: n=" << n << " scale=" << clr
                << " v=" << v << " w=" << w << std::endl;
    }
  }
  last_v_ = v;
  last_w_ = w;
  return {v, 0.0, w};
}

bool RppController::isGoalReached(const core::Pose2D & pose) const
{
  if (path_.points.empty()) return false;
  // 闭环清洁路径的起点就在终点旁边: 必须同时要求沿路径进度到末端, 不能只看
  // 到最后一个点的直线距离 (否则起步第一步就判"到达").
  if (s_.empty() || s_.back()-s_cur_ > goal_tol_ + .06) return false;
  const auto & g = path_.points.back().pose;
  return std::hypot(g.x - pose.x, g.y - pose.y) < goal_tol_;
}

}  // namespace controllers
}  // namespace rosiwit_navigation
