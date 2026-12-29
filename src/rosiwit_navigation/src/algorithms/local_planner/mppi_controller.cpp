#include "mppi_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include "rosiwit_navigation/nav_core/angular_braking.hpp"
#include "rosiwit_navigation/nav_core/distance_field.hpp"
#include "rosiwit_navigation/nav_core/straight_tracking.hpp"

namespace rosiwit_navigation {
namespace controllers {

namespace {
core::Path resamplePath(const core::Path& in, double max_step) {
  if (in.points.size() < 2 || max_step <= 1e-4) return in;
  const double step = std::max(0.02, max_step);
  core::Path out;
  out.points.reserve(in.points.size() * 4);
  out.points.push_back(in.points.front());
  for (size_t i = 1; i < in.points.size(); ++i) {
    const auto& a = in.points[i - 1].pose;
    const auto& b = in.points[i].pose;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double dist = std::hypot(dx, dy);
    const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
    const double tangent = std::atan2(dy, dx);
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      core::PathPoint p;
      p.pose.x = a.x + t * dx;
      p.pose.y = a.y + t * dy;
      // Keep the requested final heading.  For forward paths the tangent is
      // the driving direction; for a reverse segment the robot still faces
      // a.theta/b.theta, so interpolate the supplied heading instead of
      // turning the reference 180 degrees backwards.
      if (dist < 1e-6 || (i + 1 == in.points.size() && k == n)) {
        p.pose.theta = b.theta;
      } else if (in.points[i].velocity_x < -0.1) {
        double da = b.theta - a.theta;
        while (da > M_PI) da -= 2.0 * M_PI;
        while (da < -M_PI) da += 2.0 * M_PI;
        p.pose.theta = a.theta + t * da;
      } else {
        p.pose.theta = tangent;
      }
      p.velocity_x = in.points[i].velocity_x;
      p.velocity_theta = 0.0;
      out.points.push_back(p);
    }
  }
  return out;
}

constexpr double kCollisionCost = 1000.0;   // 每个"碰撞后剩余的预测步"

// 采样噪声的时间结构 (角速度). 白噪声只能探索"下一拍往哪偏一点", 探索不出
// "持续左转 1.5s 绕开障碍" —— 那需要整段时域上方向一致的扰动. 所以角速度
// 噪声 = 每条样本一个全程恒定的偏置 (决定"往哪边绕") + 一条 AR(1) 平滑噪声
// (决定"怎么绕"). 两者方差各占一半.
constexpr double kNoiseRho = 0.9;
constexpr double kNoiseShare = 0.7071;      // sqrt(0.5)

// 选边: 一条样本在时域内相对前馈的净转向量 (rad) 超过它才算"往左/往右绕".
constexpr double kTurnMin = 0.05;
// 纵向采样的白噪声抖动 (m/s): 只用于在同一家族内做细微取舍.
constexpr double kVJitter = 0.01;
// 横向偏差代价的饱和点 (m): 超过它以后几乎不再涨价 (见 computeVelocityCommand).
constexpr double kPathDevCap = 0.8;
// 航向偏差代价的封顶 (rad): 同上, 绕行需要的大航向偏差不该被线性放大.
constexpr double kHeadingCap = 0.5;
// 延误计价的平滑常数 (s): 见终端项注释.
constexpr double kDelayEps = 0.30;
}  // namespace

MppiController::MppiController()
: name_("mppi"), logger_("mppi") {}

bool MppiController::initialize(const core::ControllerConfig& config) {
  ++path_version_;
  cfg_ = config;
  max_vx_ = config.max_linear_velocity > 0.0 ? config.max_linear_velocity : 0.5;
  max_vw_ = config.max_angular_velocity > 0.0 ? config.max_angular_velocity : 1.0;
  max_ax_ = config.max_accel_x > 0.0 ? config.max_accel_x : 0.4;
  max_aw_ = config.max_accel_theta > 0.0 ? config.max_accel_theta : 0.8;
  goal_tol_ = config.xy_goal_tolerance > 0.0 ? config.xy_goal_tolerance : 0.2;
  allow_reverse_ = config.allow_reverse;
  footprint_ = config.footprint;
  footprint_samples_ = core::sampleFootprint(footprint_, config.footprint_sample_spacing);
  circ_radius_ = 0.0;
  for (const auto& v : footprint_) {
    circ_radius_ = std::max(circ_radius_, std::hypot(v.first, v.second));
  }
  horizon_ = std::max(2, config.mppi_horizon);
  samples_ = std::max(8, config.mppi_samples);
  dt_ = config.mppi_dt > 1e-4 ? config.mppi_dt : 0.1;
  lambda_ = std::max(1e-6, config.mppi_lambda);
  // std::normal_distribution 要求 sigma > 0: 配 0 在打开 _GLIBCXX_ASSERTIONS 的
  // 构建里会直接 abort.
  sigma_v_ = std::max(1e-6, config.mppi_sigma_v);
  sigma_w_ = std::max(1e-6, config.mppi_sigma_w);
  path_weight_ = std::max(0.0, config.mppi_path_weight);
  heading_weight_ = std::max(0.0, config.mppi_heading_weight);
  obstacle_weight_ = std::max(0.0, config.mppi_obstacle_weight);
  smooth_weight_ = std::max(0.0, config.mppi_smooth_weight);
  control_weight_ = std::max(0.0, config.mppi_control_weight);
  speed_weight_ = std::max(0.0, config.mppi_speed_weight);
  angular_weight_ = std::max(0.0, config.mppi_angular_weight);
  goal_weight_ = std::max(0.0, config.mppi_goal_weight);
  clearance_ref_ = std::max(0.05, config.mppi_clearance_ref);
  twirl_weight_ = std::max(0.0, config.mppi_twirl_weight);
  const size_t KH = static_cast<size_t>(horizon_) * samples_;
  sample_v_.assign(KH, 0.0);
  sample_w_.assign(KH, 0.0);
  sample_cost_.assign(samples_, 0.0);
  sample_turn_.assign(samples_, 0.0);
  sample_len_.assign(samples_, 0);
  sample_valid_.assign(samples_, 0);
  nominal_.assign(static_cast<size_t>(horizon_), Control{});
  resid_w_.assign(static_cast<size_t>(horizon_), 0.0);
  ref_v_.assign(static_cast<size_t>(horizon_), 0.0);
  ref_w_.assign(static_cast<size_t>(horizon_), 0.0);
  ref_clear_.assign(static_cast<size_t>(horizon_), 10.0);
  warm_ = false;
  has_last_pose_ = false;
  has_progress_pose_ = false;
  commit_side_ = 0;
  align_dir_ = 0;
  idx_ = 0;
  last_ess_ = 0.0;
  last_samples_used_ = 0;
  last_clearance_ = 0.0;
  last_in_collision_ = false;
  last_output_v_ = 0.0;
  last_output_w_ = 0.0;
  initialized_ = true;
  LOG_INFO(logger_, "MPPI initialized: vmax=%.2f wmax=%.2f H=%d K=%d dt=%.2f lambda=%.2f "
    "footprint=%zu samples=%zu clearance_ref=%.2f",
    max_vx_, max_vw_, horizon_, samples_, dt_, lambda_,
    footprint_.size(), footprint_samples_.size(), clearance_ref_);
  return true;
}

double MppiController::arcBetween(size_t a, size_t b) const {
  if (s_.empty() || a >= s_.size() || b >= s_.size()) return 0.0;
  return s_[std::max(a, b)] - s_[std::min(a, b)];
}

double MppiController::curvatureAt(size_t i) const {
  const size_t np = path_.points.size();
  const double kw = 0.20;
  size_t a = i, c = i;
  while (a > 0 && arcBetween(a - 1, i) < kw) --a;
  while (c + 1 < np && arcBetween(i, c + 1) < kw) ++c;
  const auto& pa = path_.points[a].pose;
  const auto& pb = path_.points[i].pose;
  const auto& pc = path_.points[c].pose;
  const double ab = std::hypot(pb.x - pa.x, pb.y - pa.y);
  const double bc = std::hypot(pc.x - pb.x, pc.y - pb.y);
  const double ca = std::hypot(pc.x - pa.x, pc.y - pa.y);
  // 有向面积 (叉积): 左转为正. 以前取了 fabs, 曲率恒为正 —— 没有速度剖面时
  // 角速度前馈只往左打 (实测右转 90 度横向误差 0.318m, 左转 0.064m).
  const double area2 = (pb.x - pa.x) * (pc.y - pa.y) - (pc.x - pa.x) * (pb.y - pa.y);
  if (ab < 1e-6 || bc < 1e-6 || ca < 1e-6 || std::fabs(area2) < 1e-9) return 0.0;
  return 2.0 * area2 / (ab * bc * ca);
}

void MppiController::rebuildArcLength() {
  const size_t np = path_.points.size();
  s_.assign(np, 0.0);
  for (size_t i = 1; i < np; ++i) {
    s_[i] = s_[i - 1] + std::hypot(path_.points[i].pose.x - path_.points[i - 1].pose.x,
                                   path_.points[i].pose.y - path_.points[i - 1].pose.y);
  }
}

// 路径前段 [0, max_arc] 弧长内离 pose 最近的点. 只搜前段是有意的: 闭环/往返
// 路径的终点离起点只有几厘米, 全局最近点会直接选中终点 -> "一步没走就判到达".
size_t MppiController::nearestIndexNear(const core::Path& path,
                                        const core::Pose2D& pose, double max_arc) {
  const size_t n = path.points.size();
  if (n == 0) return 0;
  size_t best = 0;
  double best_d = std::numeric_limits<double>::max();
  double acc = 0.0;
  for (size_t i = 0; i < n; ++i) {
    if (i > 0) {
      acc += std::hypot(path.points[i].pose.x - path.points[i - 1].pose.x,
                        path.points[i].pose.y - path.points[i - 1].pose.y);
    }
    if (acc > max_arc) break;
    const double d = pose.distanceTo(path.points[i].pose);
    if (d < best_d) { best_d = d; best = i; }
  }
  return best;
}

void MppiController::setPath(const core::Path& path) {
  ++path_version_;
  const core::Path path_in = resamplePath(path, cfg_.path_resample_step);
  const core::Pose2D last_pose = last_pose_;
  const bool have_pose = has_last_pose_;
  const size_t old_idx = idx_;
  bool same_goal = false;
  bool same_path = false;
  if (!path_.points.empty() && !path_in.points.empty()) {
    same_goal = path_.points.back().pose.distanceTo(path_in.points.back().pose) < 0.30;
    // 同一条路径被原样重新下发 (节点在原地旋转之后会 setPath(current_core_path_)
    // 重新播种): 逐点相同、且车就在 idx 附近, 就保留进度, 不要把 idx 拉回路径
    // 前段. 车不在 idx 附近 = 同一条路径重新跑一遍, 不能沿用上一次的进度.
    same_path = same_goal && have_pose && path_.points.size() == path_in.points.size() &&
      old_idx < path_in.points.size() &&
      path_.points.front().pose.distanceTo(path_in.points.front().pose) < 1e-3 &&
      path_.points[old_idx].pose.distanceTo(path_in.points[old_idx].pose) < 1e-3 &&
      last_pose.distanceTo(path_in.points[old_idx].pose) < 1.0;
  }
  path_ = path_in;
  align_dir_ = 0;
  rebuildArcLength();
  const bool was_reverse = reverse_mode_;
  reverse_mode_ = false;
  if (allow_reverse_) {
    // Use the first directed segment.  A mixed forward/reverse path is
    // supported by computeVelocityCommand(), which re-evaluates direction at
    // the current path index.
    for (const auto& p : path_.points) {
      if (std::fabs(p.velocity_x) > 0.1) {
        reverse_mode_ = p.velocity_x < 0.0;
        break;
      }
    }
  }
  // 进度索引 = 新路径上离**车**最近的点. 重规划后的路径从当前位姿开始, 车在
  // 新路径的起点, 所以参考点必须回到起点附近.
  // 旧实现按比例保留 (old_idx/old_size * new_size): 路径从车位姿重新生成时
  // 越走越短, 比例不变 => idx 被一路甩到车前方几米处, 参考/进度/终点判定全部
  // 提前. 比例只在"新路径覆盖范围与旧路径相同"时才成立, 这里不再假设它.
  if (!path_.points.empty()) {
    if (same_path) {
      idx_ = std::min(old_idx, path_.points.size() - 1);
    } else if (have_pose && same_goal) {
      idx_ = nearestIndexNear(path_, last_pose, std::max(3.0, 0.25 * s_.back()));
    } else {
      idx_ = 0;
    }
  } else {
    idx_ = 0;
  }
  if (idx_ >= path_.points.size()) idx_ = 0;
  if (!same_goal || was_reverse != reverse_mode_) {
    // 新目标/前进倒车方向切换: 解和残差都是按旧路径/旧方向算的, 从头开始.
    last_output_v_ = 0.0;
    last_output_w_ = 0.0;
    has_progress_pose_ = false;
    commit_side_ = 0;
    nominal_.assign(static_cast<size_t>(horizon_), Control{});
    resid_w_.assign(static_cast<size_t>(horizon_), 0.0);
    warm_ = false;
  }
  // 同一目标重规划 (路径从当前位姿重新生成): 保留学到的残差, 只重定位进度.
  rebuildSpeedProfile();
}

void MppiController::setTrajectory(const core::TimedTrajectory& traj) {
  ++path_version_;
  traj_ = traj;
  rebuildSpeedProfile();
}

void MppiController::rebuildSpeedProfile() {
  // 把 timed trajectory 的 v/w 按弧长映射到 path_ 的每个点. 不能要求
  // traj_.points.size() == path_.points.size(): setPath() 会按
  // path_resample_step 重采样, 旧实现用 size()== 比较 -> 速度剖面被静默禁用.
  ref_v_profile_.clear();
  ref_w_profile_.clear();
  if (path_.points.size() < 2) return;
  rebuildArcLength();
  const size_t np = path_.points.size();
  const auto& tp = traj_.points;
  const bool have_traj = traj_.valid && tp.size() >= 2 && tp.back().s > 1e-6 &&
    s_.back() > 1e-6;
  if (!have_traj) {
    // 没有轨迹: 横向仍用曲率前馈.
    ref_w_profile_.assign(np, 0.0);
    for (size_t j = 0; j < np; ++j) {
      ref_w_profile_[j] = std::clamp(curvatureAt(j) * max_vx_, -max_vw_, max_vw_);
    }
    return;
  }
  ref_v_profile_.assign(np, 0.0);
  ref_w_profile_.assign(np, 0.0);
  const double s_scale = tp.back().s / s_.back();
  size_t k = 0;
  for (size_t j = 0; j < np; ++j) {
    const double ts = s_[j] * s_scale;
    while (k + 1 < tp.size() && tp[k].s < ts) ++k;
    if (k + 1 < tp.size()) {
      const double ds = tp[k + 1].s - tp[k].s;
      const double a = ds > 1e-9 ? std::min(1.0, std::max(0.0, (ts - tp[k].s) / ds)) : 0.0;
      ref_v_profile_[j] = tp[k].v + a * (tp[k + 1].v - tp[k].v);
    } else {
      ref_v_profile_[j] = tp.back().v;
    }
    // 角速度前馈 = 有符号曲率 x **沿路径的速率**.
    // 不直接用 traj.w: 节点写的是 w = v * kappa (v 带符号), 倒车段车头朝向
    // 与切线相反、位置仍沿路径前进, 正确的是 omega = kappa * |v|, 符号不变.
    // 用 traj.w 的话倒车弯道前馈方向反了, 车永远起不了步.
    ref_w_profile_[j] = std::clamp(
      curvatureAt(j) * std::fabs(ref_v_profile_[j]), -max_vw_, max_vw_);
  }
}

size_t MppiController::nearestPathIndex(const core::Pose2D& pose) const {
  return nearestPathIndex(pose, 0, path_.points.size());
}

size_t MppiController::nearestPathIndex(
  const core::Pose2D& pose, size_t begin, size_t end) const {
  if (path_.points.empty()) return 0;
  begin = std::min(begin, path_.points.size() - 1);
  end = std::max(begin + 1, std::min(end, path_.points.size()));
  size_t best = begin;
  double best_d2 = std::numeric_limits<double>::max();
  for (size_t i = begin; i < end; ++i) {
    const double dx = path_.points[i].pose.x - pose.x;
    const double dy = path_.points[i].pose.y - pose.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best = i;
    }
  }
  return best;
}

size_t MppiController::pathWindowEnd(size_t begin, double max_dist) const {
  if (path_.points.empty()) return 0;
  begin = std::min(begin, path_.points.size() - 1);
  if (!s_.empty() && begin < s_.size()) {
    const double s_end = s_[begin] + max_dist;
    size_t end = begin + 1;
    while (end < s_.size() && s_[end] < s_end) ++end;
    return std::min(end + 1, path_.points.size());
  }
  size_t end = begin + 1;
  double acc = 0.0;
  while (end < path_.points.size() && acc < max_dist) {
    const auto& a = path_.points[end - 1].pose;
    const auto& b = path_.points[end].pose;
    acc += std::hypot(b.x - a.x, b.y - a.y);
    ++end;
  }
  return end;
}

double MppiController::normAngle(double a) {
  // remainder 对 ±inf/NaN 立即返回 (NaN), 不会像 while 循环那样把控制线程挂死.
  return std::remainder(a, 2.0 * M_PI);
}

core::Pose2D MppiController::integrate(
  const core::Pose2D& pose, double v, double w, double dt)
{
  core::Pose2D out = pose;
  out.x += v * std::cos(pose.theta) * dt;
  out.y += v * std::sin(pose.theta) * dt;
  out.theta = normAngle(pose.theta + w * dt);
  return out;
}

double MppiController::refSpeedAt(size_t i) const {
  double v = max_vx_;
  if (!ref_v_profile_.empty()) {
    const double tv = ref_v_profile_[std::min(i, ref_v_profile_.size() - 1)];
    v = std::max(0.02, std::min(max_vx_, std::fabs(tv)));
  }
  return reverse_mode_ ? -v : v;
}

double MppiController::refYawRateAt(size_t i) const {
  if (ref_w_profile_.empty()) return 0.0;
  return std::clamp(ref_w_profile_[std::min(i, ref_w_profile_.size() - 1)], -max_vw_, max_vw_);
}

double MppiController::refYawAt(size_t i) const {
  const size_t np = path_.points.size();
  const auto& ref = path_.points[i].pose;
  double ref_yaw = ref.theta;
  // A* 未填路径点朝向; 用相邻点切线作为参考航向.
  // 原地旋转点(位置不变, velocity_x=0)没有切线, 必须用路径自带朝向.
  if (i + 1 < np) {
    const auto& next = path_.points[i + 1].pose;
    if (std::hypot(next.x - ref.x, next.y - ref.y) > 1e-3) {
      ref_yaw = std::atan2(next.y - ref.y, next.x - ref.x);
    }
  } else if (i > 0) {
    const auto& prev = path_.points[i - 1].pose;
    if (std::hypot(ref.x - prev.x, ref.y - prev.y) > 1e-3) {
      ref_yaw = std::atan2(ref.y - prev.y, ref.x - prev.x);
    }
  }
  // 倒车段: 车头朝向与路径切线相反.
  // The speed profile starts and ends at zero even for a reverse leg.
  // Use the active direction on slow translation points, never on pivots.
  const double speed = path_.points[i].velocity_x;
  const bool tangent = (i+1 < np && ref.distanceTo(path_.points[i+1].pose) > 1e-3) ||
    (i+1 == np && i > 0 && ref.distanceTo(path_.points[i-1].pose) > 1e-3);
  if (tangent && (speed < -0.1 || (std::fabs(speed) <= 0.1 && reverse_mode_)))
    ref_yaw = normAngle(ref_yaw + M_PI);
  return ref_yaw;
}

// 位姿参考点到路径线段 (i -> i+1) 的距离 = 横向误差.
// 末段不把投影截断在终点上: 否则"越过终点"被算成横向误差, 没有速度剖面时
// 采样控制器会在离终点一个时域的地方开始怕冲过头, 以 0.01m/s 往前蹭
// (实测 3m 直线 12s 只走到 2.5m). 终点停车由靠泊逻辑负责.
double MppiController::lateralErrorAt(const core::Pose2D& p, size_t i) const {
  const size_t np = path_.points.size();
  if (np < 2) return p.distanceTo(path_.points[i].pose);
  const size_t a = (i + 1 < np) ? i : i - 1;
  const auto& pa = path_.points[a].pose;
  const auto& pb = path_.points[a + 1].pose;
  const double ex = pb.x - pa.x, ey = pb.y - pa.y;
  const double l2 = ex * ex + ey * ey;
  if (l2 < 1e-12) return p.distanceTo(path_.points[i].pose);
  double t = ((p.x - pa.x) * ex + (p.y - pa.y) * ey) / l2;
  if (a + 2 != np) t = std::min(1.0, std::max(0.0, t));
  return std::hypot(p.x - (pa.x + t * ex), p.y - (pa.y + t * ey));
}

// footprint 离最近障碍的间隙 (m). *collide = 有采样点压在致命格上.
// 距离场来自 setLocalCostmap(); 没有局部图时退回障碍圆 (圆模型是粗的,
// 只用于无图场景, 不作为主判据).
double MppiController::clearanceAt(const core::Pose2D& p, bool* collide, bool executing) const {
  *collide = false;
  if (has_local_costmap_) {
    const auto& info = local_costmap_.info;
    const double res = info.resolution;
    const int w = static_cast<int>(info.width);
    const int h = static_cast<int>(info.height);
    if (!(res > 1e-6) || w <= 0 || h <= 0) { *collide = true; return 0.; }
    const double ox = info.origin.position.x;
    const double oy = info.origin.position.y;
    if (footprint_samples_.empty()) {
      const int gx = static_cast<int>(std::floor((p.x - ox) / res));
      const int gy = static_cast<int>(std::floor((p.y - oy) / res));
      if (gx < 0 || gy < 0 || gx >= w || gy >= h) {
        if (!executing) return 10.;
        *collide = true; return 0.;
      }
      const float d = clearance_[static_cast<size_t>(gy) * w + gx];
      if (d <= 1e-6f) { *collide = true; return 0.0; }
      return d;
    }
    const double c = std::cos(p.theta), s = std::sin(p.theta);
    double dmin = 10.0;
    for (const auto& smp : footprint_samples_) {
      const double wx = p.x + c * smp.first - s * smp.second;
      const double wy = p.y + s * smp.first + c * smp.second;
      const int gx = static_cast<int>(std::floor((wx - ox) / res));
      const int gy = static_cast<int>(std::floor((wy - oy) / res));
      if (gx < 0 || gy < 0 || gx >= w || gy >= h) {
        // The rolling window need not contain a multi-second prediction.
        // Only a fully observed first command can be dispatched.
        if (!executing) continue;
        *collide = true; return 0.;
      }
      const float d = clearance_[static_cast<size_t>(gy) * w + gx];
      if (d <= 1e-6f) { *collide = true; return 0.0; }
      dmin = std::min(dmin, static_cast<double>(d));
    }
    return dmin;
  }
  double dmin = 10.0;
  for (const auto& o : obstacles_) {
    const double d = std::hypot(p.x - o.x, p.y - o.y) - o.radius - circ_radius_;
    if (d < 0.05) { *collide = true; return 0.0; }
    dmin = std::min(dmin, d);
  }
  return dmin;
}

// 参考序列 (每个预测步):
//   ref_v_[t]: 速度剖面上限包络. 从当前速度出发按加速度窗口向 v_ref(s) 爬.
//              它是标称序列纵向的**上界** —— 采样只能在它之下学减速 (避障),
//              不会超速; 起步时它本身就是"最大加速度斜坡".
//              (MPPI 每拍步长 ∝ 采样能偏离标称的距离 min(sigma, a*dt);
//               标称离最优解 0.7m/s 远时, 小步爬坡要几十拍才追上 = "起步肉".)
//   ref_w_[t]: 角速度前馈 (路径曲率 * 速度), 取在斜坡预测到的路径点上.
//   ref_clear_[t]: 参考轨迹自己的 footprint 间隙 (m), 以及 ref_blocked_:
//              参考轨迹在时域内是否撞上障碍.
//              窄门/窄走廊里参考路径本身就只有几厘米间隙 (能过): 如果一律按
//              0.35m 收间隙代价, 优化器会发现"停在门前"比"穿过去"便宜
//              (固定时域只看得到门口, 看不到穿过去之后的收益). 所以参考可
//              通行时按**它自己的间隙**当目标; 参考被挡时才用全局 0.35m.
double MppiController::buildReference(const core::Pose2D & pose, double base_v) {
  const size_t np = path_.points.size();
  size_t ni = std::min(idx_, np - 1);
  double s = s_[std::min(idx_, s_.size() - 1)];
  double prev = base_v;
  double travel = 0.0;
  core::Pose2D rp = pose;
  ref_blocked_ = false;
  for (int t = 0; t < horizon_; ++t) {
    const double vref = refSpeedAt(ni);
    double vt;
    if (reverse_mode_) {
      vt = -std::min(std::fabs(vref), std::fabs(prev) + max_ax_ * dt_);
    } else {
      vt = std::min(vref, std::max(0.0, prev) + max_ax_ * dt_);
    }
    vt = std::clamp(vt, reverse_mode_ ? -max_vx_ : 0.0, reverse_mode_ ? 0.0 : max_vx_);
    ref_v_[static_cast<size_t>(t)] = vt;
    ref_w_[static_cast<size_t>(t)] = refYawRateAt(ni);
    rp = integrate(rp, vt, ref_w_[static_cast<size_t>(t)], dt_);
    bool collide = false;
    const double d = clearanceAt(rp, &collide);
    ref_clear_[static_cast<size_t>(t)] = d;
    if (collide) { ref_blocked_ = true; }
    // 沿路径前进的弧长恒为正: 倒车时 vt<0, 但位置仍沿路径方向走.
    travel += std::fabs(vt) * dt_;
    prev = vt;
    s += std::fabs(vt) * dt_;
    while (ni + 1 < np && s_[ni + 1] < s) ++ni;
  }
  // 时域内参考轨迹没撞, 但**路径前方 5m 内**已经压在障碍上 (0.35m 障碍在
  // 2.4m 外时, 2s 的时域看不到它): 也算"参考路径被挡", 让避障提前启动.
  // 窄门/窄走廊里路径本身不压障碍 (能过), 不会触发.
  if (!ref_blocked_) {
    const double look = std::max(5.0, max_vx_ * static_cast<double>(horizon_) * dt_ + 1.5);
    double acc = 0.0;
    double next_check = 0.0;
    for (size_t i = idx_; i < np; ++i) {
      if (i > idx_) {
        acc += std::hypot(path_.points[i].pose.x - path_.points[i - 1].pose.x,
                          path_.points[i].pose.y - path_.points[i - 1].pose.y);
        if (acc < next_check) { continue; }
      }
      next_check = acc + 0.10;   // 每 10cm 查一次, 别把这一拍算满
      if (acc > look) { break; }
      bool collide = false;
      (void)clearanceAt(path_.points[i].pose, &collide);
      if (collide) { ref_blocked_ = true; break; }
    }
  }
  return travel;
}

core::VelocityCommand MppiController::computeVelocityCommand(
  const core::Pose2D& pose, const core::VelocityCommand& vel)
{
  hard_stop_requested_ = false;
  last_validation_failed_ = false;
  last_fallback_reason_.clear();
  last_valid_samples_ = 0;
  if (!initialized_ || path_.points.empty()) return {0.0, 0.0, 0.0};

  const size_t np = path_.points.size();
  const core::Pose2D& goal = path_.points.back().pose;
  last_pose_ = pose;
  has_last_pose_ = true;

  if (isGoalReached(pose)) {
    return {0.0, 0.0, 0.0};
  }

  // 首拍: 路径不一定从车位姿开始 (接续/重规划前), 在路径前段找最近点.
  if (!has_progress_pose_) {
    idx_ = nearestIndexNear(path_, pose, std::max(3.0, 0.25 * s_.back()));
  }

  // 只从当前进度附近向前搜索, 防止最近点跳到 U 型路径的另一段导致参考航向突变.
  // 旧实现把搜索窗口宽度设成 moved*2+0.06 (下限 0.08m): 车速低于约 0.5m/s 时
  // 窗口 < 2 个点间距, 而 window 从 idx-2 开始 —— 永远够不到 idx 之前, 进度
  // 索引原地冻结, 终点靠泊逻辑不触发, 车从目标点上方慢慢爬过去.
  // 现在固定搜 [idx-2, idx+0.5m], 按下面的顺序决定是否接受候选:
  //   1) 候选明显 (>=0.10m) 比 idx 的点更靠近车: 车已经在 idx 前方很远
  //      (切了急弯 / 定位跳变 / 旋转后重新播种), 直接追到候选. 窗口只有
  //      0.5m, 一拍最多追 0.5m, 跳不过一个掉头. 只靠下面的"限额"会永远拒绝:
  //      车在 idx 前方 >0.5m 时候选恒为窗口末端, 而限额只有 moved+1.5 个点.
  //   2) 候选不比 "本拍位移 + 1.5 个点" 更远: 正常跟踪, 不会被相邻车道吸走.
  //   3) 都不满足但车在动、候选不更远: 按限额往前爬, 保证不冻结.
  const double moved = has_progress_pose_ ? pose.distanceTo(last_progress_pose_) : 0.10;
  last_progress_pose_ = pose;
  has_progress_pose_ = true;
  {
    const size_t begin = idx_ > 2 ? idx_ - 2 : 0;
    const size_t cand = nearestPathIndex(pose, begin, pathWindowEnd(begin, 0.5));
    if (cand > idx_) {
      const double spacing = (np > 1) ? s_.back() / static_cast<double>(np - 1) : 0.05;
      const double d_idx = pose.distanceTo(path_.points[idx_].pose);
      const double d_cand = pose.distanceTo(path_.points[cand].pose);
      const bool moving = moved > 0.5 * spacing;
      const size_t max_idx = static_cast<size_t>(std::lower_bound(
        s_.begin(), s_.end(), s_[idx_] + moved + 1.5 * spacing) - s_.begin());
      const size_t limit = std::min(max_idx, np - 1);
      if (d_cand < d_idx - 0.10) {
        idx_ = cand;
      } else if (moving || d_cand < d_idx - 1e-9) {
        if (cand <= limit) {
          idx_ = cand;
        } else if (moving) {
          idx_ = std::max(idx_, limit);
        }
      }
    }
  }

  // A Hybrid A* path may contain both forward and reverse segments.  Select
  // the direction of the upcoming segment rather than treating the whole path
  // as reverse just because one later segment is reverse.
  // 近端 2 点 + 迟滞: 以前看后 6 点, 跨过前进/倒车 cusp 时每帧来回翻转 -> 原地不动.
  // 必须先于 vmin/vmax/靠泊: 否则换向后的第一拍还按旧方向夹速度.
  bool dir_known = false;
  bool dir_reverse = false;
  for (size_t k = idx_; k < std::min(np, idx_ + 3); ++k) {
    if (std::fabs(path_.points[k].velocity_x) > 0.1) {
      const bool r = path_.points[k].velocity_x < 0.0;
      if (!dir_known) { dir_known = true; dir_reverse = r; }
      else if (r != dir_reverse) { dir_known = false; break; }
      if (k >= idx_ + 1) break;
    }
  }
  const bool local_reverse = dir_known ? dir_reverse : reverse_mode_;
  if (local_reverse != reverse_mode_) {
    reverse_mode_ = local_reverse;
    last_output_v_ = 0.0;
    last_output_w_ = 0.0;
    warm_ = false;
    commit_side_ = 0;
    resid_w_.assign(static_cast<size_t>(horizon_), 0.0);
  }

  const double dt = dt_;
  const double vmin = reverse_mode_ ? -max_vx_ : 0.0;
  const double vmax = reverse_mode_ ? 0.0 : max_vx_;
  // ---- 采样起点 = 上一拍**实际下发**的速度 ----
  // 调用方 (节点) 传入的是上一拍最终下发的指令. 被安全层/clearance 压停后
  // 它就是 0, 采样从静止出发; 旧实现取 max(里程计, 自己上一拍的输出),
  // 车被压停时仍按 0.6~0.8m/s 往前推演, 全部样本撞上障碍, 输出与现实脱节.
  const double base_v = std::clamp(vel.linear_x, vmin, vmax);
  const double base_w = std::clamp(vel.angular_z, -max_vw_, max_vw_);
  const double dv_win = std::max(1e-6, max_ax_ * dt);
  const double dw_win = std::max(1e-6, max_aw_ * dt);

  // ---- 路径原地旋转段 (velocity_x==0 且位置不变) ----
  // Hybrid A* 会在起步/中途/终点插入原地旋转基元 (velocity_x=0). 旧实现仍按
  // 前进采样/速度剖面推演: 路径弧长不增加, 参考点会瞬间跳过整段旋转, 而车被
  // "必须贴住同一点 + 转向后方"同时拉扯, 输出 0.06m/s 的小圆原地打转, 安全层
  // 扫掠区随后反复 STOP, 现场表现为"一直转圈圈". 这里对齐 RPP 的语义: 原地
  // 旋转段只发角速度、不前进, 转到段末朝向后推进到下一段.
  auto is_rotate_point = [&](size_t i) {
    // A zero speed also means unspecified, braking or an ordinary endpoint.
    // Only a co-located heading change encodes an explicit pivot.
    if (i == 0 || i >= np || std::fabs(path_.points[i].velocity_x) >= 0.1) return false;
    // A terminal pivot has no outgoing segment. Do not latch it at the
    // 10 cm pivot capture radius while XY is still outside goal tolerance.
    // Final heading belongs to ActionTask after the position check.
    if (arcBetween(i, np-1) < 1e-3) return false;
    const auto & prev = path_.points[i-1].pose;
    const auto & here = path_.points[i].pose;
    return here.distanceTo(prev) < 1e-3 && std::fabs(normAngle(here.theta-prev.theta)) > 1e-3;
  };
  // 当前进度点前一个点若已经是原地旋转, 但车已到达旋转点附近, 推进进度.
  while (idx_ + 1 < np && is_rotate_point(idx_ + 1) &&
         pose.distanceTo(path_.points[idx_ + 1].pose) < 0.10) {
    ++idx_;
  }
  if (is_rotate_point(idx_)) {
    size_t end = idx_;
    const auto & base = path_.points[idx_].pose;
    while (end + 1 < np && is_rotate_point(end + 1) &&
           std::hypot(path_.points[end + 1].pose.x - base.x,
                      path_.points[end + 1].pose.y - base.y) < 0.03) {
      ++end;
    }
    const double target = path_.points[end].pose.theta;
    const double err = normAngle(target - pose.theta);
    // 停止窗必须大于一个控制拍的最大转角: wmax=1rad/s、dt=0.1s 时每拍转
    // 0.10rad; 旧阈值 0.05rad (窗口宽 0.10rad) 恰好等于一拍转角, 目标相位
    // 卡在拍间时每圈都跨过窗口而永远转下去 (现场一直原地转圈). 0.12rad
    // 保证任意相位最多一拍必落入; 剩余小航向差由正常跟踪继续修正.
    if (std::fabs(err) < 0.12) {
      align_dir_ = 0;
      idx_ = std::min(end + 1, np - 1);
      const double clearance_now = clearanceAt(pose, &last_in_collision_);
      last_goal_error_ = pose.distanceTo(goal);
      last_nearest_idx_ = idx_;
      last_clearance_ = clearance_now;
      last_output_v_ = 0.0;
      last_output_w_ = 0.0;
      last_best_v_ = 0.0;
      last_best_w_ = 0.0;
      warm_ = false;
      if (idx_ == end || is_rotate_point(idx_)) {
        return {0.0, 0.0, 0.0};
      }
      // 已推进到下一段运动点, 同拍继续正常跟踪.
    } else {
      // 方向只在旋转开始时锁存一次, 中途不反转 (避免过冲后 err 反号来回转).
      if (align_dir_ == 0) { align_dir_ = err > 0.0 ? 1 : -1; }
      // After an overshoot brake to zero before reversing. Continuing in
      // the old direction here would command almost a full extra revolution.
      if (align_dir_ * err < 0 && std::fabs(base_w) <= dw_win) align_dir_ = -align_dir_;
      const double w_raw = align_dir_ * err < 0 ? 0.0 :
        align_dir_ * std::min({max_vw_, 2.0*std::fabs(err),
                               core::angularBrakeLimit(err, max_aw_, dt)});
      // 按角加速度窗口从上一拍实际下发角速度爬升/收敛.
      const double w = std::clamp(w_raw, base_w - dw_win, base_w + dw_win);
      core::Pose2D predicted = integrate(pose, 0.0, w, dt);
      bool hit = false;
      const double d = clearanceAt(predicted, &hit, true);
      last_nearest_idx_ = idx_;
      last_goal_error_ = pose.distanceTo(goal);
      last_clearance_ = clearanceAt(pose, &last_in_collision_);
      last_best_v_ = 0.0;
      last_best_w_ = w;
      last_samples_used_ = 0;
      last_ess_ = 0.0;
      warm_ = false;
      if (hit || d <= 1e-6) {
        hard_stop_requested_ = true;
        last_validation_failed_ = true;
        last_fallback_reason_ = "rotation_blocked";
        last_output_v_ = 0.0;
        last_output_w_ = 0.0;
        return {0.0, 0.0, 0.0};
      }
      last_output_v_ = 0.0;
      last_output_w_ = w;
      return {0.0, 0.0, w};
    }
  }

  // 末段只跟终点方位。路径切线可能已偏离实际车到目标的连线，
  // 在两个方向之间切换会在到点前反复原地对正。显式旋转段仍优先。
  const double remaining = arcBetween(idx_, np - 1);
  const double rem = pose.distanceTo(goal);
  if (isGoalReached(pose)) return {0.0, 0.0, 0.0};
  const bool terminal = remaining <= 0.35 && remaining <= rem + 0.06 && rem >= goal_tol_;
  // 大航向偏差先原地对正: MPPI 采样在 |err|>0.5 后方向梯度弱. 对齐段
  // 使用"制动距离包络 + 角加速度窗口": 接近目标按 sqrt(2*a*err) 减速,
  // 进入 0.15rad 窗口后若仍有残留角速度则先刹停再交回采样, 避免过冲
  // 后在目标左右 0.5rad 来回摆头.
  {
    const double path_yaw = refYawAt(idx_);
    const double align_err = normAngle(path_yaw - pose.theta);
    const double abs_err = std::fabs(align_err);
    const bool align_active = !terminal && std::fabs(base_v) < 0.25 &&
      (align_dir_ != 0 || abs_err > 0.5);
    if (align_active) {
      double desired_w = 0.0;
      if (abs_err >= 0.15) {
        const double dir = align_err > 0.0 ? 1.0 : -1.0;
        const double brake_cap = core::angularBrakeLimit(abs_err, max_aw_, dt);
        const double mag = std::min(max_vw_, std::max(0.20, brake_cap));
        desired_w = dir * mag;
      }
      const double w = std::clamp(desired_w, base_w - dw_win, base_w + dw_win);
      if (abs_err < 0.15 && std::fabs(w) < 0.05) {
        align_dir_ = 0;
      } else {
        align_dir_ = align_err >= 0.0 ? 1 : -1;
        core::Pose2D predicted = integrate(pose, 0.0, w, dt);
        bool hit = false;
        const double d = clearanceAt(predicted, &hit, true);
        last_nearest_idx_ = idx_;
        last_goal_error_ = pose.distanceTo(goal);
        last_clearance_ = clearanceAt(pose, &last_in_collision_);
        last_best_v_ = 0.0;
        last_best_w_ = w;
        last_samples_used_ = 0;
        last_ess_ = 0.0;
        warm_ = false;
        if (hit || d <= 1e-6) {
          hard_stop_requested_ = true;
          last_validation_failed_ = true;
          last_fallback_reason_ = "align_blocked";
          last_output_v_ = last_output_w_ = 0.0;
          return {0.0, 0.0, 0.0};
        }
        last_output_v_ = 0.0;
        last_output_w_ = w;
        return {0.0, 0.0, w};
      }
    } else {
      align_dir_ = 0;
    }
  }

  const double brake_distance = std::max(0.0, std::max(remaining, rem) - 0.5 * goal_tol_);
  const double lag = 2 * dt * max_ax_;
  const double brake_cap = std::sqrt(lag * lag + 2 * max_ax_ * brake_distance) - lag;
  if (terminal) {
    const double sgn = reverse_mode_ ? -1.0 : 1.0;
    const double alpha = normAngle(std::atan2(sgn * (goal.y - pose.y),
                                                sgn * (goal.x - pose.x)) - pose.theta);
    // 直线能穿过容差圆的内半径时不再追逐厘米级横向噪声。
    // 角速度也预留两个周期给底盘延迟，避免转过头才开始减速。
    const double band = std::asin(0.5 * goal_tol_ / rem);
    const double error = std::max(0.0, std::fabs(alpha) - band);
    const double w_brake = core::angularBrakeLimit(error, max_aw_, dt);
    const double wg = std::copysign(std::min({1.8 * error, w_brake, max_vw_, 0.5}), alpha);
    const double align = std::clamp((0.45 - error) / 0.30, 0.0, 1.0);
    const double vg = sgn * align * std::min({max_vx_, brake_cap, std::clamp(0.8 * rem, 0.04, 0.30)});
    const double vg_lim = std::clamp(vg, base_v - dv_win, base_v + dv_win);
    const double wg_lim = std::clamp(wg, base_w - dw_win, base_w + dw_win);
    warm_ = false;
    // The docking branch bypasses the sampler. Check the actual bounded
    // command against the local map, including the robot corners during yaw.
    auto predicted = pose;
    for (int i = 0; i < 4; ++i) {
      predicted = integrate(predicted, vg_lim, wg_lim, dt * 0.5);
      bool hit = false;
      if (clearanceAt(predicted, &hit, true) <= 1e-6 || hit) {
        hard_stop_requested_ = last_validation_failed_ = true;
        last_fallback_reason_ = "docking_blocked";
        last_output_v_ = last_output_w_ = 0.0;
        return {0.0, 0.0, 0.0};
      }
    }
    last_output_v_ = vg_lim;
    last_output_w_ = wg_lim;
    return {vg_lim, 0.0, wg_lim};
  }

  // ---- 参考序列 + 标称序列 ----
  const int H = horizon_;
  const int K = samples_;
  const double ramp_travel = buildReference(pose, base_v);
  if (static_cast<int>(nominal_.size()) != H || static_cast<int>(resid_w_.size()) != H) {
    nominal_.assign(static_cast<size_t>(H), Control{});
    resid_w_.assign(static_cast<size_t>(H), 0.0);
    warm_ = false;
  }
  if (warm_) {
    // 滚动时域: 上一拍的解左移一步, 末位保持 (只有角速度残差需要热启动).
    resid_w_.erase(resid_w_.begin());
    resid_w_.push_back(resid_w_.back());
  }
  for (int t = 0; t < H; ++t) {
    const size_t ti = static_cast<size_t>(t);
    // 纵向标称就是速度剖面上限包络: 减速不靠"学", 靠下面的减速族采样.
    nominal_[ti].v = ref_v_[ti];
    nominal_[ti].w = std::clamp(ref_w_[ti] + resid_w_[ti], -max_vw_, max_vw_);
  }
  // "按剖面本应走到的地方": 只罚落后, 不奖励超前 (见终端项).
  const double s_expect = s_[std::min(idx_, s_.size() - 1)] + ramp_travel;
  const double look = std::max(1.5, max_vx_ * static_cast<double>(H) * dt + 0.5);
  // 大航向偏差时锁定“最短路方向”: heading 误差 = 车头 - 期望, 因此朝误差
  // 同方向继续转只会把误差转向 ±π 再绕远路; 对反向角速度加罚, 即使上一拍
  // 正在朝错误方向满速旋转, 采样也会选择先制动/掉头而不是继续绕整圈.
  const double err0 = normAngle(pose.theta - refYawAt(idx_));
  const double err0_sign = err0 >= 0.0 ? 1.0 : -1.0;
  const bool large_heading_err = std::fabs(err0) > 0.5;

  // 参考轨迹可通行时, 间隙代价的目标 = 参考轨迹自己的间隙 (窄门/窄走廊里
  // 不再按 0.35m 硬收): 否则"停在门前"比"穿过去"便宜 (固定时域的后向性).
  // 参考轨迹被挡时 (前方有障碍) 才用全局 clearance_ref_ 提前让开.
  // 下限 0.15m: 窄处仍然留一点推力, 不鼓励贴着门框划线.
  const double clear_floor = 0.15;
  // 参考轨迹撞上障碍 (ref_blocked_) 时, 选边/间隙代价用全局 clearance_ref_.

  std::normal_distribution<double> noise_brake(0.0, sigma_v_);
  std::normal_distribution<double> noise_v(0.0, kVJitter);
  std::normal_distribution<double> noise_ar(0.0, sigma_w_ * kNoiseShare);
  std::normal_distribution<double> noise_bias(0.0, sigma_w_ * kNoiseShare);
  std::bernoulli_distribution brake_family(0.5);
  const double ar_keep = kNoiseRho;
  const double ar_innov = std::sqrt(1.0 - kNoiseRho * kNoiseRho);
  const double v_sign = reverse_mode_ ? -1.0 : 1.0;
  const auto t_start = std::chrono::steady_clock::now();
  bool currently_colliding = false;
  const double current_clearance = clearanceAt(pose, &currently_colliding);
  double min_cost = std::numeric_limits<double>::max();
  double raw_cost_sum = 0.0;
  int used = 0;
  int valid_count = 0;
  int best_valid_sample = -1;
  double best_valid_cost = std::numeric_limits<double>::max();
  double best_valid_v0 = 0.0;
  double best_valid_w0 = 0.0;

  for (int k = 0; k < K; ++k) {
    // 时间预算: 慢平台上宁可少采几条, 也不能拖垮控制拍.
    if ((k & 15) == 15 && k >= 64 &&
        std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - t_start).count() > time_budget_ms_)
    {
      break;
    }
    const size_t k0 = static_cast<size_t>(k) * H;
    double* kv = &sample_v_[k0];
    double* kw = &sample_w_[k0];
    const double bias = noise_bias(rng_);
    double ar = noise_ar(rng_);
    // 纵向"减速族": 一半样本贴着剖面 (原子), 另一半整段时域一致地比剖面慢
    // |N(0, sigma_v)|. 白噪声只能探索"这一步慢一点", 探索不出"提前 1.5s 开始
    // 刹车"; 而靠代价梯度一点点学减速, 在权重很尖 (有效样本少) 时根本爬不动,
    // 障碍过了以后速度也回不来 (实测卡在 0.46m/s 六秒).
    const double brake = brake_family(rng_) ? 0.0 : std::fabs(noise_brake(rng_));
    core::Pose2D p = pose;
    double v_prev = base_v;
    double dv_last = 0, dw_last = 0;
    double w_prev = base_w;
    size_t ni = idx_;
    double cost = 0.0;
    double turn = 0.0;
    int len = 0;            // 本样本实际推演过的步数 (碰撞后不再写)
    bool collided = false;

    // Gaussian proposals in normalized control increments. Score likelihood
    // before clipping. Keep the legacy coloured-noise sampler independent.
    std::normal_distribution<double> standard(0.,1.);
    for (int t = 0; t < H; ++t) {
      const size_t ti = static_cast<size_t>(t);
      double v = nominal_[ti].v - v_sign * brake + noise_v(rng_);
      if (cfg_.mppi_increment_sampling) {
        const double mean = std::clamp((nominal_[ti].v-v_prev)/dv_win,-1.,1.);
        const double eps = standard(rng_);
        v = v_prev + dv_win*(mean+eps);
        cost += lambda_*(mean*eps + .5*mean*mean);
      } else if (smooth_weight_ > 0) {
        const double dv = std::clamp(v-v_prev, -dv_win, dv_win);
        v = v_prev + 0.5*(dv_last + dv);
      }
      v = std::clamp(v, std::max(vmin, v_prev - dv_win), std::min(vmax, v_prev + dv_win));
      ar = ar_keep * ar + ar_innov * noise_ar(rng_);
      // 角速度标称按**本样本自己的速度**调度 (w = kappa * v). 减速族样本若仍按
      // 参考速度的前馈转向, 在弯道上会切到路径内侧, 被路径项判成"坏样本" ——
      // 结果弯道上永远学不会减速.
      const double v_ref_t = std::fabs(ref_v_[ti]);
      const double speed_scale = (v_ref_t > 0.05)
        ? std::clamp(std::fabs(v) / v_ref_t, 0.0, 1.5) : 1.0;
      double w = ref_w_[ti] * speed_scale + resid_w_[ti] + bias + ar;
      if (cfg_.mppi_increment_sampling) {
        const double mean = std::clamp((nominal_[ti].w-w_prev)/dw_win,-1.,1.);
        const double eps = standard(rng_);
        w = w_prev + dw_win*(mean+eps);
        cost += lambda_*(mean*eps + .5*mean*mean);
      } else if (smooth_weight_ > 0) {
        const double dw = std::clamp(w-w_prev, -dw_win, dw_win);
        w = w_prev + 0.5*(dw_last + dw);
      }
      w = std::clamp(w, w_prev - dw_win, w_prev + dw_win);
      w = std::clamp(w, -max_vw_, max_vw_);
      if (smooth_weight_ > 0) {
        // Integrate correlated increments during rollout, score changes in acceleration.
        const double dv = v-v_prev, dw = w-w_prev;
        const double jv = (dv-dv_last)/dv_win, jw = (dw-dw_last)/dw_win;
        cost += dt*smooth_weight_*(jv*jv+jw*jw);
        dv_last = dv;
        dw_last = dw;
      }
      kv[t] = v;
      kw[t] = w;
      len = t + 1;
      turn += (w - ref_w_[ti]) * dt;

      p = integrate(p, v, w, dt);
      ni = nearestPathIndex(p, ni, pathWindowEnd(ni, look));

      // ---- 路径 / 航向 ----
      // 横向偏差代价饱和: 全局路径是穿过障碍的, 绕行必须离开路径 ~1m;
      // 不封顶的话"偏离 1m"比"停车"贵得多, 优化器宁可刹停也不绕.
      const double e_lat = lateralErrorAt(p, ni);
      // 航向偏差同样封顶: 绕行必然要有 30~45 度的航向偏差, 不封顶的话
      // 提高航向权重 (为了贴线) 就等于惩罚绕行.
      const double e_raw = normAngle(p.theta - refYawAt(ni));
      const double e_th = std::clamp(e_raw, -kHeadingCap, kHeadingCap);
      // 封顶平方项在 |err|>0.5 后失去方向梯度, 目标在正后方时左右转代价完全
      // 相同, 采样器会随机选远路甚至绕整圈. 叠加一个不封顶、周期有界的
      // (1-cos) 项: 始终指向最短转向方向, 最大代价只有 2*heading_weight.
      const double rel = e_lat / kPathDevCap;
      cost += dt * (path_weight_ * kPathDevCap * kPathDevCap * (1.0 - std::exp(-rel * rel)) +
                    heading_weight_ * e_th * e_th +
                    heading_weight_ * 0.6 * (1.0 - std::cos(e_raw)));
      if (large_heading_err) {
        const double wrong_dir = std::max(0.0, w * err0_sign);
        cost += dt * heading_weight_ * 1.2 * wrong_dir * wrong_dir;
      }

      // ---- 障碍: 碰撞 + 间隙梯度 ----
      // 第 0 步就是当前位姿, 不判: 车体上的自回波/残点不该让所有样本同归于尽.
      if (t > 0 || !currently_colliding) {
        bool collide = false;
        const double dmin = clearanceAt(p, &collide);
        if (collide) {
          // 碰撞步之后的推演不再进行. 同一步撞上的样本之间用碰撞瞬间的速度
          // 决胜: 否则 (例如保险杠下面有残点, 所有样本同一步碰撞) 权重完全
          // 均匀, 输出就是参考速度本身, 顶着走.
          cost += kCollisionCost * static_cast<double>(H - t) + 2.0 * std::fabs(v);
          collided = true;
        } else {
          // 目标间隙: 参考轨迹被挡 -> 全局 clearance_ref_ (提前让开);
          // 参考可通行 -> 参考自己的间隙 (窄门/窄走廊不硬收), 下限 clear_floor.
          const double d_ref_t = ref_blocked_
            ? clearance_ref_
            : std::clamp(ref_clear_[ti], clear_floor, clearance_ref_);
          const double deficit = std::max(0.0, d_ref_t - dmin);
          const double ratio = deficit / clearance_ref_;
          cost += dt * obstacle_weight_ * ratio * ratio;
        }
      }
      if (collided) break;

      // ---- 速度 / 角速度跟踪 / 控制量 ----
      const double v_ref_ni = refSpeedAt(ni);
      const double dv = v - v_ref_ni;
      cost += dt * speed_weight_ * dv * dv;
      // 角速度跟踪 (曲率前馈, 同样按样本速度调度): 旧实现只有 |w|²,
      // 转向全靠采样从 0 爬, 弯道必切角.
      const double ni_scale = (std::fabs(v_ref_ni) > 0.05)
        ? std::clamp(std::fabs(v) / std::fabs(v_ref_ni), 0.0, 1.5) : 1.0;
      const double dw_ref = w - refYawRateAt(ni) * ni_scale;
      cost += dt * angular_weight_ * dw_ref * dw_ref;
      cost += dt * control_weight_ * w * w;
      const double slow = 1.0 - std::min(1.0, std::fabs(v) / std::max(0.05, max_vx_));
      cost += dt * twirl_weight_ * w * w * slow;
      // 不罚"相对上一拍的加速度": 它按加速度窗口归一化, 恰好惩罚的是"以最大
      // 加速度加速/转向"的样本 —— 标量序列贴着窗口爬时, 这一项把加权均值
      // 系统性地往慢的一侧拖 (实测 0.7m/s 的起步时间 1.1s -> 2.4s).
      // 平滑度由加权平均 + 每步加速度夹紧本身保证.
      v_prev = v;
      w_prev = w;
    }

    // ---- 终端: 延误 (只罚落后, 不奖励超前) ----
    // 进度亏额折算成"比按剖面走慢了多少秒". 计价用 sqrt(d²+ε²)-ε:
    //   * 小延误 (<<ε) 近似平方, 权重不会随速度抖动变得极尖 (纯线性时有效
    //     样本数从 ~120 掉到 ~10);
    //   * 大延误 (>>ε) 近似线性, 边际代价恒定 —— 纯平方时"比剖面慢一点"
    //     几乎免费, 窄门前每一拍都选"这一拍先不走", 永远停在门前 2.4m
    //     (固定时域截掉了"穿过去以后"的收益, 是典型的定周期 MPC 停车陷阱).
    // 停车等 3s 必须比绕行 (离开路径 ~1m) 更贵, 否则优化器永远选择刹停.
    if (!collided && ni < s_.size()) {
      const double deficit_m = std::max(0.0, s_expect - s_[ni]);
      const double v_nom = std::max(0.2, std::fabs(refSpeedAt(idx_)));
      const double delay_s = deficit_m / v_nom;
      cost += goal_weight_ * (std::sqrt(delay_s * delay_s + kDelayEps * kDelayEps) - kDelayEps);
    }

    sample_cost_[static_cast<size_t>(k)] = cost;
    sample_turn_[static_cast<size_t>(k)] = turn;
    sample_len_[static_cast<size_t>(k)] = len;
    sample_valid_[static_cast<size_t>(k)] = collided ? 0 : 1;
    ++used;
    if (!collided) {
      ++valid_count;
      if (cost < best_valid_cost) {
        best_valid_cost = cost;
        best_valid_sample = k;
        best_valid_v0 = kv[0];
        best_valid_w0 = kw[0];
      }
      min_cost = std::min(min_cost, cost);
      raw_cost_sum += cost;
    }
  }

  last_output_v_ = 0.0;
  last_output_w_ = 0.0;
  if (used <= 0) return {0.0, 0.0, 0.0};

  // ---- 重要性权重 ----
  // exp(-(c - c_min)/lambda): lambda 必须和代价量级匹配. 旧实现 lambda=0.5
  // 而障碍项动辄上千, 有效样本数塌到 1, 输出就是"最小代价样本", 每拍在
  // 左右两侧之间随机跳.
  double sum_w = 0.0;
  double sum_w2 = 0.0;
  for (int k = 0; k < used; ++k) {
    if (sample_valid_[static_cast<size_t>(k)] == 0) {
      sample_cost_[static_cast<size_t>(k)] = 0.0;
      continue;
    }
    const double wk = std::exp(-(sample_cost_[static_cast<size_t>(k)] - min_cost) / lambda_);
    sample_cost_[static_cast<size_t>(k)] = wk;
    sum_w += wk;
    sum_w2 += wk * wk;
  }
  last_ess_ = (sum_w > 0.0 && sum_w2 > 0.0) ? (sum_w * sum_w) / sum_w2 : 0.0;
  last_samples_used_ = used;
  last_valid_samples_ = valid_count;
  last_min_cost_ = valid_count > 0 ? std::min(min_cost, 1e12) : 0.0;
  last_mean_cost_ = valid_count > 0 ? raw_cost_sum / static_cast<double>(valid_count) : 0.0;
  if (!(sum_w > 0.0)) {
    // No collision-free sample: fall through to deterministic brake / hard stop.
    valid_count = 0;
  }

  // ---- 选边 (对称障碍的左右平均 = 直行) ----
  // 障碍正对路径时, "左绕"和"右绕"两族样本代价相同, 权重各半, 加权平均
  // 回到直行 -> 永远不选边, 只会减速/停下. 左右两族权重接近时, 只在权重
  // 较大的一侧 (带滞回) 上做平均: 代价对称, 丢掉另一侧不损失最优性, 但
  // 由此产生"选边", 且热启动让这个选择延续下去.
  double mass_left = 0.0;
  double mass_right = 0.0;
  for (int k = 0; k < used; ++k) {
    if (sample_valid_[static_cast<size_t>(k)] == 0) continue;
    const double a = sample_turn_[static_cast<size_t>(k)];
    if (a < -kTurnMin) mass_left += sample_cost_[static_cast<size_t>(k)];
    else if (a > kTurnMin) mass_right += sample_cost_[static_cast<size_t>(k)];
  }
  const double lr_max = std::max(mass_left, mass_right);
  const double lr_min = std::min(mass_left, mass_right);
  // 参考轨迹 (贴剖面、不转向) 自己就撞上障碍时, "直行减速"的样本往往仍然占
  // 大头, 两族绕行样本的权重都不大 —— 但此时必须选边, 否则左右抵消,
  // 车只会一路减速到停. 门槛相应放宽.
  // 空旷处**绝不新起**选边: 左右两族样本本来就对称, 无条件"选边"等于把一半
  // 样本扔掉, 输出被系统性带向一侧 (直线上的横向漂移/抖动). 已经选了边的,
  // 两族仍接近时保持原选择 (滞回).
  const bool choose = ref_blocked_
    ? (lr_max >= 0.05 * sum_w && lr_min >= 0.3 * lr_max)
    : (commit_side_ != 0 && lr_max > 0.15 * sum_w && lr_min >= 0.5 * lr_max);
  if (choose) {
    const int heavier = mass_right >= mass_left ? 1 : -1;
    const double own = commit_side_ > 0 ? mass_right : (commit_side_ < 0 ? mass_left : 0.0);
    commit_side_ = (commit_side_ != 0 && own >= 0.6 * lr_max) ? commit_side_ : heavier;
  } else if (lr_max > 0.0 && lr_min < 0.2 * lr_max) {
    commit_side_ = 0;   // 一侧已经明显占优/障碍已让开: 解除选边
  }
  const int side = commit_side_;

  // 加权平均只算每条样本**真正推演过**的步. 碰撞样本在碰撞步就截断了, 它后面
  // 那些格子还是上一拍留下的旧控制量; 以前照样被平均进来, 贴障碍时 (大半
  // 样本早早碰撞) 时域后段的残差就是一堆上一拍的陈旧值, 随着时域左移最终
  // 会挪到首步.
  for (int t = 0; t < H; ++t) {
    double sv = 0.0;
    double sw = 0.0;
    double denom = 0.0;
    for (int k = 0; k < used; ++k) {
      const double a = sample_turn_[static_cast<size_t>(k)];
      if (side > 0 && a < -kTurnMin) continue;    // 已选右边: 剔除左绕族
      if (side < 0 && a > kTurnMin) continue;     // 已选左边: 剔除右绕族
      if (sample_len_[static_cast<size_t>(k)] <= t) continue;   // 碰撞截断
      const double wk = sample_cost_[static_cast<size_t>(k)];
      const size_t k0 = static_cast<size_t>(k) * H;
      sv += wk * sample_v_[k0 + t];
      sw += wk * sample_w_[k0 + t];
      denom += wk;
    }
    const size_t ti = static_cast<size_t>(t);
    if (denom > 0.0) {
      nominal_[ti] = Control{sv / denom, sw / denom};
    } else if (t > 0) {
      nominal_[ti] = nominal_[ti - 1];            // 这一步之前所有样本都已碰撞: 保持
    } else {
      nominal_[ti] = Control{ref_v_[0], ref_w_[0]};
    }
  }
  // 无障碍直线上的样本左右不完全对称。只修正首拍转向，保留采样速度、
  // 后续规划及下方整条序列的加速度、制动和碰撞验证。
  if (cfg_.straight_tracking && !reverse_mode_ && !ref_blocked_ && !currently_colliding &&
      commit_side_ == 0 && current_clearance >= clearance_ref_ &&
      *std::min_element(ref_clear_.begin(), ref_clear_.end()) >= clearance_ref_) {
    const auto line = core::straightTrack(path_, idx_, pose, base_v);
    nominal_[0].w = line.steer(nominal_[0].w, base_w, dt);
  }
  for (int t = 0; t < H; ++t) {
    const size_t ti = static_cast<size_t>(t);
    resid_w_[ti] = nominal_[ti].w - ref_w_[ti];
  }
  auto validateSequence = [&](const std::vector<Control> & seq,
                              bool first_only, double & v0, double & w0) -> bool {
    core::Pose2D p = pose;
    double v_prev = base_v;
    double w_prev = base_w;
    const int steps = first_only ? 1 : H;
    const int substeps = 2;
    const double sub_dt = dt / static_cast<double>(substeps);
    double first_clear = 1e9;
    bool first_collide = false;
    for (int t = 0; t < steps; ++t) {
      const size_t ti = static_cast<size_t>(t);
      double v = std::clamp(seq[ti].v, vmin, vmax);
      if (t == 0) v = std::clamp(v, -brake_cap, brake_cap);
      v = std::clamp(v, v_prev - dv_win, v_prev + dv_win);
      double w = std::clamp(seq[ti].w, -max_vw_, max_vw_);
      w = std::clamp(w, w_prev - dw_win, w_prev + dw_win);
      if (t == 0) { v0 = v; w0 = w; }
      for (int s2 = 0; s2 < substeps; ++s2) {
        p = integrate(p, v, w, sub_dt);
        bool hit = false;
        const double d = clearanceAt(p, &hit, t == 0);
        if (hit || d <= 1e-6) {
          // Already in contact at the start of the tick: allow the first
          // substep only as a monotone peel-off, but never a new contact.
          if (t == 0 && currently_colliding && s2 == 0) {
            first_collide = true;
            continue;
          }
          return false;
        }
        if (t == 0) first_clear = std::min(first_clear, d);
      }
      v_prev = v;
      w_prev = w;
    }
    if (currently_colliding && first_clear + 1e-6 < current_clearance) return false;
    return true;
  };

  double out_v = 0.0;
  double out_w = 0.0;
  bool accepted = false;
  if (valid_count > 0 && sum_w > 0.0) {
    if (validateSequence(nominal_, false, out_v, out_w)) {
      accepted = true;
    } else {
      last_validation_failed_ = true;
      last_fallback_reason_ = "weighted_invalid";
    }
  } else {
    last_validation_failed_ = true;
    last_fallback_reason_ = "no_valid_sample";
  }

  if (!accepted && best_valid_sample >= 0) {
    std::vector<Control> best_seq(static_cast<size_t>(H));
    const size_t k0 = static_cast<size_t>(best_valid_sample) * H;
    for (int t = 0; t < H; ++t) {
      best_seq[static_cast<size_t>(t)] = {sample_v_[k0 + static_cast<size_t>(t)],
                                          sample_w_[k0 + static_cast<size_t>(t)]};
    }
    double vb = 0.0, wb = 0.0;
    if (validateSequence(best_seq, false, vb, wb)) {
      out_v = vb; out_w = wb; accepted = true;
      last_fallback_reason_ += "+best_sample";
    }
  }

  if (!accepted) {
    // Deterministic brake candidate: ramp velocity to zero within acceleration limits.
    std::vector<Control> brake(static_cast<size_t>(H));
    double vb = base_v;
    double wb = base_w;
    const double step_v = max_ax_ * dt;
    const double step_w = max_aw_ * dt;
    for (int t = 0; t < H; ++t) {
      if (std::fabs(vb) <= step_v) vb = 0.0;
      else vb -= (vb > 0.0 ? step_v : -step_v);
      if (std::fabs(wb) <= step_w) wb = 0.0;
      else wb -= (wb > 0.0 ? step_w : -step_w);
      brake[static_cast<size_t>(t)] = {vb, wb};
    }
    double v_br = 0.0, w_br = 0.0;
    if (validateSequence(brake, false, v_br, w_br)) {
      out_v = v_br; out_w = w_br; accepted = true;
      last_fallback_reason_ += "+brake";
    }
  }

  if (!accepted) {
    hard_stop_requested_ = true;
    last_fallback_reason_ += "+hard_stop";
    last_output_v_ = 0.0;
    last_output_w_ = 0.0;
    warm_ = false;
    last_nearest_idx_ = nearestPathIndex(pose);
    last_goal_error_ = pose.distanceTo(goal);
    last_clearance_ = clearanceAt(pose, &last_in_collision_);
    return {0.0, 0.0, 0.0};
  }

  warm_ = true;
  nominal_.front() = {out_v, out_w};
  last_output_v_ = out_v;
  last_output_w_ = out_w;
  last_nearest_idx_ = nearestPathIndex(pose);
  last_goal_error_ = pose.distanceTo(goal);
  last_clearance_ = clearanceAt(pose, &last_in_collision_);
  int best = best_valid_sample >= 0 ? best_valid_sample : 0;
  last_best_v_ = sample_v_[static_cast<size_t>(best) * H];
  last_best_w_ = sample_w_[static_cast<size_t>(best) * H];
  return {last_output_v_, 0.0, last_output_w_};
}

bool MppiController::isGoalReached(const core::Pose2D& pose) const {
  if (path_.points.empty()) return false;
  // 往返式清洁路径的终点在空间上离起点只有 ~0.1m: 只看"到终点的欧氏距离"
  // 会在起步阶段就判到达. 必须同时确认沿路径的进度已经走到末端.
  if (arcBetween(idx_, path_.points.size() - 1) > goal_tol_ + 0.06) return false;
  return pose.distanceTo(path_.points.back().pose) < goal_tol_;
}

size_t MppiController::getCurrentWaypointIndex() const { return idx_; }

double MppiController::getProgress() const {
  if (path_.points.empty()) return 1.0;
  return static_cast<double>(idx_) / static_cast<double>(path_.points.size());
}

void MppiController::reset() {
  ++path_version_;
  idx_ = 0;
  path_.points.clear();
  s_.clear();
  reverse_mode_ = false;
  last_output_v_ = 0.0;
  last_output_w_ = 0.0;
  has_progress_pose_ = false;
  has_last_pose_ = false;
  warm_ = false;
  align_dir_ = 0;
  commit_side_ = 0;
  ref_v_profile_.clear();
  ref_w_profile_.clear();
  nominal_.clear();
  resid_w_.clear();
}

void MppiController::setVelocityLimit(double linear_x, double angular_z) {
  if (linear_x > 0.0) max_vx_ = linear_x;
  if (angular_z > 0.0) max_vw_ = angular_z;
}

std::string MppiController::getName() const { return name_; }
std::string MppiController::getVersion() const { return "2.0.0"; }

void MppiController::setObstacles(const core::ObstacleArray& obstacles) {
  obstacles_ = obstacles;
}

void MppiController::setLocalCostmap(const core::CostmapGrid& costmap) {
  local_costmap_ = costmap;
  has_local_costmap_ = !local_costmap_.data.empty() &&
    local_costmap_.info.width > 0 && local_costmap_.info.height > 0;
  // 到最近致命格的距离场 (m): 间隙 critic 的梯度来源. 节点在 footprint-aware
  // 模式下只给未膨胀的 raw 图 (0/100), 代价面在碰到障碍前没有梯度, 采样
  // 控制器无从"提前让开"; 距离场让"离障碍 0.5m 内开始计代价"成为可能.
  clearance_.clear();
  if (!has_local_costmap_) return;
  const unsigned int w = local_costmap_.info.width;
  const unsigned int h = local_costmap_.info.height;
  if (local_costmap_.data.size() != static_cast<size_t>(w) * h) {
    has_local_costmap_ = false;
    return;
  }
  std::vector<uint8_t> lethal(static_cast<size_t>(w) * h, 0);
  for (size_t i = 0; i < lethal.size(); ++i) {
    lethal[i] = (local_costmap_.data[i] >= 100 || local_costmap_.data[i] < 0) ? 1 : 0;
  }
  clearance_ = core::euclideanDistanceCells(lethal, w, h);
  const double res = local_costmap_.info.resolution;
  for (auto& d : clearance_) { d = static_cast<float>(d * res); }
}

std::string MppiController::getDiagnostics() const {
  char buf[520];
  std::snprintf(buf, sizeof(buf),
    "controller=mppi out_v=%.3f out_w=%.3f best_v=%.3f best_w=%.3f "
    "min_cost=%.3f mean_cost=%.3f goal_err=%.2f idx=%zu ess=%.1f k_used=%d "
    "clearance=%.2f side=%d valid=%d validated=%d hard_stop=%d fallback=%s",
    last_output_v_, last_output_w_, last_best_v_, last_best_w_,
    last_min_cost_, last_mean_cost_, last_goal_error_, last_nearest_idx_, last_ess_,
    last_samples_used_, last_clearance_, commit_side_, last_valid_samples_,
    last_validation_failed_ ? 0 : 1, hard_stop_requested_ ? 1 : 0,
    last_fallback_reason_.empty() ? "none" : last_fallback_reason_.c_str());
  return std::string(buf);
}

}  // namespace controllers
}  // namespace rosiwit_navigation
