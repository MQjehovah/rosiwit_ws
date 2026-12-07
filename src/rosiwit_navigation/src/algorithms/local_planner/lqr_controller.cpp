#include "lqr_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "rosiwit_navigation/nav_core/footprint.hpp"

namespace rosiwit_navigation {
namespace controllers {

namespace {

struct Mat3 { double m[3][3]; };
struct Mat32 { double m[3][2]; };
struct Mat2 { double m[2][2]; };

Mat3 zero3() {
  Mat3 r{};
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r.m[i][j] = 0.0;
  return r;
}

Mat3 mul3(const Mat3 & a, const Mat3 & b) {
  Mat3 r = zero3();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) r.m[i][j] += a.m[i][k] * b.m[k][j];
  return r;
}

Mat3 transpose3(const Mat3 & a) {
  Mat3 r = zero3();
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r.m[i][j] = a.m[j][i];
  return r;
}

// a(3x3) * b(3x2)
Mat32 mul32(const Mat3 & a, const Mat32 & b) {
  Mat32 r{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 2; ++j) {
      r.m[i][j] = 0.0;
      for (int k = 0; k < 3; ++k) r.m[i][j] += a.m[i][k] * b.m[k][j];
    }
  return r;
}

// a(3x3)^T * b(3x2)
Mat32 mulT32(const Mat3 & a, const Mat32 & b) {
  Mat32 r{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 2; ++j) {
      r.m[i][j] = 0.0;
      for (int k = 0; k < 3; ++k) r.m[i][j] += a.m[k][i] * b.m[k][j];
    }
  return r;
}

// a(3x2)^T * b(3x3)
void mulT23(const Mat32 & a, const Mat3 & b, double out[2][3]) {
  for (int i = 0; i < 2; ++i)
    for (int j = 0; j < 3; ++j) {
      out[i][j] = 0.0;
      for (int k = 0; k < 3; ++k) out[i][j] += a.m[k][i] * b.m[k][j];
    }
}

// a(3x2)^T * b(3x2)
Mat2 mulT22(const Mat32 & a, const Mat32 & b) {
  Mat2 r{};
  for (int i = 0; i < 2; ++i)
    for (int j = 0; j < 2; ++j) {
      r.m[i][j] = 0.0;
      for (int k = 0; k < 3; ++k) r.m[i][j] += a.m[k][i] * b.m[k][j];
    }
  return r;
}

}  // namespace

LqrController::LqrController() : name_("lqr"), logger_("lqr") {}

LqrController::~LqrController() = default;

bool LqrController::initialize(const core::ControllerConfig& config) {
  cfg_ = config;
  max_vx_ = config.max_linear_velocity > 0 ? config.max_linear_velocity : 0.3;
  max_vw_ = config.max_angular_velocity > 0 ? config.max_angular_velocity : 0.5;
  max_ax_ = config.max_accel_x > 0 ? config.max_accel_x : 0.3;
  max_aw_ = config.max_accel_theta > 0 ? config.max_accel_theta : 0.4;
  goal_tol_ = config.xy_goal_tolerance > 0 ? config.xy_goal_tolerance : 0.1;
  lookahead_time_ = config.lookahead_time > 0 ? config.lookahead_time : 1.2;
  min_lookahead_ = config.min_lookahead_distance > 0 ? config.min_lookahead_distance : 0.30;
  max_lookahead_ = config.max_lookahead_distance > 0 ? config.max_lookahead_distance : 0.90;
  if (max_lookahead_ < min_lookahead_) max_lookahead_ = min_lookahead_;
  q_x_ = config.lqr_q_x > 0 ? config.lqr_q_x : 5.0;
  q_y_ = config.lqr_q_y > 0 ? config.lqr_q_y : 5.0;
  q_theta_ = config.lqr_q_theta > 0 ? config.lqr_q_theta : 1.0;
  r_v_ = config.lqr_r_v > 0 ? config.lqr_r_v : 1.0;
  r_w_ = config.lqr_r_w > 0 ? config.lqr_r_w : 1.0;
  tan_window_ = config.lqr_tangent_window > 0 ? config.lqr_tangent_window : 0.15;
  curv_window_ = config.lqr_curvature_window > 0 ? config.lqr_curvature_window : 0.40;
  kappa_filter_ = config.lqr_kappa_filter > 0 ? config.lqr_kappa_filter : 1.0;
  kappa_filter_ = std::min(1.0, kappa_filter_);
  path_smooth_window_ = std::max(0.0, config.lqr_path_smooth_window);
  lat_accel_ = config.lqr_lat_accel > 0 ? config.lqr_lat_accel : 1.0;
  feedforward_preview_ = config.lqr_feedforward_preview > 0
      ? config.lqr_feedforward_preview : 0.25;
  // dt 由 controller_frequency 决定 (节点注入), 不再硬编码 0.1
  control_dt_ = config.control_dt > 1e-4 ? config.control_dt : 0.1;
  footprint_ = config.footprint;
  footprint_samples_ = core::sampleFootprint(footprint_, config.footprint_sample_spacing);
  initialized_ = true;
  LOG_INFO(logger_, "LQR initialized: vmax=%.2f wmax=%.2f dt=%.3f lookahead %.2f..%.2f "
           "Q(%.1f,%.1f,%.1f) R(%.1f,%.1f) footprint=%zu samples=%zu "
           "tangent=%.2fm curv=%.2fm kappa_lp=%.2f smooth=%.2fm",
           max_vx_, max_vw_, control_dt_, min_lookahead_, max_lookahead_,
           q_x_, q_y_, q_theta_, r_v_, r_w_, footprint_.size(), footprint_samples_.size(),
           tan_window_, curv_window_, kappa_filter_, path_smooth_window_);
  return true;
}

void LqrController::setPath(const core::Path& path) {
  path_ = path;
  // 可选: 参考路径空间平滑 (x/y 弧长窗口滑动平均), 只去栅格/轮廓提取留下的小锯齿,
  // 不改变 0.1 m 以上的几何. 默认关 (cfg.lqr_path_smooth_window=0).
  if (path_smooth_window_ > 0.0 && path_.points.size() >= 3) {
    const size_t n = path_.points.size();
    std::vector<core::PathPoint> sm(n);
    std::vector<double> cum(n, 0.0);
    for (size_t i = 1; i < n; ++i) {
      cum[i] = cum[i - 1] + std::hypot(path_.points[i].pose.x - path_.points[i - 1].pose.x,
                                       path_.points[i].pose.y - path_.points[i - 1].pose.y);
    }
    const double half = 0.5 * path_smooth_window_;
    size_t a = 0, b = 0;
    for (size_t i = 0; i < n; ++i) {
      while (a < i && cum[i] - cum[a] > half) { ++a; }
      while (b + 1 < n && cum[b + 1] - cum[i] <= half) { ++b; }
      double sx = 0.0, sy = 0.0;
      for (size_t j = a; j <= b; ++j) { sx += path_.points[j].pose.x; sy += path_.points[j].pose.y; }
      sm[i].pose.x = sx / static_cast<double>(b - a + 1);
      sm[i].pose.y = sy / static_cast<double>(b - a + 1);
      sm[i].pose.theta = path_.points[i].pose.theta;
      sm[i].velocity_x = path_.points[i].velocity_x;
    }
    // 重算切线作为朝向, 保留原来的前进/倒车标记
    for (size_t i = 0; i < n; ++i) {
      const size_t i0 = i > 0 ? i - 1 : 0;
      const size_t i1 = (i + 1 < n) ? i + 1 : i;
      const double dx = sm[i1].pose.x - sm[i0].pose.x;
      const double dy = sm[i1].pose.y - sm[i0].pose.y;
      if (std::hypot(dx, dy) > 1e-6) { sm[i].pose.theta = std::atan2(dy, dx); }
    }
    path_.points = sm;
  }
  idx_ = 0;
  goal_reached_ = false;
  reverse_ = false;
  // 累计弧长: 末端减速/段末减速用"沿路径剩余长度", 不能用到最后一个点的直线距离
  // (闭环路径的起点就在终点旁边, 用直线距离会在起步时把速度压到 0.06 -> 起步爬 3-4s).
  path_s_.assign(path_.points.size(), 0.0);
  for (size_t i = 1; i < path_.points.size(); ++i) {
    path_s_[i] = path_s_[i - 1] + std::hypot(
        path_.points[i].pose.x - path_.points[i - 1].pose.x,
        path_.points[i].pose.y - path_.points[i - 1].pose.y);
  }
  // 新路径不能沿用上一条路径的加速度状态: 否则第一条命令会被
  // max_accel*dt 卡住 (从旧速度慢慢爬), 起步发肉.
  last_v_ = 0.0;
  last_w_ = 0.0;
  last_kappa_ = 0.0;
}

void LqrController::setLocalCostmap(const core::CostmapGrid& costmap) {
  local_costmap_ = costmap;
  has_local_costmap_ = !local_costmap_.data.empty() &&
                       local_costmap_.info.width > 0 && local_costmap_.info.height > 0;
}

int LqrController::aheadCost(const core::Pose2D& pose, bool reverse) const {
  if (!has_local_costmap_ || footprint_samples_.empty()) return 0;
  core::Pose2D p = pose;
  const double d = 0.35;   // 前视 35cm: 覆盖车身长度的一半左右
  const double s = reverse ? -1.0 : 1.0;
  p.x += s * d * std::cos(pose.theta);
  p.y += s * d * std::sin(pose.theta);
  return core::footprintCost(local_costmap_, p, footprint_samples_);
}

void LqrController::reset() {
  idx_ = 0;
  goal_reached_ = false;
  last_v_ = 0.0;
  last_w_ = 0.0;
  path_.points.clear();
}

double LqrController::normAngle(double a) const {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

size_t LqrController::findNearest(const core::Pose2D& pose) const {
  if (path_.points.empty()) return 0;
  const size_t n = path_.points.size();
  // 前向窗口只允许 ~0.5m (25 点 @2cm): 往返式清洁路径的相邻车道只隔 0.376m,
  // 窗口开大 (以前 120 点=2.5m) 时, U 形掉头处"下一条车道"的点在欧氏距离上比
  // 当前车道还没走完的弧线更近 -> 最近点直接跳到下一车道, 机器人切掉整个掉头
  // (实测 1.2m/s 时横向 0.4-0.7m, 现场感觉"超调"). 不允许向前跳, 只能沿弧长推进.
  const size_t begin = idx_ > 2 ? idx_ - 2 : 0;
  const size_t end = std::min(n, idx_ + 25);
  size_t best = begin;
  double best_d = std::numeric_limits<double>::max();
  for (size_t i = begin; i < end; ++i) {
    const double dx = path_.points[i].pose.x - pose.x;
    const double dy = path_.points[i].pose.y - pose.y;
    const double d = dx * dx + dy * dy;
    if (d < best_d) { best_d = d; best = i; }
  }
  // 被推出前向窗口才回退: 只向后找, 不向前跳 (否则又会跳到相邻车道).
  if (best_d > 1.5 * 1.5) {
    const size_t back = idx_ > 150 ? idx_ - 150 : 0;
    for (size_t i = back; i < end; ++i) {
      const double dx = path_.points[i].pose.x - pose.x;
      const double dy = path_.points[i].pose.y - pose.y;
      const double d = dx * dx + dy * dy;
      if (d < best_d) { best_d = d; best = i; }
    }
  }
  return best;
}

size_t LqrController::lookaheadIndex(size_t from, double dist) const {
  if (path_.points.empty()) return 0;
  size_t i = std::min(from, path_.points.size() - 1);
  double acc = 0.0;
  // 不跨"方向段": 往返路径的折返点处, 前视点如果跨到倒车段, 参考航向会突然
  // 反 180°, LQR 会先在原地转一圈 (正是我们要避免的)。到方向切换就停.
  const bool rev0 = path_.points[i].velocity_x < -0.1;
  while (i + 1 < path_.points.size() && acc < dist) {
    if ((path_.points[i + 1].velocity_x < -0.1) != rev0) break;
    acc += std::hypot(path_.points[i + 1].pose.x - path_.points[i].pose.x,
                      path_.points[i + 1].pose.y - path_.points[i].pose.y);
    ++i;
  }
  return i;
}

double LqrController::pathTangent(size_t i) const {
  const size_t n = path_.points.size();
  if (n < 2) return 0.0;
  // 弧长窗口: 前后各 tan_window_ 米. 以前取相邻 1 点, 在 2cm 点距的稠密路径上
  // 切线噪声 ~atan(3mm/40mm)=4°, 会直接变成航向参考的抖动.
  size_t a = i;
  size_t b = i;
  double acc = 0.0;
  while (a > 0 && acc < tan_window_) {
    acc += std::hypot(path_.points[a].pose.x - path_.points[a - 1].pose.x,
                      path_.points[a].pose.y - path_.points[a - 1].pose.y);
    --a;
  }
  acc = 0.0;
  while (b + 1 < n && acc < tan_window_) {
    acc += std::hypot(path_.points[b + 1].pose.x - path_.points[b].pose.x,
                      path_.points[b + 1].pose.y - path_.points[b].pose.y);
    ++b;
  }
  if (a == b) { b = std::min(n - 1, b + 1); a = b > 0 ? b - 1 : 0; }
  const auto & pa = path_.points[a].pose;
  const auto & pb = path_.points[b].pose;
  const double dx = pb.x - pa.x, dy = pb.y - pa.y;
  if (std::hypot(dx, dy) > 1e-6) return std::atan2(dy, dx);
  return path_.points[i].pose.theta;
}

double LqrController::pathCurvature(size_t i) const {
  const size_t n = path_.points.size();
  if (n < 5) return 0.0;
  // 弧长窗口: 前后各 curv_window_ 米. 原来的 ±4 点按 5~6cm 点距设计 (约 0.5m),
  // 在 2cm 点距的路径上只有 0.17m, 曲率会被点列量化噪声放大, 前馈角速度跟着抖.
  size_t a = i, b = i, c = i;
  double acc = 0.0;
  while (a > 0 && acc < curv_window_) {
    acc += std::hypot(path_.points[a].pose.x - path_.points[a - 1].pose.x,
                      path_.points[a].pose.y - path_.points[a - 1].pose.y);
    --a;
  }
  acc = 0.0;
  while (c + 1 < n && acc < curv_window_) {
    acc += std::hypot(path_.points[c + 1].pose.x - path_.points[c].pose.x,
                      path_.points[c + 1].pose.y - path_.points[c].pose.y);
    ++c;
  }
  const auto & pa = path_.points[a].pose;
  const auto & pb = path_.points[b].pose;
  const auto & pc = path_.points[c].pose;
  const double ab = std::hypot(pb.x - pa.x, pb.y - pa.y);
  const double bc = std::hypot(pc.x - pb.x, pc.y - pb.y);
  const double ca = std::hypot(pa.x - pc.x, pa.y - pc.y);
  const double area2 = std::fabs((pb.x - pa.x) * (pc.y - pa.y) - (pc.x - pa.x) * (pb.y - pa.y));
  if (ab < 1e-6 || bc < 1e-6 || ca < 1e-6 || area2 < 1e-9) return 0.0;
  return 2.0 * area2 / (ab * bc * ca);
}

core::VelocityCommand LqrController::computeVelocityCommand(
    const core::Pose2D& pose, const core::VelocityCommand& vel) {
  if (!initialized_ || path_.points.empty()) return core::VelocityCommand(0.0, 0.0, 0.0);

  // 1) 路径投影 (只在前向窗口内, 防止往返路径跳到回程)
  idx_ = std::max(idx_, findNearest(pose));

  // 2) 前馈曲率: 只预瞄固定 feedforward_preview_ (默认 0.25m).
  //    以前用 v*lookahead_time: 1.2m/s 时预瞄 1.8m, 弯道前 1.8m 就打满角速度,
  //    大幅切弯 (5L 仿真 lat95 30cm+). 误差点本来就是最近点, 不需要长预瞄.
  const size_t la = lookaheadIndex(idx_, feedforward_preview_);
  double kappa = pathCurvature(la);
  kappa = std::max(-2.0, std::min(2.0, kappa));
  if (kappa_filter_ < 1.0) {
    kappa = kappa_filter_ * kappa + (1.0 - kappa_filter_) * last_kappa_;
  }
  last_kappa_ = kappa;

  // 3) 方向: 节点把"原路返回"的段标成 velocity_x < 0 (折返改倒车).
  //    倒车时车头保持原朝向 = 切线 + π, 所以参考航向要加 π.
  reverse_ = path_.points[idx_].velocity_x < -0.1;
  const core::Pose2D ref = path_.points[idx_].pose;
  const double tangent = pathTangent(idx_);
  const double ref_yaw = reverse_ ? normAngle(tangent + M_PI) : tangent;

  // 4) 误差状态: 只取【横向 + 航向】. 沿路径方向的分量就是前视距离 L,
  //    如果把它当速度误差, u_v = v_ref + K00*(-L) 会恒饱和到 max_vx,
  //    末端减速和"航向偏差大时降速"就永远不生效 (实测 K00=-2, L=0.6 ->
  //    u_v = v_ref + 1.2, 直接顶到 0.3m/s).
  //    e_lat 用**行进切线**算 (左正), 倒车时方向不翻转, 便于统一符号.
  const double e_lat = -std::sin(tangent) * (pose.x - ref.x) +
                        std::cos(tangent) * (pose.y - ref.y);
  const double e_theta = normAngle(pose.theta - ref_yaw);
  const double e_lat_x = -std::sin(ref_yaw) * e_lat;
  const double e_lat_y = std::cos(ref_yaw) * e_lat;
  last_lateral_ = std::fabs(e_lat);
  last_heading_ = e_theta;

  const double dt = control_dt_;
  const double dv_max = max_ax_ * dt;
  const double dw_max = max_aw_ * dt;
  auto clamp_w = [&](double w) {
    w = std::max(-max_vw_, std::min(max_vw_, w));
    return std::max(last_w_ - dw_max, std::min(last_w_ + dw_max, w));
  };

  // 5) 航向差太大: 先原地对准, 不前进.
  //    长方形车"边转边拱"会用车头前角扫墙 (0.906m 车长, 前角回转半径 0.727m),
  //    MPPI 早就有同样的 turn_first, LQR 之前没有.
  if (std::fabs(e_theta) > 1.2) {
    const double w = clamp_w((e_theta > 0.0 ? -1.0 : 1.0) * std::min(max_vw_, 0.45));
    last_v_ = 0.0;
    last_w_ = w;
    return core::VelocityCommand(0.0, 0.0, w);
  }

  // 6) 参考速度 + 障碍预检 (LQR 本身不看代价地图, 这里补一次前视轮廓检查)
  double v_ref = max_vx_;
  // 参考速度: 节点用 parameterizeTrajectory 把"曲率/角速度/加减速"速度剖面写进
  // 路径点的 velocity_x; 这里直接跟随 (没有剖面时就是 max_vx_).
  {
    const double v_path = std::fabs(path_.points[idx_].velocity_x);
    if (v_path > 0.02) { v_ref = std::min(v_ref, v_path); }
  }
  // 曲率/角速度限速: 没有剖面的调用方 (直接给路径) 也安全; 有剖面时同源冗余.
  {
    const double kk = std::max(1e-3, std::fabs(kappa));
    v_ref = std::min(v_ref, std::sqrt(std::max(0.05, lat_accel_) / kk));
    if (max_vw_ > 0.05) { v_ref = std::min(v_ref, max_vw_ / kk); }
  }
  // 航向偏差降速
  v_ref *= std::max(0.35, 1.0 - std::fabs(e_theta) / 1.2);
  // 末端减速: 用**沿路径的剩余弧长** (闭环路径的起点就在终点旁边, 用直线距离
  // 会在起步时把速度压到 0.06, 实测起步爬 3.8s 才到 0.3m/s).
  const double s_remaining = (!path_s_.empty() && idx_ < path_s_.size())
      ? std::max(0.0, path_s_.back() - path_s_[idx_]) : 1.0e9;
  if (s_remaining < 1.0) v_ref = std::min(v_ref, std::max(0.06, s_remaining));
  // 段末减速 (折返点): 方向即将翻转的那个点之前 0.6m 线性降速,
  // 同样用弧长, 不能用直线距离 (闭环起步会误判).
  {
    size_t k = idx_;
    while (k + 1 < path_.points.size() &&
           ((path_.points[k + 1].velocity_x < -0.1) == reverse_)) { ++k; }
    const double s_leg = (!path_s_.empty() && k < path_s_.size() && idx_ < path_s_.size())
        ? std::max(0.0, path_s_[k] - path_s_[idx_]) : 1.0e9;
    if (s_leg < 0.6) v_ref = std::min(v_ref, std::max(0.06, s_leg));
  }
  // 前方 0.35m 的车体轮廓代价: >=100 撞 -> 停; >60 贴边 -> 半速
  const int cost_ahead = aheadCost(pose, reverse_);
  if (cost_ahead >= 100) {
    v_ref = 0.0;
  } else if (cost_ahead > 60) {
    v_ref *= 0.5;
  }

  // 7) 倒车跟踪: 用固定 P 律 (和 LQR 同符号), 不走 Riccati ——
  //    离散模型是按"v>0 沿参考航向"推的, 倒车时纵向符号相反, 直接套会翻增益.
  if (reverse_) {
    double w = -1.2 * e_theta - 2.0 * e_lat + kappa * v_ref;
    w = clamp_w(w);
    const double v = std::max(last_v_ - dv_max, std::min(last_v_ + dv_max, -v_ref));
    last_v_ = v;
    last_w_ = w;
    return core::VelocityCommand(v, 0.0, w);
  }

  const double u_r[2] = {v_ref, v_ref * kappa};

  // 8) 离散 Riccati 迭代 (A, B 随参考航向变化)
  Mat3 A = zero3();
  A.m[0][0] = 1.0; A.m[1][1] = 1.0; A.m[2][2] = 1.0;
  A.m[0][2] = -u_r[0] * std::sin(ref_yaw) * dt;
  A.m[1][2] = u_r[0] * std::cos(ref_yaw) * dt;

  Mat32 B{};
  B.m[0][0] = std::cos(ref_yaw) * dt;
  B.m[1][0] = std::sin(ref_yaw) * dt;
  B.m[2][1] = dt;

  Mat3 Q = zero3();
  Q.m[0][0] = q_x_; Q.m[1][1] = q_y_; Q.m[2][2] = q_theta_;
  Mat2 R{};
  R.m[0][0] = r_v_; R.m[1][1] = r_w_;

  Mat3 P = Q;
  for (int it = 0; it < 60; ++it) {
    const Mat3 PA = mul3(P, A);
    const Mat32 PB = mul32(P, B);
    const Mat2 BtPB = mulT22(B, PB);
    Mat2 temp{};
    temp.m[0][0] = R.m[0][0] + BtPB.m[0][0];
    temp.m[0][1] = R.m[0][1] + BtPB.m[0][1];
    temp.m[1][0] = R.m[1][0] + BtPB.m[1][0];
    temp.m[1][1] = R.m[1][1] + BtPB.m[1][1];
    const double det = temp.m[0][0] * temp.m[1][1] - temp.m[0][1] * temp.m[1][0];
    if (std::fabs(det) < 1e-12) break;
    Mat2 inv{};
    inv.m[0][0] = temp.m[1][1] / det;
    inv.m[0][1] = -temp.m[0][1] / det;
    inv.m[1][0] = -temp.m[1][0] / det;
    inv.m[1][1] = temp.m[0][0] / det;

    const Mat32 AtPB = mulT32(A, PB);      // A^T P B  (3x2)
    double BtPA[2][3];
    mulT23(B, PA, BtPA);                   // B^T P A  (2x3)
    const Mat3 AtPA = mul3(transpose3(A), PA);

    double tmp[3][2];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 2; ++j) {
        tmp[i][j] = 0.0;
        for (int k = 0; k < 2; ++k) tmp[i][j] += AtPB.m[i][k] * inv.m[k][j];
      }
    Mat3 Pn = zero3();
    double diff = 0.0;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        double corr = 0.0;
        for (int k = 0; k < 2; ++k) corr += tmp[i][k] * BtPA[k][j];
        Pn.m[i][j] = Q.m[i][j] + AtPA.m[i][j] - corr;
        diff = std::max(diff, std::fabs(Pn.m[i][j] - P.m[i][j]));
      }
    P = Pn;
    if (diff < 1e-8) break;
  }

  // 6) 反馈增益 K = -(R + B^T P B)^-1 B^T P A
  const Mat2 BtPB = mulT22(B, mul32(P, B));
  Mat2 temp{};
  temp.m[0][0] = R.m[0][0] + BtPB.m[0][0];
  temp.m[0][1] = R.m[0][1] + BtPB.m[0][1];
  temp.m[1][0] = R.m[1][0] + BtPB.m[1][0];
  temp.m[1][1] = R.m[1][1] + BtPB.m[1][1];
  const double det = temp.m[0][0] * temp.m[1][1] - temp.m[0][1] * temp.m[1][0];
  Mat2 inv{};
  if (std::fabs(det) > 1e-12) {
    inv.m[0][0] = temp.m[1][1] / det;
    inv.m[0][1] = -temp.m[0][1] / det;
    inv.m[1][0] = -temp.m[1][0] / det;
    inv.m[1][1] = temp.m[0][0] / det;
  } else {
    inv.m[0][0] = 1.0; inv.m[1][1] = 1.0;
  }
  const Mat3 PA = mul3(P, A);
  double BtPA[2][3];
  mulT23(B, PA, BtPA);
  double K[2][3];
  for (int i = 0; i < 2; ++i)
    for (int j = 0; j < 3; ++j) {
      K[i][j] = 0.0;
      for (int k = 0; k < 2; ++k) K[i][j] -= inv.m[i][k] * BtPA[k][j];
    }

  // 7) u = u_r + K e
  const double e[3] = {e_lat_x, e_lat_y, e_theta};
  double u_v = u_r[0];
  double u_w = u_r[1];
  for (int j = 0; j < 3; ++j) {
    u_v += K[0][j] * e[j];
    u_w += K[1][j] * e[j];
  }

  // 9) 限幅 + 加速度限幅
  u_v = std::max(0.0, std::min(max_vx_, u_v));
  u_w = clamp_w(u_w);
  u_v = std::max(last_v_ - dv_max, std::min(last_v_ + dv_max, u_v));
  last_v_ = u_v;
  last_w_ = u_w;

  return core::VelocityCommand(u_v, 0.0, u_w);
}

bool LqrController::isGoalReached(const core::Pose2D& pose) const {
  if (path_.points.empty()) return false;
  // 往返式路径终点就在起点旁边: 必须同时要求沿路径进度到末端
  if (idx_ + 3 < path_.points.size()) return false;
  const auto & end = path_.points.back().pose;
  return std::hypot(end.x - pose.x, end.y - pose.y) < goal_tol_;
}

size_t LqrController::getCurrentWaypointIndex() const { return idx_; }

double LqrController::getProgress() const {
  if (path_.points.empty()) return 1.0;
  return static_cast<double>(idx_) / static_cast<double>(path_.points.size());
}

void LqrController::setVelocityLimit(double linear_x, double angular_z) {
  if (linear_x > 0) max_vx_ = linear_x;
  if (angular_z > 0) max_vw_ = angular_z;
}

std::string LqrController::getName() const { return name_; }
std::string LqrController::getVersion() const { return "1.0.0"; }

std::string LqrController::getDiagnostics() const {
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "controller=lqr idx=%zu rev=%d lateral=%.3f heading=%.3f kappa=%.3f v=%.3f w=%.3f",
                idx_, reverse_ ? 1 : 0, last_lateral_, last_heading_, last_kappa_, last_v_, last_w_);
  return std::string(buf);
}

}  // namespace controllers
}  // namespace rosiwit_navigation
