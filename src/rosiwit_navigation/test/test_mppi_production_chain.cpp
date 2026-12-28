// MPPI 生产链路回归: 用 default.yaml 的参数和节点里真实的处理顺序做闭环,
// 而不是只测"第一拍输出 > 0".
//
// 背景 (2026-12-09 排查): 旧的单测/离线仿真"能跑通", 但与生产差了很多关键项:
//   - footprint 0.90x0.60 / 采样 0.08 (生产 0.906x0.676 / 0.05)
//   - 给控制器的是带蓝色软圈的膨胀图 (生产 footprint-aware 模式只给 0/100 raw 图)
//   - 障碍是单个精确圆 (生产是 0.5m 分块聚类出的圆)
//   - 没有节点的 clearance 限速和 SafetyMonitor
// 结果现场"只停不绕"在离线完全复现不出来.
//
// 这里 1:1 复刻节点链路:
//   setVelocityLimit -> MPPI -> VelocityShaper -> applyClearanceSpeedLimit
//   -> SafetyMonitor
// 以及 updateCostmap()/publishLocalCostmap() 送给控制器的数据 (raw 栅格 + 分块圆).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <queue>
#include <string>
#include <vector>

#include "mppi_controller.hpp"
#include "rosiwit_navigation/nav_core/rpp_controller.hpp"
#include "rosiwit_navigation/nav_core/straight_tracking.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"
#include "rosiwit_navigation/nav_core/velocity_shaper.hpp"
#include "rosiwit_navigation/nav_core/safety_monitor.hpp"
#include "rosiwit_navigation/nav_core/speed_profile.hpp"

namespace
{
using namespace rosiwit_navigation;
using rosiwit_navigation::controllers::MppiController;
using rosiwit_navigation::core::ControllerConfig;
using rosiwit_navigation::core::CostmapGrid;
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::TimedTrajectory;
using rosiwit_navigation::core::VelocityCommand;

constexpr double kRes = 0.05;
// 16m x 16m 的地图在"路径终点离地图边只有 2~3m"时, 采样时域会撞到地图外的
// 致命格 (窗口内越界按 100 处理), 控制器表现为提前停车 —— 这是测试地图太小,
// 不是控制器行为. 用 40m x 40m.
constexpr double kMapOx = -10.0;
constexpr double kMapOy = -20.0;
constexpr int kMapW = 800;
constexpr int kMapH = 800;
constexpr double kDt = 0.1;

// 实车 footprint (default.yaml)
const core::Footprint kFootprint = {
  {-0.262, -0.338}, {0.644, -0.338}, {0.644, 0.338}, {-0.262, 0.338}};

double norm(double a)
{
  while (a > M_PI) { a -= 2.0 * M_PI; }
  while (a < -M_PI) { a += 2.0 * M_PI; }
  return a;
}

// ---- default.yaml 里的生产参数 ----
struct ChainParams
{
  double vmax = 0.8;
  double wmax = 1.0;
  double ax = 0.8;
  double aw = 0.8;
  double goal_tol = 0.1;
  int horizon = 30;
  int samples = 300;
  double lambda = 0.2;
  double sigma_v = 0.25;
  double sigma_w = 0.12;
  double path_weight = 10.0;
  double heading_weight = 5.0;
  double obstacle_weight = 20.0;
  double control_weight = 0.05;
  double speed_weight = 2.0;
  double angular_weight = 2.0;
  double goal_weight = 15.0;
  double clearance_ref = 0.35;
  double twirl_weight = 0.1;
  // 节点外层
  bool clearance_limit = true;
  bool safety = true;
};

struct Circle {double x, y, r;};
struct Seg {double x0, y0, x1, y1;};

struct World
{
  std::vector<Circle> unmapped;   // 不在地图里的障碍: 只进 scan
  std::vector<Seg> walls;         // 在地图里的墙
};

struct Occ
{
  std::vector<int8_t> c;
  int idx(int x, int y) const { return y * kMapW + x; }
};

Occ buildStaticMap(const World & w)
{
  Occ m;
  m.c.assign(static_cast<size_t>(kMapW) * kMapH, 0);
  for (const auto & s : w.walls) {
    const double len = std::hypot(s.x1 - s.x0, s.y1 - s.y0);
    const int n = std::max(1, static_cast<int>(len / 0.01));
    for (int i = 0; i <= n; ++i) {
      const double t = static_cast<double>(i) / n;
      const int gx = static_cast<int>(std::floor((s.x0 + t * (s.x1 - s.x0) - kMapOx) / kRes));
      const int gy = static_cast<int>(std::floor((s.y0 + t * (s.y1 - s.y0) - kMapOy) / kRes));
      if (gx >= 0 && gy >= 0 && gx < kMapW && gy < kMapH) { m.c[gy * kMapW + gx] = 100; }
    }
  }
  return m;
}

std::vector<std::pair<double, double>> sense(const World & w, double rx, double ry)
{
  std::vector<std::pair<double, double>> pts;
  for (const auto & o : w.unmapped) {
    const double phi = std::atan2(ry - o.y, rx - o.x);
    for (double a = -80.0; a <= 80.0; a += 0.5) {
      const double th = phi + a * M_PI / 180.0;
      pts.emplace_back(o.x + o.r * std::cos(th), o.y + o.r * std::sin(th));
    }
  }
  for (const auto & s : w.walls) {
    const double len = std::hypot(s.x1 - s.x0, s.y1 - s.y0);
    const int n = std::max(1, static_cast<int>(len / 0.02));
    for (int i = 0; i <= n; ++i) {
      const double t = static_cast<double>(i) / n;
      const double x = s.x0 + t * (s.x1 - s.x0);
      const double y = s.y0 + t * (s.y1 - s.y0);
      if (std::hypot(x - rx, y - ry) <= 12.0) { pts.emplace_back(x, y); }
    }
  }
  return pts;
}

std::vector<uint8_t> scanCells(const std::vector<std::pair<double, double>> & pts)
{
  std::vector<uint8_t> sc(static_cast<size_t>(kMapW) * kMapH, 0);
  for (const auto & p : pts) {
    const int lx = static_cast<int>((p.first - kMapOx) / kRes);
    const int ly = static_cast<int>((p.second - kMapOy) / kRes);
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int mx = lx + dx;
        const int my = ly + dy;
        if (mx < 0 || my < 0 || mx >= kMapW || my >= kMapH) { continue; }
        sc[static_cast<size_t>(my) * kMapW + mx] = 1;
      }
    }
  }
  return sc;
}

// 节点 updateCostmap(): 0.3m 播种, 连通域按 0.5m 分块, 每块一个圆
core::ObstacleArray clusterObstacles(
  const Occ & map, const std::vector<uint8_t> & sc, double rx, double ry)
{
  core::ObstacleArray obstacles;
  const int win_half = static_cast<int>(std::ceil(3.0 / kRes));
  const int cx = static_cast<int>((rx - kMapOx) / kRes);
  const int cy = static_cast<int>((ry - kMapOy) / kRes);
  std::vector<uint8_t> visited(static_cast<size_t>(kMapW) * kMapH, 0);
  const int step = std::max(1, static_cast<int>(0.3 / kRes));
  const int x0 = std::max(0, cx - win_half), x1 = std::min(kMapW - 1, cx + win_half);
  const int y0 = std::max(0, cy - win_half), y1 = std::min(kMapH - 1, cy + win_half);
  auto isObs = [&](int mx, int my) -> bool {
    if (mx < x0 || mx > x1 || my < y0 || my > y1) { return false; }
    if (map.c[my * kMapW + mx] >= 100) { return true; }
    return sc[static_cast<size_t>(my) * kMapW + mx] == 1;
  };
  const int block_cells = std::max(1, static_cast<int>(std::lround(0.5 / kRes)));
  struct Acc {int x0 = 1 << 30, x1 = -1, y0 = 1 << 30, y1 = -1;};
  for (int dy = -win_half; dy <= win_half; dy += step) {
    for (int dx = -win_half; dx <= win_half; dx += step) {
      const int mx = cx + dx;
      const int my = cy + dy;
      if (mx < 0 || my < 0 || mx >= kMapW || my >= kMapH) { continue; }
      if (visited[static_cast<size_t>(my) * kMapW + mx]) { continue; }
      if (!isObs(mx, my)) { continue; }
      std::queue<std::pair<int, int>> q;
      q.push({mx, my});
      visited[static_cast<size_t>(my) * kMapW + mx] = 1;
      std::map<std::pair<int, int>, Acc> blocks;
      while (!q.empty()) {
        const auto c = q.front();
        q.pop();
        Acc & acc = blocks[{c.first / block_cells, c.second / block_cells}];
        acc.x0 = std::min(acc.x0, c.first); acc.x1 = std::max(acc.x1, c.first);
        acc.y0 = std::min(acc.y0, c.second); acc.y1 = std::max(acc.y1, c.second);
        const int nx4[4] = {c.first - 1, c.first + 1, c.first, c.first};
        const int ny4[4] = {c.second, c.second, c.second - 1, c.second + 1};
        for (int i = 0; i < 4; ++i) {
          const int nx = nx4[i];
          const int ny = ny4[i];
          if (nx < x0 || nx > x1 || ny < y0 || ny > y1) { continue; }
          if (visited[static_cast<size_t>(ny) * kMapW + nx]) { continue; }
          if (isObs(nx, ny)) {
            visited[static_cast<size_t>(ny) * kMapW + nx] = 1;
            q.push({nx, ny});
          }
        }
      }
      for (const auto & kv : blocks) {
        const Acc & b = kv.second;
        core::Obstacle obs;
        obs.x = kMapOx + (0.5 * (b.x0 + b.x1) + 0.5) * kRes;
        obs.y = kMapOy + (0.5 * (b.y0 + b.y1) + 0.5) * kRes;
        obs.radius = 0.5 * std::hypot((b.x1 - b.x0 + 1) * kRes, (b.y1 - b.y0 + 1) * kRes);
        obstacles.push_back(obs);
      }
    }
  }
  return obstacles;
}

// publishLocalCostmap(): footprint-aware 模式下控制器拿到的是未膨胀的 raw 图
CostmapGrid buildLocalRaw(
  const Occ & map, const std::vector<std::pair<double, double>> & pts, double rx, double ry)
{
  const int win_half = static_cast<int>(std::ceil(3.0 / kRes));
  const int lw = win_half * 2 + 1;
  const int cx = static_cast<int>((rx - kMapOx) / kRes);
  const int cy = static_cast<int>((ry - kMapOy) / kRes);
  CostmapGrid g;
  g.info.width = lw;
  g.info.height = lw;
  g.info.resolution = kRes;
  g.info.origin.position.x = kMapOx + (cx - win_half) * kRes;
  g.info.origin.position.y = kMapOy + (cy - win_half) * kRes;
  g.data.assign(static_cast<size_t>(lw) * lw, 0);
  for (int y = 0; y < lw; ++y) {
    for (int x = 0; x < lw; ++x) {
      const int mx = cx - win_half + x;
      const int my = cy - win_half + y;
      if (mx < 0 || my < 0 || mx >= kMapW || my >= kMapH) { g.data[y * lw + x] = 100; continue; }
      if (map.c[my * kMapW + mx] >= 100) { g.data[y * lw + x] = 100; }
    }
  }
  for (const auto & p : pts) {
    const int gx = static_cast<int>(std::floor((p.first - g.info.origin.position.x) / kRes));
    const int gy = static_cast<int>(std::floor((p.second - g.info.origin.position.y) / kRes));
    if (gx < 0 || gy < 0 || gx >= lw || gy >= lw) { continue; }
    g.data[gy * lw + gx] = 100;
  }
  const int cc = std::max(1, static_cast<int>(std::ceil(0.2 / kRes)));
  for (int dy = -cc; dy <= cc; ++dy) {
    for (int dx = -cc; dx <= cc; ++dx) {
      if (dx * dx + dy * dy > cc * cc) { continue; }
      g.data[(win_half + dy) * lw + (win_half + dx)] = 0;
    }
  }
  return g;
}

// 节点 applySpeedProfile(): 同一个 jerk 后端
TimedTrajectory applySpeedProfile(Path & path, double vmax, double start_speed = 0.0)
{
  core::SpeedProfileLimits limits;
  limits.start_speed = start_speed;
  limits.max_v = std::max(0.05, vmax);
  limits.max_accel = 0.8;
  limits.max_decel = 0.6;
  limits.max_jerk = 2.0;
  limits.max_lat_accel = 1.0;
  limits.max_w = 1.0;
  limits.curvature_window_m = 0.25;
  const core::SpeedProfileResult prof = core::computeSpeedProfile(path, limits);
  TimedTrajectory traj;
  if (!prof.valid || prof.points.size() != path.points.size()) { return traj; }
  traj.points.resize(path.points.size());
  for (size_t i = 0; i < path.points.size(); ++i) {
    core::TimedPoint & tp = traj.points[i];
    tp.pose = path.points[i].pose;
    tp.s = prof.points[i].s;
    tp.t = prof.points[i].t;
    tp.v = prof.points[i].v;
    tp.w = prof.points[i].w;
    const double orig = path.points[i].velocity_x;
    if (std::fabs(orig) < 1e-6) {
      path.points[i].velocity_x = 0.0;
      tp.v = 0.0;
      tp.w = 0.0;
      continue;
    }
    const double sign = orig > 0.0 ? 1.0 : -1.0;
    const double v = std::fabs(prof.points[i].v);
    path.points[i].velocity_x = sign * v;
    tp.v = sign * v;
    tp.w = v * prof.points[i].kappa;
  }
  traj.duration = prof.duration;
  traj.valid = true;
  return traj;
}

Path pathFromCurvature(const std::vector<std::pair<double, double>> & segs, double vmax)
{
  Path path;
  double x = 0.0, y = 0.0, th = 0.0;
  const double ds = 0.02;
  core::PathPoint p0(Pose2D(0.0, 0.0, 0.0));
  p0.velocity_x = vmax;
  path.points.push_back(p0);
  for (const auto & s : segs) {
    const int n = std::max(1, static_cast<int>(std::ceil(s.first / ds)));
    for (int i = 0; i < n; ++i) {
      th += s.second * ds;
      x += ds * std::cos(th);
      y += ds * std::sin(th);
      core::PathPoint pp(Pose2D(x, y, th));
      pp.velocity_x = vmax;
      path.points.push_back(pp);
    }
  }
  return path;
}

double crossTrack(const Path & path, double x, double y)
{
  double best = 1e9;
  for (size_t i = 1; i < path.points.size(); ++i) {
    const auto & a = path.points[i - 1].pose;
    const auto & b = path.points[i].pose;
    const double ex = b.x - a.x, ey = b.y - a.y;
    const double l2 = ex * ex + ey * ey;
    if (l2 < 1e-12) { continue; }
    double t = ((x - a.x) * ex + (y - a.y) * ey) / l2;
    t = std::max(0.0, std::min(1.0, t));
    best = std::min(best, std::hypot(x - (a.x + t * ex), y - (a.y + t * ey)));
  }
  return best;
}

// footprint 到最近激光点的距离 (点在多边形内为 0)
double footprintGap(const Pose2D & pose, const std::vector<std::pair<double, double>> & pts)
{
  double best = 1e9;
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  for (const auto & p : pts) {
    const double dx = p.first - pose.x, dy = p.second - pose.y;
    const double bx = c * dx + s * dy, by = -s * dx + c * dy;
    double dmin = 1e9;
    bool inside = true;
    const size_t n = kFootprint.size();
    for (size_t i = 0; i < n; ++i) {
      const auto & a = kFootprint[i];
      const auto & b = kFootprint[(i + 1) % n];
      const double ex = b.first - a.first, ey = b.second - a.second;
      const double px = bx - a.first, py = by - a.second;
      if (ex * py - ey * px < 0.0) { inside = false; }
      const double t = std::max(0.0, std::min(1.0, (px * ex + py * ey) / (ex * ex + ey * ey)));
      dmin = std::min(dmin, std::hypot(px - t * ex, py - t * ey));
    }
    best = std::min(best, inside ? 0.0 : dmin);
  }
  return best;
}

struct Metrics
{
  bool reached = false;
  double t = 0.0;
  double cross_rms = 0.0;
  int cross_n = 0;
  double cross_max = 0.0;
  double max_abs_y = 0.0;
  double min_gap = 1e9;
  double max_dw = 0.0;
  double sum_dw = 0.0;
  int n_dw = 0;
  int stop_ticks = 0;
  int clear_ticks = 0;
  double min_ess = 1e9;     // 接近障碍期间的最小有效样本数
  double final_x = 0.0, final_y = 0.0;
};

std::string makePath(const std::string & scen, Path & path, World & w, double vmax)
{
  if (scen == "turn") {
    path = pathFromCurvature({{3.0, 0.0}, {1.5708, 1.0}, {2.5, 0.0}}, vmax);
  } else if (scen == "turn_right") {
    path = pathFromCurvature({{3.0, 0.0}, {1.5708, -1.0}, {2.5, 0.0}}, vmax);
  } else if (scen == "reverse_curve") {
    // 倒车弯道: 车头朝路径切线反方向, 车沿路径方向后退.
    path = pathFromCurvature({{2.0, 0.0}, {1.5708, 1.0}, {1.5, 0.0}}, vmax);
    for (auto & pp : path.points) { pp.velocity_x = -vmax; }
  } else if (scen == "corner") {
    // 直角折线 (比车的最小转弯半径还急): 控制器跟不上, 进度索引会落后.
    for (double x = 0.0; x <= 3.0 + 1e-9; x += 0.05) {
      core::PathPoint pp(Pose2D(x, 0.0, 0.0));
      pp.velocity_x = vmax;
      path.points.push_back(pp);
    }
    for (double y = 0.05; y <= 3.0 + 1e-9; y += 0.05) {
      core::PathPoint pp(Pose2D(3.0, y, M_PI / 2));
      pp.velocity_x = vmax;
      path.points.push_back(pp);
    }
  } else if (scen == "scurve") {
    path = pathFromCurvature({{2.0, 0.0}, {1.5708, -1.0 / 1.5}, {3.1416, 1.0 / 1.5},
      {1.5708, -1.0 / 1.5}, {2.0, 0.0}}, vmax);
  } else {
    for (double x = 0.0; x <= 8.0 + 1e-9; x += 0.05) {
      core::PathPoint pp(Pose2D(x, 0.0, 0.0));
      pp.velocity_x = vmax;
      path.points.push_back(pp);
    }
  }
  if (scen == "obstacle" || scen == "obstacle_off") {
    w.unmapped.push_back({4.0, scen == "obstacle_off" ? 0.05 : 0.0, 0.35});
  } else if (scen == "obstacle_pair") {
    w.unmapped.push_back({3.0, 0.30, 0.25});
    w.unmapped.push_back({5.5, -0.30, 0.25});
  } else if (scen == "corridor") {
    w.walls.push_back({-1.0, 0.9, 9.0, 0.9});
    w.walls.push_back({-1.0, -0.9, 9.0, -0.9});
  } else if (scen == "corridor_obs") {
    w.walls.push_back({-1.0, 0.9, 9.0, 0.9});
    w.walls.push_back({-1.0, -0.9, 9.0, -0.9});
    w.unmapped.push_back({4.0, 0.45, 0.20});
  } else if (scen == "door") {
    // 0.8m 门洞 (车宽 0.676, 每侧余量 6cm). 墙线放在栅格边界上, 使自由格
    // 正好是 y∈[-0.40,0.40): 下墙放在 -0.45 (它所在的格是 [-0.45,-0.40)).
    w.walls.push_back({4.0, 0.40, 4.0, 8.0});
    w.walls.push_back({4.0, -8.0, 4.0, -0.45});
  }
  return scen;
}

ControllerConfig chainConfig(const ChainParams & p)
{
  ControllerConfig cfg;
  cfg.straight_tracking = true;
  cfg.resume_replan_speed = true;
  cfg.max_linear_velocity = p.vmax;
  cfg.max_angular_velocity = p.wmax;
  cfg.max_accel_x = p.ax;
  cfg.max_accel_theta = p.aw;
  cfg.xy_goal_tolerance = p.goal_tol;
  cfg.control_dt = kDt;
  cfg.mppi_horizon = p.horizon;
  cfg.mppi_samples = p.samples;
  cfg.mppi_dt = kDt;
  cfg.mppi_lambda = p.lambda;
  cfg.mppi_sigma_v = p.sigma_v;
  cfg.mppi_sigma_w = p.sigma_w;
  cfg.mppi_path_weight = p.path_weight;
  cfg.mppi_heading_weight = p.heading_weight;
  cfg.mppi_obstacle_weight = p.obstacle_weight;
  cfg.mppi_control_weight = p.control_weight;
  cfg.mppi_speed_weight = p.speed_weight;
  cfg.mppi_goal_weight = p.goal_weight;
  cfg.mppi_angular_weight = p.angular_weight;
  cfg.mppi_clearance_ref = p.clearance_ref;
  cfg.mppi_twirl_weight = p.twirl_weight;
  cfg.footprint = kFootprint;
  cfg.footprint_sample_spacing = 0.05;
  cfg.path_resample_step = 0.08;
  cfg.allow_reverse = false;
  cfg.kinematics.max_velocity_x = p.vmax;
  cfg.kinematics.max_velocity_theta = p.wmax;
  return cfg;
}

// 生产链路闭环
Metrics runChain(const ChainParams & p, const std::string & scen, double t_max = 30.0,
                 bool with_traj = true, double start_theta = 0.0)
{
  Path path;
  World w;
  makePath(scen, path, w, p.vmax);
  const auto cfg = chainConfig(p);
  MppiController ctl;
  EXPECT_TRUE(ctl.initialize(cfg));
  ctl.setVelocityLimit(p.vmax, p.wmax);
  const TimedTrajectory traj = applySpeedProfile(path, p.vmax);
  ctl.setPath(path);
  if (with_traj && traj.valid) { ctl.setTrajectory(traj); }

  core::VelocityShaper shaper;
  core::VelocityShaperConfig sc;
  sc.max_v = p.vmax; sc.max_w = p.wmax;
  sc.max_acc_v = p.ax; sc.max_acc_w = p.aw;
  shaper.configure(sc);

  core::SafetyMonitor monitor;
  core::SafetyMonitorConfig mc;
  mc.enabled = p.safety;
  mc.body_polygon = {{-0.282, -0.358}, {0.664, -0.358}, {0.664, 0.358}, {-0.282, 0.358}};
  mc.stop_polygon = {{-0.37, -0.45}, {0.67, -0.45}, {0.67, 0.45}, {-0.37, 0.45}};
  mc.stop_polygon_backward = {{-0.75, -0.45}, {-0.35, -0.45}, {-0.35, 0.45}, {-0.75, 0.45}};
  mc.stop_polygon_rotation = {{-0.50, -0.55}, {0.80, -0.55}, {0.80, 0.55}, {-0.50, 0.55}};
  mc.stop_max_points = 0;
  mc.slowdown_polygon = {{-0.55, -0.63}, {0.85, -0.63}, {0.85, 0.63}, {-0.55, 0.63}};
  mc.slowdown_max_points = 6;
  mc.slowdown_ratio = 0.5;
  mc.approach_enabled = true;
  mc.time_before_collision = 2.0;
  mc.simulation_time_step = 0.1;
  mc.footprint = kFootprint;
  mc.stop_radius_rotation = 0.727 + 0.03;
  mc.stop_trigger_frames = 1; mc.stop_release_frames = 3;
  mc.slowdown_trigger_frames = 2; mc.slowdown_release_frames = 3;
  mc.dynamic_geometry = true;
  mc.brake_decel = 1.0; mc.reaction_time = 0.2;
  mc.stop_margin = 0.15; mc.side_margin = 0.12; mc.turn_margin = 0.05;
  mc.scale_slew_rate = 1.0; mc.scale_dt = 0.1;
  monitor.configure(mc);

  const Occ map = buildStaticMap(w);
  Pose2D pose(0.0, 0.0, start_theta);
  VelocityCommand published(0.0, 0.0, 0.0);
  double safety_speed_scale = 1.0;
  Metrics m;
  double prev_w = 0.0;
  const int max_ticks = static_cast<int>(t_max / kDt);
  int still = 0;
  double last_check_x = 0.0, last_check_y = 0.0;

  for (int tick = 0; tick < max_ticks; ++tick) {
    const auto pts = sense(w, pose.x, pose.y);
    ctl.setLocalCostmap(buildLocalRaw(map, pts, pose.x, pose.y));
    ctl.setObstacles(clusterObstacles(map, scanCells(pts), pose.x, pose.y));

    // 节点把"上一拍实际下发的指令"作为当前速度交给控制器 (里程计滞后/被限速时
    // 控制器仍按真实状态采样).
    ctl.setVelocityLimit(std::max(0.05, p.vmax * safety_speed_scale), p.wmax);
    VelocityCommand cmd = shaper.shape(ctl.computeVelocityCommand(pose, published), kDt);

    // applyClearanceSpeedLimit (前进方向; 倒车由安全层的后退区负责)
    if (p.clearance_limit && cmd.linear_x > 1e-3 && !pts.empty()) {
      const double c = std::cos(pose.theta), s = std::sin(pose.theta);
      double dmin = 1e9;
      for (const auto & q : pts) {
        const double dx = q.first - pose.x, dy = q.second - pose.y;
        const double bx = dx * c + dy * s, by = -dx * s + dy * c;
        if (bx < 0.0 || std::fabs(by) > 0.338 + 0.02) { continue; }
        const double ox = std::max(0.0, bx - 0.644);
        if (ox <= 1e-6) { continue; }
        dmin = std::min(dmin, ox);
      }
      if (dmin <= 2.9) {
        const double clear = std::max(0.0, dmin - 0.18);
        double vcap = std::sqrt(std::max(0.0, 2.0 * 1.0 * clear));
        vcap = clear > 0.05 ? std::max(0.06, vcap) : 0.0;
        if (cmd.linear_x > vcap) {
          cmd.linear_x = vcap;
          ++m.clear_ticks;
        }
      }
    }

    const VelocityCommand shaped = cmd;
    VelocityCommand out = shaped;
    if (p.safety && !(std::fabs(shaped.linear_x) < 1e-4 && std::fabs(shaped.angular_z) < 1e-4)) {
      std::vector<std::pair<double, double>> base_pts;
      const double c = std::cos(pose.theta), s = std::sin(pose.theta);
      for (const auto & q : pts) {
        const double dx = q.first - pose.x, dy = q.second - pose.y;
        const double bx = dx * c + dy * s, by = -dx * s + dy * c;
        if (bx * bx + by * by < 0.25 * 0.25) { continue; }
        base_pts.emplace_back(bx, by);
      }
      const core::SafetyResult r = monitor.filter(shaped, base_pts);
      out = r.command;
      if (r.scale <= 1e-3) {
        ++m.stop_ticks;
        shaper.reset();
      } else if (r.scale < 0.999) {
        safety_speed_scale = std::max(0.15, r.scale);
        out = shaped;
        const double vl = p.vmax * safety_speed_scale;
        out.linear_x = std::min(shaped.linear_x, vl);
      } else {
        safety_speed_scale = 1.0;
      }
    }
    shaper.reconcile(out);
    published = out;

    m.t = (tick + 1) * kDt;
    const double ct = crossTrack(path, pose.x, pose.y);
    m.cross_rms += ct * ct; ++m.cross_n;
    m.cross_max = std::max(m.cross_max, ct);
    m.max_abs_y = std::max(m.max_abs_y, std::fabs(pose.y));
    if (!pts.empty()) { m.min_gap = std::min(m.min_gap, footprintGap(pose, pts)); }
    if (tick > 0) {
      const double dw = std::fabs(out.angular_z - prev_w);
      m.sum_dw += dw; ++m.n_dw;
      m.max_dw = std::max(m.max_dw, dw);
    }
    prev_w = out.angular_z;
    if (ctl.lastEffectiveSampleSize() < m.min_ess) { m.min_ess = ctl.lastEffectiveSampleSize(); }

    pose.x += out.linear_x * kDt * std::cos(pose.theta + 0.5 * out.angular_z * kDt);
    pose.y += out.linear_x * kDt * std::sin(pose.theta + 0.5 * out.angular_z * kDt);
    pose.theta = norm(pose.theta + out.angular_z * kDt);
    if (ctl.isGoalReached(pose)) { m.reached = true; break; }
    if (tick % 50 == 49) {
      // 每 5s 检查一次位移: 连续两个窗口都不动 = 卡死
      still = (std::hypot(pose.x - last_check_x, pose.y - last_check_y) < 0.05) ? still + 1 : 0;
      last_check_x = pose.x;
      last_check_y = pose.y;
    }
    if (still >= 2) { break; }
  }
  m.final_x = pose.x;
  m.final_y = pose.y;
  return m;
}

std::string describe(const Metrics & m)
{
  char buf[320];
  std::snprintf(buf, sizeof(buf),
                "reached=%d t=%.1f final=(%.2f,%.2f) crossMax=%.3f max|y|=%.2f "
                "minGap=%.2f stop=%d clear=%d minESS=%.1f",
                m.reached ? 1 : 0, m.t, m.final_x, m.final_y, m.cross_max, m.max_abs_y,
                m.min_gap > 1e8 ? -1.0 : m.min_gap, m.stop_ticks, m.clear_ticks, m.min_ess);
  return std::string(buf);
}

// ---------------- 跟踪 ----------------

TEST(MppiProductionChain, StraightLineIsTracked)
{
  const Metrics m = runChain(ChainParams{}, "straight");
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_LE(m.cross_max, 0.03) << describe(m);
  EXPECT_LE(m.t, 13.0) << describe(m);
}

TEST(MppiProductionChain, NinetyDegreeTurnDoesNotCutCorner)
{
  // 旧实现 0.176m (等效 1.18m 前瞻的 pure pursuit + 噪声), 纯前馈本身 0.132m.
  const Metrics m = runChain(ChainParams{}, "turn");
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_LE(m.cross_max, 0.07) << describe(m);
}

TEST(MppiProductionChain, SCurveIsTracked)
{
  // 旧实现 0.217m.
  const Metrics m = runChain(ChainParams{}, "scurve");
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_LE(m.cross_max, 0.08) << describe(m);
}

// ---------------- 避障 (现场问题: 只停不绕) ----------------

TEST(MppiProductionChain, CenteredObstacleIsPassedWithMargin)
{
  // 旧实现在生产链路下停在障碍前 0.15m 处, 永远不绕.
  const Metrics m = runChain(ChainParams{}, "obstacle");
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_GE(m.min_gap, 0.18) << describe(m);
  EXPECT_LE(m.max_abs_y, 1.05) << describe(m);
}

TEST(MppiProductionChain, OffCenterObstacleIsPassedOnRoomySide)
{
  const Metrics m = runChain(ChainParams{}, "obstacle_off");
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_GE(m.min_gap, 0.18) << describe(m);
  EXPECT_LE(m.max_abs_y, 1.05) << describe(m);
}

TEST(MppiProductionChain, AlternatingObstaclesArePassed)
{
  // 左一个右一个: 选边必须能解除并重新选, 不能锁死在第一侧.
  const Metrics m = runChain(ChainParams{}, "obstacle_pair");
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_GE(m.min_gap, 0.18) << describe(m);
}

TEST(MppiProductionChain, CorridorObstacleIsPassed)
{
  // 旧实现虽然能过, 但最小间隙只有 0.07~0.08m.
  const Metrics m = runChain(ChainParams{}, "corridor_obs");
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_GE(m.min_gap, 0.10) << describe(m);
}

TEST(MppiProductionChain, NarrowDoorIsPassedNotDeferred)
{
  // 0.8m 门洞, 每侧 6cm. 延误项用纯平方时, 窄门前每一拍都选"这一拍先不走",
  // 车停在门前 2.4m 处 (定周期 MPC 的停车陷阱).
  const Metrics m = runChain(ChainParams{}, "door");
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_GE(m.min_gap, 0.02) << describe(m);
}

TEST(MppiProductionChain, SharpCornerDoesNotOverrunGoal)
{
  // 直角折线 (比车最小转弯半径还急): 车跟不上折角, 最近路径点会跑到车后面.
  // 只按"本拍位移 + 1.5 个点"限额推进时, 索引会永久冻结 (候选恒为 0.5m 窗口
  // 末端, 永远超限额), 靠泊不触发, 车从终点旁边一路开过去.
  const Metrics m = runChain(ChainParams{}, "corner", 30.0, /*with_traj=*/false);
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_LE(std::hypot(m.final_x - 3.0, m.final_y - 3.0), 0.35) << describe(m);
}

TEST(MppiProductionChain, RightTurnTracksWithoutTrajectory)
{
  // 没有速度剖面时角速度前馈来自 path 曲率: 曲率取绝对值的话右转会一直往左打.
  const Metrics m = runChain(ChainParams{}, "turn_right", 30.0, /*with_traj=*/false);
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_LE(m.cross_max, 0.12) << describe(m);
}

TEST(MppiProductionChain, ReverseCurveReachesGoal)
{
  // 倒车弯道: 车头朝路径切线反方向. 弧长/探测点用带符号速度时倒车永远不前进,
  // 延误代价恒 0, 车起不了步.
  const Metrics m = runChain(ChainParams{}, "reverse_curve", 40.0, true, M_PI);
  EXPECT_TRUE(m.reached) << describe(m);
  EXPECT_LE(m.cross_max, 0.12) << describe(m);
}

TEST(MppiProductionChain, WeightsStayEffectiveWhileTracking)
{
  // lambda 相对代价量级过小时, 加权平均退化成"取最小代价样本", 输出随采样
  // 噪声左右跳. 正常跟踪时有效样本数不能塌到个位数. (贴近障碍时碰撞项会把
  // 权重集中到少数可行样本上, 那是预期的, 所以这里用无障碍的弯道场景.)
  const Metrics m = runChain(ChainParams{}, "turn");
  EXPECT_GE(m.min_ess, 10.0) << describe(m);
}

// ---------------- 速度反馈 / 重规划进度 ----------------

TEST(MppiController, SamplesFromCommandedVelocityNotFromOwnLastOutput)
{
  // 被安全层/clearance 压停后, 控制器拿到的当前速度是 0: 第一拍线速度必须在
  // 加速度窗口内 (ax*dt), 不能按"上一拍自己想要的 0.4"继续往外冲.
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.8;
  cfg.max_angular_velocity = 1.0;
  cfg.max_accel_x = 0.8;
  cfg.max_accel_theta = 0.8;
  cfg.xy_goal_tolerance = 0.1;
  cfg.mppi_dt = 0.1;
  cfg.mppi_horizon = 30;
  cfg.mppi_samples = 300;
  MppiController c;
  ASSERT_TRUE(c.initialize(cfg));
  Path path;
  for (double x = 0.0; x <= 8.0 + 1e-9; x += 0.05) {
    core::PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.8;
    path.points.push_back(pp);
  }
  c.setPath(path);
  const VelocityCommand moving = c.computeVelocityCommand(Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.4, 0.0, 0.0));
  EXPECT_GT(moving.linear_x, 0.3);
  const VelocityCommand stopped = c.computeVelocityCommand(Pose2D(0.05, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_LE(stopped.linear_x, 0.08 + 1e-6);
  EXPECT_GE(stopped.linear_x, 0.0);
}

TEST(MppiController, ReplanFromCurrentPoseResetsProgressToStart)
{
  // 重规划后的路径从当前位姿开始: 进度必须回到 0 附近. 旧实现按"比例"保留
  // idx (old_idx/old_size * new_size), 路径越走越短时 idx 被一路甩到前方,
  // 参考点离车几米远, 提前进入终点靠泊逻辑.
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.8;
  cfg.max_angular_velocity = 1.0;
  cfg.max_accel_x = 0.8;
  cfg.max_accel_theta = 0.8;
  cfg.xy_goal_tolerance = 0.1;
  cfg.mppi_dt = 0.1;
  cfg.mppi_horizon = 30;
  cfg.mppi_samples = 300;
  MppiController c;
  ASSERT_TRUE(c.initialize(cfg));
  Path full;
  for (double x = 0.0; x <= 8.0 + 1e-9; x += 0.05) {
    core::PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.8;
    full.points.push_back(pp);
  }
  c.setPath(full);
  (void)c.computeVelocityCommand(Pose2D(2.0, 0.0, 0.0), VelocityCommand(0.4, 0.0, 0.0));
  EXPECT_GT(c.getCurrentWaypointIndex(), 15u);
  Path rest;   // 从当前位姿重新规划到同一目标
  for (double x = 2.0; x <= 8.0 + 1e-9; x += 0.05) {
    core::PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.8;
    rest.points.push_back(pp);
  }
  c.setPath(rest);
  EXPECT_LT(c.getCurrentWaypointIndex(), 4u);
}

TEST(MppiController, FullPathReseedKeepsProgress)
{
  // 节点在原地旋转之后会 setPath(current_core_path_) 重新播种同一条路径.
  // 逐点相同、车就在 idx 附近时必须保留进度, 否则 idx 被拉回前段 (旧规则
  // 还可能直接冻结) -> 冲过终点.
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.8;
  cfg.max_angular_velocity = 1.0;
  cfg.max_accel_x = 0.8;
  cfg.max_accel_theta = 0.8;
  cfg.xy_goal_tolerance = 0.1;
  cfg.mppi_dt = 0.1;
  cfg.mppi_horizon = 30;
  cfg.mppi_samples = 300;
  MppiController c;
  ASSERT_TRUE(c.initialize(cfg));
  Path p;
  for (double x = 0.0; x <= 20.0 + 1e-9; x += 0.05) {
    core::PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.8;
    p.points.push_back(pp);
  }
  c.setPath(p);
  // 车在 12m 处 (旋转点): 进度索引逐步追到车的位置
  VelocityCommand cmd(0.6, 0.0, 0.0);
  size_t last_idx = 0;
  for (int i = 0; i < 80; ++i) {
    cmd = c.computeVelocityCommand(Pose2D(12.0, 0.0, 0.0), cmd);
    if (i > 5 && c.getCurrentWaypointIndex() == last_idx) { break; }
    last_idx = c.getCurrentWaypointIndex();
  }
  const size_t idx_before = c.getCurrentWaypointIndex();
  EXPECT_NEAR(static_cast<double>(idx_before), 12.0 / 0.05, 4.0);
  // 原样重新下发同一条路径 (旋转后的 re-seed): 保留进度
  c.setPath(p);
  EXPECT_GE(c.getCurrentWaypointIndex(), idx_before - 2);
  // 同一条路径但车已经回到起点 (新任务重跑): 不能沿用上一次的进度
  (void)c.computeVelocityCommand(Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  c.setPath(p);
  EXPECT_LT(c.getCurrentWaypointIndex(), 10u);
}

TEST(MppiController, NonFinitePoseReturnsZeroWithoutHanging)
{
  // normAngle 用 while 循环时 ±inf 会死循环 (控制线程挂死). 现在 NaN 会
  // 传导到权重, sum_w 非正 -> 输出 0.
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.8;
  cfg.max_angular_velocity = 1.0;
  cfg.max_accel_x = 0.8;
  cfg.max_accel_theta = 0.8;
  cfg.xy_goal_tolerance = 0.1;
  cfg.mppi_dt = 0.1;
  cfg.mppi_horizon = 30;
  cfg.mppi_samples = 300;
  MppiController c;
  ASSERT_TRUE(c.initialize(cfg));
  Path p;
  for (double x = 0.0; x <= 5.0 + 1e-9; x += 0.05) {
    core::PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.8;
    p.points.push_back(pp);
  }
  c.setPath(p);
  const double inf = std::numeric_limits<double>::infinity();
  const VelocityCommand cmd = c.computeVelocityCommand(
    Pose2D(inf, 0.0, inf), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_EQ(cmd.linear_x, 0.0);
  EXPECT_EQ(cmd.angular_z, 0.0);
  // 下一拍用正常位姿还能继续算 (状态没被污染死)
  const VelocityCommand ok = c.computeVelocityCommand(
    Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_GE(ok.linear_x, 0.0);
  EXPECT_TRUE(std::isfinite(ok.linear_x));
}

TEST(MppiController, DockingUsesSameToleranceAsGoalReached)
{
  // 靠泊停车阈值必须与 isGoalReached 同一个容差: 以前靠泊用 max(goal_tol, 0.10),
  // 容差配 0.05 时停在 0.10 处, 永远判不到达.
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.8;
  cfg.max_angular_velocity = 1.0;
  cfg.max_accel_x = 0.8;
  cfg.max_accel_theta = 0.8;
  cfg.xy_goal_tolerance = 0.05;
  cfg.mppi_dt = 0.1;
  cfg.mppi_horizon = 30;
  cfg.mppi_samples = 300;
  MppiController c;
  ASSERT_TRUE(c.initialize(cfg));
  Path p;
  for (double x = 0.0; x <= 2.0 + 1e-9; x += 0.05) {
    core::PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.8;
    p.points.push_back(pp);
  }
  c.setPath(p);
  // 距终点 0.08m (>容差): 还在靠泊行驶, 不能输出 0
  const VelocityCommand approach = c.computeVelocityCommand(
    Pose2D(1.92, 0.0, 0.0), VelocityCommand(0.1, 0.0, 0.0));
  EXPECT_GT(approach.linear_x, 0.0);
  EXPECT_FALSE(c.isGoalReached(Pose2D(1.92, 0.0, 0.0)));
  // 距终点 0.03m (<容差): 停车并判到达
  const VelocityCommand stop = c.computeVelocityCommand(
    Pose2D(1.97, 0.0, 0.0), VelocityCommand(0.05, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(stop.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(stop.angular_z, 0.0);
  EXPECT_TRUE(c.isGoalReached(Pose2D(1.97, 0.0, 0.0)));
}

// 直线巡航阶段叠加定位抖动和两次同向重规划。按最终下发值积分，避免把
// 控制器输出的抖动与速度整形后的车体响应混在一起。
template<class Controller>
void checkCruise(double speed, double offset)
{
  ChainParams p;
  p.vmax = speed;
  Controller ctl;
  ASSERT_TRUE(ctl.initialize(chainConfig(p)));
  core::VelocityShaperConfig sc;
  sc.max_v = speed;
  sc.max_w = p.wmax;
  sc.max_acc_v = p.ax;
  sc.max_acc_w = p.aw;
  sc.max_jerk_v = 4.0;
  sc.max_jerk_w = 8.0;
  core::VelocityShaper shaper;
  shaper.configure(sc);

  Pose2D pose(0, offset, 0);
  VelocityCommand cmd;
  double min_speed = speed, max_w = 0, max_y = 0, variation = 0;
  int count = 0;
  for (int t = 0; t < 300 && (t == 0 || !ctl.isGoalReached(pose)); ++t) {
    if (t == 0 || t == 40 || t == 68) {
      Path path = pathFromCurvature({{8.0 - pose.x, 0.0}}, speed);
      for (auto & pt : path.points) pt.pose.x += pose.x;
      path.points.front().velocity_x = 0.0;  // Hybrid A* 的起点标记
      const auto start = core::prepareStraightReplan(path, pose, cmd);
      if (t > 0) EXPECT_GT(start, 0.9 * speed);
      auto traj = applySpeedProfile(path, speed, start);
      ASSERT_TRUE(traj.valid);
      ctl.setPath(path);
      ctl.setTrajectory(traj);
    }
    Pose2D measured = pose;
    measured.y += 0.010 * std::sin(1.75 * t);
    measured.theta += 0.009 * std::sin(2.178 * t);
    measured.x += 0.008 * std::sin(2.89 * t);
    ctl.setVelocityLimit(speed, p.wmax);
    const auto next = shaper.shape(ctl.computeVelocityCommand(measured, cmd), kDt);
    if (pose.x >= 1.5 && pose.x <= 6.5) {
      ++count;
      min_speed = std::min(min_speed, next.linear_x);
      max_y = std::max(max_y, std::fabs(pose.y));
      max_w = std::max(max_w, std::fabs(next.angular_z));
      variation += std::fabs(next.angular_z - cmd.angular_z);
    }
    cmd = next;
    shaper.reconcile(cmd);
    const double heading = pose.theta + 0.5 * kDt * cmd.angular_z;
    pose.x += kDt * cmd.linear_x * std::cos(heading);
    pose.y += kDt * cmd.linear_x * std::sin(heading);
    pose.theta += kDt * cmd.angular_z;
  }
  EXPECT_TRUE(ctl.isGoalReached(pose));
  ASSERT_GE(count, 60);
  EXPECT_GE(min_speed, 0.95 * speed);
  EXPECT_LT(max_y, 0.012);
  EXPECT_LT(max_w, 0.03);
  EXPECT_LT(variation / count, 0.009);
}

TEST(StraightTracking, CruiseAndReplanWithPoseNoise)
{
  checkCruise<MppiController>(0.8, 0.05);
  checkCruise<controllers::RppController>(0.8, 0.05);
  checkCruise<MppiController>(0.4, 0.0);
  checkCruise<controllers::RppController>(0.4, 0.0);
}

TEST(StraightTracking, RejectsTurnsStopsReversalsAndLargeErrors)
{
  const VelocityCommand v(0.8, 0.0, 0.0);
  auto line = pathFromCurvature({{3.0, 0.0}}, 0.8);
  EXPECT_DOUBLE_EQ(core::straightReplanSpeed(line, {}, v), 0.8);
  auto pivot = line;
  pivot.points.front().velocity_x = 0.0;
  pivot.points[1].pose = pivot.points.front().pose;
  pivot.points[1].pose.theta = 0.5;
  EXPECT_EQ(core::prepareStraightReplan(pivot, {}, v), 0.0);
  EXPECT_EQ(pivot.points.front().velocity_x, 0.0);
  EXPECT_EQ(core::straightReplanSpeed(line, {0.0, 0.0, 0.3}, v), 0.0);
  EXPECT_EQ(core::straightReplanSpeed(line, {0.0, 0.20, 0.0}, v), 0.0);
  EXPECT_EQ(core::straightReplanSpeed(line, {}, {-0.4, 0.0, 0.0}), 0.0);
  EXPECT_EQ(core::straightReplanSpeed(line, {}, {0.5, 0.0, 0.5}), 0.0);
  EXPECT_EQ(core::straightReplanSpeed(pathFromCurvature({{3.0, 1.0}}, 0.8), {}, v), 0.0);
  EXPECT_EQ(core::straightReplanSpeed(pathFromCurvature({{0.4, 0.0}}, 0.8), {}, v), 0.0);
  line.points[10].velocity_x = 0.0;
  EXPECT_EQ(core::straightReplanSpeed(line, {}, v), 0.0);
  line.points[10].velocity_x = -0.8;
  EXPECT_EQ(core::straightReplanSpeed(line, {}, v), 0.0);
}

TEST(StraightTracking, ReplanStillHonorsSpeedAndBrakingLimits)
{
  auto line = pathFromCurvature({{4.0, 0.0}}, 0.8);
  auto traj = applySpeedProfile(line, 0.4, 0.8);
  ASSERT_TRUE(traj.valid);
  EXPECT_DOUBLE_EQ(traj.points.front().v, 0.4);
  EXPECT_EQ(traj.points.back().v, 0.0);
  auto short_path = pathFromCurvature({{0.1, 0.0}}, 0.8);
  traj = applySpeedProfile(short_path, 0.8, 0.8);
  ASSERT_TRUE(traj.valid);
  EXPECT_LE(traj.points.front().v, std::sqrt(2 * 0.6 * 0.1));
  EXPECT_EQ(traj.points.back().v, 0.0);
}

}  // namespace
