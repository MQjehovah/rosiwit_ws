#include "trajectory_parameterizer.hpp"

#include <algorithm>
#include <cmath>

namespace rosiwit_navigation
{
namespace planners
{

namespace
{
double normAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
double absAngle(double a) { return std::fabs(normAngle(a)); }
}  // namespace

core::TimedTrajectory parameterizeTrajectory(const core::Path & path,
                                             const core::TrajectoryLimits & limits)
{
  core::TimedTrajectory traj;
  const size_t n = path.points.size();
  if (n < 2) return traj;
  traj.points.resize(n);

  // 1) 弧长
  double s = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const auto & q = path.points[i];
    if (i > 0) {
      const auto & p = path.points[i - 1].pose;
      s += std::hypot(q.pose.x - p.x, q.pose.y - p.y);
    }
    traj.points[i].pose = q.pose;
    traj.points[i].s = s;
  }

  // 2) 速度上限: 曲率限速 + 角速度上限 + 旋转段 v=0
  //    曲率用弧长窗口 (前后各 0.25m), 不再用相邻 3 点: 2cm 点距时相邻 3 点只有
  //    4cm 基线, 地图栅格/轮廓提取的 3mm 锯齿会把 kappa 放大成尖峰, 速度跟着抖.
  const double kappa_half = 0.15;
  auto curvatureAt = [&](size_t i) -> double {
    size_t a = i, c = i;
    double acc = 0.0;
    while (a > 0 && acc < kappa_half) {
      acc += std::hypot(path.points[a].pose.x - path.points[a - 1].pose.x,
                        path.points[a].pose.y - path.points[a - 1].pose.y);
      --a;
    }
    acc = 0.0;
    while (c + 1 < n && acc < kappa_half) {
      acc += std::hypot(path.points[c + 1].pose.x - path.points[c].pose.x,
                        path.points[c + 1].pose.y - path.points[c].pose.y);
      ++c;
    }
    const auto & pa = path.points[a].pose;
    const auto & pb = path.points[i].pose;
    const auto & pc = path.points[c].pose;
    const double ab = std::hypot(pb.x - pa.x, pb.y - pa.y);
    const double bc = std::hypot(pc.x - pb.x, pc.y - pb.y);
    const double ca = std::hypot(pc.x - pa.x, pc.y - pa.y);
    const double area2 = std::fabs((pb.x - pa.x) * (pc.y - pa.y) -
                                   (pc.x - pa.x) * (pb.y - pa.y));
    if (ab < 1e-6 || bc < 1e-6 || ca < 1e-6 || area2 < 1e-9) { return 0.0; }
    return 2.0 * area2 / (ab * bc * ca);
  };
  std::vector<double> vmax(n, limits.max_v);
  for (size_t i = 0; i < n; ++i) {
    if (std::fabs(path.points[i].velocity_x) < 0.1) { vmax[i] = 0.0; continue; }
    const double kappa = curvatureAt(i);
    const double v_curve = (kappa > 1e-6)
        ? std::sqrt(std::max(0.01, limits.max_lat_accel) / kappa)
        : limits.max_v;
    vmax[i] = std::min(limits.max_v, v_curve);
    // 角速度上限: v <= w_max / kappa (差分驱动转不过来的弯必须先减速)
    if (kappa > 1e-6 && limits.max_w > 0.05) {
      vmax[i] = std::min(vmax[i], limits.max_w / kappa);
    }
  }

  // 3) 双向加速度积分 + cusp 归零
  std::vector<double> v = vmax;
  for (size_t i = 1; i < n; ++i) {
    const double a = path.points[i - 1].velocity_x;
    const double b = path.points[i].velocity_x;
    if (std::fabs(a) > 0.1 && std::fabs(b) > 0.1 && (a > 0.0) != (b > 0.0)) v[i] = 0.0;
  }
  for (size_t i = 1; i < n; ++i) {
    const double ds = traj.points[i].s - traj.points[i - 1].s;
    if (ds < 1e-6) { v[i] = 0.0; continue; }
    const double reach = std::sqrt(v[i - 1] * v[i - 1] + 2.0 * limits.max_accel * ds);
    v[i] = std::min(v[i], reach);
  }
  for (size_t i = n - 1; i-- > 0;) {
    const double ds = traj.points[i + 1].s - traj.points[i].s;
    if (ds < 1e-6) { v[i] = 0.0; continue; }
    const double reach = std::sqrt(v[i + 1] * v[i + 1] + 2.0 * limits.max_accel * ds);
    v[i] = std::min(v[i], reach);
  }
  v[n - 1] = 0.0;

  // 3b) 速度剖面平滑: 3 点平均 + 前/后向加速度重夹.
  //     不加这一步时, 弯道前后的 "减速->加速" 是折线, 加速度符号在一点上瞬变,
  //     即使末端 jerk 限制也会感觉"顿一下". 平滑后再夹一遍保证制动距离.
  for (int pass = 0; pass < 2; ++pass) {
    std::vector<double> vs = v;
    for (size_t i = 1; i + 1 < n; ++i) {
      v[i] = 0.25 * vs[i - 1] + 0.5 * vs[i] + 0.25 * vs[i + 1];
    }
    for (size_t i = 1; i < n; ++i) {
      const double ds = traj.points[i].s - traj.points[i - 1].s;
      if (ds < 1e-6) { v[i] = 0.0; continue; }
      const double reach = std::sqrt(v[i - 1] * v[i - 1] + 2.0 * limits.max_accel * ds);
      v[i] = std::min(v[i], reach);
    }
    for (size_t i = n - 1; i-- > 0;) {
      const double ds = traj.points[i + 1].s - traj.points[i].s;
      if (ds < 1e-6) { v[i] = 0.0; continue; }
      const double reach = std::sqrt(v[i + 1] * v[i + 1] + 2.0 * limits.max_accel * ds);
      v[i] = std::min(v[i], reach);
    }
  }
  v[n - 1] = 0.0;

  // 4) 时间 + 参考速度/角速度
  double t = 0.0;
  for (size_t i = 0; i < n; ++i) {
    auto & pt = traj.points[i];
    if (i > 0) {
      const double ds = pt.s - traj.points[i - 1].s;
      const double dtheta = absAngle(pt.pose.theta - traj.points[i - 1].pose.theta);
      if (ds > 1e-6) {
        const double v_avg = std::max(0.02, 0.5 * (v[i] + v[i - 1]));
        t += ds / v_avg;
      } else if (dtheta > 1e-4) {
        const double w = std::max(0.05, std::min(limits.max_w,
            std::sqrt(std::max(0.01, 2.0 * limits.max_alpha * dtheta))));
        t += dtheta / w;
      }
    }
    pt.t = t;
    const double vx = path.points[i].velocity_x;
    pt.v = (std::fabs(vx) < 0.1) ? 0.0 : ((vx < 0.0 ? -1.0 : 1.0) * v[i]);
    if (i > 0) {
      const double dtheta = normAngle(pt.pose.theta - traj.points[i - 1].pose.theta);
      const double dt = pt.t - traj.points[i - 1].t;
      pt.w = (dt > 1e-6)
          ? std::max(-limits.max_w, std::min(limits.max_w, dtheta / dt)) : 0.0;
    }
  }
  traj.duration = traj.points.back().t;
  traj.valid = traj.duration > 1e-6;
  return traj;
}

}  // namespace planners
}  // namespace rosiwit_navigation
