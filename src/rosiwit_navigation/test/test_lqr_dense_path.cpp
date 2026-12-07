// test_lqr_dense_path.cpp — LQR 在稠密清洁路径上的贴线/收敛回归.
//
// 背景 (2026-12-07 14003AO3): 现场路径点距 2cm, 地图栅格留下的横向小锯齿
// (~3mm) 会被旧版 ±4 点曲率窗口放大成角速度噪声, 表现为车身左右摆.
// 本用例用合成路径 (2cm / 5cm 两种点距) 跑闭环, 断言:
//   * 有初始横向/航向偏差时能收敛, 不发散;
//   * 稳态横向误差小, 且与点距无关 (弧长窗口);
//   * 航向误差收敛到小量.
#include <cmath>
#include <gtest/gtest.h>
#include <vector>

#include "lqr_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

using namespace rosiwit_navigation;

namespace {

core::Pose2D makePose(double x, double y, double theta = 0.0)
{
  core::Pose2D p;
  p.x = x;
  p.y = y;
  p.theta = theta;
  return p;
}

// 12m 直线 (+ x) -> 90° 圆弧 (r=1.2) -> 4m 直线 (+ y)
std::vector<core::Pose2D> buildPath(double step, bool wiggle)
{
  std::vector<core::Pose2D> pts;
  for (double x = 0.0; x < 12.0; x += step) {
    const double y = wiggle
      ? 0.003 * std::sin(x / 0.043) + 0.002 * std::sin(x / 0.11 + 1.3)
      : 0.0;
    pts.push_back(makePose(x, y));
  }
  const double cx = 12.0, cy = 1.2, r = 1.2;
  for (double a = -M_PI / 2; a < 0.0; a += step / r) {
    pts.push_back(makePose(cx + r * std::cos(a), cy + r * std::sin(a)));
  }
  const double x0 = pts.back().x;
  for (double y = pts.back().y; y < 1.2 + 4.0; y += step) {
    pts.push_back(makePose(x0, y));
  }
  for (size_t i = 1; i + 1 < pts.size(); ++i) {
    pts[i].theta = std::atan2(pts[i + 1].y - pts[i - 1].y,
                              pts[i + 1].x - pts[i - 1].x);
  }
  if (pts.size() >= 2) {
    pts.front().theta = std::atan2(pts[1].y - pts[0].y, pts[1].x - pts[0].x);
    pts.back().theta = pts[pts.size() - 2].theta;
  }
  return pts;
}

struct SimResult {
  double duration = 0.0;
  double steady_lat_max = 0.0;      // t>6s, 直线段 |横向误差| 最大值
  double steady_heading_max_deg = 0.0;
  bool completed = false;
};

// 以 0.5 m/s 跟这条路径; 起始横向 15cm / 航向 5° 偏差.
SimResult runSim(const std::vector<core::Pose2D> & pts)
{
  core::ControllerConfig cfg;
  cfg.max_linear_velocity = 0.5;
  cfg.max_angular_velocity = 0.5;
  cfg.max_accel_x = 0.3;
  cfg.max_accel_theta = 0.4;
  cfg.xy_goal_tolerance = 0.1;
  cfg.lookahead_time = 1.5;
  cfg.min_lookahead_distance = 0.3;
  cfg.max_lookahead_distance = 0.9;
  cfg.control_dt = 0.1;

  controllers::LqrController ctl;
  EXPECT_TRUE(ctl.initialize(cfg));
  core::Path path;
  for (const auto & p : pts) {
    core::PathPoint pp;
    pp.pose = p;
    pp.velocity_x = cfg.max_linear_velocity;
    path.points.push_back(pp);
  }
  ctl.setPath(path);

  const double dt = 0.1;
  core::Pose2D pose = pts.front();
  {
    const double yaw0 = std::atan2(pts[1].y - pts[0].y, pts[1].x - pts[0].x);
    pose.x += -std::sin(yaw0) * 0.15;
    pose.y += std::cos(yaw0) * 0.15;
    pose.theta = yaw0 + 0.09;   // 5°
  }
  core::VelocityCommand cmd(0.0, 0.0, 0.0);
  double t = 0.0;
  SimResult out;
  // 参考: 只用前 12m 直线做稳态判定
  for (int k = 0; k < 2000; ++k) {
    cmd = ctl.computeVelocityCommand(pose, cmd);
    pose.x += cmd.linear_x * dt * std::cos(pose.theta + 0.5 * cmd.angular_z * dt);
    pose.y += cmd.linear_x * dt * std::sin(pose.theta + 0.5 * cmd.angular_z * dt);
    pose.theta += cmd.angular_z * dt;
    while (pose.theta > M_PI) pose.theta -= 2.0 * M_PI;
    while (pose.theta < -M_PI) pose.theta += 2.0 * M_PI;
    t += dt;

    if (t > 6.0 && pose.x < 10.0) {
      // 直线段: 横向误差 = y (参考 y≈0), 航向误差 = theta - 0
      out.steady_lat_max = std::max(out.steady_lat_max, std::fabs(pose.y));
      out.steady_heading_max_deg = std::max(
        out.steady_heading_max_deg, std::fabs(pose.theta) * 180.0 / M_PI);
    }
    if (ctl.isGoalReached(pose)) { out.completed = true; break; }
  }
  out.duration = t;
  return out;
}

}  // namespace

TEST(LqrDensePath, ConvergesFromOffsetOnCleanPath)
{
  const SimResult r = runSim(buildPath(0.02, false));
  EXPECT_TRUE(r.completed);
  EXPECT_LT(r.duration, 120.0);
  EXPECT_LT(r.steady_lat_max, 0.02)
      << "clean dense path: steady lateral error too large";
  EXPECT_LT(r.steady_heading_max_deg, 4.0)
      << "clean dense path: heading did not settle";
}

TEST(LqrDensePath, TracksJaggedPathWithoutWeaving)
{
  const SimResult r = runSim(buildPath(0.02, true));
  EXPECT_TRUE(r.completed);
  // 3mm 路径锯齿允许 ≤2cm 的跟随误差; 旧版 ±4 点曲率窗口实测 ~6cm+.
  EXPECT_LT(r.steady_lat_max, 0.02)
      << "jagged 2cm path: lateral error too large (curvature window noisy?)";
}

TEST(LqrDensePath, SpacingIndependent)
{
  // 同一几何, 2cm 与 5cm 点距: 稳态横向误差都应在 1.5cm 内 (弧长窗口).
  const SimResult a = runSim(buildPath(0.02, false));
  const SimResult b = runSim(buildPath(0.05, false));
  EXPECT_TRUE(a.completed);
  EXPECT_TRUE(b.completed);
  EXPECT_LT(a.steady_lat_max, 0.015);
  EXPECT_LT(b.steady_lat_max, 0.015);
}
