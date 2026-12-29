#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "rosiwit_navigation/nav_core/rpp_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace
{
using rosiwit_navigation::controllers::RppController;
using rosiwit_navigation::core::ControllerConfig;
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::PathPoint;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::VelocityCommand;

// 0.75m 门洞场景的几何: 起点 (0,0) 朝 +x, 路径沿 +y 直上 (门在 y≈2.9)。
// 车体 0.66x0.80, 门洞半宽 0.375 -> 车体斜置必须 < 2.3° 才塞得进去。
Path straightPathY(double length, double step = 0.05)
{
  Path p;
  for (double y = 0.0; y <= length + 1e-9; y += step) {
    PathPoint pp(Pose2D(0.0, y, M_PI / 2.0));
    pp.velocity_x = 0.30;
    p.points.push_back(pp);
  }
  return p;
}

std::unique_ptr<RppController> makeController()
{
  ControllerConfig cfg;
  cfg.max_linear_velocity = 0.45;
  cfg.max_angular_velocity = 0.8;
  cfg.max_accel_x = 0.8;
  cfg.max_accel_theta = 0.6;
  cfg.xy_goal_tolerance = 0.10;
  cfg.slow_down_distance = 0.0;
  cfg.min_lookahead_distance = 0.18;
  cfg.max_lookahead_distance = 0.50;
  cfg.lookahead_gain = 0.8;
  cfg.use_velocity_scaled_lookahead_dist = true;
  cfg.lookahead_time = 1.5;
  cfg.path_resample_step = 0.05;
  cfg.use_rotate_to_heading = true;
  cfg.rotate_to_heading_min_angle = 0.785;
  std::unique_ptr<RppController> c(new RppController());
  c->initialize(cfg);
  return c;
}

struct LoopResult {
  std::vector<Pose2D> trace;
  bool reached{false};
  double max_abs_x_after_1m{0.0};   // 走完 1m 之后的横向偏差 (起步瞬态不算)
  double heading_err_at_door{0.0};  // 穿过 y=2.85 时的航向误差 (rad)
  double yaw_deg_at_start{0.0};
};

LoopResult run(const Path & path, const Pose2D & start, double max_time = 60.0)
{
  std::unique_ptr<RppController> c = makeController();
  c->setPath(path);
  LoopResult r;
  Pose2D pose = start;
  const double dt = 0.1;
  bool crossed = false;
  for (double t = 0.0; t < max_time; t += dt) {
    const VelocityCommand cmd = c->computeVelocityCommand(pose, VelocityCommand(0.0, 0.0, 0.0));
    r.trace.push_back(pose);
    pose.x += cmd.linear_x * std::cos(pose.theta) * dt;
    pose.y += cmd.linear_x * std::sin(pose.theta) * dt;
    pose.theta += cmd.angular_z * dt;
    if (!crossed && pose.y > 2.85) {
      crossed = true;
      r.heading_err_at_door = std::fabs(std::atan2(std::sin(pose.theta - M_PI / 2.0),
                                                  std::cos(pose.theta - M_PI / 2.0)));
    }
    if (path.points.size() > 1) {
      const auto & g = path.points.back().pose;
      if (std::hypot(g.x - pose.x, g.y - pose.y) < 0.12) { r.reached = true; break; }
    }
    if (pose.y > 1.0) { r.max_abs_x_after_1m = std::max(r.max_abs_x_after_1m, std::fabs(pose.x)); }
  }
  return r;
}

// 起步必须"先转后走": 航向差 90° 时直接开走会切出 0.2m 的弧, 到门前收不回来
TEST(RppAlignment, RegulationFloorCannotOverrideSpeedLimitOrFinalSlowdown)
{
  auto c = makeController();
  c->setPath(straightPathY(3.));
  for (int i=0; i<10; ++i)
    c->computeVelocityCommand({0.,0.,M_PI/2},{});
  c->setVelocityLimit(.08,.2);
  for (int i=0; i<6; ++i) {
    const auto cmd = c->computeVelocityCommand({0.,0.,M_PI/2},{});
    EXPECT_GT(cmd.linear_x,0.);
    EXPECT_LE(cmd.linear_x,.08);
  }
  c->setVelocityLimit(.45,.8);
  c->setPath(straightPathY(1.));
  for (int i=0; i<8; ++i) {
    const auto cmd = c->computeVelocityCommand({0.,.86,M_PI/2},{});
    EXPECT_GT(cmd.linear_x,0.);
    EXPECT_LT(cmd.linear_x,.2);
  }
}

TEST(RppAlignment, ZeroStartSpeedDoesNotCapWholeSparseSegment)
{
  for (double middle : {0., .45}) {
    auto c = makeController();
    auto path = straightPathY(1.,.5);
    rosiwit_navigation::core::TimedTrajectory traj;
    traj.valid = true;
    traj.points.resize(3);
    for (size_t i=0; i<3; ++i) {
      traj.points[i].v = path.points[i].velocity_x = i==1 ? middle : 0.;
    }
    c->setPath(path);
    c->setTrajectory(traj);
    VelocityCommand cmd{};
    Pose2D p(0.,0.,M_PI/2);
    double peak = 0.;
    for (int i=0; i<60 && !c->isGoalReached(p); ++i) {
      cmd = c->computeVelocityCommand(p,cmd);
      peak = std::max(peak,cmd.linear_x);
      p.y += .1*cmd.linear_x;
    }
    EXPECT_GT(peak,.2);
    EXPECT_TRUE(c->isGoalReached(p));
  }
}

TEST(RppAlignment, SlowProfileIsNotAPivot)
{
  auto c = makeController();
  auto path = straightPathY(1.);
  path.points[0].velocity_x = 0.;
  path.points[1].velocity_x = .04;
  c->setPath(path);
  const auto cmd = c->computeVelocityCommand({0,0,M_PI/2},{});
  EXPECT_GT(cmd.linear_x,0.);
  EXPECT_EQ(c->getCurrentWaypointIndex(),0u);
}

TEST(RppAlignment, ReverseCorrectsTowardPathAtLowSpeed)
{
  auto c = makeController();
  auto path = straightPathY(3.);
  for (auto & p : path.points) {
    p.pose.theta = -M_PI/2;
    p.velocity_x = -.08;
  }
  path.points.front().velocity_x = 0.;
  c->setPath(path);
  // Moving towards +Y with the body facing -Y, from the right of the line.
  const auto cmd = c->computeVelocityCommand({.1,0,-M_PI/2},{});
  EXPECT_LT(cmd.linear_x,0.);
  EXPECT_GT(cmd.angular_z,0.);
}

TEST(RppAlignment, PivotDoesNotSkipOutgoingSegmentOrSpinPastTarget)
{
  auto c = makeController();
  Path path;
  path.points.emplace_back(Pose2D(0,0,0));
  path.points.emplace_back(Pose2D(1,0,0));
  path.points.emplace_back(Pose2D(1,0,M_PI/2));
  path.points.emplace_back(Pose2D(1,1,M_PI/2));
  path.points.back().velocity_x = .3;
  c->setPath(path);
  const auto first = c->computeVelocityCommand({1.,.1,0.},{});
  EXPECT_DOUBLE_EQ(first.linear_x,0.);
  EXPECT_GT(first.angular_z,0.);
  EXPECT_LT(c->computeVelocityCommand({1.,0.,1.7},{}).angular_z,0.);
  c->computeVelocityCommand({1.,0.,M_PI/2},{});
  EXPECT_EQ(c->getCurrentWaypointIndex(),2u);
  EXPECT_GT(c->computeVelocityCommand({1.,0.,M_PI/2},{}).linear_x,0.);
}

TEST(RppAlignment, SparseOutAndBackDoesNotCompleteAtStart)
{
  auto c = makeController();
  Path path;
  path.points.emplace_back(Pose2D(0,0,0));
  path.points.emplace_back(Pose2D(1,0,0));
  path.points.emplace_back(Pose2D(0,0,M_PI));
  c->setPath(path);
  EXPECT_FALSE(c->isGoalReached({0,0,0}));
}

TEST(RppAlignment, RotatesInPlaceBeforeDriving)
{
  std::unique_ptr<RppController> c = makeController();
  c->setPath(straightPathY(3.8));
  const VelocityCommand cmd = c->computeVelocityCommand(Pose2D(0.0, 0.0, 0.0),
                                                        VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_LT(std::fabs(cmd.linear_x), 1e-6) << "起步就往前冲 -> 会切弧";
  EXPECT_GT(std::fabs(cmd.angular_z), 0.3) << "没有原地对准";
}

// 纯跟踪质量: 起步已对准 (朝 +y), 路径沿 +y 直行 3.8m。
// 这是 nav2 RPP 的标准工况: 横向偏差应保持在厘米级, 门前航向误差 < 2.3°。
TEST(RppAlignment, StraightLineTrackingStaysCentered)
{
  const LoopResult r = run(straightPathY(3.8), Pose2D(0.0, 0.0, M_PI / 2.0));
  EXPECT_TRUE(r.reached);
  EXPECT_LT(r.heading_err_at_door, 0.04)
      << "door heading err = " << r.heading_err_at_door * 180.0 / M_PI << " deg";
  EXPECT_LT(r.max_abs_x_after_1m, 0.03) << "lateral excursion = " << r.max_abs_x_after_1m;
}

// 起步朝 +x (需转 90°): 用 nav2 rotation_shim 的语义先原地转 (航向差 > 0.785)。
// 起步瞬态允许有横向摆动 (真实 nav2 也是这样, 由代价/碰撞调速兜住),
// 但**穿过门平面时必须已经对准** (< 2.3°), 否则 0.66m 车体塞不进 0.75m 门。
TEST(RppAlignment, MisalignedStartCrossesDoorAligned)
{
  const LoopResult r = run(straightPathY(3.8), Pose2D(0.0, 0.0, 0.0));
  EXPECT_TRUE(r.reached);
  EXPECT_LT(r.heading_err_at_door, 0.04)
      << "door heading err = " << r.heading_err_at_door * 180.0 / M_PI << " deg";
}

// 起步位置横向偏离路径时，不能按"到前瞻点的视线角"先猛转再反向切回；
// 应按路径切线起步并把前瞻距离随横向偏差外推，避免左右扭。
TEST(RppAlignment, OffPathStartSettlesWithoutSwerve)
{
  Path p;
  for (double x = 0.0; x <= 8.0 + 1e-9; x += 0.05) {
    PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 0.4;
    p.points.push_back(pp);
  }
  std::unique_ptr<RppController> c = makeController();
  c->setPath(p);
  Pose2D pose(0.0, 0.30, 0.0);
  double max_abs_yaw = 0.0;
  int w_sign_changes = 0;
  double last_w = 0.0;
  for (int i = 0; i < 80; ++i) {
    const VelocityCommand cmd = c->computeVelocityCommand(pose, VelocityCommand(0, 0, 0));
    if (i < 25) max_abs_yaw = std::max(max_abs_yaw, std::fabs(pose.theta));
    if (std::fabs(cmd.angular_z) > 0.05) {
      if (last_w * cmd.angular_z < 0.0) ++w_sign_changes;
      last_w = cmd.angular_z;
    }
    const double dt = 0.1;
    const double mid = pose.theta + 0.5 * cmd.angular_z * dt;
    pose.x += cmd.linear_x * dt * std::cos(mid);
    pose.y += cmd.linear_x * dt * std::sin(mid);
    pose.theta += cmd.angular_z * dt;
  }
  EXPECT_LT(max_abs_yaw, 0.75) << "off-path start turns too sharply";
  EXPECT_LE(w_sign_changes, 2) << "left/right wiggle at startup";
  EXPECT_LT(std::fabs(pose.y), 0.05) << "did not settle onto path, y=" << pose.y;
}

// reset() 必须清路径和速度剖面; 否则重规划失败/定位跳变后会继续执行旧路径.
TEST(RppAlignment, ResetClearsPathAndProfile)
{
  auto controller = makeController();
  controller->setPath(straightPathY(2.0));
  controller->reset();
  const VelocityCommand cmd = controller->computeVelocityCommand(
    Pose2D(0.0, 0.0, M_PI / 2.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular_z, 0.0);
  EXPECT_DOUBLE_EQ(controller->getProgress(), 0.0);
}
}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
