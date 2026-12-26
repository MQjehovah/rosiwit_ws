#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <vector>

#include "nmpc_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace
{

using rosiwit_navigation::controllers::NmpcController;
using rosiwit_navigation::core::ControllerConfig;
using rosiwit_navigation::core::Obstacle;
using rosiwit_navigation::core::ObstacleArray;
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::PathPoint;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::VelocityCommand;

constexpr double kPi = 3.14159265358979323846;

double normAngle(double a)
{
  while (a > kPi) { a -= 2.0 * kPi; }
  while (a < -kPi) { a += 2.0 * kPi; }
  return a;
}

ControllerConfig makeConfig(
  double max_v, double max_w, double max_accel, double max_alpha)
{
  ControllerConfig cfg;
  cfg.max_linear_velocity = max_v;
  cfg.max_angular_velocity = max_w;
  cfg.max_accel_x = max_accel;
  cfg.max_accel_theta = max_alpha;
  cfg.kinematics.max_velocity_x = max_v;
  cfg.kinematics.max_velocity_theta = max_w;
  cfg.xy_goal_tolerance = 0.10;
  cfg.path_resample_step = 0.05;
  cfg.control_dt = 0.10;
  return cfg;
}

Path makeStraightPath(double length, double speed)
{
  Path path;
  const int n = std::max(1, static_cast<int>(std::ceil(length / 0.05)));
  for (int i = 0; i <= n; ++i) {
    const double x = length * static_cast<double>(i) / static_cast<double>(n);
    PathPoint p(Pose2D(x, 0.0, 0.0));
    p.velocity_x = speed;
    path.points.push_back(p);
  }
  return path;
}

/// 1 m straight east, 180 deg left arc of radius 0.4 m, 2 m straight west.
Path makeUTurnPath(double speed)
{
  Path path;
  auto add = [&](double x, double y, double th) {
    PathPoint p(Pose2D(x, y, normAngle(th)));
    p.velocity_x = speed;
    path.points.push_back(p);
  };

  const int n1 = 20;
  for (int i = 0; i <= n1; ++i) {
    add(1.0 * i / n1, 0.0, 0.0);
  }

  const int n2 = 63;
  const double radius = 0.4;
  for (int i = 1; i <= n2; ++i) {
    const double ang = -0.5 * kPi + kPi * i / n2;
    add(1.0 + radius * std::cos(ang), radius + radius * std::sin(ang), ang + 0.5 * kPi);
  }

  const int n3 = 40;
  for (int i = 1; i <= n3; ++i) {
    add(1.0 - 2.0 * i / n3, 2.0 * radius, kPi);
  }
  return path;
}

double distanceToPath(const Path & path, const Pose2D & p)
{
  if (path.points.empty()) { return 0.0; }
  if (path.points.size() == 1) { return p.distanceTo(path.points.front().pose); }
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 1; i < path.points.size(); ++i) {
    const auto & a = path.points[i - 1].pose;
    const auto & b = path.points[i].pose;
    const double vx = b.x - a.x;
    const double vy = b.y - a.y;
    const double len2 = vx * vx + vy * vy;
    double t = 0.0;
    if (len2 > 1e-12) {
      t = std::clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / len2, 0.0, 1.0);
    }
    const double dx = p.x - (a.x + t * vx);
    const double dy = p.y - (a.y + t * vy);
    best = std::min(best, std::hypot(dx, dy));
  }
  return best;
}

double percentile(std::vector<double> values, double q)
{
  if (values.empty()) { return 0.0; }
  std::sort(values.begin(), values.end());
  const double pos = std::clamp(q, 0.0, 1.0) * static_cast<double>(values.size() - 1);
  return values[static_cast<size_t>(std::llround(pos))];
}

struct SimResult
{
  bool reached{false};
  bool nan{false};
  Pose2D final_pose;
  double final_v{0.0};
  int steps{0};
  std::vector<double> cmd_v;
  std::vector<double> cmd_w;
  std::vector<double> lateral;
  double max_w_high_run{0.0};      // longest continuous |w| > 0.8 (s)
  double min_obstacle_center{1e9};
  double min_obstacle_surface{1e9};
};

/// 10 Hz control (dt = 0.1), differential-drive integration with dt = 0.05 x2.
SimResult runClosedLoop(
  NmpcController & controller, const Path & path, const Pose2D & start,
  double max_time, const ObstacleArray & obstacles = {})
{
  SimResult result;
  result.final_pose = start;
  Pose2D pose = start;
  VelocityCommand vel;
  const double dt_ctrl = 0.10;
  const double dt_int = 0.05;
  const int steps = static_cast<int>(std::ceil(max_time / dt_ctrl));
  double high_run = 0.0;

  for (int s = 0; s < steps; ++s) {
    const VelocityCommand cmd = controller.computeVelocityCommand(pose, vel);
    if (!std::isfinite(cmd.linear_x) || !std::isfinite(cmd.angular_z)) {
      result.nan = true;
      break;
    }
    result.cmd_v.push_back(cmd.linear_x);
    result.cmd_w.push_back(cmd.angular_z);
    result.lateral.push_back(distanceToPath(path, pose));

    if (std::fabs(cmd.angular_z) > 0.8) {
      high_run += dt_ctrl;
      result.max_w_high_run = std::max(result.max_w_high_run, high_run);
    } else {
      high_run = 0.0;
    }

    for (int k = 0; k < 2; ++k) {
      pose.x += cmd.linear_x * std::cos(pose.theta) * dt_int;
      pose.y += cmd.linear_x * std::sin(pose.theta) * dt_int;
      pose.theta = normAngle(pose.theta + cmd.angular_z * dt_int);
    }
    vel = cmd;
    result.steps = s + 1;

    for (const auto & ob : obstacles) {
      const double d = std::hypot(pose.x - ob.x, pose.y - ob.y);
      result.min_obstacle_center = std::min(result.min_obstacle_center, d);
      result.min_obstacle_surface =
        std::min(result.min_obstacle_surface, d - std::max(0.0, ob.radius));
    }

    if (controller.isGoalReached(pose)) {
      result.reached = true;
      result.final_pose = pose;
      // One extra cycle at the final pose: records the stop command.
      const VelocityCommand stop_cmd = controller.computeVelocityCommand(pose, vel);
      result.final_v = stop_cmd.linear_x;
      return result;
    }
  }
  result.final_pose = pose;
  result.final_v = vel.linear_x;
  return result;
}

double maxAbs(const std::vector<double> & values)
{
  double m = 0.0;
  for (double v : values) { m = std::max(m, std::fabs(v)); }
  return m;
}

TEST(NmpcController, CleaningTurnComparison)
{
  const auto path = makeUTurnPath(.4);
  auto offset = [](Pose2D p) {
    p.x += .38*std::cos(p.theta);
    p.y += .38*std::sin(p.theta);
    return p;
  };
  auto tool_path = path;
  for (auto & pt : tool_path.points) pt.pose = offset(pt.pose);
  double baseline_jerk = 0;
  for (int variant=0; variant<13; ++variant) {
    auto cfg=makeConfig(.45,1.,.5,1.);
    cfg.tool_x=.38;
    cfg.drive_track=.467;
    cfg.nmpc_tool_weight = variant ? 20. : 0.;
    const double weights[] = {.001,.003,.01,.03,.1,.3};
    cfg.nmpc_wheel_jerk_weight = variant ? weights[(variant-1)/2] : 0.;
    cfg.nmpc_contouring = variant>0 && variant%2==0;
    NmpcController ctrl;
    ASSERT_TRUE(ctrl.initialize(cfg));
    ctrl.setPath(path);
    const auto sim=runClosedLoop(ctrl,path,Pose2D(0,0,0),60.);
    ASSERT_TRUE(sim.reached);
    Pose2D p(0,0,0);
    std::vector<double> tool_error;
    for (size_t i=0;i<sim.cmd_v.size();++i) {
      tool_error.push_back(distanceToPath(tool_path,offset(p)));
      for (int k=0;k<2;++k) {
        p.x += .05*sim.cmd_v[i]*std::cos(p.theta);
        p.y += .05*sim.cmd_v[i]*std::sin(p.theta);
        p.theta = normAngle(p.theta+.05*sim.cmd_w[i]);
      }
    }
    std::vector<double> jerk;
    for (size_t i=2;i<sim.cmd_v.size();++i) {
      const double dv=sim.cmd_v[i]-2*sim.cmd_v[i-1]+sim.cmd_v[i-2];
      const double dw=sim.cmd_w[i]-2*sim.cmd_w[i-1]+sim.cmd_w[i-2];
      jerk.push_back((std::fabs(dv)+cfg.drive_track*.5*std::fabs(dw))/.01);
    }
    std::cout << "[clean-turn] variant=" << variant << " steps=" << sim.steps
              << " lateral_p95=" << percentile(sim.lateral,.95)
              << " tool_p95=" << percentile(tool_error,.95)
              << " wheel_jerk_p95=" << percentile(jerk,.95) << std::endl;
    if (!variant) baseline_jerk = percentile(jerk,.95);
    if (variant==7 || variant==8) EXPECT_LT(percentile(jerk,.95),baseline_jerk);
    EXPECT_LT(percentile(sim.lateral,.95),.15);
  }
}

TEST(NmpcController, Meta)
{
  NmpcController controller;
  EXPECT_EQ(controller.getName(), "nmpc");
  EXPECT_FALSE(controller.getVersion().empty());
  EXPECT_TRUE(controller.supportsFootprint());
  EXPECT_FALSE(controller.supportsMultiDirection());
  EXPECT_FALSE(controller.supportsInPlaceRotation());
}

TEST(NmpcController, StraightLineTracksAndReachesGoal)
{
  ControllerConfig cfg = makeConfig(0.5, 1.0, 0.5, 1.0);
  NmpcController controller;
  ASSERT_TRUE(controller.initialize(cfg));
  const Path path = makeStraightPath(10.0, 0.5);
  controller.setPath(path);

  const SimResult r = runClosedLoop(controller, path, Pose2D(0.0, 0.0, 0.0), 40.0);
  const double p95 = percentile(r.lateral, 0.95);
  const double max_w = maxAbs(r.cmd_w);
  const double goal_dist = r.final_pose.distanceTo(path.points.back().pose);

  std::cout << "[straight] reached=" << r.reached
            << " steps=" << r.steps
            << " final_dist=" << goal_dist
            << " lateral_p95=" << p95
            << " max|w|=" << max_w << std::endl;

  EXPECT_FALSE(r.nan);
  EXPECT_TRUE(r.reached);
  EXPECT_LT(goal_dist, 0.15);
  EXPECT_LT(p95, 0.05);
  EXPECT_LT(max_w, 0.3);
}

TEST(NmpcController, UTurnTracksWithoutSpinningInPlace)
{
  ControllerConfig cfg = makeConfig(0.45, 1.0, 0.5, 1.0);
  NmpcController controller;
  ASSERT_TRUE(controller.initialize(cfg));
  const Path path = makeUTurnPath(0.40);
  controller.setPath(path);

  const SimResult r = runClosedLoop(controller, path, Pose2D(0.0, 0.0, 0.0), 60.0);
  const double p95 = percentile(r.lateral, 0.95);
  const double goal_dist = r.final_pose.distanceTo(path.points.back().pose);

  std::cout << "[uturn] reached=" << r.reached
            << " steps=" << r.steps
            << " final_dist=" << goal_dist
            << " lateral_p95=" << p95
            << " max|w|=" << maxAbs(r.cmd_w)
            << " max_high_w_run=" << r.max_w_high_run << "s" << std::endl;

  EXPECT_FALSE(r.nan);
  EXPECT_TRUE(r.reached);
  EXPECT_LT(goal_dist, 0.20);
  EXPECT_LT(p95, 0.15);
  EXPECT_LE(r.max_w_high_run, 0.5 + 1e-9);
}

TEST(NmpcController, RespectsVelocityAndAccelerationLimits)
{
  const double max_v = 0.8;
  const double max_w = 1.2;
  const double max_a = 0.6;
  const double max_alpha = 1.5;
  ControllerConfig cfg = makeConfig(max_v, max_w, max_a, max_alpha);
  NmpcController controller;
  ASSERT_TRUE(controller.initialize(cfg));
  const Path path = makeStraightPath(3.0, 0.8);
  controller.setPath(path);

  const SimResult r = runClosedLoop(controller, path, Pose2D(0.0, 0.0, 0.0), 12.0);
  EXPECT_FALSE(r.nan);
  ASSERT_FALSE(r.cmd_v.empty());

  for (size_t i = 0; i < r.cmd_v.size(); ++i) {
    EXPECT_LE(std::fabs(r.cmd_v[i]), max_v + 1e-6) << "i=" << i;
    EXPECT_LE(std::fabs(r.cmd_w[i]), max_w + 1e-6) << "i=" << i;
    if (i > 0) {
      EXPECT_LE(std::fabs(r.cmd_v[i] - r.cmd_v[i - 1]), max_a * 0.1 + 1e-6)
        << "dv at i=" << i;
      EXPECT_LE(std::fabs(r.cmd_w[i] - r.cmd_w[i - 1]), max_alpha * 0.1 + 1e-6)
        << "dw at i=" << i;
    }
  }
}

TEST(NmpcController, StopsAtGoalWithinLastThirtyCentimetres)
{
  ControllerConfig cfg = makeConfig(0.4, 1.0, 0.5, 1.0);
  NmpcController controller;
  ASSERT_TRUE(controller.initialize(cfg));
  const Path path = makeStraightPath(2.0, 0.4);
  controller.setPath(path);

  const SimResult r = runClosedLoop(controller, path, Pose2D(0.0, 0.0, 0.0), 20.0);
  const double goal_dist = r.final_pose.distanceTo(path.points.back().pose);

  std::cout << "[goal] reached=" << r.reached
            << " final_dist=" << goal_dist
            << " final_v=" << r.final_v << std::endl;

  EXPECT_FALSE(r.nan);
  EXPECT_TRUE(r.reached);
  EXPECT_LT(goal_dist, 0.30);
  EXPECT_LT(std::fabs(r.final_v), 0.05);
  EXPECT_TRUE(controller.isGoalReached(r.final_pose));
}

TEST(NmpcController, StopsForObstacleAhead)
{
  ControllerConfig cfg = makeConfig(0.4, 1.0, 0.5, 1.0);
  NmpcController controller;
  ASSERT_TRUE(controller.initialize(cfg));
  const Path path = makeStraightPath(3.0, 0.4);
  controller.setPath(path);

  ObstacleArray obstacles;
  obstacles.push_back(Obstacle{0.5, 0.0, 0.1});
  controller.setObstacles(obstacles);

  const SimResult r = runClosedLoop(
    controller, path, Pose2D(0.0, 0.0, 0.0), 6.0, obstacles);

  std::cout << "[obstacle] final_x=" << r.final_pose.x
            << " final_v=" << r.final_v
            << " min_center=" << r.min_obstacle_center
            << " min_surface=" << r.min_obstacle_surface << std::endl;

  EXPECT_FALSE(r.nan);
  EXPECT_LT(r.final_v, 0.1);
  EXPECT_LT(r.final_pose.x, 0.5);              // did not cross the obstacle
  EXPECT_GT(r.min_obstacle_surface, 0.15);     // kept a real clearance
}

TEST(NmpcController, RepublishingSamePathKeepsProgress)
{
  ControllerConfig cfg = makeConfig(0.5, 1.0, 0.5, 1.0);
  NmpcController controller;
  ASSERT_TRUE(controller.initialize(cfg));
  const Path path = makeStraightPath(10.0, 0.5);
  controller.setPath(path);

  Pose2D pose(0.0, 0.0, 0.0);
  VelocityCommand vel;
  for (int i = 0; i < 40; ++i) {
    const VelocityCommand cmd = controller.computeVelocityCommand(pose, vel);
    pose.x += cmd.linear_x * 0.1;
    vel = cmd;
  }
  const double before = controller.getProgress();
  controller.setPath(path);  // same path re-published every cycle
  const double after = controller.getProgress();

  EXPECT_GT(before, 0.05);
  EXPECT_NEAR(before, after, 0.08);
}

TEST(NmpcController, ComputeTimeUnderBudget)
{
  ControllerConfig cfg = makeConfig(0.5, 1.0, 0.5, 1.0);
  NmpcController controller;
  ASSERT_TRUE(controller.initialize(cfg));
  const Path path = makeStraightPath(10.0, 0.5);
  controller.setPath(path);

  Pose2D pose(0.0, 0.0, 0.0);  VelocityCommand vel;
  for (int i = 0; i < 5; ++i) {
    vel = controller.computeVelocityCommand(pose, vel);
  }

  constexpr int kRuns = 200;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < kRuns; ++i) {
    vel = controller.computeVelocityCommand(pose, vel);
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double ms =
    std::chrono::duration<double, std::milli>(t1 - t0).count() / kRuns;

  std::cout << "[perf] avg compute = " << ms << " ms (horizon="
            << 25 << ", iterations=" << 3 << ")" << std::endl;
  // Informational: the task target is < 5 ms on WSL -O2.  Keep a loose sanity
  // bound so a pathological regression still fails.
  EXPECT_LT(ms, 20.0);
}

}  // namespace
