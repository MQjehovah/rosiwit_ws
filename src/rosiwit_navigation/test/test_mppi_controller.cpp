#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "mppi_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace
{
using rosiwit_navigation::controllers::MppiController;
using rosiwit_navigation::core::ControllerConfig;
using rosiwit_navigation::core::CostmapGrid;
using rosiwit_navigation::core::Path;
using rosiwit_navigation::core::PathPoint;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::VelocityCommand;

MppiController makeController(double xy_tol = 0.2)
{
  ControllerConfig config;
  config.max_linear_velocity = 0.5;
  config.max_angular_velocity = 1.0;
  config.max_accel_x = 0.5;
  config.max_accel_theta = 0.8;
  config.xy_goal_tolerance = xy_tol;
  config.kinematics.max_velocity_x = 0.5;
  config.kinematics.max_velocity_theta = 1.0;

  MppiController controller;
  EXPECT_TRUE(controller.initialize(config));
  return controller;
}

Path makeStraightPath()
{
  Path path;
  for (double x = 0.0; x <= 2.0 + 1e-9; x += 0.1) {
    path.points.emplace_back(Pose2D(x, 0.0, 0.0));
  }
  return path;
}

Path makeDrivingPath()
{
  Path path;
  for (double x = 0.0; x <= 2.0 + 1e-9; x += 0.1) {
    PathPoint pp(Pose2D(x, 0.0, 0.0));
    pp.velocity_x = 1.0;
    path.points.push_back(pp);
  }
  return path;
}

Path makeReversePath()
{
  Path path;
  // 3m: 太短的路径上, 采样时域 (3s) 会越过路径终点, 测不出倒车加速本身.
  for (double x = 0.0; x >= -3.0 - 1e-9; x -= 0.1) {
    path.points.emplace_back(Pose2D(x, 0.0, 0.0));
    path.points.back().velocity_x = -1.0;
  }
  return path;
}

CostmapGrid makeLocalGrid(int value)
{
  CostmapGrid grid;
  grid.info.width = 200;
  grid.info.height = 200;
  grid.info.resolution = 0.05;
  grid.info.origin.position.x = -5.0;
  grid.info.origin.position.y = -5.0;
  grid.data.assign(200 * 200, static_cast<int8_t>(value));
  return grid;
}

TEST(MppiController, TerminalBearingTakesPrecedenceOverConflictingPathTangent)
{
  auto controller = makeController(0.06);
  controller.setLocalCostmap(makeLocalGrid(0));
  // Last tangent points right, but the actual goal is slightly to the left.
  Path path;
  path.points.emplace_back(Pose2D(-0.14, 0.14, -0.785));
  path.points.emplace_back(Pose2D(0, 0, 0.037));
  controller.setPath(path);
  Pose2D pose(-0.19, -0.05, 0.10);
  VelocityCommand cmd{}, delayed{};
  for (int i = 0; i < 50 && !controller.isGoalReached(pose); ++i) {
    const auto next = controller.computeVelocityCommand(pose, cmd);
    if (i == 0) {
      EXPECT_GT(next.linear_x, 0.0);
      EXPECT_GE(next.angular_z, 0.0);
    }
    EXPECT_LE(std::abs(next.angular_z - cmd.angular_z), 0.080001);
    pose.x += 0.1 * delayed.linear_x * std::cos(pose.theta);
    pose.y += 0.1 * delayed.linear_x * std::sin(pose.theta);
    pose.theta += 0.1 * delayed.angular_z;
    EXPECT_LT(std::abs(pose.theta), 0.45);
    delayed = cmd;
    cmd = next;
  }
  EXPECT_TRUE(controller.isGoalReached(pose));
}

TEST(MppiController, ExplicitPivotBrakesAfterOvershootInsteadOfTurningAnotherLap)
{
  auto controller = makeController();
  controller.setLocalCostmap(makeLocalGrid(0));
  Path path;
  path.points.emplace_back(Pose2D(0,0,0));
  path.points.emplace_back(Pose2D(0,0,1.57));
  path.points.emplace_back(Pose2D(0,2,1.57));
  path.points.back().velocity_x = .5;
  controller.setPath(path);
  const auto first = controller.computeVelocityCommand({0,0,0},{});
  ASSERT_GT(first.angular_z,0.);
  EXPECT_DOUBLE_EQ(first.linear_x,0.);
  const auto brake = controller.computeVelocityCommand({0,0,1.75},{0.,0.,.3});
  EXPECT_NEAR(brake.angular_z,.22,1e-6);
  const auto correct = controller.computeVelocityCommand({0,0,1.75},{});
  EXPECT_LT(correct.angular_z,0.);
  EXPECT_DOUBLE_EQ(correct.linear_x,0.);
}

TEST(MppiController, CoincidentEndPivotCannotStopApproachOutsideTolerance)
{
  auto controller = makeController(.06);
  controller.setLocalCostmap(makeLocalGrid(0));
  Path path;
  path.points.emplace_back(Pose2D(0,0,0));
  path.points.emplace_back(Pose2D(1,0,0));
  path.points.emplace_back(Pose2D(1,0,1.57));
  controller.setPath(path);
  const Pose2D pose(.915,0,0);
  EXPECT_FALSE(controller.isGoalReached(pose));
  const auto cmd = controller.computeVelocityCommand(pose,{});
  EXPECT_GT(cmd.linear_x,0.);
  EXPECT_NEAR(cmd.angular_z,0.,1e-6);
}

TEST(MppiController, DockingTurnsBeforeDrivingTowardGoalBehind)
{
  auto controller = makeController();
  controller.setLocalCostmap(makeLocalGrid(0));
  controller.setPath(makeStraightPath());
  const Pose2D pose(2.25, 0, 0);
  const auto cmd = controller.computeVelocityCommand(pose, {});
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0);
  EXPECT_GT(std::abs(cmd.angular_z), 0);
  EXPECT_FALSE(controller.hardStopRequested());
}

TEST(MppiController, DockingDoesNotBypassCollisionCheck)
{
  auto controller = makeController();
  controller.setLocalCostmap(makeLocalGrid(100));
  controller.setPath(makeStraightPath());
  const auto cmd = controller.computeVelocityCommand({1.75, 0, 0}, {});
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0);
  EXPECT_DOUBLE_EQ(cmd.angular_z, 0);
  EXPECT_TRUE(controller.hardStopRequested());
}

TEST(MppiController, EmptyPathIsNotGoalReached)
{
  auto controller = makeController();
  EXPECT_FALSE(controller.isGoalReached(Pose2D(0.0, 0.0, 0.0)));
  const auto command = controller.computeVelocityCommand(
    Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(command.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(command.angular_z, 0.0);
}

TEST(MppiController, MovesForwardOnFreeStraightPath)
{
  auto controller = makeController();
  controller.setPath(makeStraightPath());
  controller.setLocalCostmap(makeLocalGrid(0));

  const auto command = controller.computeVelocityCommand(
    Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_GT(command.linear_x, 0.03);
  EXPECT_LE(std::abs(command.angular_z), 1.0 + 1e-6);
}

TEST(MppiController, BlueLocalInflationIsTraversable)
{
  auto controller = makeController();
  controller.setPath(makeStraightPath());
  controller.setLocalCostmap(makeLocalGrid(50));

  const auto command = controller.computeVelocityCommand(
    Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_GT(command.linear_x, 0.03);
}

TEST(MppiController, SoftBlueInflationDoesNotForceCrawl)
{
  // 0.9m 膨胀半径下, 窄走廊中心也可能有 40-60 的蓝色代价. 这些格子
  // 可通行, 不应把速度压到 0.05m/s.
  auto controller = makeController();
  controller.setPath(makeStraightPath());
  controller.setLocalCostmap(makeLocalGrid(50));

  VelocityCommand cmd(0.0, 0.0, 0.0);
  std::vector<double> speeds;
  for (int i = 0; i < 10; ++i) {
    // 控制器的"当前速度"输入是上一拍实际下发的指令 (闭环反馈).
    cmd = controller.computeVelocityCommand(Pose2D(0.0, 0.0, 0.0), cmd);
    speeds.push_back(cmd.linear_x);
  }
  EXPECT_GT(speeds.back(), 0.10);
}

TEST(MppiController, RampsUpWhenCommandIsFedBack)
{
  // 加速度限制靠"当前速度 = 上一拍下发的指令"闭环推进. 控制器不再拿
  // "自己上一拍的输出"和输入取 max —— 那样车被安全层压停时, 控制器仍按
  // 0.6~0.8m/s 往前推演 (见 test_mppi_production_chain 的现场复现).
  auto controller = makeController();
  controller.setPath(makeStraightPath());
  controller.setLocalCostmap(makeLocalGrid(0));

  VelocityCommand cmd(0.0, 0.0, 0.0);
  std::vector<double> speeds;
  for (int i = 0; i < 10; ++i) {
    cmd = controller.computeVelocityCommand(Pose2D(0.0, 0.0, 0.0), cmd);
    speeds.push_back(cmd.linear_x);
  }
  ASSERT_EQ(speeds.size(), 10u);
  EXPECT_GT(speeds.back(), speeds.front() + 0.02);
  EXPECT_GT(speeds.back(), 0.10);
  // 每拍不超过一个加速度窗口
  for (size_t i = 1; i < speeds.size(); ++i) {
    EXPECT_LE(speeds[i] - speeds[i - 1], 0.5 * 0.1 + 1e-6);
  }
}

TEST(MppiController, ReversePathCommandsNegativeVelocity)
{
  auto controller = makeController();
  controller.setPath(makeReversePath());
  controller.setLocalCostmap(makeLocalGrid(0));

  VelocityCommand cmd(0.0, 0.0, 0.0);
  std::vector<double> speeds;
  for (int i = 0; i < 5; ++i) {
    cmd = controller.computeVelocityCommand(Pose2D(0.0, 0.0, 0.0), cmd);
    speeds.push_back(cmd.linear_x);
  }
  ASSERT_EQ(speeds.size(), 5u);
  EXPECT_LT(speeds.back(), -0.10);
}

TEST(MppiController, ReportsGoalReachedAtPathEnd)
{
  auto controller = makeController();
  controller.setPath(makeStraightPath());
  controller.setLocalCostmap(makeLocalGrid(0));
  // 刚拿到路径时进度在起点: 即使终点离车很近 (闭环/往返路径的终点就在起点
  // 旁边) 也不能判到达 —— 必须同时确认沿路径的进度已经走到末端.
  EXPECT_FALSE(controller.isGoalReached(Pose2D(2.0, 0.0, 0.0)));
  // 车在路径末端: 第一拍把进度定位到末端, 之后判到达.
  VelocityCommand cmd(0.0, 0.0, 0.0);
  for (int i = 0; i < 3; ++i) {
    cmd = controller.computeVelocityCommand(Pose2D(2.0, 0.0, 0.0), cmd);
  }
  EXPECT_TRUE(controller.isGoalReached(Pose2D(2.0, 0.0, 0.0)));
  EXPECT_FALSE(controller.isGoalReached(Pose2D(1.0, 0.0, 0.0)));
}


TEST(MppiController, AlignmentConvergesWithoutHeadingOscillation)
{
  auto controller = makeController();
  controller.setPath(makeDrivingPath());
  controller.setLocalCostmap(makeLocalGrid(0));
  Pose2D pose(0.0, 0.0, 1.5);
  VelocityCommand cmd(0.0, 0.0, 0.0);
  for (int i = 0; i < 80; ++i) {
    cmd = controller.computeVelocityCommand(pose, cmd);
    pose.theta += cmd.angular_z * 0.1;
    pose.x += cmd.linear_x * std::cos(pose.theta) * 0.1;
    pose.y += cmd.linear_x * std::sin(pose.theta) * 0.1;
  }
  EXPECT_NEAR(pose.theta, 0.0, 0.25);
}

TEST(MppiController, AllSamplesBlockedRequestsHardStop)
{
  auto controller = makeController();
  controller.setPath(makeStraightPath());
  controller.setLocalCostmap(makeLocalGrid(100));
  const auto command = controller.computeVelocityCommand(
    Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(command.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(command.angular_z, 0.0);
  EXPECT_TRUE(controller.hardStopRequested());
}

TEST(MppiController, LargeHeadingErrorAlignsInPlaceWithAccelLimit)
{
  auto controller = makeController();
  controller.setPath(makeDrivingPath());
  controller.setLocalCostmap(makeLocalGrid(0));
  // 1.5rad heading error enters the in-place align branch. The old branch
  // returned the raw target angular speed (-1.0) without the accel window.
  const auto command = controller.computeVelocityCommand(
    Pose2D(0.0, 0.0, 1.5), VelocityCommand(0.0, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(command.linear_x, 0.0);
  EXPECT_LT(command.angular_z, -0.05);
  // max_accel_theta=0.8, dt=0.1 -> one-tick window is 0.08rad/s.
  EXPECT_LE(std::fabs(command.angular_z), 0.08 + 1e-6);
}

TEST(MppiController, AlignmentDirectionStaysLatchedUntilTinyWindow)
{
  auto controller = makeController();
  controller.setPath(makeDrivingPath());
  controller.setLocalCostmap(makeLocalGrid(0));
  const auto first = controller.computeVelocityCommand(
    Pose2D(0.0, 0.0, 1.5), VelocityCommand(0.0, 0.0, 0.0));
  ASSERT_DOUBLE_EQ(first.linear_x, 0.0);
  ASSERT_LT(first.angular_z, 0.0);

  // Even after error has fallen below 0.5rad, the latched alignment keeps
  // rotating in place until the 0.15rad window.
  const auto second = controller.computeVelocityCommand(
    Pose2D(0.0, 0.0, 0.4), first);
  EXPECT_DOUBLE_EQ(second.linear_x, 0.0);
  EXPECT_LT(second.angular_z, -0.05);
}

}  // namespace
