// ============================================================================
// test_action_task.cpp — 任务状态机的行为回归 (ROS 无关)
//   这些用例对应 robot_movebase 的几条真实语义:
//     * 单点导航"位置到位 + 末端航向对齐"才结束
//     * navi_cmd=6 原地旋转 180°
//     * navi_cmd=7 倒车固定距离
//     * 长时间无进展 -> 卡死失败 (旧实现 -16)
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rosiwit_navigation/nav_core/action_task.hpp"

using namespace rosiwit_navigation::core;

namespace
{

ActionTaskConfig testConfig()
{
  ActionTaskConfig config;
  config.goal_yaw_tolerance = 0.10;
  config.rotate_tolerance = 0.05;
  config.stuck_timeout = 10.0;
  config.back_speed = 0.1;
  config.rotate_speed = 0.6;
  return config;
}

Pose2D pose(double x, double y, double yaw)
{
  return Pose2D(x, y, yaw);
}

}  // namespace

TEST(ActionTask, IdleStartIsRejected)
{
  ActionTask task;
  task.configure(testConfig());
  EXPECT_FALSE(task.start(ActionTaskCommand(), pose(0, 0, 0), 0.0));
  EXPECT_EQ(task.status(), ActionTaskStatus::IDLE);
}

TEST(ActionTask, NavigateSucceedsWhenXyReachedWithoutFinalYaw)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand command;
  command.kind = ActionKind::NAVIGATE;
  command.final_rotate = false;

  ASSERT_TRUE(task.start(command, pose(0, 0, 0.2), 0.0));
  EXPECT_EQ(task.update(pose(0.5, 0, 0.2), 1.0, false, 0.4), ActionTaskStatus::RUNNING);
  EXPECT_NEAR(task.progress(), 0.4, 1e-9);

  EXPECT_EQ(task.update(pose(1.0, 0, 0.2), 2.0, true, 1.0), ActionTaskStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(task.progress(), 1.0);
}

TEST(ActionTask, NavigateAlignsFinalYawAfterReachingPosition)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand command;
  command.kind = ActionKind::NAVIGATE;
  command.final_rotate = true;
  command.final_yaw = M_PI / 2.0;

  ASSERT_TRUE(task.start(command, pose(0, 0, 0.0), 0.0));

  // 位置到位但航向差 90°: 进入末端旋转, 不算成功.
  EXPECT_EQ(task.update(pose(1.0, 1.0, 0.0), 1.0, true, 1.0), ActionTaskStatus::RUNNING);
  EXPECT_TRUE(task.rotating());
  EXPECT_NEAR(task.rotationTarget(), M_PI / 2.0, 1e-9);
  EXPECT_GT(task.rotationCommand(pose(1.0, 1.0, 0.0)), 0.0);

  // 转到位才成功.
  EXPECT_EQ(task.update(pose(1.0, 1.0, M_PI / 2.0), 2.0, true, 1.0),
            ActionTaskStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(task.progress(), 1.0);
}

TEST(ActionTask, NavigationNeedsPositionAndStandstillAfterFinalPivot)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand command;
  command.kind = ActionKind::NAVIGATE;
  command.final_rotate = true;
  ASSERT_TRUE(task.start(command, pose(0,0,0), 0));
  EXPECT_EQ(task.update(pose(1,0,.2), 1, true, 1, false), ActionTaskStatus::RUNNING);
  ASSERT_TRUE(task.rotating());
  EXPECT_EQ(task.update(pose(1,0,.02), 2, true, 1, false), ActionTaskStatus::RUNNING);
  EXPECT_EQ(task.update(pose(1,.13,0), 3, false, 1, true), ActionTaskStatus::RUNNING);
  EXPECT_FALSE(task.rotating());
  EXPECT_EQ(task.update(pose(1,0,0), 4, true, 1, false), ActionTaskStatus::RUNNING);
  EXPECT_EQ(task.update(pose(1,0,0), 5, true, 1, true), ActionTaskStatus::SUCCEEDED);
}

TEST(ActionTask, FinalPivotContinuesWhenXyDriftsMidTurn)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand command;
  command.kind = ActionKind::NAVIGATE;
  command.final_rotate = true;
  command.final_yaw = 2.0;

  ASSERT_TRUE(task.start(command, pose(0.0, 0.0, 0.0), 0.0));
  EXPECT_EQ(task.update(pose(1.0, 0.0, 0.0), 1.0, true, 1.0, false),
            ActionTaskStatus::RUNNING);
  ASSERT_TRUE(task.rotating());

  // A long final pivot around an offset axle moves the reported base pose
  // out of the XY tolerance before the requested yaw is reached.  Keep
  // aligning the final yaw; only resume translation after alignment is done.
  EXPECT_EQ(task.update(pose(1.10, 0.05, 1.0), 2.0, false, 1.0, false),
            ActionTaskStatus::RUNNING);
  EXPECT_TRUE(task.rotating());

  // Once the final yaw is reached outside tolerance, hand control back for
  // position correction instead of declaring success or spinning again.
  EXPECT_EQ(task.update(pose(1.10, 0.05, 2.0), 3.0, false, 1.0, true),
            ActionTaskStatus::RUNNING);
  EXPECT_FALSE(task.rotating());
}

TEST(TerminalAdjustMotion, PicksReverseForNearbyGoalBehindFinalYaw)
{
  const Pose2D current(-3.543, -3.140, -85.0 * M_PI / 180.0);
  const Pose2D goal(-3.49188, -3.0005, -85.0 * M_PI / 180.0);
  const TerminalAdjustMotion plan = planTerminalAdjustMotion(current, goal);
  ASSERT_TRUE(plan.valid);
  EXPECT_TRUE(plan.reverse);
  EXPECT_NEAR(plan.distance, std::hypot(goal.x - current.x, goal.y - current.y), 1e-9);
  EXPECT_NEAR(plan.turn_angle, -25.0 * M_PI / 180.0, 0.05);
  EXPECT_NEAR(plan.motion_heading, std::atan2(goal.y - current.y, goal.x - current.x), 1e-9);
}

TEST(TerminalAdjustMotion, PrefersForwardWhenGoalIsAhead)
{
  const Pose2D current(0.0, 0.0, 0.0);
  const Pose2D goal(0.20, 0.02, 0.0);
  const TerminalAdjustMotion plan = planTerminalAdjustMotion(current, goal);
  ASSERT_TRUE(plan.valid);
  EXPECT_FALSE(plan.reverse);
  EXPECT_NEAR(plan.robot_heading, std::atan2(0.02, 0.20), 1e-9);
  EXPECT_NEAR(plan.turn_angle, std::atan2(0.02, 0.20), 1e-9);
}

TEST(TerminalAdjustMotion, RejectsCoincidentPose)
{
  const Pose2D p(1.0, 2.0, 0.5);
  EXPECT_FALSE(planTerminalAdjustMotion(p, p).valid);
}

TEST(GoalAcceptance, AcceptsUnreachableSnappedGoalWithinTolerance)
{
  // Requested goal was in an obstacle and the planner snapped the endpoint
  // 0.27m away: reaching that snapped endpoint is accepted instead of
  // spinning forever.
  EXPECT_TRUE(snappedGoalErrorAcceptable(true, 0.27, 0.06, 0.50));
  EXPECT_TRUE(snappedGoalErrorAcceptable(true, 0.06, 0.06, 0.50));
  EXPECT_TRUE(snappedGoalErrorAcceptable(true, 0.15, 0.06, 0.10));
  // Do not accept a non-snapped goal that is outside normal tolerance.
  EXPECT_FALSE(snappedGoalErrorAcceptable(false, 0.10, 0.06, 0.50));
  // Even a snapped endpoint must stay within snap tolerance + goal tolerance.
  EXPECT_FALSE(snappedGoalErrorAcceptable(true, 0.17, 0.06, 0.10));
  EXPECT_FALSE(snappedGoalErrorAcceptable(true, 0.57, 0.06, 0.50));
  EXPECT_FALSE(snappedGoalErrorAcceptable(true, std::numeric_limits<double>::quiet_NaN(),
                                          0.06, 0.50));
}

TEST(TerminalAdjustTarget, UsesStrictestYawToleranceAndGoalYaw)
{
  EXPECT_DOUBLE_EQ(terminalYawTolerance(0.10, 0.05), 0.05);
  EXPECT_DOUBLE_EQ(terminalYawTolerance(0.05, 0.10), 0.05);
  EXPECT_DOUBLE_EQ(terminalYawTolerance(-0.10, 0.05), 0.05);
  EXPECT_DOUBLE_EQ(terminalAdjustTargetYaw(true, -1.486, -1.40), -1.486);
  EXPECT_DOUBLE_EQ(terminalAdjustTargetYaw(false, -1.486, -1.40), -1.40);
  EXPECT_DOUBLE_EQ(terminalAdjustTargetYaw(
      true, std::numeric_limits<double>::quiet_NaN(), -1.40), -1.40);
}

TEST(ActionTask, Rotate180UsesShortestDirection)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand command;
  command.kind = ActionKind::ROTATE;

  ASSERT_TRUE(task.start(command, pose(0, 0, 0.0), 0.0));
  EXPECT_TRUE(task.rotating());
  EXPECT_NEAR(task.rotationTarget(), M_PI, 1e-9);

  EXPECT_EQ(task.update(pose(0, 0, 1.0), 1.0, false, 0.0), ActionTaskStatus::RUNNING);
  EXPECT_GT(task.progress(), 0.0);
  EXPECT_LT(task.progress(), 1.0);
  EXPECT_GT(task.rotationCommand(pose(0, 0, 1.0)), 0.0);

  EXPECT_EQ(task.update(pose(0, 0, M_PI - 0.01), 2.0, false, 0.0),
            ActionTaskStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(task.progress(), 1.0);
}

TEST(ActionTask, RotateWrapsAcrossPi)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand command;
  command.kind = ActionKind::ROTATE;

  // 从 -170° 转到 +10° 附近 (跨越 ±π): 应按最短方向转 +20°.
  ASSERT_TRUE(task.start(command, pose(0, 0, -170.0 * M_PI / 180.0), 0.0));
  const double target = task.rotationTarget();
  EXPECT_NEAR(std::remainder(target - (-170.0 * M_PI / 180.0), 2.0 * M_PI), M_PI, 1e-9);
}

TEST(ActionTask, HalfTurnKeepsRequestedDirectionAtWrap)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand cmd;
  cmd.kind = ActionKind::ROTATE;
  for (double yaw : {-.01, .01, .000321, 2.5, -2.5}) {
    for (double sign : {1.,-1.}) {
      cmd.rotate_angle = sign*M_PI;
      ASSERT_TRUE(task.start(cmd,pose(0,0,yaw),0.));
      EXPECT_GT(sign*task.rotationCommand(pose(0,0,yaw)),0.);
      // The last odometry sample from a preempted turn can arrive after start.
      for (double drift : {-.02, -.0001, .0001, .02}) {
        EXPECT_GT(sign*task.rotationCommand(pose(0,0,yaw+drift)),0.);
      }
      const double target = task.rotationTarget();
      EXPECT_DOUBLE_EQ(task.rotationCommand(pose(0,0,target)), 0.);
      EXPECT_LT(sign*task.rotationCommand(pose(0,0,target+sign*.1)),0.);
    }
  }
}

TEST(ActionTask, NearHalfTurnStillUsesShortestPath)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand cmd;
  cmd.kind = ActionKind::ROTATE;
  for (double sign : {1., -1.}) {
    cmd.rotate_angle = sign*(M_PI + .01);
    ASSERT_TRUE(task.start(cmd, pose(0,0,.35), 0.));
    EXPECT_LT(sign*task.rotationCommand(pose(0,0,.35)), 0.);
  }
}


TEST(ActionTask, BackOffCompletesAtRequestedDistance)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand command;
  command.kind = ActionKind::BACK_OFF;
  command.back_distance = 0.3;

  ASSERT_TRUE(task.start(command, pose(0, 0, 0.0), 0.0));
  EXPECT_TRUE(task.backing());
  EXPECT_LT(task.backOffCommand(), 0.0);
  EXPECT_NEAR(task.backRemaining(), 0.3, 1e-9);

  EXPECT_EQ(task.update(pose(-0.1, 0, 0.0), 1.0, false, 0.0), ActionTaskStatus::RUNNING);
  EXPECT_NEAR(task.progress(), 1.0 / 3.0, 1e-6);

  EXPECT_EQ(task.update(pose(-0.3, 0, 0.0), 2.0, false, 0.0), ActionTaskStatus::SUCCEEDED);
  EXPECT_DOUBLE_EQ(task.progress(), 1.0);
  EXPECT_NEAR(task.backRemaining(), 0.0, 1e-9);
}

TEST(ActionTask, StuckWatchdogFailsAfterTimeout)
{
  ActionTask task;
  ActionTaskConfig config = testConfig();
  config.stuck_timeout = 2.0;
  task.configure(config);

  ActionTaskCommand command;
  command.kind = ActionKind::NAVIGATE;
  ASSERT_TRUE(task.start(command, pose(0, 0, 0), 0.0));

  EXPECT_EQ(task.update(pose(0, 0, 0), 1.0, false, 0.0), ActionTaskStatus::RUNNING);
  EXPECT_EQ(task.update(pose(0, 0, 0), 2.5, false, 0.0), ActionTaskStatus::FAILED_STUCK);
}

TEST(ActionTask, StuckWatchdogResetsOnProgress)
{
  ActionTask task;
  ActionTaskConfig config = testConfig();
  config.stuck_timeout = 2.0;
  task.configure(config);

  ActionTaskCommand command;
  command.kind = ActionKind::FOLLOW_PATH;
  ASSERT_TRUE(task.start(command, pose(0, 0, 0), 0.0));

  EXPECT_EQ(task.update(pose(0.5, 0, 0), 1.5, false, 0.2), ActionTaskStatus::RUNNING);
  // 位移超过 0.25m, 计时重新开始: 到 3.0s (距上次进展 1.5s) 仍应 RUNNING.
  EXPECT_EQ(task.update(pose(0.6, 0, 0), 3.0, false, 0.3), ActionTaskStatus::RUNNING);
  // 再静止 2.5s -> 失败.
  EXPECT_EQ(task.update(pose(0.6, 0, 0), 5.5, false, 0.3), ActionTaskStatus::FAILED_STUCK);
}

TEST(ActionTask, RotationCountsAsProgress)
{
  ActionTask task;
  ActionTaskConfig config = testConfig();
  config.stuck_timeout = 1.5;
  task.configure(config);

  ActionTaskCommand command;
  command.kind = ActionKind::ROTATE;
  ASSERT_TRUE(task.start(command, pose(0, 0, 0), 0.0));

  // 原地旋转 0.2rad (> progress_yaw) 应续命.
  EXPECT_EQ(task.update(pose(0, 0, 0.2), 1.0, false, 0.0), ActionTaskStatus::RUNNING);
  EXPECT_EQ(task.update(pose(0, 0, 0.5), 2.0, false, 0.0), ActionTaskStatus::RUNNING);
}

// 恢复动作 (不在 update() 里) 必须能把卡死计时清零, 并把已锁存的 FAILED_STUCK
// 重新置回 RUNNING —— 否则 update() 永远返回终态, 恢复->判卡死->恢复 死循环。
TEST(ActionTask, NoteMotionReArmsStuckWatchdog)
{
  ActionTask task;
  ActionTaskConfig config = testConfig();
  config.stuck_timeout = 2.0;
  task.configure(config);

  ActionTaskCommand command;
  command.kind = ActionKind::NAVIGATE;
  ASSERT_TRUE(task.start(command, pose(0, 0, 0), 0.0));
  EXPECT_EQ(task.update(pose(0, 0, 0), 2.5, false, 0.0), ActionTaskStatus::FAILED_STUCK);

  // 恢复动作 (倒车/原地转) 期间上层每拍调用 noteMotion
  const Pose2D moved = pose(0.0, -0.4, 0.0);
  task.noteMotion(moved, 3.0);
  EXPECT_EQ(task.status(), ActionTaskStatus::RUNNING);

  // 重新计时: 3.0s 之后 1.5s 内仍然 RUNNING (旧实现这里会立刻再返回 FAILED_STUCK)
  EXPECT_EQ(task.update(moved, 4.5, false, 0.0), ActionTaskStatus::RUNNING);
  // 继续静止到超时 -> 再次失败
  EXPECT_EQ(task.update(moved, 5.5, false, 0.0), ActionTaskStatus::FAILED_STUCK);
}

TEST(ActionTask, ResetClearsState)
{
  ActionTask task;
  task.configure(testConfig());
  ActionTaskCommand command;
  command.kind = ActionKind::ROTATE;
  ASSERT_TRUE(task.start(command, pose(0, 0, 0), 0.0));
  EXPECT_TRUE(task.rotating());

  task.reset();
  EXPECT_FALSE(task.active());
  EXPECT_FALSE(task.rotating());
  EXPECT_EQ(task.status(), ActionTaskStatus::IDLE);
  EXPECT_EQ(task.kind(), ActionKind::IDLE);
  EXPECT_DOUBLE_EQ(task.progress(), 0.0);
}

// catkin_add_gtest 只链 GTEST_LIBRARIES (不含 gtest_main)
int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
