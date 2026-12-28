#include <gtest/gtest.h>

#include <cmath>

#include "rosiwit_navigation/nav_core/docking_controller.hpp"

using namespace rosiwit_navigation::core;

namespace
{

ChargerPose Pile(double x, double y, double yaw)
{
  ChargerPose p;
  p.valid = true;
  p.x = x;
  p.y = y;
  p.yaw = yaw;
  p.distance = 0.0;
  return p;
}

}  // namespace

TEST(DockingController, WaitsForPerceptionWithoutPile)
{
  DockingController ctl;
  ctl.start(0.0);
  const ChargerPose none;
  const DockingOutput out = ctl.step(Pose2D(0.0, 0.0, 0.0), none, false, 0.1);
  EXPECT_EQ(out.phase, DockPhase::WAIT_PERCEPTION);
  EXPECT_DOUBLE_EQ(out.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(out.angular_z, 0.0);
  EXPECT_FALSE(out.finished);
}

TEST(DockingController, ApproachesThenAlignsThenPushes)
{
  DockingController ctl;
  ctl.start(0.0);
  const ChargerPose pile = Pile(2.0, 0.0, 0.0);

  const DockingOutput approach =
    ctl.step(Pose2D(0.0, 0.0, 0.0), pile, false, 0.1);
  EXPECT_EQ(approach.phase, DockPhase::APPROACH);
  EXPECT_GT(approach.linear_x, 0.0);
  EXPECT_FALSE(approach.bypass_safety);

  // 已到桩前 1m 中点但车头没对正 -> 先原地转
  const DockingOutput align =
    ctl.step(Pose2D(0.95, 0.0, 0.2), pile, false, 0.2);
  EXPECT_EQ(align.phase, DockPhase::ALIGN);
  EXPECT_DOUBLE_EQ(align.linear_x, 0.0);
  EXPECT_LT(align.angular_z, 0.0);
  EXPECT_FALSE(align.bypass_safety);

  // 对正后直线低速前怼, 绕过前向安全停车 (桩本身是目标)
  const DockingOutput push =
    ctl.step(Pose2D(0.95, 0.0, 0.0), pile, false, 0.3);
  EXPECT_EQ(push.phase, DockPhase::PUSH);
  EXPECT_NEAR(push.linear_x, 0.05, 1e-9);
  EXPECT_DOUBLE_EQ(push.angular_z, 0.0);
  EXPECT_TRUE(push.bypass_safety);
}

TEST(DockingController, TurnsTowardMidpointWhenHeadingOff)
{
  DockingController ctl;
  ctl.start(0.0);
  const DockingOutput out =
    ctl.step(Pose2D(0.0, 0.0, 1.0), Pile(2.0, 0.0, 0.0), false, 0.1);
  EXPECT_EQ(out.phase, DockPhase::APPROACH);
  EXPECT_DOUBLE_EQ(out.linear_x, 0.0);
  EXPECT_LT(out.angular_z, 0.0);
}

TEST(DockingController, SuccessOnChassisDockSignal)
{
  DockingController ctl;
  ctl.start(0.0);
  const ChargerPose pile = Pile(2.0, 0.0, 0.0);
  ctl.step(Pose2D(0.95, 0.0, 0.0), pile, false, 0.1);
  const DockingOutput out = ctl.step(Pose2D(0.95, 0.0, 0.0), pile, true, 0.2);
  EXPECT_EQ(out.phase, DockPhase::SUCCESS);
  EXPECT_TRUE(out.finished);
  EXPECT_TRUE(out.success);
  EXPECT_EQ(out.result_code, 1);
  EXPECT_DOUBLE_EQ(out.linear_x, 0.0);
}

TEST(DockingController, TimeoutFailsWithPerceptionTimeout)
{
  DockingConfig cfg;
  cfg.perception_timeout = 5.0;
  DockingController ctl(cfg);
  ctl.start(10.0);
  const ChargerPose none;
  const DockingOutput out = ctl.step(Pose2D(0.0, 0.0, 0.0), none, false, 15.1);
  EXPECT_EQ(out.phase, DockPhase::FAILED);
  EXPECT_TRUE(out.finished);
  EXPECT_FALSE(out.success);
  EXPECT_EQ(out.result_code, -6);
}

TEST(DockingController, OutlierChargerJumpIsDebouncedThenAccepted)
{
  DockingController ctl;
  ctl.start(0.0);
  const DockingOutput first =
    ctl.step(Pose2D(0.0, 0.0, 0.0), Pile(2.0, 0.0, 0.0), false, 0.1);
  EXPECT_EQ(first.phase, DockPhase::APPROACH);

  // First outlier frame must not flicker to WAIT_PERCEPTION.
  const DockingOutput outlier =
    ctl.step(Pose2D(0.0, 0.0, 0.0), Pile(2.5, 0.0, 0.0), false, 0.2);
  EXPECT_EQ(outlier.phase, DockPhase::APPROACH);
  EXPECT_GT(outlier.linear_x, 0.0);

  // Three consistent frames switch to the new pile position.
  ctl.step(Pose2D(1.0, 0.0, 0.0), Pile(2.5, 0.0, 0.0), false, 0.3);
  const DockingOutput accepted =
    ctl.step(Pose2D(1.5, 0.0, 0.0), Pile(2.5, 0.0, 0.0), false, 0.4);
  EXPECT_EQ(accepted.phase, DockPhase::PUSH);
  EXPECT_TRUE(accepted.bypass_safety);
}

TEST(DockingController, OutlierJumpDuringPushDoesNotFlicker)
{
  DockingController ctl;
  ctl.start(0.0);
  const ChargerPose pile = Pile(2.0, 0.0, 0.0);
  ctl.step(Pose2D(1.0, 0.0, 0.2), pile, false, 0.1);
  const DockingOutput push =
    ctl.step(Pose2D(1.0, 0.0, 0.0), pile, false, 0.2);
  ASSERT_EQ(push.phase, DockPhase::PUSH);
  ASSERT_TRUE(push.bypass_safety);

  const DockingOutput outlier =
    ctl.step(Pose2D(1.0, 0.0, 0.0), Pile(2.5, 0.0, 0.0), false, 0.3);
  EXPECT_EQ(outlier.phase, DockPhase::PUSH);
  EXPECT_TRUE(outlier.bypass_safety);
  EXPECT_NEAR(outlier.linear_x, 0.05, 1e-9);
}

TEST(DockingController, LostChargerDuringPushStopsImmediately)
{
  DockingController ctl;
  ctl.start(0.0);
  const ChargerPose pile = Pile(2.0, 0.0, 0.0);
  ctl.step(Pose2D(1.0, 0.0, 0.2), pile, false, 0.1);
  const DockingOutput push =
    ctl.step(Pose2D(1.0, 0.0, 0.0), pile, false, 0.2);
  ASSERT_EQ(push.phase, DockPhase::PUSH);

  const ChargerPose none;
  const DockingOutput lost =
    ctl.step(Pose2D(1.0, 0.0, 0.0), none, false, 0.3);
  EXPECT_EQ(lost.phase, DockPhase::WAIT_PERCEPTION);
  EXPECT_DOUBLE_EQ(lost.linear_x, 0.0);
  EXPECT_FALSE(lost.bypass_safety);
}

TEST(DockingController, LostFarFromPileWaits)
{
  DockingController ctl;
  ctl.start(0.0);
  const DockingOutput approach =
    ctl.step(Pose2D(0.0, 0.0, 0.0), Pile(2.0, 0.0, 0.0), false, 0.1);
  EXPECT_EQ(approach.phase, DockPhase::APPROACH);
  const ChargerPose none;
  const DockingOutput out =
    ctl.step(Pose2D(0.0, 0.0, 0.0), none, false, 0.2);
  EXPECT_EQ(out.phase, DockPhase::WAIT_PERCEPTION);
  EXPECT_DOUBLE_EQ(out.linear_x, 0.0);
}

TEST(DockingController, UndockingValidTargetBehind)
{
  DockingConfig cfg;
  const UndockPlan plan = planUndocking(
    cfg, Pose2D(0.0, 0.0, 0.0), Pose2D(-1.0, 0.0, 0.1));
  EXPECT_TRUE(plan.ok);
  EXPECT_FALSE(plan.already_reached);
  EXPECT_NEAR(plan.distance, 1.0, 1e-9);
}

TEST(DockingController, UndockingRejectsTargetInFront)
{
  DockingConfig cfg;
  const UndockPlan plan = planUndocking(
    cfg, Pose2D(0.0, 0.0, 0.0), Pose2D(1.0, 0.0, 0.0));
  EXPECT_FALSE(plan.ok);
  EXPECT_FALSE(plan.error.empty());
}

TEST(DockingController, UndockingRejectsTooFarTarget)
{
  DockingConfig cfg;
  const UndockPlan plan = planUndocking(
    cfg, Pose2D(0.0, 0.0, 0.0), Pose2D(-2.5, 0.0, 0.0));
  EXPECT_FALSE(plan.ok);
  EXPECT_FALSE(plan.error.empty());
}

TEST(DockingController, UndockingRejectsLargeYawDiff)
{
  DockingConfig cfg;
  const UndockPlan plan = planUndocking(
    cfg, Pose2D(0.0, 0.0, 0.0), Pose2D(-1.0, 0.0, 1.0));
  EXPECT_FALSE(plan.ok);
  EXPECT_FALSE(plan.error.empty());
}

TEST(DockingController, UndockingAlreadyAtTarget)
{
  DockingConfig cfg;
  const UndockPlan plan = planUndocking(
    cfg, Pose2D(0.0, 0.0, 0.0), Pose2D(-0.2, 0.0, 0.0));
  EXPECT_TRUE(plan.ok);
  EXPECT_TRUE(plan.already_reached);
}

#ifdef ROSIWIT_TEST_OWN_MAIN
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
#endif
