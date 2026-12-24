// test/test_base_reanchor_arbiter.cpp
// 纯底图 GICP 重锚仲裁 + 桥接子图纠正策略 (2026-12-24).
//
// 设计原则:
//   - 比较 base_after (纯底图优化后得分) 与 base_before (当前联合位姿在纯底图上的得分);
//   - 多帧确认 + 退化/歧义/roll-pitch/运动学门控, 不确定时保持不动;
//   - 小修正: 对齐子图; 大修正或异常但确认充分: 丢弃子图重建;
//   - 取消一次性限制, 后续再漂移可再次纠正.
#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/base_reanchor_arbiter.h"
#include "algorithms/localization/submap_step_policy.h"
#include "algorithms/localization/matcher/gicp_matcher.h"

using namespace rosiwit_slam;

namespace {

ReanchorGateCfg testCfg() {
  ReanchorGateCfg c;
  c.gain_margin = 0.10;
  c.min_base_after = 0.30;
  c.confirm_frames = 2;
  c.consist_trans_m = 0.20;
  c.consist_rot_deg = 5.0;
  c.small_trans_m = 0.25;
  c.small_rot_deg = 3.0;
  c.max_trans_m = 8.0;
  c.max_rot_deg = 60.0;
  c.min_trans_ratio = 0.06;
  return c;
}

Eigen::Matrix4d transCorrection(double x, double y, double yaw_deg = 0.0,
                                double roll_deg = 0.0) {
  Eigen::Matrix4d C = Eigen::Matrix4d::Identity();
  C.block<3, 3>(0, 0) =
      (Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(roll_deg * M_PI / 180.0, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  C(0, 3) = x;
  C(1, 3) = y;
  return C;
}

ReanchorObservation obs(double before, double after, const Eigen::Matrix4d& C) {
  ReanchorObservation o;
  o.valid = true;
  o.converged = true;
  o.base_before = before;
  o.base_after = after;
  o.trans_ratio = 0.8;
  o.inliers = 800;
  o.correction = C;
  return o;
}

}  // namespace

TEST(BaseReanchorArbiter, NeedsMultiFrameConsistencyBeforeAligning) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  const Eigen::Matrix4d C = transCorrection(0.10, 0.02);

  ReanchorDecision d1 = a.observe(obs(0.45, 0.80, C), cfg);
  EXPECT_EQ(d1.action, ReanchorAction::kHold);
  EXPECT_EQ(d1.confirm_streak, 1);

  ReanchorDecision d2 = a.observe(obs(0.46, 0.79, C), cfg);
  EXPECT_EQ(d2.action, ReanchorAction::kAlignSubmap);
  EXPECT_EQ(d2.confirm_streak, 2);
  EXPECT_NEAR(d2.correction(0, 3), 0.10, 1e-9);
  EXPECT_NEAR(d2.correction(1, 3), 0.02, 1e-9);
}

TEST(BaseReanchorArbiter, LargeCorrectionDropsSubmapAfterConfirmation) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  const Eigen::Matrix4d C = transCorrection(1.8, 0.0, 25.0);

  EXPECT_EQ(a.observe(obs(0.35, 0.82, C), cfg).action, ReanchorAction::kHold);
  ReanchorDecision d = a.observe(obs(0.36, 0.83, C), cfg);
  EXPECT_EQ(d.action, ReanchorAction::kDropSubmap);
}

TEST(BaseReanchorArbiter, NoGainOrTooLowSupportHolds) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  const Eigen::Matrix4d C = transCorrection(0.08, 0.0);

  // 优化收益不足: 不纠正.
  for (int i = 0; i < 4; ++i)
    EXPECT_EQ(a.observe(obs(0.70, 0.76, C), cfg).action, ReanchorAction::kHold);

  // 绝对支撑仍太低: 不足采信.
  a.reset();
  for (int i = 0; i < 4; ++i)
    EXPECT_EQ(a.observe(obs(0.10, 0.24, C), cfg).action, ReanchorAction::kHold);
}

TEST(BaseReanchorArbiter, RejectsDegenerateAndTimeLimitedSolutions) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  const Eigen::Matrix4d C = transCorrection(0.10, 0.0);

  ReanchorObservation deg = obs(0.40, 0.80, C);
  deg.degenerate = true;
  for (int i = 0; i < 3; ++i) {
    ReanchorDecision d = a.observe(deg, cfg);
    EXPECT_EQ(d.action, ReanchorAction::kHold);
    EXPECT_EQ(a.streak(), 0);
  }

  ReanchorObservation lim = obs(0.40, 0.80, C);
  lim.time_limited = true;
  EXPECT_EQ(a.observe(lim, cfg).action, ReanchorAction::kHold);

  ReanchorObservation deg_ratio = obs(0.40, 0.80, C);
  deg_ratio.trans_ratio = 0.01;
  EXPECT_EQ(a.observe(deg_ratio, cfg).action, ReanchorAction::kHold);
}

TEST(BaseReanchorArbiter, LargeRawTiltIsNotUsedAsCorrectionGate) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  // 纯底图 GICP 解带 30° solver tilt, 但机器人自身位移 0, yaw 0: 修正应用时
  // 由 planarReanchorCorrection 只取 yaw+平移, tilt 不进入子图, 因此不应被卡住.
  const Eigen::Matrix4d tilt = transCorrection(0.0, 0.0, 0.0, 30.0);
  ReanchorObservation o = obs(0.40, 0.85, tilt);
  o.robot_disp = 0.0;
  o.yaw_deg = 0.0;
  o.tilt_deg = 30.0;
  EXPECT_EQ(a.observe(o, cfg).action, ReanchorAction::kHold);
  EXPECT_EQ(a.observe(o, cfg).action, ReanchorAction::kAlignSubmap);

  a.reset();
  // 真正不可信的是跳变幅度, 不是 tilt 本身.
  const Eigen::Matrix4d jump = transCorrection(20.0, 0.0);
  ReanchorObservation oj = obs(0.30, 0.90, jump);
  oj.robot_disp = 20.0;
  oj.yaw_deg = 0.0;
  a.observe(oj, cfg);
  EXPECT_EQ(a.observe(oj, cfg).action, ReanchorAction::kHold);

  a.reset();
  const Eigen::Matrix4d spin = transCorrection(0.0, 0.0, 120.0);
  ReanchorObservation os = obs(0.30, 0.90, spin);
  os.robot_disp = 0.0;
  os.yaw_deg = 120.0;
  a.observe(os, cfg);
  EXPECT_EQ(a.observe(os, cfg).action, ReanchorAction::kHold);
}

TEST(BaseReanchorArbiter, InconsistentCorrectionsRestartConfirmation) {
  BaseReanchorArbiter a;
  auto cfg = testCfg();
  cfg.small_trans_m = 0.50;
  const Eigen::Matrix4d C1 = transCorrection(0.05, 0.0);
  const Eigen::Matrix4d C2 = transCorrection(0.35, 0.0);

  EXPECT_EQ(a.observe(obs(0.40, 0.80, C1), cfg).action, ReanchorAction::kHold);
  // 第二帧修正量跳变 (不一致): 重新累计, 不确认.
  ReanchorDecision d2 = a.observe(obs(0.40, 0.80, C2), cfg);
  EXPECT_EQ(d2.action, ReanchorAction::kHold);
  EXPECT_EQ(d2.confirm_streak, 1);
  // 第三帧与第二帧一致: 确认.
  ReanchorDecision d3 = a.observe(obs(0.40, 0.80, C2), cfg);
  EXPECT_EQ(d3.action, ReanchorAction::kAlignSubmap);
}

TEST(BaseReanchorArbiter, AllowsRepeatedCorrectionsAfterReset) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  const Eigen::Matrix4d C = transCorrection(0.10, 0.0);
  a.observe(obs(0.40, 0.80, C), cfg);
  ASSERT_EQ(a.observe(obs(0.40, 0.80, C), cfg).action, ReanchorAction::kAlignSubmap);
  // 修正后确认状态清零; 后续再漂移需重新多帧确认并可再次纠正.
  EXPECT_EQ(a.observe(obs(0.45, 0.80, C), cfg).action, ReanchorAction::kHold);
  EXPECT_EQ(a.observe(obs(0.45, 0.80, C), cfg).action, ReanchorAction::kAlignSubmap);
}

TEST(BaseReanchorArbiter, InvalidObservationResetsPendingConfirmation) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  const Eigen::Matrix4d C = transCorrection(0.10, 0.0);
  a.observe(obs(0.40, 0.80, C), cfg);
  ReanchorObservation bad;
  bad.valid = false;
  EXPECT_EQ(a.observe(bad, cfg).action, ReanchorAction::kHold);
  EXPECT_EQ(a.streak(), 0);
  EXPECT_EQ(a.observe(obs(0.40, 0.80, C), cfg).action, ReanchorAction::kHold);
}

TEST(SubmapStepPolicy, LargeCorrectionDropsInsteadOfDragging) {
  const SubmapStepCfg cfg{/*trigger_m=*/0.15, /*trigger_deg=*/1.5,
                          /*small_m=*/0.25, /*small_deg=*/3.0};
  // 正常的小修正允许刚性对齐.
  EXPECT_EQ(classifySubmapStep(true, true, 0.18, 2.0, cfg),
            SubmapStepAction::kRigidSmall);
  // 未接受/未收敛的帧不能拖子图.
  EXPECT_EQ(classifySubmapStep(false, true, 0.18, 2.0, cfg),
            SubmapStepAction::kNone);
  EXPECT_EQ(classifySubmapStep(true, false, 0.18, 2.0, cfg),
            SubmapStepAction::kNone);
  // 修正量未超过触发线: 不动.
  EXPECT_EQ(classifySubmapStep(true, true, 0.05, 0.5, cfg),
            SubmapStepAction::kNone);
  // 超过小修正上限: 丢弃重建而不是搬移.
  EXPECT_EQ(classifySubmapStep(true, true, 0.80, 5.0, cfg),
            SubmapStepAction::kDropRebuild);
  EXPECT_EQ(classifySubmapStep(true, true, 0.05, 10.0, cfg),
            SubmapStepAction::kDropRebuild);
}

TEST(MatcherCoverage, EvaluateCoverageUsesSameMetricAsMatch) {
  CloudType::Ptr target(new CloudType());
  for (int ix = 0; ix <= 40; ++ix) {
    for (int iy = 0; iy <= 40; ++iy) {
      PointType p;
      p.x = ix * 0.1f;
      p.y = iy * 0.1f;
      p.z = 1.0f;
      p.intensity = 0.0f;
      target->push_back(p);
    }
  }
  target->width = static_cast<uint32_t>(target->size());
  target->height = 1;

  ScanMatcherConfig cfg;
  cfg.voxel_resolution = 0.1;
  cfg.scan_voxel = 0.1;
  cfg.target_voxel = 0.1;
  cfg.inlier_dist = 0.2;
  cfg.match_z_filter = false;
  cfg.dynamic_filter = false;
  cfg.min_match_points = 1;
  cfg.min_coverage_points = 0;

  GicpMatcher matcher(nullptr, "gicp");
  matcher.configure(cfg);
  matcher.setTarget(target);

  PoseStamped aligned;
  aligned.trans = Eigen::Vector3d::Zero();
  aligned.rot = Eigen::Matrix3d::Identity();
  const double cov_aligned = matcher.evaluatePoseCoverage(target, aligned);
  ASSERT_GE(cov_aligned, 0.0);
  EXPECT_GT(cov_aligned, 0.9);

  PoseStamped shifted = aligned;
  shifted.trans = Eigen::Vector3d(5.0, 0.0, 0.0);
  const double cov_shifted = matcher.evaluatePoseCoverage(target, shifted);
  ASSERT_GE(cov_shifted, 0.0);
  EXPECT_LT(cov_shifted, 0.05);
}

TEST(BaseReanchorArbiter, PlanarCorrectionRemovesSolverTilt) {
  PoseStamped before;
  before.time = 1.0;
  before.trans = Eigen::Vector3d(1.0, 2.0, 0.3);
  before.rot = Eigen::Matrix3d::Identity();

  PoseStamped after;
  after.time = 2.0;
  after.trans = Eigen::Vector3d(1.2, 2.1, 0.35);
  after.rot = (Eigen::AngleAxisd(10.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
               Eigen::AngleAxisd(30.0 * M_PI / 180.0, Eigen::Vector3d::UnitX()))
                  .toRotationMatrix();

  const Eigen::Matrix4d C = planarReanchorCorrection(before, after);
  EXPECT_NEAR(detail::reanchorTiltAngleDeg(C.block<3, 3>(0, 0)), 0.0, 1e-9);
  EXPECT_NEAR(detail::reanchorRotAngleDeg(C.block<3, 3>(0, 0)), 10.0, 1e-6);
  // 修正后位置必须精确落在探测解上.
  const Eigen::Vector3d p = C.block<3, 3>(0, 0) * before.trans + C.block<3, 1>(0, 3);
  EXPECT_LT((p - after.trans).norm(), 1e-12);
}

TEST(BaseReanchorArbiter, YawOnlyCorrectionAtDistanceUsesRobotDisp) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  PoseStamped before;
  before.time = 1.0;
  before.trans = Eigen::Vector3d(50.0, 20.0, 0.0);
  before.rot = Eigen::Matrix3d::Identity();
  PoseStamped after = before;
  after.rot = Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ())
                  .toRotationMatrix();
  const Eigen::Matrix4d C = planarReanchorCorrection(before, after);
  // 世界系 C 的平移含 50m 杠杆臂, 但机器人自身位移为 0, yaw 3° 仍属小修正.
  ReanchorObservation o = obs(0.40, 0.80, C);
  o.robot_disp = 0.0;
  o.yaw_deg = 3.0;
  o.tilt_deg = 0.0;
  EXPECT_EQ(a.observe(o, cfg).action, ReanchorAction::kHold);
  EXPECT_EQ(a.observe(o, cfg).action, ReanchorAction::kAlignSubmap);
}

TEST(BaseReanchorArbiter, DropRequiresHighAbsoluteBaseSupport) {
  BaseReanchorArbiter a;
  auto cfg = testCfg();
  cfg.drop_min_after = 0.80;
  const Eigen::Matrix4d C = transCorrection(1.5, 0.0);
  ReanchorObservation o = obs(0.40, 0.65, C);
  o.robot_disp = 1.5;
  o.yaw_deg = 0.0;
  o.tilt_deg = 0.0;
  EXPECT_EQ(a.observe(o, cfg).action, ReanchorAction::kHold);
  EXPECT_EQ(a.observe(o, cfg).action, ReanchorAction::kHold);
}

TEST(BaseReanchorArbiter, BaseSupportCredibleRequiresValidProbe) {
  ReanchorObservation o = obs(0.90, 0.91, transCorrection(0.01, 0.0));
  EXPECT_TRUE(baseSupportCredible(o, 0.85));
  o.degenerate = true;
  EXPECT_FALSE(baseSupportCredible(o, 0.85));
  o.degenerate = false;
  o.base_before = 0.84;
  EXPECT_FALSE(baseSupportCredible(o, 0.85));
}

TEST(BaseReanchorArbiter, SignFlipIsNotConsistent) {
  BaseReanchorArbiter a;
  const auto cfg = testCfg();
  const Eigen::Matrix4d cp = transCorrection(0.0, 0.0, 3.0);
  const Eigen::Matrix4d cm = transCorrection(0.0, 0.0, -3.0);
  ReanchorObservation op = obs(0.40, 0.80, cp);
  op.robot_disp = 0.0;
  op.yaw_deg = 3.0;
  op.robot_dxy.setZero();
  op.has_robot_dxy = true;
  ReanchorObservation om = obs(0.40, 0.80, cm);
  om.robot_disp = 0.0;
  om.yaw_deg = -3.0;
  om.robot_dxy.setZero();
  om.has_robot_dxy = true;

  EXPECT_EQ(a.observe(op, cfg).action, ReanchorAction::kHold);
  ReanchorDecision d2 = a.observe(om, cfg);
  EXPECT_EQ(d2.action, ReanchorAction::kHold);
  EXPECT_EQ(d2.confirm_streak, 1);
  // 第三帧与第二帧同号: 才允许确认.
  EXPECT_EQ(a.observe(om, cfg).action, ReanchorAction::kAlignSubmap);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
