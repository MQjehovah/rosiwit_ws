// test/test_elevator_gate.cpp
//
// 电梯期间 2D 激光定位 (AMCL) 的开关 (include/algorithms/localization/elevator_2d_gate.h, 2026-12-05).
//
// 需求: AMCL 只在电梯附近打开, 由应用层的 lift_type 控制; 维持进梯 / 乘梯 / 退梯期间的定位;
// 退梯完成后 2D 定位不再继续, 3D 接管.
//
// 协议 (旧 xz_3d_slam 的 lift_type, std_msgs/String): 纯数字或 JSON {"area_type": N};
//   1 = 电梯前准备点 (打开); 0 = 出梯后到达电梯前的点 (关闭); -1 = 正常 (关闭).
#include <gtest/gtest.h>
#include <cmath>
#include <string>
#include "algorithms/localization/elevator_2d_gate.h"
#include "algorithms/localization/elevator_handover.h"

using namespace rosiwit_slam;

namespace {
constexpr double kTimeout = 3.0;
}  // namespace

// ---- 解析 ----

// 纯数字与 JSON 两种写法都认 (旧实现支持这两种).
TEST(ElevatorGate, ParsesPlainNumberAndJson) {
    int a = 99;
    ASSERT_TRUE(parseAreaType("1", a));
    EXPECT_EQ(a, 1);
    ASSERT_TRUE(parseAreaType(" -1 ", a));
    EXPECT_EQ(a, -1);
    ASSERT_TRUE(parseAreaType("0", a));
    EXPECT_EQ(a, 0);
    ASSERT_TRUE(parseAreaType("{\"area_type\":1}", a));
    EXPECT_EQ(a, 1);
    ASSERT_TRUE(parseAreaType("{\"area_type\": 0, \"floor\": 3}", a));
    EXPECT_EQ(a, 0);
    ASSERT_TRUE(parseAreaType("{\"area_type\":-1}", a));
    EXPECT_EQ(a, -1);
}

// 解析不了 (空串 / 没有这个键 / 冒号后不是整数): 返回 false, 不改动原值.
TEST(ElevatorGate, RejectsGarbage) {
    int a = 7;
    EXPECT_FALSE(parseAreaType("", a));
    EXPECT_FALSE(parseAreaType("   ", a));
    EXPECT_FALSE(parseAreaType("{\"floor\": 3}", a));
    EXPECT_FALSE(parseAreaType("{\"area_type\": \"x\"}", a));
    EXPECT_FALSE(parseAreaType("abc", a));
    EXPECT_EQ(a, 7);
}

// ---- localization.elevator.mode (2026-12-10): none | amcl | amcl_primary ----
// amcl          = 之前的行为: AMCL 只经绝对约束喂核心, 3D 主导
// amcl_primary  = 电梯期间 2D 主输出 (3D 影子, 出梯后 3D 接管)

// 没写 mode = amcl: 老配置行为不变, 不告警.
TEST(ElevatorGate, ModeDefaultsToAmcl) {
    bool recognized = false;
    EXPECT_EQ(parseElevator2dMode("", &recognized), Elevator2dMode::Amcl);
    EXPECT_TRUE(recognized);
}

// 三个已知值 (+ 2026-12-21 试验模式 ndt).
TEST(ElevatorGate, ParsesKnownModes) {
    bool recognized = false;
    EXPECT_EQ(parseElevator2dMode("none", &recognized), Elevator2dMode::None);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(parseElevator2dMode("amcl", &recognized), Elevator2dMode::Amcl);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(parseElevator2dMode("amcl_primary", &recognized), Elevator2dMode::AmclPrimary);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(parseElevator2dMode(" ndt ", &recognized), Elevator2dMode::Ndt);
    EXPECT_TRUE(recognized);
}

// 写错的值: 按 amcl (之前的行为) 处理, 但调用方能发现并告警.
TEST(ElevatorGate, UnknownModeFallsBackToAmcl) {
    for (const char* bad : {"primary2d", "AMCL", "amcl-primary", "2d"}) {
        bool recognized = true;
        EXPECT_EQ(parseElevator2dMode(bad, &recognized), Elevator2dMode::Amcl) << bad;
        EXPECT_FALSE(recognized) << bad;
    }
}

// AMCL 与 NDT 是两条独立的线: 关闭 AMCL 只禁用 amcl/amcl_primary, 不影响 NDT;
// 关闭 NDT 只禁用 ndt, 不影响 AMCL. provider 在场景内二选一.
TEST(ElevatorGate, LinesAreIndependent) {
    bool recognized = true;
    // amcl.enabled=false, ndt.enabled=true: ndt 仍然生效.
    EXPECT_EQ(effectiveElevator2dMode(false, true, "amcl", &recognized), Elevator2dMode::None);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(effectiveElevator2dMode(false, true, "amcl_primary", &recognized), Elevator2dMode::None);
    EXPECT_EQ(effectiveElevator2dMode(false, true, "ndt", &recognized), Elevator2dMode::Ndt);
    EXPECT_TRUE(recognized);
    // ndt.enabled=false, amcl.enabled=true: amcl 仍然生效.
    EXPECT_EQ(effectiveElevator2dMode(true, false, "ndt", &recognized), Elevator2dMode::None);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(effectiveElevator2dMode(true, false, "amcl", &recognized), Elevator2dMode::Amcl);
    EXPECT_EQ(effectiveElevator2dMode(true, false, "amcl_primary", &recognized), Elevator2dMode::AmclPrimary);
    EXPECT_EQ(effectiveElevator2dMode(false, false, "ndt", &recognized), Elevator2dMode::None);
    EXPECT_EQ(effectiveElevator2dMode(false, false, "amcl", &recognized), Elevator2dMode::None);
    // 两条线都开时沿用原有解析与告警语义.
    recognized = false;
    EXPECT_EQ(effectiveElevator2dMode(true, true, "", &recognized), Elevator2dMode::Amcl);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(effectiveElevator2dMode(true, true, "amcl_primary", &recognized), Elevator2dMode::AmclPrimary);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(effectiveElevator2dMode(true, true, "bad", &recognized), Elevator2dMode::Amcl);
    EXPECT_FALSE(recognized);
    EXPECT_EQ(effectiveElevator2dMode(true, true, "none", &recognized), Elevator2dMode::None);
    EXPECT_TRUE(recognized);
}

// provider 新键优先, 缺省回落到旧 mode; 都缺省保持 amcl.
TEST(ElevatorGate, ResolvesProviderWithLegacyModeFallback) {
    EXPECT_EQ(resolveElevatorProviderName("ndt", "amcl"), "ndt");
    EXPECT_EQ(resolveElevatorProviderName("", "ndt"), "ndt");
    EXPECT_EQ(resolveElevatorProviderName("", "amcl_primary"), "amcl_primary");
    EXPECT_EQ(resolveElevatorProviderName("", ""), "amcl");
    // 新键写 amcl 而旧 mode 仍写 amcl_primary: 保留主模式语义.
    EXPECT_EQ(resolveElevatorProviderName("amcl", "amcl_primary"), "amcl_primary");
}

// NDT 扫描来源: 2d_laser (/scan) | 3d_projection (压扁 3D 点云, 默认).
TEST(ElevatorGate, ParsesNdtSource) {
    bool recognized = false;
    EXPECT_EQ(parseNdtSource("2d_laser", &recognized), NdtSource::Laser2d);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(parseNdtSource(" 3d_projection ", &recognized), NdtSource::Projected3d);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(parseNdtSource("", &recognized), NdtSource::Projected3d);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(parseNdtSource("scan", &recognized), NdtSource::Projected3d);
    EXPECT_FALSE(recognized);
    EXPECT_STREQ(ndtSourceName(NdtSource::Laser2d), "2d_laser");
    EXPECT_STREQ(ndtSourceName(NdtSource::Projected3d), "3d_projection");
}

// none 不开 2D 定位步骤; amcl / amcl_primary / ndt 都开; 只有 amcl_primary 切核心的 2D 主模式.
// AMCL 粒子滤波只服务 amcl / amcl_primary; ndt 是另一条来源 (压扁 3D 点云 + NDT), 不算 AMCL.
TEST(ElevatorGate, ModeCapabilities) {
    EXPECT_FALSE(elevator2dEnabled(Elevator2dMode::None));
    EXPECT_TRUE(elevator2dEnabled(Elevator2dMode::Amcl));
    EXPECT_TRUE(elevator2dEnabled(Elevator2dMode::AmclPrimary));
    EXPECT_TRUE(elevator2dEnabled(Elevator2dMode::Ndt));
    EXPECT_FALSE(elevator2dUsesAmcl(Elevator2dMode::None));
    EXPECT_TRUE(elevator2dUsesAmcl(Elevator2dMode::Amcl));
    EXPECT_TRUE(elevator2dUsesAmcl(Elevator2dMode::AmclPrimary));
    EXPECT_FALSE(elevator2dUsesAmcl(Elevator2dMode::Ndt));
    EXPECT_FALSE(elevator2dUsesNdt(Elevator2dMode::None));
    EXPECT_FALSE(elevator2dUsesNdt(Elevator2dMode::Amcl));
    EXPECT_FALSE(elevator2dUsesNdt(Elevator2dMode::AmclPrimary));
    EXPECT_TRUE(elevator2dUsesNdt(Elevator2dMode::Ndt));
    EXPECT_FALSE(elevator2dIsPrimary(Elevator2dMode::None));
    EXPECT_FALSE(elevator2dIsPrimary(Elevator2dMode::Amcl));
    EXPECT_TRUE(elevator2dIsPrimary(Elevator2dMode::AmclPrimary));
    EXPECT_FALSE(elevator2dIsPrimary(Elevator2dMode::Ndt));
    EXPECT_STREQ(elevator2dModeName(Elevator2dMode::Ndt), "ndt");
    EXPECT_STREQ(elevator2dModeName(Elevator2dMode::AmclPrimary), "amcl_primary");
}

// 2D 主模式下核心的 confidence 被强制成高值, ROS1 侧"3D 健康"判断不能代表 2D 该不该喂:
// 只有 amcl_primary 要按"3D 不健康"处理 (每次滤波器更新都喂), 否则主输出会停在旧位姿上.
TEST(ElevatorGate, PrimaryModeIgnores3dHealth) {
    EXPECT_FALSE(elevator2dTreats3dAsUnhealthy(Elevator2dMode::None));
    EXPECT_FALSE(elevator2dTreats3dAsUnhealthy(Elevator2dMode::Amcl));
    EXPECT_TRUE(elevator2dTreats3dAsUnhealthy(Elevator2dMode::AmclPrimary));
    EXPECT_FALSE(elevator2dTreats3dAsUnhealthy(Elevator2dMode::Ndt));
}

// ---- 开关 ----

// 默认关闭; 到达电梯前准备点 (1) 打开.
TEST(ElevatorGate, OpensAtPreparationPoint) {
    Elevator2dGate g;
    EXPECT_FALSE(g.running());
    EXPECT_FALSE(g.feedAllowed(false, 0.0));
    EXPECT_TRUE(g.onAreaType(1, 10.0, kTimeout));
    EXPECT_EQ(g.phase, Elevator2dPhase::Active);
    EXPECT_TRUE(g.running());
    EXPECT_TRUE(g.feedAllowed(false, 10.0));     // 3D 不健康 (在轿厢里): 由 2D 支撑
    EXPECT_TRUE(g.feedAllowed(true, 10.0));      // 3D 健康时也运行 (提供策略由上层按健康与否决定)
}

// 重复收到 1 不重复触发"打开".
TEST(ElevatorGate, RepeatedOnIsNoop) {
    Elevator2dGate g;
    g.onAreaType(1, 10.0, kTimeout);
    EXPECT_FALSE(g.onAreaType(1, 11.0, kTimeout));
    EXPECT_DOUBLE_EQ(g.active_since, 10.0);
}

// 乘梯期间正常状态之外的消息不改变开关: 只有 1 打开, 其它值关闭.
TEST(ElevatorGate, ZeroAndMinusOneBothClose) {
    for (int off : {0, -1}) {
        Elevator2dGate g;
        g.onAreaType(1, 10.0, kTimeout);
        ASSERT_TRUE(g.onAreaType(off, 20.0, kTimeout));
        EXPECT_EQ(g.phase, Elevator2dPhase::Handover);
        // 核心已确认接管: 关闭, 3D 接管
        EXPECT_FALSE(g.feedAllowed(false, 20.0));
        EXPECT_EQ(g.phase, Elevator2dPhase::Off);
        EXPECT_FALSE(g.running());
    }
}

// 没打开过的时候收到 0 / -1: 保持关闭 (不进入交接).
TEST(ElevatorGate, OffStaysOff) {
    Elevator2dGate g;
    EXPECT_FALSE(g.onAreaType(-1, 10.0, kTimeout));
    EXPECT_FALSE(g.onAreaType(0, 11.0, kTimeout));
    EXPECT_EQ(g.phase, Elevator2dPhase::Off);
    EXPECT_FALSE(g.feedAllowed(false, 11.0));
}

// ---- 交接 ----

// 应用层关闭时 3D 还没恢复 (刚出舱门): 2D 位姿继续提供. 交接是否完成由核心确认
// (连续 15 帧 3D 稳定且与 2D 一致), 不再由 ROS 侧"一次 3D 健康"或固定超时推断 (E01).
TEST(ElevatorGate, HandoverWaitsForCoreConfirmation) {
    Elevator2dGate g;
    g.onAreaType(1, 10.0, kTimeout);
    g.onAreaType(0, 50.0, kTimeout);
    EXPECT_EQ(g.phase, Elevator2dPhase::Handover);
    EXPECT_TRUE(g.feedAllowed(true, 50.5));
    EXPECT_TRUE(g.feedAllowed(true, 51.5));
    EXPECT_TRUE(g.feedAllowed(true, 400.0)) << "核心没确认接管就一直提供, 不靠固定超时推断成功";
    EXPECT_FALSE(g.feedAllowed(false, 401.0)) << "核心确认接管 (或超时退出) -> 关闭";
    EXPECT_EQ(g.phase, Elevator2dPhase::Off);
    EXPECT_FALSE(g.feedAllowed(true, 401.1));
}

// 交接期间应用层又发了 1 (比如退了一半又进梯): 回到打开, 取消交接.
TEST(ElevatorGate, OnDuringHandoverReactivates) {
    Elevator2dGate g;
    g.onAreaType(1, 10.0, kTimeout);
    g.onAreaType(0, 50.0, kTimeout);
    ASSERT_TRUE(g.feedAllowed(true, 51.0));
    EXPECT_TRUE(g.onAreaType(1, 51.5, kTimeout));
    EXPECT_EQ(g.phase, Elevator2dPhase::Active);
    EXPECT_TRUE(g.feedAllowed(false, 60.0));
    EXPECT_TRUE(g.feedAllowed(false, 400.0)) << "交接已取消, 不受原来的截止时刻约束";
}

// 下一次乘梯: 重新打开后重复同样的流程.
TEST(ElevatorGate, NextRideWorksAgain) {
    Elevator2dGate g;
    g.onAreaType(1, 10.0, kTimeout);
    g.onAreaType(0, 50.0, kTimeout);
    g.feedAllowed(false, 51.0);
    ASSERT_EQ(g.phase, Elevator2dPhase::Off);
    EXPECT_TRUE(g.onAreaType(1, 100.0, kTimeout));
    EXPECT_TRUE(g.feedAllowed(false, 101.0));
    EXPECT_DOUBLE_EQ(g.active_since, 100.0);
}

// ---- 2D 位姿回滚/拒绝 initialpose 的保护门槛 (2026-12-21 140045E5 现场) ----
// 事故: 电梯门控 gate=off 时 AMCL 只是后台维护, 已漂到 170m 外 (expl=0.341);
// 核心刚用 /relocation 正确重锁 (-228,-69), 播种保护却按写死的 cur_expl>=0.30 判定
// "新位姿错了", 调 applyInitPose 把核心强写回 AMCL 的漂移位姿 -> INIT/LOST.
// 回滚是直接写核心位姿的通道: 只允许在电梯 2D 门控真正开启、且 2D 证据过配置门槛时发生.
TEST(ElevatorGate, RollbackBlockedWhenGateOffEvenIfOldExplainedRuleFires) {
    Elevator2dOverrideInput in;
    in.gate_active = false;          // 电梯门控 Off: 后台维护态
    in.seed_is_jump = true;
    in.seeded = true;
    in.ready = true;
    in.prev_valid = true;
    in.updates = 20;
    in.min_updates = 5;
    in.cur_explained = 0.341;        // 旧规则 0.341 >= 0.30 会触发
    in.min_explained = 0.4;
    in.cluster_weight = 1.0;
    in.min_cluster_weight = 0.2;
    in.cand_explained = 0.018;
    EXPECT_FALSE(shouldRollbackInitialPose(in));
    EXPECT_FALSE(shouldRejectInitialPose(in));
}

TEST(ElevatorGate, RollbackBlockedWhenBelowConfiguredExplainedGate) {
    Elevator2dOverrideInput in;
    in.gate_active = true;
    in.seed_is_jump = true;
    in.seeded = true;
    in.ready = true;
    in.prev_valid = true;
    in.updates = 20;
    in.cur_explained = 0.341;        // < min_explained(0.4)
    in.min_explained = 0.4;
    in.cluster_weight = 1.0;
    in.cand_explained = 0.018;
    EXPECT_FALSE(shouldRollbackInitialPose(in));
}

TEST(ElevatorGate, RollbackBlockedWhenClusterWeightLow) {
    Elevator2dOverrideInput in;
    in.gate_active = true;
    in.seed_is_jump = true;
    in.seeded = true;
    in.ready = true;
    in.prev_valid = true;
    in.updates = 20;
    in.cur_explained = 0.9;
    in.min_explained = 0.4;
    in.cluster_weight = 0.05;        // < min_cluster_weight(0.2)
    in.min_cluster_weight = 0.2;
    in.cand_explained = 0.01;
    EXPECT_FALSE(shouldRollbackInitialPose(in));
}

TEST(ElevatorGate, RollbackBlockedUntilEnoughUpdates) {
    Elevator2dOverrideInput in;
    in.gate_active = true;
    in.seed_is_jump = true;
    in.seeded = true;
    in.ready = true;
    in.prev_valid = true;
    in.updates = 2;                  // < min_updates(5)
    in.min_updates = 5;
    in.cur_explained = 0.9;
    in.cluster_weight = 1.0;
    in.cand_explained = 0.01;
    EXPECT_FALSE(shouldRollbackInitialPose(in));
}

TEST(ElevatorGate, RollbackAllowedWhenGateOnAnd2dEvidenceStrong) {
    Elevator2dOverrideInput in;
    in.gate_active = true;
    in.seed_is_jump = true;
    in.seeded = true;
    in.ready = true;
    in.prev_valid = true;
    in.updates = 20;
    in.min_updates = 5;
    in.cur_explained = 0.9;
    in.min_explained = 0.4;
    in.cluster_weight = 0.9;
    in.min_cluster_weight = 0.2;
    in.cand_explained = 0.05;        // < 0.70 * 0.9
    EXPECT_TRUE(shouldRollbackInitialPose(in));
}

TEST(ElevatorGate, RollbackBlockedWhenCandidateExplainedComparable) {
    Elevator2dOverrideInput in;
    in.gate_active = true;
    in.seed_is_jump = true;
    in.seeded = true;
    in.ready = true;
    in.prev_valid = true;
    in.updates = 20;
    in.min_updates = 5;
    in.cur_explained = 0.9;
    in.min_explained = 0.4;
    in.cluster_weight = 0.9;
    in.min_cluster_weight = 0.2;
    in.cand_explained = 0.8;         // 未低于 0.70 * 0.9 = 0.63
    EXPECT_FALSE(shouldRollbackInitialPose(in));
}

TEST(ElevatorGate, InitialPoseGuardDoesNotTrustBackground2d) {
    Elevator2dOverrideInput in;
    in.gate_active = false;
    in.ready = true;
    in.prev_valid = true;
    in.updates = 20;
    in.cur_explained = 0.9;
    in.cluster_weight = 1.0;
    in.cand_explained = 0.01;
    EXPECT_FALSE(shouldRejectInitialPose(in));
}

TEST(ElevatorGate, InitialPoseGuardRejectsWhenElevator2dStrong) {
    Elevator2dOverrideInput in;
    in.gate_active = true;
    in.ready = true;
    in.prev_valid = true;
    in.updates = 20;
    in.cur_explained = 0.9;
    in.cluster_weight = 1.0;
    in.cand_explained = 0.01;
    EXPECT_TRUE(shouldRejectInitialPose(in));
}

// ---- 核心交接判定 (elevator_handover.h, E01/E10) ----
// 出梯后核心自己判断 3D 是否已接管: 连续 confirm_frames 帧 3D 稳定 (收敛+被接收+达到恢复线),
// 且有 2D 时与同一时刻的 2D 一致; 单帧高分不能结束交接; 等待超过 handover_timeout 是"超时",
// 不是"接管成功".

TEST(ElevatorHandover, SingleGoodFrameDoesNotTakeOver) {
    ElevatorHandoverConfig c;
    int good = 0;
    ElevatorHandoverInput in;
    in.threed_good = true;
    EXPECT_EQ(elevatorHandoverStep(good, 0.1, in, c), ElevatorHandoverOutcome::kNone);
    EXPECT_EQ(good, 1);
}

TEST(ElevatorHandover, FifteenConsistentFramesTakeOver) {
    ElevatorHandoverConfig c;
    int good = 0;
    ElevatorHandoverInput in;
    in.threed_good = true;
    in.have_2d = true;
    in.dxy = 0.10;
    in.dyaw_deg = 1.0;
    for (int i = 0; i < 14; ++i) {
        EXPECT_EQ(elevatorHandoverStep(good, 0.1 * (i + 1), in, c), ElevatorHandoverOutcome::kNone)
                  << "frame " << i;
    }
    EXPECT_EQ(good, 14);
    EXPECT_EQ(elevatorHandoverStep(good, 1.5, in, c), ElevatorHandoverOutcome::kTakenOver);
    EXPECT_EQ(good, 15);
}

// 3D 与 2D 不一致 (比如 3D 锁到隔壁的相似结构): 不能当作接管, 计数清零.
TEST(ElevatorHandover, Inconsistent2dResetsStreak) {
    ElevatorHandoverConfig c;
    int good = 0;
    ElevatorHandoverInput in;
    in.threed_good = true;
    in.have_2d = true;
    in.dxy = 0.05;
    in.dyaw_deg = 0.5;
    for (int i = 0; i < 3; ++i) elevatorHandoverStep(good, 0.1 * (i + 1), in, c);
    ASSERT_EQ(good, 3);
    in.dxy = 0.50;   // > max_dxy (0.30)
    EXPECT_EQ(elevatorHandoverStep(good, 0.4, in, c), ElevatorHandoverOutcome::kNone);
    EXPECT_EQ(good, 0);
    // 航向不一致同样清零
    in.dxy = 0.05;
    in.dyaw_deg = 5.0;
    EXPECT_EQ(elevatorHandoverStep(good, 0.5, in, c), ElevatorHandoverOutcome::kNone);
    EXPECT_EQ(good, 0);
}

TEST(ElevatorHandover, TimeoutWithout3d) {
    ElevatorHandoverConfig c;
    int good = 0;
    ElevatorHandoverInput weak;
    EXPECT_EQ(elevatorHandoverStep(good, 2.9, weak, c), ElevatorHandoverOutcome::kNone);
    EXPECT_EQ(good, 0);
    EXPECT_EQ(elevatorHandoverStep(good, 3.0, weak, c), ElevatorHandoverOutcome::kTimedOut);
}

// 没有 2D 可比 (NDT 出舱后不再解释扫描): 3D 自身的连续稳定就是证据.
TEST(ElevatorHandover, No2dUses3dOnly) {
    ElevatorHandoverConfig c;
    int good = 0;
    ElevatorHandoverInput in;
    in.threed_good = true;
    in.have_2d = false;
    in.dxy = 9.0;       // 无 2D 时这两个值无意义
    in.dyaw_deg = 90.0;
    for (int i = 0; i < 14; ++i) elevatorHandoverStep(good, 0.1 * (i + 1), in, c);
    EXPECT_EQ(elevatorHandoverStep(good, 1.5, in, c), ElevatorHandoverOutcome::kTakenOver);
}

// 超时之后 3D 才稳定下来: 仍按"已接管"结束, 不被超时抢跑.
TEST(ElevatorHandover, TakenOverWinsOverTimeout) {
    ElevatorHandoverConfig c;
    int good = 14;
    ElevatorHandoverInput in;
    in.threed_good = true;
    EXPECT_EQ(elevatorHandoverStep(good, 10.0, in, c), ElevatorHandoverOutcome::kTakenOver);
}

// 2D 主模式的 2D 断流: 距最近一次新鲜 2D 超过 handover_timeout 才算过期; 从未有过 2D 也算过期.
TEST(ElevatorHandover, Primary2dExpiry) {
    EXPECT_FALSE(elevator2dExpired(10.0, 7.5, 3.0));
    EXPECT_TRUE(elevator2dExpired(10.0, 6.9, 3.0));
    EXPECT_TRUE(elevator2dExpired(10.0, -1.0, 3.0));
}

TEST(ElevatorHandover, ElevatorDiagDefaultsToZero) {
    ElevatorDiag d;
    EXPECT_EQ(d.phase, 0);
    EXPECT_EQ(d.handover_good, 0);
    EXPECT_EQ(d.handover_result, 0);
    EXPECT_FALSE(d.primary);
    EXPECT_EQ(d.abs_recv, 0u);
    EXPECT_EQ(d.abs_gate, 0u);
    EXPECT_EQ(d.abs_applied, 0u);
    EXPECT_EQ(d.abs_stale_dropped, 0u);
}

// ---- 观测质量分级 (E09): 跟踪级观测的协方差放大到不构成"强锚" ----
TEST(ElevatorGate, InflateToTrackingGradeKeepsShapeAndExceedsStrong) {
    // 平面 sigma 0.05 / 航向 sigma 0.04: 本会当强锚 (<= strong 0.15 / 0.06)
    PlanarCov2 c;
    c.xx = 0.0025; c.xy = 0.0; c.yy = 0.0025; c.yaw = 0.0016;
    const PlanarCov2 out = inflateToTrackingGrade(c, 0.15, 0.06);
    EXPECT_NEAR(std::sqrt(out.xx), 0.225, 1e-9);
    EXPECT_NEAR(std::sqrt(out.yy), 0.225, 1e-9);
    EXPECT_DOUBLE_EQ(out.xy, 0.0);
    EXPECT_NEAR(std::sqrt(out.yaw), 0.09, 1e-9);

    // 各向异性: 形状保持 (比例不变), 最大方向 sigma 抬到 1.5*strong
    PlanarCov2 a;
    a.xx = 0.0025; a.xy = 0.0; a.yy = 0.04; a.yaw = 0.0016;   // sigma 0.05 / 0.2
    const PlanarCov2 oa = inflateToTrackingGrade(a, 0.15, 0.06);
    EXPECT_NEAR(std::sqrt(oa.yy), 0.225, 1e-9);
    EXPECT_NEAR(oa.xx / oa.yy, a.xx / a.yy, 1e-6);

    // 平面已经比 1.5*strong 松 (sigma 0.3): 平面不动, 只抬航向
    PlanarCov2 b;
    b.xx = 0.09; b.xy = 0.0; b.yy = 0.09; b.yaw = 0.0016;
    const PlanarCov2 ob = inflateToTrackingGrade(b, 0.15, 0.06);
    EXPECT_DOUBLE_EQ(ob.xx, 0.09);
    EXPECT_NEAR(std::sqrt(ob.yaw), 0.09, 1e-9);

    // 强锚功能关闭 (任一 strong <= 0): 原样返回
    const PlanarCov2 oz = inflateToTrackingGrade(c, 0.0, 0.06);
    EXPECT_DOUBLE_EQ(oz.xx, c.xx);
    EXPECT_DOUBLE_EQ(oz.yaw, c.yaw);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
