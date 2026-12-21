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
#include <string>
#include "algorithms/localization/elevator_2d_gate.h"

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

// 总开关 localization.use_2d_assist=false: 无论 elevator.mode 配成什么都强制 none.
TEST(ElevatorGate, MasterSwitchOffForcesNone) {
    for (const char* raw : {"none", "amcl", "amcl_primary", "ndt", "unknown"}) {
        bool recognized = true;
        EXPECT_EQ(effectiveElevator2dMode(false, raw, &recognized), Elevator2dMode::None) << raw;
    }
    // 总开关打开时沿用原有解析与告警语义.
    bool recognized = false;
    EXPECT_EQ(effectiveElevator2dMode(true, "", &recognized), Elevator2dMode::Amcl);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(effectiveElevator2dMode(true, "amcl_primary", &recognized), Elevator2dMode::AmclPrimary);
    EXPECT_TRUE(recognized);
    EXPECT_EQ(effectiveElevator2dMode(true, "bad", &recognized), Elevator2dMode::Amcl);
    EXPECT_FALSE(recognized);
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
        // 3D 已健康: 立即关闭, 3D 接管
        EXPECT_FALSE(g.feedAllowed(true, 20.0));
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

// 应用层关闭时 3D 还没恢复 (刚出舱门): 2D 位姿继续提供, 直到 3D 健康.
TEST(ElevatorGate, HandoverWaitsFor3d) {
    Elevator2dGate g;
    g.onAreaType(1, 10.0, kTimeout);
    g.onAreaType(0, 50.0, kTimeout);
    EXPECT_EQ(g.phase, Elevator2dPhase::Handover);
    EXPECT_TRUE(g.feedAllowed(false, 50.5));
    EXPECT_TRUE(g.feedAllowed(false, 51.5));
    EXPECT_FALSE(g.feedAllowed(true, 52.0)) << "3D 恢复健康 -> 3D 接管";
    EXPECT_EQ(g.phase, Elevator2dPhase::Off);
    EXPECT_FALSE(g.feedAllowed(false, 52.1));
}

// 3D 一直没恢复: 超时后也停 (以应用层为准).
TEST(ElevatorGate, HandoverTimesOut) {
    Elevator2dGate g;
    g.onAreaType(1, 10.0, kTimeout);
    g.onAreaType(0, 50.0, kTimeout);
    EXPECT_TRUE(g.feedAllowed(false, 52.9));
    EXPECT_FALSE(g.feedAllowed(false, 53.0));
    EXPECT_EQ(g.phase, Elevator2dPhase::Off);
}

// 交接期间应用层又发了 1 (比如退了一半又进梯): 回到打开, 取消交接.
TEST(ElevatorGate, OnDuringHandoverReactivates) {
    Elevator2dGate g;
    g.onAreaType(1, 10.0, kTimeout);
    g.onAreaType(0, 50.0, kTimeout);
    ASSERT_TRUE(g.feedAllowed(false, 51.0));
    EXPECT_TRUE(g.onAreaType(1, 51.5, kTimeout));
    EXPECT_EQ(g.phase, Elevator2dPhase::Active);
    EXPECT_TRUE(g.feedAllowed(true, 60.0));
    EXPECT_TRUE(g.feedAllowed(true, 400.0)) << "交接已取消, 不受原来的截止时刻约束";
}

// 下一次乘梯: 重新打开后重复同样的流程.
TEST(ElevatorGate, NextRideWorksAgain) {
    Elevator2dGate g;
    g.onAreaType(1, 10.0, kTimeout);
    g.onAreaType(0, 50.0, kTimeout);
    g.feedAllowed(true, 51.0);
    ASSERT_EQ(g.phase, Elevator2dPhase::Off);
    EXPECT_TRUE(g.onAreaType(1, 100.0, kTimeout));
    EXPECT_TRUE(g.feedAllowed(false, 101.0));
    EXPECT_DOUBLE_EQ(g.active_since, 100.0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
