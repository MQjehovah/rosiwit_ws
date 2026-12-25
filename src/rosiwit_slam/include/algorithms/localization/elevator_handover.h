// include/algorithms/localization/elevator_handover.h
//
// 电梯出梯交接的判定 (纯函数, 便于单测: test_elevator_gate.cpp).
//
// 背景 (2026-12-25 E01/E10): 应用层发 lift_type=0 说"出梯完成"时, 3D 定位不一定已经恢复
// (刚出舱门时还在轿厢里). 旧实现两头各判各的:
//   ROS 侧: 一次"3D 健康"或固定 handover_timeout (3s) 到期就停止提供 2D;
//   核心侧: 收到关闭就立即退出电梯模式, 普通区域直接忽略 2D 观测 (只剩走廊弱轴).
// 结果 3D 还没接上, 2D 已经停了 —— 出梯定位空窗. 2D 主模式下反过来: ROS 停发后核心还在等
// "新鲜 2D 与 3D 连续 15 帧一致", 2D 一过期每帧清计数并回 INIT, 永远等不到.
//
// 现在**核心统一拥有交接状态**: 应用层的关闭只是"请求退出"; 接管要连续 confirm_frames 帧
// 3D 稳定 (收敛 + 被接收 + 达到恢复线), 且有 2D 时与同一时刻的 2D 一致 —— 单帧高分不能关闭.
// 等待超过 handover_timeout 是"超时降级" (有明确状态), 不是"接管成功".
#pragma once
#include <algorithm>
#include <cstdint>

namespace rosiwit_slam {

/// 一帧的交接证据.
struct ElevatorHandoverInput {
    bool threed_good = false;    // 本帧 3D: 收敛 + 被接收 + fitness >= 恢复线
    bool have_2d = false;        // 有未过期的 2D 位姿可与 3D 比较
    double dxy = 1e9;            // 3D 与 2D 的平面距离 (m), have_2d 时有效
    double dyaw_deg = 1e9;       // 3D 与 2D 的航向差 (deg), have_2d 时有效
};

struct ElevatorHandoverConfig {
    double handover_timeout = 3.0;   // 请求退出后最多等这么久 (s), 与 localization.elevator.handover_timeout 同一个键
    int confirm_frames = 15;         // 3D 连续稳定帧数 (同 amcl_primary 原有判据: 0.3m / 3deg)
    double max_dxy = 0.30;           // 3D 与 2D 的一致性门限 (m)
    double max_dyaw_deg = 3.0;       //   同上 (deg)
};

enum class ElevatorHandoverOutcome : int { kNone = 0, kTakenOver = 1, kTimedOut = 2 };

/// 本帧 3D 是否"稳定且与 2D 一致". 没有 2D 可比时 (NDT 出舱后不再解释扫描),
/// 3D 自身的稳定就是证据.
inline bool elevatorThreedConsistent(const ElevatorHandoverInput& in,
                                     const ElevatorHandoverConfig& c) {
    if (!in.threed_good) return false;
    if (!in.have_2d) return true;
    return in.dxy <= c.max_dxy && in.dyaw_deg <= c.max_dyaw_deg;
}

/// 推进一步交接. good = 连续一致帧数 (调用方持有). 先判接管再判超时:
/// 超时之后 3D 才稳定下来仍算"已接管", 不被超时抢跑.
inline ElevatorHandoverOutcome elevatorHandoverStep(int& good, double since_exit,
                                                    const ElevatorHandoverInput& in,
                                                    const ElevatorHandoverConfig& c) {
    good = elevatorThreedConsistent(in, c) ? (good + 1) : 0;
    if (good >= std::max(1, c.confirm_frames)) return ElevatorHandoverOutcome::kTakenOver;
    if (since_exit >= c.handover_timeout) return ElevatorHandoverOutcome::kTimedOut;
    return ElevatorHandoverOutcome::kNone;
}

/// 2D 主模式的 2D 是否已断流: 距最近一次新鲜 2D 超过 timeout, 或从未有过 2D.
/// (2D 是主输出时, 没有它就没有定位依据; 超时后退出主模式走 3D 重新捕获.)
inline bool elevator2dExpired(double now, double last_2d_t, double timeout) {
    if (!(last_2d_t >= 0.0)) return true;
    return !(now - last_2d_t <= timeout);
}

/// 电梯流程诊断 (ROS 层 1Hz 日志与调试 JSON 用; 全部可由其它线程读).
struct ElevatorDiag {
    int phase = 0;                     // ElevatorHandoverPhase
    int handover_good = 0;             // 3D 接管连续稳定帧数
    int handover_result = 0;           // 0 未完成 / 1 已接管 / 2 超时
    bool primary = false;              // 2D 当前是否为主输出
    std::uint32_t abs_recv = 0;        // 收到的绝对观测数
    std::uint32_t abs_gate = 0;        // 通过门控 (非忽略且航向差在门限内) 的数
    std::uint32_t abs_applied = 0;     // 实际作用到位姿/估计器的数
    std::uint32_t abs_stale_dropped = 0;  // 换图前采样的旧观测被丢弃的数 (E03)
};

}  // namespace rosiwit_slam
