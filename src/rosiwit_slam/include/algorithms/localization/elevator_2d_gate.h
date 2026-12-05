// include/algorithms/localization/elevator_2d_gate.h
//
// 电梯期间 2D 激光定位 (AMCL) 的开关. 纯函数, 便于单测 (test_elevator_gate.cpp).
//
// 需求 (2026-12-05): AMCL 只在电梯附近打开, 由应用层数据控制; 维持进梯 / 乘梯 / 退梯期间的定位;
// 退梯完成后 2D 定位不再继续, 3D 定位接管.
//
// 应用层协议沿用旧 xz_3d_slam 的 lift_type 话题 (std_msgs/String), 内容是纯数字或 JSON:
//     1   到达电梯前准备点      -> 打开 2D 定位
//     0   出梯后到达电梯前的点  -> 关闭
//    -1   正常状态 (默认 3D)    -> 关闭
// (旧实现 xz_slam_ros1_interface.cpp areaTypeCallBack: 只有 1 打开 2D, -1 关闭; 0 落在两个分支
//  之间, 不改变状态 —— 这里 0 也关闭, 与"退梯完成后 2D 定位不再继续"一致.)
//
// 关闭时的交接: 应用层说"出梯完成"的那一刻, 3D 定位不一定已经恢复 (刚出舱门时还在轿厢里).
// 关闭后 2D 位姿最多再提供 handover_timeout 秒, 期间一旦 3D 健康就停; 超时也停 (以应用层为准).
#pragma once
#include <cstdlib>
#include <string>

namespace rosiwit_slam {

/// lift_type 负载里表示"电梯前准备点" (打开 2D 定位) 的值
constexpr int kElevatorAreaTypeOn = 1;

/// 解析 lift_type 的负载: 纯数字 ("1", " -1 ") 或 JSON ({"area_type": 1}).
/// 不依赖 JSON 库 (JSON 是 YAML 的子集, 但这里只要一个整数). 失败返回 false, area_type 不变.
inline bool parseAreaType(const std::string& payload, int& area_type) {
    std::string s = payload;
    // 去首尾空白
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) s.erase(s.begin());
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) s.pop_back();
    if (s.empty()) return false;
    const char* text = s.c_str();
    if (s.front() == '{' || s.front() == '[') {
        const size_t key = s.find("area_type");
        if (key == std::string::npos) return false;
        const size_t colon = s.find(':', key);
        if (colon == std::string::npos) return false;
        text = s.c_str() + colon + 1;
    }
    char* end = nullptr;
    const long v = std::strtol(text, &end, 10);
    if (end == text) return false;   // 冒号后不是整数
    area_type = static_cast<int>(v);
    return true;
}

enum class Elevator2dPhase { Off, Active, Handover };

/// 2D 定位开关的状态机. 时刻都用墙钟秒.
struct Elevator2dGate {
    Elevator2dPhase phase = Elevator2dPhase::Off;
    int area_type = -1;                 // 最近一次收到的应用层值
    double active_since = -1.0;         // 打开时刻 (诊断用)
    double handover_deadline = 0.0;     // 交接的截止时刻
    double last_area_time = -1.0;       // 最近一次应用层消息的时刻 (诊断用)

    /// 收到应用层的 lift_type. 返回 true = 相位发生了变化.
    bool onAreaType(int new_area_type, double now, double handover_timeout) {
        area_type = new_area_type;
        last_area_time = now;
        const Elevator2dPhase before = phase;
        if (new_area_type == kElevatorAreaTypeOn) {
            if (phase != Elevator2dPhase::Active) {
                phase = Elevator2dPhase::Active;
                active_since = now;
            }
        } else if (phase == Elevator2dPhase::Active) {
            // 应用层关闭: 等 3D 接管, 最多 handover_timeout
            phase = Elevator2dPhase::Handover;
            handover_deadline = now + handover_timeout;
        }
        return phase != before;
    }

    /// 现在是否应该把 2D 位姿提供给核心. healthy3d = 核心 3D 定位是否健康.
    /// 交接期间一旦 3D 健康 -> 关闭 (3D 接管); 超时也关闭.
    bool feedAllowed(bool healthy3d, double now) {
        if (phase == Elevator2dPhase::Active) return true;
        if (phase == Elevator2dPhase::Handover) {
            if (healthy3d || now >= handover_deadline) {
                phase = Elevator2dPhase::Off;
                return false;
            }
            return true;
        }
        return false;
    }

    /// 滤波器是否需要运行 (打开或交接中). 关着时不花 CPU.
    bool running() const { return phase != Elevator2dPhase::Off; }
};

}  // namespace rosiwit_slam
