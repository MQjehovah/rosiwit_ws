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

// ---- localization.elevator.mode: 电梯期间 2D 定位用哪套方案 (2026-12-10) ----
//   none          不做 2D 定位, 全程只靠 3D
//   amcl          之前的行为 (默认): AMCL 只经 /absolute_pose 绝对约束喂核心, 3D 主导;
//                 进梯锁 z/roll/pitch
//   amcl_primary  2D 主模式 (方案 B): 电梯期间 AMCL 位姿直接当主输出, 3D 只跑影子,
//                 z 取地图地面; 出梯后等 3D 连续稳定再接管
//   ndt           试验模式 (2026-12-21): 扫描不用 /scan, 而是把 3D 点云按高度带压扁成虚拟 2D 扫描,
//                 匹配器用 2D NDT (确定性 Gauss-Newton, 对齐旧 xz_3d_slam 的 2D NDT 做法);
//                 角色同 amcl (3D 主导, 位姿经绝对约束喂核心, 非主模式)
// 开机读一次, 整轮跑同一种方案; 改完重启 slam 生效.
enum class Elevator2dMode { None, Amcl, AmclPrimary, Ndt };

/// 解析 localization.elevator.mode. 缺省 / 空串 = amcl (老配置行为不变).
/// 未识别的值按 amcl 处理, 并通过 *recognized=false 让调用方告警.
inline Elevator2dMode parseElevator2dMode(const std::string& s, bool* recognized = nullptr) {
    std::string t = s;
    while (!t.empty() && (t.front() == ' ' || t.front() == '\t' || t.front() == '\r' || t.front() == '\n')) t.erase(t.begin());
    while (!t.empty() && (t.back() == ' ' || t.back() == '\t' || t.back() == '\r' || t.back() == '\n')) t.pop_back();
    if (t.empty() || t == "amcl") {
        if (recognized) *recognized = true;
        return Elevator2dMode::Amcl;
    }
    if (t == "none") {
        if (recognized) *recognized = true;
        return Elevator2dMode::None;
    }
    if (t == "amcl_primary") {
        if (recognized) *recognized = true;
        return Elevator2dMode::AmclPrimary;
    }
    if (t == "ndt") {
        if (recognized) *recognized = true;
        return Elevator2dMode::Ndt;
    }
    if (recognized) *recognized = false;
    return Elevator2dMode::Amcl;
}

/// 总开关 localization.use_2d_assist: false 时所有 2D 定位辅助一律关闭,
/// 无视 elevator.mode 的配置 (总开关优先). 缺省 true = 旧配置行为不变.
inline Elevator2dMode effectiveElevator2dMode(bool use_2d_assist,
                                             const std::string& raw,
                                             bool* recognized = nullptr) {
    const Elevator2dMode m = parseElevator2dMode(raw, recognized);
    return use_2d_assist ? m : Elevator2dMode::None;
}

/// 这个模式要不要跑 2D 定位步骤 (amcl / amcl_primary / ndt 都跑; none 不跑).
inline bool elevator2dEnabled(Elevator2dMode m) { return m != Elevator2dMode::None; }
/// 这个模式要不要跑 AMCL (2D 位姿来源). none / ndt 不跑.
inline bool elevator2dUsesAmcl(Elevator2dMode m) {
    return m == Elevator2dMode::Amcl || m == Elevator2dMode::AmclPrimary;
}
/// 2D 位姿来源是不是 NDT (压扁 3D 点云 + 2D NDT 配准, 试验模式).
inline bool elevator2dUsesNdt(Elevator2dMode m) { return m == Elevator2dMode::Ndt; }
/// 配置名 (日志用).
inline const char* elevator2dModeName(Elevator2dMode m) {
    switch (m) {
        case Elevator2dMode::None: return "none";
        case Elevator2dMode::Amcl: return "amcl";
        case Elevator2dMode::AmclPrimary: return "amcl_primary";
        case Elevator2dMode::Ndt: return "ndt";
    }
    return "none";
}

/// 这个模式要不要把核心切成 2D 主输出 (方案 B).
inline bool elevator2dIsPrimary(Elevator2dMode m) { return m == Elevator2dMode::AmclPrimary; }

/// 2D 主模式下核心把 confidence 报成 0.95 (2D 主输出), ROS1 侧算出来的"3D 健康"不再代表
/// 2D 该不该喂: 按"3D 不健康"处理, 每次滤波器更新都喂. 否则主输出会停在最后一次喂进来的
/// 位姿上 (机器人动了, 输出不动), 3D 接管判据 (与 2D 差 <= 0.3m) 也永远等不到.
inline bool elevator2dTreats3dAsUnhealthy(Elevator2dMode m) {
    return m == Elevator2dMode::AmclPrimary;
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

// ---- 2D 位姿回滚 / initialpose 拒绝保护的门槛 (2026-12-21 140045E5 现场) ----
// 电梯门控 Off 时 2D 定位只是后台维护: 位姿可能已沿走廊漂移 (实机 vs_core=170m,
// explained 仅 0.34). 回滚/拒绝会直接改写或挡住核心位姿, 必须限定在电梯 2D 真正开启,
// 且 2D 位姿证据达到配置门槛 (min_explained / min_cluster_weight / min_updates) 时.
struct Elevator2dOverrideInput {
    bool gate_active = false;       // 电梯 2D 门控是否开启 (feed_ok / phase != Off)
    bool seed_is_jump = false;      // 本轮播种来自核心 pose 跳变
    bool seeded = false;            // 2D 定位器此前已播种
    bool ready = false;             // 2D 定位器 ready
    bool prev_valid = false;        // 有有效 2D 估计
    int updates = 0;                // 2D 自上次播种后更新次数
    int min_updates = 5;
    double cur_explained = 0.0;     // 2D 当前位姿解释度
    double min_explained = 0.4;
    double cluster_weight = 1.0;
    double min_cluster_weight = 0.2;
    double cand_explained = 0.0;    // 候选 (新核心位姿) 解释度
};

/// 2D 位姿是否强到可以覆盖/否决核心的 initialpose/relocation.
inline bool twoDPoseStrongForOverride(const Elevator2dOverrideInput& e) {
    if (!e.gate_active || !e.ready || !e.prev_valid) return false;
    if (e.updates < e.min_updates) return false;
    if (e.cur_explained < e.min_explained) return false;
    if (e.cluster_weight < e.min_cluster_weight) return false;
    return true;
}

/// 是否应拒绝 /initialpose (只拦截, 不改核心位姿).
inline bool shouldRejectInitialPose(const Elevator2dOverrideInput& e) {
    return twoDPoseStrongForOverride(e) &&
           e.cand_explained < 0.70 * e.cur_explained;
}

/// 是否应在重新播种时用保持的 2D 位姿回滚核心刚应用的 initialpose/relocation.
inline bool shouldRollbackInitialPose(const Elevator2dOverrideInput& e) {
    return e.seed_is_jump && e.seeded && shouldRejectInitialPose(e);
}

}  // namespace rosiwit_slam
