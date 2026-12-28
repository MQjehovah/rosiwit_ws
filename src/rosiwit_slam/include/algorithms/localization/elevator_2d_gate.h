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
// 交接是否完成由**核心**确认 (elevator_handover.h): 3D 连续稳定且与 2D 一致才算接管,
// 等待超过 handover_timeout 是"超时降级"而不是"接管成功" (2026-12-25 E01: 旧实现这里用
// "一次 3D 健康"或固定 3s 就停发 2D, 而核心侧一收到关闭就不再完整采纳 2D, 出梯时两头落空).
// ROS 侧只负责"打开"; 关闭后是否继续提供 2D 取决于核心当前的交接相位.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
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

// ---- localization.elevator.provider (兼容旧 mode): 场景内 2D 辅助定位二选一 (2026-12-28) ----
//   none          不做 2D 辅助定位, 全程只靠 3D
//   amcl          AMCL 线 (需 localization.amcl.enabled=true): 2D 激光 /scan + 粒子滤波,
//                 位姿经 /absolute_pose 绝对约束喂核心, 3D 主导; 进梯锁 z/roll/pitch
//   amcl_primary  2D 主模式 (方案 B): 电梯期间 AMCL 位姿直接当主输出, 3D 只跑影子,
//                 z 取地图地面; 出梯后等 3D 连续稳定再接管
//   ndt           NDT 线 (需 localization.ndt.enabled=true): 2D NDT 配准 (确定性 Gauss-Newton);
//                 扫描来源由 localization.ndt.source 决定 (2d_laser = /scan, 3d_projection =
//                 3D 点云按高度带压扁成虚拟 2D 扫描); 角色同 amcl (3D 主导, 非主模式)
// AMCL 与 NDT 两条线独立开关; 开机读一次, 整轮跑同一种方案; 改完重启 slam 生效.
enum class Elevator2dMode { None, Amcl, AmclPrimary, Ndt };

inline std::string trimElevatorGateText(const std::string& s) {
    std::string t = s;
    while (!t.empty() && (t.front() == ' ' || t.front() == '\t' || t.front() == '\r' || t.front() == '\n')) t.erase(t.begin());
    while (!t.empty() && (t.back() == ' ' || t.back() == '\t' || t.back() == '\r' || t.back() == '\n')) t.pop_back();
    return t;
}

/// 解析 localization.elevator.provider / 旧 localization.elevator.mode:
/// none | amcl | amcl_primary | ndt. 缺省 / 空串 = amcl (老配置行为不变).
/// 未识别的值按 amcl 处理, 并通过 *recognized=false 让调用方告警.
inline Elevator2dMode parseElevator2dMode(const std::string& s, bool* recognized = nullptr) {
    const std::string t = trimElevatorGateText(s);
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

/// 新键 localization.elevator.provider 优先; 没配时兼容旧 localization.elevator.mode.
/// 两者都空时保持旧默认 amcl. 若新键写 amcl 而旧 mode 仍写 amcl_primary, 保留主模式语义.
inline std::string resolveElevatorProviderName(const std::string& provider,
                                               const std::string& legacy_mode) {
    const std::string p = trimElevatorGateText(provider);
    const std::string m = trimElevatorGateText(legacy_mode);
    if (!p.empty()) {
        if (p == "amcl" && m == "amcl_primary") return m;
        return p;
    }
    return m.empty() ? std::string("amcl") : m;
}

/// NDT 辅助定位线的扫描来源:
///   2d_laser       = /scan 2D 激光 (与 AMCL 同源, 但用 NDT 配准)
///   3d_projection  = 3D 点云按高度带压扁成虚拟 2D 扫描 (默认, 兼容现有 NDT)
enum class NdtSource { Laser2d, Projected3d };

inline NdtSource parseNdtSource(const std::string& s, bool* recognized = nullptr) {
    const std::string t = trimElevatorGateText(s);
    if (t.empty() || t == "3d_projection") {
        if (recognized) *recognized = true;
        return NdtSource::Projected3d;
    }
    if (t == "2d_laser") {
        if (recognized) *recognized = true;
        return NdtSource::Laser2d;
    }
    if (recognized) *recognized = false;
    return NdtSource::Projected3d;
}

inline const char* ndtSourceName(NdtSource s) {
    return s == NdtSource::Laser2d ? "2d_laser" : "3d_projection";
}

/// 两条独立的辅助定位线: localization.amcl.enabled / localization.ndt.enabled.
/// provider 只负责在电梯/长走廊/全局辅助场景里二选一, 对应线关闭时退化为 none;
/// ndt 线是否可用只看 ndt.enabled, 不被 amcl.enabled=false 一并关掉.
inline Elevator2dMode effectiveElevator2dMode(bool amcl_enabled,
                                             bool ndt_enabled,
                                             const std::string& raw,
                                             bool* recognized = nullptr) {
    const Elevator2dMode m = parseElevator2dMode(raw, recognized);
    if (m == Elevator2dMode::Ndt) return ndt_enabled ? m : Elevator2dMode::None;
    if (m == Elevator2dMode::Amcl || m == Elevator2dMode::AmclPrimary) {
        return amcl_enabled ? m : Elevator2dMode::None;
    }
    return Elevator2dMode::None;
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

/// 电梯流程的相位 (由核心的定位流水线维护, ROS 侧只读; 判定逻辑见 elevator_handover.h).
///   Off            不在电梯流程
///   Active         应用层报在电梯 (lift_type=1)
///   ExitPending    应用层已报退出, 等 3D 接管确认; 2D 仍按电梯窗口完整采纳
///   ExitTimedOut   等待超过 handover_timeout: 非主模式已退出电梯流程; 2D 主模式仍输出 2D (显式降级)
enum class ElevatorHandoverPhase : int { Off = 0, Active = 1, ExitPending = 2, ExitTimedOut = 3 };

/// 2D 定位开关的状态机. 时刻都用墙钟秒.
struct Elevator2dGate {
    Elevator2dPhase phase = Elevator2dPhase::Off;
    int area_type = -1;                 // 最近一次收到的应用层值
    double active_since = -1.0;         // 打开时刻 (诊断用)
    double handover_deadline = 0.0;     // 交接的参考截止时刻 (诊断用; 真正的超时由核心判定)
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
            // 应用层关闭: 等 3D 接管 (由核心确认), 这里只记参考期限
            phase = Elevator2dPhase::Handover;
            handover_deadline = now + handover_timeout;
        }
        return phase != before;
    }

    /// 现在是否应该把 2D 位姿提供给核心. core_pending = 核心仍在电梯流程中
    /// (Active / ExitPending / ExitTimedOut, 见 ElevatorHandoverPhase).
    /// 交接期间核心一旦退出 (确认接管或超时降级) -> 关闭; 核心没确认就一直提供.
    bool feedAllowed(bool core_pending, double /*now*/) {
        if (phase == Elevator2dPhase::Active) return true;
        if (phase == Elevator2dPhase::Handover) {
            if (!core_pending) {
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

/// 核心是否仍在电梯流程里 (2D 位姿还有机会被完整采纳).
inline bool elevatorCorePending(int core_phase) {
    return core_phase != static_cast<int>(ElevatorHandoverPhase::Off);
}

// ---- 观测质量分级 (2026-12-25 E09) ----
// 轿厢里的 2D 解可以很尖锐 (协方差很小), 但近方形轿厢里旋转 90°/180° 的别名、低解释度
// (门外地图缺墙、遮挡) 都说明它只能用于**局部跟踪**, 不能当"楼层重锚"的强锚.
// 核心只看协方差判强锚 (absolute.strong_*), 所以源头把跟踪级观测的协方差放大到
// 1.5 倍强锚门限以上: 仍 <= sigma_max 可用于修正, 但不再豁免判丢/锁定, 也不参与大修正确认.
struct PlanarCov2 {
    double xx = 0.0, xy = 0.0, yy = 0.0;   // 平面 2x2 协方差 (map 系 x/y)
    double yaw = 0.0;                       // 航向方差
};

/// 把协方差放大到"跟踪级": 平面最大方向的 sigma 至少 1.5*strong_sigma (2x2 按同一比例缩放,
/// 保持形状), 航向 sigma 至少 1.5*strong_yaw_sigma. 任一 strong <= 0 (强锚功能关闭) 原样返回.
inline PlanarCov2 inflateToTrackingGrade(const PlanarCov2& c, double strong_sigma,
                                         double strong_yaw_sigma) {
    if (!(strong_sigma > 0.0) || !(strong_yaw_sigma > 0.0)) return c;
    PlanarCov2 o = c;
    const double a = c.xx, b = c.xy, d = c.yy;
    const double lam_max = 0.5 * (a + d) + std::sqrt(std::max(0.0, 0.25 * (a - d) * (a - d) + b * b));
    const double target = 1.5 * strong_sigma;
    if (lam_max < target * target) {
        if (lam_max > 1e-12) {
            const double k = (target * target) / lam_max;
            o.xx = a * k;
            o.xy = b * k;
            o.yy = d * k;
        } else {
            o.xx = o.yy = target * target;
            o.xy = 0.0;
        }
    }
    const double yaw_target = 1.5 * strong_yaw_sigma;
    if (o.yaw < yaw_target * yaw_target) o.yaw = yaw_target * yaw_target;
    return o;
}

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
