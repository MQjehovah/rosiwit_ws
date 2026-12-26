// include/algorithms/localization/maintainer/view_voting.h
//
// W 的计票单位（2026-12-26，任务书 4.1；持久工作图设计 5.2）。
//
// 一个观测属于哪个计票单位，在采集时就定下来：视角号由采集顺序和连续局部运动生成（每移动
// min_trans 或旋转 min_rot 进入新视角），不在后台按任务出队顺序或修正后的世界位姿重新生成；
// 重锚、瞬移和切图不算运动。实时写入与子图结算共用这同一个键，所以同一表面在每个单位里
// 只有一个净结果（W01、W05）。
//
// frame / session / day 三种兼容单位保持原有语义。
//
// 只依赖标准库和 Eigen。
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace rosiwit_slam {
namespace view_voting {

// 与 MaintainerConfig::persistency_unit 的 0..3 一致。
enum class VoteUnit : uint8_t { Frame = 0, View = 1, Session = 2, Day = 3 };

struct UnitKey {
    VoteUnit kind = VoteUnit::View;
    uint32_t value = 0;      // 同一种单位内单调递增

    friend bool operator==(const UnitKey& a, const UnitKey& b) {
        return a.kind == b.kind && a.value == b.value;
    }
    friend bool operator!=(const UnitKey& a, const UnitKey& b) { return !(a == b); }

    struct Hash {
        size_t operator()(const UnitKey& k) const {
            return std::hash<uint64_t>()((static_cast<uint64_t>(k.kind) << 32) | k.value);
        }
    };
};

// 自然日号：stamp / 86400，向下取整；无效时间按第 0 天。
inline uint32_t dayIndexOf(double stamp) {
    if (!(stamp > 0.0) || !std::isfinite(stamp)) return 0;
    const double d = std::floor(stamp / 86400.0);
    if (d >= 4294967295.0) return 4294967295u;
    return static_cast<uint32_t>(d);
}

// 按配置的单位取这一帧的键: Frame → scan_seq, View → view_id, Session → session_seq, Day → 自然日。
inline UnitKey unitFor(VoteUnit kind, uint32_t view_id, uint32_t scan_seq, uint32_t session_seq, double stamp) {
    UnitKey k;
    k.kind = kind;
    switch (kind) {
        case VoteUnit::Frame: k.value = scan_seq; break;
        case VoteUnit::View: k.value = view_id; break;
        case VoteUnit::Session: k.value = session_seq; break;
        case VoteUnit::Day: k.value = dayIndexOf(stamp); break;
        default: k.value = view_id; break;
    }
    return k;
}

// 视角号：按采集顺序和连续局部运动生成。由采集线程调用；不是线程安全的。
class ViewTracker {
public:
    // 阈值 <= 0 回落到 0.2 m / 2°（与旧实现一致）。
    void configure(double min_trans, double min_rot_deg);
    // 切图或换底图后从视角 1 重新开始。
    void reset();
    uint32_t current() const { return view_; }
    // 每帧采集时调用，返回这一帧的视角号。
    uint32_t onScan(const Eigen::Matrix3d& rot, const Eigen::Vector3d& trans);
    // 世界系被整体修正（重锚、回滚）：参照位姿一起搬过去，不算运动。
    void rebase(const Eigen::Matrix4d& world_correction);

private:
    double min_trans_ = 2.0;
    double min_rot_rad_ = 30.0 * 3.14159265358979323846 / 180.0;
    uint32_t view_ = 1;
    bool has_anchor_ = false;
    Eigen::Matrix3d anchor_rot_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d anchor_trans_ = Eigen::Vector3d::Zero();
};

// session / day 两种兼容单位，语义与现有实现相同：会话从首个观测起算，超过 session_hours 换新；
// day 是 stamp 所在的自然日。
class UnitClock {
public:
    void configure(double session_hours);                   // <= 0：不自动换会话
    void reset();
    std::pair<uint32_t, uint32_t> onScan(double stamp);     // (session_seq, day_index)

private:
    double hours_ = 12.0;
    uint32_t session_ = 1;
    bool has_start_ = false;
    double start_ = 0.0;
};

}  // namespace view_voting
}  // namespace rosiwit_slam
