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
// 按单位聚合（UnitAggregator）也在这个模块里：一个单位内同一表面的最强命中与最强穿透先记下，
// 单位封存时才合成一个净结果 —— 可信同面命中优先，所以结果不依赖处理顺序（任务书 4.3 第 5 条）。
//
// 只依赖标准库、Eigen 和射线分类的输出结构。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <utility>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "algorithms/localization/maintainer/ray_surface.h"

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
    // <= 0：不自动换会话
    void configure(double session_hours) { hours_ = session_hours; }
    void reset();
    // 手动开始新会话 (/start_task)。
    void newSession() {
        ++session_;
        if (session_ == 0) session_ = 1;
        has_start_ = false;
    }
    std::pair<uint32_t, uint32_t> onScan(double stamp);     // (session_seq, day_index)

private:
    double hours_ = 12.0;
    uint32_t session_ = 1;
    bool has_start_ = false;
    double start_ = 0.0;
};

// 一个单位封存时，对一个表面的净结果。
struct UnitResult {
    UnitKey unit;
    uint64_t surface = 0;        // 表面代号，由调用方定义
    int net_ticks = 0;           // > 0 命中，< 0 穿透，0 不改 W
    enum class Kind : uint8_t { None = 0, Hit, Free } kind = Kind::None;
    Eigen::Vector3f origin = Eigen::Vector3f::Zero();   // 最强证据那束光的光心
};

// 按单位聚合：每个 (单位, 表面) 各记最强命中与最强穿透，封存时才合成净结果。
// 已封存的单位拒绝迟到的证据。由地图更新线程使用；不是线程安全的。
class UnitAggregator {
public:
    void add(const UnitKey& unit, uint64_t surface, const ray_surface::Relation& rel,
             const Eigen::Vector3f& origin);
    void noteIncomplete(const UnitKey& unit);            // 这个单位有观测被丢弃或作废
    // 产出这个单位的每条 UnitResult 并清掉它，之后它拒绝迟到的证据。返回产出的条数。
    template <class Sink>
    size_t seal(const UnitKey& unit, Sink sink) {
        const auto it = units_.find(unit);
        if (it == units_.end()) {
            markSealed(unit);
            return 0;
        }
        size_t n = 0;
        for (const auto& kv : it->second.surfaces) {
            UnitResult r;
            r.unit = unit;
            r.surface = kv.first;
            r.origin = kv.second.origin;
            if (kv.second.hit_seen) {
                r.kind = UnitResult::Kind::Hit;          // 可信同面命中优先，即使量化为 0
                r.net_ticks = kv.second.hit_ticks;
            } else if (kv.second.free_ticks > 0 && !it->second.incomplete) {
                r.kind = UnitResult::Kind::Free;         // 证据不完整的单位不接受孤立的负票
                r.net_ticks = -kv.second.free_ticks;
            }
            sink(r);
            ++n;
        }
        open_surfaces_ -= it->second.surfaces.size();
        units_.erase(it);
        markSealed(unit);
        return n;
    }
    // 这个单位，或比它更早的同类单位，已经封存。
    bool sealed(const UnitKey& unit) const;
    size_t openUnits() const { return units_.size(); }
    size_t openSurfaces() const { return open_surfaces_; }
    // 还没封存的单位 (维护器逐个判断是否到期)。
    std::vector<UnitKey> openUnitKeys() const {
        std::vector<UnitKey> keys;
        keys.reserve(units_.size());
        for (const auto& kv : units_) keys.push_back(kv.first);
        return keys;
    }

private:
    struct SurfaceEvidence {
        bool hit_seen = false;
        int hit_ticks = 0;
        int free_ticks = 0;
        Eigen::Vector3f origin = Eigen::Vector3f::Zero();
    };
    struct Unit {
        std::unordered_map<uint64_t, SurfaceEvidence> surfaces;
        bool incomplete = false;
    };
    void markSealed(const UnitKey& unit);

    std::unordered_map<UnitKey, Unit, UnitKey::Hash> units_;
    size_t open_surfaces_ = 0;
    uint32_t sealed_value_[4] = {0u, 0u, 0u, 0u};       // 每种单位已封存的最大 value
    bool sealed_any_[4] = {false, false, false, false};
};

// 从光心看表面的单位方向；光心与表面重合时给零向量。
Eigen::Vector3f bearingTo(const Eigen::Vector3f& origin, const Eigen::Vector3f& surface);

// 这个单位对这个面算不算一个新的独立视角：光心相对上一次有 >= min_trans 的基线，
// 或者视线方向差 >= min_bearing_deg（防止原地来回旋转反复确认同一面）。
bool unitIsIndependent(const Eigen::Vector3f& last_origin, const Eigen::Vector3f& last_bearing,
                       const Eigen::Vector3f& origin, const Eigen::Vector3f& surface,
                       double min_trans, double min_bearing_deg = 15.0);

}  // namespace view_voting
}  // namespace rosiwit_slam
