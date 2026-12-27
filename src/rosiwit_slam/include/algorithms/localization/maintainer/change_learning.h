// include/algorithms/localization/maintainer/change_learning.h
//
// 变化学习（任务书 5.1、5.2；2026-12-27，P3）。把访问跟踪的结论变成表面的 V、占空状态和易变位。
//
// 三档模式（任务书 5.2）：
//   off     保留已存的 V，不学习，不用 V 调整匹配（代码默认）；
//   observe 在内存里旁算新 V 和资格，不提交，不改定位和写门（诊断里能看到）；
//   apply   发布 V、标志与资格（调用方把 io 写回模型）。
// 切换模式时作废旁算结果，恢复已提交版本。
//
// 已删位置的记录（任务书 5.1“删除与复现”）：最后一次 FREE 可能把 W 一步扣到 0，移除几何前把该位置的 V、状态
// 转交这里的有界内存记录；原位置同层复现时继承，W 从首票开始。缓存淘汰、换图或重启后无点就没有记录，按未知重新学习。
//
// 只在地图更新线程上使用；不依赖 PCL、射线分类、文件读写和流水线。
#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "algorithms/localization/maintainer/visit_tracker.h"
#include "slam_core/map_evidence.h"

namespace rosiwit_slam {
namespace change_learning {

constexpr double kSameLayerM = 0.15;      // 同体素里离旧代表点这么近才算同一层（与射线分类的分层常数相同）
constexpr size_t kMaxTombstones = 4096;   // 已删位置记录的条数上限（先进先出）

enum class Mode : uint8_t { Off = 0, Observe = 1, Apply = 2 };

inline bool parseMode(const std::string& s, Mode& out) {
    if (s == "off")     { out = Mode::Off;     return true; }
    if (s == "observe") { out = Mode::Observe; return true; }
    if (s == "apply")   { out = Mode::Apply;   return true; }
    return false;
}

inline const char* modeName(Mode m) {
    switch (m) {
        case Mode::Observe: return "observe";
        case Mode::Apply:   return "apply";
        default:            return "off";
    }
}

/// 一个表面在学习器眼里的状态。前三个是提交到模型里的（meta 的 v 与状态位）；conflict 只在内存里（任务书 5.1：
/// 两个方向都有可信强证据时本次结论未知，暂时撤下锚资格，不改已提交的 V 和上次状态）。
struct SurfaceState {
    float v = 0.5f;
    map_evidence::OccState state = map_evidence::OccState::Unknown;
    bool volatile_flag = false;
    bool conflict = false;

    bool learned() const { return state != map_evidence::OccState::Unknown; }
    bool operator==(const SurfaceState& o) const {
        return v == o.v && state == o.state && volatile_flag == o.volatile_flag && conflict == o.conflict;
    }
    bool operator!=(const SurfaceState& o) const { return !(*this == o); }
};

class Learner {
public:
    struct Stats {
        Mode mode = Mode::Off;
        bool tentative = false;        // 数字来自旁算（observe）
        uint32_t learned = 0;          // 已建立参照的表面数
        uint32_t volatile_n = 0;       // 确认易变的表面数
        uint32_t conflicts = 0;        // 当前冲突的表面数
        uint32_t tombstones = 0;       // 已删位置的记录数
    };

    void configure(Mode mode, const map_evidence::VParams& p) {
        setMode(mode);
        params_ = p.valid() ? p : map_evidence::VParams{};
    }
    Mode mode() const { return mode_; }
    const map_evidence::VParams& params() const { return params_; }

    /// 返回 true 表示模式变了（旁算结果已作废）。
    bool setMode(Mode m) {
        if (m == mode_) return false;
        mode_ = m;
        clearTentative();
        return true;
    }

    /// 提交一个访问结论。
    ///   Off     → 返回 false，io 不动。
    ///   Observe → 结果写进旁算表，io 不动；有变化返回 true。
    ///   Apply   → 结果写进 io（调用方写回模型）并记在表里；有变化返回 true。
    /// 结论 trusted_entry 为 false（没有离开证明）时：已建立参照的表面跳过，不改 V 和状态；未知的表面只建立参照。
    bool commit(const visit_tracker::SurfaceKey& k, const visit_tracker::Conclusion& c, bool trusted_entry,
                SurfaceState& io);

    /// 现在该用哪个状态：observe 用旁算表（没有条目就用提交版），其它模式用提交版；conflict 一律取表里的。
    SurfaceState view(const visit_tracker::SurfaceKey& k, const SurfaceState& committed) const;

    /// 判死前转交：记住这个表面的 V 与状态和它的代表点。
    // Surface ids are unique within a maintainer. Return an evicted id so
    // the caller can retire its pending unit lookup as well.
    uint32_t remember(const visit_tracker::SurfaceKey& k, const SurfaceState& st, const Eigen::Vector3f& rep);
    bool recall(int64_t voxel, const Eigen::Vector3f& rep, SurfaceState& out, uint32_t* retired = nullptr);
    bool missingPosition(const visit_tracker::SurfaceKey& k, Eigen::Vector3f& rep) const;
    void settleMissing(const visit_tracker::Conclusion& c, bool trusted_entry);
    template<class Sink> void forEachMissing(Sink sink) const {
        for (const auto& kv : tombs_) sink(kv.first, kv.second.rep);
    }
    void forget(const visit_tracker::SurfaceKey& k);
    void clearTombstones();
    void clearTentative();

    Stats stats() const;

private:
    struct Tombstone {
        visit_tracker::SurfaceKey key;
        SurfaceState st;
        Eigen::Vector3f rep = Eigen::Vector3f::Zero();
    };
    void count(const SurfaceState& before, const SurfaceState& after);

    Mode mode_ = Mode::Off;
    map_evidence::VParams params_;
    std::unordered_map<visit_tracker::SurfaceKey, SurfaceState, visit_tracker::SurfaceKey::Hash> known_;
    std::unordered_map<visit_tracker::SurfaceKey, Tombstone, visit_tracker::SurfaceKey::Hash> tombs_;
    std::unordered_map<int64_t, std::vector<visit_tracker::SurfaceKey>> tombs_by_voxel_;
    std::deque<visit_tracker::SurfaceKey> tomb_order_;
    uint32_t n_volatile_ = 0;
    uint32_t n_conflict_ = 0;
};

}  // namespace change_learning
}  // namespace rosiwit_slam
