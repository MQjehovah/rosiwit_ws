// src/algorithms/localization/maintainer/change_learning.cpp
#include "algorithms/localization/maintainer/change_learning.h"

#include <algorithm>
#include <cmath>

namespace rosiwit_slam {
namespace change_learning {

void Learner::count(const SurfaceState& before, const SurfaceState& after, int sign) {
    n_volatile_ = static_cast<uint32_t>(static_cast<int>(n_volatile_) +
                                        sign * ((after.volatile_flag ? 1 : 0) - (before.volatile_flag ? 1 : 0)));
    n_conflict_ = static_cast<uint32_t>(static_cast<int>(n_conflict_) +
                                        sign * ((after.conflict ? 1 : 0) - (before.conflict ? 1 : 0)));
}

bool Learner::commit(const visit_tracker::SurfaceKey& k, const visit_tracker::Conclusion& c, bool trusted_entry,
                     SurfaceState& io) {
    if (mode_ == Mode::Off) return false;
    SurfaceState st = io;
    const auto it = known_.find(k);
    if (it != known_.end()) {
        st.conflict = it->second.conflict;
        if (mode_ == Mode::Observe) {
            st.v = it->second.v;
            st.state = it->second.state;
            st.volatile_flag = it->second.volatile_flag;
        }
    }
    const SurfaceState before = st;
    if (c.conflict) {
        st.conflict = true;                                   // 暂时撤下锚资格；V 和上次状态不动
    } else if (trusted_entry || st.state == map_evidence::OccState::Unknown) {
        const bool consistent = c.support >= visit_tracker::kMinConclusionViews;
        const uint8_t flags = static_cast<uint8_t>(map_evidence::encodeState(st.state) |
                                                   (st.volatile_flag ? map_evidence::kVolatileFlag : 0));
        const map_evidence::VStep s = map_evidence::stepVolatility(flags, st.v, c.observed, consistent, params_);
        st.v = s.v;
        st.state = s.state;
        st.volatile_flag = s.volatile_flag;
        st.conflict = false;                                  // 不矛盾的结论清掉冲突
    } else {
        return false;                                         // 没有离开证明：不比较
    }
    if (st == before) return false;
    if (mode_ == Mode::Apply) io = st;
    if (it != known_.end()) {
        count(it->second, st, +1);
        it->second = st;
    } else {
        known_[k] = st;
        count(SurfaceState{}, st, +1);
    }
    return true;
}

SurfaceState Learner::view(const visit_tracker::SurfaceKey& k, const SurfaceState& committed) const {
    const auto it = known_.find(k);
    if (it == known_.end()) return committed;
    SurfaceState st = committed;
    st.conflict = it->second.conflict;
    if (mode_ == Mode::Observe) {
        st.v = it->second.v;
        st.state = it->second.state;
        st.volatile_flag = it->second.volatile_flag;
    }
    return st;
}

void Learner::remember(const visit_tracker::SurfaceKey& k, const SurfaceState& st, const Eigen::Vector3f& rep) {
    const auto old = tombs_.find(k);
    if (old != tombs_.end()) {
        tomb_order_.erase(std::remove(tomb_order_.begin(), tomb_order_.end(), k), tomb_order_.end());
        auto& v = tombs_by_voxel_[k.voxel];
        v.erase(std::remove(v.begin(), v.end(), k), v.end());
        tombs_.erase(old);
    }
    Tombstone t;
    t.key = k;
    t.st = st;
    t.st.conflict = false;
    t.rep = rep;
    tombs_[k] = t;
    tombs_by_voxel_[k.voxel].push_back(k);
    tomb_order_.push_back(k);
    while (tombs_.size() > kMaxTombstones && !tomb_order_.empty()) {
        const visit_tracker::SurfaceKey oldest = tomb_order_.front();
        tomb_order_.pop_front();
        tombs_.erase(oldest);
        auto& v = tombs_by_voxel_[oldest.voxel];
        v.erase(std::remove(v.begin(), v.end(), oldest), v.end());
        if (v.empty()) tombs_by_voxel_.erase(oldest.voxel);
    }
}

bool Learner::recall(int64_t voxel, const Eigen::Vector3f& rep, SurfaceState& out) {
    const auto it = tombs_by_voxel_.find(voxel);
    if (it == tombs_by_voxel_.end()) return false;
    for (const visit_tracker::SurfaceKey& k : it->second) {
        const auto t = tombs_.find(k);
        if (t == tombs_.end()) continue;
        if ((t->second.rep - rep).norm() > static_cast<float>(kSameLayerM)) continue;
        out = t->second.st;
        tombs_.erase(t);
        tomb_order_.erase(std::remove(tomb_order_.begin(), tomb_order_.end(), k), tomb_order_.end());
        auto& v = tombs_by_voxel_[voxel];
        v.erase(std::remove(v.begin(), v.end(), k), v.end());
        if (v.empty()) tombs_by_voxel_.erase(voxel);
        return true;
    }
    return false;
}

void Learner::forget(const visit_tracker::SurfaceKey& k) {
    const auto it = known_.find(k);
    if (it == known_.end()) return;
    count(it->second, SurfaceState{}, -1);
    known_.erase(it);
}

void Learner::clearTombstones() {
    tombs_.clear();
    tombs_by_voxel_.clear();
    tomb_order_.clear();
}

void Learner::clearTentative() {
    known_.clear();
    n_volatile_ = 0;
    n_conflict_ = 0;
}

Learner::Stats Learner::stats() const {
    Stats s;
    s.mode = mode_;
    s.tentative = (mode_ == Mode::Observe);
    s.learned = static_cast<uint32_t>(known_.size());
    s.volatile_n = n_volatile_;
    s.conflicts = n_conflict_;
    s.tombstones = static_cast<uint32_t>(tombs_.size());
    return s;
}

}  // namespace change_learning
}  // namespace rosiwit_slam
