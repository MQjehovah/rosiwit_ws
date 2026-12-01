// src/algorithms/localization/dynamic/voxel_visibility_filter.cpp
#include "algorithms/localization/dynamic/voxel_visibility_filter.h"

#include <chrono>
#include <iostream>

namespace rosiwit_slam {

namespace {
double wallSeconds() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
}  // namespace

VoxelVisibilityFilter::VoxelVisibilityFilter(const IMapMaintainer* source,
                                             const DynamicRemovalConfig& cfg)
    : m_source(source), m_cfg(cfg) {}

CloudType::Ptr VoxelVisibilityFilter::filterScan(const CloudType::Ptr& scan,
                                                 const PoseStamped& pose) {
    if (!scan || scan->empty()) return scan;

    std::shared_ptr<const IMapMaintainer::DynamicVoxelSnapshot> snap;
    if (m_source) snap = m_source->dynamicVoxelsSnapshot();
    if (!snap || !snap->keys || snap->keys->empty()) {
        std::lock_guard<std::mutex> lk(m_stats_mu);
        m_stats = Stats{};
        return scan;
    }

    const double vox = snap->voxel > 0.0 ? snap->voxel : m_cfg.voxel;
    Stats st;
    st.total = scan->size();
    CloudType::Ptr kept(new CloudType());
    kept->reserve(scan->size());
    kept->header = scan->header;
    for (const auto& p : scan->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const Eigen::Vector3d w =
            pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
        if (isDynamicWorldPoint(w, vox, *snap->keys)) {
            ++st.candidates;
            ++st.removed;
            continue;
        }
        kept->push_back(p);
    }
    st.ratio = st.total > 0 ? static_cast<double>(st.removed) / static_cast<double>(st.total) : 0.0;

    const bool bad_evidence = st.ratio > std::max(0.0, m_cfg.max_removed_ratio);
    st.applied = m_cfg.apply_to_scan && !m_cfg.shadow && !bad_evidence && st.removed > 0;

    {
        std::lock_guard<std::mutex> lk(m_stats_mu);
        m_stats = st;
    }

    const double now = wallSeconds();
    if (now - m_last_log_s >= std::max(0.5, m_cfg.log_interval_s)) {
        m_last_log_s = now;
        std::cout << "[dynfilter] total=" << st.total << " removed=" << st.removed
                  << " ratio=" << st.ratio
                  << (m_cfg.shadow ? " shadow=1" : " shadow=0")
                  << (bad_evidence ? " REJECT(ratio)" : "")
                  << (st.applied ? " applied=1" : " applied=0") << std::endl;
    }

    if (!st.applied) return scan;
    return kept;
}

VoxelVisibilityFilter::Stats VoxelVisibilityFilter::lastStats() const {
    std::lock_guard<std::mutex> lk(m_stats_mu);
    return m_stats;
}

}  // namespace rosiwit_slam
