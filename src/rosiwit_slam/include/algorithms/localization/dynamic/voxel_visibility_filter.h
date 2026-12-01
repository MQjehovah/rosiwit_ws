// include/algorithms/localization/dynamic/voxel_visibility_filter.h
#pragma once

#include <cstddef>
#include <mutex>

#include "algorithms/localization/dynamic/visibility_core.h"
#include "slam_core/i_map_maintainer.h"
#include "slam_core/localization_stage_types.h"

namespace rosiwit_slam {

/// 基于 free 证据体素快照的动态点过滤器。
/// - 只读 IMapMaintainer 的写时复制快照, 不拿账本主锁;
/// - shadow=true 只统计不删; apply 才返回过滤后的点云;
/// - 单帧删除比例超过 max_removed_ratio 视为证据/位姿异常, 本帧不删。
class VoxelVisibilityFilter {
public:
    struct Stats {
        size_t total = 0;
        size_t candidates = 0;
        size_t removed = 0;
        double ratio = 0.0;
        bool applied = false;
    };

    VoxelVisibilityFilter(const IMapMaintainer* source, const DynamicRemovalConfig& cfg);

    /// @param pose world <- scan (与匹配器的 guess 同系)
    CloudType::Ptr filterScan(const CloudType::Ptr& scan, const PoseStamped& pose);

    Stats lastStats() const;

private:
    const IMapMaintainer* m_source = nullptr;
    DynamicRemovalConfig m_cfg;
    mutable std::mutex m_stats_mu;
    Stats m_stats;
    double m_last_log_s = 0.0;
};

}  // namespace rosiwit_slam
