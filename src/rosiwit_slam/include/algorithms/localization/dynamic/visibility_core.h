// include/algorithms/localization/dynamic/visibility_core.h
//
// 动态点剔除的纯逻辑部分 (2026-12-01).
//
// 证据来自账本的 free 票 (OverlayMapMaintainer 的 miss 计数), 由 maintainer 以
// 体素键集合的形式导出。这里只做"点 -> 体素键 -> 是否删除"的判定, 无 PCL/ROS。
//
// 注意: 哈希必须与 OverlayMapMaintainer::voxelKey 完全一致, 否则查不到。
#pragma once

#include <Eigen/Eigen>
#include <cmath>
#include <cstdint>
#include <unordered_set>
#include <vector>

namespace rosiwit_slam {

inline int64_t dynamicVoxelKey(int x, int y, int z) {
    return (static_cast<int64_t>(x) * 73856093ll) ^
           (static_cast<int64_t>(y) * 19349663ll) ^
           (static_cast<int64_t>(z) * 83492791ll);
}

inline int64_t dynamicVoxelKeyForPoint(const Eigen::Vector3d& p, double voxel) {
    const double v = std::max(0.05, voxel);
    return dynamicVoxelKey(static_cast<int>(std::floor(p.x() / v)),
                           static_cast<int>(std::floor(p.y() / v)),
                           static_cast<int>(std::floor(p.z() / v)));
}

inline bool isDynamicWorldPoint(const Eigen::Vector3d& p, double voxel,
                                const std::unordered_set<int64_t>& keys) {
    if (keys.empty() || !p.allFinite()) return false;
    return keys.count(dynamicVoxelKeyForPoint(p, voxel)) != 0;
}

/// 对一批世界系点做过滤, 返回保留点的下标。便于单测/离线统计。
inline std::vector<int> filterDynamicPoints(const std::vector<Eigen::Vector3d>& world_points,
                                            double voxel,
                                            const std::unordered_set<int64_t>& keys) {
    std::vector<int> keep;
    keep.reserve(world_points.size());
    for (int i = 0; i < static_cast<int>(world_points.size()); ++i) {
        if (!isDynamicWorldPoint(world_points[static_cast<size_t>(i)], voxel, keys)) {
            keep.push_back(i);
        }
    }
    return keep;
}

}  // namespace rosiwit_slam
