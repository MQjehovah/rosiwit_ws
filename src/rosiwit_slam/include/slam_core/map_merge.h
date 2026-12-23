// include/slam_core/map_merge.h
//
// 扩展建图 (App 的"扩展建图"/update_map_operation) 的纯数据合并.
//
// 语义对齐厂商 3d_slam 的 expandMap:
//   - 增量建图会话在自己的坐标系里跑 (mapping 从原点开始);
//   - 会话结束后, 用 App 给出的 initial_pose (map <- 新会话) 把新点云/关键帧/
//     观测变换到旧图坐标系;
//   - 与旧图的关键帧/点云合并, 由调用方重新生成 2D 栅格并写 xzmap。
//
// 本文件只做"变换 + 去重合并", 不依赖地图存储/栅格生成 (调用方负责),
// 因而可以离线单测。
#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_set>
#include <vector>

#include "slam_core/i_grid_map_generator.h"
#include "slam_core/map_data.h"
#include "slam_core/pipeline_types.h"
#include "slam_core/slam_types.h"

namespace rosiwit_slam {

struct MapMergeStats {
    bool   ok = false;
    size_t prior_pts = 0;
    size_t new_pts = 0;
    size_t merged_pts = 0;
    size_t prior_kf = 0;
    size_t new_kf = 0;
    size_t dropped_kf = 0;   // 缺少点云/位姿异常被丢掉的关键帧
    size_t dropped_obs = 0;  // 2026-12-03: 本次会话已覆盖而被去重掉的 prior 观测
    size_t dropped_prior_pts = 0; // 本次会话已覆盖而被新点云替换的 prior 点
};

/// 新会话覆盖区域 (按关键帧平面位置落 1m 网格, 查询取 3x3 邻域).
/// mergeExtendedMap 与扩展建图预览共用, 避免旧图覆盖区残留两套点/双墙.
struct CoverageGrid {
    double cell = 1.0;
    std::unordered_set<int64_t> cells;
};

inline int64_t coverKey(int64_t cx, int64_t cy) {
    const uint64_t ux = static_cast<uint64_t>(static_cast<uint32_t>(cx));
    const uint64_t uy = static_cast<uint64_t>(static_cast<uint32_t>(cy));
    return static_cast<int64_t>((ux << 32) | uy);
}

inline void addCoverage(CoverageGrid& grid, double x, double y, double cell = 1.0) {
    grid.cell = cell > 1e-6 ? cell : 1.0;
    grid.cells.insert(coverKey(static_cast<int64_t>(std::floor(x / grid.cell)),
                               static_cast<int64_t>(std::floor(y / grid.cell))));
}

inline bool isCovered(const CoverageGrid& grid, double x, double y) {
    if (grid.cells.empty()) return false;
    const int64_t cx = static_cast<int64_t>(std::floor(x / grid.cell));
    const int64_t cy = static_cast<int64_t>(std::floor(y / grid.cell));
    for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
            if (grid.cells.count(coverKey(cx + dx, cy + dy))) return true;
    return false;
}

namespace map_merge_detail {

inline Eigen::Matrix4f poseToMatrix(const PoseStamped& p) {
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = p.rot.cast<float>();
    T.block<3, 1>(0, 3) = p.trans.cast<float>();
    return T;
}

/// 与 pcd_map_manager 的体素去重同一套 21-bit 坐标编码 (碰撞率可忽略)。
inline int64_t voxelKey(const PointType& p, float inv, int64_t mask) {
    const int64_t ix = static_cast<int64_t>(std::floor(p.x * inv)) & mask;
    const int64_t iy = static_cast<int64_t>(std::floor(p.y * inv)) & mask;
    const int64_t iz = static_cast<int64_t>(std::floor(p.z * inv)) & mask;
    return (ix << 42) | (iy << 21) | iz;
}

inline void appendCloud(const CloudType::Ptr& dst,
                        const CloudType::Ptr& src,
                        const Eigen::Matrix4f* T,
                        float voxel,
                        std::unordered_set<int64_t>* seen) {
    if (!dst || !src) return;
    const float inv = 1.0f / std::max(0.02f, voxel);
    const int64_t mask = 0x1FFFFF;
    for (const auto& p : src->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        PointType q = p;
        if (T) {
            const Eigen::Vector4f v(p.x, p.y, p.z, 1.0f);
            const Eigen::Vector4f w = (*T) * v;
            q.x = w.x(); q.y = w.y(); q.z = w.z();
        }
        if (seen && !seen->insert(voxelKey(q, inv, mask)).second) continue;
        dst->push_back(q);
    }
}

}  // namespace map_merge_detail

/// 合并扩展建图会话到旧图.
///
/// @param merged_cloud  输出: 旧图点云 ∪ 变换后的新会话点云 (体素去重)
/// @param merged_kfs    输出: 旧图关键帧 + 变换后的新会话关键帧
/// @param merged_obs    输出: 旧图观测 + 变换后的新会话观测 (可为空)
/// @param prior_cloud   旧图点云 (可为空)
/// @param prior_kfs     旧图关键帧
/// @param prior_obs     旧图观测 (可为空)
/// @param new_cloud     新会话点云 (自身坐标系)
/// @param new_kfs       新会话关键帧 (自身坐标系)
/// @param new_obs       新会话观测 (自身坐标系)
/// @param init_pose     map <- 新会话 的初始位姿 (App 给的那份)
/// @param voxel         点云去重体素 (m)
inline MapMergeStats mergeExtendedMap(CloudType::Ptr& merged_cloud,
                                      std::vector<KeyFrame>& merged_kfs,
                                      std::vector<Observation>& merged_obs,
                                      const CloudType::Ptr& prior_cloud,
                                      const std::vector<KeyFrame>& prior_kfs,
                                      const std::vector<Observation>& prior_obs,
                                      const CloudType::Ptr& new_cloud,
                                      const std::vector<KeyFrame>& new_kfs,
                                      const std::vector<Observation>& new_obs,
                                      const PoseStamped& init_pose,
                                      float voxel = 0.10f) {
    using namespace map_merge_detail;
    MapMergeStats st;
    merged_cloud.reset(new CloudType());
    merged_kfs.clear();
    merged_obs.clear();

    const float v = std::max(0.02f, voxel);
    std::unordered_set<int64_t> seen;
    seen.reserve((prior_cloud ? prior_cloud->size() : 0) +
                 (new_cloud ? new_cloud->size() : 0) + 16);

    // 2026-12-03: observation dedupe. This session re-covers an area -> keep the session
    // observations and drop the prior ones there; otherwise the same wall is rasterized
    // twice from two sets (few-cm registration offset) -> double lines / thick blocks.
    // Coverage: prior origin inside 1.5m of any session keyframe (1m grid, 3x3).
    const double cover_cell = 1.0;
    CoverageGrid cover;
    cover.cells.reserve(new_kfs.size() * 2 + 16);
    for (const auto& kf : new_kfs) {
        if (!kf.cloud || kf.cloud->empty()) continue;
        const Eigen::Vector3d p = init_pose.rot * kf.pose.trans + init_pose.trans;
        addCoverage(cover, p.x(), p.y(), cover_cell);
    }
    auto covered = [&](const Eigen::Vector3d& p) {
        return isCovered(cover, p.x(), p.y());
    };

    // 旧图先入; 但已覆盖区域的旧点不再保留 —— 用本次会话的新点替换它们,
    // 否则两次建图偏移 > 体素时旧墙/新墙同时留在 PCD 里 (叠图).
    // (写全限定名: localization_stage_types.h 里也有一个同名 poseToMatrix (返回 Matrix4d),
    //  两个头一起包含时, 只靠上面的 using-directive 会歧义)
    const Eigen::Matrix4f T = map_merge_detail::poseToMatrix(init_pose);
    // 点覆盖网格: 关键帧位置覆盖只是机器人走过的 1.5m 条带, 重访时走廊两侧/远处墙面
    // (5~25m) 的旧点不在条带内, 旧墙不会被替换 -> 仍出现双墙。把本会话已观测点也加入
    // 覆盖网格, 旧图点贴近任何新会话观测点时按覆盖处理; 未被本次观测到的旧区域照常保留。
    CoverageGrid point_cover;
    if (new_cloud) {
        point_cover.cells.reserve(new_cloud->size() / 8 + 16);
        for (const auto& p : new_cloud->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const Eigen::Vector4f w = T * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
            addCoverage(point_cover, w.x(), w.y(), cover_cell);
        }
    }
    if (prior_cloud) {
        const float inv = 1.0f / v;
        const int64_t mask = 0x1FFFFF;
        for (const auto& p : prior_cloud->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            if (covered(Eigen::Vector3d(p.x, p.y, p.z)) ||
                isCovered(point_cover, p.x, p.y)) {
                ++st.dropped_prior_pts;
                continue;
            }
            if (!seen.insert(map_merge_detail::voxelKey(p, inv, mask)).second) continue;
            merged_cloud->push_back(p);
        }
    }
    st.prior_pts = merged_cloud->size();
    appendCloud(merged_cloud, new_cloud, &T, v, &seen);
    st.new_pts = merged_cloud->size() - st.prior_pts;
    st.merged_pts = merged_cloud->size();

    // 关键帧: 旧图在前; 新会话按 init_pose 变换后追加。
    // ★ 2026-12-02 审计 C2: KeyFrame.cloud 是**机体系**扫描 (fast_lio2_frontend:464,
    //   所有消费者都按 world = pose ∘ cloud 用)。只需换 pose, 点云不动;
    //   之前把点云也乘 init 是二次变换 -> 存出的 xzmap 新区域几何错误。

    merged_kfs.reserve(prior_kfs.size() + new_kfs.size());
    for (const auto& kf : prior_kfs) {
        if (!kf.cloud || kf.cloud->empty()) { ++st.dropped_kf; continue; }
        if (covered(kf.pose.trans)) { ++st.dropped_kf; continue; }
        merged_kfs.push_back(kf);
    }
    st.prior_kf = merged_kfs.size();
    for (const auto& kf : new_kfs) {
        if (!kf.cloud || kf.cloud->empty()) { ++st.dropped_kf; continue; }
        KeyFrame out = kf;                      // cloud 保持机体系原样
        out.pose.trans = init_pose.rot * kf.pose.trans + init_pose.trans;
        out.pose.rot = init_pose.rot * kf.pose.rot;
        out.pose.time = kf.pose.time;
        merged_kfs.push_back(out);
    }

    st.new_kf = merged_kfs.size() - st.prior_kf;

    // 观测 (射线证据): 逐帧原点 + 端点一起变换
    auto append_obs = [&](const std::vector<Observation>& src, bool transform) {
        for (const auto& ob : src) {
            if (!transform && covered(ob.origin)) { ++st.dropped_obs; continue; }
            Observation o = ob;
            if (transform) {
                o.origin = init_pose.rot * ob.origin + init_pose.trans;
                if (ob.cloud) {
                    CloudType::Ptr c(new CloudType());
                    appendCloud(c, ob.cloud, &T, 0.0f, nullptr);
                    o.cloud = c;
                }
            }
            merged_obs.push_back(o);
        }
    };
    append_obs(prior_obs, false);
    append_obs(new_obs, true);

    merged_cloud->width = static_cast<uint32_t>(merged_cloud->size());
    merged_cloud->height = 1;
    st.ok = !merged_cloud->empty() || !merged_kfs.empty();
    return st;
}

}  // namespace rosiwit_slam
