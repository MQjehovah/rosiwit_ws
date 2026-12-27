// src/algorithms/map_store/map_model.cpp
#include "slam_core/map_model.h"
#include "slam_core/map_evidence.h"

#include "algorithms/map_store/working_map_io.h"

#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <unordered_set>

namespace rosiwit_slam {

void MapModel::syncMeta(const VoxelMeta& fill) {
    const size_t n = size();
    if (meta.size() > n) {
        meta.resize(n);
        return;
    }
    if (meta.size() < n) meta.resize(n, fill);
}

void MapModel::push(const PointType& p, const VoxelMeta& m) {
    if (!points) points.reset(new CloudType());
    points->push_back(p);
    meta.push_back(m);
}

void MapModel::clear() {
    if (points) points->clear();
    meta.clear();
}

void MapModel::reserve(size_t n) {
    if (points) points->reserve(n);
    meta.reserve(n);
}

CloudType::Ptr MapModel::toWeightedCloud() const {
    CloudType::Ptr out(new CloudType());
    if (!points) return out;
    out->reserve(size());
    for (size_t i = 0; i < size(); ++i) {
        PointType q = points->points[i];
        // 调试视图: intensity 承载 0~255 刻度的 W (现场按这个范围配色); 模型里的 W 是 0~1。
        q.intensity = (i < meta.size()) ? meta[i].w * map_evidence::kLegacyScale : 0.0f;
        out->push_back(q);
    }
    return out;
}

MapModelPtr MapModel::clone() const {
    auto out = std::make_shared<MapModel>();
    if (points) out->points.reset(new CloudType(*points));
    out->meta = meta;
    return out;
}

std::shared_ptr<MapModel> MapModel::filterMinWeight(float min_w) const {
    auto out = std::make_shared<MapModel>();
    const size_t n = size();
    out->reserve(n);
    for (size_t i = 0; i < n; ++i) {
        if (i >= meta.size()) break;              // 不变式被破坏时到此为止, 不越界
        if (meta[i].w < min_w) continue;
        out->push(points->points[i], meta[i]);
    }
    return out;
}

MapModelPtr MapModel::downsampleVoxel(float voxel) const {
    auto out = std::make_shared<MapModel>();
    if (!points) return out;
    const float inv = 1.0f / std::max(0.05f, voxel);
    std::unordered_set<uint64_t> seen;
    seen.reserve(size() / 4 + 8);
    out->reserve(size() / 4 + 8);
    for (size_t i = 0; i < size(); ++i) {
        const PointType& p = points->points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        // A retired representative must not claim the voxel before a live replacement.
        if (i < meta.size() && (meta[i].flags & (VoxelMeta::kDrop | VoxelMeta::kDead))) continue;
        const int32_t ix = static_cast<int32_t>(std::floor(p.x * inv));
        const int32_t iy = static_cast<int32_t>(std::floor(p.y * inv));
        const int32_t iz = static_cast<int32_t>(std::floor(p.z * inv));
        // 与 localization_pipeline.cpp 里既有的 voxelDownsample 同一套哈希:
        // 换哈希会改变工作图内容 (切图/落盘的点集), 不做"顺手优化"。
        const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(ix)) * 73856093ull) ^
                             (static_cast<uint64_t>(static_cast<uint32_t>(iy)) * 19349663ull) ^
                             (static_cast<uint64_t>(static_cast<uint32_t>(iz)) * 83492791ull);
        if (!seen.insert(key).second) continue;
        out->push(p, (i < meta.size()) ? meta[i] : VoxelMeta{});
    }
    return out;
}

void MapModel::suppressNear(const CloudType& overlay, double radius) {
    if (!points || points->empty() || overlay.empty() || radius <= 0.0) return;
    pcl::KdTreeFLANN<PointType> kd;
    kd.setInputCloud(overlay.makeShared());
    const double r2 = radius * radius;
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    size_t keep = 0;
    for (size_t i = 0; i < size(); ++i) {
        const PointType& p = points->points[i];
        const bool near = (kd.nearestKSearch(p, 1, idx, sq) > 0 && sq[0] <= r2);
        if (near) continue;
        if (keep != i && i < meta.size()) {
            points->points[keep] = p;
            meta[keep] = meta[i];
        }
        ++keep;
    }
    if (keep < size()) {
        points->points.resize(keep);
        if (meta.size() > keep) meta.resize(keep);
        points->width = static_cast<uint32_t>(keep);
        points->height = 1;
    }
}

bool MapModel::load(const std::string& path, WorkingMapLoadResult* info) {
    WorkingMapLoadResult local;
    CloudType::Ptr pts(new CloudType());
    std::vector<VoxelMeta> m;
    const bool ok = loadWorkingMap(path, *pts, m, &local);
    if (info) *info = local;
    if (!ok) {
        clear();
        return false;
    }
    points = pts;
    meta = std::move(m);
    return true;
}

bool MapModel::save(const std::string& path, std::string* error) const {
    if (!points) {
        if (error) *error = "no point cloud";
        return false;
    }
    if (!aligned()) {
        const std::string why = "points/meta size mismatch (" + std::to_string(size()) + " vs " +
                                std::to_string(meta.size()) + ")";
        if (error) *error = why;
        std::cerr << "[map_model] refuse to save: " << why << std::endl;
        return false;
    }
    return saveWorkingMap(path, *points, meta, error);
}

}  // namespace rosiwit_slam
