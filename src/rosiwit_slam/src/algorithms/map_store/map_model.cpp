// src/algorithms/map_store/map_model.cpp
#include "slam_core/map_model.h"

#include "algorithms/map_store/working_map_io.h"

#include <algorithm>
#include <iostream>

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
        q.intensity = (i < meta.size()) ? meta[i].w : 0.0f;
        out->push_back(q);
    }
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

bool MapModel::load(const std::string& path, bool* legacy) {
    CloudType::Ptr pts(new CloudType());
    std::vector<VoxelMeta> m;
    WorkingMapLoadResult info;
    if (!loadWorkingMap(path, *pts, m, &info)) {
        clear();
        return false;
    }
    if (legacy) *legacy = info.legacy;
    points = pts;
    meta = std::move(m);
    return true;
}

bool MapModel::save(const std::string& path) const {
    if (!points) return false;
    if (!aligned()) {
        std::cerr << "[map_model] refuse to save: points/meta size mismatch (" << size() << " vs "
                  << meta.size() << ")" << std::endl;
        return false;
    }
    return saveWorkingMap(path, *points, meta);
}

}  // namespace rosiwit_slam
