// src/algorithms/localization/localization_utils.cpp
#include <cmath>
#include "algorithms/localization/localization_utils.h"
#include <cmath>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace rosiwit_slam {

CloudType::Ptr downsampleCloud(const CloudType::Ptr& in, double resolution) {
    CloudType::Ptr out(new CloudType());
    if (!in || in->empty()) return out;
    if (resolution <= 0.0) { *out = *in; return out; }
    pcl::VoxelGrid<PointType> vg;
    vg.setInputCloud(in);
    vg.setLeafSize(static_cast<float>(resolution),
                   static_cast<float>(resolution),
                   static_cast<float>(resolution));
    vg.filter(*out);
    return out;
}

CloudType::Ptr downsampleCloudWithWeights(const CloudType::Ptr& in,
                                          const std::vector<float>& w,
                                          double resolution,
                                          std::vector<float>& out_w) {
    CloudType::Ptr out(new CloudType());
    out_w.clear();
    if (!in || in->empty()) return out;
    if (w.size() != in->size()) {          // 权重对不上: 退化成普通降采样 (不猜)
        return downsampleCloud(in, resolution);
    }
    if (resolution <= 0.0) { *out = *in; out_w = w; return out; }

    pcl::VoxelGrid<PointType> vg;
    vg.setInputCloud(in);
    vg.setLeafSize(static_cast<float>(resolution), static_cast<float>(resolution),
                   static_cast<float>(resolution));
    vg.setSaveLeafLayout(true);
    vg.filter(*out);

    // leaf layout: 以"体素线性下标"索引, 值是输出点下标 (空体素 = -1)。
    // 用 VoxelGrid 自己的 min_b/divb_mul 复算每个输入点的体素下标, 就能把 w 聚到
    // 对应的输出点上 —— 几何仍是 PCL 算的, 不改变目标点位置。
    const auto layout = vg.getLeafLayout();
    const Eigen::Vector3i minb = vg.getMinBoxCoordinates();
    const Eigen::Vector3i mul = vg.getDivisionMultiplier();
    const double inv = 1.0 / resolution;
    out_w.assign(out->size(), 0.0f);
    std::vector<float> cnt(out->size(), 0.0f);
    for (size_t i = 0; i < in->size(); ++i) {
        const auto& p = in->points[i];
        const int i0 = static_cast<int>(std::floor(p.x * inv)) - minb[0];
        const int i1 = static_cast<int>(std::floor(p.y * inv)) - minb[1];
        const int i2 = static_cast<int>(std::floor(p.z * inv)) - minb[2];
        const int64_t k = static_cast<int64_t>(i0) * mul[0] + static_cast<int64_t>(i1) * mul[1] +
                          static_cast<int64_t>(i2) * mul[2];
        if (k < 0 || k >= static_cast<int64_t>(layout.size())) continue;
        const int oi = layout[static_cast<size_t>(k)];
        if (oi < 0 || static_cast<size_t>(oi) >= out_w.size()) continue;
        out_w[static_cast<size_t>(oi)] += w[i];
        cnt[static_cast<size_t>(oi)] += 1.0f;
    }
    for (size_t i = 0; i < out_w.size(); ++i)
        if (cnt[i] > 0.0f) out_w[i] /= cnt[i];
    return out;
}

CloudType::Ptr filterFinite(const CloudType::Ptr& in) {    CloudType::Ptr out(new CloudType());
    if (!in) return out;
    out->reserve(in->size());
    for (const auto& p : in->points) {
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
            out->push_back(p);
    }
    return out;
}

double yawFromRot(const M3D& R) {
    return std::atan2(R(1, 0), R(0, 0));
}

void poseDelta(const PoseStamped& a, const PoseStamped& b, V3D& dt, double& angle_rad) {
    const M3D dR = b.rot.transpose() * a.rot;
    dt = a.trans - b.trans;
    Eigen::AngleAxisd aa(dR);
    angle_rad = aa.angle();
}

void poseInnovation(const PoseStamped& match, const PoseStamped& pred,
                    Eigen::Matrix<double, 6, 1>& e) {
    const M3D dR = pred.rot.transpose() * match.rot;
    Eigen::AngleAxisd aa(dR);
    V3D axis = aa.axis();
    if (!axis.allFinite()) axis = V3D::Zero();
    e.head<3>() = axis * aa.angle();
    e.tail<3>() = match.trans - pred.trans;
}

void suppressBaseByOverlay(CloudType::Ptr& cloud, const CloudType::Ptr& overlay,
                           double radius) {
    if (!cloud || cloud->empty() || !overlay || overlay->empty() || radius <= 0) return;
    pcl::KdTreeFLANN<PointType> kd;
    kd.setInputCloud(overlay);
    CloudType::Ptr out(new CloudType());
    out->reserve(cloud->size());
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    const double r2 = radius * radius;
    for (const auto& p : cloud->points) {
        if (kd.nearestKSearch(p, 1, idx, sq) <= 0 || sq[0] > r2) out->push_back(p);
    }
    cloud = out;
}


CloudType::Ptr cropRadius(const pcl::KdTreeFLANN<PointType>& kdtree,
                          const CloudType::Ptr& cloud, const V3D& center, double radius,
                          double max_points) {
    CloudType::Ptr out(new CloudType());
    if (!cloud || cloud->empty() || radius <= 0.0) return out;
    if (kdtree.getInputCloud() == nullptr) return out;

    std::vector<int> ids;
    std::vector<float> sq;
    const float r = static_cast<float>(radius);
    PointType query;
    query.x = static_cast<float>(center.x());
    query.y = static_cast<float>(center.y());
    query.z = static_cast<float>(center.z());
    if (kdtree.radiusSearch(query, r, ids, sq) <= 0) {
        return out;
    }
    // 半径内点太多时等间隔抽稀 (GICP 的代价主要由源/目标点数决定)
    const size_t step = (max_points > 0 && ids.size() > static_cast<size_t>(max_points))
                            ? static_cast<size_t>(std::ceil(ids.size() / max_points))
                            : 1;
    out->reserve(ids.size() / step + 1);
    for (size_t i = 0; i < ids.size(); i += step) {
        out->push_back(cloud->points[static_cast<size_t>(ids[i])]);
    }
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    out->is_dense = false;
    return out;
}

CloudType::Ptr cropRadius(const CloudType::Ptr& cloud, const V3D& center, double radius) {
    CloudType::Ptr out(new CloudType());
    if (!cloud || cloud->empty() || radius <= 0.0) return out;
    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(cloud);
    return cropRadius(kdtree, cloud, center, radius);
}

} // namespace rosiwit_slam
