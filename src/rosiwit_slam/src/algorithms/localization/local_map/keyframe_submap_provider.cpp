// src/algorithms/localization/local_map/keyframe_submap_provider.cpp
#include "algorithms/localization/local_map/keyframe_submap_provider.h"
#include "algorithms/localization/localization_utils.h"
#include <cmath>
#include <sstream>
#include <unordered_map>
#include <algorithm>

namespace rosiwit_slam {

void KeyframeSubmapProvider::setMap(const std::string& map_path, const CloudType::Ptr& global_map) {
    (void)map_path;
    // 不再 filterFinite 整图拷贝 (把 124 MB 的图再拷一份) —— 只有"无关键帧注入"
    // 的兜底路径会遍历它, 有限性检查放在遍历循环里做, 代价可以忽略。
    m_map = global_map;
    m_model.reset();
    m_kfs.clear();
    m_pose_tree_ready = false;
    m_have_injected = false;
}

void KeyframeSubmapProvider::setModel(const std::string& map_path,
                                      const MapModelPtr& model) {
    setMap(map_path, model ? model->points : CloudType::Ptr());
    m_model = model;   // 兜底分块用 meta[i].w 过滤 (intensity 不再是 w)
}

std::string KeyframeSubmapProvider::memStatsJson() const {
    const double MB = 1024.0 * 1024.0;
    size_t kf_pts = 0;
    for (const auto& k : m_kfs) if (k.world) kf_pts += k.world->size();
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(1);
    os << "{\"kfs\":" << m_kfs.size()
       << ",\"kf_pts\":" << kf_pts
       << ",\"kf_mb\":" << static_cast<double>(kf_pts * 16) / MB   // PointXYZ(16B)
       << "}";
    return os.str();
}

void KeyframeSubmapProvider::setKeyframes(const std::vector<LocalKeyframe>& keyframes) {
    m_kfs.clear();
    m_kfs.reserve(keyframes.size());
    for (const auto& kf : keyframes) {
        if (!kf.cloud || kf.cloud->empty()) continue;
        Kf k;
        k.pose = kf.pose;
        CloudType::Ptr tmp(new CloudType());
        tmp->reserve(kf.cloud->size());
        for (const auto& p : kf.cloud->points) {
            const Eigen::Vector3d q = kf.pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + kf.pose.trans;
            PointType w;
            w.x = static_cast<float>(q.x());
            w.y = static_cast<float>(q.y());
            w.z = static_cast<float>(q.z());
            tmp->push_back(w);
        }
        // 先按 voxel 降采样再存: 1607 个关键帧原样存世界系副本会吃掉 ~2GB,
        // 而 getLocalMap 合并后本来就要降采样到同一体素 —— 提前做一次, 内存和建目标都省.
        if (m_cfg.voxel_resolution > 0 && !tmp->empty())
            tmp = downsampleCloud(tmp, m_cfg.voxel_resolution);
        // 2026-11-29: 压成 PointXYZ (16B/点) 常驻 —— 拼装目标只用 xyz;
        // 关键帧不需要 w, intensity 保持原意 (反射率), 不再塞权重。
        k.world.reset(new pcl::PointCloud<pcl::PointXYZ>());
        k.world->reserve(tmp->size());
        for (const auto& p : tmp->points) {
            pcl::PointXYZ q;
            q.x = p.x; q.y = p.y; q.z = p.z;
            k.world->push_back(q);
        }
        m_kfs.push_back(std::move(k));
    }
    m_have_injected = true;
    buildPoseTree();
}

void KeyframeSubmapProvider::buildPoseTree() {
    m_pose_cloud.reset(new CloudType());
    m_pose_cloud->reserve(m_kfs.size());
    for (const auto& k : m_kfs) {
        PointType p;
        p.x = static_cast<float>(k.pose.trans.x());
        p.y = static_cast<float>(k.pose.trans.y());
        p.z = static_cast<float>(k.pose.trans.z());
        m_pose_cloud->push_back(p);
    }
    m_pose_kdtree.setInputCloud(m_pose_cloud);
    m_pose_tree_ready = !m_kfs.empty();
}

void KeyframeSubmapProvider::buildFromMapFallback() {
    // 无关键帧注入: 用全局地图按 XY 分块合成虚拟关键帧 (每组点=一帧, 质心=位姿)
    if (!m_map || m_map->empty()) return;
    const double cell = m_cfg.cell_size > 0 ? m_cfg.cell_size : 10.0;

    struct Acc { Eigen::Vector3d sum = Eigen::Vector3d::Zero(); long n = 0; CloudType::Ptr cloud = nullptr; };
    std::unordered_map<long long, Acc> cells;
    auto key = [](long long cx, long long cy) {
        return static_cast<long long>((static_cast<unsigned long long>(cx) << 32) ^
                                      static_cast<unsigned int>(cy));
    };

    // w-map (2026-11-25): 目标只收 w>=64 的点 —— 2026-11-25 现场口径:
    // w<64 都是未确认点 (提交 w=8, 每 view +8, 8 个 view 确认), 瞬态 (人/临时物)
    // 不进匹配目标。w 来自模型的 meta (intensity 只表示反射率)。
    // 没有 model (旧调用方注入的是裸点云) 时退回 intensity 语义。
    const bool use_meta = (m_model && m_model->aligned());
    for (size_t i = 0; i < m_map->points.size(); ++i) {
        const auto& p = m_map->points[i];
        const float w = use_meta ? m_model->meta[i].w : p.intensity;
        if (w < 64.0f) continue;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const long long cx = static_cast<long long>(std::floor(p.x / cell));
        const long long cy = static_cast<long long>(std::floor(p.y / cell));
        Acc& a = cells[key(cx, cy)];
        if (!a.cloud) a.cloud.reset(new CloudType());
        a.cloud->push_back(p);
        a.sum += Eigen::Vector3d(p.x, p.y, p.z);
        ++a.n;
    }

    m_kfs.clear();
    m_kfs.reserve(cells.size());
    for (auto& kv : cells) {
        Acc& a = kv.second;
        if (!a.cloud || a.cloud->empty()) continue;
        Kf k;
        k.pose.trans = a.sum / static_cast<double>(a.n);
        k.pose.rot = M3D::Identity();
        k.world.reset(new pcl::PointCloud<pcl::PointXYZ>());
        k.world->reserve(a.cloud->size());
        for (const auto& p : a.cloud->points) {
            pcl::PointXYZ q;
            q.x = p.x; q.y = p.y; q.z = p.z;
            k.world->push_back(q);
        }
        m_kfs.push_back(std::move(k));
    }
    buildPoseTree();
}

void KeyframeSubmapProvider::addWorldPoint(float x, float y, float z, float w) {
    if (m_kfs.empty()) return;
    size_t best = 0; double bd = 1e18;
    for (size_t i = 0; i < m_kfs.size(); ++i) {
        const double dx = m_kfs[i].pose.trans.x() - x;
        const double dy = m_kfs[i].pose.trans.y() - y;
        const double d = dx * dx + dy * dy;
        if (d < bd) { bd = d; best = i; }
    }
    pcl::PointXYZ qi;
    qi.x = x; qi.y = y; qi.z = z;
    (void)w;   // 关键帧不维护 w (w 在账本里单独维护)
    m_kfs[best].world->push_back(qi);
}

CloudType::Ptr KeyframeSubmapProvider::getLocalMap(const PoseStamped& pose) {
    CloudType::Ptr out(new CloudType());
    if (!m_pose_tree_ready && !m_have_injected) buildFromMapFallback();
    if (m_kfs.empty() || !m_pose_tree_ready) return out;

    const double radius = m_cfg.radius > 0 ? m_cfg.radius : 60.0;
    const double r2 = radius * radius;
    const int k = std::min<int>(std::max(1, m_cfg.max_keyframes),
                                static_cast<int>(m_kfs.size()));

    PointType q;
    q.x = static_cast<float>(pose.trans.x());
    q.y = static_cast<float>(pose.trans.y());
    q.z = static_cast<float>(pose.trans.z());
    std::vector<int> idx(k);
    std::vector<float> sq(k);
    const int found = m_pose_kdtree.nearestKSearch(q, k, idx, sq);
    for (int i = 0; i < found; ++i) {
        if (sq[i] > r2) break;  // 升序, 后续更远
        const auto& wsrc = m_kfs[idx[i]].world;
        if (!wsrc || wsrc->empty()) continue;
        out->reserve(out->size() + wsrc->size());
        for (const auto& p : wsrc->points) {
            PointType t;
            t.x = p.x; t.y = p.y; t.z = p.z;
            out->push_back(t);
        }
    }
    if (m_cfg.voxel_resolution > 0 && !out->empty())
        out = downsampleCloud(out, m_cfg.voxel_resolution);
    return out;
}

} // namespace rosiwit_slam
