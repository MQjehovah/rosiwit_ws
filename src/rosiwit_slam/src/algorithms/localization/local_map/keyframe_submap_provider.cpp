// src/algorithms/localization/local_map/keyframe_submap_provider.cpp
#include "algorithms/localization/local_map/keyframe_submap_provider.h"
#include "algorithms/localization/localization_utils.h"
#include "slam_core/map_evidence.h"
#include "slam_core/i_map_maintainer.h"
#include <cmath>
#include <sstream>
#include <unordered_map>
#include <algorithm>

namespace rosiwit_slam {
namespace {
std::array<int8_t, 3> packNormal(const PointType& p) {
    Eigen::Vector3f n(p.normal_x, p.normal_y, p.normal_z);
    if (!n.allFinite() || n.squaredNorm() < 1e-8f) return {};
    n.normalize();
    return {{static_cast<int8_t>(std::lround(127 * n.x())),
             static_cast<int8_t>(std::lround(127 * n.y())),
             static_cast<int8_t>(std::lround(127 * n.z()))}};
}
}

void KeyframeSubmapProvider::setMap(const std::string& map_path, const CloudType::Ptr& global_map) {
    (void)map_path;
    // 不再 filterFinite 整图拷贝 (把 124 MB 的图再拷一份) —— 只有"无关键帧注入"
    // 的兜底路径会遍历它, 有限性检查放在遍历循环里做, 代价可以忽略。
    m_map = global_map;
    m_model.reset();
    m_edits.clear();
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
       << ",\"kf_mb\":" << static_cast<double>(kf_pts * 23) / MB
       << "}";
    return os.str();
}

void KeyframeSubmapProvider::setKeyframes(const std::vector<LocalKeyframe>& keyframes) {
    m_kfs.clear();
    m_edits.clear();
    // The original keyframes outlive deleted surfaces. Their detail is usable
    // only in bins still represented by a matchable base point after restart.
    std::unordered_map<int64_t, float> base;
    const bool restrict_bins = m_use_ledger && m_model && m_model->aligned();
    if (restrict_bins) {
        for (size_t i = 0; i < m_model->size(); ++i) {
            const auto& p = m_model->points->points[i];
            const auto& meta = m_model->meta[i];
            if (!p.getVector3fMap().allFinite() || (meta.flags & VoxelMeta::kNovel) ||
                !mapPointMatchable(meta, m_cfg.w_min, m_cfg.isolate_volatile)) continue;
            base.emplace(bin(p.x,p.y,p.z), meta.w);
        }
    }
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
            w.getNormalVector3fMap() = kf.pose.rot.cast<float>() * p.getNormalVector3fMap();
            tmp->push_back(w);
        }
        // 先按 voxel 降采样再存: 1607 个关键帧原样存世界系副本会吃掉 ~2GB,
        // 而 getLocalMap 合并后本来就要降采样到同一体素 —— 提前做一次, 内存和建目标都省.
        if (m_cfg.voxel_resolution > 0 && !tmp->empty())
            tmp = downsampleCloud(tmp, m_cfg.voxel_resolution);
        // Store compact world positions and parallel normal/weight channels.
        k.world.reset(new pcl::PointCloud<pcl::PointXYZ>());
        k.world->reserve(tmp->size());
        k.w.reserve(tmp->size());
        k.normals.reserve(tmp->size());
        for (const auto& p : tmp->points) {
            if (!p.getVector3fMap().allFinite()) continue;
            const auto found = base.find(bin(p.x,p.y,p.z));
            if (restrict_bins && found == base.end()) continue;
            k.w.push_back(restrict_bins ? found->second : map_evidence::kDefaultBaseW);
            pcl::PointXYZ q;
            q.x = p.x; q.y = p.y; q.z = p.z;
            k.world->push_back(q);
            k.normals.push_back(packNormal(p));
        }
        if (k.world && !k.world->empty() && k.w.size() == k.world->size())
            m_kfs.push_back(std::move(k));
    }
    // 过滤后全部为空时不能标记已注入，否则 getLocalMap 会跳过 map fallback 永远返回空目标。
    m_have_injected = !m_kfs.empty();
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

    struct Acc {
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        long n = 0;
        CloudType::Ptr cloud = nullptr;
        std::vector<float> w;      // 与 cloud 同 index (meta.w)
    };
    std::unordered_map<long long, Acc> cells;
    auto key = [](long long cx, long long cy) {
        return static_cast<long long>((static_cast<unsigned long long>(cx) << 32) ^
                                      static_cast<unsigned int>(cy));
    };

    // w-map (2026-11-25): 目标只收"已确认"的点 —— 2026-11-25 现场口径: w<64 都是未确认点
    // (提交 w=8, 每 view +8, 8 个 view 确认), 瞬态 (人/临时物) 不进匹配目标。
    // Working-map IO handles legacy intensity conversion. A raw map has no weight channel.
    //   判据 = mapPointMatchable (与 map store 共用): 提交点 (kNovel) 要 w >= w_min
    //   (= maintainer.match_w_min, 有维护器时管道设的) —— 上次会话提交后没确认完的点,
    //   重启后也不能凭"重启"进目标; 底图点只按历史口径 (w >= 64)。
    const bool use_meta = (m_model && m_model->aligned());
    const float commit_min_w = static_cast<float>(m_cfg.w_min > 0 ? m_cfg.w_min : 0);
    for (size_t i = 0; i < m_map->points.size(); ++i) {
        const auto& p = m_map->points[i];
        const float w = use_meta ? m_model->meta[i].w : map_evidence::kDefaultBaseW;
        if (use_meta ? !mapPointMatchable(m_model->meta[i], commit_min_w, m_cfg.isolate_volatile)
                     : !map_evidence::passesGate(w, map_evidence::kBaseMatchFloor)) continue;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const long long cx = static_cast<long long>(std::floor(p.x / cell));
        const long long cy = static_cast<long long>(std::floor(p.y / cell));
        Acc& a = cells[key(cx, cy)];
        if (!a.cloud) a.cloud.reset(new CloudType());
        a.cloud->push_back(p);
        a.w.push_back(w);          // w 的唯一真源: meta[i].w (两条通道一起走)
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
        k.normals.reserve(a.cloud->size());
        for (const auto& p : a.cloud->points) {
            pcl::PointXYZ q;
            q.x = p.x; q.y = p.y; q.z = p.z;
            k.world->push_back(q);
            k.normals.push_back(packNormal(p));
        }
        k.w = std::move(a.w);     // 与 k.world 同 index / 同顺序
        m_kfs.push_back(std::move(k));
    }
    buildPoseTree();
}

int64_t KeyframeSubmapProvider::bin(float x, float y, float z) const {
    return IMapMaintainer::voxelKeyOf(int(std::floor(x/m_leaf)), int(std::floor(y/m_leaf)),
                                     int(std::floor(z/m_leaf)));
}

void KeyframeSubmapProvider::addWorldPoint(float x, float y, float z, float w) {
    PointType p{};
    p.x = x; p.y = y; p.z = z;
    upsertWorldPoint(p,w,m_leaf);
}

void KeyframeSubmapProvider::upsertWorldPoint(const PointType& p, float w, double voxel) {
    if (!p.getVector3fMap().allFinite() || !(w > 0.f)) return;
    if (m_edits.empty() && voxel > 0) m_leaf = voxel;
    m_edits[bin(p.x,p.y,p.z)] = Edit{p.x,p.y,p.z,w,packNormal(p)};
}

void KeyframeSubmapProvider::removeWorldPoint(float x, float y, float z, double voxel) {
    if (m_edits.empty() && voxel > 0) m_leaf = voxel;
    m_edits[bin(x,y,z)] = Edit{};
}

CloudType::Ptr KeyframeSubmapProvider::getLocalMap(const PoseStamped& pose) {
    std::vector<float> w;
    return getLocalMap(pose, w);
}

CloudType::Ptr KeyframeSubmapProvider::getLocalMap(const PoseStamped& pose,
                                                   std::vector<float>& out_w) {
    CloudType::Ptr out(new CloudType());
    out_w.clear();
    if (!m_pose_tree_ready && !m_have_injected) buildFromMapFallback();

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
    const int found = k && m_pose_tree_ready ? m_pose_kdtree.nearestKSearch(q, k, idx, sq) : 0;
    for (int i = 0; i < found; ++i) {
        if (sq[i] > r2) break;  // 升序, 后续更远
        const auto& kf = m_kfs[idx[i]];
        const auto& wsrc = kf.world;
        if (!wsrc || wsrc->empty()) continue;
        // 权重与点必须成对: 长度不一致的关键帧整帧跳过 (宁可不填 w, 不要错位)
        if (kf.w.size() != wsrc->size()) continue;
        out->reserve(out->size() + wsrc->size());
        out_w.reserve(out_w.size() + wsrc->size());
        for (size_t j = 0; j < wsrc->points.size(); ++j) {
            if (kf.w[j] <= 0.0f) continue;    // 退出匹配的点 (removeWorldPoint): 有效性过滤, 查询时跳过
            const auto& p = wsrc->points[j];
            if (!m_edits.empty() && m_edits.count(bin(p.x,p.y,p.z))) continue;
            PointType t;
            t.x = p.x; t.y = p.y; t.z = p.z;
            if (j < kf.normals.size()) {
                const auto& n = kf.normals[j];
                t.normal_x = n[0] / 127.f;
                t.normal_y = n[1] / 127.f;
                t.normal_z = n[2] / 127.f;
            }
            out->push_back(t);          // 注意: intensity 保持 0 (反射率), w 在 out_w
            out_w.push_back(kf.w[j]);
        }
    }
    for (const auto& entry : m_edits) {
        const auto& e = entry.second;
        if (e.w <= 0 || (V3D(e.x,e.y,e.z)-pose.trans).squaredNorm() > r2) continue;
        PointType t{};
        t.x = e.x; t.y = e.y; t.z = e.z;
        t.normal_x = e.normal[0]/127.f;
        t.normal_y = e.normal[1]/127.f;
        t.normal_z = e.normal[2]/127.f;
        out->push_back(t);
        out_w.push_back(e.w);
    }
    if (m_cfg.voxel_resolution > 0 && !out->empty()) {
        std::vector<float> w_ds;
        out = downsampleCloudWithWeights(out, out_w, m_cfg.voxel_resolution, w_ds);
        out_w = std::move(w_ds);
    }
    return out;
}

} // namespace rosiwit_slam
