// src/algorithms/localization/global/triangle_desc_global_localizer.cpp
#include "algorithms/localization/global/triangle_desc_global_localizer.h"

#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>

namespace rosiwit_slam {

void TriangleDescGlobalLocalizer::configure(const GlobalLocalizeConfig& cfg) {
    m_cfg = cfg;
    m_tcfg = cfg.triangle;
}

bool TriangleDescGlobalLocalizer::setMap(const std::string& map_path,
                                         const CloudType::Ptr& global_map) {
    (void)map_path;
    if (!global_map || global_map->empty()) return false;
    // 没有关键帧: 用全局图的体素中心合成地点 (供 reloc_bench / 无关键帧场景)。
    std::vector<Eigen::Vector3d> all;
    all.reserve(global_map->size());
    for (const auto& p : global_map->points) {
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
            all.emplace_back(p.x, p.y, p.z);
    }
    const std::vector<Eigen::Vector3d> centers =
        selectKeypoints(all, std::max(1.0, m_tcfg.db_spacing), m_tcfg.db_max_places);
    return buildFromCenters(global_map, centers);
}

bool TriangleDescGlobalLocalizer::setMapWithKeyframes(
        const std::string& map_path, const CloudType::Ptr& global_map,
        const std::vector<LocalKeyframe>& keyframes) {
    (void)map_path;
    if (!global_map || global_map->empty()) return false;
    if (keyframes.empty()) return setMap(map_path, global_map);

    // 按位姿抽稀: 互相至少隔 db_spacing, 上限 db_max_places。
    std::vector<Eigen::Vector3d> centers;
    const int max_places = std::max(1, m_tcfg.db_max_places);
    centers.reserve(static_cast<size_t>(std::min(keyframes.size(),
                                                 static_cast<size_t>(max_places))));
    const double spacing2 = std::max(0.0, m_tcfg.db_spacing) * std::max(0.0, m_tcfg.db_spacing);
    for (const auto& kf : keyframes) {
        if (!kf.pose.trans.allFinite()) continue;
        bool near = false;
        for (const auto& c : centers) {
            if ((c - kf.pose.trans).squaredNorm() < spacing2) { near = true; break; }
        }
        if (near) continue;
        centers.push_back(kf.pose.trans);
        if (static_cast<int>(centers.size()) >= std::max(1, m_tcfg.db_max_places)) break;
    }
    if (centers.empty()) return setMap(map_path, global_map);
    return buildFromCenters(global_map, centers);
}

bool TriangleDescGlobalLocalizer::buildFromCenters(
        const CloudType::Ptr& map, const std::vector<Eigen::Vector3d>& centers) {
    if (!map || map->empty() || centers.empty()) return false;
    auto db = std::make_shared<Database>();
    pcl::KdTreeFLANN<PointType> kdt;
    kdt.setInputCloud(map);

    const double r = std::max(1.0, m_tcfg.db_radius);
    std::vector<int> idx;
    std::vector<float> sq;
    std::vector<Eigen::Vector3d> crop;
    for (const auto& c : centers) {
        if (static_cast<int>(db->places.size()) >= std::max(1, m_tcfg.db_max_places)) break;
        PointType q;
        q.x = static_cast<float>(c.x());
        q.y = static_cast<float>(c.y());
        q.z = static_cast<float>(c.z());
        idx.clear();
        sq.clear();
        if (kdt.radiusSearch(q, r, idx, sq) <= 0) continue;
        crop.clear();
        crop.reserve(idx.size());
        for (int i : idx) {
            const auto& p = map->points[static_cast<size_t>(i)];
            if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
                crop.emplace_back(p.x, p.y, p.z);
        }
        if (crop.size() < 10) continue;
        const auto kps = selectKeypoints(crop, m_tcfg.keypoint_voxel, m_tcfg.max_keypoints);
        const auto descs = buildTriangleDescriptors(kps, m_tcfg);
        if (descs.empty()) continue;
        const int pid = static_cast<int>(db->places.size());
        db->places.push_back(Place{c});
        for (const auto& d : descs) {
            db->desc.push_back(d);
            db->desc_place.push_back(pid);
        }
    }
    if (db->desc.empty()) {
        std::cerr << "[TriReloc] build failed: no triangle descriptor" << std::endl;
        return false;
    }
    db->index = buildTriangleIndex(db->desc);
    {
        std::lock_guard<std::mutex> lk(m_db_mu);
        m_db = db;
    }
    {
        std::lock_guard<std::mutex> lk(m_frame_mu);
        m_frames.clear();
        m_last_tick_scan = nullptr;
    }
    std::ostringstream os;
    os << "[TriReloc] db ready: places=" << db->places.size()
       << " desc=" << db->desc.size();
    std::cout << os.str() << std::endl;
    return true;
}

int TriangleDescGlobalLocalizer::query(const CloudType::Ptr& scan,
                                       std::vector<GlobalCandidate>& out,
                                       Eigen::Vector3d* place) const {
    out.clear();
    if (place) *place = Eigen::Vector3d::Zero();
    const auto db = snapshot();
    if (!db || db->desc.empty() || !scan || scan->empty()) return 0;

    std::vector<Eigen::Vector3d> all;
    all.reserve(scan->size());
    for (const auto& p : scan->points) {
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
            all.emplace_back(p.x, p.y, p.z);
    }
    const auto kps = selectKeypoints(all, m_tcfg.keypoint_voxel, m_tcfg.max_keypoints);
    const auto qdesc = buildTriangleDescriptors(kps, m_tcfg);
    if (qdesc.empty()) return 0;

    auto cands = matchTriangles(qdesc, db->desc, db->index, m_tcfg, 16);
    if (cands.empty()) return 0;

    out.reserve(cands.size());
    for (const auto& c : cands) {
        int pid = -1;
        double best2 = std::numeric_limits<double>::max();
        for (size_t i = 0; i < db->places.size(); ++i) {
            const double d2 = (db->places[i].center - c.trans).squaredNorm();
            if (d2 < best2) { best2 = d2; pid = static_cast<int>(i); }
        }
        GlobalCandidate gc;
        gc.pose.rot = c.rot;
        gc.pose.trans = c.trans;
        gc.score = c.score;
        gc.id = pid;
        out.push_back(gc);
    }
    if (place) {
        const int pid = out.empty() ? -1 : out.front().id;
        *place = (pid >= 0 && pid < static_cast<int>(db->places.size()))
                     ? db->places[static_cast<size_t>(pid)].center
                     : out.front().pose.trans;
    }
    return static_cast<int>(out.size());
}

void TriangleDescGlobalLocalizer::tick(const CloudType::Ptr& scan, double time) {
    if (!m_tcfg.temporal_enabled || !scan || scan->empty()) return;
    {
        std::lock_guard<std::mutex> lk(m_frame_mu);
        if (scan.get() == m_last_tick_scan) return;
    }
    std::vector<GlobalCandidate> cands;
    Eigen::Vector3d place = Eigen::Vector3d::Zero();
    const int n = query(scan, cands, &place);

    std::lock_guard<std::mutex> lk(m_frame_mu);
    if (m_last_tick_time > 0.0 && time > m_last_tick_time && time - m_last_tick_time > 0.5) {
        m_frames.clear();
    }
    m_last_tick_scan = scan.get();
    m_last_tick_time = time;
    if (n <= 0 || !place.allFinite()) {
        m_frames.clear();   // 序列中断: 下一帧重新开始累计
        return;
    }
    Frame f;
    f.time = time;
    f.place = place;
    f.has_place = true;
    f.cands = std::move(cands);
    m_frames.push_back(std::move(f));
    const size_t keep = static_cast<size_t>(std::max(1, m_tcfg.temporal_frames));
    while (m_frames.size() > keep) m_frames.erase(m_frames.begin());
}

int TriangleDescGlobalLocalizer::localizeTopK(const CloudType::Ptr& scan, int max_k,
                                              std::vector<GlobalCandidate>& out) {
    out.clear();
    max_k = std::max(1, max_k);
    if (m_tcfg.temporal_enabled) {
        std::lock_guard<std::mutex> lk(m_frame_mu);
        if (scan && scan.get() == m_last_tick_scan && !m_frames.empty()) {
            std::vector<Eigen::Vector3d> places;
            places.reserve(m_frames.size());
            for (const auto& f : m_frames) {
                if (f.has_place) places.push_back(f.place);
            }
            if (!placeSequenceConsistent(places, m_tcfg.temporal_frames,
                                         m_tcfg.temporal_place_tol)) {
                return 0;
            }
            out = m_frames.back().cands;
            if (static_cast<int>(out.size()) > max_k) out.resize(static_cast<size_t>(max_k));
            return static_cast<int>(out.size());
        }
    }
    // 没有 tick (bench / 单帧调用): 直接查一次, 不做时序确认。
    std::vector<GlobalCandidate> cands;
    Eigen::Vector3d place;
    const int n = query(scan, cands, &place);
    if (n <= 0) return 0;
    const int nret = std::min<int>(max_k, cands.size());
    out.assign(cands.begin(), cands.begin() + nret);
    return nret;
}

bool TriangleDescGlobalLocalizer::localize(const CloudType::Ptr& scan, GlobalCandidate& out) {
    std::vector<GlobalCandidate> cands;
    if (localizeTopK(scan, 1, cands) <= 0) return false;
    out = cands.front();
    return true;
}

std::string TriangleDescGlobalLocalizer::memStatsJson() const {
    const auto db = snapshot();
    std::ostringstream os;
    if (!db) {
        os << "{\"places\":0,\"desc\":0}";
        return os.str();
    }
    os << "{\"places\":" << db->places.size() << ",\"desc\":" << db->desc.size() << "}";
    return os.str();
}

}  // namespace rosiwit_slam
