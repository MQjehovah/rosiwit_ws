// src/algorithms/localization/landmark/landmark_axis_tracker.cpp
#include "algorithms/localization/landmark/landmark_axis_tracker.h"

#include <cmath>
#include <vector>

namespace rosiwit_slam {

AxisObservation LandmarkAxisTracker::observe(const CloudType::Ptr& scan_body,
                                             const PoseStamped& pose,
                                             const CloudType::Ptr& map_world,
                                             const Eigen::Vector3d& axis_in) const {
    AxisObservation out;
    if (!m_cfg.enabled) { out.reason = "disabled"; return out; }
    if (!scan_body || scan_body->empty() || !map_world || map_world->empty()) {
        out.reason = "no_input";
        return out;
    }
    Eigen::Vector3d axis(axis_in.x(), axis_in.y(), 0.0);
    if (!axis.allFinite() || axis.norm() < 0.2) { out.reason = "axis"; return out; }
    axis.normalize();

    // 目标: 世界系点 + 反射率
    std::vector<Eigen::Vector3d> map_pts;
    std::vector<float> map_int;
    map_pts.reserve(map_world->size());
    map_int.reserve(map_world->size());
    for (const auto& p : map_world->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        map_pts.emplace_back(p.x, p.y, p.z);
        map_int.push_back(p.intensity);
    }
    // 扫描: 用当前位姿搬到世界系
    std::vector<Eigen::Vector3d> scan_pts;
    std::vector<float> scan_int;
    scan_pts.reserve(scan_body->size());
    scan_int.reserve(scan_body->size());
    for (const auto& p : scan_body->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        scan_pts.push_back(pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans);
        scan_int.push_back(p.intensity);
    }
    const size_t min_in = static_cast<size_t>(std::max(1, m_cfg.min_input_points));
    if (map_pts.size() < min_in || scan_pts.size() < min_in) {
        out.reason = "few_points";
        return out;
    }

    const double center_s = pose.trans.dot(axis);
    const auto map_sig = buildLongitudinalSignature(map_pts, &map_int, axis, center_s,
                                                    m_cfg.signature);
    const auto scan_sig = buildLongitudinalSignature(scan_pts, &scan_int, axis, center_s,
                                                     m_cfg.signature);
    out.map_points = static_cast<int>(map_sig.points);
    out.scan_points = static_cast<int>(scan_sig.points);
    const size_t min_sig = static_cast<size_t>(std::max(1, m_cfg.min_sig_points));
    if (map_sig.points < min_sig || scan_sig.points < min_sig) {
        out.reason = "sig_points";
        return out;
    }

    const auto m = correlateLongitudinal(map_sig, scan_sig, m_cfg.signature);
    out.score = m.score;
    out.second = m.second;
    out.overlap = m.overlap;
    out.offset = m.offset;
    if (!m.ok) {
        out.reason = m.reason && m.reason[0] ? m.reason : "correlate";
        return out;
    }
    if (std::fabs(m.offset) > m_cfg.max_offset_m) { out.reason = "offset"; return out; }

    out.valid = true;
    out.axis = axis;
    out.sigma = std::max(0.03, m.sigma * std::max(0.1, m_cfg.sigma_scale));
    out.reason = "ok";
    return out;
}

}  // namespace rosiwit_slam
