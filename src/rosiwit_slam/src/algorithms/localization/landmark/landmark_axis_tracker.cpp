// src/algorithms/localization/landmark/landmark_axis_tracker.cpp
#include "algorithms/localization/landmark/landmark_axis_tracker.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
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

AxisObservation LandmarkAxisTracker::observeSparse(
        const std::vector<IntensityLandmarkPoint>& body_pts,
        const PoseStamped& pose,
        const std::vector<IntensityLandmarkPoint>& map_pts,
        const Eigen::Vector3d& axis_in) const {
    AxisObservation out;
    out.reason = "no_input";
    out.map_points = static_cast<int>(std::min<size_t>(map_pts.size(), 1000000000u));
    out.scan_points = static_cast<int>(std::min<size_t>(body_pts.size(), 1000000000u));
    if (!m_cfg.enabled) { out.reason = "disabled"; return out; }
    if (body_pts.empty() || map_pts.empty()) return out;
    Eigen::Vector3d axis(axis_in.x(), axis_in.y(), 0.0);
    if (!axis.allFinite() || axis.norm() < 0.2) { out.reason = "axis"; return out; }
    axis.normalize();
    const Eigen::Vector3d perp(-axis.y(), axis.x(), 0.0);

    // 1) 当前帧高强点 -> world, 按 XY 半径聚类 (同一反光贴多束/多点只算一个).
    struct Cluster {
        double sx = 0.0, sy = 0.0, sz = 0.0;
        double ax = 0.0, ay = 0.0;   // anchor (首个点, 做网格索引)
        float max_i = 0.0f;
        int n = 0;
    };
    const double cm = std::max(0.05, m_cfg.match_cluster_m);
    auto cell_key = [](int64_t ix, int64_t iy) -> uint64_t {
        return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
               static_cast<uint64_t>(static_cast<uint32_t>(iy));
    };
    auto cell_of = [cm](double v) -> int64_t {
        return static_cast<int64_t>(std::floor(v / cm));
    };
    std::vector<Cluster> clusters;
    std::unordered_map<uint64_t, std::vector<int>> grid;
    for (const auto& p : body_pts) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(p.intensity)) {
            continue;
        }
        const Eigen::Vector3d w =
            pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
        const int64_t ix = cell_of(w.x()), iy = cell_of(w.y());
        int hit = -1;
        double best_d2 = cm * cm;
        for (int dx = -1; dx <= 1 && hit < 0; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                const auto it = grid.find(cell_key(ix + dx, iy + dy));
                if (it == grid.end()) continue;
                for (int ci : it->second) {
                    const double ddx = clusters[ci].ax - w.x();
                    const double ddy = clusters[ci].ay - w.y();
                    const double d2 = ddx * ddx + ddy * ddy;
                    if (d2 <= best_d2) { best_d2 = d2; hit = ci; }
                }
            }
        }
        if (hit < 0) {
            Cluster c;
            c.ax = w.x(); c.ay = w.y();
            hit = static_cast<int>(clusters.size());
            clusters.push_back(c);
            grid[cell_key(ix, iy)].push_back(hit);
        }
        Cluster& c = clusters[hit];
        c.sx += w.x(); c.sy += w.y(); c.sz += w.z();
        c.max_i = std::max(c.max_i, p.intensity);
        c.n += 1;
    }
    if (clusters.empty()) { out.reason = "few_points"; return out; }

    // 2) 每个观测簇在 map landmark 里找 (横向 ±tol, 沿轴 ±assoc_r) 候选;
    //    沿轴只在 max_offset_m 内找 (反光贴密贴时 3m 搜索窗会同时命中前后两个锚点,
    //    把本来唯一可用的匹配误判成模糊).
    const double assoc_lim =
        std::max(0.05, std::min(m_cfg.max_offset_m, m_cfg.signature.search_radius_m));
    const double search_r = std::max(0.1, assoc_lim);
    const double lat_tol = std::max(0.05, m_cfg.match_lateral_tol_m);
    const double inlier_m = std::max(0.02, m_cfg.match_inlier_m);
    std::vector<double> deltas;
    std::vector<std::vector<double>> all_cands;
    all_cands.reserve(clusters.size());
    int ambiguous = 0;
    for (const auto& c : clusters) {
        const double ox = c.sx / static_cast<double>(c.n);
        const double oy = c.sy / static_cast<double>(c.n);
        const Eigen::Vector3d ow(ox, oy, c.sz / static_cast<double>(c.n));
        const double so = ow.dot(axis);
        const double lo = ow.dot(perp);
        std::vector<double> cand;
        for (const auto& mp : map_pts) {
            if (!std::isfinite(mp.x) || !std::isfinite(mp.y)) continue;
            const Eigen::Vector3d mw(mp.x, mp.y, mp.z);
            const double lm = mw.dot(perp);
            if (std::fabs(lm - lo) > lat_tol) continue;
            const double sm = mw.dot(axis);
            const double d = sm - so;
            if (std::fabs(d) > search_r) continue;
            cand.push_back(d);
        }
        if (cand.size() == 1) {
            deltas.push_back(cand[0]);
        } else if (cand.size() > 1) {
            ++ambiguous;
        }
        all_cands.push_back(std::move(cand));
    }
    out.second = static_cast<double>(ambiguous);
    out.overlap = clusters.empty()
                      ? 0.0
                      : static_cast<double>(deltas.size()) /
                            static_cast<double>(clusters.size());

    // 3a) 唯一候选簇的偏移一致性 (原有逻辑): 找 inlier_m 邻域内票数最多的候选.
    double uniq_off = 0.0;
    int uniq_inliers = 0;
    double uniq_spread = 0.0;
    for (double d0 : deltas) {
        double sum = 0.0;
        int cnt = 0;
        for (double d : deltas) {
            if (std::fabs(d - d0) <= inlier_m) { sum += d; ++cnt; }
        }
        if (cnt < uniq_inliers) continue;
        const double mean = sum / static_cast<double>(cnt);
        double sq = 0.0;
        for (double d : deltas) {
            if (std::fabs(d - d0) <= inlier_m) {
                const double e = d - mean;
                sq += e * e;
            }
        }
        const double spread = std::sqrt(sq / static_cast<double>(cnt));
        if (cnt > uniq_inliers || (cnt == uniq_inliers && spread < uniq_spread)) {
            uniq_inliers = cnt;
            uniq_off = mean;
            uniq_spread = spread;
        }
    }
    const int need = std::max(1, m_cfg.min_match_landmarks);
    out.score = static_cast<double>(uniq_inliers);
    // 竞争偏移也达到 need 票: 说明存在同等可信的另一个沿轴解, 不能任选一个接受.
    bool competing_tie = false;
    if (uniq_inliers >= need && std::fabs(uniq_off) <= m_cfg.max_offset_m &&
        std::fabs(uniq_off) <= search_r) {
        int competing_inliers = 0;
        for (double d0 : deltas) {
            if (std::fabs(d0 - uniq_off) <= 2.0 * inlier_m) continue;
            int cnt = 0;
            for (double d : deltas)
                if (std::fabs(d - d0) <= inlier_m) ++cnt;
            competing_inliers = std::max(competing_inliers, cnt);
        }
        if (competing_inliers >= need) {
            competing_tie = true;
        } else {
            const double base = uniq_inliers >= 2
                                    ? 0.10 / std::sqrt(static_cast<double>(uniq_inliers))
                                    : 0.25;
            const double amb_penalty = 1.0 + 0.35 * std::max(0, ambiguous);
            const double sigma = std::max(
                0.05, (base + uniq_spread) * amb_penalty * std::max(0.1, m_cfg.sigma_scale));
            out.valid = true;
            out.axis = axis;
            out.offset = uniq_off;
            out.sigma = std::min(0.8, sigma);
            out.reason = "ok";
            return out;
        }
    }

    // 3b) 密集反光贴: 每个簇可能同时命中多个 map 锚点; 用联合投票匹配多簇的相对位置
    //     模式 (每个簇对候选偏移投票, 取票数最多且领先次峰足够多的偏移).
    if (clusters.size() >= 2) {
        std::vector<double> hyps;
        for (const auto& cand : all_cands) {
            hyps.insert(hyps.end(), cand.begin(), cand.end());
        }
        std::sort(hyps.begin(), hyps.end());
        hyps.erase(std::unique(hyps.begin(), hyps.end()), hyps.end());
        const double vote_tol = std::max(0.01, m_cfg.joint_vote_tol_m);
        if (!hyps.empty()) {
            const int jmin = std::max(2, m_cfg.joint_min_votes);
            int best_votes = 0;
            double best_h = 0.0;
            std::vector<double> best_chosen;
            for (double h : hyps) {
                int votes = 0;
                std::vector<double> chosen;
                for (const auto& cand : all_cands) {
                    if (cand.empty()) continue;
                    double near = cand[0];
                    double best_abs = std::fabs(cand[0] - h);
                    for (size_t k = 1; k < cand.size(); ++k) {
                        const double a = std::fabs(cand[k] - h);
                        if (a < best_abs) { best_abs = a; near = cand[k]; }
                    }
                    if (best_abs <= vote_tol) {
                        ++votes;
                        chosen.push_back(near);
                    }
                }
                if (votes > best_votes) {
                    best_votes = votes;
                    best_h = h;
                    best_chosen = std::move(chosen);
                }
            }
            int second_votes = 0;
            for (double h : hyps) {
                if (std::fabs(h - best_h) <= 2.0 * vote_tol) continue;
                int votes = 0;
                for (const auto& cand : all_cands) {
                    if (cand.empty()) continue;
                    double best_abs = std::fabs(cand[0] - h);
                    for (size_t k = 1; k < cand.size(); ++k) {
                        best_abs = std::min(best_abs, std::fabs(cand[k] - h));
                    }
                    if (best_abs <= vote_tol) ++votes;
                }
                second_votes = std::max(second_votes, votes);
            }
            if (second_votes >= need && best_votes >= need) {
                competing_tie = true;   // 另一个偏移同样达到最少票数
            }
            if (!competing_tie && best_votes >= jmin &&
                best_votes - second_votes >= m_cfg.joint_min_margin) {
                double sum = 0.0;
                for (double d : best_chosen) sum += d;
                const double off = best_chosen.empty()
                                       ? 0.0
                                       : sum / static_cast<double>(best_chosen.size());
                double sq = 0.0;
                for (double d : best_chosen) {
                    const double e = d - off;
                    sq += e * e;
                }
                const double spread =
                    best_chosen.empty()
                        ? 0.0
                        : std::sqrt(sq / static_cast<double>(best_chosen.size()));
                if (std::fabs(off) <= m_cfg.max_offset_m &&
                    std::fabs(off) <= search_r) {
                    const double base =
                        0.10 / std::sqrt(static_cast<double>(best_votes));
                    const double amb_penalty = 1.0 + 0.35 * std::max(0, second_votes);
                    const double sigma = std::max(
                        0.05,
                        (base + spread) * amb_penalty * std::max(0.1, m_cfg.sigma_scale));
                    out.valid = true;
                    out.axis = axis;
                    out.offset = off;
                    out.sigma = std::min(0.8, sigma);
                    out.score = static_cast<double>(best_votes);
                    out.second = static_cast<double>(second_votes);
                    out.overlap =
                        static_cast<double>(best_votes) /
                        static_cast<double>(std::max<size_t>(1, clusters.size()));
                    out.reason = "ok";
                    return out;
                }
            }
        }
    }

    if (competing_tie || ambiguous > 0) {
        out.reason = "no_unique_match";
        return out;
    }
    if (uniq_inliers > 0) {
        out.reason = "few_matches";
        return out;
    }
    out.reason = "no_match";
    return out;
}

}  // namespace rosiwit_slam
