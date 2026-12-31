// src/algorithms/localization/landmark/landmark_axis_tracker.cpp
#include "algorithms/localization/landmark/landmark_axis_tracker.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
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
    if (body_pts.empty() || map_pts.empty() || !pose.trans.allFinite() || !pose.rot.allFinite()) return out;
    Eigen::Vector3d axis(axis_in.x(), axis_in.y(), 0.0);
    if (!axis.allFinite() || axis.norm() < 0.2) { out.reason = "axis"; return out; }
    axis.normalize();
    const Eigen::Vector3d perp(-axis.y(), axis.x(), 0.0);

    // 1) 当前帧高强点 -> world，按 XY 半径聚类（同一反光贴多束/多点只算一个簇）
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
                    if (std::abs(clusters[ci].sz / clusters[ci].n - w.z()) > m_cfg.height_tol_m) continue;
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
            if (clusters.size() >= 128) { out.reason = "clutter"; return out; }
            clusters.push_back(c);
            grid[cell_key(ix, iy)].push_back(hit);
        }
        Cluster& c = clusters[hit];
        c.sx += w.x(); c.sy += w.y(); c.sz += w.z();
        c.max_i = std::max(c.max_i, p.intensity);
        c.n += 1;
    }
    if (clusters.empty()) { out.reason = "few_points"; return out; }

    // 2) 观测簇的 (s, l) 坐标（沿弱轴 / 横向）
    std::vector<double> cs, cl;
    cs.reserve(clusters.size());
    cl.reserve(clusters.size());
    double min_s = std::numeric_limits<double>::max();
    double max_s = -std::numeric_limits<double>::max();
    double min_l = std::numeric_limits<double>::max();
    double max_l = -std::numeric_limits<double>::max();
    for (const auto& c : clusters) {
        const double ox = c.sx / static_cast<double>(c.n);
        const double oy = c.sy / static_cast<double>(c.n);
        const double s = ox * axis.x() + oy * axis.y();
        const double l = ox * perp.x() + oy * perp.y();
        cs.push_back(s);
        cl.push_back(l);
        min_s = std::min(min_s, s); max_s = std::max(max_s, s);
        min_l = std::min(min_l, l); max_l = std::max(max_l, l);
    }

    const double search_range = std::max(0.1, m_cfg.signature.search_radius_m);
    const double lat_tol = std::max(0.05, m_cfg.match_lateral_tol_m);
    const double vote_tol = std::max(0.01, m_cfg.joint_vote_tol_m);
    const double peak_sep =
        std::max(std::max(0.02, m_cfg.match_inlier_m), 2.0 * vote_tol);
    const double min_offset_gate = m_cfg.max_offset_m > 0.0 ? m_cfg.max_offset_m : 0.0;

    // 3) map landmark -> (s, l)，按观测簇的包围盒预筛
    struct MapSL { double s, l, z; };
    std::vector<MapSL> mpts;
    mpts.reserve(map_pts.size());
    for (const auto& mp : map_pts) {
        if (!std::isfinite(mp.x) || !std::isfinite(mp.y)) continue;
        const double s = mp.x * axis.x() + mp.y * axis.y();
        const double l = mp.x * perp.x() + mp.y * perp.y();
        if (s < min_s - search_range - 1e-6 || s > max_s + search_range + 1e-6) continue;
        if (l < min_l - lat_tol - 1e-6 || l > max_l + lat_tol + 1e-6) continue;
        if (std::isfinite(mp.z)) mpts.push_back({s, l, mp.z});
    }
    if (mpts.empty()) { out.reason = "no_match"; return out; }

    // 4) 每个观测簇在搜索窗内、横向容差内的候选沿轴偏移 (map_s - obs_s)
    struct Cand { double d; int mi; };
    std::vector<std::vector<Cand>> cands(clusters.size());
    std::vector<double> all_d;
    const double center_l = perp.dot(pose.trans);
    for (size_t i = 0; i < clusters.size(); ++i) {
        for (size_t j = 0; j < mpts.size(); ++j) {
            if (std::fabs(mpts[j].l - cl[i]) > lat_tol ||
                (mpts[j].l-center_l)*(cl[i]-center_l) < 0 ||
                std::abs(mpts[j].z - clusters[i].sz/clusters[i].n) > m_cfg.height_tol_m) continue;
            const double d = mpts[j].s - cs[i];
            if (std::fabs(d) > search_range) continue;
            cands[i].push_back({d, static_cast<int>(j)});
            if (all_d.size() >= 2048) { out.reason = "clutter"; return out; }
            all_d.push_back(d);
        }
        std::sort(cands[i].begin(), cands[i].end(),
                  [](const Cand& a, const Cand& b) { return a.d < b.d; });
    }
    if (all_d.empty()) { out.reason = "no_match"; return out; }

    // 5) 候选偏移聚类为假设（近距离假设合并，避免逐值重复评估）
    std::vector<double> hyps;
    {
        std::sort(all_d.begin(), all_d.end());
        const double htol = 0.25 * vote_tol;
        size_t i = 0;
        while (i < all_d.size()) {
            size_t j = i + 1;
            double sum = all_d[i];
            int cnt = 1;
            while (j < all_d.size() && all_d[j] - all_d[i] <= htol) {
                sum += all_d[j];
                ++j;
                ++cnt;
            }
            hyps.push_back(sum / static_cast<double>(cnt));
            i = j;
        }
    }

    // 6) 联合投票：每个观测簇在 vote_tol 内投给最近的候选偏移；map landmark 一对一。
    struct Vote { int votes = 0; double h = 0.0; double offset = 0.0; double spread = 0.0; double first_s = 0.; };
    auto eval = [&](double h) -> Vote {
        struct Pick { double ad; double d; int mi; };
        std::vector<Pick> picks;
        picks.reserve(clusters.size());
        for (size_t i = 0; i < cands.size(); ++i) {
            if (cands[i].empty()) continue;
            auto it = std::lower_bound(
                cands[i].begin(), cands[i].end(), h,
                [](const Cand& c, double v) { return c.d < v; });
            const Cand* best_c = nullptr;
            double best_ad = std::numeric_limits<double>::max();
            if (it != cands[i].end()) {
                best_c = &(*it);
                best_ad = std::fabs(it->d - h);
            }
            if (it != cands[i].begin()) {
                const auto prev = it - 1;
                const double ad = std::fabs(prev->d - h);
                if (ad < best_ad) { best_ad = ad; best_c = &(*prev); }
            }
            if (best_c && best_ad <= vote_tol) {
                picks.push_back({best_ad, best_c->d, best_c->mi});
            }
        }
        std::sort(picks.begin(), picks.end(), [](const Pick& a, const Pick& b) {
            if (std::fabs(a.ad - b.ad) > 1e-12) return a.ad < b.ad;
            return a.d < b.d;
        });
        std::vector<char> used_map(mpts.size(), 0);
        double sum = 0.0;
        double sum2 = 0.0;
        int cnt = 0;
        double first_s = std::numeric_limits<double>::max();
        std::vector<int> accepted_map;
        for (const auto& p : picks) {
            if (used_map[static_cast<size_t>(p.mi)]) continue;
            used_map[static_cast<size_t>(p.mi)] = 1;
            // Different height returns of one vertical strip can discriminate
            // the pattern, but cannot independently confirm the translation.
            const auto& m = mpts[p.mi];
            if (std::any_of(accepted_map.begin(), accepted_map.end(), [&](int i) {
                    const double ds = m.s - mpts[i].s, dl = m.l - mpts[i].l;
                    return ds*ds + dl*dl < cm*cm;
                })) continue;
            accepted_map.push_back(p.mi);
            first_s = std::min(first_s, m.s);
            sum += p.d;
            sum2 += p.d * p.d;
            ++cnt;
        }
        Vote v;
        v.votes = cnt;
        v.first_s = first_s;
        v.h = h;
        if (cnt > 0) {
            const double mean = sum / static_cast<double>(cnt);
            const double var = std::max(0.0, sum2 / static_cast<double>(cnt) - mean * mean);
            v.offset = mean;
            v.spread = std::sqrt(var);
        }
        return v;
    };

    Vote best;
    std::vector<Vote> votes;
    for (double h : hyps) {
        const Vote v = eval(h);
        votes.push_back(v);
        if (v.votes > best.votes ||
            (v.votes == best.votes && v.votes > 0 && v.spread < best.spread - 1e-12)) {
            best = v;
        }
    }
    if (best.votes <= 0) { out.reason = "no_match"; return out; }
    // 用后验均值再评估一次，吸收簇内残余抖动
    {
        const Vote refined = eval(best.offset);
        if (refined.votes >= best.votes) best = refined;
    }

    // 7) 次高峰：与主峰中心分离超过 peak_sep 的其他假设中的最高票数
    int second = 0;
    for (const auto& v : votes) {
        const double h = v.h;
        if (v.votes == best.votes && (min_offset_gate <= 0 || std::abs(v.offset) <= min_offset_gate))
            out.peaks.push_back({v.offset, v.spread, v.first_s, v.votes});
        if (std::fabs(h - best.h) <= peak_sep ||
            std::fabs(h - best.offset) <= peak_sep) {
            continue;
        }
        if (v.votes > second) second = v.votes;
    }

    out.score = static_cast<double>(best.votes);
    out.second = static_cast<double>(second);
    out.overlap = static_cast<double>(best.votes) /
                  static_cast<double>(std::max<size_t>(1, clusters.size()));

    const int need = std::max(1, m_cfg.min_match_landmarks);
    if (best.votes < need) { out.reason = "few_matches"; return out; }
    const int margin = std::max(0, m_cfg.joint_min_margin);
    if (second >= best.votes || (best.votes - second) < margin) {
        out.reason = "no_unique_match";
        return out;
    }
    if (min_offset_gate > 0.0 && std::fabs(best.offset) > min_offset_gate) {
        out.reason = "offset";
        return out;
    }
    const double base =
        best.votes >= 2 ? 0.10 / std::sqrt(static_cast<double>(best.votes)) : 0.25;
    const double amb_pen = 1.0 + 0.35 * std::max(0, second);
    const double sigma = std::max(
        0.05, (base + best.spread) * amb_pen * std::max(0.1, m_cfg.sigma_scale));
    out.valid = true;
    out.axis = axis;
    out.offset = best.offset;
    out.sigma = std::min(0.8, sigma);
    out.reason = "ok";
    return out;
}

}  // namespace rosiwit_slam
