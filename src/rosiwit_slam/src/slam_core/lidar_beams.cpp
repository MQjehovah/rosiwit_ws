// src/slam_core/lidar_beams.cpp
#include "slam_core/lidar_beams.h"

namespace rosiwit_slam {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMinTol = 1e-5;      // rad
constexpr double kMaxTol = 0.035;     // rad，约 2°
constexpr double kRealGap = 1e-4;     // rad，小于它的方位角之差算同一束的多次回波

bool isFinite(const RawPoint& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

// 一条线内的相邻方位角之差里，真正属于两条不同光束的那些（大于 kRealGap）的中位数。
double beamSpacing(const std::vector<double>& az, const std::vector<size_t>& order, size_t begin, size_t end) {
    std::vector<double> gaps;
    for (size_t k = begin; k < end; ++k) {
        const double g = az[order[k + 1]] - az[order[k]];
        if (g > kRealGap) gaps.push_back(g);
    }
    if (gaps.empty()) return 0.0;
    std::sort(gaps.begin(), gaps.end());
    const size_t m = gaps.size() / 2;
    return gaps.size() % 2 == 1 ? gaps[m] : 0.5 * (gaps[m - 1] + gaps[m]);
}

}  // namespace

BeamTable buildBeamTable(const RawPoint* pts, size_t n,
                         const std::function<bool(const RawPoint&)>& removed_by_filter) {
    BeamTable table;
    table.raw_points = static_cast<uint32_t>(n);
    if (!pts || n == 0) return table;

    std::vector<size_t> finite;
    finite.reserve(n);
    bool all_ring = true;   // 整帧都有线号才能证明首回波
    for (size_t i = 0; i < n; ++i) {
        if (!isFinite(pts[i])) continue;
        finite.push_back(i);
        if (pts[i].ring == kNoRing) all_ring = false;
    }

    auto emit = [&](const RawPoint& nearest) {
        Beam b;
        b.x = nearest.x;
        b.y = nearest.y;
        b.z = nearest.z;
        b.t_ms = nearest.t_ms;
        b.ring = nearest.ring;
        const bool has_time = std::isfinite(nearest.t_ms);
        if (removed_by_filter && removed_by_filter(nearest)) {
            b.flags = kBeamFiltered;          // 近点被删掉：不让远点顶替成首回波
        } else {
            b.flags = kBeamValid;
            if (all_ring && has_time) b.flags |= kBeamCarve;
        }
        if (!all_ring) b.flags |= kBeamNoRing;
        if (!has_time) b.flags |= kBeamNoTime;
        if (beamCanCarve(b.flags)) ++table.carveable;
        table.beams.push_back(b);
    };

    if (!all_ring) {
        // 没有线号：无法把点归到光束，每个有限点自成一束，只支持命中与遮挡判定。
        for (size_t i : finite) emit(pts[i]);
        return table;
    }

    // 有线号：按线号分桶，桶内按方位角升序。方位角和距离每个点只算一次（2026-12-27 评审：以前比较子里
    // 每次比较算两次 atan2，整帧 57600 点要四十多毫秒，而且这是在跟踪线程上做的）。
    std::vector<double> az(n, 0.0), rg(n, 0.0);
    for (size_t i : finite) {
        az[i] = std::atan2(static_cast<double>(pts[i].y), static_cast<double>(pts[i].x));
        const double x = pts[i].x, y = pts[i].y, z = pts[i].z;
        rg[i] = std::sqrt(x * x + y * y + z * z);
    }
    std::vector<size_t> order = finite;
    std::sort(order.begin(), order.end(), [pts, &az](size_t a, size_t b) {
        if (pts[a].ring != pts[b].ring) return pts[a].ring < pts[b].ring;
        if (az[a] != az[b]) return az[a] < az[b];
        return a < b;
    });

    const size_t total = order.size();
    std::vector<std::pair<size_t, size_t>> groups;
    size_t s = 0;
    while (s < total) {
        size_t e = s;
        while (e + 1 < total && pts[order[e + 1]].ring == pts[order[s]].ring) ++e;   // 桶 [s, e]

        const double base = beamSpacing(az, order, s, e);
        const double tol = base > 0.0 ? std::min(kMaxTol, std::max(kMinTol, 0.5 * base)) : kMinTol;
        // 首尾相接（跨越 ±π）也算相邻：相连时从第二个点开始分组，最后把第一个点并回最后一束。
        const bool wrap_join = e > s && (az[order[s]] + 2.0 * kPi) - az[order[e]] <= tol;
        groups.clear();
        size_t k = wrap_join ? s + 1 : s;
        while (k <= e) {
            size_t j = k;
            while (j < e && az[order[j + 1]] - az[order[j]] <= tol) ++j;
            groups.emplace_back(k, j);
            k = j + 1;
        }
        for (size_t gi = 0; gi < groups.size(); ++gi) {
            size_t best = groups[gi].first;
            double best_range = rg[order[best]];
            for (size_t j = groups[gi].first + 1; j <= groups[gi].second; ++j) {
                const double r = rg[order[j]];
                if (r < best_range) {
                    best_range = r;
                    best = j;
                }
            }
            // 接缝那束多看一个点：第一个点（方位角最小）与最后一个点属于同一束光。只比这一个点，
            // 不能把区间起点改成 s（那会把整条线都并进最后一束，接缝处的真实首回波被别处的近点顶替）。
            if (wrap_join && gi + 1 == groups.size() && rg[order[s]] < best_range) best = s;
            emit(pts[order[best]]);
        }
        s = e + 1;
    }
    return table;
}

BeamRays transformBeams(const BeamTable& table, double span_ms, const BeamPoseAt& at) {
    BeamRays out;
    out.rays.reserve(table.beams.size());
    if (!at) return out;
    for (const Beam& b : table.beams) {
        double alpha = 1.0;                      // 没有采样时间：按帧末处理
        if (std::isfinite(b.t_ms) && span_ms > 0.0) alpha = static_cast<double>(b.t_ms) / span_ms;
        alpha = std::min(1.0, std::max(0.0, alpha));
        const Eigen::Isometry3d T = at(alpha);
        const Eigen::Vector3d origin = T * Eigen::Vector3d::Zero();
        const Eigen::Vector3d end = T * Eigen::Vector3d(static_cast<double>(b.x), static_cast<double>(b.y),
                                                        static_cast<double>(b.z));
        const Eigen::Vector3d delta = end - origin;
        const double range = delta.norm();
        BeamRay r;
        r.flags = b.flags;
        if (std::isfinite(range) && range > 0.0) {
            r.origin = origin.cast<float>();
            r.dir = (delta / range).cast<float>();
            r.range = static_cast<float>(range);
        } else {
            // 光心与回波重合：没有方向可言，这束光不再提供任何东西
            r.flags &= static_cast<uint8_t>(~(kBeamValid | kBeamCarve));
        }
        if (beamCanCarve(r.flags)) ++out.carveable;
        out.rays.push_back(r);
    }
    return out;
}

BeamRays toWorld(const BeamRays& rays, const Eigen::Matrix3d& rot, const Eigen::Vector3d& trans) {
    BeamRays out = rays;
    for (BeamRay& r : out.rays) {
        r.origin = (rot * r.origin.cast<double>() + trans).cast<float>();
        r.dir = (rot * r.dir.cast<double>()).cast<float>();
    }
    return out;
}

}  // namespace rosiwit_slam
