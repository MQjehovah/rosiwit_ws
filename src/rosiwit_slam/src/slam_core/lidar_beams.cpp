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

double azimuth(const RawPoint& p) { return std::atan2(static_cast<double>(p.y), static_cast<double>(p.x)); }

double rangeOf(const RawPoint& p) {
    const double x = p.x, y = p.y, z = p.z;
    return std::sqrt(x * x + y * y + z * z);
}

// 一条线内的相邻方位角之差里，真正属于两条不同光束的那些（大于 kRealGap）的中位数。
double beamSpacing(const std::vector<double>& az, size_t begin, size_t end) {
    std::vector<double> gaps;
    for (size_t k = begin; k < end; ++k) {
        const double g = az[k + 1] - az[k];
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

    // 有线号：按线号分桶，桶内按方位角升序。
    std::vector<size_t> order = finite;
    std::sort(order.begin(), order.end(), [pts](size_t a, size_t b) {
        if (pts[a].ring != pts[b].ring) return pts[a].ring < pts[b].ring;
        const double aa = azimuth(pts[a]), ab = azimuth(pts[b]);
        if (aa != ab) return aa < ab;
        return a < b;
    });
    std::vector<double> az(order.size());
    for (size_t k = 0; k < order.size(); ++k) az[k] = azimuth(pts[order[k]]);

    auto emitGroup = [pts, &order, &emit](size_t begin, size_t end) {
        size_t best = begin;
        double best_range = rangeOf(pts[order[begin]]);
        for (size_t k = begin + 1; k <= end; ++k) {
            const double r = rangeOf(pts[order[k]]);
            if (r < best_range) {
                best_range = r;
                best = k;
            }
        }
        emit(pts[order[best]]);
    };

    const size_t total = order.size();
    size_t s = 0;
    while (s < total) {
        size_t e = s;
        while (e + 1 < total && pts[order[e + 1]].ring == pts[order[s]].ring) ++e;   // 桶 [s, e]

        const double base = beamSpacing(az, s, e);
        const double tol = base > 0.0 ? std::min(kMaxTol, std::max(kMinTol, 0.5 * base)) : kMinTol;
        // 首尾相接（跨越 ±π）也算相邻：相连时从第二个点开始分组，最后把第一个点并回最后一束。
        const bool wrap_join = e > s && (az[s] + 2.0 * kPi) - az[e] <= tol;
        std::vector<std::pair<size_t, size_t>> groups;
        size_t k = wrap_join ? s + 1 : s;
        while (k <= e) {
            size_t j = k;
            while (j < e && az[j + 1] - az[j] <= tol) ++j;
            groups.emplace_back(k, j);
            k = j + 1;
        }
        if (wrap_join && !groups.empty()) groups.back().first = s;

        for (const auto& g : groups) emitGroup(g.first, g.second);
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
