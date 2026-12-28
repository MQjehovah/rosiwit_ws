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
double beamSpacing(const std::vector<double>& az, const std::vector<size_t>& order, size_t begin,
                   size_t end, std::vector<double>& gaps) {
    gaps.clear();
    gaps.reserve(end - begin);
    for (size_t k = begin; k < end; ++k) {
        const double g = az[order[k + 1]] - az[order[k]];
        if (g > kRealGap) gaps.push_back(g);
    }
    if (gaps.empty()) return 0.0;
    const auto mid = gaps.begin() + gaps.size() / 2;
    std::nth_element(gaps.begin(), mid, gaps.end());
    if (gaps.size() % 2) return *mid;
    return 0.5 * (*std::max_element(gaps.begin(), mid) + *mid);
}

// A rotating scanner usually produces one ordered run split at +/-pi.
// Check both directions; shuffled data still takes the exact total-order sort.
template<class It, class Less>
void sortRing(It first, It last, Less less) {
    if (last - first < 2) return;
    auto split = std::is_sorted_until(first, last, less);
    if (split == last) return;
    if (split == first + 1) {
        std::reverse(first, last);
        split = std::is_sorted_until(first, last, less);
        if (split == last) return;
    }
    if (less(*(last - 1), *first) && std::is_sorted(split, last, less)) {
        std::rotate(first, split, last);
    } else {
        std::sort(first, last, less);
    }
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
    uint16_t max_ring = 0;
    for (size_t i = 0; i < n; ++i) {
        if (!isFinite(pts[i])) continue;
        finite.push_back(i);
        if (pts[i].ring == kNoRing) all_ring = false;
        else max_ring = std::max(max_ring, pts[i].ring);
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

    table.beams.reserve(finite.size());
    if (!all_ring) {
        // 没有线号：无法把点归到光束，每个有限点自成一束，只支持命中与遮挡判定。
        for (size_t i : finite) emit(pts[i]);
        return table;
    }

    // Count by ring first. Equal azimuths always retain the original index
    // tie-breaker, irrespective of the direction or order of the input scan.
    std::vector<size_t> ends(static_cast<size_t>(max_ring) + 1, 0);
    std::vector<double> az(n);
    for (size_t i : finite) {
        ++ends[pts[i].ring];
        az[i] = std::atan2(static_cast<double>(pts[i].y), static_cast<double>(pts[i].x));
    }
    size_t offset = 0;
    for (size_t& cursor : ends) {
        const size_t count = cursor;
        cursor = offset;
        offset += count;
    }
    std::vector<size_t> order(finite.size());
    for (size_t i : finite) order[ends[pts[i].ring]++] = i;
    const auto less = [&az](size_t a, size_t b) {
        return az[a] != az[b] ? az[a] < az[b] : a < b;
    };
    const auto range = [pts](size_t i) {
        const double x = pts[i].x, y = pts[i].y, z = pts[i].z;
        return std::sqrt(x*x + y*y + z*z);
    };

    std::vector<double> gaps;
    size_t s = 0;
    for (const size_t end : ends) {
        if (end == s) continue;
        const size_t e = end - 1;
        sortRing(order.begin() + s, order.begin() + end, less);
        const double base = beamSpacing(az, order, s, e, gaps);
        const double tol = base > 0.0 ? std::min(kMaxTol, std::max(kMinTol, 0.5 * base)) : kMinTol;
        // 首尾相接（跨越 ±π）也算相邻：相连时从第二个点开始分组，最后把第一个点并回最后一束。
        const bool wrap_join = e > s && (az[order[s]] + 2.0 * kPi) - az[order[e]] <= tol;
        size_t k = wrap_join ? s + 1 : s;
        while (k <= e) {
            size_t j = k;
            while (j < e && az[order[j + 1]] - az[order[j]] <= tol) ++j;
            size_t best = order[k];
            // Most groups are single returns. Only compute ranges for a
            // competition, comparing the seam point last as in the original.
            if (j != k || (wrap_join && j == e)) {
                double best_range = range(best);
                for (size_t i = k + 1; i <= j; ++i) {
                    const double r = range(order[i]);
                    if (r < best_range) {
                        best_range = r;
                        best = order[i];
                    }
                }
                if (wrap_join && j == e && range(order[s]) < best_range) best = order[s];
            }
            emit(pts[best]);
            k = j + 1;
        }
        s = end;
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
