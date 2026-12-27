// src/algorithms/localization/local_map/stable_structure_verifier.cpp
#include "algorithms/localization/local_map/stable_structure_verifier.h"

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <unordered_map>

#include <pcl/kdtree/kdtree_flann.h>

namespace rosiwit_slam {
namespace stable_verify {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kSectors = 8;

struct Pose2D {
    double dx = 0.0, dy = 0.0, dyaw = 0.0;
};

// 候选位姿（次峰差用）：固定的平移 / 偏航偏移（每帧重建一次，20 个，开销可忽略）。
// 重复周期另外从本帧匹配上的稳定点里找（见 findAliases）。
std::vector<Pose2D> baseOffsets() {
    std::vector<Pose2D> offsets;
    offsets.reserve(20);
    for (double r : {0.5, 1.0, 2.0, 3.0}) {
        offsets.push_back({r, 0.0, 0.0});
        offsets.push_back({-r, 0.0, 0.0});
        offsets.push_back({0.0, r, 0.0});
        offsets.push_back({0.0, -r, 0.0});
    }
    for (double sx : {1.0, -1.0})
        for (double sy : {1.0, -1.0}) offsets.push_back({sx, sy, 0.0});
    return offsets;
}

// 对同一帧的所有候选位姿使用同一组确定性下标。
std::vector<int> selectIndices(int n, int max_points) {
    std::vector<int> sel;
    if (n <= 0) return sel;
    if (n <= max_points) {
        sel.resize(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) sel[static_cast<size_t>(i)] = i;
        return sel;
    }
    // 分层抽样保证每段恰好取一个点。下标哈希再对点数取模会在某些扫描长度
    // 上与雷达排列周期共振，甚至超过约定上限。段内抖动避免固定步长重复采同一线。
    sel.reserve(static_cast<size_t>(max_points));
    int begin = 0;
    for (int i = 0; i < max_points; ++i) {
        const int end = static_cast<int>((static_cast<int64_t>(i) + 1) * n / max_points);
        const uint32_t h = static_cast<uint32_t>(i) * 2654435761u;
        const auto offset = (static_cast<uint64_t>(h) * (end - begin)) >> 32;
        sel.push_back(begin + static_cast<int>(offset));
        begin = end;
    }
    return sel;
}

// 对稳定点云的 KD 株算一次覆盖率（只数有效点），用同一组抽样下标：不同位姿的覆盖可以直接相减。
double coverageAt(const pcl::KdTreeFLANN<PointType>& kd, const CloudType& scan, const Eigen::Matrix4d& T,
                  double inlier_dist, const std::vector<int>& sel, int* effective_out, double* residual_sum) {
    if (sel.empty()) return 0.0;
    const double thr2 = inlier_dist * inlier_dist;
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Vector3d t = T.block<3, 1>(0, 3);
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    int used = 0, eff = 0;
    double sum = 0.0;
    for (const int i : sel) {
        const auto& p = scan.points[static_cast<size_t>(i)];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const Eigen::Vector3d q = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
        PointType qp;
        qp.x = static_cast<float>(q.x());
        qp.y = static_cast<float>(q.y());
        qp.z = static_cast<float>(q.z());
        if (kd.nearestKSearch(qp, 1, idx, sq) <= 0) continue;
        ++used;
        if (sq[0] <= thr2) {
            ++eff;
            sum += std::sqrt(sq[0]);
        }
    }
    if (effective_out) *effective_out = eff;
    if (residual_sum) *residual_sum = sum;
    return used > 0 ? static_cast<double>(eff) / used : 0.0;
}

Eigen::Matrix4d offsetPose(const Eigen::Matrix4d& T, const Pose2D& o) {
    Eigen::Matrix4d Ta = T;
    const double c = std::cos(o.dyaw), s = std::sin(o.dyaw);
    Eigen::Matrix3d Rz;
    Rz << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
    Ta.block<3, 3>(0, 0) = T.block<3, 3>(0, 0) * Rz;
    Ta.block<3, 1>(0, 3) = T.block<3, 1>(0, 3) + Eigen::Vector3d(o.dx, o.dy, 0.0);
    return Ta;
}

// 从本帧匹配上的稳定点里找重复周期（整排货架错位一个柱距、重复的柱列）。周期向量从数据里取，不用世界系的固定方向：
// 把抽样的稳定点两两作差，只留长度在 [2 × 内点距离, 4 m] 的，按（长度 0.2 m、方位 10°）分桶数支持，支持多的桶取
// 桶内平均向量做候选，再用匹配率验证：平移后仍有 >= alias_min_frac 的抽样稳定点落在稳定点上的才算别名。
// 货架行在地图里可以是任何朝向，固定方向的网格在斜置时会整个漏掉（P4 复审 C-1）。
std::vector<Eigen::Vector2d> findAliases(const pcl::KdTreeFLANN<PointType>& kd, const CloudType& stable,
                                         const std::vector<size_t>& matched, const Params& p) {
    std::vector<Eigen::Vector2d> out;
    if (matched.empty() || p.max_alias_offsets == 0) return out;
    const std::vector<int> sel = selectIndices(static_cast<int>(matched.size()), p.max_alias_points);   // 均匀抽样, 与主路径同口径
    const int ns = static_cast<int>(sel.size());
    const double r_min = 2.0 * p.inlier_dist, r_max = 4.0;
    // 分桶: 长度 0.2 m 一格, 方位 10° 一格; 向量规范化到上半平面 (y > 0, 或 y == 0 且 x > 0), 正反两个方向后面都验证
    struct Bucket {
        int n = 0;
        double sx = 0.0, sy = 0.0;
    };
    std::unordered_map<uint64_t, Bucket> buckets;
    buckets.reserve(512);
    const int nbear = 18;
    for (int i = 0; i < ns; ++i) {
        const PointType& a = stable.points[matched[static_cast<size_t>(sel[static_cast<size_t>(i)])]];
        for (int j = i + 1; j < ns; ++j) {
            const PointType& b = stable.points[matched[static_cast<size_t>(sel[static_cast<size_t>(j)])]];
            double dx = static_cast<double>(b.x) - a.x, dy = static_cast<double>(b.y) - a.y;
            const double r = std::hypot(dx, dy);
            if (r < r_min || r > r_max) continue;
            if (dy < 0.0 || (dy == 0.0 && dx < 0.0)) {
                dx = -dx;
                dy = -dy;
            }
            const int rl = static_cast<int>((r - r_min) / 0.2);
            double ang = std::atan2(dy, dx);              // [0, π]
            int rb = static_cast<int>(ang / (kPi / nbear));
            if (rb >= nbear) rb = nbear - 1;
            Bucket& bk = buckets[(static_cast<uint64_t>(rl) << 32) | static_cast<uint32_t>(rb)];
            ++bk.n;
            bk.sx += dx;
            bk.sy += dy;
        }
    }
    struct Cand {
        Eigen::Vector2d d;
        int n;
    };
    std::vector<Cand> cands;
    for (const auto& kv : buckets) {
        if (kv.second.n < 3) continue;                    // 少于 3 对不成周期
        cands.push_back({Eigen::Vector2d(kv.second.sx / kv.second.n, kv.second.sy / kv.second.n), kv.second.n});
    }
    std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.n > y.n; });
    if (static_cast<int>(cands.size()) > p.max_alias_probes) cands.resize(static_cast<size_t>(p.max_alias_probes));
    const double thr2 = p.inlier_dist * p.inlier_dist;
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    const auto frac_at = [&](const Eigen::Vector2d& d) {
        int used = 0, hit = 0;
        for (int i = 0; i < ns; ++i) {
            PointType q = stable.points[matched[static_cast<size_t>(sel[static_cast<size_t>(i)])]];
            q.x += static_cast<float>(d.x());
            q.y += static_cast<float>(d.y());
            ++used;
            if (kd.nearestKSearch(q, 1, idx, sq) > 0 && sq[0] <= thr2) ++hit;
        }
        return used > 0 ? static_cast<double>(hit) / used : 0.0;
    };
    for (const Cand& c : cands) {
        for (const double sign : {1.0, -1.0}) {
            const Eigen::Vector2d d = sign * c.d;
            if (frac_at(d) < p.alias_min_frac) continue;
            bool near = false;
            for (const Eigen::Vector2d& kept : out)
                if ((kept - d).norm() < 0.35) {           // 去重半径 >= 桶的尺度, 相邻的候选只留一个
                    near = true;
                    break;
                }
            if (!near) out.push_back(d);
        }
        if (static_cast<int>(out.size()) >= p.max_alias_offsets) break;
    }
    if (static_cast<int>(out.size()) > p.max_alias_offsets) out.resize(static_cast<size_t>(p.max_alias_offsets));
    return out;
}

}  // namespace

const std::shared_ptr<pcl::KdTreeFLANN<PointType>>& FrozenStable::index() const {
    if (!kd && !empty()) {
        kd = std::make_shared<pcl::KdTreeFLANN<PointType>>();
        kd->setInputCloud(points);
    }
    return kd;
}

FrozenStable freezeStablePoints(const CloudType::Ptr& target, const std::vector<float>* w,
                                const std::vector<uint8_t>* anchor, float min_w,
                                const Eigen::Vector3d& center, double range) {
    FrozenStable out;
    out.center = center;
    if (!target || target->empty()) return out;
    const size_t n = target->size();
    const bool has_anchor = anchor && anchor->size() == n;
    const bool has_w = w && w->size() == n;
    const double r2 = range * range;
    auto within = [&](const PointType& p) {
        const double dx = p.x - center.x(), dy = p.y - center.y(), dz = p.z - center.z();
        return dx * dx + dy * dy + dz * dz <= r2;
    };
    auto pick = [&](bool anchors_only) {
        CloudType::Ptr c(new CloudType());
        c->reserve(n);
        for (size_t i = 0; i < n; ++i) {
            const PointType& p = target->points[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            if (!within(p)) continue;
            if (anchors_only) {
                if (!(*anchor)[i]) continue;
            } else if (!has_w || !((*w)[i] >= min_w)) {
                continue;
            }
            c->push_back(p);
        }
        c->width = static_cast<uint32_t>(c->size());
        c->height = 1;
        return c;
    };
    if (has_anchor) {
        CloudType::Ptr anchors = pick(true);
        if (!anchors->empty()) {
            out.points = anchors;
            out.from_learning_anchors = true;   // 学习锚：有来源证明
            return out;
        }
    }
    if (has_w) out.points = pick(false);        // 退回 W >= 锚门的底图点：没有来源证明
    return out;
}

Result verifyStableStructure(const FrozenStable& stable, const CloudType& scan_body,
                             const Eigen::Matrix4d& T, const Params& p) {
    Result r;
    if (stable.empty() || scan_body.empty() || !p.valid()) return r;
    const pcl::KdTreeFLANN<PointType>& kd = *stable.index();
    const Eigen::Vector3d sensor = T.block<3, 1>(0, 3);
    // 可见的稳定点：传感器量程内（被挡住的也算可见——它是不是反证由扫描点决定，这里只数“应该看得到多少”）。
    const double sr2 = p.sensor_range * p.sensor_range;
    for (const auto& s : stable.points->points) {
        const double dx = s.x - sensor.x(), dy = s.y - sensor.y(), dz = s.z - sensor.z();
        if (dx * dx + dy * dy + dz * dz <= sr2) ++r.visible;
    }

    const std::vector<int> sel = selectIndices(static_cast<int>(scan_body.size()), p.max_points);
    const double thr2 = p.inlier_dist * p.inlier_dist;
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Vector3d t = T.block<3, 1>(0, 3);
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    bool sector_seen[kSectors] = {false, false, false, false, false, false, false, false};
    double sum = 0.0;
    double xmin = std::numeric_limits<double>::max(), xmax = -xmin, ymin = xmin, ymax = -xmax;
    std::vector<size_t> matched;     // 匹配上的稳定点下标（找重复周期用）
    Eigen::Vector2d nsum = Eigen::Vector2d::Zero();
    int nnormal = 0;
    r.valid = true;
    for (const int i : sel) {
        const auto& pt = scan_body.points[static_cast<size_t>(i)];
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
        const Eigen::Vector3d q = R * Eigen::Vector3d(pt.x, pt.y, pt.z) + t;
        PointType qp;
        qp.x = static_cast<float>(q.x());
        qp.y = static_cast<float>(q.y());
        qp.z = static_cast<float>(q.z());
        if (kd.nearestKSearch(qp, 1, idx, sq) <= 0) continue;
        ++r.evaluated;
        if (sq[0] > thr2) continue;
        ++r.effective;
        sum += std::sqrt(sq[0]);
        const size_t si = static_cast<size_t>(idx[0]);
        matched.push_back(si);
        const PointType& s = stable.points->points[si];
        const double nx = s.normal_x, ny = s.normal_y;
        if (std::isfinite(nx) && std::isfinite(ny) && (nx * nx + ny * ny) > 1e-6) {
            // 法向方位角 → 8 扇区（法向与它的反向算同一个扇区：一面墙的两个朝向是同一个约束方向）
            double a = std::atan2(ny, nx);
            if (a < 0.0) a += kPi;
            if (a >= kPi) a -= kPi;
            const int sec = static_cast<int>(a / (kPi / kSectors)) % kSectors;
            sector_seen[sec] = true;
            const double nn = std::sqrt(nx * nx + ny * ny);
            nsum += Eigen::Vector2d(nx / nn, ny / nn);
            ++nnormal;
        }
        xmin = std::min(xmin, static_cast<double>(s.x));
        xmax = std::max(xmax, static_cast<double>(s.x));
        ymin = std::min(ymin, static_cast<double>(s.y));
        ymax = std::max(ymax, static_cast<double>(s.y));
    }
    if (r.evaluated == 0) {
        r.valid = false;
        return r;
    }
    r.coverage = static_cast<double>(r.effective) / r.evaluated;
    if (r.effective > 0) r.mean_residual = sum / r.effective;
    for (int k = 0; k < kSectors; ++k)
        if (sector_seen[k]) ++r.sectors;
    // 法向合矢量：两簇方向正好相反时合矢量为 0；只有一个方向时为 1；没有法向时按 1（永远不通过）。
    if (nnormal > 0) r.normal_resultant = nsum.norm() / nnormal;
    r.span_xy = r.effective > 0 ? std::hypot(xmax - xmin, ymax - ymin) : 0.0;
    // 有效点不够：不必再算次峰差（省时间），直接不通过。
    if (r.effective < p.min_effective) return r;

    // 次峰差：同样的扫描放在一组候选位姿上，最好的那个覆盖要比当前位姿低。候选 = 固定平移 / 偏航偏移
    // + 从本帧匹配上的稳定点里找出的重复周期（每 alias_every 次验证找一次，结果缓存在点集里）。
    if (stable.verify_count % p.alias_every == 0) stable.alias_xy = findAliases(kd, *stable.points, matched, p);
    ++stable.verify_count;
    r.alias_count = static_cast<int>(stable.alias_xy.size());
    // 候选位姿的子样本按覆盖率自适应: 覆盖越低 (新货物越多), 要抽越多点才能有足够的有效点, 否则次峰差只剩噪声。
    // 目标是子样本里有效点约 180 个，候选样本数严格受 max_offset_points_cap 限制。
    const int n_off = std::min(p.max_offset_points_cap,
                               std::max(p.max_offset_points,
                                        static_cast<int>(std::ceil(180.0 / std::max(0.05, r.coverage)))));
    const std::vector<int> sel_off = selectIndices(static_cast<int>(scan_body.size()), n_off);
    static const bool debug = std::getenv("STABLE_VERIFY_DEBUG") != nullptr;   // 诊断: 设了就把每个候选位姿的覆盖打出来
    // 子样本与主样本相同 (n <= max_offset_points) 时直接用主样本的覆盖, 省一趟遍历。
    const double cov_here = sel_off.size() == sel.size()
                                ? r.coverage
                                : coverageAt(kd, scan_body, T, p.inlier_dist, sel_off, nullptr, nullptr);
    r.coverage_ref = cov_here;
    if (debug)
        std::printf("[stable_verify] here cov=%.3f coverage=%.3f eff=%d alias=%d\n", cov_here, r.coverage, r.effective,
                    static_cast<int>(stable.alias_xy.size()));
    double best_alt = 0.0;
    const auto consider = [&](const Pose2D& o) {
        const double c = coverageAt(kd, scan_body, offsetPose(T, o), p.inlier_dist, sel_off, nullptr, nullptr);
        if (debug)
            std::printf("[stable_verify] alt dx=%.2f dy=%.2f dyaw=%.1f cov=%.3f\n", o.dx, o.dy, o.dyaw * 180.0 / kPi, c);
        best_alt = std::max(best_alt, c);
        ++r.alt_count;
    };
    for (const Pose2D& o : baseOffsets()) consider(o);
    const double dyaw = p.margin_offset_deg * kPi / 180.0;
    consider({0.0, 0.0, dyaw});
    consider({0.0, 0.0, -dyaw});
    for (const Eigen::Vector2d& a : stable.alias_xy) consider({a.x(), a.y(), 0.0});
    r.margin = cov_here - best_alt;
    const bool margin_ok = r.margin >= p.min_margin ||
                           (r.margin >= p.min_margin_floor && r.margin >= p.min_margin_rel * cov_here);

    r.constrained = r.sectors >= p.min_sectors && r.normal_resultant <= p.max_normal_resultant &&
                    r.span_xy >= p.min_span_xy && r.mean_residual >= 0.0 &&
                    r.mean_residual <= p.max_mean_residual && margin_ok;
    if (r.constrained && stable.from_learning_anchors) {
        auto area = std::make_shared<VerifiedArea>();
        for (const auto i : matched) {
            const auto& p = stable.points->points[i];
            area->add(p.x, p.y, p.z);
        }
        r.area = area;
    }
    return r;
}

}  // namespace stable_verify
}  // namespace rosiwit_slam
