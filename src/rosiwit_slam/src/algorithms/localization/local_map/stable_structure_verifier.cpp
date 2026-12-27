// src/algorithms/localization/local_map/stable_structure_verifier.cpp
#include "algorithms/localization/local_map/stable_structure_verifier.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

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

// 均匀抽样：按下标做乘法哈希后取，与点云里点的排列顺序无关（按步长抽在“稳定点排前面、货物排后面”的扫描里会有偏：
// 子样本里稳定点太少，次峰差只剩噪声）。确定性：同一个 n、max_points 给出同一组下标。
std::vector<int> selectIndices(int n, int max_points) {
    std::vector<int> sel;
    if (n <= 0) return sel;
    if (n <= max_points) {
        sel.resize(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) sel[static_cast<size_t>(i)] = i;
        return sel;
    }
    sel.reserve(static_cast<size_t>(max_points) + max_points / 8 + 1);
    for (int i = 0; i < n; ++i) {
        const unsigned h = (static_cast<unsigned>(i) * 2654435761u) & 0xffffffffu;
        if (static_cast<int>(h % static_cast<unsigned>(n)) < max_points) sel.push_back(i);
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

// 从本帧匹配上的稳定点里找重复周期：把它们抽样后按候选位移平移，仍有 >= alias_min_frac 落在稳定点上的
// 位移就是别名（整排货架错位一个柱距、重复的柱列）。固定的候选位移探不到柱距不是 1 m 的周期（P4 评审 C1）。
// 返回别名平移（按自相似比例从大到小，相邻 0.2 m 内只留一个，最多 max_alias_offsets 个）。
std::vector<Eigen::Vector2d> findAliases(const pcl::KdTreeFLANN<PointType>& kd, const CloudType& stable,
                                         const std::vector<size_t>& matched, const Params& p) {
    std::vector<Eigen::Vector2d> out;
    if (matched.empty() || p.max_alias_offsets == 0) return out;
    const int nm = static_cast<int>(matched.size());
    const int mstep = std::max(1, nm / std::max(1, p.max_alias_points));
    const double thr2 = p.inlier_dist * p.inlier_dist;
    struct Cand {
        Eigen::Vector2d d;
        double frac;
    };
    std::vector<Cand> cands;
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    // 候选位移：0.4～4.0 m（货架柱距常见 1.1～3.6 m），步长不超过 0.3 m —— 配合 0.3 m 的内点距离, 任何周期都离某个
    // 候选位移不超过 0.15 m。8 个方向 (每 45°)。
    // 候选周期从 2 倍内点距离起 (内点容差 0.3 m 以内的位移对任何结构都“看得出来”, 不算多解), 到 4.0 m, 步长 <= 0.3 m。
    for (double r : {0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0, 3.3, 3.6, 4.0}) {
        if (r < 2.0 * p.inlier_dist) continue;
        for (int k = 0; k < 8; ++k) {
            const double a = k * kPi / 4.0;
            const double dx = r * std::cos(a), dy = r * std::sin(a);
            int used = 0, hit = 0;
            for (int i = 0; i < nm; i += mstep) {
                const PointType& s = stable.points[matched[static_cast<size_t>(i)]];
                PointType q = s;
                q.x += static_cast<float>(dx);
                q.y += static_cast<float>(dy);
                ++used;
                if (kd.nearestKSearch(q, 1, idx, sq) > 0 && sq[0] <= thr2) ++hit;
            }
            if (used > 0) {
                const double frac = static_cast<double>(hit) / used;
                if (frac >= p.alias_min_frac) cands.push_back({Eigen::Vector2d(dx, dy), frac});
            }
        }
    }
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.frac > b.frac; });
    for (const Cand& c : cands) {
        bool near = false;
        for (const Eigen::Vector2d& kept : out)
            if ((kept - c.d).norm() < 0.2) { near = true; break; }
        if (!near) out.push_back(c.d);
        if (static_cast<int>(out.size()) >= p.max_alias_offsets) break;
    }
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
    // 目标是子样本里有效点约 180 个 (覆盖 0.45 时 400 点就有); 上限 max_points。
    const int n_off = std::min(p.max_points,
                               std::max(p.max_offset_points,
                                        static_cast<int>(std::ceil(180.0 / std::max(0.05, r.coverage)))));
    const std::vector<int> sel_off = selectIndices(static_cast<int>(scan_body.size()), n_off);
    const double cov_here = coverageAt(kd, scan_body, T, p.inlier_dist, sel_off, nullptr, nullptr);
    if (std::getenv("STABLE_VERIFY_DEBUG"))
        std::printf("[stable_verify] here cov=%.3f coverage=%.3f eff=%d alias=%d\n", cov_here, r.coverage, r.effective,
                    static_cast<int>(stable.alias_xy.size()));
    double best_alt = 0.0;
    const auto consider = [&](const Pose2D& o) {
        const double c = coverageAt(kd, scan_body, offsetPose(T, o), p.inlier_dist, sel_off, nullptr, nullptr);
        if (std::getenv("STABLE_VERIFY_DEBUG"))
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
    return r;
}

}  // namespace stable_verify
}  // namespace rosiwit_slam
