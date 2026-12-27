// src/algorithms/localization/local_map/stable_structure_verifier.cpp
#include "algorithms/localization/local_map/stable_structure_verifier.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <pcl/kdtree/kdtree_flann.h>

namespace rosiwit_slam {
namespace stable_verify {

namespace {

constexpr int kSectors = 8;

// 对稳定点云的 KD 树算一次覆盖率（只数有效点），给次峰差用。
double coverageAt(const pcl::KdTreeFLANN<PointType>& kd, const CloudType& scan, const Eigen::Matrix4d& T,
                  double inlier_dist, int max_points, int* effective_out, double* residual_sum) {
    const int n = static_cast<int>(scan.size());
    if (n == 0) return 0.0;
    const int step = std::max(1, n / std::max(1, max_points));
    const double thr2 = inlier_dist * inlier_dist;
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Vector3d t = T.block<3, 1>(0, 3);
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    int used = 0, eff = 0;
    double sum = 0.0;
    for (int i = 0; i < n; i += step) {
        const auto& p = scan.points[i];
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
            return out;
        }
    }
    if (has_w) out.points = pick(false);
    return out;
}

Result verifyStableStructure(const FrozenStable& stable, const CloudType& scan_body,
                             const Eigen::Matrix4d& T, const Params& p) {
    Result r;
    if (stable.empty() || scan_body.empty() || !(p.inlier_dist > 0.0) || !(p.max_points > 0)) return r;
    const pcl::KdTreeFLANN<PointType>& kd = *stable.index();
    const Eigen::Vector3d sensor = T.block<3, 1>(0, 3);
    // 可见的稳定点：传感器量程内（被挡住的也算可见——它是不是反证由扫描点决定，这里只数“应该看得到多少”）。
    const double sr2 = p.sensor_range * p.sensor_range;
    for (const auto& s : stable.points->points) {
        const double dx = s.x - sensor.x(), dy = s.y - sensor.y(), dz = s.z - sensor.z();
        if (dx * dx + dy * dy + dz * dz <= sr2) ++r.visible;
    }

    const int n = static_cast<int>(scan_body.size());
    const int step = std::max(1, n / std::max(1, p.max_points));
    const double thr2 = p.inlier_dist * p.inlier_dist;
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Vector3d t = T.block<3, 1>(0, 3);
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    bool sector_seen[kSectors] = {false, false, false, false, false, false, false, false};
    double sum = 0.0;
    double xmin = std::numeric_limits<double>::max(), xmax = -xmin, ymin = xmin, ymax = -xmax;
    r.valid = true;
    for (int i = 0; i < n; i += step) {
        const auto& pt = scan_body.points[i];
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
        const PointType& s = stable.points->points[static_cast<size_t>(idx[0])];
        const double nx = s.normal_x, ny = s.normal_y;
        if (std::isfinite(nx) && std::isfinite(ny) && (nx * nx + ny * ny) > 1e-6) {
            // 法向方位角 → 8 扇区（法向与它的反向算同一个扇区：一面墙的两个朝向是同一个约束方向）
            double a = std::atan2(ny, nx);
            if (a < 0.0) a += M_PI;
            if (a >= M_PI) a -= M_PI;
            const int sec = static_cast<int>(a / (M_PI / kSectors)) % kSectors;
            sector_seen[sec] = true;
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
    r.span_xy = r.effective > 0 ? std::hypot(xmax - xmin, ymax - ymin) : 0.0;

    // 次峰差：同样的扫描放在六个偏移位姿上，最好的那个覆盖要比当前位姿低至少 min_margin。
    double best_alt = 0.0;
    const auto alt = [&](double dx, double dy, double dyaw) {
        Eigen::Matrix4d Ta = T;
        const double c = std::cos(dyaw), s = std::sin(dyaw);
        Eigen::Matrix3d Rz;
        Rz << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
        Ta.block<3, 3>(0, 0) = R * Rz;
        Ta.block<3, 1>(0, 3) = t + Eigen::Vector3d(dx, dy, 0.0);
        best_alt = std::max(best_alt, coverageAt(kd, scan_body, Ta, p.inlier_dist, p.max_points, nullptr, nullptr));
    };
    alt(p.margin_offset_m, 0.0, 0.0);
    alt(-p.margin_offset_m, 0.0, 0.0);
    alt(0.0, p.margin_offset_m, 0.0);
    alt(0.0, -p.margin_offset_m, 0.0);
    const double dyaw = p.margin_offset_deg * M_PI / 180.0;
    alt(0.0, 0.0, dyaw);
    alt(0.0, 0.0, -dyaw);
    r.margin = r.coverage - best_alt;

    r.constrained = r.effective >= p.min_effective && r.sectors >= p.min_sectors && r.span_xy >= p.min_span_xy &&
                    r.mean_residual >= 0.0 && r.mean_residual <= p.max_mean_residual && r.margin >= p.min_margin;
    return r;
}

}  // namespace stable_verify
}  // namespace rosiwit_slam
