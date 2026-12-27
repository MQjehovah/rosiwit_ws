#pragma once
#include "slam_core/lidar_beams.h"
#include <cmath>
#include <vector>

namespace rosiwit_slam {
// Frame-local directional index. Bins only shortlist measurements; the final
// gate uses the actual deskewed origin and perpendicular distance to the ray.
class BeamVisibility {
    static constexpr int az = 512, el = 256;
    std::vector<int> heads_, next_;
    const BeamRays& rays_;
    Eigen::Vector3f origin_ = Eigen::Vector3f::Zero();
    static int cell(int a, int e) { return (a & (az-1)) + az * e; }
    static int yaw(const Eigen::Vector3f& p) {
        return int(std::floor(std::atan2(p.y(), p.x()) * (az / 6.28318530718f)));
    }
    static int elevation(const Eigen::Vector3f& p) {
        return std::max(0, std::min(el-1, el/2 + int(std::floor(
            std::atan2(p.z(), p.head<2>().norm()) * (el / 3.14159265359f)))));
    }
public:
    explicit BeamVisibility(const BeamRays& rays) : rays_(rays) {
        for (size_t i = 0; i < rays.rays.size(); ++i) {
            const auto& r = rays.rays[i];
            if (!beamHasEndpoint(r.flags) || !beamCanCarve(r.flags) || (r.flags & kBeamFiltered) ||
                !(r.range > 0) || !std::isfinite(r.range) || !r.origin.allFinite() || !r.dir.allFinite()) continue;
            if (heads_.empty()) {
                heads_.assign(az*el, -1);
                next_.resize(rays.rays.size());
                origin_ = r.origin;
            }
            const Eigen::Vector3f v = r.origin + r.range*r.dir - origin_;
            auto& head = heads_[cell(yaw(v), elevation(v))];
            next_[i] = head;
            head = static_cast<int>(i);
        }
    }
    bool hidden(const Eigen::Vector3f& p) const {
        if (heads_.empty() || !p.allFinite()) return false;
        const Eigen::Vector3f v = p - origin_;
        const int a = yaw(v), e = elevation(v);
        bool occluded = false;
        for (int y = std::max(0,e-1); y <= std::min(el-1,e+1); ++y)
            for (int x = a-1; x <= a+1; ++x)
                for (int i = heads_[cell(x,y)]; i >= 0; i = next_[i]) {
                    const auto& r = rays_.rays[i];
                    const Eigen::Vector3f d = p - r.origin;
                    const float s = d.dot(r.dir);
                    if (s <= 0 || (d - s*r.dir).squaredNorm() > 0.06f*0.06f) continue;
                    if (std::abs(s-r.range) <= 0.30f) return false; // direct support wins at an edge
                    if (s > r.range + 0.30f) occluded = true;
                }
        return occluded;
    }
};
}  // namespace rosiwit_slam
