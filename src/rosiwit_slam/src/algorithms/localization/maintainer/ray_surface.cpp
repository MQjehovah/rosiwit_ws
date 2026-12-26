// src/algorithms/localization/maintainer/ray_surface.cpp
#include "algorithms/localization/maintainer/ray_surface.h"

#include <cmath>

#include "slam_core/map_evidence.h"

namespace rosiwit_slam {
namespace ray_surface {
namespace {

// 近线条件里的安全系数 k：d + k·σ_perp < 1.2·σ_free（持久工作图设计 4.2）。
constexpr double kPerpGain = 2.0;

}  // namespace

void classifyBeamInto(const BeamRay& ray,
                       const std::vector<Eigen::Vector3f>& candidates,
                       const Params& p, std::vector<Relation>& out, Stats* stats) {
    const size_t n = candidates.size();
    out.assign(n, Relation{});
    if (stats) {
        ++stats->beams;
        stats->candidates += static_cast<uint32_t>(n);
    }

    // 规则 1：没有可用端点的束什么都不提供
    const bool usable = std::isfinite(ray.range) && ray.range > 0.f && ray.dir.allFinite() &&
                        (ray.flags & kBeamFiltered) == 0;
    if (!usable) return;
    if (stats && beamCanCarve(ray.flags)) ++stats->carveable;

    // 用 double 计算：几十米的距离上 float 的投影误差已经不可忽略
    Eigen::Vector3d u = ray.dir.cast<double>();
    const double un = u.norm();
    if (!(un > 0.0) || !std::isfinite(un)) return;
    u /= un;
    const Eigen::Vector3d o = ray.origin.cast<double>();
    const double range = static_cast<double>(ray.range);
    const Eigen::Vector3d e = o + range * u;
    const double r_hit = 1.2 * p.sigma_hit;
    const double carve_tol = 1.2 * p.sigma_free - kPerpGain * p.sigma_perp;
    const bool can_carve = beamCanCarve(ray.flags);

    std::vector<char> hit_candidate(n, 0);
    std::vector<double> delta_of(n, 0.0);
    bool endpoint_layer = false;

    for (size_t i = 0; i < n; ++i) {
        Relation r;
        const Eigen::Vector3d q = candidates[i].cast<double>();
        if (!q.allFinite()) {
            out[i] = r;
            continue;
        }
        const Eigen::Vector3d v = q - o;
        const double s = v.dot(u);
        if (s <= 0.0) continue;                         // 规则 2：传感器后方
        const double lateral = (v - s * u).norm();
        const double delta = range - s;
        r.lateral = static_cast<float>(lateral);
        r.along = static_cast<float>(s);
        delta_of[i] = delta;

        if (std::fabs(delta) <= p.end_guard) {          // 规则 3：回波附近的保护带
            const double dist = (e - q).norm();
            if (dist <= r_hit) {
                hit_candidate[i] = 1;                   // 是否得 Hit 由规则 6 决定
                r.ticks = map_evidence::stepTicks(dist, p.sigma_hit, p.gain_ticks);
                if (std::fabs(delta) <= p.layer_gap) endpoint_layer = true;
            } else {
                r.label = Label::Unknown;
            }
        } else if (delta > p.end_guard) {               // 规则 4：在回波之前
            if (can_carve && lateral < carve_tol) {
                const int t = map_evidence::stepTicks(lateral, p.sigma_free, p.gain_ticks);
                if (t > 0) {                            // 0 格：不扣，也不是证据
                    r.label = Label::Free;
                    r.ticks = t;
                }
            }
        } else {                                        // 规则 5：在回波之后，这个方向看不见它
            if (lateral <= p.occlusion_tol) r.label = Label::Occluded;
        }
        out[i] = r;
    }

    // 规则 6：只有端点所在的那一层得 Hit；隔着前表面不给后表面加票
    for (size_t i = 0; i < n; ++i) {
        if (!hit_candidate[i]) continue;
        if (endpoint_layer && std::fabs(delta_of[i]) > p.layer_gap) {
            out[i].label = Label::Unknown;
            out[i].ticks = 0;
        } else {
            out[i].label = Label::Hit;                  // 可靠的同面命中，即使量化为 0
        }
    }

    if (stats) {
        for (const Relation& r : out) {
            switch (r.label) {
                case Label::Hit: ++stats->hit; break;
                case Label::Free: ++stats->free; break;
                case Label::Occluded: ++stats->occluded; break;
                case Label::Unknown: ++stats->unknown; break;
                default: break;
            }
        }
    }
    return;
}

std::vector<Relation> classifyBeam(const BeamRay& ray,
                                   const std::vector<Eigen::Vector3f>& candidates,
                                   const Params& p, Stats* stats) {
    std::vector<Relation> out;
    classifyBeamInto(ray, candidates, p, out, stats);
    return out;
}

}  // namespace ray_surface
}  // namespace rosiwit_slam
