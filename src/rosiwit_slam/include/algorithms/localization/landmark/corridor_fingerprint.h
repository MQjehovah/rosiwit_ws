#pragma once
// Local XYZ only. A bin describes a wall cross-section, never a point count.
// Missing returns carry no evidence. A ray passing through the wall plane
// contributes free-space evidence only in the height band it actually crossed.
#include "slam_core/lidar_beams.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

namespace rosiwit_slam {
namespace corridor_fp {

using Vec = Eigen::Vector3d;

struct Config {
    double bin_m = .10, window_m = 12., radius_m = 3.;
    double low_z = .55, high_z = 1.35;  // map frame
    double min_overlap = .45, min_score = .65, min_margin = .12;
    double min_baseline_m = .35, period_s = .25, max_step_m = .10;
    bool valid() const {
        return bin_m >= .05 && bin_m <= .2 && window_m >= 4 && window_m <= 25 && radius_m >= 4 * bin_m &&
               radius_m <= std::min(6., window_m * .75) && low_z > .15 && high_z < 2.5 && low_z < high_z &&
               min_overlap > 0 && min_overlap <= 1 && min_score > 0 && min_score <= 1 && min_margin > 0 &&
               min_margin < 1 && min_baseline_m >= .15 && min_baseline_m <= 2 && period_s >= .1 &&
               period_s <= 2 && max_step_m > 0 && max_step_m <= .25;
    }
};

struct Result {
    std::vector<double> alternatives;  // Local maxima only, never a measurement by themselves.
    const char* reason = "empty";
    bool valid = false;
    double offset = 0, score = 0, second = 0, overlap = 0, sigma = 0;
    int support = 0;
};

struct Cell {
    float near_m = 10, far_m = 0;
    bool free = false;
    bool seen() const { return far_m > 0 || free; }
    void hit(float d) {
        near_m = std::min(near_m, d);
        far_m = std::max(far_m, d);
    }
};
struct Feature {
    double depth = 0, edge = 0, span = 0;
    double dot(const Feature& b) const { return depth * b.depth + edge * b.edge + span * b.span; }
};

class Profile {
public:
    // x = longitudinal, y = lateral. Left/right use a fixed map axis, even
    // when the robot reverses. Reference planes come from map returns only.
    Profile(const Config& cfg, int half)
        : cfg_(cfg), half_(half), cells_(2 * half + 1), features_(2 * half + 1) {}

    void point(double x, double y, double z) {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z < .15 || z > 2.5 ||
            std::abs(x) >= (half_ + .5) * cfg_.bin_m || std::abs(y) < .25 || std::abs(y) > 8.)
            return;
        cells_[index(x)][lane(y, z)].hit(static_cast<float>(std::abs(y)));
    }

    void finishMap() {
        for (int j = 0; j < 6; ++j) {
            std::vector<float> v;
            for (const auto& b : cells_)
                if (b[j].far_m > 0) v.push_back(b[j].near_m);
            if (v.size() < 12) continue;
            auto mid = v.begin() + v.size() / 2;
            std::nth_element(v.begin(), mid, v.end());
            wall[j] = *mid;
        }
        describe(wall);
    }

    void ray(const Vec& origin, const Vec& end, const std::array<double, 6>& planes) {
        if (!origin.allFinite()) return;
        if (!end.allFinite() || std::abs(end.y() - origin.y()) < .01) return;
        for (int j = end.y() < 0 ? 3 : 0; j < (end.y() < 0 ? 6 : 3); ++j) {
            if (planes[j] <= 0 || std::abs(end.y()) < planes[j] + .20) continue;
            const double y = j >= 3 ? -planes[j] : planes[j];
            const double t = (y - origin.y()) / (end.y() - origin.y());
            if (!(t > 0 && t < 1)) continue;
            const Vec q = origin + t * (end - origin);
            if (q.z() >= .15 && q.z() <= 2.5 && std::abs(q.x()) < (half_ + .5) * cfg_.bin_m &&
                lane(y, q.z()) == j)
                cells_[index(q.x())][j].free = true;
        }
    }

    void describe(const std::array<double, 6>& planes) {
        for (int i = 0; i < size(); ++i)
            for (int j = 0; j < 6; ++j) {
                auto& f = features_[i][j];
                const auto& p = cells_[i][j];
                if (!p.seen() || planes[j] <= 0) continue;
                // A foreground return wins over a ray to the background.
                const double d = p.far_m > 0 ? p.near_m - planes[j] : .35;
                f.depth = std::copysign(std::clamp((std::abs(d) - .04) / .31, 0., 1.), d);
                if (p.far_m > 0) f.span = std::clamp((p.far_m - p.near_m - .04) / .31, 0., 1.);
                if (i > 0 && cells_[i - 1][j].seen()) f.edge = .6 * (f.depth - features_[i - 1][j].depth);
            }
    }

    int index(double x) const { return std::clamp(half_ + int(std::lround(x / cfg_.bin_m)), 0, 2 * half_); }
    int size() const { return static_cast<int>(cells_.size()); }
    const Cell& cell(int i, int j) const { return cells_[i][j]; }
    const Feature& feature(int i, int j) const { return features_[i][j]; }
    std::array<double, 6> wall{};

private:
    int lane(double y, double z) const {
        return (y < 0 ? 3 : 0) + (z < cfg_.low_z ? 0 : z < cfg_.high_z ? 1 : 2);
    }
    Config cfg_;
    int half_;
    std::vector<std::array<Cell, 6>> cells_;
    std::vector<std::array<Feature, 6>> features_;
};

struct Dot {
    double xy = 0, xx = 0, yy = 0;
    int support = 0;
    void add(const Feature& a, const Feature& b) {
        const double ab = a.dot(b);
        xy += ab;
        xx += a.dot(a);
        yy += b.dot(b);
        if (ab > .05) ++support;
    }
    double score() const { return xx > .25 && yy > .25 ? xy / std::sqrt(xx * yy) : 0.; }
};

struct Peak {
    Dot both, side[2];
    int lanes = 0, first = -1, last = -1;
    double overlap = 0;
};

// Compare only jointly visible cells. An unmatched nearer surface can hide a
// background landmark, so never count the hidden landmark as a free return.
inline Peak scoreAt(const Profile& map, const Profile& scan, int shift, int lo, int hi) {
    Peak p;
    int observed = 0, mapped = 0, matched = 0;
    for (int i = lo; i <= hi; ++i) {
        const int k = i + shift;
        for (int j = 0; j < 6; ++j) {
            if (map.wall[j] <= 0) continue;
            const bool known = k >= 0 && k < map.size() && map.cell(k, j).seen();
            if (known) ++mapped;
            if (!scan.cell(i, j).seen()) continue;
            ++observed;
            if (!known) continue;
            const auto& a = map.cell(k, j);
            const auto& b = scan.cell(i, j);
            if (b.far_m > 0 && b.near_m + .35 < a.near_m) continue;
            ++matched;
            auto x = map.feature(k, j);
            auto y = scan.feature(i, j);
            // A derivative needs two observed bins on both profiles. A free
            // ray carries no return span, even if the other side has hits.
            if (k == 0 || i == 0 || !map.cell(k - 1, j).seen() || !scan.cell(i - 1, j).seen())
                x.edge = y.edge = 0;
            if (!a.far_m || !b.far_m) x.span = y.span = 0;
            p.side[j / 3].add(x, y);
            const int before = p.both.support;
            p.both.add(x, y);
            if (p.both.support > before) {
                p.lanes |= 1 << j;
                if (p.first < 0) p.first = i;
                p.last = i;
            }
        }
    }
    // A 0.30 m target can only occupy one in three 0.10 m bins. Compare
    // against the sparser profile, with a floor to reject tiny map fragments.
    if (observed) p.overlap = double(matched) / std::clamp(mapped, (observed + 1) / 2, observed);
    return p;
}

inline Result match(const Profile& map, const Profile& scan, const Config& cfg, int lo, int hi) {
    Result out;
    const int r = static_cast<int>(std::floor(cfg.radius_m / cfg.bin_m));
    const int shoulder = std::max(2, int(std::ceil(.35 / cfg.bin_m)));
    std::vector<Peak> peaks;
    peaks.reserve(2 * r + 1);
    int best = 0;
    for (int k = -r; k <= r; ++k) {
        peaks.push_back(scoreAt(map, scan, k, lo, hi));
        const auto& p = peaks.back();
        if (p.overlap >= cfg.min_overlap && p.both.score() > out.score) {
            best = k;
            out.score = p.both.score();
            out.overlap = p.overlap;
            out.support = p.both.support;
        }
    }
    const Peak& peak = peaks[best + r];
    auto fail = [&](const char* why) {
        out.reason = why;
        return out;
    };
    if (out.score < cfg.min_score) return fail("weak");
    if (std::abs(best) == r) return fail("boundary");
    if (out.support < 6 || !(peak.lanes & (peak.lanes - 1)) || (peak.last - peak.first) * cfg.bin_m < 1.)
        return fail("sparse");
    for (int k = -r; k <= r; ++k) {
        // Ignore the shoulders of one broad peak, not a second local maximum
        // separated by a dip inside the shoulder.
        if (std::abs(k - best) <= shoulder) {
            if (std::abs(k - best) <= 1 || std::abs(k) == r) continue;
            const double s = peaks[k + r].both.score();
            if (s <= peaks[k + r - 1].both.score() || s <= peaks[k + r + 1].both.score()) continue;
        }
        const auto& p = peaks[k + r];
        if (p.overlap < cfg.min_overlap) continue;
        out.second = std::max(out.second, p.both.score());
        for (int side = 0; side < 2; ++side) {
            const auto& s = p.side[side];
            if (s.support >= 4 && s.score() >= cfg.min_score &&
                s.score() > peak.side[side].score() + cfg.min_margin)
                return fail("side_conflict");
        }
    }
    if (out.score - out.second < cfg.min_margin) {
        for (int k = 1; k < 2*r; ++k) {
            const auto& p = peaks[k];
            const double score = p.both.score();
            if (p.overlap < cfg.min_overlap || p.both.support < 6 || !(p.lanes & (p.lanes-1)) ||
                (p.last-p.first)*cfg.bin_m < 1. || score < cfg.min_score ||
                out.score-score >= cfg.min_margin || score <= peaks[k-1].both.score() ||
                score <= peaks[k+1].both.score()) continue;
            out.alternatives.push_back((k-r)*cfg.bin_m);
        }
        return fail("ambiguous");
    }
    const double l = peaks[best + r - 1].both.score(), h = peaks[best + r + 1].both.score();
    const double curvature = 2 * out.score - l - h;
    if (curvature < .02) return fail("flat");
    out.offset = (best + std::clamp(.5 * (h - l) / curvature, -.5, .5)) * cfg.bin_m;
    out.sigma = std::clamp(cfg.bin_m / std::sqrt(curvature), .15, .6);
    out.valid = true;
    out.reason = "unique";
    return out;
}

struct Views {
    bool have = false;
    double last_t = 0, last_x = 0, last_shift = 0;

    bool confirm(const Config& cfg, const Result& result, double x, double t) {
        // Both estimated and fingerprint-corrected positions must advance.
        // A slipping wheel at a stationary viewpoint does not provide a second view.
        if (!result.valid) {
            have = false;
            return false;
        }
        if (have && t > last_t && t - last_t <= std::max(5., 3 * cfg.period_s) &&
            std::abs(result.offset - last_shift) <= std::max(.20, 2 * cfg.bin_m)) {
            const double dx = x - last_x;
            const double corrected = dx + result.offset - last_shift;
            if (dx * corrected <= 0 || std::min(std::abs(dx), std::abs(corrected)) < cfg.min_baseline_m)
                return false;
            have = false;  // Never fuse a pair twice.
            return true;
        }
        have = true;
        last_t = t;
        last_x = x;
        last_shift = result.offset;
        return false;
    }
};

struct Observation {
    Result result;
    Vec axis = Vec::Zero();
    bool sampled = false, confirmed = false, rebuilt = false;
};

class Tracker {
public:
    Config cfg;
    void reset() {
        map_.reset();
        views_ = {};
        last_ = -1.e9;
    }
    bool due(double t) const { return t <= last_ || t - last_ >= cfg.period_s; }
    void discardViews() { views_ = {}; }

    // Body-frame scan, world-frame target. The caller resets on target replacement.
    template <class Points>
    Observation observe(const Points& target, const Points& scan, const Vec& pos,
                        const Eigen::Matrix3d& rotation, Vec axis, double t,
                        const BeamRays* rays = nullptr) {
        Observation obs;
        axis.z() = 0;
        if (!cfg.valid() || !std::isfinite(t) || !pos.allFinite() || !rotation.allFinite() ||
            !axis.allFinite() || axis.norm() < .2 || target.empty() || scan.empty()) {
            reset();
            return obs;
        }
        if (t <= last_ || t - last_ > std::max(1., 2 * cfg.period_s)) reset();
        if (t - last_ < cfg.period_s) return obs;
        last_ = t;
        obs.sampled = true;
        axis.normalize();
        const bool turn = map_ && std::abs(axis.dot(axis_)) < .985;
        if (!map_ || turn || (pos - origin_).head<2>().norm() > 2.) {
            if (turn || (map_ && (pos - origin_).head<2>().norm() > 3.)) discardViews();
            if (map_ && axis.dot(axis_) < 0) axis = -axis;
            origin_ = pos;
            origin_.z() = 0;
            axis_ = axis;
            basis_.row(0) = axis_.transpose();
            basis_.row(1) << -axis_.y(), axis_.x(), 0.;
            basis_.row(2) << 0., 0., 1.;
            half_ = int(std::ceil((cfg.window_m + cfg.radius_m + 2.) / cfg.bin_m)) + 1;
            map_ = std::make_unique<Profile>(cfg, half_);
            const size_t stride = (target.size() + 119999) / 120000;
            for (size_t i = 0; i < target.size(); i += stride) {
                const auto& p = target[i];
                const Vec q = basis_ * (Vec(p.x, p.y, p.z) - origin_);
                map_->point(q.x(), q.y(), q.z());
            }
            map_->finishMap();
            obs.rebuilt = true;
        }
        obs.axis = axis_;
        Profile live(cfg, half_);
        const Vec center = basis_ * (pos - origin_);
        const Eigen::Matrix3d rot = basis_ * rotation;
        const size_t stride = (scan.size() + 29999) / 30000;
        for (size_t i = 0; i < scan.size(); i += stride) {
            const auto& p = scan[i];
            const Vec q = center + rot * Vec(p.x, p.y, p.z);
            live.point(q.x(), q.y(), q.z());
        }
        if (rays && rays->carveable) {
            const size_t step = (rays->rays.size() + 29999) / 30000;
            for (size_t i = 0; i < rays->rays.size(); i += step) {
                const auto& b = rays->rays[i];
                if (!beamCanCarve(b.flags) || !beamHasEndpoint(b.flags) || !(b.range > 0)) continue;
                const Vec from = center + rot * b.origin.cast<double>();
                live.ray(from, from + rot * b.dir.cast<double>() * b.range, map_->wall);
            }
        }
        live.describe(map_->wall);
        obs.result = match(*map_, live, cfg, live.index(center.x() - cfg.window_m),
                           live.index(center.x() + cfg.window_m));
        obs.confirmed = views_.confirm(cfg, obs.result, pos.dot(axis_), t);
        return obs;
    }

private:
    std::unique_ptr<Profile> map_;
    Eigen::Matrix3d basis_;
    Vec origin_ = Vec::Zero(), axis_ = Vec::Zero();
    int half_ = 0;
    Views views_;
    double last_ = -1.e9;
};

}  // namespace corridor_fp
}  // namespace rosiwit_slam
