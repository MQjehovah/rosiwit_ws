#pragma once
#include "algorithms/localization/landmark/corridor_fingerprint.h"
#include "algorithms/localization/landmark/landmark_axis_tracker.h"
#include "algorithms/localization/motion_quality.h"

namespace rosiwit_slam {

inline IntensityLandmarkPoint lidarReflectorInBody(const IntensityLandmarkPoint& p,
                                                   const Eigen::Matrix4f& lidar_to_imu) {
    auto q = p;
    const Eigen::Vector4f v = lidar_to_imu * Eigen::Vector4f(p.x, p.y, p.z, 1.f);
    q.x = v.x();
    q.y = v.y();
    q.z = v.z();
    return q;
}

// A sequence of signed longitudinal offsets implicitly compares successive
// inter-strip spacings. Require the same hypothesis at separated viewpoints.
// Multiple beams hitting one strip never turn it into two distinct anchors.
class ReflectorSequence {
    struct Candidate {
        double offset, first_s;
        int votes;
    };
    std::vector<Candidate> previous_;
    Eigen::Vector3d axis_ = Eigen::Vector3d::Zero();
    double first_x_ = 0, first_t_ = 0, last_t_ = 0;
    int count_ = 0;

public:
    void reset() {
        previous_.clear();
        count_ = 0;
    }
    bool confirm(AxisObservation& obs, const PoseStamped& pose, const Eigen::Vector3d& axis,
                 const LandmarkAxisConfig& cfg, const corridor_fp::Observation* geo = nullptr) {
        const double x = axis.dot(pose.trans);
        if (!std::isfinite(x) || !std::isfinite(pose.time)) {
            reset();
            return false;
        }
        if (count_ &&
            (pose.time <= last_t_ || pose.time - last_t_ > cfg.confirm_timeout_s ||
             pose.time - first_t_ > std::max(4., cfg.confirm_timeout_s) || axis.dot(axis_) < .995))
            reset();
        std::vector<Candidate> live;
        const bool tied = std::string(obs.reason) == "no_unique_match";
        const bool sparse = std::string(obs.reason) == "few_matches";
        if (!obs.valid && !tied && !sparse) {
            reset();
            return false;
        }
        if (tied && (obs.score != obs.second || obs.peaks.size() < 2)) {
            // Never promote a near-tie by dropping a competitor outside the safety gate.
            reset();
            return false;
        }
        const bool check = geo && geo->sampled && std::abs(geo->axis.dot(axis)) > .98;
        for (const auto& p : obs.peaks) {
            if (check && !obs.valid) {
                const auto& g = geo->result;
                const double a = p.offset * geo->axis.dot(axis);
                if (g.valid && std::abs(a - g.offset) > cfg.confirm_consistency_m) continue;
                if (g.alternatives.size() >= 2 &&
                    std::none_of(g.alternatives.begin(), g.alternatives.end(),
                                 [&](double b) { return std::abs(b - a) <= cfg.confirm_consistency_m; }))
                    continue;
            }
            live.push_back({p.offset, p.first_s, p.votes});
        }
        if (obs.valid && obs.peaks.empty()) live.push_back({obs.offset, 0., cfg.min_match_landmarks});
        if (live.empty() || live.size() > 64) {
            reset();
            return false;
        }
        auto seed = [&]() {
            previous_ = live;
            first_x_ = x;
            first_t_ = last_t_ = pose.time;
            axis_ = axis;
            count_ = 1;
        };
        if (!count_) {
            seed();
            return false;
        }
        // Discard hypotheses contradicted by an intermediate view, even
        // before reaching the minimum travel. Restart on a discontinuity.
        previous_.erase(
            std::remove_if(previous_.begin(), previous_.end(),
                           [&](const auto& prev) {
                               return std::none_of(live.begin(), live.end(), [&](const auto& p) {
                                   return std::abs(prev.offset - p.offset) <= cfg.confirm_consistency_m;
                               });
                           }),
            previous_.end());
        if (previous_.empty()) {
            seed();
            return false;
        }
        const double dx = x - first_x_;
        std::vector<Candidate> common;
        for (auto& p : live) {
            for (const auto& old : previous_) {
                if (std::abs(p.offset - old.offset) > cfg.confirm_consistency_m) continue;
                // Repeated sightings of one marker cannot acquire absolute authority.
                if (p.votes < cfg.min_match_landmarks &&
                    !(cfg.min_match_landmarks == 2 && std::abs(p.first_s - old.first_s) > .65))
                    continue;
                const double corrected = dx + p.offset - old.offset;
                if (dx * corrected <= 0 ||
                    std::min(std::abs(dx), std::abs(corrected)) < cfg.view_baseline_m)
                    continue;
                common.push_back(p);
                break;
            }
        }
        last_t_ = pose.time;
        ++count_;
        if (std::abs(dx) < cfg.view_baseline_m || count_ < std::max(2, cfg.confirm_frames)) return false;
        if (common.empty()) {
            seed();
            return false;
        }
        const double d = common.front().offset;
        for (const auto& p : common)
            if (std::abs(p.offset - d) > cfg.joint_vote_tol_m) return false;
        if (!obs.valid) {
            obs.offset = d;
            obs.sigma = std::max(.15, .15 * cfg.sigma_scale);
            obs.valid = true;
            obs.reason = "sequence";
        }
        obs.axis = axis;
        reset();
        return true;
    }
};

// A strip on a wall has non-reflective neighbours on either side in the live
// scan and supporting geometry in the reference. Missing bins are unknown.
class ReflectorWalls {
    // 0.5 m along the corridor, 0.1 m across. Keep local evidence only.
    using Grid = std::array<uint64_t, 301>;
    Grid reference_{}, live_{};
    V3D axis_, side_;
    void add(Grid& grid, const V3D& p) {
        const double x = axis_.dot(p), y = side_.dot(p);
        if (!(std::abs(x) < 16. && std::abs(y) < 14.9)) return;
        grid[150 + std::lround(10 * y)] |= uint64_t(1) << int(std::floor(2 * x) + 32);
    }
    bool flanked(const Grid& grid, int x, int y) const {
        const auto row = grid[y - 1] | grid[y] | grid[y + 1];
        // Require support at least one metre away, on both sides.
        return ((row >> (x - 5)) & 15u) && ((row >> (x + 2)) & 15u);
    }

public:
    explicit ReflectorWalls(const V3D& axis) : axis_(axis), side_(-axis.y(), axis.x(), 0) {}
    template <typename Points>
    void build(const Points& target, const Points& scan, const PoseStamped& pose, double threshold) {
        const size_t stride = std::max<size_t>(1, (target.size() + 59999) / 60000);
        for (size_t i = 0; i < target.size(); i += stride) {
            const auto& p = target[i];
            if (p.z > .15 && p.z < 2.5) add(reference_, V3D(p.x, p.y, p.z) - pose.trans);
        }
        for (const auto& p : scan) {
            if (!(p.intensity < threshold)) continue;
            const V3D q = pose.rot * V3D(p.x, p.y, p.z);
            if (q.z() + pose.trans.z() > .15 && q.z() + pose.trans.z() < 2.5) add(live_, q);
        }
    }
    bool supports(const V3D& q) const {
        const double x = axis_.dot(q), y = side_.dot(q);
        if (!(std::abs(x) < 13. && std::abs(y) < 14.8)) return false;
        const int i = int(std::floor(2 * x) + 32), j = 150 + int(std::lround(10 * y));
        return flanked(reference_, i, j) && flanked(live_, i, j);
    }
};

// Integrate disjoint, synchronized measurements only. Never integrate between
// windows or across a reversal, time discontinuity, missing wheel or reset.
class ReflectorSlip {
    struct Segment {
        double from, to, wheel, measured;
    };
    std::deque<Segment> segments_;

public:
    void reset() { segments_.clear(); }
    int update(double from, double to, double wheel, double measured, double threshold, bool multiscale) {
        if (!segments_.empty()) {
            const auto& last = segments_.back();
            if (from < last.to || from - last.to > .26 || wheel * last.wheel < 0 ||
                measured * last.measured < -.001)
                reset();
        }
        segments_.push_back({from, to, wheel, measured});
        while (segments_.size() > 32 || to - segments_.front().from > 5.) segments_.pop_front();
        double sum = 0, abs_sum = 0, travel = 0, span = 0, largest = 0;
        int n = 0;
        const double error = measured - wheel;
        for (auto it = segments_.rbegin(); it != segments_.rend(); ++it) {
            const double diff = it->measured - it->wheel;
            ++n;
            if (n == 2 && diff * error > 0 &&
                std::abs(diff) >
                    std::max(threshold, .20 * std::max(std::abs(it->wheel), std::abs(it->measured))) &&
                std::abs(error) > std::max(threshold, .20 * std::max(std::abs(wheel), std::abs(measured))))
                return 1;
            if (!multiscale) continue;
            sum += diff;
            abs_sum += std::abs(diff);
            travel += std::max(std::abs(it->wheel), std::abs(it->measured));
            span += it->to - it->from;
            // Do not turn a single outlier after a long clean drive into a
            // persistent slip. Also release promptly when the residual clears.
            largest = std::max(largest, std::abs(diff));
            if (sum * error <= 0 || std::abs(error) < .005 || std::abs(sum) < .8 * abs_sum ||
                largest > .65 * std::abs(sum) || n < 3) continue;
            if (span >= 1.15 && span <= 2.1 && std::abs(sum) > std::max(1.2 * threshold, .12 * travel))
                return 2;
            if (span >= 3. && std::abs(sum) > std::max(1.7 * threshold, .06 * travel)) return 3;
        }
        return 0;
    }
};
struct ReflectorDelta {
    double from = -1.;
    int slip_scale = 0;
    bool suspect_group = false;
    bool valid = false, wheel_ok = false, slipping = false, stationary = false;
    int pairs = 0;
    double distance = 0., wheel = 0., offset = 0., sigma = 0.;
};

// Short lived, disjoint windows. Each window tracks the original physical
// clusters through all samples, so a new strip cannot inherit a stale track.
class ReflectorMotion {
    struct Track {
        Eigen::Vector3d point;
        double last_distance = 0., last_t = 0.;
        bool wall = false;
    };
    std::vector<Track> tracks_;
    PoseStamped start_;
    Eigen::Vector3d axis_ = Eigen::Vector3d::Zero();
    int samples_ = 0;
    double last_t_ = -1e9;
    ReflectorSlip slip_;
    V3D last_pos_ = V3D::Zero();

public:
    using Points = std::vector<IntensityLandmarkPoint>;
    void reset() {
        tracks_.clear();
        samples_ = 0;
        last_t_ = -1e9;
        slip_.reset();
    }
    // Anchor each new tracking window to the final filtered pose of its first
    // frame, not the raw registration along a poorly constrained direction.
    void commitStart(const PoseStamped& pose) {
        if (samples_ != 1 || std::abs(start_.time - pose.time) > 1e-5) return;
        const M3D change = pose.rot * start_.rot.transpose();
        for (auto& tr : tracks_) tr.point = (change * tr.point).eval();
        start_ = pose;
    }
    ReflectorDelta update(const Points& body, const PoseStamped& pose, const V3D& axis,
                          const LandmarkAxisConfig& cfg, const MotionQuality& motion,
                          const ReflectorWalls* walls = nullptr) {
        ReflectorDelta out;
        // 2D may run at a lower frame rate. Never count the missing frame.
        if (body.empty() && pose.time > last_t_ && pose.time - last_t_ <= .26) return out;
        if (body.empty() || body.size() > 4096 || !pose.trans.allFinite() || !pose.rot.allFinite() ||
            !std::isfinite(pose.time) || !axis.allFinite() || std::abs(axis.norm() - 1.) > .01) {
            reset();
            return out;
        }
        const double dt = pose.time - start_.time;
        if (pose.time <= last_t_ || pose.time - last_t_ > .26 || axis.dot(axis_) < .995 ||
            (pose.trans - last_pos_).head<2>().norm() > .65)
            reset();
        if (samples_ &&
            (pose.time <= last_t_ || pose.time - last_t_ > .26 || dt > cfg.relative_window_s + .3 ||
             axis.dot(axis_) < .995 || (pose.rot - start_.rot).norm() > .35))
            reset();
        IntensityLandmarkMap clusters(cfg.match_cluster_m, 129, cfg.height_tol_m);
        clusters.addWorldScan(body);
        if (clusters.size() > 128) {
            reset();
            return out;
        }
        const V3D side(-axis.y(), axis.x(), 0);
        std::vector<V3D> current;
        for (const auto& p : clusters.points()) {
            const V3D q = pose.rot * V3D(p.x, p.y, p.z);
            if (std::abs(side.dot(q)) < .35 || q.norm() > 15.) continue;
            current.push_back(q);
        }
        if (current.empty()) {
            reset();
            return out;
        }
        last_t_ = pose.time;
        last_pos_ = pose.trans;
        if (!samples_) {
            start_ = pose;
            axis_ = axis;
            samples_ = 1;
            for (const auto& q : current)
                tracks_.push_back({q, 0., pose.time, walls && walls->supports(q)});
            return out;
        }
        const V3D estimated = pose.trans - start_.trans;
        std::vector<int> match(tracks_.size(), -1), uses(current.size(), 0);
        for (size_t i = 0; i < tracks_.size(); ++i) {
            auto& tr = tracks_[i];
            for (size_t j = 0; j < current.size(); ++j) {
                const V3D d = tr.point - current[j];
                if (side.dot(tr.point) * side.dot(current[j]) <= 0 ||
                    std::abs(side.dot(d - estimated)) > .12 ||
                    std::abs(d.z() - estimated.z()) > cfg.height_tol_m ||
                    std::abs(axis.dot(d) - tr.last_distance) > 1.7 * (pose.time - tr.last_t) + .045)
                    continue;
                ++uses[j];
                match[i] = match[i] == -1 ? int(j) : -2;
            }
        }
        std::vector<Track> keep;
        std::vector<Track> independent;
        for (size_t i = 0; i < tracks_.size(); ++i) {
            const int j = match[i];
            if (j < 0 || uses[j] != 1) continue;
            auto tr = tracks_[i];
            tr.last_distance = axis.dot(tr.point - current[j]);
            tr.last_t = pose.time;
            tr.wall = tr.wall && walls && walls->supports(current[j]);
            // Preserve all heights for association but count each XY location once.
            if (std::none_of(keep.begin(), keep.end(), [&](const auto& other) {
                    return (tr.point - other.point).head(2).squaredNorm() <
                           cfg.match_cluster_m * cfg.match_cluster_m;
                }))
                independent.push_back(tr);
            keep.push_back(tr);
        }
        tracks_ = std::move(keep);
        if (tracks_.empty()) {
            reset();
            return out;
        }
        if (++samples_ < 3 || dt < cfg.relative_window_s) return out;
        tracks_.clear();
        samples_ = 0;
        out.from = start_.time;
        std::sort(independent.begin(), independent.end(),
                  [](const Track& a, const Track& b) { return a.last_distance < b.last_distance; });
        const double median = independent[independent.size() / 2].last_distance;
        int sides = 0, wall_count = 0;
        double lo = 1e9, hi = -1e9;
        for (const auto& tr : independent) {
            if (std::abs(tr.last_distance - median) >= .065) continue;
            out.distance += tr.last_distance;
            ++out.pairs;
            sides |= side.dot(tr.point) > 0 ? 1 : 2;
            if (tr.wall) {
                ++wall_count;
                lo = std::min(lo, axis.dot(tr.point));
                hi = std::max(hi, axis.dot(tr.point));
            }
        }
        if (2 * out.pairs <= int(independent.size())) {
            reset();
            return {};
        }
        out.distance /= out.pairs;
        out.offset = out.distance - axis.dot(estimated);
        out.wheel_ok = motion.wheelProjection(start_, pose.time, axis, out.wheel);
        out.stationary = std::abs(out.distance) < .015;
        if (std::abs(out.offset) > .50) {
            reset();
            return {};
        }
        out.sigma = out.pairs >= 2 ? .09 : .20;
        const double predicted = axis.dot(estimated);
        const bool single = out.pairs == 1;
        // Several returns on the same moving cart count as one suspect group.
        // An isolated strip can only reduce excess wheel travel when backed
        // by a wall over the entire track. A compact group cannot corroborate it.
        const bool distributed = sides == 3 || (wall_count >= 2 && hi - lo >= cfg.min_wall_span_m);
        out.suspect_group = !distributed && !(single && wall_count == 1 && independent.size() == 1);
        if (out.suspect_group ||
            (!out.wheel_ok &&
             (std::abs(predicted) < .03 || predicted * out.distance <= 0 || !distributed)) ||
            (out.wheel_ok && std::abs(out.wheel) < .02 && std::abs(predicted) < .03 &&
             std::abs(out.distance) > .03)) {
            slip_.reset();
            return out;
        }
        if (out.wheel_ok) {
            out.slip_scale = slip_.update(start_.time, pose.time, out.wheel, out.distance,
                                          cfg.slip_threshold_m, cfg.multiscale_slip);
        } else
            slip_.reset();
        out.slipping = out.slip_scale != 0;
        if (single && (std::abs(out.wheel) <= std::abs(out.distance) || out.wheel * out.distance < -.002 ||
                       out.wheel * out.offset >= 0))
            out.slipping = false;
        out.valid = distributed || out.slipping;
        return out;
    }
};
struct CorridorCorrection {
    enum class Source { None, Geometry, Reflector, Relative };
    Source source = Source::None;
    V3D axis = V3D::Zero();
    double offset = 0., sigma = 0., cap = 0., limit = 0., gain = 1.;
    bool conflict = false;
    bool fresh_conflict = false;
    bool active() const { return source != Source::None; }
    bool absolute() const { return source == Source::Geometry || source == Source::Reflector; }
};

inline CorridorCorrection selectCorridorCorrection(const corridor_fp::Observation& geo,
                                                   const corridor_fp::Config& gc, bool apply_geometry,
                                                   const AxisObservation& lm, bool confirmed,
                                                   const ReflectorDelta& delta,
                                                   const LandmarkAxisConfig& cfg, const V3D& axis,
                                                   bool allow_relative) {
    CorridorCorrection out;
    const bool use_lm = cfg.enabled && !cfg.shadow;
    const bool absolute = use_lm && confirmed && lm.valid;
    const bool fingerprint = apply_geometry && geo.confirmed && geo.result.valid;
    if (absolute && fingerprint && cfg.joint_geometry &&
        (std::abs(geo.axis.dot(lm.axis)) < .98 ||
         std::abs(geo.axis.dot(lm.axis) * lm.offset - geo.result.offset) > cfg.confirm_consistency_m)) {
        out.conflict = out.fresh_conflict = true;
        return out;
    }
    if (absolute && (!fingerprint || lm.sigma <= geo.result.sigma)) {
        out = {CorridorCorrection::Source::Reflector,
               lm.axis,
               lm.offset,
               lm.sigma,
               cfg.max_step_m,
               cfg.max_offset_m,
               cfg.gain};
    } else if (fingerprint) {
        out = {CorridorCorrection::Source::Geometry,
               geo.axis,
               geo.result.offset,
               geo.result.sigma,
               gc.max_step_m,
               gc.radius_m};
    } else if (use_lm && allow_relative && cfg.relative_enabled && delta.valid) {
        out = {CorridorCorrection::Source::Relative,
               axis,
               delta.offset,
               delta.sigma,
               std::min(cfg.max_step_m, delta.pairs > 1 ? .08 : .03),
               .50,
               cfg.gain};
    }
    return out;
}
// Compare absolute hypotheses at a common time. Propagate the previous
// world position by the predictor's increment from the *last published*
// pose. A correction already committed by the filter therefore cannot
// appear again as an independent displacement.
class CorridorEvidence {
    struct Anchor {
        double time = -1e9;
        V3D position = V3D::Zero(), axis = V3D::Zero();
    };
    Anchor geometry_, strip_;
    V3D previous_ = V3D::Zero();
    double time_ = -1e9, first_conflict_ = -1e9;
    int conflicts_ = 0;

public:
    void reset() { *this = CorridorEvidence{}; }
    void commit(const V3D& position) { previous_ = position; }
    bool needsRelock() const { return conflicts_ >= 2 && time_ - first_conflict_ >= .3; }
    void check(CorridorCorrection& choice, const corridor_fp::Observation& geo, const AxisObservation& lm,
               bool confirmed, const PoseStamped& measured, const V3D& predicted,
               const LandmarkAxisConfig& cfg) {
        const double t = measured.time;
        const double memory = cfg.evidence_memory_s;
        if (!cfg.joint_geometry || !cfg.enabled || cfg.shadow || memory <= 0 || !std::isfinite(t) ||
            !predicted.allFinite() || !measured.trans.allFinite()) {
            reset();
            return;
        }
        const V3D step = predicted - previous_;
        if (t <= time_ || t - time_ > .5 || step.norm() > 1.) reset();
        time_ = t;
        auto propagate = [&](Anchor& a) {
            if (t - a.time > memory)
                a = Anchor{};
            else
                a.position += step;
        };
        propagate(geometry_);
        propagate(strip_);
        const bool g = geo.confirmed && geo.result.valid;
        const bool l = confirmed && lm.valid;
        if (g) geometry_ = {t, measured.trans + geo.axis * geo.result.offset, geo.axis};
        if (l) strip_ = {t, measured.trans + lm.axis * lm.offset, lm.axis};
        if (t - geometry_.time > memory || t - strip_.time > memory) {
            conflicts_ = 0;
            return;
        }
        const double difference = std::abs(geometry_.axis.dot(geometry_.position - strip_.position));
        if (std::abs(geometry_.axis.dot(strip_.axis)) < .98 || difference > cfg.confirm_consistency_m) {
            choice = {};
            choice.conflict = true;
            // Repeated polling of stale evidence is not a second vote.
            if (g || l) {
                choice.fresh_conflict = true;
                if (conflicts_++ == 0) first_conflict_ = t;
            }
            return;
        }
        conflicts_ = 0;
        if (choice.absolute() && difference > .5 * cfg.confirm_consistency_m) {
            choice.cap *= .5;
            choice.sigma *= 1.5;
            choice.gain *= .5;
        }
    }
};
}  // namespace rosiwit_slam
