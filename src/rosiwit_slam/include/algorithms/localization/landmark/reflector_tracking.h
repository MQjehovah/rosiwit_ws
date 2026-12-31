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

struct ReflectorDelta {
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
    };
    std::vector<Track> tracks_;
    PoseStamped start_;
    Eigen::Vector3d axis_ = Eigen::Vector3d::Zero();
    int samples_ = 0, slip_windows_ = 0;
    double last_t_ = 0, last_slip_t_ = -1e9, last_error_ = 0.;

public:
    using Points = std::vector<IntensityLandmarkPoint>;
    void reset() {
        tracks_.clear();
        samples_ = slip_windows_ = 0;
        last_slip_t_ = -1e9;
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
                          const LandmarkAxisConfig& cfg, const MotionQuality& motion) {
        ReflectorDelta out;
        // 2D may run at a lower frame rate. Never count the missing frame.
        if (body.empty() && pose.time > last_t_ && pose.time - last_t_ <= .26) return out;
        if (body.empty() || body.size() > 4096 || !pose.trans.allFinite() || !pose.rot.allFinite() ||
            !std::isfinite(pose.time) || !axis.allFinite() || std::abs(axis.norm() - 1.) > .01) {
            reset();
            return out;
        }
        const double dt = pose.time - start_.time;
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
        if (!samples_) {
            start_ = pose;
            axis_ = axis;
            samples_ = 1;
            for (const auto& q : current) tracks_.push_back({q, 0., pose.time});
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
        std::vector<double> distances;
        for (size_t i = 0; i < tracks_.size(); ++i) {
            const int j = match[i];
            if (j < 0 || uses[j] != 1) continue;
            auto tr = tracks_[i];
            tr.last_distance = axis.dot(tr.point - current[j]);
            tr.last_t = pose.time;
            // Preserve all heights for association but count each XY location once.
            if (std::none_of(keep.begin(), keep.end(), [&](const auto& other) {
                    return (tr.point - other.point).head(2).squaredNorm() <
                           cfg.match_cluster_m * cfg.match_cluster_m;
                }))
                distances.push_back(tr.last_distance);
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
        std::sort(distances.begin(), distances.end());
        const double median = distances[distances.size() / 2];
        for (double d : distances)
            if (std::abs(d - median) < .065) {
                out.distance += d;
                ++out.pairs;
            }
        if (2 * out.pairs <= int(distances.size())) {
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
        const bool mismatch =
            out.wheel_ok &&
            std::abs(out.distance - out.wheel) >
                std::max(cfg.slip_threshold_m, .20 * std::max(std::abs(out.distance), std::abs(out.wheel)));
        const double error = out.distance - out.wheel;
        if (!mismatch || error * last_error_ <= 0 ||
            pose.time - last_slip_t_ > 2 * cfg.relative_window_s + .45)
            slip_windows_ = 0;
        last_error_ = error;
        if (mismatch) {
            ++slip_windows_;
            last_slip_t_ = pose.time;
        }
        out.slipping = mismatch && slip_windows_ >= 2;
        // A single moving object is indistinguishable from ego motion. Require
        // persistent wheel disagreement and limit its authority separately.
        // With a lone strip, do not use apparent object movement to start a
        // stationary robot. Only reduce a wheel displacement that is too large.
        // A moving reflector group on a cart must not start a stopped robot.
        if (out.wheel_ok && std::abs(out.wheel) < .02 && std::abs(axis.dot(estimated)) < .03 &&
            std::abs(out.distance) > .06) {
            reset();
            return {};
        }
        if (out.pairs == 1 && (std::abs(out.wheel) < std::abs(out.distance) + cfg.slip_threshold_m ||
                               out.wheel * out.distance < -.002 || out.wheel * out.offset >= 0))
            out.slipping = false;
        out.valid = out.pairs >= 2 || out.slipping;
        return out;
    }
};
struct CorridorCorrection {
    enum class Source { None, Geometry, Reflector, Relative };
    Source source = Source::None;
    V3D axis = V3D::Zero();
    double offset = 0., sigma = 0., cap = 0., limit = 0., gain = 1.;
    bool conflict = false;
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
        out.conflict = true;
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
}  // namespace rosiwit_slam
