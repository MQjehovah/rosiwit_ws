#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>
#include "slam_core/slam_types.h"

namespace rosiwit_slam {

enum class SlipMode { Off, Observe, Apply };
inline SlipMode slipMode(const std::string& s) {
    return s == "apply" ? SlipMode::Apply :
           s == "observe" ? SlipMode::Observe : SlipMode::Off;
}

// Dedicated external VO input. LIO stays on ILocalization::onRelative.
struct GroundVoSink {
    virtual ~GroundVoSink() = default;
    virtual std::string motionQualityJson() const = 0;
    virtual bool consumeGroundVo(const PoseStamped&, const Eigen::Matrix<double,6,6>&) = 0;
};

struct WheelAid {
    bool enabled = false;
    double weight = 1.0;
    double vo_time = -1.0, vo_speed = 0.0;
};

struct MotionEvidence {
    double start = -1, end = -1;
    double wheel = 0, lateral = 0, yaw_error = 0;
    double ground = 0, ground_lateral = 0;
    bool wheel_ok = false, gyro_ok = false, yaw_slip = false;
    bool structure_ok = false, structure_slip = false;
    double structure_dx = 0;
    bool vo_ok = false, longitudinal_slip = false, lateral_slip = false;

    WheelAid aid(bool use_vo) const {
        WheelAid a;
        a.enabled = true;
        a.weight = yaw_slip ? .2 : (!wheel_ok || !gyro_ok ? .65 : 1.);
        if (structure_slip) a.weight = std::min(a.weight,.2);
        if (vo_ok && use_vo && longitudinal_slip) {
            a.weight = 0.05;
            a.vo_time = end;
            a.vo_speed = ground / (end - start);
        }
        return a;
    }
};

struct SlipStatus {
    MotionEvidence evidence;
    double time = -1, last_anchor = -1, uncertainty = 0;
    bool blocked = false;
    int recovery = 0;
    const char* reason = "startup";
};

// Only frame-time updates advance the budget. A relative displacement never
// establishes absolute position. Do not count a repeated estimate as recovery.
class SlipBudget {
public:
    SlipStatus update(double t, MotionEvidence e, bool structure, double limit,
                      const V3D& center = V3D::Zero()) {
        if (!std::isfinite(t) || t <= s.time) return s;
        const double dt = s.time < 0 ? 0 : t - s.time;
        s.time = t;
        s.evidence = e;
        const bool fresh = e.wheel_ok && e.gyro_ok && t >= e.end && t - e.end <= .12;
        const bool slip = e.longitudinal_slip || e.lateral_slip || e.yaw_slip || e.structure_slip;
        if (!fresh || slip || !structure) {
            s.recovery = 0;
            const double speed = e.end > e.start ? std::max(std::abs(e.wheel), std::abs(e.ground)) /
                                                   (e.end - e.start) : 0;
            s.uncertainty += dt * ((!fresh || slip ? .15 : .025) +
                                    (e.vo_ok && !slip ? .03 : .25) * speed);
        } else if (e.end > last_good) {
            last_good = e.end;
            if (s.recovery == 0) origin = center;
            ++s.recovery;
            const double baseline = (center - origin).head<2>().norm();
            // A cold start cannot acquire a moving baseline while navigation
            // is waiting. Only the first clean acquisition may use zero travel.
            const bool initial = !ever_slipped && s.last_anchor < 0 && s.uncertainty < limit;
            if (s.recovery >= 3 && (!s.blocked || baseline >= .15 || initial)) {
                s.uncertainty = 0;
                s.last_anchor = t;
                s.blocked = false;
            }
        }
        ever_slipped = ever_slipped || slip;
        s.blocked = s.blocked || !fresh || slip || s.uncertainty >= limit;
        s.reason = !fresh ? "missing_motion" : e.yaw_slip ? "yaw" :
                   e.structure_slip ? "map_disagreement" :
                   e.longitudinal_slip ? "longitudinal" : e.lateral_slip ? "lateral" :
                   s.blocked ? "waiting_anchor" : !structure ? "unknown_axis" : "tracking";
        return s;
    }
private:
    bool ever_slipped = false;
    SlipStatus s;
    double last_good = -1;
    V3D origin = V3D::Zero();
};

// The two odometry sources may have unrelated world origins. Compare signed
// axle displacements over one common interval in their own midpoint frames.
class MotionQuality {
    struct Sample {
        double t, x, y, yaw;
        bool valid;
    };
    using Buffer = std::deque<Sample>;
    mutable std::mutex mu;
    Buffer wheel, vo, gyro, anchors;
    V3D lever = V3D::Zero(), up = V3D::UnitZ();
    M3D mount = M3D::Identity();
    bool mounted = false;
    SlipStatus status, live;
    static double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
    static void push(Buffer& b, Sample s) {
        if (!std::isfinite(s.t) || s.t < 0 || (!b.empty() && s.t <= b.back().t)) return;
        b.push_back(s);
        while (b.size() > 1024 || s.t - b.front().t > 2) b.pop_front();
    }
    static Sample sample(const PoseStamped& p, const V3D& r, const M3D& R, bool valid) {
        const V3D a = p.trans - p.rot * r;
        return {p.time, a.x(), a.y(), std::atan2(R(1,0), R(0,0)),
                valid && a.allFinite() && R.allFinite() && (R.transpose()*R-M3D::Identity()).norm() < .01 && R.determinant()>0};
    }
    static int before(const Buffer& b, double t) {
        int i = static_cast<int>(b.size()) - 1;
        while (i >= 0 && b[i].t > t) --i;
        return i;
    }
    static bool delta(const Buffer& b, int i, int j, double& x, double& y, double& yaw) {
        if (i < 0 || j <= i || !b[i].valid) return false;
        for (int k=i+1; k<=j; ++k) {
            const auto& a=b[k-1]; const auto& c=b[k];
            const double dt=c.t-a.t;
            if (!c.valid || dt > .12 || std::hypot(c.x-a.x,c.y-a.y) > 2*dt+.01 ||
                std::abs(wrap(c.yaw-a.yaw)) > 3*dt+.01) return false;
        }
        yaw = wrap(b[j].yaw-b[i].yaw);
        const double h=b[i].yaw+.5*yaw, dx=b[j].x-b[i].x, dy=b[j].y-b[i].y;
        x = std::cos(h)*dx+std::sin(h)*dy;
        y = -std::sin(h)*dx+std::cos(h)*dy;
        return true;
    }
public:
    void setMount(const V3D& r, const M3D& R, const V3D& u) {
        std::lock_guard<std::mutex> lock(mu);
        lever=r; mount=R; up=u; mounted=true;
        wheel.clear(); gyro.clear(); vo.clear(); anchors.clear();
    }
    void reset() {
        std::lock_guard<std::mutex> lock(mu);
        wheel.clear(); gyro.clear(); vo.clear(); anchors.clear(); status={}; live={};
    }
    // Project odometer displacement between the two reflector views onto
    // the map axis. Both inputs refer to the tracking sensor, including lever arm.
    bool wheelProjection(const PoseStamped& from, double t, const V3D& axis, double& distance) const {
        std::lock_guard<std::mutex> lock(mu);
        const int i = before(wheel, from.time), j = before(wheel, t);
        if (i < 0 || j <= i || t - wheel[j].t > .04) return false;
        double x, y, yaw;
        if (!delta(wheel, i, j, x, y, yaw)) return false;
        // Interpolate both boundaries in the odometer frame. Rounding both
        // down can turn asynchronous scan timing into apparent wheel slip.
        auto endpoint = [&](int k, double stamp, Sample& out) {
            out = wheel[k];
            if (stamp <= out.t + 1e-6) return true;
            const int a = k + 1 < int(wheel.size()) ? k : k - 1;
            double dx, dy, da;
            if (!delta(wheel, a, a + 1, dx, dy, da)) return false;
            const auto& lo = wheel[a];
            const auto& hi = wheel[a + 1];
            const double f = (stamp - lo.t) / (hi.t - lo.t);
            if (f > 2.) return false;
            out.x = lo.x + f * (hi.x - lo.x);
            out.y = lo.y + f * (hi.y - lo.y);
            out.yaw = lo.yaw + f * da;
            return true;
        };
        Sample start, end;
        if (!endpoint(i, from.time, start) || !endpoint(j, t, end)) return false;
        yaw = wrap(end.yaw - start.yaw);
        if (std::abs(yaw) > .25) return false;
        const double h = start.yaw + .5 * yaw;
        x = std::cos(h) * (end.x - start.x) + std::sin(h) * (end.y - start.y);
        y = -std::sin(h) * (end.x - start.x) + std::cos(h) * (end.y - start.y);
        const M3D base = from.rot * mount.transpose();
        const auto turn = Eigen::AngleAxisd(yaw, V3D::UnitZ()).toRotationMatrix();
        const V3D d = base * (Eigen::AngleAxisd(.5 * yaw, V3D::UnitZ()) * V3D(x, y, 0.) +
                              (turn - M3D::Identity()) * mount * lever);
        distance = axis.dot(d);
        return std::isfinite(distance) && std::abs(axis.dot(base.col(0))) > .85;
    }
    void onStructure(const PoseStamped& raw, bool strong) {
        std::lock_guard<std::mutex> lock(mu);
        push(anchors,sample(raw,lever,raw.rot*mount.transpose(),mounted && strong));
    }
    void onWheel(const PoseStamped& p) {
        std::lock_guard<std::mutex> lock(mu);
        push(wheel, sample(p, lever, p.rot*mount.transpose(), mounted));
    }
    void onImu(const IMUSample& s) {
        std::lock_guard<std::mutex> lock(mu);
        push(gyro, {s.time,0,0,s.gyro.dot(up),mounted && s.gyro.allFinite()});
    }
    // External VO must report metric axle poses, with a yaw aligned to base.
    void onGround(const PoseStamped& p, const Eigen::Matrix<double,6,6>& cov) {
        std::lock_guard<std::mutex> lock(mu);
        const bool good = cov.allFinite() && cov(3,3)>0 && cov(4,4)>0 && cov(2,2)>0 &&
                          std::max(cov(3,3),cov(4,4)) <= .0025 && cov(2,2) <= .01;
        push(vo, sample(p, V3D::Zero(), p.rot, good));
    }
    MotionEvidence at(double t, bool use_vo) const {
        std::lock_guard<std::mutex> lock(mu);
        MotionEvidence e;
        if (!std::isfinite(t)) return e;
        const int v1=use_vo ? before(vo,t) : -1;
        const bool sync=v1>=0 && t-vo[v1].t<=.08 && vo[v1].valid;
        const int j=before(wheel,sync ? vo[v1].t : t);
        if (j<0 || t-wheel[j].t>.12) return e;
        const int i=before(wheel,wheel[j].t-.399);
        double yaw=0;
        if (i<0 || wheel[j].t-wheel[i].t>.52 ||
            !delta(wheel,i,j,e.wheel,e.lateral,yaw)) return e;
        e.start=wheel[i].t; e.end=wheel[j].t; e.wheel_ok=true;
        int k=before(gyro,e.start);
        if (k<0) return e;
        double integrated=0, a=e.start;
        while (a<e.end) {
            const double b=k+1<int(gyro.size()) ? std::min(gyro[k+1].t,e.end) : e.end;
            if (!gyro[k].valid || b-gyro[k].t>.08) return e;
            integrated+=(b-a)*gyro[k].yaw;
            a=b; ++k;
        }
        e.gyro_ok=true;
        e.yaw_error=wrap(yaw-integrated);
        e.yaw_slip=std::abs(e.yaw_error)>.10;
        // Only previously accepted, unprojected pure-map matches can
        // contradict a wheel measurement. Agreement never raises its weight.
        const int last = before(anchors,std::nextafter(t,-INFINITY));
        auto compare = [&](int a, int b, double& measured, double& residual) {
            if (a < 0 || b <= a || anchors[b].t-anchors[a].t > .55) return false;
            const int lo = before(wheel,anchors[a].t);
            const int hi = before(wheel,anchors[b].t);
            double dy=0, da=0, dx=0, wy=0, wa=0;
            if (lo<0 || hi<=lo || anchors[a].t-wheel[lo].t>.03 ||
                anchors[b].t-wheel[hi].t>.03 || !delta(anchors,a,b,measured,dy,da) ||
                !delta(wheel,lo,hi,dx,wy,wa) || std::abs(wrap(da-wa))>=.10) return false;
            const double threshold = std::max(.08,.35*std::max(std::abs(dx),std::abs(measured)));
            residual = std::abs(dx-measured)>threshold ? dx-measured : 0;
            return true;
        };
        if (last>=0 && t-anchors[last].t<.25) {
            const int mid = before(anchors,anchors[last].t-.38);
            double residual=0, previous=0, measured=0;
            e.structure_ok = compare(mid,last,e.structure_dx,residual);
            // One displaced scan creates opposite residuals on either side
            // of the outlier. Require sustained disagreement in the same direction.
            if (e.structure_ok && residual != 0) {
                const int first = before(anchors,anchors[mid].t-.38);
                e.structure_slip = compare(first,mid,measured,previous) && residual*previous>0;
            }
        }
        if (!sync) return e;
        const int v0=before(vo,e.start+.015);
        double vyaw=0;
        if (v0<0 || std::abs(vo[v0].t-e.start)>.015 || vo[v1].t-e.end>.015 ||
            !delta(vo,v0,v1,e.ground,e.ground_lateral,vyaw) ||
            std::abs(wrap(vyaw-integrated))>.06) return e;
        e.vo_ok=true;
        const double span=std::max(std::abs(e.wheel),std::abs(e.ground));
        e.longitudinal_slip=std::abs(e.wheel-e.ground) > std::max(.025,.12*span);
        e.lateral_slip=std::abs(e.lateral-e.ground_lateral)>.045;
        return e;
    }
    void publish(const SlipStatus& s, const SlipStatus& active) {
        std::lock_guard<std::mutex> lock(mu);
        status=s;
        live=active;
    }
    SlipStatus current() const {
        std::lock_guard<std::mutex> lock(mu);
        return live;
    }
    SlipStatus latest() const {
        std::lock_guard<std::mutex> lock(mu);
        return status;
    }
};

} // namespace rosiwit_slam
