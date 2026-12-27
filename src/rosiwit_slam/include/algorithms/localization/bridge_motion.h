#pragma once
#include "slam_core/slam_types.h"
#include <deque>
#include <mutex>
#include <cmath>
#include <algorithm>

namespace rosiwit_slam {
namespace bridge {

// Independent of the estimator's pose feedback. Compare the raw wheel transform
// and integrated gyro from the last trusted scan, with a bounded input history.
class MotionCheck {
    struct Sample {
        double t;
        V3D integral;
        V3D rate;
    };
    std::deque<Sample> imu_;
    std::deque<PoseStamped> wheels_;
    std::mutex mu_;
    PoseStamped pose0_, wheel0_;
    V3D gyro0_ = V3D::Zero();
    double time0_ = -1.;
    bool anchored_ = false;
public:
    struct Result {
        bool available = false;
        bool consistent = false;
        double position_m = -1.;
        double yaw_rad = -1.;
    };
    void reset() {
        std::lock_guard<std::mutex> lk(mu_);
        anchored_ = false;
        wheels_.clear();
        imu_.clear();
    }
    void onImu(const IMUSample& s) {
        std::lock_guard<std::mutex> lk(mu_);
        if (!std::isfinite(s.time) || !s.gyro.allFinite()) { anchored_ = false; return; }
        V3D sum = V3D::Zero();
        if (!imu_.empty()) {
            const auto& last = imu_.back();
            const double dt = s.time - last.t;
            if (dt == 0.) return;
            if (dt < 0 || dt > .1) { anchored_ = false; imu_.clear(); }
            else sum = last.integral + .5*dt*(last.rate+s.gyro);
        }
        imu_.push_back({s.time, sum, s.gyro});
        if (imu_.size() > 1024) imu_.pop_front();
    }
    void onOdom(const PoseStamped& s) {
        std::lock_guard<std::mutex> lk(mu_);
        if (!std::isfinite(s.time) || !s.trans.allFinite() || !s.rot.allFinite()) { anchored_ = false; return; }
        if (!wheels_.empty()) {
            const double dt = s.time - wheels_.back().time;
            if (dt == 0.) return;
            if (dt < 0 || dt > .25) { anchored_ = false; wheels_.clear(); }
        }
        wheels_.push_back(s);
        if (wheels_.size() > 256) wheels_.pop_front();
    }
    Result evaluate(double t, const PoseStamped& pose, const V3D& up, const V3D& bias, bool trusted) {
        std::lock_guard<std::mutex> lk(mu_);
        Result r;
        if (!std::isfinite(t) || !pose.trans.allFinite() || !pose.rot.allFinite() ||
            !up.allFinite() || std::abs(up.norm()-1.) > .01 || !bias.allFinite()) return r;
        auto w = std::find_if(wheels_.rbegin(), wheels_.rend(), [t](const PoseStamped& p){return p.time <= t;});
        auto g = std::find_if(imu_.rbegin(), imu_.rend(), [t](const Sample& p){return p.t <= t;});
        if (w == wheels_.rend() || g == imu_.rend() || t-w->time > .15 || t-g->t > .05) return r;
        const V3D integral = g->integral + (t-g->t)*g->rate;
        if (trusted) {
            pose0_ = pose;
            wheel0_ = *w;
            gyro0_ = integral;
            time0_ = t;
            anchored_ = true;
        }
        if (!anchored_ || t < time0_) return r;
        const V3D move = pose0_.rot * wheel0_.rot.transpose() * (w->trans-wheel0_.trans);
        const M3D turn = pose.rot * pose0_.rot.transpose();
        const double yaw = std::atan2(turn(1,0), turn(0,0));
        r.position_m = (pose.trans - pose0_.trans - move).head<2>().norm();
        r.yaw_rad = std::abs(std::remainder(yaw - imuYawRate(integral-gyro0_-(t-time0_)*bias, up),
                                             6.283185307179586));
        r.available = true;
        r.consistent = r.position_m <= .30 + .02*move.head<2>().norm() && r.yaw_rad <= .0872664626;
        return r;
    }
};
}  // namespace bridge
}  // namespace rosiwit_slam
