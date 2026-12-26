// src/algorithms/localization/maintainer/view_voting.cpp
#include "algorithms/localization/maintainer/view_voting.h"

namespace rosiwit_slam {
namespace view_voting {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFallbackTrans = 0.2;                  // m
constexpr double kFallbackRotDeg = 2.0;
// 刚好落在阈值上的比较（30.0° 对 30.0°）要经得住浮点误差。
constexpr double kEps = 1e-9;

}  // namespace

void ViewTracker::configure(double min_trans, double min_rot_deg) {
    min_trans_ = min_trans > 0.0 ? min_trans : kFallbackTrans;
    min_rot_rad_ = (min_rot_deg > 0.0 ? min_rot_deg : kFallbackRotDeg) * kPi / 180.0;
}

void ViewTracker::reset() {
    view_ = 1;
    has_anchor_ = false;
    anchor_rot_.setIdentity();
    anchor_trans_.setZero();
}

uint32_t ViewTracker::onScan(const Eigen::Matrix3d& rot, const Eigen::Vector3d& trans) {
    if (!has_anchor_) {
        anchor_rot_ = rot;
        anchor_trans_ = trans;
        has_anchor_ = true;
        return view_;
    }
    const double moved = (trans - anchor_trans_).norm();
    const double turned = Eigen::AngleAxisd(rot * anchor_rot_.transpose()).angle();
    if (moved + kEps >= min_trans_ || turned + kEps >= min_rot_rad_) {
        ++view_;
        anchor_rot_ = rot;
        anchor_trans_ = trans;
    }
    return view_;
}

void ViewTracker::rebase(const Eigen::Matrix4d& world_correction) {
    if (!has_anchor_) return;
    const Eigen::Matrix3d r = world_correction.block<3, 3>(0, 0);
    const Eigen::Vector3d t = world_correction.block<3, 1>(0, 3);
    anchor_trans_ = r * anchor_trans_ + t;
    anchor_rot_ = r * anchor_rot_;
}

void UnitClock::configure(double session_hours) { hours_ = session_hours; }

void UnitClock::reset() {
    session_ = 1;
    has_start_ = false;
    start_ = 0.0;
}

std::pair<uint32_t, uint32_t> UnitClock::onScan(double stamp) {
    if (!has_start_) {
        has_start_ = true;
        start_ = stamp;
    } else if (hours_ > 0.0 && stamp - start_ > 3600.0 * hours_) {
        ++session_;
        start_ = stamp;
    }
    return std::make_pair(session_, dayIndexOf(stamp));
}

}  // namespace view_voting
}  // namespace rosiwit_slam
