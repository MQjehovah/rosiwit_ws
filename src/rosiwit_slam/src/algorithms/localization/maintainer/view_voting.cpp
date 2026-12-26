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

void UnitAggregator::add(const UnitKey& unit, uint64_t surface, const ray_surface::Relation& rel,
                         const Eigen::Vector3f& origin) {
    if (sealed(unit)) return;                           // 已封存的单位拒绝迟到的证据
    if (rel.label != ray_surface::Label::Hit && rel.label != ray_surface::Label::Free) return;   // 遮挡、未知、没有关系
    Unit& u = units_[unit];
    const auto inserted = u.surfaces.emplace(surface, SurfaceEvidence{});
    if (inserted.second) ++open_surfaces_;
    SurfaceEvidence& e = inserted.first->second;
    if (rel.label == ray_surface::Label::Hit) {
        e.hit_seen = true;
        e.hit_ticks = std::max(e.hit_ticks, rel.ticks);
    } else {
        e.free_ticks = std::max(e.free_ticks, rel.ticks);
    }
    e.origin = origin;
}

void UnitAggregator::noteIncomplete(const UnitKey& unit) {
    if (sealed(unit)) return;
    units_[unit].incomplete = true;
}

bool UnitAggregator::sealed(const UnitKey& unit) const {
    const size_t k = static_cast<size_t>(unit.kind);
    if (k >= 4u) return false;
    return sealed_any_[k] && unit.value <= sealed_value_[k];
}

void UnitAggregator::markSealed(const UnitKey& unit) {
    const size_t k = static_cast<size_t>(unit.kind);
    if (k >= 4u) return;
    if (!sealed_any_[k] || unit.value > sealed_value_[k]) sealed_value_[k] = unit.value;
    sealed_any_[k] = true;
}

Eigen::Vector3f bearingTo(const Eigen::Vector3f& origin, const Eigen::Vector3f& surface) {
    const Eigen::Vector3f d = surface - origin;
    const float n = d.norm();
    if (!(n > 0.f) || !std::isfinite(n)) return Eigen::Vector3f::Zero();
    return d / n;
}

bool unitIsIndependent(const Eigen::Vector3f& last_origin, const Eigen::Vector3f& last_bearing,
                       const Eigen::Vector3f& origin, const Eigen::Vector3f& surface,
                       double min_trans, double min_bearing_deg) {
    const double baseline = (origin - last_origin).cast<double>().norm();
    if (baseline + kEps >= min_trans) return true;
    const Eigen::Vector3f bearing = bearingTo(origin, surface);
    if (!bearing.allFinite() || bearing.squaredNorm() < 0.25f) return false;   // 这个光心看不见这个面
    const double cosang = std::min(1.0, std::max(-1.0, static_cast<double>(bearing.dot(last_bearing))));
    const double turned = std::acos(cosang);
    return turned + kEps >= min_bearing_deg * kPi / 180.0;
}

}  // namespace view_voting
}  // namespace rosiwit_slam
