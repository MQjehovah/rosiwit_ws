// src/algorithms/localization/maintainer/visit_tracker.cpp
#include "algorithms/localization/maintainer/visit_tracker.h"

#include <algorithm>
#include <cmath>

namespace rosiwit_slam {
namespace visit_tracker {

void VisitTracker::configure(double learn_radius_m, double indep_min_trans_m) {
    if (std::isfinite(learn_radius_m) && learn_radius_m > 0.0) {
        radius_ = learn_radius_m;
        // 一个观测打开周围 (2⌈R/5⌉+1)² 个块，身后还有一串没关的：上限至少是它的两倍。
        const double side = 2.0 * std::ceil(radius_ / kBlockM) + 1.0;
        max_open_ = std::max(kMaxOpenBlocks, static_cast<size_t>(2.0 * side * side));
    }
    if (std::isfinite(indep_min_trans_m) && indep_min_trans_m > 0.0) indep_min_trans_ = indep_min_trans_m;
}

double VisitTracker::distToBlock(double x, double y, BlockKey b) {
    const uint64_t k = static_cast<uint64_t>(b);
    const int32_t bx = static_cast<int32_t>(static_cast<uint32_t>(k >> 32));
    const int32_t by = static_cast<int32_t>(static_cast<uint32_t>(k & 0xFFFFFFFFull));
    const double xmin = static_cast<double>(bx) * kBlockM, xmax = xmin + kBlockM;
    const double ymin = static_cast<double>(by) * kBlockM, ymax = ymin + kBlockM;
    const double dx = x < xmin ? xmin - x : (x > xmax ? x - xmax : 0.0);
    const double dy = y < ymin ? ymin - y : (y > ymax ? y - ymax : 0.0);
    return std::hypot(dx, dy);
}

void VisitTracker::restart(double x, double y) {
    for (const auto& kv : open_) unproven_.insert(kv.first);
    dropped_ += static_cast<uint32_t>(open_.size());     // 丢弃的访问不算空闲
    open_.clear();
    order_.clear();
    closing_.clear();
    proven_.clear();
    restart_x_ = x;
    restart_y_ = y;
    has_restart_ = true;
    has_pos_ = false;        // 跳变不计入里程
    odom_ = 0.0;
}

void VisitTracker::update(double x, double y, double stamp) {
    if (has_pos_) {
        const double step = std::hypot(x - last_x_, y - last_y_);
        const double dt = stamp - last_stamp_;
        if (dt > 0.0) {
            if (step > kMaxSpeedMps * dt + 0.5) {
                // 相邻两个可信观测之间快得不合理：当作跟踪中断（调用方通常已经 restart 过，这里兜底）。
                ++interrupts_;
                restart(x, y);
            } else {
                odom_ += step;
            }
        } else if (dt == 0.0) {
            odom_ += step;                 // 同一时刻的另一个观测
        } else {
            return;                        // 比上一个旧的观测 (迟到的补交): 不计里程, 也不动"上一个位置"
        }
    }
    last_x_ = x;
    last_y_ = y;
    last_stamp_ = stamp;
    has_pos_ = true;

    const double far = radius_ + kLeaveExtraM;
    for (auto& kv : open_) {
        Visit& v = kv.second;
        if (distToBlock(x, y, kv.first) > far) {
            if (v.far_odom < 0.0) v.far_odom = odom_;
            if (!v.closing && odom_ - v.far_odom >= kLeaveOdomM) {
                v.closing = true;
                closing_.push_back(kv.first);
            }
        } else if (v.far_odom >= 0.0 || v.closing) {
            v.far_odom = -1.0;     // 回来了：重新计
            if (v.closing) {
                v.closing = false;
                closing_.erase(std::remove(closing_.begin(), closing_.end(), kv.first), closing_.end());
            }
        }
    }
}

std::vector<BlockKey> VisitTracker::takeClosing() {
    std::vector<BlockKey> out;
    out.swap(closing_);
    for (const BlockKey b : out) {
        auto it = open_.find(b);
        if (it != open_.end()) it->second.closing = false;
    }
    return out;
}

void VisitTracker::open(BlockKey b) {
    if (open_.count(b)) return;
    if (open_.size() >= max_open_ && !order_.empty()) {
        const BlockKey oldest = order_.front();
        order_.erase(order_.begin());
        open_.erase(oldest);
        unproven_.insert(oldest);
        proven_.erase(oldest);
        ++dropped_;
    }
    Visit& v = open_[b];
    v.trusted_entry = proven_.count(b) != 0 ||
                      (!unproven_.count(b) && (!has_restart_ || distToBlock(restart_x_, restart_y_, b) > radius_));
    order_.push_back(b);
}

void VisitTracker::noteObservation(double x, double y, uint32_t scan_seq) {
    const int32_t bx0 = blockCoord(x - radius_), bx1 = blockCoord(x + radius_);
    const int32_t by0 = blockCoord(y - radius_), by1 = blockCoord(y + radius_);
    for (int32_t bx = bx0; bx <= bx1; ++bx) {
        for (int32_t by = by0; by <= by1; ++by) {
            const BlockKey b = static_cast<BlockKey>((static_cast<uint64_t>(static_cast<uint32_t>(bx)) << 32) |
                                                     static_cast<uint32_t>(by));
            if (distToBlock(x, y, b) > radius_) continue;
            open(b);
            Visit& v = open_[b];
            if (scan_seq > v.last_seq) v.last_seq = scan_seq;
        }
    }
}

uint32_t VisitTracker::lastSeq(BlockKey b) const {
    const auto it = open_.find(b);
    return it == open_.end() ? 0u : it->second.last_seq;
}

bool VisitTracker::trustedEntry(BlockKey b) const {
    const auto it = open_.find(b);
    return it != open_.end() && it->second.trusted_entry;
}

ClosedBlock VisitTracker::close(BlockKey b) {
    ClosedBlock out;
    out.block = b;
    auto it = open_.find(b);
    if (it == open_.end()) return out;
    out.trusted_entry = it->second.trusted_entry;
    for (const auto& kv : it->second.surfaces) {
        const Tally& t = kv.second;
        const uint32_t hit_support = t.hit_indep + (t.hit_has_first ? 1u : 0u);
        const uint32_t free_support = t.free_indep + (t.free_has_first ? 1u : 0u);
        if (hit_support < kMinConclusionViews && free_support < kMinConclusionViews) continue;   // 没观察
        Conclusion c;
        c.surface = kv.first;
        if (hit_support >= kMinConclusionViews && free_support >= kMinConclusionViews) {
            c.conflict = true;
            c.support = std::min(hit_support, free_support);
        } else if (hit_support >= kMinConclusionViews) {
            c.observed = map_evidence::OccState::Occupied;
            c.support = hit_support;
        } else {
            c.observed = map_evidence::OccState::Empty;
            c.support = free_support;
        }
        out.conclusions.push_back(c);
    }
    open_.erase(it);
    order_.erase(std::remove(order_.begin(), order_.end(), b), order_.end());
    closing_.erase(std::remove(closing_.begin(), closing_.end(), b), closing_.end());
    proven_.insert(b);
    unproven_.erase(b);
    ++closed_;
    return out;
}

void VisitTracker::add(BlockKey b, const SurfaceKey& s, bool hit, const Eigen::Vector2f& unit_pose) {
    auto it = open_.find(b);
    if (it == open_.end()) return;
    if (distToBlock(unit_pose.x(), unit_pose.y(), b) > radius_) return;
    Visit& v = it->second;
    auto sit = v.surfaces.find(s);
    if (sit == v.surfaces.end()) {
        if (v.surfaces.size() >= kMaxSurfacesPerBlock) return;
        sit = v.surfaces.emplace(s, Tally{}).first;
    }
    Tally& t = sit->second;
    Eigen::Vector2f& first = hit ? t.hit_first : t.free_first;
    bool& has_first = hit ? t.hit_has_first : t.free_has_first;
    uint32_t& indep = hit ? t.hit_indep : t.free_indep;
    if (!has_first) {
        first = unit_pose;
        has_first = true;
    } else if ((unit_pose - first).norm() >= static_cast<float>(indep_min_trans_)) {
        ++indep;
    }
}

void VisitTracker::discardOpen() {
    for (const auto& kv : open_) {
        unproven_.insert(kv.first);
        proven_.erase(kv.first);
        ++dropped_;
    }
    open_.clear();
    order_.clear();
    closing_.clear();
}

size_t VisitTracker::surfaces(BlockKey b) const {
    const auto it = open_.find(b);
    return it == open_.end() ? 0u : it->second.surfaces.size();
}

}  // namespace visit_tracker
}  // namespace rosiwit_slam
