#include "algorithms/localization/dynamic/body_fixed_guard.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <set>

namespace rosiwit_slam {
namespace {
constexpr int side = 128;
using Grid = std::vector<uint64_t>;
struct Cell {
    int xy = -1;
    uint64_t bit = 0;
};
Cell cell(const Eigen::Vector3f& v) {
    if (!(std::abs(v.x()) < 6.2f && std::abs(v.y()) < 6.2f && std::abs(v.z()) < 3.1f))
        return {};
    const int x = 64 + int(std::floor(v.x()*10)), y = 64 + int(std::floor(v.y()*10));
    return {y*side+x, uint64_t{1} << (32+int(std::floor(v.z()*10)))};
}
void mark(Grid& grid, Cell c) {
    if (!c.bit) return;
    const auto bits = c.bit | (c.bit << 1) | (c.bit >> 1);
    for (int i : {-side, 0, side})
        for (int j : {-1, 0, 1}) grid[c.xy+i+j] |= bits;
}
bool hit(const Grid& grid, Cell c) {
    return c.bit && (grid[c.xy] & c.bit);
}
// The matcher's minimum is applied *after* downsampling, not to raw returns.
bool enoughSupport(const CloudType& scan, size_t minimum, double voxel) {
    if (!(voxel > 1e-5)) return scan.size() >= minimum;
    std::set<std::array<int,3>> bins;
    for (const auto& p : scan) {
        if (!p.getVector3fMap().allFinite() || p.getVector3fMap().cwiseAbs().maxCoeff() > 1000) continue;
        bins.insert({int(std::floor(p.x/voxel)), int(std::floor(p.y/voxel)), int(std::floor(p.z/voxel))});
        if (bins.size() >= minimum) return true;
    }
    return false;
}
}  // namespace

void BodyFixedGuard::reset() {
    std::lock_guard<std::mutex> lk(mu_);
    odom_.clear();
    refs_.clear();
    last_time_ = suspect_time_ = -1.;
}

void BodyFixedGuard::onOdom(const PoseStamped& p) {
    if (!std::isfinite(p.time) || p.time < 0 || !p.trans.allFinite() ||
        !p.rot.allFinite() || !p.rot.isUnitary(.001) || p.rot.determinant() < 0) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (!odom_.empty() && p.time <= odom_.back().time) return;
    odom_.push_back(p);
    while (odom_.size() > 128) odom_.pop_front();
}

BodyFixedGuard::Result BodyFixedGuard::inspect(const CloudType::Ptr& scan, double t,
                                              size_t min_points, bool apply, double scan_voxel) {
    Result r;
    r.scan = scan;
    PoseStamped now;
    {
        std::lock_guard<std::mutex> lk(mu_);
        auto it = std::find_if(odom_.rbegin(), odom_.rend(),
                               [t](const PoseStamped& p) { return p.time <= t; });
        if (it != odom_.rend()) now = *it;
    }
    if (!std::isfinite(t) || t <= last_time_ || t-last_time_ > .35) {
        refs_.clear();
        if (t < last_time_) suspect_time_ = -1.;
    }
    last_time_ = t;
    // Stopping or losing odometry is not evidence that the object vanished.
    r.block_write = apply && suspect_time_ >= 0.;
    if (!scan || scan->empty() || now.time < 0 || t-now.time > .08) {
        refs_.clear();
        return r;
    }
    // A discontinuity, a turn, or old evidence must not be treated as a
    // translating baseline. In particular a stationary robot cannot vote.
    if (!refs_.empty()) {
        const auto& last = refs_.back().pose;
        if ((now.trans-last.trans).norm() > 2.*(now.time-last.time)+.04 ||
            (now.rot-last.rot).norm() > .14) refs_.clear();
    }
    while (!refs_.empty() && (now.time-refs_.front().pose.time > 1.5 ||
           (now.rot-refs_.front().pose.rot).norm() > .14 ||
           (now.trans-refs_.front().pose.trans).norm() > .65)) refs_.pop_front();

    if (refs_.size() >= 2 && (now.trans-refs_.front().pose.trans).norm() >= .26 &&
        (now.trans-refs_[refs_.size()/2].pose.trans).norm() >= .09) {
        const auto& first = refs_.front();
        const auto& mid = refs_[refs_.size()/2];
        const Eigen::Matrix3f rot = (first.pose.rot.transpose()*now.rot).cast<float>();
        const Eigen::Vector3f shift = (first.pose.rot.transpose()*(now.trans-first.pose.trans)).cast<float>();
        Grid seen(side*side, 0);
        std::vector<size_t> exclude;
        size_t cells = 0;
        unsigned sectors[4] = {};
        for (size_t i=0; i<scan->size(); ++i) {
            const Eigen::Vector3f v = scan->points[i].getVector3fMap();
            const Cell c = cell(v), world = cell(rot*v+shift);
            if (!c.bit || !world.bit) continue;
            const bool fixed = hit(first.occupied,c);
            const bool stationary = hit(first.occupied,world);
            // Parallel walls and floors fit both hypotheses. Never erase them.
            const bool suspect = fixed && !stationary && v.squaredNorm() <= 16.f &&
                                 hit(mid.occupied,c);
            if (suspect) exclude.push_back(i);
            if (hit(seen,c)) continue;
            seen[c.xy] |= c.bit;
            ++cells;
            if (suspect) ++r.candidates;
            if (stationary && !fixed) {
                ++r.background;
                ++sectors[(v.x() >= 0) + 2*(v.y() >= 0)];
            }
        }
        const auto views = std::count_if(sectors,sectors+4,[](unsigned n){return n>=8;});
        const bool background_ok = views >= 2 && r.background >= 32;
        if (r.candidates >= 36 && r.candidates*10 >= cells) {
            if (apply) {
                suspect_time_ = t;
                r.block_write = true;
            }
            // With slip or a frozen scan the whole scene can look body-fixed.
            // Without independently supported background never delete the scene.
            if (apply && background_ok &&
                scan->size()-exclude.size() >= min_points && cells-r.candidates >= min_points) {
                CloudType::Ptr kept(new CloudType());
                kept->header = scan->header;
                kept->reserve(scan->size()-exclude.size());
                size_t k=0;
                for (size_t i=0; i<scan->size(); ++i) {
                    if (k < exclude.size() && exclude[k] == i) ++k;
                    else kept->push_back(scan->points[i]);
                }
                if (enoughSupport(*kept,min_points,scan_voxel)) {
                    r.removed = exclude.size();
                    r.scan = kept;
                }
            }
        } else if (r.block_write && background_ok && t-suspect_time_ >= .5 &&
                   r.candidates*20 < cells) {
            r.block_write = false;
            suspect_time_ = -1.;
        }
    }
    if (refs_.empty() || (now.trans-refs_.back().pose.trans).norm() >= .11) {
        if (refs_.size() == 5) refs_.pop_front();
        refs_.push_back({now,Grid(side*side,0)});
        for (const auto& p : scan->points) mark(refs_.back().occupied,cell(p.getVector3fMap()));
    }
    return r;
}
}  // namespace rosiwit_slam
