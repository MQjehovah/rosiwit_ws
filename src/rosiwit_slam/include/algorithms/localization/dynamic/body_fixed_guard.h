#pragma once

#include "slam_core/slam_types.h"
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

namespace rosiwit_slam {

// Tracking thread owns the scan history. Only the independent odometry input
// crosses threads. No map poses or estimator feedback are used for voting.
class BodyFixedGuard {
public:
    struct Result {
        CloudType::Ptr scan;
        size_t candidates = 0, background = 0, removed = 0;
        bool block_write = false;
    };
    void onOdom(const PoseStamped& pose);
    void reset();
    Result inspect(const CloudType::Ptr& scan, double time, size_t min_points, bool apply,
                   double scan_voxel = 0.);

private:
    struct Reference {
        PoseStamped pose;
        // 10 cm cells. Each XY column packs 64 vertical bins in one word.
        std::vector<uint64_t> occupied;
    };
    std::mutex mu_;
    std::deque<PoseStamped> odom_;
    std::deque<Reference> refs_;
    double last_time_ = -1., suspect_time_ = -1.;
};
}  // namespace rosiwit_slam
