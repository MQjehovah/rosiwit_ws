#pragma once

#include "slam_core/slam_types.h"

#include <cmath>
#include <iterator>
#include <map>
#include <vector>

namespace rosiwit_slam {

// 后端、点云子图与回环库共享同一帧时钟。只匹配时间戳唯一的帧，
// 允许序列化舍入误差，禁止把邻帧修正复用到同一片点云。
class KeyframeCorrections {
public:
    explicit KeyframeCorrections(const std::vector<PoseStamped>& poses) {
        for (const auto& p : poses) {
            if (!std::isfinite(p.time) || p.time < 0.) continue;
            auto entry = index_.emplace(p.time, &p);
            if (!entry.second) entry.first->second = nullptr;
        }
    }

    const PoseStamped* take(double time) {
        if (!std::isfinite(time) || time < 0.) return nullptr;
        auto it = index_.lower_bound(time);
        if (it != index_.begin()) {
            const auto prev = std::prev(it);
            if (it == index_.end() || time - prev->first < it->first - time) it = prev;
        }
        if (it == index_.end() || std::abs(it->first - time) >= 1e-3) return nullptr;
        const auto* pose = it->second;
        it->second = nullptr;
        return pose;
    }

private:
    std::map<double, const PoseStamped*> index_;
};

}  // namespace rosiwit_slam
