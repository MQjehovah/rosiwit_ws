#pragma once

#include <string>

namespace rosiwit_slam_ros1 {

/// Keep the last non-empty core debug snapshot. The core lock is acquired with
/// try_to_lock so the 1 Hz debug publisher never blocks the tracking thread;
/// when the lock is contended, reuse the previous localization/mapping block
/// instead of emitting a document that silently drops those sections.
inline std::string keepLastCoreDebugJson(std::string& cache, const std::string& fresh) {
    if (!fresh.empty()) cache = fresh;
    return cache;
}

}  // namespace rosiwit_slam_ros1
