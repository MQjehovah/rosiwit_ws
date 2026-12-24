// ============================================================================
// tracking_health.h — 跟踪线程健康度 (纯计算, 无 ROS)
//
// "跟踪线程" = 跑激光-惯性里程计的那条线程 (slam_fe), 是唯一消费 IMU/雷达帧的线程。
// 它被打爆 (处理不过来 -> 队列满 -> 丢 IMU) 里程计必发散, 所以这里做两件事:
//   1) 判据 (trackingOverloaded): 丢了帧, 或积压峰值到了容量的一部分;
//   2) 时间去向 (TrackingWindow): 等核心锁 / 自己处理 / 自己真正用到的 CPU。
//        core_lock_wait 大        -> 别的线程占着核心锁        (该修锁)
//        busy 远大于 cpu           -> 想跑但抢不到 CPU           (该调优先级/减负)
//      这两个数直接告诉现场该往哪查。
// ============================================================================
#pragma once

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <string>

#if defined(__linux__)
#include <time.h>
#endif

namespace rosiwit_slam_ros1 {

/// 一秒窗口内跟踪线程的情况。时间单位都是毫秒。
struct TrackingWindow {
    unsigned long dropped = 0;      // 因队列满而丢的帧 (丢最旧 + 丢最新)
    unsigned long cleared = 0;      // 切模式/重建时主动清掉的帧 (有意为之, 不算过载)
    size_t pending = 0;             // 窗口结束时的积压
    size_t peak = 0;                // 窗口内积压峰值
    double wait_ms_max = 0.0;       // 等 core_mu_ 最长的一次 (别人占着核心锁)
    double wait_ms_sum = 0.0;
    double busy_ms_max = 0.0;       // 一帧处理 (含 core_mu_ 内的全部工作) 最长的一次
    double busy_ms_sum = 0.0;
    double cpu_ms = 0.0;            // 本线程在窗口内真正用到的 CPU
    double window_ms = 0.0;         // 窗口墙钟时长
    unsigned long imu = 0;          // 本窗口处理掉的帧数
    unsigned long lidar = 0;
};

/// 积压到容量的几分之一算"快打爆"。512 容量、200Hz IMU + 10Hz 雷达:
/// 1/4 ≈ 0.6 秒的量 —— 正常处理时积压只有个位数, 到这里说明线程已经被停住半秒以上。
constexpr size_t kTrackingBacklogDivisor = 4;

inline size_t trackingBacklogAlarmLevel(size_t capacity) {
    return std::max<size_t>(1, capacity / kTrackingBacklogDivisor);
}

/// 跟踪线程是否被打爆: 丢了帧, 或积压到了容量的 1/kTrackingBacklogDivisor。
/// 主动 clear 不算 (那是切模式时的有意行为)。
inline bool trackingOverloaded(const TrackingWindow& w, size_t capacity) {
    return w.dropped > 0 || w.peak >= trackingBacklogAlarmLevel(capacity);
}

/// 一行把情况说清楚 (告警用)。
inline std::string describeTracking(const TrackingWindow& w, size_t capacity) {
    std::ostringstream os;
    os << "dropped=" << w.dropped << " pending=" << w.pending << "/" << capacity
       << " peak=" << w.peak
       << " | core_lock_wait_ms=" << std::fixed << std::setprecision(1)
       << w.wait_ms_max << "/" << w.wait_ms_sum
       << " busy_ms=" << w.busy_ms_max << "/" << w.busy_ms_sum
       << " cpu_ms=" << w.cpu_ms
       << " window_ms=" << w.window_ms
       << " | imu+" << w.imu << " lidar+" << w.lidar;
    return os.str();
}

/// 采集器。**只在跟踪线程里调用** (CPU 时间取的就是调用线程自己的)。
class TrackingMeter {
public:
    using Clock = std::chrono::steady_clock;

    TrackingMeter() : t0_(Clock::now()), cpu0_ms_(threadCpuMs()) {}

    void addWait(double ms) {
        wait_sum_ += ms;
        wait_max_ = std::max(wait_max_, ms);
    }
    void addBusy(double ms) {
        busy_sum_ += ms;
        busy_max_ = std::max(busy_max_, ms);
    }
    void noteQueueSize(size_t n) { peak_ = std::max(peak_, n); }
    void addImu() { ++imu_; }
    void addLidar() { ++lidar_; }

    /// 结算当前窗口并清零。队列侧的计数由调用方从 Channel 统计算好传进来。
    TrackingWindow take(size_t pending, unsigned long dropped, unsigned long cleared) {
        TrackingWindow w;
        w.dropped = dropped;
        w.cleared = cleared;
        w.pending = pending;
        w.peak = peak_;
        w.wait_ms_max = wait_max_;
        w.wait_ms_sum = wait_sum_;
        w.busy_ms_max = busy_max_;
        w.busy_ms_sum = busy_sum_;
        w.imu = imu_;
        w.lidar = lidar_;
        const auto now = Clock::now();
        const double cpu = threadCpuMs();
        w.window_ms = std::chrono::duration<double, std::milli>(now - t0_).count();
        w.cpu_ms = std::max(0.0, cpu - cpu0_ms_);
        t0_ = now;
        cpu0_ms_ = cpu;
        peak_ = 0;
        wait_sum_ = wait_max_ = 0.0;
        busy_sum_ = busy_max_ = 0.0;
        imu_ = lidar_ = 0;
        return w;
    }

    /// 调用线程到目前为止用掉的 CPU (毫秒); 取不到返回 0
    static double threadCpuMs() {
#if defined(__linux__)
        timespec ts{};
        if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) != 0) return 0.0;
        return static_cast<double>(ts.tv_sec) * 1e3 + static_cast<double>(ts.tv_nsec) * 1e-6;
#else
        return 0.0;
#endif
    }

private:
    Clock::time_point t0_;
    double cpu0_ms_ = 0.0;
    double wait_sum_ = 0.0, wait_max_ = 0.0;
    double busy_sum_ = 0.0, busy_max_ = 0.0;
    size_t peak_ = 0;
    unsigned long imu_ = 0, lidar_ = 0;
};

}  // namespace rosiwit_slam_ros1
