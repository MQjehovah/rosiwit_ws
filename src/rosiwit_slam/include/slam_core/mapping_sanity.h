// ============================================================================
// mapping_sanity.h — 建图会话的物理合理性判据 (纯计算, 无 ROS)
//
// 背景 (2026-12-05, 14004361): 扩展建图时跟踪线程被打爆 -> IMU 断流 -> 激光-惯性里程计发散
// (末端速度 -1500 m/s、位姿跑到 24 km 外)。保存流程不检查会话是否正常, 把这段会话并进了
// 旧图并覆盖写盘。已有的"关键帧发散门"只拦相邻关键帧 >5 m 的跳变, 拦不住速度先漂后爆的过程。
//
// 两个通用判据 (都只用"机器人物理上做不到"做依据, 不是质量门限):
//   1) DivergenceLatch        —— 前端估计速度超过上限 -> 发散, 锁存到会话结束;
//   2) trajectoryIsPlausible  —— 关键帧轨迹在 >= window_s 的时间窗内平均速度超限 / 含非有限值。
//      按窗口算是为了不把回环修正 (相邻关键帧被拉回 1~2 m) 误判成发散。
// ============================================================================
#pragma once

#include <algorithm>
#include <cmath>
#include <mutex>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

struct MappingSanityConfig {
    double max_speed_mps = 5.0;   // 机器人不可能超过的速度 (m/s)。轮式机器人约 1.5 m/s, 留 3 倍余量。
    double window_s = 1.0;        // 轨迹平均速度的统计窗 (s)
};

/// 里程计发散锁存。线程安全 (喂入在跟踪线程, 查询在服务线程)。
class DivergenceLatch {
public:
    explicit DivergenceLatch(double max_speed_mps) : max_speed_mps_(max_speed_mps) {}

    /// 喂一帧里程计。返回 true 只在**第一次**触发时 (调用方据此只打一次日志)。
    bool feed(const PoseStamped& odom) {
        std::lock_guard<std::mutex> lk(mu_);
        if (diverged_) return false;
        const double v = odom.vel.norm();
        if (!odom.trans.allFinite() || !odom.rot.allFinite() || !std::isfinite(v)) {
            trip(odom.time, v, true);
            return true;
        }
        // 2026-12-18: 单帧速度尖峰 (手持甩动 / 一次 IMU 缺口) 不应永久锁存整段会话,
        // 连续 kOverSpeedFrames 帧超限才判定发散; 非有限值仍立即锁存.
        if (v > max_speed_mps_) {
            if (++over_speed_frames_ >= kOverSpeedFrames) {
                trip(odom.time, v, false);
                return true;
            }
            return false;
        }
        over_speed_frames_ = 0;
        return false;
    }

    bool diverged() const {
        std::lock_guard<std::mutex> lk(mu_);
        return diverged_;
    }

    /// 第一次触发时的速度 (m/s) 与时间; 非有限值触发时 speed 是 NaN/Inf
    double speed() const {
        std::lock_guard<std::mutex> lk(mu_);
        return speed_;
    }
    double time() const {
        std::lock_guard<std::mutex> lk(mu_);
        return time_;
    }

    /// 给日志/错误上报用的一句话
    std::string describe() const {
        std::lock_guard<std::mutex> lk(mu_);
        if (!diverged_) return "ok";
        std::ostringstream os;
        if (non_finite_) {
            os << "frontend state is not finite at t=" << time_;
        } else {
            os << "frontend speed " << speed_ << " m/s exceeds the physical limit "
               << max_speed_mps_ << " m/s at t=" << time_;
        }
        return os.str();
    }

    double limit() const { return max_speed_mps_; }

    /// 新会话开始时清
    void reset() {
        std::lock_guard<std::mutex> lk(mu_);
        diverged_ = false;
        speed_ = 0.0;
        time_ = 0.0;
        non_finite_ = false;
        over_speed_frames_ = 0;
    }

private:
    static constexpr int kOverSpeedFrames = 3;
    void trip(double t, double v, bool non_finite) {
        diverged_ = true;
        time_ = t;
        speed_ = v;
        non_finite_ = non_finite;
    }

    const double max_speed_mps_;
    mutable std::mutex mu_;
    bool diverged_ = false;
    bool non_finite_ = false;
    int over_speed_frames_ = 0;
    double speed_ = 0.0;
    double time_ = 0.0;
};

/// 关键帧轨迹是否物理上走得出来。输入不必按时间有序。
/// 可信 = 全部有限, 且任意相隔 >= window_s 的两个关键帧 (取最短的那种配对) 平均速度不超限。
/// 关键帧太少/时间跨度不够判时视为可信 (没有证据说它不可信)。
inline bool trajectoryIsPlausible(const std::vector<PoseStamped>& poses,
                                  const MappingSanityConfig& cfg,
                                  std::string* why = nullptr) {
    for (const auto& p : poses) {
        if (!p.trans.allFinite() || !p.rot.allFinite()) {
            if (why) *why = "keyframe pose is not finite at t=" + std::to_string(p.time);
            return false;
        }
    }
    std::vector<size_t> order(poses.size());
    std::iota(order.begin(), order.end(), size_t{0});
    std::sort(order.begin(), order.end(), [&poses](size_t a, size_t b) {
        return poses[a].time < poses[b].time;
    });
    // b 单调推进: 对每个 a 取第一个满足 t_b - t_a >= window 的 b
    for (size_t a = 0, b = 0; a < order.size(); ++a) {
        while (b < order.size() &&
               poses[order[b]].time - poses[order[a]].time < cfg.window_s) {
            ++b;
        }
        if (b >= order.size()) break;
        const PoseStamped& pa = poses[order[a]];
        const PoseStamped& pb = poses[order[b]];
        const double dt = pb.time - pa.time;
        const double speed = (pb.trans - pa.trans).norm() / dt;
        if (speed > cfg.max_speed_mps) {
            if (why) {
                std::ostringstream os;
                os << "keyframe speed " << speed << " m/s over " << dt << " s at t=" << pa.time
                   << " exceeds the physical limit " << cfg.max_speed_mps << " m/s";
                *why = os.str();
            }
            return false;
        }
    }
    return true;
}

}  // namespace rosiwit_slam
