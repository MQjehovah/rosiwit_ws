// include/algorithms/localization/localization_health.h
//
// 跟踪健康判据 (从 LocalizationPipeline 抽出的纯函数, 便于单测).
//
// 背景 (2026-12-02 15:45 14004361 实机):
//   覆盖率 fitness 是**地图属性** —— 这片底图的点稀, 重叠率自然低;
//   它不是位姿可信度. 把 "fitness < lost_fitness" 直接当成丢定位, 会在
//   底图稀疏的长走廊里连续计满 lost_patience 帧后判丢, 而位姿其实一直准
//   (实机那帧: fitness_base=0.42, inl=812/1923, innov=0.15m/0.64deg, accepted=1).
//
// 规则: 低覆盖率帧只要
//   (a) 被接收判据认可 (mode=1: 残差改善 + 多帧一致性), 且
//   (b) 内点数量够一个满分覆盖率 (>= min_inliers_full_score),
// 就是"弱但可用"的观测, 不计入丢失计数. 反过来, 未地貌区域里偶尔被接收、
// 但内点只有几十个的帧, 仍然算没有可用证据.
//
// mode=0 时 accepted 只在 fitness >= min_coverage 时为真, 因此该判据与旧行为等价.
#pragma once
#include <algorithm>

namespace rosiwit_slam {

struct FrameHealthInput {
    bool   seed_failed = false;  // 种子观察窗失败
    bool   converged = false;    // 配准收敛
    double fitness = 0.0;        // 单帧覆盖率
    bool   accepted = false;     // 接收判据 (s2m accept) 结果
    int    inliers = 0;          // 内点数
};

/// 低覆盖率帧是否仍算"可用证据"
inline bool weakButUsable(const FrameHealthInput& h, int min_inliers_full_score) {
    return h.accepted && h.inliers >= std::max(1, min_inliers_full_score);
}

/// 本帧是否"硬不健康" (直接计入丢失计数)
inline bool frameHardUnhealthy(const FrameHealthInput& h, double lost_fitness,
                               int min_inliers_full_score) {
    if (h.seed_failed || !h.converged) return true;
    if (h.fitness >= lost_fitness) return false;
    return !weakButUsable(h, min_inliers_full_score);
}

/// 连续弱观测限时 (2026-12-03): 弱但可用的帧不判丢是对的, 但不能无限期撑着一个
/// 已经跑偏的位姿 (实机 12:34 用 ~0.5 的弱观测撑了 60 s, 位姿错了 14~16 m)。
/// streak 是**含本帧**的连续弱观测帧数; 超过 patience 后本帧改按不健康累计。
/// patience <= 0 = 不限时 (旧行为)。
inline bool weakObservationExpired(int streak, int patience) {
    return patience > 0 && streak > patience;
}

}  // namespace rosiwit_slam
