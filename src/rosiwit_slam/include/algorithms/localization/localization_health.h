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
// 规则: 低覆盖率帧只要被接收判据认可, 就是"可用证据", 不计入丢失计数.
//   2026-12-04 起不再附加内点数条件 (原 >= min_inliers_full_score=150):
//   覆盖率是地图属性, 内点数同样只是地图/场景属性 (轿厢这种封闭小空间经 0.4m 体素降采样后
//   只有 ~110 个内点, 上限卡在 150 下面), 都不是位姿可信度. 可信与否由接收判据回答:
//   ICP 明显更优, 或预测位姿本身已被地图解释并通过新息检验 (见 localization_accept.h).
//   点数只保留匹配器 "够不够解算" 的下限 (min_match_points / min_correspondences).
//   实测 (remap_20261203 轿厢): 内点 83~147, 位姿稳在 6cm 却被判丢.
// mode=0 时 accepted 只在 fitness >= min_coverage 时为真, 因此该判据与旧行为等价.
#pragma once

namespace rosiwit_slam {

struct FrameHealthInput {
    bool   seed_failed = false;  // 种子观察窗失败
    bool   converged = false;    // 配准收敛
    double fitness = 0.0;        // 单帧覆盖率
    bool   accepted = false;     // 接收判据 (s2m accept) 结果
    int    inliers = 0;          // 内点数 (仅诊断, 不参与判定)
};

/// 低覆盖率帧是否仍算"可用证据": 被接收判据认可即可.
inline bool weakButUsable(const FrameHealthInput& h) {
    return h.accepted;
}

/// 本帧是否"硬不健康" (直接计入丢失计数)
inline bool frameHardUnhealthy(const FrameHealthInput& h, double lost_fitness) {
    if (h.seed_failed || !h.converged) return true;
    if (h.fitness >= lost_fitness) return false;
    return !weakButUsable(h);
}

}  // namespace rosiwit_slam
