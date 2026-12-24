// include/algorithms/localization/submap_step_policy.h
//
// 桥接态单帧匹配修正作用到子图的策略 (2026-12-24).
//
// 旧实现在 onLidar 里用原始匹配解 res.pose/guess 算世界修正并刚性搬移整个子图:
// 匹配解里的 roll/pitch 可能很大 (之后才被平面约束投影掉), 一次错误大角度帧就能
// 把整张子图旋转出几十度 (现场表现为子图点云 Z 范围暴涨).
//
// 根因修复不是"卡倾斜角", 而是搬移子图时只使用最终平面化输出位姿的 yaw+平移
// (planarReanchorCorrection), 不把 solver tilt 带进子图. 这里只判断修正量大小:
//   - 未接受/未收敛: 不碰子图;
//   - 正常小修正: 刚性对齐;
//   - 大修正: 丢弃重建, 不能把错误子图拖偏.
#pragma once

namespace rosiwit_slam {

enum class SubmapStepAction {
    kNone = 0,
    kRigidSmall,
    kDropRebuild,
};

struct SubmapStepCfg {
    double trigger_m = 0.15;      // 旧实现触发对齐的平移阈值
    double trigger_deg = 1.5;     // 旧实现触发对齐的旋转阈值
    double small_m = 0.25;        // 复用 session_map 写图单帧修正上限
    double small_deg = 3.0;
};

inline SubmapStepAction classifySubmapStep(bool accepted, bool converged,
                                           double corr_m, double corr_deg,
                                           const SubmapStepCfg& cfg) {
    if (!accepted || !converged) return SubmapStepAction::kNone;
    if (!(corr_m > cfg.trigger_m || corr_deg > cfg.trigger_deg))
        return SubmapStepAction::kNone;
    if (corr_m <= cfg.small_m && corr_deg <= cfg.small_deg)
        return SubmapStepAction::kRigidSmall;
    return SubmapStepAction::kDropRebuild;
}

}  // namespace rosiwit_slam
