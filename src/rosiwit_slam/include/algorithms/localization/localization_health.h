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
#include <algorithm>
#include <cmath>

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

/// 长走廊低覆盖率段的丢失耐心倍数: 走廊弱轴退化且匹配仍收敛/无长期分歧时,
/// 3D 覆盖率低大多来自底图稀疏/场景缺失而非位姿错; 给更长的 coast 窗口,
/// 避免在短暂低覆盖率(如 3~4s)末尾触发 LOST -> 有界恢复跳到走廊自相似别名.
inline int effectiveLostPatience(int lost_patience, bool corridor_coasting,
                                 double corridor_scale) {
    const int base = std::max(1, lost_patience);
    if (!corridor_coasting || !(corridor_scale > 1.0) || !std::isfinite(corridor_scale)) {
        return base;
    }
    const double scaled = static_cast<double>(base) * corridor_scale;
    if (!(scaled > static_cast<double>(base))) return base;
    if (scaled >= 1e6) return static_cast<int>(1e6);
    return std::max(base, static_cast<int>(std::lround(scaled)));
}

// ==================== 初始化 (捕获) 阶段的锁定判定 ====================
//
// 背景 (2026-12-04 舱内切图实验, remap_20261203): 切图后节点进入初始化, 位姿其实跟住了 ——
// 舱内扫描被地图解释了 98% 以上 (不打折的覆盖率 fitness_all 0.98~1.00), 匹配修正 0.00~0.08 m;
// 但点数少, 得分被点数打折压到 0.11~0.17, 到不了恢复线 relocation_fitness, 整个乘梯过程
// (40 s) 都锁不上, 直到出舱走廊里得分回到 0.98.
//
// 证据分三等:
//   kStrong  得分达到恢复线 (点数充足, 得分没有被点数打折).
//   kWeak    得分低 (被点数打折), 但被接收, 且地图解释了扫描的绝大部分
//            (不打折的覆盖率 >= 恢复线). 单帧信息量小, 靠持续性补足.
//   kNone    其余 (没被接收 / 没收敛 / 种子被拒 / 地图只解释了一部分): 没有证据.
// 锁定有两条通道:
//   快速通道 (原有): 强证据连续 localized_patience 帧.
//   持续通道: 弱证据计数是一本 "验证收支" —— 每个验证了假设的帧 (弱或强) +1, 没有证据的帧
//            -1 (不为负), 累计到 weak_lock_frames 即锁定.
//   为什么不是 "连续 N 帧弱证据": 舱内约 30% 的帧因 ICP 修正方向不一致被拒, 它们不提供
//   证据但也不是反证; 要求连续 30 帧被验证的概率只有 0.7^30, 实测 36 s 才碰上一次.
//   收支的意思是: 验证率高于一半才攒得起来 (舱内 ~70% -> 约 80 帧), 位姿错 (扫描多半对不上) 则攒不起来.
enum class AcqEvidence { kNone, kWeak, kStrong };

inline AcqEvidence classifyAcquisitionFrame(bool seed_failed, bool converged, bool accepted,
                                            double fitness, double fitness_all,
                                            double relocation_fitness,
                                            bool abs_strong = false) {
    // 绝对强锚 (2026-12-05): 本帧位姿由各方向都可信的绝对观测支撑, 与 3D 匹配的结果无关.
    // 轿厢里 3D 雷达对底图 fitness ~0.13, 匹配本身给不出证据; 2D 激光 AMCL 的位姿却是准的.
    if (abs_strong) return AcqEvidence::kStrong;
    if (seed_failed || !converged || !accepted) return AcqEvidence::kNone;
    if (fitness >= relocation_fitness) return AcqEvidence::kStrong;
    if (fitness_all >= relocation_fitness) return AcqEvidence::kWeak;
    return AcqEvidence::kNone;
}

/// 绝对观测能否单独支撑本帧位姿 ("绝对强锚"): 平面内所有平移方向与航向的不确定度都在门限内.
///   planar_sigma_max: 平面内平移协方差的最大特征值开方 (最大方向的 sigma)
///   yaw_sigma:        航向 sigma
///   strong_sigma / strong_yaw_sigma: 门限 (m / rad); 任一 <= 0 = 关闭绝对强锚.
/// 走廊里沿廊方向 sigma 大、航向多峰时圆方差大 —— 都不是强锚, 不能拿不可信的方向当证据.
/// 调用方保证这个观测确实被本帧消费了 (在有效窗内, 航向差在门限内).
inline bool absoluteIsStrongAnchor(double planar_sigma_max, double yaw_sigma,
                                   double strong_sigma, double strong_yaw_sigma) {
    if (!(strong_sigma > 0.0) || !(strong_yaw_sigma > 0.0)) return false;
    return planar_sigma_max <= strong_sigma && yaw_sigma <= strong_yaw_sigma;
}

struct AcquisitionState {
    int strong_streak = 0;   // 连续强证据帧数
    int weak_streak = 0;     // 连续弱证据帧数
};

/// 捕获阶段逐帧更新. 返回 true 表示本帧可以进入 LOCALIZED;
/// locked_weak 为 true 表示是靠弱证据的持续性锁定的 (调用方据此跳过观察期).
/// weak_lock_frames <= 0 关闭弱证据锁定.
inline bool updateAcquisition(AcquisitionState& s, AcqEvidence e, int localized_patience,
                              int weak_lock_frames, bool& locked_weak) {
    locked_weak = false;
    s.strong_streak = (e == AcqEvidence::kStrong) ? s.strong_streak + 1 : 0;
    if (e == AcqEvidence::kNone) {
        s.weak_streak = std::max(0, s.weak_streak - 1);
    } else {
        ++s.weak_streak;   // 强证据当然也验证了假设
    }
    if (s.strong_streak >= std::max(1, localized_patience)) return true;
    if (weak_lock_frames > 0 && s.weak_streak >= weak_lock_frames) {
        locked_weak = true;
        return true;
    }
    return false;
}

}  // namespace rosiwit_slam
