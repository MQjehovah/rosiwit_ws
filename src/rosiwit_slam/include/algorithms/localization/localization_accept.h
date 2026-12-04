// include/algorithms/localization/localization_accept.h
//
// 低分帧的接收仲裁 (从 LocalizationPipeline::acceptMatch 的 mode=1 分支抽出的纯函数, 便于单测).
//
// 背景 (2026-12-04, remap_20261203 轿厢内回放, 逐帧日志): 得分低的帧原来只问一件事 ——
// "ICP 相对预测位姿改善了没有 (残差下降 > margin)". 车稳稳待在原处时预测已经对了, 没什么
// 可改善, 帧反而被拒: 抽样里有一帧修正量已连续 10 帧方向一致、改善 8% 被拒; 还有两帧改善
// 是负的 (ICP 的结果不如预测位姿). 轿厢内 40% 的帧这样被拒, 而这些帧恰恰是位姿正确的
// 最好证据. 健康判定又被内点数 (>=150) 二次否决, 于是位姿稳在 6cm 却判丢.
//
// 三种结论:
//   kUseMatch   ICP 明显更优, 或更优且修正方向多帧一致 —— 采纳匹配位姿 (原有行为).
//   kKeepPrior  ICP 无力再改善 (改善 <= margin, 含负值) —— 预测位姿与 ICP 位姿同样解释这片
//               扫描, 预测位姿本身就是证据: 保留它, 不采纳本帧修正.
//               注意新息门 (Mahalanobis / 新息上限) 已在之前对 ICP 结果做过, 走到这里说明
//               ICP 位姿离预测位姿不远.
//   kReject     其余: 扫描整体对不上地图 (不打折的覆盖率 < min_coverage), 或改善与一致性都不够.
//
// 前提 (2026-12-04): 任何低分接收都要求整帧扫描至少有 min_coverage 被地图解释. 低分帧的
// 匹配与打分都发生在动态滤波之后, 离地图远的点已被删掉; 只看剩下的点等于把反对的证据
// 滤掉了 —— 实测 (切图实验, 种子错 90°) 位姿偏 5 m 时走廊里 89~98% 的帧照样 "被接收",
// 位姿错着也永远不判丢.
//
// 不引入新的调参量: "更优" 沿用 residual_margin, "解释得了" 沿用 min_coverage (与直接采纳
// 匹配是同一条覆盖率线).
#pragma once

namespace rosiwit_slam {

enum class LowScoreVerdict { kUseMatch, kKeepPrior, kReject };

struct LowScoreEvidence {
    double improve = 0.0;       // 残差相对下降 (res_prior - res_icp) / res_prior; <=0 表示预测位姿不比 ICP 差
    int consistent_cnt = 0;     // 修正方向连续一致的帧数
    double coverage = -1.0;     // 不打折的覆盖率 (扫描被地图解释的比例); <0 = 不可用
};

/// 残差改善率. 预测位姿处残差已接近 0 (<=1e-6, 即完全吻合) 时没有可改善的余地: improve = 0.
/// ICP 残差无效 (res_icp < 0) 时返回 false.
inline bool residualImprovement(double res_prior, double res_icp, double& improve) {
    if (res_icp < 0.0) return false;
    if (res_prior <= 1e-6) {
        improve = 0.0;
        return true;
    }
    improve = (res_prior - res_icp) / res_prior;
    return true;
}

/// @param residual_margin   单帧改善门限 (config: accept.residual_margin)
/// @param consistent_frames  多帧一致性所需帧数 (config: accept.consistent_frames)
/// @param min_coverage      覆盖率门限 (config: accept.min_coverage), 对不打折的覆盖率
inline LowScoreVerdict arbitrateLowScore(const LowScoreEvidence& e, double residual_margin,
                                         int consistent_frames, double min_coverage) {
    // 前提: 整帧扫描至少有 min_coverage 被地图解释 (不打折的覆盖率). 低分帧的匹配与打分都发生在
    // 动态滤波之后 —— 离地图远的点已被删掉, 只看剩下的点等于把反对的证据滤掉了: 实测 (切图实验,
    // 种子错 90°) 位姿偏 5 m 时走廊里 89~98% 的帧照样 "被接收", 位姿错着也永远不判丢.
    // 扫描整体对不上地图就没有证据, 不谈改善.
    if (!(e.coverage >= min_coverage)) return LowScoreVerdict::kReject;
    if (e.improve > 3.0 * residual_margin) return LowScoreVerdict::kUseMatch;
    if (e.improve > residual_margin) {
        return (e.consistent_cnt >= consistent_frames) ? LowScoreVerdict::kUseMatch
                                                       : LowScoreVerdict::kReject;
    }
    // ICP 无力再改善 (含 "结果反而更差"): 预测位姿与 ICP 位姿同样解释这片扫描, 而扫描已被
    // 地图解释够多 —— 预测位姿本身就是证据.
    return LowScoreVerdict::kKeepPrior;
}

}  // namespace rosiwit_slam
