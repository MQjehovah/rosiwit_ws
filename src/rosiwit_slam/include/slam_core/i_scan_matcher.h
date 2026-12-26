// include/slam_core/i_scan_matcher.h
#pragma once
#include <string>
#include "slam_core/localization_stage_types.h"
#include "slam_core/i_map_store.h"

namespace rosiwit_slam {

/// 扫描-地图配准器接口.
/// 由 LocalizationFactory 按名创建; 输入已降采样扫描 + 目标局部地图 + 初始猜测,
/// 输出统一口径的 MatchResult (fitness 恒为覆盖率[0,1], 便于跨算法比较).
class IScanMatcher {
public:
    virtual ~IScanMatcher() = default;

    virtual std::string name() const = 0;

    /// 读取配置 (config["localization"]["matcher"]); 默认无操作
    virtual bool init(const std::string& /*config_path*/) { return true; }

    /// 设置目标(局部)地图。目标的全部预处理 (降采样 / 建树 / 配准器要的目标协方差) 在**调用线程**里
    /// 做完, 之后的 match() 不再为目标付费 —— 所以它可以 (也应该) 放到后台线程里调。
    /// (2026-11-27: 之前协方差推迟到第一次 align 才算, 后台建好的目标切换后第一帧要多付 ~200ms。)
    virtual void setTarget(const CloudType::Ptr& target) = 0;

    /// 同 setTarget, 但调用方声明: 这份目标已经按配准器的体素分辨率 (matcher.voxel_resolution) 降采样过
    /// (每个体素至多一个点), 配准器可以省掉自己的降采样。默认忽略声明 (= setTarget)。
    virtual void setTargetVoxelized(const CloudType::Ptr& target) { setTarget(target); }

    /// 带权重的目标: w 与 target **同 index**, 来自地图模型 meta (w 的唯一真源)。
    /// 不支持权重的匹配器默认丢弃 w (w_support 保持 -1 = 未填, 锚定判据跳过)。
    virtual void setTarget(const CloudType::Ptr& target, const std::vector<float>& /*w*/) {
        setTarget(target);
    }
    virtual void setTargetVoxelized(const CloudType::Ptr& target,
                                    const std::vector<float>& w) {
        setTarget(target, w);
    }
    /// 带权重与旁算通道的目标 (2026-12-27, P3): qual 与 target 同 index, 只用来算 q_support / stable_coverage。
    /// 不支持的匹配器丢弃它 (两个诊断量保持 −1)。
    virtual void setTargetVoxelized(const CloudType::Ptr& target, const std::vector<float>& w,
                                    const TargetQual& /*qual*/) {
        setTargetVoxelized(target, w);
    }

    /// 设置统一存储底座 (可选): 支持时匹配器直接从 store 取近邻/统计, 与存储解耦
    virtual void setStore(IMapStore* /*store*/) {}
    virtual bool usesStore() const { return false; }

    /// 以 guess 为初值配准 scan → out
    virtual bool match(const CloudType::Ptr& scan,
                       const PoseStamped& guess,
                       MatchResult& out) = 0;

    /// 在给定位姿下评估点到面平均残差(m); 不适用返回 -1 (供 s2m 残差接受判据)
    virtual double evaluateResidual(const CloudType::Ptr& /*scan*/,
                                    const PoseStamped& /*pose*/) { return -1.0; }

    /// 在给定位姿下评估与 match() 同口径的覆盖率/得分; 不适用返回 -1.
    /// 用于后台纯底图探测: 在跑 GICP 前先算当前位姿在纯底图上的基线分 (base_before),
    /// 与优化后的 base_after 比较, 避免把自证的高 fitness 当成底图支撑.
    virtual double evaluatePoseCoverage(const CloudType::Ptr& /*scan*/,
                                        const PoseStamped& /*pose*/) { return -1.0; }

    /// 直接注入配置 (离线评估/测试用), 默认无操作
    virtual void configure(const ScanMatcherConfig& /*cfg*/) {}
};

} // namespace rosiwit_slam
