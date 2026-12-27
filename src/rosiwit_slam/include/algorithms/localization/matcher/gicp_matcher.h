// include/algorithms/localization/matcher/gicp_matcher.h
#pragma once
#include <pcl/registration/registration.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <memory>
#include "slam_core/i_scan_matcher.h"
#include "slam_core/lidar_beams.h"
#include "slam_core/i_map_maintainer.h"

namespace fast_gicp {
template <typename PointSource, typename PointTarget> class LsqRegistration;
}

namespace rosiwit_slam {

/// GICP 类配准器: 求解引擎可替换 (PCL GICP / fast_gicp::FastGICP ...), 前后处理与
/// 评分 (覆盖率/内点/残差/可观测性) 完全共用 —— 引擎只决定"怎么解", 不改变
/// fitness 的口径, 便于各实现 A/B。
class GicpMatcher : public IScanMatcher {
public:
    explicit GicpMatcher(std::unique_ptr<pcl::Registration<PointType, PointType>> engine,
                         std::string name = "gicp")
        : m_name(std::move(name)), m_gicp(std::move(engine)) {}
    std::string name() const override { return m_name; }
    void configure(const ScanMatcherConfig& cfg) override;
    void setTarget(const CloudType::Ptr& target) override;
    // Refresh on every tracking frame. The independent score tree stays unmasked.
    size_t setFrameVisibility(const BeamRays* world,
        const std::shared_ptr<const IMapMaintainer::DeadSet>& excluded, double voxel);
    void setTargetVoxelized(const CloudType::Ptr& target) override;
    /// 带权重的目标 (w 与 target 同 index; w 的唯一真源是 MapModel::meta)。
    /// 只有"目标已按同一体素降采样"时才收 —— 否则降采样会打乱下标, 权重宁可不填。
    void setTarget(const CloudType::Ptr& target, const std::vector<float>& w) override;
    void setTargetVoxelized(const CloudType::Ptr& target,
                            const std::vector<float>& w) override;
    /// 带旁算通道 (2026-12-27, P3): q 与 anchor 和 target 同 index, 只算 q_support / stable_coverage。
    void setTargetVoxelized(const CloudType::Ptr& target, const std::vector<float>& w,
                            const TargetQual& qual) override;

    // 目标协方差复用缓存 (进程内, 按点位置; 见 ScanMatcherConfig::target_cov_reuse)
    static void setTargetCovReuseEnabled(bool on);
    static void clearTargetCovarianceCache();      // 换图必须调: 位置相同不代表几何相同
    static void targetCovReuseStats(size_t& hits, size_t& miss, size_t& redo, size_t& entries);
    bool match(const CloudType::Ptr& scan, const PoseStamped& guess,
               MatchResult& out) override;
    double evaluateResidual(const CloudType::Ptr& scan, const PoseStamped& pose) override;
    double evaluatePoseCoverage(const CloudType::Ptr& scan, const PoseStamped& pose) override;

protected:
    void setTargetImpl(const CloudType::Ptr& target, bool voxelized,
                       const std::vector<float>* w = nullptr, const TargetQual* qual = nullptr);
    /// 求解核心: 从 guess_T 出发把 src 对齐到 m_target。返回 false = 未收敛/失败。
    /// GicpMatcher 用 GICP 引擎; LioMatcher 覆写为 iEKF 点到面。评分在 match() 中共用。
    virtual bool align(const CloudType::Ptr& src, const Eigen::Matrix4d& guess_T,
                       Eigen::Matrix4d& T_out, int& iterations);

    std::string m_name;
    ScanMatcherConfig m_cfg;
    CloudType::Ptr m_target;
    /// 与 m_target 同 index 的权重 (空 = 未提供; 此时 w_support 保持 -1)
    std::vector<float> m_target_w;
    /// 与 m_target 同 index 的旁算通道 (空 = 未提供; q_support / stable_coverage 保持 -1)
    TargetQual m_target_qual;
    pcl::KdTreeFLANN<PointType> m_kdtree;
    std::unique_ptr<pcl::Registration<PointType, PointType>> m_gicp;
    // 引擎是 fast_gicp 系 (FastGICP / FastVGICP, 都派生自 LsqRegistration) 时指向它, 否则为空:
    // 用来取实际迭代次数 (performedIterations)。
    fast_gicp::LsqRegistration<PointType, PointType>* m_gicp_lsq = nullptr;
};

} // namespace rosiwit_slam
