// include/algorithms/localization/landmark/landmark_axis_tracker.h
#pragma once

#include <Eigen/Eigen>

#include <algorithm>
#include <cmath>
#include <string>

#include "algorithms/localization/landmark/intensity_landmark_map.h"
#include "algorithms/localization/landmark/longitudinal_signature.h"
#include "slam_core/localization_stage_types.h"

namespace rosiwit_slam {

struct LandmarkAxisConfig {
    bool   enabled = false;
    bool   shadow = true;            // 只统计不应用
    double gain = 0.35;              // 每帧只走观测误差的一部分 (连续跟踪)
    double max_step_m = 0.15;        // 单帧沿轴修正上限 (m)
    double max_offset_m = 2.5;       // 最终安全门: 观测偏移超过此值不采用 (不限制关联搜索窗)
    double sigma_scale = 1.0;        // 不确定度缩放 (>1 更保守)
    int    min_input_points = 5;     // 输入点下限 (强度 landmark 点数少: 3D/2D 高强回波)
    int    min_sig_points = 5;       // 窗口内有效点下限
    // 2026-12-21: 不标定强度 landmark 自学习 (不依赖底图反射率)
    bool   use_intensity_landmarks = true;
    // 2D/3D 反光贴输入开关与强度阈值 (都可按现场单独配置)
    bool   use_scan2d = true;               // ROS1 透传的 2D /scan 高强回波
    double scan2d_intensity_min = 200.0;    // 2D 反光贴阈值 (现场饱和 1000, 普通面 ~150)
    bool   use_scan3d = true;               // 3D 扫描高强回波
    double scan3d_intensity_min = 200.0;    // 3D 高强阈值 (普通面 <=135, 150~163 非反光贴, 反光贴 254)
    double learn_min_fitness = 0.70;        // 只在这以上且 accepted 时把高强点写入 landmark map
    double learn_voxel_m = 0.35;            // 2D 反光贴聚类合并半径 (同一贴多帧/多束)
    int    learn_min_hits = 3;              // 至少被独立帧观测多少次才算确认 landmark
    double learn_conflict_m = 0.30;         // 现有地图观测与位姿冲突超过此值时不继续学习
    double learn_max_axis_sigma_m = 0.35;   // 纵轴位姿不确定度超过此值时不把观测写入地图（防把漂移烙进地图）
    int    max_landmark_points = 20000;
    int    min_landmark_points = 8;         // landmark map 至少这么多点才开始匹配
    // 时序一致性: 连续 confirm_frames 帧观测偏移一致才应用, 防止单帧歧义导致来回跳.
    int    confirm_frames = 2;
    double confirm_timeout_s = 0.8;
    double confirm_consistency_m = 0.25;
    // 稀疏 landmark 沿弱轴联合配准: 在 ±search_radius_m 的搜索窗内, 每个当前
    // landmark 簇对横向容差内的候选沿轴偏移投票 (map landmark 一对一), 取票数最多
    // 且领先次峰 >= joint_min_margin 的偏移作为沿轴观测.
    int    min_match_landmarks = 2;         // 接受偏移所需的最少一致簇数
    double match_lateral_tol_m = 0.5;       // 垂直于弱轴的横向容差 (同一面墙/位置)
    double match_cluster_m = 0.25;          // 当前帧 landmark 点聚类半径 (m)
    double match_inlier_m = 0.30;           // 主峰/次峰分离判据 (m)
    // 联合投票: 每个簇对候选偏移投票, 取票数最多且领先次峰 >= joint_min_margin 的偏移.
    double joint_vote_tol_m = 0.10;         // 投票容差 (m)
    int    joint_min_margin = 1;            // 最高票 - 次高票 (主峰与次峰分离 > match_inlier_m)
    bool relative_enabled = true;       // 短时相对运动，不建绝对锚
    bool slip_guard = true;             // 仅连续打滑证据允许降低轮速权重
    bool joint_geometry = true;         // 与几何指纹交叉消歧
    double height_tol_m = .30;
    double view_baseline_m = .20;
    double relative_window_s = .40;
    double slip_threshold_m = .07;
    double min_wall_span_m = 1.5;
    bool multiscale_slip = true;
    double evidence_memory_s = 1.2;
    LongitudinalSignatureConfig signature;
};

/// 学习位姿的纵向置信门:
/// - 非弱轴走廊（3D 几何可观测）直接可信;
/// - 走廊弱轴下需要独立纵向锚: 2D 绝对弱轴已注入 / landmark 时序匹配已确认 /
///   当前匹配器给出的弱轴位置 sigma 足够小.
inline bool landmarkLearningPoseConfident(bool weak_corridor, bool abs_anchor,
                                          bool landmark_anchor, double axis_sigma_m,
                                          double max_axis_sigma_m) {
    if (!weak_corridor) return true;
    if (abs_anchor || landmark_anchor) return true;
    return axis_sigma_m >= 0.0 && max_axis_sigma_m > 0.0 &&
           axis_sigma_m <= max_axis_sigma_m;
}

/// 自学习写入门: 与已有地图冲突/歧义/超安全门偏移时禁止把当前帧并入地图,
/// 防止位姿漂移时把新锚点学在漂移后的位置, 形成正反馈漂移.
inline bool landmarkLearningGate(bool pose_along_confident, bool landmark_attempted,
                                 bool landmark_raw_valid, double landmark_offset,
                                 double learn_conflict_m, const char* invalid_reason) {
    if (!pose_along_confident) return false;
    if (!landmark_attempted) return true;
    if (landmark_raw_valid) {
        return std::fabs(landmark_offset) <= learn_conflict_m;
    }
    // few_matches = 当前帧证据不足而非与地图冲突; 允许学习, 否则稀疏区地图长不出来.
    // no_unique_match / offset 已明确冲突/歧义, 禁止写入.
    const std::string r = invalid_reason ? invalid_reason : "";
    return r != "no_unique_match" && r != "offset";
}

struct ReflectorPeak {
    double offset, spread, first_s;
    int votes;
};

struct AxisObservation {
    // Retain tied hypotheses for sequence and geometry checks, never apply a tie directly.
    std::vector<ReflectorPeak> peaks;
    bool   valid = false;
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    double offset = 0.0;             // 沿轴修正量 (m)
    double sigma = 0.0;              // 沿轴不确定度 (m)
    double score = 0.0;
    double second = -1.0;
    double overlap = 0.0;
    // 诊断 (无效时也有值): 便于现场判断卡在哪一道门
    int    map_points = 0;           // 窗口内目标点数
    int    scan_points = 0;          // 窗口内扫描点数
    const char* reason = "";         // 无效原因: no_input|axis|few_points|sig_points|correlate
};

/// 沿弱轴的 1D 观测器: 扫描(体体系) + 当前位姿 + 目标(世界系) -> 沿轴修正量。
/// 无状态、纯内存; 不修改位姿、不 reset 任何东西, 由调用方按 gain 软应用。
class LandmarkAxisTracker {
public:
    explicit LandmarkAxisTracker(const LandmarkAxisConfig& cfg) : m_cfg(cfg) {}

    AxisObservation observe(const CloudType::Ptr& scan_body,
                            const PoseStamped& pose,
                            const CloudType::Ptr& map_world,
                            const Eigen::Vector3d& axis) const;

    /// 稀疏强度 landmark 沿弱轴关联 (2D/3D 高强回波点对):
    /// body_pts 为体质系高强点, map_pts 为 map 系自学习 landmark, 返回沿轴修正量。
    AxisObservation observeSparse(const std::vector<IntensityLandmarkPoint>& body_pts,
                                  const PoseStamped& pose,
                                  const std::vector<IntensityLandmarkPoint>& map_pts,
                                  const Eigen::Vector3d& axis_in) const;

private:
    LandmarkAxisConfig m_cfg;
};

/// 自学习 landmark 沿轴观测的时序一致性确认:
/// 连续 confirm_frames 帧偏移符号/幅值一致才放行; 翻转/大幅跳变/超时都重新计数。
class LandmarkOffsetConsistency {
public:
    void reset() {
        m_valid = false;
        m_streak = 0;
        m_t = 0.0;
        m_prev = 0.0;
    }

    bool update(double t, double offset, double /*sigma*/,
                const LandmarkAxisConfig& cfg, int* streak_out = nullptr) {
        if (streak_out) *streak_out = 0;
        if (!std::isfinite(t) || !std::isfinite(offset)) {
            reset();
            return false;
        }
        const int need = std::max(1, cfg.confirm_frames);
        const double tol = std::max(0.01, cfg.confirm_consistency_m);
        const double timeout = std::max(0.05, cfg.confirm_timeout_s);
        bool consistent = false;
        if (m_valid && t > m_t && (t - m_t) <= timeout) {
            if (std::fabs(offset - m_prev) <= tol) consistent = true;
        }
        m_streak = consistent ? (m_streak + 1) : 1;
        m_valid = true;
        m_t = t;
        m_prev = offset;
        if (streak_out) *streak_out = m_streak;
        return m_streak >= need;
    }

private:
    bool m_valid = false;
    int m_streak = 0;
    double m_t = 0.0;
    double m_prev = 0.0;
};

}  // namespace rosiwit_slam
