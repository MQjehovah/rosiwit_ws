// include/algorithms/localization/landmark/landmark_axis_tracker.h
#pragma once

#include <Eigen/Eigen>

#include "algorithms/localization/landmark/longitudinal_signature.h"
#include "slam_core/localization_stage_types.h"

namespace rosiwit_slam {

struct LandmarkAxisConfig {
    bool   enabled = false;
    bool   shadow = true;            // 只统计不应用
    double gain = 0.35;              // 每帧只走观测误差的一部分 (连续跟踪)
    double max_step_m = 0.15;        // 单帧沿轴修正上限 (m)
    double max_offset_m = 2.5;       // 观测偏移超过此值不采用 (那是重定位的活)
    double sigma_scale = 1.0;        // 不确定度缩放 (>1 更保守)
    LongitudinalSignatureConfig signature;
};

struct AxisObservation {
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

private:
    LandmarkAxisConfig m_cfg;
};

}  // namespace rosiwit_slam
