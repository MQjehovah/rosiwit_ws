// include/algorithms/localization/local_map/stable_structure_verifier.h
//
// 独立稳定结构验证（任务书 5.2；桥接设计第 2 节；2026-12-27，P4）。
//
// 机器人驶入堆货或布局变化区时，联合匹配（工作图 ∪ 子图）的分数是自证的：子图给自己高分不能证明全局位置
// 对。这里对“进入变化区前冻结的稳定点集”单独评分——用当前扫描去对这份点集，报告有效点数、可见覆盖、
// 法向分布、跨度、次峰差和残差；只有一堵平行墙、重复货架多解或没有独立约束时判不通过。
//
// 只统计扫描点，不统计“已命中的地图点”：总分 0.4 不能推断地图变化恰为 60%，被货物挡住的墙算未知，不算反证。
// 只依赖 PCL、Eigen；不依赖流水线状态、维护器内部、配置解析。
#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {
namespace stable_verify {

struct Params {
    double inlier_dist = 0.3;        // 扫描点到稳定点的最大距离（流水线传 matcher.inlier_dist）
    double sensor_range = 30.0;      // 稳定点“可见”：离传感器不超过它
    int    min_effective = 30;       // 有效扫描点下限
    int    min_sectors = 2;          // 法向方位扇区（8 扇区）下限：只有一堵平行墙时不够
    double min_span_xy = 2.0;        // 有效稳定点的平面包围盒对角线（m）
    double max_mean_residual = 0.2;  // 有效点的平均最近邻距离（m）
    double margin_offset_m = 1.0;    // 次峰差：在这些偏移位姿上也算覆盖
    double margin_offset_deg = 10.0;
    double min_margin = 0.10;        // 当前位姿的覆盖至少比最好的偏移位姿高这么多
    int    max_points = 3000;        // 扫描点抽样上限
};

/// 进入“准备”时冻结的稳定点集（世界系，带法向）。KD 树随点集建一次，之后每帧的验证复用。
struct FrozenStable {
    CloudType::Ptr points;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    mutable std::shared_ptr<pcl::KdTreeFLANN<PointType>> kd;   // 建索引 (index()) 是逻辑上只读的
    bool empty() const { return !points || points->empty(); }
    size_t size() const { return points ? points->size() : 0; }
    /// 建索引（已有就原样返回）。点集为空时返回空指针。
    const std::shared_ptr<pcl::KdTreeFLANN<PointType>>& index() const;
};

struct Result {
    bool valid = false;              // 输入不足（没有稳定点 / 扫描为空）时为 false，下面都不看
    int effective = 0;               // 落在稳定点 inlier_dist 内的扫描点数
    int evaluated = 0;               // 参与评估的扫描点数（抽样后）
    int visible = 0;                 // 传感器量程内的稳定点数
    double coverage = 0.0;           // effective / evaluated
    int sectors = 0;                 // 有效点所在稳定点的法向落在几个方位扇区（法向为零的点不算）
    double span_xy = 0.0;            // 有效稳定点的平面包围盒对角线（m）
    double mean_residual = -1.0;     // 有效点的平均最近邻距离（m）
    double margin = -1.0;            // 当前位姿覆盖 − 偏移位姿里最好的覆盖
    bool constrained = false;        // 有效点、扇区、跨度、残差、次峰差全部通过
};

/// 对冻结的稳定点集独立评分。scan_body 是车体系扫描，T 是 world ← body。
Result verifyStableStructure(const FrozenStable& stable, const CloudType& scan_body,
                             const Eigen::Matrix4d& T, const Params& p = Params{});

/// 从一份底图目标里挑稳定点：优先学习锚（anchor == 1）；一个都没有时取 w >= min_w 的点；只取离 center
/// 不超过 range 的。w / anchor 可空（都空时按 min_w 取不了，返回空集）。
FrozenStable freezeStablePoints(const CloudType::Ptr& target, const std::vector<float>* w,
                                const std::vector<uint8_t>* anchor, float min_w,
                                const Eigen::Vector3d& center, double range);

}  // namespace stable_verify
}  // namespace rosiwit_slam
