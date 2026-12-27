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

#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>

#include "slam_core/verified_area.h"
#include "slam_core/slam_types.h"

namespace rosiwit_slam {
namespace stable_verify {

struct Params {
    double inlier_dist = 0.3;             // 扫描点到稳定点的最大距离（流水线传 matcher.inlier_dist）
    double sensor_range = 30.0;           // 稳定点“可见”：离传感器不超过它
    int    min_effective = 30;            // 有效扫描点下限
    int    min_sectors = 2;               // 法向方位扇区（8 扇区，周期 π）下限：只有一堵平行墙时不够
    double max_normal_resultant = 0.95;   // 有效点法向的合矢量长度 / 总数上限：两面墙夹角不到约 37° 算同一个方向
    double min_span_xy = 2.0;             // 有效稳定点的平面包围盒对角线（m）
    double max_mean_residual = 0.2;       // 有效点的平均最近邻距离（m）
    double margin_offset_deg = 10.0;      // 次峰差：偏航偏移
    double min_margin = 0.10;             // 次峰差下限（绝对覆盖差）
    double min_margin_rel = 0.3;          // 或者相对量：次峰差 >= 0.3 × 覆盖（新结构占了大半、覆盖很低时）：
                                           //   最好的候选位姿至少丢掉三成稳定证据 (走廊沿墙平移只丢几个百分点)
    double min_margin_floor = 0.03;       //   相对量的绝对下限
    int    max_points = 3000;             // 当前位姿评估的扫描点抽样上限
    int    max_offset_points = 400;       // 每个候选位姿评估的扫描点数下限（按覆盖率自适应放大, 上限 max_offset_points_cap）
    int    max_offset_points_cap = 1200;  //   自适应放大的上限 (开销上界: 设备上没量过, 先按这个数)
    int    alias_every = 2;               // 从本帧匹配上的稳定点找重复周期的频率（每几次验证找一次，结果缓存）;
                                         //   必须 <= 新写门授权要求的连续验证帧数, 否则转向后新露出的周期结构来不及进候选
    int    max_alias_points = 300;        // 找周期时抽样的稳定点数
    int    max_alias_offsets = 12;        // 重复周期（别名位姿，含正反两个方向）上限
    int    max_alias_probes = 40;         // 按支持数排序后最多验证多少个候选周期向量
    double alias_min_frac = 0.6;          // 抽样的稳定点里 >= 这个比例在平移后仍落在稳定点上：这个平移就是别名
    /// 所有门限必须有限，距离 / 范围 / 残差 / 抽样数为正，比例在 (0, 1]。
    bool valid() const {
        auto fin = [](double v) { return std::isfinite(v); };
        return fin(inlier_dist) && inlier_dist > 0.0 && fin(sensor_range) && sensor_range > 0.0 &&
               min_effective > 0 && min_sectors > 0 && fin(min_span_xy) && min_span_xy >= 0.0 &&
               fin(max_mean_residual) && max_mean_residual > 0.0 && fin(margin_offset_deg) && margin_offset_deg > 0.0 &&
               fin(min_margin) && min_margin > 0.0 && fin(min_margin_rel) && min_margin_rel > 0.0 &&
               min_margin_rel <= 1.0 && fin(min_margin_floor) && min_margin_floor > 0.0 &&
               fin(max_normal_resultant) && max_normal_resultant > 0.0 && max_normal_resultant <= 1.0 &&
               max_points > 0 && max_offset_points > 0 && max_offset_points_cap >= max_offset_points &&
               alias_every > 0 && max_alias_points > 0 && max_alias_offsets >= 0 && max_alias_probes > 0 &&
               fin(alias_min_frac) && alias_min_frac > 0.0 && alias_min_frac <= 1.0;
    }
};

/// 进入“准备”时冻结的稳定点集（世界系，带法向）。KD 树随点集建一次，之后每帧的验证复用。
struct FrozenStable {
    CloudType::Ptr points;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    /// 来源是学习锚（V <= exit、Confirmed、W >= 锚门：有来源证明，可以授权新写门）；
    /// false = 没有学习锚时退回的 W >= 锚门的底图点（任务书 5.2：缺乏来源证明时禁止据此开新写门）。
    bool from_learning_anchors = false;
    mutable std::shared_ptr<pcl::KdTreeFLANN<PointType>> kd;   // 建索引（index()）是逻辑上只读的
    /// 重复周期的缓存（世界系平移）：verifyStableStructure 每 alias_every 次验证重算一次。
    mutable std::vector<Eigen::Vector2d> alias_xy;
    mutable int verify_count = 0;
    bool empty() const { return !points || points->empty(); }
    size_t size() const { return points ? points->size() : 0; }
    /// 建索引（已有就原样返回）。点集为空时返回空指针。
    const std::shared_ptr<pcl::KdTreeFLANN<PointType>>& index() const;
};

struct Result {
    VerifiedAreaPtr area;
    bool valid = false;              // 输入不足（没有稳定点 / 扫描为空 / 参数非法）时为 false，下面都不看
    int effective = 0;               // 落在稳定点 inlier_dist 内的扫描点数
    int evaluated = 0;               // 参与评估的扫描点数（抽样后）
    int visible = 0;                 // 传感器量程内的稳定点数
    double coverage = 0.0;           // effective / evaluated
    int sectors = 0;                 // 有效点所在稳定点的法向落在几个方位扇区（法向为零的点不算）
    double normal_resultant = 1.0;   // 有效点法向的合矢量长度 / 总数（越接近 1 越像只有一个方向；没有法向时为 1）
    double span_xy = 0.0;            // 有效稳定点的平面包围盒对角线（m）
    double mean_residual = -1.0;     // 有效点的平均最近邻距离（m）
    double margin = -1.0;            // 当前位姿覆盖 − 候选位姿里最好的覆盖（同一个子样本上算）
    double coverage_ref = 0.0;       //   次峰差用的那个子样本上的当前位姿覆盖（与 coverage 抽样数不同时会有小差异）
    int alias_count = 0;             // 本帧用的重复周期（别名位姿）数
    int alt_count = 0;               // 候选位姿总数
    bool constrained = false;        // 有效点、扇区与法向分布、跨度、残差、次峰差全部通过
};

/// 对冻结的稳定点集独立评分。scan_body 是车体系扫描，T 是 world ← body。
Result verifyStableStructure(const FrozenStable& stable, const CloudType& scan_body,
                             const Eigen::Matrix4d& T, const Params& p = Params{});

/// 从一份底图目标里挑稳定点：优先学习锚（anchor == 1，from_learning_anchors = true）；一个都没有时取
/// w >= min_w 的点（from_learning_anchors = false）；只取离 center 不超过 range 的。w / anchor 可空
/// （都空时按 min_w 取不了，返回空集）。
FrozenStable freezeStablePoints(const CloudType::Ptr& target, const std::vector<float>* w,
                                const std::vector<uint8_t>* anchor, float min_w,
                                const Eigen::Vector3d& center, double range);

}  // namespace stable_verify
}  // namespace rosiwit_slam
