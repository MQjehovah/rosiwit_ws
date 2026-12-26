// include/algorithms/localization/maintainer/ray_surface.h
//
// 射线与表面分类（2026-12-26，任务书 4.3 第 2、3 条；持久工作图设计 4.2）。
//
// 回答“这束光和这个代表点是什么关系”：命中（光停在这个面上）、穿透（光从这个点前面干净地
// 过去了）、被遮挡（点在回波后面，这个方向看不见它，不能扣分）、未知（保护带、遮挡边缘、
// 隔着前表面的那一层），或者没有关系。
//
// 只用光束到点的精确距离：沿束投影 s、横距 d、深度差 Δ = range − s。没有采样步进，所以结果
// 不随沿束位置、格界或采样相位变化（W02）。端点附近的命中只给端点所在的那一层表面（W04）。
// 体素遍历、找候选点由调用方负责；这里只做判定。
//
// 只依赖标准库、Eigen 和证据内核的票强度函数。
#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "slam_core/lidar_beams.h"

namespace rosiwit_slam {
namespace ray_surface {

struct Params {
    double sigma_hit = 0.25;      // m：命中证据的距离尺度（原参数）
    double sigma_free = 0.05;     // m：自由证据的距离尺度（原参数）
    double end_guard = 0.30;      // m：回波前后的保护带
    double sigma_perp = 0.0;      // m：横向不确定度；未标定为 0，此时近线条件就是 d < 1.2·sigma_free
    double layer_gap = 0.15;      // m：端点附近深度差超过它算另一层表面（首版暂定 = 体素的一半）
    double occlusion_tol = 0.30;  // m：回波后方多少横距内算被这束光遮挡（首版暂定）
    int gain_ticks = 8;           // 满票的格数
};

enum class Label : uint8_t { None = 0, Hit, Free, Occluded, Unknown };

// 一束光对一个代表点的判定。
struct Relation {
    Label label = Label::None;
    float lateral = 0.f;    // 横距 d（m）
    float along = 0.f;      // 投影 s（m）
    int ticks = 0;          // 命中或穿透的票强度（格，恒为非负）；其余标签为 0
};

struct Stats {
    uint32_t beams = 0, carveable = 0, candidates = 0;
    uint32_t hit = 0, free = 0, occluded = 0, unknown = 0;
};

// 一束光对一组候选代表点的判定（射线与候选在同一坐标系）。返回与 candidates 等长的结果。
// 穿透的票强度恒为正；正负号由按单位聚合的那一步给出。
std::vector<Relation> classifyBeam(const BeamRay& ray,
                                   const std::vector<Eigen::Vector3f>& candidates,
                                   const Params& p, Stats* stats = nullptr);
// 同上，但结果写进调用方的缓冲区（地图更新线程每束光调一次，不在热路径上分配）。
void classifyBeamInto(const BeamRay& ray, const std::vector<Eigen::Vector3f>& candidates, const Params& p,
                      std::vector<Relation>& out, Stats* stats = nullptr);

}  // namespace ray_surface
}  // namespace rosiwit_slam
