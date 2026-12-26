// include/slam_core/lidar_beams.h
//
// 光束表（2026-12-26，任务书 4.3 第 1 条；设计决议 5.8）。
//
// 写图需要真实的射线：光心和这束光的最近可靠回波。核心拿到的点云是接口层抽稀、过滤之后的，
// 从它反推不出未被遮挡的光路。所以接口层在抽稀和各类过滤之前，从整帧点里取每束光的最近回波，
// 做成一张紧凑的表随 LidarFrame 传进来，只给写图用；跟踪照旧用抽稀后的点云。
//
// 一束光要能出自由证据（雕刻），必须同时满足：消息里有线号（能证明这是首回波）、有采样时间
// （光心能去畸变）、最近回波没有被量程或自车过滤删掉（不让后面的远点顶替成首回波）。
// 其余的束仍可用于命中和遮挡判定。
//
// 这里只依赖标准库和 Eigen：不依赖 PCL、ROS、配置结构、线程和流水线。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace rosiwit_slam {

constexpr uint16_t kNoRing = 0xFFFF;   // 消息里没有线号

// 接口层在抽稀、过滤之前从整帧里取出的点。
struct RawPoint {
    float x = 0, y = 0, z = 0;    // 雷达系
    float t_ms = NAN;             // 采样时刻（ms，相对帧首）；未知为 NaN
    uint16_t ring = kNoRing;      // 线号；消息没有线号为 kNoRing
};

enum BeamFlag : uint8_t {
    kBeamValid    = 0x01,   // 有最近回波，可用于命中与遮挡判定
    kBeamCarve    = 0x02,   // 最近回波可靠（有线号、有采样时间、未被过滤）：可出自由证据。只与 kBeamValid 同时出现
    kBeamFiltered = 0x04,   // 最近回波被量程或自车过滤删掉：这束光什么都不提供
    kBeamNoRing   = 0x08,   // 原因：没有线号
    kBeamNoTime   = 0x10,   // 原因：没有采样时间
};

inline bool beamHasEndpoint(uint8_t flags) { return (flags & kBeamValid) != 0; }
inline bool beamCanCarve(uint8_t flags) { return (flags & kBeamCarve) != 0; }

// 每束光的最近回波（雷达系，采样时刻）。
struct Beam {
    float x = 0, y = 0, z = 0;
    float t_ms = NAN;
    uint16_t ring = kNoRing;
    uint8_t flags = 0;
};

struct BeamTable {
    std::vector<Beam> beams;     // 每束一行
    uint32_t raw_points = 0;     // 传入的点数
    uint32_t carveable = 0;      // beamCanCarve 的束数
};

// 建表。removed_by_filter：这个点是否会被接口层的量程或自车过滤删掉（不包含抽稀）。
BeamTable buildBeamTable(const RawPoint* pts, size_t n,
                         const std::function<bool(const RawPoint&)>& removed_by_filter);

// 一束光在帧末车体系里的射线。
struct BeamRay {
    Eigen::Vector3f origin = Eigen::Vector3f::Zero();   // 光心
    Eigen::Vector3f dir = Eigen::Vector3f::UnitX();     // 单位方向
    float range = 0.f;                                  // 光心到回波的距离
    uint8_t flags = 0;
};

struct BeamRays {
    std::vector<BeamRay> rays;
    uint32_t carveable = 0;
};

// at(alpha) 给出采样时刻 alpha ∈ [0,1] 处“雷达系（该时刻）→ 帧末车体系”的变换，与去畸变用同一套插值。
// 没有采样时间的束按 alpha = 1 处理。光心 = 同一个变换作用在 (0,0,0) 上；端点与扫描点走同一条路。
using BeamPoseAt = std::function<Eigen::Isometry3d(double alpha)>;
BeamRays transformBeams(const BeamTable& table, double span_ms, const BeamPoseAt& at);

// 车体系 → 世界系：光心和平移一起走，方向跟着转，距离不变。
BeamRays toWorld(const BeamRays& rays, const Eigen::Matrix3d& rot, const Eigen::Vector3d& trans);

}  // namespace rosiwit_slam
