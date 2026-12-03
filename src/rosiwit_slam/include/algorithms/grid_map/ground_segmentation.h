// include/algorithms/grid_map/ground_segmentation.h
#pragma once
#include <limits>
#include <string>
#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Eigen>
#include "slam_core/i_grid_map_generator.h"
#include "slam_core/slam_types.h"

namespace rosiwit_slam {

/// 地面模型: 平面 n·p + d = 0 (n 指向地面上方). height() 返回点到地面的有符号高度.
struct GroundModel {
    Eigen::Vector3f n = Eigen::Vector3f::UnitZ();
    float d = 0.0f;
    bool valid = false;

    float height(const PointType& p) const {
        return n.x() * p.x + n.y() * p.y + n.z() * p.z + d;
    }
    float height(double x, double y, double z) const {
        return n.x() * static_cast<float>(x) + n.y() * static_cast<float>(y) +
               n.z() * static_cast<float>(z) + d;
    }
};

/// 估计地面: ground_z 非 NaN 时直接采用; 否则按 ground_method:
///   ransac     -> PCL 平面拟合(要求法向近竖直, 否则回退 percentile)
///   percentile -> z 低分位数(2%)
GroundModel fitGround(const CloudType::Ptr& cloud, const GridMapConfig& cfg);

/// 地面估计的物理约束: 地面机器人的"传感器离地高度"基本恒定。
/// 电梯/悬空等场景雷达看不到地板, "2% 分位 + 薄层 RANSAC" 会把地面抬高 0.5m 以上,
/// 个别帧还会拟合成斜面 (实测 remap_20261202 电梯内 h 0.94 -> 0.2/2.1),
/// 叠加 grid.max_height(2.0) 后舱顶落入障碍带, 整个轿厢被投影成实心占用、无法定位。
/// 做法是**局部因果**跟踪 (不用全图统计): 只接受与最近可信帧相差 <= tol 的地面估计,
/// 否则沿用最近可信的"传感器离地高度"并按当前位姿 z 传播, 跨楼层/坡道自动跟随。
inline void rejectGroundOutliersBySensorHeight(std::vector<GroundModel>& grounds,
                                              const std::vector<Eigen::Vector3d>& origins,
                                              double tol = 0.35) {
    const size_t n = std::min(grounds.size(), origins.size());
    if (n == 0) return;

    // 起始参考只取**开头**最多 10 个有效帧 (局部初始值, 不是全图中位数),
    // 之后逐帧因果更新; 建图从车外/起点开始, 起始帧能看到地板。
    std::vector<float> init_hs;
    for (size_t i = 0; i < n && init_hs.size() < 10; ++i) {
        if (!grounds[i].valid) continue;
        init_hs.push_back(grounds[i].height(origins[i].x(), origins[i].y(), origins[i].z()));
    }
    if (init_hs.empty()) return;
    std::sort(init_hs.begin(), init_hs.end());
    float h_ref = init_hs[init_hs.size() / 2];

    for (size_t i = 0; i < n; ++i) {
        if (!grounds[i].valid) continue;
        const float h = grounds[i].height(origins[i].x(), origins[i].y(), origins[i].z());
        if (std::fabs(h - h_ref) <= static_cast<float>(tol)) {
            // 慢跟踪: 只跟随真实的缓慢变化 (载重/悬架), 不被单帧跳变带走
            h_ref += 0.05f * (h - h_ref);
        } else {
            grounds[i].n = Eigen::Vector3f::UnitZ();
            grounds[i].d = h_ref - static_cast<float>(origins[i].z());
        }
    }
}

/// 仅用 z 集合的分位数地面 (percentile 方法/兜底)
GroundModel fitGroundPercentile(const std::vector<double>& zs, const GridMapConfig& cfg);

} // namespace rosiwit_slam
