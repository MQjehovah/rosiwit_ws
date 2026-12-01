// include/algorithms/grid_map/realtime_grid_accumulator.h
// 增量 2D 占据栅格 (2026-12-01)
//
// 为什么: 原来的实时 /map 每个周期都用 `generateGridMap()` 从**整幅点云**重推
// (O(全部点) + RANSAC 地面 + 形态学 + 连通域去噪)。拓展建图时画布能到 5000x10800
// = 5400 万格, 跑一次要好几秒还占住 core 锁, 于是当时把预览硬砍到 0.4 m —— 肉眼没法看。
//
// 这里改成"栅格也是被维护的模型" (和点云一样增量更新):
//   addCloud(): 每来一帧/一个关键帧, 只把**本帧的点**盖进它覆盖到的格子  -> O(帧点数)
//   build():    发布时只做 O(格子数) 的拷贝                                  -> 几毫秒
// 于是 0.05 m 全分辨率也能实时出图, 与画布大小无关。
//
// 语义: 只在"障碍高度带"内计数 (地面以上 min_height ~ max_height), 命中数 >= min_hits
// 判占据; 其余格保持 unknown。不做 free-space 射线投射 (导航侧有自己一套), 这里只负责
// 让"人看到的 /map" 又细又快。
#pragma once
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <vector>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

class RealtimeGridAccumulator {
public:
    struct Config {
        double resolution = 0.05;   // 输出分辨率 (m)
        double min_height = 0.1;    // 障碍带下沿 (地图系 z, m)
        double max_height = 2.0;    // 障碍带上沿
        int    min_hits = 2;        // 命中 >= 该值判占据
        double voxel = 0.1;         // 喂入前的去重体素 (省 CPU, 不改变栅格语义)
    };

    void configure(const Config& c);
    /// 坐标系: 喂进来的云会先乘这个变换 (恒等 = 已是地图系)。
    /// 拓展建图时 = App 给的 initial_pose (会话系 -> 旧图系)。
    void setTransform(const Eigen::Matrix4f& T);
    void reset();
    bool empty() const;
    size_t cellCount() const;

    /// 逐点累加 (世界系或会话系 + setTransform)。内部按 resolution 定位格子。
    void addCloud(const CloudType& cloud);
    void addCloudPtr(const CloudType::Ptr& cloud) { if (cloud) addCloud(*cloud); }

    /// 生成 GridInfo (100 = 占据, 40 = 软占据, -1 = 未知)。O(格子数)。
    bool build(GridInfo& out) const;

private:
    struct Cell {
        uint16_t hits = 0;
        uint8_t  state = 0;   // 0 = 未判, 1 = 占据
        bool     used = false;
    };
    static int64_t keyOf(int32_t ix, int32_t iy);

    mutable std::mutex m_mu;
    Config m_cfg;
    Eigen::Matrix4f m_T = Eigen::Matrix4f::Identity();
    std::unordered_map<int64_t, Cell> m_cells;
    int32_t m_minx = 0, m_miny = 0, m_maxx = 0, m_maxy = 0;
    bool m_have_bbox = false;
    size_t m_total_hits = 0;
    size_t m_dropped = 0;      // 高度带外的点 (诊断)
};

}  // namespace rosiwit_slam
