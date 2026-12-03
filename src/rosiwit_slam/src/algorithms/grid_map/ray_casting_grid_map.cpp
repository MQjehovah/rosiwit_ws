// src/algorithms/grid_map/ray_casting_grid_map.cpp
#include "algorithms/grid_map/ray_casting_grid_map.h"
#include "algorithms/grid_map/grid_map_utils.h"
#include "algorithms/grid_map/ground_segmentation.h"
#include <cmath>
#include <cstdint>
#include <limits>
#include <algorithm>
#include <iostream>
#include <pcl/filters/voxel_grid.h>

namespace rosiwit_slam {

namespace {

inline int cellIndex(int col, int row, int width) { return row * width + col; }

// Bresenham 2D: 把 (c0,r0)->(c1,r1) 途经格标记为 free(0).
// 动态障碍擦除: 已占据格按**观测帧**累计 miss (同一帧多条射线只算一次),
// 只有 miss 显著多于 hit 才清除, 避免静态墙被偶尔擦边的射线删掉.
//   清除条件: miss >= min_misses 且 miss > 2*hit + 2
//   (h hit 次确认的墙需要 2h+3 帧自由观测才会消失; 人/货只有几帧 hit, 很快清掉)
// 端点(c1,r1)不做 miss 计数 —— 那是命中点/墙, 不能被自己的射线清掉; 但端点
// 本身是**被观测到的格**, 若非占据仍标 free (地面点/非障碍高度带的点必须标
// free, 否则又生 unknown 噪点).
void traceFree(std::vector<int8_t>& data,
               std::vector<uint16_t>& misses, std::vector<uint16_t>& hits,
               std::vector<int32_t>& miss_stamp, std::vector<int32_t>& hit_stamp,
               int min_misses, int32_t obs_idx,
               int w, int h, int c0, int r0, int c1, int r1,
               int& cleared_cells) {
    int dx = std::abs(c1 - c0);
    int dy = -std::abs(r1 - r0);
    int sx = c0 < c1 ? 1 : -1;
    int sy = r0 < r1 ? 1 : -1;
    int err = dx + dy;
    while (true) {
        const bool at_end = (c0 == c1 && r0 == r1);
        if (c0 >= 0 && c0 < w && r0 >= 0 && r0 < h) {
            const int idx = r0 * w + c0;
            if (at_end) {
                if (data[idx] != 100) data[idx] = 0;   // 观测到但非障碍: free
            } else if (data[idx] == 100) {
                if (miss_stamp[idx] != obs_idx) {
                    miss_stamp[idx] = obs_idx;
                    ++misses[idx];
                }
                if (misses[idx] >= min_misses &&
                    static_cast<int>(misses[idx]) >
                        static_cast<int>(hits[idx]) * 2 + 2) {
                    data[idx] = 0;    // 连续多帧自由观测 -> 清除鬼影
                    misses[idx] = 0;
                    hits[idx] = 0;
                    ++cleared_cells;
                }
            } else {
                data[idx] = 0;
            }
        }
        if (at_end) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; c0 += sx; }
        if (e2 <= dx) { err += dx; r0 += sy; }
    }
}

// 2026-12-03: 从 origin 到 (c1,r1) 的 2D 射线, 是否经过本帧已命中格 (不含起点/终点).
// 用于截断不锈钢/玻璃墙后的多径鬼影: 它的射线一定先穿过更近的真实墙面.
bool rayBlockedByFrame(const std::vector<uint8_t>& fh, int w, int h,
                       int c0, int r0, int c1, int r1) {
    int dx = std::abs(c1 - c0);
    int dy = -std::abs(r1 - r0);
    int sx = (c0 < c1) ? 1 : -1;
    int sy = (r0 < r1) ? 1 : -1;
    int err = dx + dy;
    while (c0 != c1 || r0 != r1) {
        const int e2 = 2 * err;
        if (e2 >= dy) { err += dy; c0 += sx; }
        if (e2 <= dx) { err += dx; r0 += sy; }
        if (c0 == c1 && r0 == r1) break;   // 终点不算遮挡
        if (c0 >= 0 && c0 < w && r0 >= 0 && r0 < h && fh[r0 * w + c0]) return true;
    }
    return false;
}

} // namespace

bool RayCastingGridMap::build(const CloudType::Ptr& cloud,
                              const Eigen::Vector3d& origin,
                              const GridMapConfig& cfg,
                              GridInfo& out) {
    std::vector<Observation> obs;
    Observation o;
    o.origin = origin;
    o.cloud = cloud;
    obs.push_back(o);
    return buildFromObservations(obs, origin, cfg, out);
}

bool RayCastingGridMap::buildFromObservations(const std::vector<Observation>& obs,
                                              const Eigen::Vector3d& /*origin*/,
                                              const GridMapConfig& cfg,
                                              GridInfo& out) {
    // 1. 收集有效点并统计包围盒(含所有观测原点, 保证原点格在地图内)
    //    XY 用分位数稳健包围盒, 避免个别远端噪点把地图量程拉大.
    CloudType all;
    std::vector<double> xs, ys;
    double min_z = std::numeric_limits<double>::max();
    double max_z = std::numeric_limits<double>::lowest();
    for (const auto& o : obs) {
        if (!o.cloud) continue;
        for (const auto& p : o.cloud->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            all.push_back(p);
            xs.push_back(p.x);
            ys.push_back(p.y);
            min_z = std::min(min_z, static_cast<double>(p.z));
            max_z = std::max(max_z, static_cast<double>(p.z));
        }
    }
    if (all.empty()) return false;
    // [本包适配] 之前用 0.5%~99.5% 分位会把地图边缘裁掉几十米; 用全量 min/max
    // 再外扩 1m, 保证 PGM 覆盖完整点云边缘.
    XYBounds bb = robustXYBounds(xs, ys, 0.0, 1.0);
    // 观测原点也要用稳健分位数: 单个后端异常位姿会把地图范围拉到上千米,
    // 0.05m 栅格随即触发降分辨率并拖垮后端. 这里不再让任意一个原点无限扩边.
    std::vector<double> oxs, oys;
    oxs.reserve(obs.size());
    oys.reserve(obs.size());
    for (const auto& o : obs) {
        if (std::isfinite(o.origin.x()) && std::isfinite(o.origin.y())) {
            oxs.push_back(o.origin.x());
            oys.push_back(o.origin.y());
        }
    }
    if (!oxs.empty()) {
        const XYBounds ob = robustXYBounds(oxs, oys, 0.0, 1.0);
        bb.min_x = std::min(bb.min_x, ob.min_x);
        bb.max_x = std::max(bb.max_x, ob.max_x);
        bb.min_y = std::min(bb.min_y, ob.min_y);
        bb.max_y = std::max(bb.max_y, ob.max_y);
    }
    const double margin = 1.0;
    bb.min_x -= margin; bb.max_x += margin;
    bb.min_y -= margin; bb.max_y += margin;
    double min_x = bb.min_x, max_x = bb.max_x;
    double min_y = bb.min_y, max_y = bb.max_y;

    // 2. 网格分辨率: 超出格数上限则自适应放粗, 避免 int 溢出与内存爆炸
    // [本包适配] 全图 256x579m @0.05m 约 5900 万格; 15GB 内存可承受.
    // 默认 25M 会把分辨率自动放粗到 ~0.077m, 这里放宽到 1 亿格以支持 0.05m.
    const long long MAX_CELLS = 100LL * 1000 * 1000;  // 1 亿格上限
    double res = std::max(1e-3, cfg.resolution);
    double span_x = std::max(max_x - min_x, res);
    double span_y = std::max(max_y - min_y, res);
    double need = std::ceil(span_x / res) * std::ceil(span_y / res);
    if (need > static_cast<double>(MAX_CELLS)) {
        double scale = std::sqrt(need / static_cast<double>(MAX_CELLS));
        res *= scale;
        std::cout << "[RayCast] WARN map too large, resolution coarsened "
                  << cfg.resolution << " -> " << res << std::endl;
    }

    // 3. 每帧自适应体素下采样 leaf: 限制每轴体素数, 避免 VoxelGrid 整数索引溢出
    const double extent = std::max({max_x - min_x, max_y - min_y, max_z - min_z, 1e-3});
    // [本包适配] extent/1024 在 500m 级地图上会把 leaf 放大到 0.5m, 0.05m PGM 的墙
    // 会被抽没. 这里放宽到 extent/16384: 500m 地图 -> 0.03m, 实际取 res=0.05.
    const double leaf = std::max(0.02, std::max(res, extent / 16384.0));

    int width  = static_cast<int>(std::ceil(span_x / res)) + 3;
    int height = static_cast<int>(std::ceil(span_y / res)) + 3;
    double origin_x = min_x - res;
    double origin_y = min_y - res;

    // 4. 逐帧下采样并逐帧估计地面 (RANSAC 抗倾斜/漂移)
    std::vector<CloudType::Ptr> scans(obs.size());
    std::vector<GroundModel> grounds(obs.size());
    for (size_t i = 0; i < obs.size(); ++i) {
        scans[i].reset(new CloudType());
        if (!obs[i].cloud) continue;
        CloudType::Ptr finite(new CloudType());
        finite->reserve(obs[i].cloud->size());
        for (const auto& p : obs[i].cloud->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            finite->push_back(p);
        }
        pcl::VoxelGrid<PointType> vg;
        vg.setInputCloud(finite);
        vg.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf), static_cast<float>(leaf));
        vg.filter(*scans[i]);
        grounds[i] = fitGround(scans[i], cfg);
    }
    {
        std::vector<Eigen::Vector3d> origins(obs.size());
        for (size_t i = 0; i < obs.size(); ++i) origins[i] = obs[i].origin;
        rejectGroundOutliersBySensorHeight(grounds, origins);
    }

    std::cout << "[RayCast] ground_method=" << cfg.ground_method
              << " band=[" << cfg.min_height << "," << cfg.max_height << "]"
              << " res=" << res << " leaf=" << leaf << std::endl;

    // 5. 初始化 unknown(-1), 逐帧射线投射
    std::vector<int8_t> data(static_cast<size_t>(width) * height, -1);
    // 动态障碍擦除: 按**观测帧**计票 (同一帧多条射线只算一次), 静态墙受
    // hits 保护, 瞬时障碍只有少量 hit, 会被后续自由观测清掉.
    std::vector<uint16_t> misses(static_cast<size_t>(width) * height, 0);
    std::vector<uint16_t> hits(static_cast<size_t>(width) * height, 0);
    std::vector<int32_t> miss_stamp(static_cast<size_t>(width) * height, -1);
    std::vector<int32_t> hit_stamp(static_cast<size_t>(width) * height, -1);
    // 2026-12-03: 同帧遮挡截断用的"本帧已命中格" (每帧清空)
    std::vector<uint8_t> frame_hit(static_cast<size_t>(width) * height, 0);
    std::vector<size_t> order;
    const int need_misses = std::max(1, cfg.min_misses);
    const double max_range2 = (cfg.max_range > 0.0) ? cfg.max_range * cfg.max_range : -1.0;
    int occupied_cells = 0;
    int cleared_cells = 0;
    long long rays = 0;
    for (size_t i = 0; i < obs.size(); ++i) {
        const int32_t oi = static_cast<int32_t>(i);
        const Eigen::Vector3d& o = obs[i].origin;
        int oc = static_cast<int>((o.x() - origin_x) / res);
        int orow = static_cast<int>((o.y() - origin_y) / res);
        if (oc >= 0 && oc < width && orow >= 0 && orow < height) {
            data[cellIndex(oc, orow, width)] = 0;   // 原点格必为 free
        }
        const auto& pts = scans[i]->points;
        order.resize(pts.size());
        for (size_t k = 0; k < pts.size(); ++k) order[k] = k;
        if (cfg.occlusion_filter) {
            // 近 -> 远: 先写真实表面, 墙后鬼影的射线会经过它 -> 被截断
            std::fill(frame_hit.begin(), frame_hit.end(), 0);
            std::sort(order.begin(), order.end(), [&pts, &o](size_t a, size_t b) {
                const double ax = pts[a].x - o.x(), ay = pts[a].y - o.y();
                const double bx = pts[b].x - o.x(), by = pts[b].y - o.y();
                return ax * ax + ay * ay < bx * bx + by * by;
            });
        }
        for (size_t kk = 0; kk < order.size(); ++kk) {
            const auto& pt = pts[order[kk]];
            double dx = pt.x - o.x();
            double dy = pt.y - o.y();
            if (max_range2 >= 0.0 && dx * dx + dy * dy > max_range2) continue;
            int col = static_cast<int>((pt.x - origin_x) / res);
            int row = static_cast<int>((pt.y - origin_y) / res);
            if (col < 0 || col >= width || row < 0 || row >= height) continue;
            if (cfg.occlusion_filter &&
                rayBlockedByFrame(frame_hit, width, height, oc, orow, col, row)) {
                continue;   // 墙后鬼影/多径: 本帧已有更近的表面挡住
            }
            traceFree(data, misses, hits, miss_stamp, hit_stamp,
                      need_misses, oi, width, height, oc, orow, col, row,
                      cleared_cells);
            float h = grounds[i].height(pt);
            if (h >= cfg.min_height && h <= cfg.max_height) {
                int idx = cellIndex(col, row, width);
                if (data[idx] != 100) { data[idx] = 100; occupied_cells++; }
                if (hit_stamp[idx] != oi) { hit_stamp[idx] = oi; ++hits[idx]; }
                misses[idx] = 0;          // 命中 = 重新确认障碍
                miss_stamp[idx] = oi;     // 同一帧内的其他射线不再计 miss
                if (cfg.occlusion_filter) frame_hit[idx] = 1;
            }
            ++rays;
        }
    }

    // 2026-12-03: 占用要"有多帧证据"。舱壁几乎每帧都命中, 而从门口斜看进井道缝隙的
    // 墙后结构只有 1~2 个关键帧命中 —— 原来第一帧命中就写 100, 于是在边界外挂出
    // 0.3~0.4m 的大块"噪点"。低于 min_hits 的格子回退成 unknown (软代价), 不写 100。
    const int need_hits = std::max(1, cfg.min_hits);
    int low_evidence = 0;
    if (need_hits > 1) {
        for (size_t i = 0; i < data.size(); ++i) {
            if (data[i] == 100 && hits[i] < static_cast<uint16_t>(need_hits)) {
                data[i] = -1;
                ++low_evidence;
            }
        }
    }

    int free_cells = 0;
    for (auto v : data) if (v == 0) ++free_cells;
    std::cout << "[RayCast] " << width << "x" << height
              << " obs=" << obs.size() << " rays=" << rays
              << " occupied=" << occupied_cells << " free=" << free_cells
              << " cleared=" << cleared_cells
              << " low_evidence=" << low_evidence << " min_hits=" << need_hits
              << " total=" << data.size()
              << " res=" << res << std::endl;

    out.width = width;
    out.height = height;
    out.resolution = res;
    out.origin_x = origin_x;
    out.origin_y = origin_y;
    out.data = std::move(data);
    return true;
}

} // namespace rosiwit_slam
