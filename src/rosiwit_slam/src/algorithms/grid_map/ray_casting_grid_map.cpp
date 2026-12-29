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
               int min_misses, int32_t obs_idx, bool dynamic_clear,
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
                // dynamic_clear=false: 只累积投影, 已占据格不被自由射线擦除
                if (dynamic_clear) {
                    if (miss_stamp[idx] != obs_idx) {
                        miss_stamp[idx] = obs_idx;
                        if (misses[idx] < 65535) ++misses[idx];
                    }
                    if (misses[idx] >= min_misses &&
                        static_cast<int>(misses[idx]) >
                            static_cast<int>(hits[idx]) * 2 + 2) {
                        data[idx] = 0;    // 连续多帧自由观测 -> 清除鬼影
                        misses[idx] = 0;
                        hits[idx] = 0;
                        ++cleared_cells;
                    }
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
// "本帧已命中" 用 hit_stamp == 当前帧号 判断 (等价于原来每帧清零的 frame_hit).
bool rayBlockedByFrame(const std::vector<int32_t>& hit_stamp, int32_t obs_idx, int w, int h,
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
        if (c0 >= 0 && c0 < w && r0 >= 0 && r0 < h && hit_stamp[r0 * w + c0] == obs_idx) return true;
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
    // 合并后的 PCD 没有逐帧来源，不能靠重复计数重建独立帧证据。
    // 多帧接口仍严格执行 min_hits，包括只收到一帧的情况。
    GridMapConfig merged = cfg;
    merged.min_hits = 1;
    return buildFromObservations(obs, origin, merged, out);
}

bool RayCastingGridMap::buildFromObservations(const std::vector<Observation>& obs,
                                              const Eigen::Vector3d& /*origin*/,
                                              const GridMapConfig& cfg,
                                              GridInfo& out) {
    // 1. 统计包围盒 (含所有观测原点, 保证原点格在地图内).
    //    0%/100% 分位就是全量 min/max: 直接流式统计, 不再把整张图的点 (35M 点 ≈ 1.7GB)
    //    和坐标表缓存在内存里 —— 0.05m 全图栅格本来就是内存峰值最高的一步.
    size_t n_valid = 0;
    double min_x = std::numeric_limits<double>::max(), max_x = std::numeric_limits<double>::lowest();
    double min_y = std::numeric_limits<double>::max(), max_y = std::numeric_limits<double>::lowest();
    double min_z = std::numeric_limits<double>::max();
    double max_z = std::numeric_limits<double>::lowest();
    const double max_range2 = cfg.max_range > 0.0 ? cfg.max_range * cfg.max_range : -1.0;
    const auto usable = [max_range2](const PointType& p, const Eigen::Vector3d& o) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
        const double dx = p.x - o.x(), dy = p.y - o.y();
        return max_range2 < 0.0 || dx * dx + dy * dy <= max_range2;
    };
    for (const auto& o : obs) {
        if (!o.cloud || !o.origin.allFinite()) continue;
        const auto before = n_valid;
        for (const auto& p : o.cloud->points) {
            if (!usable(p, o.origin)) continue;
            ++n_valid;
            min_x = std::min(min_x, static_cast<double>(p.x));
            max_x = std::max(max_x, static_cast<double>(p.x));
            min_y = std::min(min_y, static_cast<double>(p.y));
            max_y = std::max(max_y, static_cast<double>(p.y));
            min_z = std::min(min_z, static_cast<double>(p.z));
            max_z = std::max(max_z, static_cast<double>(p.z));
        }
        // 无有效射线的观测不可扩大地图范围或在地图中清出一个自由格。
        if (n_valid == before) continue;
        min_x = std::min(min_x, o.origin.x());
        max_x = std::max(max_x, o.origin.x());
        min_y = std::min(min_y, o.origin.y());
        max_y = std::max(max_y, o.origin.y());
    }
    if (n_valid == 0) return false;
    const double margin = 1.0;
    min_x -= margin; max_x += margin;
    min_y -= margin; max_y += margin;

    // 2. 网格分辨率: 超出格数上限则自适应放粗, 避免 int 溢出与内存爆炸
    // [本包适配] 全图 256x579m @0.05m 约 5900 万格; 15GB 内存可承受.
    // 默认 25M 会把分辨率自动放粗到 ~0.077m, 这里放宽到 1 亿格以支持 0.05m.
    const long long MAX_CELLS = 100LL * 1000 * 1000;  // 1 亿格上限
    double res = std::max(1e-3, cfg.resolution);
    double span_x = std::max(max_x - min_x, res);
    double span_y = std::max(max_y - min_y, res);
    // 长条形地图放粗后，短边的向上取整和额外边界格也必须计入预算。
    const auto cells = [&](double r) {
        return (std::ceil(span_x / r) + 3.) * (std::ceil(span_y / r) + 3.);
    };
    if (!std::isfinite(cells(res))) return false;
    if (cells(res) > MAX_CELLS) {
        do {
            res *= std::max(1.001, std::sqrt(cells(res) / MAX_CELLS));
        } while (cells(res) > MAX_CELLS);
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
    //    点只保留射线需要的 4 个 float (x,y,z,离地高度), 不保留 PCL 点云 (48B/点):
    //    0.05m 全图时 3000+ 帧 × 1 万点, 这一份数据从 1.5GB 降到 0.5GB.
    struct ScanPoint { float x, y, z, h; };
    std::vector<std::vector<ScanPoint>> scans(obs.size());
    std::vector<GroundModel> grounds(obs.size());
    for (size_t i = 0; i < obs.size(); ++i) {
        if (!obs[i].cloud || !obs[i].origin.allFinite()) continue;
        CloudType::Ptr finite(new CloudType());
        finite->reserve(obs[i].cloud->size());
        // 超出 max_range 的点在射线循环里本来就会被跳过; 这里提前剔除, 否则个别几百米外的
        // 离群点会把 VoxelGrid 的体素索引范围撑爆 ("Leaf size is too small ... would overflow"),
        // PCL 1.8 此时直接返回空点云, 这一帧的整张自由空间就丢了 (v11 存图时出现过一次).
        for (const auto& p : obs[i].cloud->points)
            if (usable(p, obs[i].origin)) finite->push_back(p);
        if (finite->empty()) continue;
        CloudType::Ptr down(new CloudType());
        pcl::VoxelGrid<PointType> vg;
        vg.setInputCloud(finite);
        vg.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf), static_cast<float>(leaf));
        vg.filter(*down);
        grounds[i] = fitGround(down, cfg);
        scans[i].reserve(down->size());
        for (const auto& p : down->points) scans[i].push_back({p.x, p.y, p.z, 0.0f});
    }
    {
        std::vector<Eigen::Vector3d> origins(obs.size());
        for (size_t i = 0; i < obs.size(); ++i) origins[i] = obs[i].origin;
        rejectGroundOutliersBySensorHeight(grounds, origins);
    }
    for (size_t i = 0; i < obs.size(); ++i)
        for (auto& p : scans[i]) p.h = grounds[i].height(p.x, p.y, p.z);

    std::cout << "[RayCast] ground_method=" << cfg.ground_method
              << " band=[" << cfg.min_height << "," << cfg.max_height << "]"
              << " dynamic_clear=" << (cfg.dynamic_clear ? 1 : 0)
              << " res=" << res << " leaf=" << leaf << std::endl;

    // 5. 初始化 unknown(-1), 逐帧射线投射
    std::vector<int8_t> data(static_cast<size_t>(width) * height, -1);
    // 动态障碍擦除: 按**观测帧**计票 (同一帧多条射线只算一次), 静态墙受
    // hits 保护, 瞬时障碍只有少量 hit, 会被后续自由观测清掉.
    // 静态图默认不擦除，min_hits=1 时也无需跨帧计数。只分配启用功能所需的整图数组。
    const int need_hits = std::max(1, std::min(cfg.min_hits, 65535));
    const bool count_hits = cfg.dynamic_clear || need_hits > 1;
    const size_t clear_cells = cfg.dynamic_clear ? data.size() : 0;
    std::vector<uint16_t> misses(clear_cells, 0);
    std::vector<uint16_t> hits(count_hits ? data.size() : 0, 0);
    std::vector<int32_t> miss_stamp(clear_cells, -1);
    std::vector<int32_t> hit_stamp(count_hits || cfg.occlusion_filter ? data.size() : 0, -1);
    // 2026-12-03: 同帧遮挡截断. "本帧已命中格" 直接用 hit_stamp == 当前帧号判断,
    // 不再另开一张整图大小的 frame_hit (0.05m 全图 70M 格, 每帧清零一次就是 3000+ 次 70MB memset).
    std::vector<size_t> order;
    const int need_misses = std::max(1, cfg.min_misses);
    int occupied_cells = 0;
    int cleared_cells = 0;
    long long rays = 0;
    for (size_t i = 0; i < obs.size(); ++i) {
        if (scans[i].empty()) continue;
        const int32_t oi = static_cast<int32_t>(i);
        const Eigen::Vector3d& o = obs[i].origin;
        int oc = static_cast<int>((o.x() - origin_x) / res);
        int orow = static_cast<int>((o.y() - origin_y) / res);
        if (oc >= 0 && oc < width && orow >= 0 && orow < height) {
            data[cellIndex(oc, orow, width)] = 0;   // 原点格必为 free
        }
        const auto& pts = scans[i];
        order.resize(pts.size());
        for (size_t k = 0; k < pts.size(); ++k) order[k] = k;
        if (cfg.occlusion_filter) {
            // 近 -> 远: 先写真实表面, 墙后鬼影的射线会经过它 -> 被截断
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
                rayBlockedByFrame(hit_stamp, oi, width, height, oc, orow, col, row)) {
                continue;   // 墙后鬼影/多径: 本帧已有更近的表面挡住
            }
            traceFree(data, misses, hits, miss_stamp, hit_stamp,
                      need_misses, oi, cfg.dynamic_clear, width, height, oc, orow, col, row,
                      cleared_cells);
            const float h = pt.h;
            if (h >= cfg.min_height && h <= cfg.max_height) {
                int idx = cellIndex(col, row, width);
                if (data[idx] != 100) { data[idx] = 100; occupied_cells++; }
                if (!hit_stamp.empty() && hit_stamp[idx] != oi) {
                    hit_stamp[idx] = oi;
                    if (count_hits && hits[idx] < 65535) ++hits[idx];
                }
                if (cfg.dynamic_clear) {
                    misses[idx] = 0;
                    miss_stamp[idx] = oi;
                }
            }
            ++rays;
        }
    }

    // 2026-12-03: 占用要"有多帧证据"。舱壁几乎每帧都命中, 而从门口斜看进井道缝隙的
    // 墙后结构只有 1~2 个关键帧命中 —— 原来第一帧命中就写 100, 于是在边界外挂出
    // 0.3~0.4m 的大块"噪点"。低于 min_hits 的格子回退成 unknown (软代价), 不写 100。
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
