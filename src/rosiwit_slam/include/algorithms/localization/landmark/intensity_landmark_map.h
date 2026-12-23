// include/algorithms/localization/landmark/intensity_landmark_map.h
//
// 长走廊不标定强度 landmark 地图 (2026-12-21 140045E5):
//   不依赖底图反射率/人工标定: 定位置信且匹配被接受时, 把 2D/3D 激光的高强回波
//   (反光贴) 按当前位姿投到 map 系, 按 XY 体素去重累积成自学习 landmark 云;
//   退化走廊里用现有 LandmarkAxisTracker (占用+反射率 1D 签名相关) 与当前高强扫描
//   比较, 得到沿弱轴偏移, 只修正不可观测的沿廊方向。
// 纯内存/无状态依赖; 不写任何缓存文件。
#pragma once

#include <Eigen/Eigen>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

struct IntensityLandmarkPoint {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float intensity = 0.0f;
};

class IntensityLandmarkMap {
public:
    explicit IntensityLandmarkMap(double voxel_m = 0.15, size_t max_points = 20000)
        : m_voxel(voxel_m > 1e-3 ? voxel_m : 0.15),
          m_max_points(max_points > 0 ? max_points : 20000) {}

    void clear() {
        m_pts.clear();
        m_hits.clear();
        m_index.clear();
    }

    size_t size() const { return m_pts.size(); }
    double voxel() const { return m_voxel; }
    /// 全部观测点 (诊断用); 匹配请用 confirmedPoints().
    const std::vector<IntensityLandmarkPoint>& points() const { return m_pts; }

    size_t confirmedCount(int min_hits) const {
        const int need = std::max(1, min_hits);
        size_t n = 0;
        for (int h : m_hits)
            if (h >= need) ++n;
        return n;
    }

    std::vector<IntensityLandmarkPoint> confirmedPoints(int min_hits) const {
        const int need = std::max(1, min_hits);
        std::vector<IntensityLandmarkPoint> out;
        out.reserve(m_pts.size());
        for (size_t i = 0; i < m_pts.size(); ++i)
            if (m_hits[i] >= need) out.push_back(m_pts[i]);
        return out;
    }

    /// 插入 map 系高强点 (算一次观测); 邻近 (<= voxel) 已有 landmark 则更新平均位置/最大强度并累计命中。
    /// 返回 true = 新增了一个 landmark。
    bool addWorldPoint(const IntensityLandmarkPoint& p) { return upsert(p); }

    /// 体质系高强点按当前位姿转到 map 系; 同一帧内合理接近的点先聚成一块反光贴,
    /// 每块每帧只计一次命中 (避免多束回波把一次观测抬成"已确认")。
    /// 返回新增 landmark 数。
    size_t addBodyScan(const std::vector<IntensityLandmarkPoint>& body_pts,
                       const PoseStamped& pose) {
        struct Cluster {
            double sx = 0.0, sy = 0.0, sz = 0.0;
            double ax = 0.0, ay = 0.0;
            float max_i = 0.0f;
            int n = 0;
        };
        const double cm = m_voxel;
        std::vector<Cluster> clusters;
        std::unordered_map<uint64_t, std::vector<int>> grid;
        for (const auto& p : body_pts) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(p.intensity) || p.intensity <= 0.0f) {
                continue;
            }
            const Eigen::Vector3d w =
                pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
            if (!w.allFinite()) continue;
            const int64_t ix = cell(static_cast<float>(w.x()));
            const int64_t iy = cell(static_cast<float>(w.y()));
            int hit = -1;
            double best_d2 = cm * cm;
            for (int64_t dx = -1; dx <= 1 && hit < 0; ++dx) {
                for (int64_t dy = -1; dy <= 1; ++dy) {
                    const auto it = grid.find(pack(ix + dx, iy + dy));
                    if (it == grid.end()) continue;
                    for (int ci : it->second) {
                        const double ddx = clusters[ci].ax - w.x();
                        const double ddy = clusters[ci].ay - w.y();
                        const double d2 = ddx * ddx + ddy * ddy;
                        if (d2 <= best_d2) { best_d2 = d2; hit = ci; }
                    }
                }
            }
            if (hit < 0) {
                Cluster c;
                c.ax = w.x();
                c.ay = w.y();
                hit = static_cast<int>(clusters.size());
                clusters.push_back(c);
                grid[pack(ix, iy)].push_back(hit);
            }
            Cluster& c = clusters[hit];
            c.sx += w.x();
            c.sy += w.y();
            c.sz += w.z();
            c.max_i = std::max(c.max_i, p.intensity);
            c.n += 1;
        }
        size_t added = 0;
        for (const auto& c : clusters) {
            if (c.n <= 0) continue;
            IntensityLandmarkPoint q;
            q.x = static_cast<float>(c.sx / c.n);
            q.y = static_cast<float>(c.sy / c.n);
            q.z = static_cast<float>(c.sz / c.n);
            q.intensity = c.max_i;
            if (upsert(q)) ++added;
        }
        return added;
    }

    /// 导出为核心点云 (给 LandmarkAxisTracker 的 map_world 参数)。
    void toCloud(CloudType& out) const {
        out.clear();
        out.reserve(m_pts.size());
        for (const auto& p : m_pts) {
            PointType q;
            q.x = p.x;
            q.y = p.y;
            q.z = p.z;
            q.intensity = p.intensity;
            out.push_back(q);
        }
        out.width = static_cast<uint32_t>(out.size());
        out.height = 1;
        out.is_dense = false;
    }

private:
    bool upsert(const IntensityLandmarkPoint& p) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(p.intensity) || p.intensity <= 0.0f) {
            return false;
        }
        const int64_t ix = cell(p.x);
        const int64_t iy = cell(p.y);
        const double merge2 = m_voxel * m_voxel;
        int best = -1;
        double best_d2 = merge2;
        for (int64_t dx = -1; dx <= 1; ++dx) {
            for (int64_t dy = -1; dy <= 1; ++dy) {
                const uint64_t nk = pack(ix + dx, iy + dy);
                const auto it = m_index.find(nk);
                if (it == m_index.end()) continue;
                for (size_t idx : it->second) {
                    const auto& q = m_pts[idx];
                    const double ddx = static_cast<double>(q.x) - p.x;
                    const double ddy = static_cast<double>(q.y) - p.y;
                    const double d2 = ddx * ddx + ddy * ddy;
                    if (d2 <= best_d2) { best_d2 = d2; best = static_cast<int>(idx); }
                }
            }
        }
        if (best >= 0) {
            auto& q = m_pts[static_cast<size_t>(best)];
            const int h = m_hits[static_cast<size_t>(best)];
            const double w = 1.0 / static_cast<double>(std::min(h + 1, 8));
            q.x = static_cast<float>(q.x + w * (p.x - q.x));
            q.y = static_cast<float>(q.y + w * (p.y - q.y));
            q.z = static_cast<float>(q.z + w * (p.z - q.z));
            if (p.intensity > q.intensity) q.intensity = p.intensity;
            ++m_hits[static_cast<size_t>(best)];
            return false;
        }
        if (m_pts.size() >= m_max_points) return false;
        const uint64_t k = pack(ix, iy);
        m_index[k].push_back(m_pts.size());
        m_pts.push_back(p);
        m_hits.push_back(1);
        return true;
    }

    int64_t cell(float v) const {
        return static_cast<int64_t>(std::floor(static_cast<double>(v) / m_voxel));
    }
    static uint64_t pack(int64_t ix, int64_t iy) {
        return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
               static_cast<uint64_t>(static_cast<uint32_t>(iy));
    }

    double m_voxel = 0.15;
    size_t m_max_points = 20000;
    std::vector<IntensityLandmarkPoint> m_pts;
    std::vector<int> m_hits;
    std::unordered_map<uint64_t, std::vector<size_t>> m_index;
};

}  // namespace rosiwit_slam
