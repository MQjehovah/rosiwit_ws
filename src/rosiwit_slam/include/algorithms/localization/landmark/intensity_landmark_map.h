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
        m_index.clear();
    }

    size_t size() const { return m_pts.size(); }
    double voxel() const { return m_voxel; }
    const std::vector<IntensityLandmarkPoint>& points() const { return m_pts; }

    /// 插入 map 系高强点; 邻近 (<= voxel) 已有 landmark 则只保留更高强度。
    /// 返回 true = 新增了一个 landmark。
    bool addWorldPoint(const IntensityLandmarkPoint& p) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(p.intensity) || p.intensity <= 0.0f) {
            return false;
        }
        const int64_t ix = cell(p.x);
        const int64_t iy = cell(p.y);
        const double merge2 = m_voxel * m_voxel;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                const uint64_t nk = pack(ix + dx, iy + dy);
                const auto it = m_index.find(nk);
                if (it == m_index.end()) continue;
                for (size_t idx : it->second) {
                    auto& q = m_pts[idx];
                    const double ddx = static_cast<double>(q.x) - p.x;
                    const double ddy = static_cast<double>(q.y) - p.y;
                    if (ddx * ddx + ddy * ddy <= merge2) {
                        if (p.intensity > q.intensity) q.intensity = p.intensity;
                        return false;
                    }
                }
            }
        }
        if (m_pts.size() >= m_max_points) return false;
        const uint64_t k = pack(ix, iy);
        m_index[k].push_back(m_pts.size());
        m_pts.push_back(p);
        return true;
    }

    /// 体质系高强点按当前位姿转到 map 系后插入; 返回新增体素数。
    size_t addBodyScan(const std::vector<IntensityLandmarkPoint>& body_pts,
                       const PoseStamped& pose) {
        size_t added = 0;
        for (const auto& p : body_pts) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(p.intensity) || p.intensity <= 0.0f) {
                continue;
            }
            const Eigen::Vector3d w =
                pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
            IntensityLandmarkPoint q;
            q.x = static_cast<float>(w.x());
            q.y = static_cast<float>(w.y());
            q.z = static_cast<float>(w.z());
            q.intensity = p.intensity;
            if (addWorldPoint(q)) ++added;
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
    std::unordered_map<uint64_t, std::vector<size_t>> m_index;
};

}  // namespace rosiwit_slam
