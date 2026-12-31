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
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

struct IntensityLandmarkPoint {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float intensity = 0.0f;
    double stamp = 0.0;   // measurement timestamp (s); per-beam for 2D scan
};

/// Reproject a high-intensity point measured in the body frame at pose_at_point
/// into the body frame at pose_at_end. Used to align 2D beams (own timestamps)
/// with the 3D frame-end frame before clustering/matching.
inline IntensityLandmarkPoint reprojectLandmarkPoint(
        const IntensityLandmarkPoint& p,
        const PoseStamped& pose_at_point,
        const PoseStamped& pose_at_end) {
    const Eigen::Vector3d pb(p.x, p.y, p.z);
    const Eigen::Vector3d world = pose_at_point.rot * pb + pose_at_point.trans;
    const Eigen::Vector3d pe =
        pose_at_end.rot.transpose() * (world - pose_at_end.trans);
    if (!world.allFinite() || !pe.allFinite()) return p;
    IntensityLandmarkPoint out = p;
    out.x = static_cast<float>(pe.x());
    out.y = static_cast<float>(pe.y());
    out.z = static_cast<float>(pe.z());
    return out;
}

class IntensityLandmarkMap {
public:
    explicit IntensityLandmarkMap(double voxel_m = 0.15, size_t max_points = 20000, double height_tol_m = .30)
        : m_height_tol(height_tol_m), m_voxel(voxel_m > 1e-3 ? voxel_m : 0.15),
          m_max_points(max_points > 0 ? max_points : 20000) {}

    void clear() {
        m_pts.clear();
        m_hits.clear();
        m_spread2.clear();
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

    std::vector<IntensityLandmarkPoint> confirmedNear(int min_hits, const Eigen::Vector3d& center,
                                                       double radius) const {
        std::vector<IntensityLandmarkPoint> out;
        for (size_t i = 0; i < m_pts.size(); ++i) {
            if (m_hits[i] < min_hits) continue;
            const double x = m_pts[i].x - center.x(), y = m_pts[i].y - center.y();
            if (x*x + y*y <= radius*radius) out.push_back(m_pts[i]);
        }
        return out;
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

    /// 体质系高强点按当前位姿转到 map 系后调用 addWorldScan。
    size_t addBodyScan(const std::vector<IntensityLandmarkPoint>& body_pts,
                       const PoseStamped& pose) {
        std::vector<IntensityLandmarkPoint> world_pts;
        world_pts.reserve(body_pts.size());
        for (const auto& p : body_pts) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(p.intensity) || p.intensity <= 0.0f) {
                continue;
            }
            const Eigen::Vector3d w =
                pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
            if (!w.allFinite()) continue;
            IntensityLandmarkPoint q = p;
            q.x = static_cast<float>(w.x());
            q.y = static_cast<float>(w.y());
            q.z = static_cast<float>(w.z());
            world_pts.push_back(q);
        }
        return addWorldScan(world_pts);
    }

    /// map 系高强点聚类后写入 landmark 地图; 同一帧内合理接近的点先聚成一块反光贴,
    /// 每块每帧只计一次命中 (避免多束回波把一次观测抬成"已确认")。
    /// 返回新增 landmark 数。
    size_t addWorldScan(const std::vector<IntensityLandmarkPoint>& world_pts) {
        struct Cluster {
            double sx = 0.0, sy = 0.0, sz = 0.0;
            double ax = 0.0, ay = 0.0;
            float max_i = 0.0f;
            double stamp = 0.0;
            int n = 0;
        };
        const double cm = m_voxel;
        std::vector<Cluster> clusters;
        std::unordered_map<uint64_t, std::vector<int>> grid;
        for (const auto& p : world_pts) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(p.intensity) || p.intensity <= 0.0f) {
                continue;
            }
            const int64_t ix = cell(p.x);
            const int64_t iy = cell(p.y);
            int hit = -1;
            double best_d2 = cm * cm;
            for (int64_t dx = -1; dx <= 1 && hit < 0; ++dx) {
                for (int64_t dy = -1; dy <= 1; ++dy) {
                    const auto it = grid.find(pack(ix + dx, iy + dy));
                    if (it == grid.end()) continue;
                    for (int ci : it->second) {
                        if (std::abs(clusters[ci].sz / clusters[ci].n - p.z) > m_height_tol) continue;
                        const double ddx = clusters[ci].ax - p.x;
                        const double ddy = clusters[ci].ay - p.y;
                        const double d2 = ddx * ddx + ddy * ddy;
                        if (d2 <= best_d2) { best_d2 = d2; hit = ci; }
                    }
                }
            }
            if (hit < 0) {
                Cluster c;
                c.ax = p.x;
                c.ay = p.y;
                hit = static_cast<int>(clusters.size());
                clusters.push_back(c);
                grid[pack(ix, iy)].push_back(hit);
            }
            Cluster& c = clusters[hit];
            c.sx += p.x;
            c.sy += p.y;
            c.sz += p.z;
            c.max_i = std::max(c.max_i, p.intensity);
            c.stamp = std::max(c.stamp, p.stamp);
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
            q.stamp = c.stamp;
            if (upsert(q)) ++added;
        }
        return added;
    }

    /// 持久化/载入静态 landmark 地图 (文本: x y z intensity hits spread2)。
    bool saveFile(const std::string& path) const {
        std::ofstream f(path.c_str());
        if (!f) return false;
        f << "# rosiwit landmark v1\n";
        f << std::setprecision(9);
        for (size_t i = 0; i < m_pts.size(); ++i) {
            const auto& p = m_pts[i];
            const double sp = i < m_spread2.size() ? m_spread2[i] : 0.0;
            f << p.x << ' ' << p.y << ' ' << p.z << ' ' << p.intensity << ' '
              << (i < m_hits.size() ? m_hits[i] : 1) << ' ' << sp << '\n';
        }
        return f.good();
    }

    bool loadFile(const std::string& path) {
        std::ifstream f(path.c_str());
        if (!f) return false;
        clear();
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream ss(line);
            double x = 0.0, y = 0.0, z = 0.0, it = 0.0, sp = 0.0;
            int hits = 1;
            if (!(ss >> x >> y >> z >> it >> hits >> sp)) continue;
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
                !std::isfinite(it) || !std::isfinite(sp) || it <= 0.0) {
                continue;
            }
            IntensityLandmarkPoint q;
            q.x = static_cast<float>(x);
            q.y = static_cast<float>(y);
            q.z = static_cast<float>(z);
            q.intensity = static_cast<float>(it);
            const uint64_t key = pack(cell(q.x), cell(q.y));
            m_index[key].push_back(m_pts.size());
            m_pts.push_back(q);
            m_hits.push_back(std::max(1, hits));
            m_spread2.push_back(std::max(0.0, sp));
            if (m_pts.size() >= m_max_points) break;
        }
        return !m_pts.empty();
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
        const double base_gate = m_voxel;
        const double max_gate = 1.5 * m_voxel;   // gate = voxel + min(0.5*voxel, spread)
        int best = -1;
        double best_d2 = 0.0;
        // 关联半径随该 track 的历史观测散布增长（轨迹越确定越紧, 有漂移拖影时吸收观测而非新建重复锚点）
        for (int64_t dx = -3; dx <= 3; ++dx) {
            for (int64_t dy = -3; dy <= 3; ++dy) {
                const uint64_t nk = pack(ix + dx, iy + dy);
                const auto it = m_index.find(nk);
                if (it == m_index.end()) continue;
                for (size_t idx : it->second) {
                    const auto& q = m_pts[idx];
                    if (std::abs(q.z - p.z) > m_height_tol) continue;
                    const double ddx = static_cast<double>(q.x) - p.x;
                    const double ddy = static_cast<double>(q.y) - p.y;
                    const double d2 = ddx * ddx + ddy * ddy;
                    const double spread = std::sqrt(std::max(0.0, m_spread2[idx]));
                    const double gate = std::min(max_gate, base_gate + spread);
                    if (d2 <= gate * gate && (best < 0 || d2 < best_d2)) {
                        best_d2 = d2;
                        best = static_cast<int>(idx);
                    }
                }
            }
        }
        if (best >= 0) {
            const size_t bi = static_cast<size_t>(best);
            auto& q = m_pts[bi];
            if (p.stamp > 0. && p.stamp <= q.stamp) return false;
            q.stamp = p.stamp;
            const int h = m_hits[bi];
            const double w = 1.0 / static_cast<double>(std::min(h + 1, 8));
            const auto old_key = pack(cell(q.x),cell(q.y));
            q.x = static_cast<float>(q.x + w * (p.x - q.x));
            q.y = static_cast<float>(q.y + w * (p.y - q.y));
            q.z = static_cast<float>(q.z + w * (p.z - q.z));
            if (p.intensity > q.intensity) q.intensity = p.intensity;
            m_spread2[bi] = (static_cast<double>(h) * m_spread2[bi] + best_d2) /
                            static_cast<double>(h + 1);
            const auto new_key = pack(cell(q.x),cell(q.y));
            if (old_key != new_key) {
                auto& indices = m_index[old_key];
                indices.erase(std::remove(indices.begin(), indices.end(), bi), indices.end());
                if (indices.empty()) m_index.erase(old_key);
                m_index[new_key].push_back(bi);
            }
            ++m_hits[bi];
            return false;
        }
        if (m_pts.size() >= m_max_points) return false;
        const uint64_t k = pack(ix, iy);
        m_index[k].push_back(m_pts.size());
        m_pts.push_back(p);
        m_hits.push_back(1);
        m_spread2.push_back(0.0);
        return true;
    }

    int64_t cell(float v) const {
        return static_cast<int64_t>(std::floor(static_cast<double>(v) / m_voxel));
    }
    static uint64_t pack(int64_t ix, int64_t iy) {
        return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
               static_cast<uint64_t>(static_cast<uint32_t>(iy));
    }

    double m_height_tol;
    double m_voxel = 0.15;
    size_t m_max_points = 20000;
    std::vector<IntensityLandmarkPoint> m_pts;
    std::vector<int> m_hits;
    std::vector<double> m_spread2;
    std::unordered_map<uint64_t, std::vector<size_t>> m_index;
};

}  // namespace rosiwit_slam
