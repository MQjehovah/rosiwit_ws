// include/algorithms/descriptor/triangle_descriptor.h
//
// 三角形地点描述子 (STD/BTC 思路的轻量实现, 2026-12-01).
//
// 用途: 全局重定位的地点召回。与 ScanContext 不同, 三角形描述子对**旋转/平移**
// 天然不变, 只依赖三角形的形状 (边长比例), 匹配后用三角形的局部坐标系反算
// 6DoF 变换, 再做平移×yaw 投票聚类。
//
// 设计约束:
//   - 纯 Eigen/std, 无 PCL/ROS, 便于离线单测与跨平台复用;
//   - 只负责 "点集 -> 描述子" 与 "描述子匹配 -> 候选位姿";
//   - 时序确认 (多帧一致) 也放在这里, 便于独立测试;
//   - 不生成任何文件/缓存, 全部内存态。
//
// 与 STD 的差异: 关键点选择用体素网格 (不依赖 ISS), 三角形按每个关键点的
// K 近邻组合 (避免 n^3 爆炸), 适合 aarch64 上的实时/准实时召回。
#pragma once

#include <Eigen/Eigen>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

namespace rosiwit_slam {

struct TriangleRelocConfig {
    bool   enabled = false;          // 总开关 (由 pipeline.relocalizer: triangle_desc 触发)
    int    max_keypoints = 80;       // 单帧/单视野保留的关键点上限
    int    neighbors = 4;            // 每个关键点取几个近邻组合三角形
    double keypoint_voxel = 1.0;     // 关键点体素 (m)
    double min_side = 1.0;           // 三角形最短边 (m)
    double max_side = 20.0;          // 三角形最长边 (m)
    double min_angle_deg = 8.0;      // 最小内角, 过滤狭长/退化三角形
    double min_side_diff = 0.05;     // 边长差异门限 (归一化): 避免等腰/近似等边时顶点标记翻转
    int    max_triangles = 400;      // 单帧/单视野三角形上限
    double shape_bin = 0.02;         // 归一化边长比例的量化步长
    double vote_xy = 1.0;            // 投票栅格: 平移 (m)
    double vote_yaw_deg = 5.0;       // 投票栅格: yaw (deg)
    int    min_votes = 3;            // 一个位姿簇至少几票才算候选
    int    max_matches = 20000;      // 单次查询的最大三角形配对上限 (防退化场景爆炸)
    // ---- 建库 ----
    double db_radius = 30.0;         // 每个地点从全局图裁的视野半径 (m)
    double db_spacing = 5.0;         // 地点抽稀间距 (m)
    int    db_max_places = 400;      // 地点数量上限
    // ---- 时序确认 (沿地点序列, 不依赖里程计) ----
    bool   temporal_enabled = true;
    int    temporal_frames = 3;      // 连续多少帧指向同一地点才输出候选
    double temporal_place_tol = 12.0; // "同一地点"的容忍半径 (m)
};

struct TriangleDescriptor {
    uint64_t key = 0;                // 形状哈希 (quantized a/c, b/c)
    Eigen::Vector3d v0 = Eigen::Vector3d::Zero();   // 规范顶点 A (最长边对角)
    Eigen::Vector3d v1 = Eigen::Vector3d::Zero();   // 规范顶点 B
    Eigen::Vector3d v2 = Eigen::Vector3d::Zero();   // 规范顶点 C
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    Eigen::Matrix3d frame = Eigen::Matrix3d::Identity();  // [e1 e2 e3], 正交右手
    double longest = 0.0;            // 最长边 (m)
};

struct TriangleCandidate {
    Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d trans = Eigen::Vector3d::Zero();
    int    votes = 0;
    double score = 0.0;              // votes / max(1, 查询三角形数)
    int    place = -1;               // 最近的地地点索引 (由调用方填)
};

// ==================== 基础工具 ====================

/// 三角形规范顶点: A = 最长边对角; B/C 为最长边端点, 按 |AB| <= |AC| 排序。
/// 退化 (边长过小/共线) 返回 false。
inline bool canonicalizeTriangle(const Eigen::Vector3d& p0,
                                 const Eigen::Vector3d& p1,
                                 const Eigen::Vector3d& p2,
                                 Eigen::Vector3d& A,
                                 Eigen::Vector3d& B,
                                 Eigen::Vector3d& C) {
    const double s01 = (p0 - p1).norm();
    const double s12 = (p1 - p2).norm();
    const double s20 = (p2 - p0).norm();
    if (!(s01 > 1e-9) || !(s12 > 1e-9) || !(s20 > 1e-9)) return false;

    // 最长边 -> 其对角顶点为 A
    if (s12 >= s20 && s12 >= s01) {
        A = p0; B = p1; C = p2;
    } else if (s20 >= s01 && s20 >= s12) {
        A = p1; B = p2; C = p0;
    } else {
        A = p2; B = p0; C = p1;
    }
    if ((A - B).norm() > (A - C).norm()) std::swap(B, C);
    return true;
}

/// 由规范顶点构造局部坐标系 (右手): e1 = AB, e3 = e1 x AC, e2 = e3 x e1
inline bool triangleFrame(const Eigen::Vector3d& A, const Eigen::Vector3d& B,
                          const Eigen::Vector3d& C, Eigen::Matrix3d& R) {
    const Eigen::Vector3d e1v = B - A;
    const Eigen::Vector3d e3v = e1v.cross(C - A);
    const double n1 = e1v.norm();
    const double n3 = e3v.norm();
    if (!(n1 > 1e-9) || !(n3 > 1e-9)) return false;
    const Eigen::Vector3d e1 = e1v / n1;
    const Eigen::Vector3d e3 = e3v / n3;
    const Eigen::Vector3d e2 = e3.cross(e1);
    R.col(0) = e1;
    R.col(1) = e2;
    R.col(2) = e3;
    return true;
}

inline uint64_t triangleShapeKey(double ratio_a, double ratio_b, double bin) {
    const double b = std::max(1e-6, bin);
    const int64_t qa = static_cast<int64_t>(std::llround(ratio_a / b));
    const int64_t qb = static_cast<int64_t>(std::llround(ratio_b / b));
    uint64_t h = static_cast<uint64_t>(qa) * 0x9E3779B97F4A7C15ull;
    h ^= static_cast<uint64_t>(qb) + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
    return h;
}

inline int64_t voxelKey3(int x, int y, int z) {
    return (static_cast<int64_t>(x) * 73856093ll) ^
           (static_cast<int64_t>(y) * 19349663ll) ^
           (static_cast<int64_t>(z) * 83492791ll);
}

/// 体素网格选点 (每个体素取平均), 超过 max_k 时均匀抽稀。
inline std::vector<Eigen::Vector3d> selectKeypoints(
        const std::vector<Eigen::Vector3d>& pts, double voxel, int max_k) {
    std::vector<Eigen::Vector3d> out;
    if (pts.empty() || max_k <= 0) return out;
    const double v = std::max(0.05, voxel);
    const double inv = 1.0 / v;
    std::unordered_map<int64_t, std::pair<Eigen::Vector3d, int>> acc;
    acc.reserve(pts.size() / 2 + 8);
    for (const auto& p : pts) {
        if (!p.allFinite()) continue;
        const int64_t k = voxelKey3(static_cast<int>(std::floor(p.x() * inv)),
                                    static_cast<int>(std::floor(p.y() * inv)),
                                    static_cast<int>(std::floor(p.z() * inv)));
        auto it = acc.find(k);
        if (it == acc.end()) {
            acc.emplace(k, std::make_pair(p, 1));
        } else {
            it->second.first += p;
            ++it->second.second;
        }
    }
    out.reserve(acc.size());
    for (const auto& kv : acc) {
        out.push_back(kv.second.first / static_cast<double>(std::max(1, kv.second.second)));
    }
    if (static_cast<int>(out.size()) <= max_k) return out;
    // 均匀抽稀
    const int n = static_cast<int>(out.size());
    std::vector<Eigen::Vector3d> sampled;
    sampled.reserve(max_k);
    for (int i = 0; i < max_k; ++i) {
        sampled.push_back(out[static_cast<size_t>(static_cast<double>(i) * n / max_k)]);
    }
    return sampled;
}

// ==================== 描述子构建 ====================

/// 由关键点集构建三角形描述子。每个关键点取 K 近邻, 组合 C(K,3) 个三角形。
inline std::vector<TriangleDescriptor> buildTriangleDescriptors(
        const std::vector<Eigen::Vector3d>& keypoints,
        const TriangleRelocConfig& cfg) {
    std::vector<TriangleDescriptor> out;
    const int n = static_cast<int>(keypoints.size());
    if (n < 3) return out;
    const int K = std::max(3, std::min(cfg.neighbors, n - 1));
    const double min_side = std::max(1e-3, cfg.min_side);
    const double max_side = std::max(min_side, cfg.max_side);
    const double min_angle = std::max(0.0, cfg.min_angle_deg) * M_PI / 180.0;
    const double min_diff = std::max(0.0, std::min(0.49, cfg.min_side_diff));
    const int cap = std::max(1, cfg.max_triangles);

    std::vector<std::pair<double, int>> dist(n);
    out.reserve(static_cast<size_t>(cap));
    for (int i = 0; i < n && static_cast<int>(out.size()) < cap; ++i) {
        for (int j = 0; j < n; ++j) {
            dist[j].first = (j == i) ? std::numeric_limits<double>::max()
                                     : (keypoints[j] - keypoints[i]).squaredNorm();
            dist[j].second = j;
        }
        std::partial_sort(dist.begin(), dist.begin() + K, dist.end());
        for (int a = 0; a < K && static_cast<int>(out.size()) < cap; ++a) {
            for (int b = a + 1; b < K && static_cast<int>(out.size()) < cap; ++b) {
                for (int c = b + 1; c < K && static_cast<int>(out.size()) < cap; ++c) {
                    const int ia = dist[a].second, ib = dist[b].second, ic = dist[c].second;
                    if (!(ia < ib && ib < ic)) continue;   // 每个三角形只生成一次
                    const Eigen::Vector3d& p0 = keypoints[ia];
                    const Eigen::Vector3d& p1 = keypoints[ib];
                    const Eigen::Vector3d& p2 = keypoints[ic];
                    Eigen::Vector3d A, B, C;
                    if (!canonicalizeTriangle(p0, p1, p2, A, B, C)) continue;
                    const double ab = (A - B).norm();
                    const double ac = (A - C).norm();
                    const double bc = (B - C).norm();
                    const double longest = std::max({ab, ac, bc});
                    const double shortest = std::min({ab, ac, bc});
                    if (longest < min_side || longest > max_side) continue;
                    // 边长必须有区分度: 最长边唯一, 且 A 到 B/C 两条边也唯一
                    // (否则顶点规范标记会翻转, 同一个三角形会算出镜像变换)。
                    const double second = ab + ac + bc - longest - shortest;
                    if ((longest - second) / longest < min_diff) continue;
                    const double ab_ac_max = std::max(ab, ac);
                    const double ab_ac_min = std::min(ab, ac);
                    if ((ab_ac_max - ab_ac_min) / longest < min_diff) continue;
                    // 精确最小内角 (余弦定理)
                    auto angle_of = [](double x, double y, double z) {
                        const double cs = (x * x + y * y - z * z) /
                                          std::max(1e-12, 2.0 * x * y);
                        return std::acos(std::max(-1.0, std::min(1.0, cs)));
                    };
                    const double angA = angle_of(ab, ac, bc);
                    const double angB = angle_of(ab, bc, ac);
                    const double angC = angle_of(ac, bc, ab);
                    if (std::min({angA, angB, angC}) < min_angle) continue;
                    TriangleDescriptor d;
                    if (!triangleFrame(A, B, C, d.frame)) continue;
                    d.v0 = A; d.v1 = B; d.v2 = C;
                    d.centroid = (A + B + C) / 3.0;
                    d.longest = longest;
                    d.key = triangleShapeKey(ab / longest, ac / longest, cfg.shape_bin);
                    out.push_back(d);
                }
            }
        }
    }
    return out;
}

inline std::unordered_map<uint64_t, std::vector<int>> buildTriangleIndex(
        const std::vector<TriangleDescriptor>& map_desc) {
    std::unordered_map<uint64_t, std::vector<int>> idx;
    idx.reserve(map_desc.size() * 2 + 8);
    for (size_t i = 0; i < map_desc.size(); ++i) idx[map_desc[i].key].push_back(static_cast<int>(i));
    return idx;
}

// ==================== 候选投票 ====================

/// 三角形匹配 + 平移×yaw 投票聚类。
/// @param query 查询三角形 (扫描系)
/// @param map_desc 地图三角形 (地图系)
/// @param index map_desc 的形状索引
inline std::vector<TriangleCandidate> matchTriangles(
        const std::vector<TriangleDescriptor>& query,
        const std::vector<TriangleDescriptor>& map_desc,
        const std::unordered_map<uint64_t, std::vector<int>>& index,
        const TriangleRelocConfig& cfg,
        int max_results = 8) {
    std::vector<TriangleCandidate> out;
    if (query.empty() || map_desc.empty()) return out;

    struct Bin {
        int count = 0;
        Eigen::Vector3d sum_t = Eigen::Vector3d::Zero();
        double sum_sin = 0.0, sum_cos = 0.0;
    };
    std::unordered_map<int64_t, Bin> bins;
    bins.reserve(static_cast<size_t>(query.size()) * 4 + 8);

    const double inv_xy = 1.0 / std::max(0.05, cfg.vote_xy);
    const double inv_yaw = 1.0 / std::max(0.1, cfg.vote_yaw_deg * M_PI / 180.0);
    int matches = 0;
    const int match_cap = std::max(1, cfg.max_matches);

    for (const auto& q : query) {
        auto it = index.find(q.key);
        if (it == index.end()) continue;
        for (int mi : it->second) {
            if (++matches > match_cap) break;
            const auto& m = map_desc[static_cast<size_t>(mi)];
            const Eigen::Matrix3d R = m.frame * q.frame.transpose();
            const Eigen::Vector3d t = m.centroid - R * q.centroid;
            if (!R.allFinite() || !t.allFinite()) continue;
            const double yaw = std::atan2(R(1, 0), R(0, 0));
            const int64_t bx = static_cast<int64_t>(std::llround(t.x() * inv_xy));
            const int64_t by = static_cast<int64_t>(std::llround(t.y() * inv_xy));
            const int64_t byaw = static_cast<int64_t>(std::llround(yaw * inv_yaw));
            const int64_t key = (bx * 73856093ll) ^ (by * 19349663ll) ^ (byaw * 83492791ll);
            auto& b = bins[key];
            ++b.count;
            b.sum_t += t;
            b.sum_sin += std::sin(yaw);
            b.sum_cos += std::cos(yaw);
        }
        if (matches > match_cap) break;
    }

    std::vector<TriangleCandidate> cands;
    cands.reserve(bins.size());
    const double inv_nq = 1.0 / static_cast<double>(std::max<size_t>(1, query.size()));
    for (const auto& kv : bins) {
        const Bin& b = kv.second;
        if (b.count < std::max(1, cfg.min_votes)) continue;
        TriangleCandidate c;
        c.votes = b.count;
        c.score = static_cast<double>(b.count) * inv_nq;
        c.trans = b.sum_t / static_cast<double>(b.count);
        const double yaw = std::atan2(b.sum_sin, b.sum_cos);
        c.rot = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        cands.push_back(c);
    }
    std::sort(cands.begin(), cands.end(),
              [](const TriangleCandidate& a, const TriangleCandidate& b) {
                  if (a.votes != b.votes) return a.votes > b.votes;
                  return a.score > b.score;
              });
    if (static_cast<int>(cands.size()) > max_results) cands.resize(max_results);
    out = std::move(cands);
    return out;
}

// ==================== 时序确认 ====================

/// 地点序列一致性: 最近 required 个地点两两距离 <= tol 才返回 true。
/// places 是每次查询得到的"最佳地点中心" (世界系)。没有里程计也能用:
/// 只要机器人没有在一帧内跨过 tol, 同一地点的世界坐标自然一致。
inline bool placeSequenceConsistent(const std::vector<Eigen::Vector3d>& places,
                                    int required, double tol) {
    if (required <= 1) return !places.empty();
    if (static_cast<int>(places.size()) < required) return false;
    const int start = static_cast<int>(places.size()) - required;
    const double t2 = std::max(0.0, tol) * std::max(0.0, tol);
    for (int i = start; i < static_cast<int>(places.size()); ++i) {
        for (int j = i + 1; j < static_cast<int>(places.size()); ++j) {
            if ((places[i] - places[j]).squaredNorm() > t2) return false;
        }
    }
    return true;
}

}  // namespace rosiwit_slam
