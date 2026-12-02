// include/algorithms/localization/landmark/longitudinal_signature.h
//
// 长走廊"沿弱轴"的一维签名与相关 (2026-12-01).
//
// 做法: 把目标/扫描按弱轴投影成 1D 直方图 (占用密度 + 反射率), 在窗口内做
// 零均值归一化互相关 (ZNCC), 峰位就是沿轴偏移。门框/立柱/反光板/地面接缝
// 会在 1D 上形成尖峰; 峰不唯一或对比度不足时返回 ok=false, 上层不使用。
//
// 纯 Eigen/std, 无 PCL/ROS/文件; 全部内存态。
#pragma once

#include <Eigen/Eigen>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace rosiwit_slam {

struct LongitudinalSignatureConfig {
    double bin_m = 0.10;             // 直方图 bin (m)
    double window_m = 25.0;          // 以当前位姿为中心的单侧窗口 (m)
    bool   use_intensity = true;     // 反射率通道 (目标没有反射率时自动跳过)
    double intensity_weight = 0.4;   // 反射率通道权重 (占用通道 = 1 - 该值)
    double search_radius_m = 3.0;    // 沿轴搜索半径 (m)
    double min_score = 0.45;         // 接受的最低 ZNCC
    double min_margin = 0.12;        // 最高分 - 次高峰 (排除 ±0.5m 邻域)
    double min_overlap = 0.35;       // 最小重叠比例 (相对窗口长度)
};

struct LongitudinalSignature {
    double origin = 0.0;             // bin 0 的世界坐标 (沿轴)
    double bin = 0.1;
    std::vector<float> occ;          // 占用密度
    std::vector<float> intensity;    // 平均反射率 (无数据时为空)
    bool has_intensity = false;
    size_t points = 0;
};

inline LongitudinalSignature buildLongitudinalSignature(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<float>* intensity,
        const Eigen::Vector3d& axis,
        double center_s,
        const LongitudinalSignatureConfig& cfg) {
    LongitudinalSignature sig;
    sig.bin = std::max(0.02, cfg.bin_m);
    const double window = std::max(sig.bin * 4.0, cfg.window_m);
    const int n = std::max(8, static_cast<int>(std::llround(2.0 * window / sig.bin)));
    sig.origin = center_s - window;
    sig.occ.assign(static_cast<size_t>(n), 0.0f);
    std::vector<float> isum(static_cast<size_t>(n), 0.0f);
    std::vector<int> icnt(static_cast<size_t>(n), 0);
    sig.intensity.assign(static_cast<size_t>(n), 0.0f);
    float imax = 0.0f;
    for (size_t k = 0; k < points.size(); ++k) {
        const auto& p = points[k];
        if (!p.allFinite()) continue;
        const double s = p.dot(axis);
        const int i = static_cast<int>(std::floor((s - sig.origin) / sig.bin));
        if (i < 0 || i >= n) continue;
        sig.occ[static_cast<size_t>(i)] += 1.0f;
        ++sig.points;
        if (intensity && k < intensity->size()) {
            const float v = (*intensity)[k];
            if (std::isfinite(v) && v > 0.0f) {
                isum[static_cast<size_t>(i)] += v;
                ++icnt[static_cast<size_t>(i)];
                imax = std::max(imax, v);
            }
        }
    }
    if (intensity && imax > 1e-6f) {
        sig.has_intensity = true;
        for (int i = 0; i < n; ++i) {
            if (icnt[static_cast<size_t>(i)] > 0) {
                sig.intensity[static_cast<size_t>(i)] =
                    isum[static_cast<size_t>(i)] / static_cast<float>(icnt[static_cast<size_t>(i)]);
            }
        }
    } else {
        sig.intensity.clear();
    }
    return sig;
}

struct LongitudinalMatch {
    bool   ok = false;
    double offset = 0.0;      // 沿轴修正量 (m): 当前位姿 + offset*axis 对齐目标
    double score = 0.0;       // 最高 ZNCC
    double second = -1.0;     // 次高分 (<0 = 没有)
    double overlap = 0.0;     // 峰位重叠比例
    double sigma = 0.0;       // 沿轴不确定度 (m)
    int    shift_bins = 0;
    const char* reason = "";  // ok|boundary|score|margin|overlap|size
};

namespace longitudinal_detail {

inline double zncc(const std::vector<float>& a, const std::vector<float>& b,
                   int n, int k, int* count_out) {
    // score(k) = Σ a[i] * b[i-k]  (b 右移 k)
    const int lo = std::max(0, k);
    const int hi = std::min(n, n + k);
    const int cnt = hi - lo;
    if (count_out) *count_out = cnt;
    if (cnt < 4) return 0.0;
    double sa = 0.0, sb = 0.0, saa = 0.0, sbb = 0.0, sab = 0.0;
    for (int i = lo; i < hi; ++i) {
        const double x = a[static_cast<size_t>(i)];
        const double y = b[static_cast<size_t>(i - k)];
        sa += x; sb += y; saa += x * x; sbb += y * y; sab += x * y;
    }
    const double inv = 1.0 / static_cast<double>(cnt);
    const double ma = sa * inv, mb = sb * inv;
    const double va = saa - cnt * ma * ma;
    const double vb = sbb - cnt * mb * mb;
    if (va <= 1e-12 || vb <= 1e-12) return 0.0;
    const double cov = sab - cnt * ma * mb;
    return cov / std::sqrt(va * vb);
}

}  // namespace longitudinal_detail

inline LongitudinalMatch correlateLongitudinal(const LongitudinalSignature& map_sig,
                                               const LongitudinalSignature& scan_sig,
                                               const LongitudinalSignatureConfig& cfg) {
    LongitudinalMatch out;
    const int n = static_cast<int>(map_sig.occ.size());
    out.reason = "size";
    if (n < 8 || static_cast<int>(scan_sig.occ.size()) != n) return out;
    if (std::fabs(map_sig.bin - scan_sig.bin) > 1e-9 ||
        std::fabs(map_sig.origin - scan_sig.origin) > 1e-6) {
        return out;
    }
    const int K = std::min(n - 1, static_cast<int>(std::llround(cfg.search_radius_m / map_sig.bin)));
    if (K < 2) return out;

    const bool use_int = cfg.use_intensity && map_sig.has_intensity && scan_sig.has_intensity &&
                         !map_sig.intensity.empty() && !scan_sig.intensity.empty() &&
                         static_cast<int>(map_sig.intensity.size()) == n &&
                         static_cast<int>(scan_sig.intensity.size()) == n;
    const double wi = use_int ? std::max(0.0, std::min(0.9, cfg.intensity_weight)) : 0.0;
    const double wo = 1.0 - wi;

    std::vector<double> score(static_cast<size_t>(2 * K + 1), -2.0);
    std::vector<int> overlap(static_cast<size_t>(2 * K + 1), 0);
    int best_k = 0;
    double best = -2.0;
    for (int k = -K; k <= K; ++k) {
        int cnt = 0;
        const double occ = longitudinal_detail::zncc(map_sig.occ, scan_sig.occ, n, k, &cnt);
        // 重叠窗口太短时不可信
        if (static_cast<double>(cnt) / static_cast<double>(n) < cfg.min_overlap) {
            continue;
        }
        double s = occ;
        if (use_int) {
            const double inten = longitudinal_detail::zncc(map_sig.intensity, scan_sig.intensity,
                                                           n, k, nullptr);
            s = wo * occ + wi * inten;
        }
        score[static_cast<size_t>(k + K)] = s;
        overlap[static_cast<size_t>(k + K)] = cnt;
        if (s > best) { best = s; best_k = k; }
    }
    if (best < -1.0) { out.reason = "overlap"; return out; }
    out.score = best;
    out.shift_bins = best_k;
    out.overlap = static_cast<double>(overlap[static_cast<size_t>(best_k + K)]) /
                  static_cast<double>(n);
    out.offset = best_k * map_sig.bin;

    // 次高峰: 排除主峰 ±0.5m 邻域, 避免同一个宽峰的肩部被当成第二峰。
    const int suppress = std::max(1, static_cast<int>(std::llround(0.5 / map_sig.bin)));
    double second = -1.0;
    for (int k = -K; k <= K; ++k) {
        if (std::abs(k - best_k) <= suppress) continue;
        const double s = score[static_cast<size_t>(k + K)];
        if (s > second) second = s;
    }
    out.second = second;

    // 主峰落在搜索边界: 无法判断峰位, 拒绝。
    if (best_k <= -K || best_k >= K) { out.reason = "boundary"; return out; }
    if (best < cfg.min_score) { out.reason = "score"; return out; }
    if (second > -1.0 && best - second < cfg.min_margin) { out.reason = "margin"; return out; }

    // 抛物线拟合估计峰宽 -> sigma (m)
    const double ym = score[static_cast<size_t>(best_k - 1 + K)];
    const double y0 = score[static_cast<size_t>(best_k + K)];
    const double yp = score[static_cast<size_t>(best_k + 1 + K)];
    const double a = 0.5 * (ym + yp) - y0;
    if (a < -1e-6) {
        const double sb = std::sqrt(-1.0 / (2.0 * a));   // bins
        out.sigma = std::max(0.5 * map_sig.bin,
                             std::min(2.0, sb * map_sig.bin));
    } else {
        out.sigma = 0.15;   // 峰不尖: 保守
    }
    out.ok = true;
    out.reason = "ok";
    return out;
}

}  // namespace rosiwit_slam
