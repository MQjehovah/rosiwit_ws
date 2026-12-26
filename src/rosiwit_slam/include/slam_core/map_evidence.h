// include/slam_core/map_evidence.h
//
// 工作图证据内核（2026-12-26，任务书 2.2）。
//
// W 是累计证据分数，公开刻度是 0～1：模型、配置解析后的参数、回调、缓存和匹配输入全部用它。
// 255 格的整数运算只存在于这个头文件和旧格式适配代码里，这样归一化前后旧算法的每一个决策才能
// 逐格相同（128/255 连扣 16 次 8/255 精确归零，255/255 需要 32 次）。
//
// 这里只有纯函数：不依赖 PCL、Eigen、配置结构、线程和流水线。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rosiwit_slam {
namespace map_evidence {

constexpr int kMaxTicks = 255;                   // 饱和上限（格）
constexpr float kTickUnit = 1.0f / 255.0f;       // 一格
constexpr float kMaxW = 1.0f;                    // 饱和上限

// 旧刻度里的几个命名数值，换成 0～1。旧配置里显式的 1 表示 1/255，与新配置里显式的 1.0 严格区分。
constexpr float kBaseMatchFloor = 64.0f / 255.0f;    // 旧 64：底图点进匹配目标的下限
constexpr float kDefaultBaseW = 128.0f / 255.0f;     // 旧 128：base_voxel_w 的类默认
constexpr float kDefaultAnchorW = 128.0f / 255.0f;   // 旧 128：persistency_anchor 的类默认
constexpr float kDefaultMatchWMin = 128.0f / 255.0f; // 旧 128：match_w_min 的类默认
constexpr float kDefaultTargetWMin = 16.0f / 255.0f; // 旧 16：target_w_min 的类默认
constexpr float kOneTickGain = 1.0f / 255.0f;        // 无配置时的满票
constexpr float kStaticMarkW = 128.0f / 255.0f;      // kStatic 标记线（此前写死的 128）
constexpr float kLegacyScale = 255.0f;               // 仅用于调试点云的对外刻度

// ---- 距离衰减（ELite 式 5/6；原 OverlayMapMaintainer::evidenceStep 原样搬入，公式和取整次序不变）----
constexpr double kEliteAlpha = 0.5;
constexpr double kEliteBeta = 0.1;
constexpr double kFullLogit = 2.1972245773362196;    // logit(0.9) = ln 9：x = 0 时的一票（满强度）

// w×255 离整数在浮点往返误差以内时按整数格处理，避免 127.99999 被当成非整数。
constexpr double kTickSnapTol = 1e-3;

/// 合法的 W：有限且 0 <= w <= 1。
inline bool isUnitW(float w) { return std::isfinite(w) && w >= 0.0f && w <= kMaxW; }

/// 格数换成 W（先夹到 0～255）。
inline float ticksToW(int ticks) {
    return static_cast<float>(std::min(kMaxTicks, std::max(0, ticks))) / 255.0f;
}

/// W 换成格数；不是合法的 W 时返回 −1。
inline int wToTicks(float w) {
    if (!isUnitW(w)) return -1;
    return static_cast<int>(std::lround(static_cast<double>(w) * 255.0));
}

/// 0～1 的满票换算成格数；非有限或不大于 0 返回 0。
inline int gainTicks(double gain01) {
    if (!std::isfinite(gain01) || gain01 <= 0.0) return 0;
    return static_cast<int>(std::lround(gain01 * 255.0));
}

/// 一票的强度（格）：f(x) = 0.5·(1 − e^(−x²/σ²)) + 0.1，x ≥ 1.2σ 时归零；
/// 返回 lround(gain · log((1 − f) / f) / log 9)。
inline int stepTicks(double x, double sigma, int gain_ticks) {
    if (!(sigma > 0.0) || !(x >= 0.0) || !(x < 1.2 * sigma)) return 0;
    const double u2 = (x / sigma) * (x / sigma);
    const double f = kEliteAlpha * (1.0 - std::exp(-u2)) + kEliteBeta;
    if (f >= kEliteAlpha) return 0;
    return static_cast<int>(std::lround(gain_ticks * std::log((1.0 - f) / f) / kFullLogit));
}

/// 一次正票（命中）。W 非法或步长不为正时原样返回。
/// 整数格：min(255, 格数 + 步长)。旧图里的非整数 W 沿用旧规则：min(255, int(w×255) + 步长)。
inline float applyHit(float w, int step_ticks) {
    if (!isUnitW(w) || step_ticks <= 0) return w;
    const double wo = static_cast<double>(w) * 255.0;
    const double nearest = std::floor(wo + 0.5);
    if (std::fabs(wo - nearest) <= kTickSnapTol)
        return ticksToW(std::min(kMaxTicks, static_cast<int>(nearest) + step_ticks));
    return ticksToW(std::min(kMaxTicks, static_cast<int>(wo) + step_ticks));
}

/// 一次负票（穿透）。W 非法或步长不为正时原样返回；减到 0 以下归零（判死）。
/// 整数格：max(0, 格数 − 步长)。旧图里的非整数 W 沿用旧规则：浮点减步长再饱和，小数保留。
inline float applyFree(float w, int step_ticks) {
    if (!isUnitW(w) || step_ticks <= 0) return w;
    const double wo = static_cast<double>(w) * 255.0;
    const double nearest = std::floor(wo + 0.5);
    if (std::fabs(wo - nearest) <= kTickSnapTol)
        return ticksToW(std::max(0, static_cast<int>(nearest) - step_ticks));
    const double nw = wo - step_ticks;
    return nw > 0.0 ? static_cast<float>(nw) / 255.0f : 0.0f;
}

/// 门限比较：直接比较规范化后的浮点值。旧代码先截断成整数再比，对整数门限两者等价。
inline bool passesGate(float w, double threshold01) {
    return isUnitW(w) && static_cast<double>(w) >= threshold01;
}

}  // namespace map_evidence
}  // namespace rosiwit_slam
