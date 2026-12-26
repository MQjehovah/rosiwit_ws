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

// ====================================================================================================
// 变化率 V、占空状态位、资格（任务书 2.1、5.1、5.2；2026-12-27，P3）。
// V 表示同一表面在相邻两次可信访问之间改变占空状态的倾向：每次可信比较 v ← r·v + (1−r)·[翻转]，
// r = 2^(−1/H)。未观察、等待、遮挡、丢帧、重启都不推动衰减。状态位的取值与 VoxelMeta 的常量相同（map_model.h 里有 static_assert）。
// ====================================================================================================

constexpr uint8_t kOccStateMask = 0x30;     // 上次可信占空状态（两位）
constexpr uint8_t kOccEmpty     = 0x10;     // 上次为空
constexpr uint8_t kOccOccupied  = 0x20;     // 占据待复核
constexpr uint8_t kOccConfirmed = 0x30;     // 连续占据
constexpr uint8_t kVolatileFlag = 0x40;     // 确认易变（带滞回），与 kDynamic 分开
constexpr uint8_t kNovelFlag    = 0x08;     // 新提交点
constexpr uint8_t kDeadFlag     = 0x02;
constexpr uint8_t kDropFlag     = 0x80;     // 仅用于压缩

constexpr double kVolatilityHalfLife = 8.0;   // 有效比较次数的半衰期（任务书 5.1）
constexpr float  kVolatilityEnter    = 0.6f;  // V 到这里确认易变
constexpr float  kVolatilityExit     = 0.2f;  // V 回到这里（且多方向一致）解除易变
constexpr double kVolatilityRangeM   = 15.0;  // 学习半径（米）：只统计这个距离内的证据（计划阶段定）

enum class OccState : uint8_t { Unknown = 0, Empty = 1, Occupied = 2, Confirmed = 3 };

/// 状态位 → 枚举；两位的其它取值按未知。
inline OccState decodeState(uint8_t flags) {
    switch (flags & kOccStateMask) {
        case kOccEmpty:     return OccState::Empty;
        case kOccOccupied:  return OccState::Occupied;
        case kOccConfirmed: return OccState::Confirmed;
        default:            return OccState::Unknown;
    }
}

/// 枚举 → 状态位（已含位值，用掩码写回：flags = (flags & ~kOccStateMask) | encodeState(s)）。
inline uint8_t encodeState(OccState s) {
    switch (s) {
        case OccState::Empty:     return kOccEmpty;
        case OccState::Occupied:  return kOccOccupied;
        case OccState::Confirmed: return kOccConfirmed;
        default:                  return 0;
    }
}

/// 进入 V 更新前，待复核和已复核都解释为占据。
inline bool stateOccupied(OccState s) { return s == OccState::Occupied || s == OccState::Confirmed; }

struct VParams {
    double half_life = kVolatilityHalfLife;
    float enter = kVolatilityEnter;
    float exit = kVolatilityExit;
    /// 半衰期有限且 > 0；0 <= exit < enter <= 1。
    bool valid() const {
        return std::isfinite(half_life) && half_life > 0.0 && std::isfinite(enter) && std::isfinite(exit) &&
               exit >= 0.0f && exit < enter && enter <= 1.0f;
    }
};

/// 一次访问结论之后的状态。changed = 相对输入（v、状态位、易变位）有任何变化。
struct VStep {
    float v = 0.5f;
    OccState state = OccState::Unknown;
    bool volatile_flag = false;
    bool changed = false;
};

/// 任务书 5.1 的递推。observed 只有 Empty / Occupied 合法；V 非法、参数非法、observed 为 Unknown / Confirmed
/// 时什么都不改（changed = false）。consistent 是“多方向一致”，只在解除易变时用到。
/// 衰减系数用 double 算，每一步的结果存成 float（内存与文件都是 float）。
inline VStep stepVolatility(uint8_t flags, float v, OccState observed, bool consistent, const VParams& p) {
    VStep out;
    out.v = v;
    out.state = decodeState(flags);
    out.volatile_flag = (flags & kVolatileFlag) != 0;
    if (!p.valid() || !isUnitW(v) || (observed != OccState::Empty && observed != OccState::Occupied)) return out;

    const OccState old = out.state;
    const bool now_occupied = observed == OccState::Occupied;
    double next_v = 0.5;                                    // 未知：首次结论只建立参照
    if (old != OccState::Unknown) {
        const bool flipped = stateOccupied(old) != now_occupied;
        const double r = std::exp2(-1.0 / p.half_life);
        const double nv = r * static_cast<double>(v) + (1.0 - r) * (flipped ? 1.0 : 0.0);
        next_v = std::min(1.0, std::max(0.0, nv));
    }
    OccState next_state;
    if (!now_occupied)                                     next_state = OccState::Empty;
    else if (old == OccState::Occupied || old == OccState::Confirmed) next_state = OccState::Confirmed;
    else                                                   next_state = OccState::Occupied;

    const float fv = static_cast<float>(next_v);
    bool vol = out.volatile_flag;
    if (fv >= p.enter)                       vol = true;
    else if (fv <= p.exit && consistent)     vol = false;

    out.changed = fv != v || next_state != old || vol != out.volatile_flag;
    out.v = fv;
    out.state = next_state;
    out.volatile_flag = vol;
    return out;
}

enum class Eligibility : uint8_t { Dead = 0, Unmatchable = 1, Matchable = 2, Anchor = 3 };

/// 任务书 5.2 的资格表。加载、运行时、重建、导出都用这一个判据。
///   存活：W 合法且 > 0，无 kDead / kDrop；
///   可匹配：底图 W >= 64/255，新点 W >= max(64/255, commit_min_w)，isolate_volatile 时没有 kVolatile；
///   学习锚：可匹配，W >= anchor_min_w，V <= exit，状态连续占据，不是易变点，没有冲突。
/// isolate_volatile 只在 volatility_mode = apply 时为真（off / observe 不用 V 调整匹配）。
inline Eligibility classify(uint8_t flags, float w, float v, float commit_min_w, float anchor_min_w,
                            const VParams& p, bool isolate_volatile, bool conflict) {
    if ((flags & (kDeadFlag | kDropFlag)) != 0 || !isUnitW(w) || w <= 0.0f) return Eligibility::Dead;
    bool ok = passesGate(w, kBaseMatchFloor);
    if (ok && (flags & kNovelFlag) != 0 && commit_min_w > 0.0f && w < commit_min_w) ok = false;
    if (ok && isolate_volatile && (flags & kVolatileFlag) != 0) ok = false;
    if (!ok) return Eligibility::Unmatchable;
    if (conflict || (flags & kVolatileFlag) != 0) return Eligibility::Matchable;
    if (!passesGate(w, anchor_min_w) || !(v <= p.exit) || decodeState(flags) != OccState::Confirmed)
        return Eligibility::Matchable;
    return Eligibility::Anchor;
}

/// 诊断量 Q = W·(1−V)²（任务书 5.2）。未学习的点（状态不是连续占据）为 0：不计入学习锚统计。
inline float anchorQ(float w, uint8_t flags, float v) {
    if (decodeState(flags) != OccState::Confirmed || !isUnitW(w) || !isUnitW(v)) return 0.0f;
    const float q = 1.0f - v;
    return w * q * q;
}

/// 继承一个已确认的 V 时（已删位置同层复现，任务书 5.1“删除与复现”）易变位该是什么：没有本次结论，
/// 谈不上“多方向一致”，只按 V 落在哪一段 —— 到了 enter 置位，回到 exit 及以下清除，中间保持原样。
inline bool inheritedVolatileFlag(float v, bool previous, const VParams& p) {
    if (!p.valid() || !isUnitW(v)) return previous;
    if (v >= p.enter) return true;
    if (v <= p.exit) return false;
    return previous;
}

}  // namespace map_evidence
}  // namespace rosiwit_slam
