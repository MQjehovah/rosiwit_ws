// include/algorithms/localization/localization_consensus.h
//
// 匹配↔融合长期分歧判丢的平移新息口径 (纯函数, 便于单测).
//
// 背景 (2026-12-16, 14004361 走廊转弯处每次必丢):
//   长走廊里 3D 匹配沿走廊(弱轴)是退化的, 匹配器可给出 1.5~2m 的沿轴偏移而 fitness 仍 0.98;
//   融合 trans_update_mode=1 故意不采纳弱轴分量 (dir_gain_weak=0), 所以融合位姿与匹配位姿的
//   原始总平移差会长期 >1.0m. 旧 consensus 拿总新息判"匹配与融合分歧"连续 30 帧 -> LOST.
//   弱轴不可观测时应剔除弱轴分量, 只用可观测(垂直)方向的新息判分歧; 真实横向/航向错位仍会判丢.
#pragma once
#include <cmath>

namespace rosiwit_slam {

/// 共识检查用的有效平移新息 (m).
/// ignore_weak=true 且弱方向有效时, 从 (dx,dy) 中投影掉弱方向分量, 只返回垂直方向新息.
inline double consensusTranslationInnovation(double dx, double dy,
                                             double weak_x, double weak_y,
                                             bool ignore_weak) {
    const double norm = std::hypot(dx, dy);
    if (!ignore_weak) return norm;
    const double wnorm = std::hypot(weak_x, weak_y);
    if (!(wnorm > 1e-6)) return norm;
    const double wx = weak_x / wnorm, wy = weak_y / wnorm;
    const double along = dx * wx + dy * wy;
    return std::hypot(dx - along * wx, dy - along * wy);
}

// ==================== 2D 绝对观测参与 3D 的走廊门控 ====================
//
// 实车 14004361 (2026-12-17): 普通区域里 AMCL 仍以 1Hz 注入；其协方差一个方向紧、另一个方向松，
// 原 normal_feed 只看"至少一个方向紧"就放行，加上核心 absolute.sigma_max=1.0，松方向也被采纳，
// 持续把 3D 位姿沿走廊拉到 AMCL 的偏移解 (进入禁行区/虚拟墙, 导航无法规划).
//
// 录包回放 (loc_14003AO7_20261207.bag, 2026-12-17): 里程计约 458s 处 AMCL 粒子塌缩到沿廊偏 1.8m 的
// 错误解 (sd≈0.05m, yaw sd≈2°), "强锚" 分支把它当作绝对真值直接重锚核心 -> 1.84m 跳变.
// 因此普通区域连"强锚"也不能重锚, 2D 只在长走廊退化方向参与.
// 规则:
//   - 电梯 2D 主模式: 保持完整观测;
//   - 3D 处于长走廊退化模式: 只允许沿 3D 弱轴的平移修正 (2D 不修横向/航向);
//   - 其他普通区域: 2D 可忽略所有绝对观测 (即使协方差很小/强锚);
//     可信来源 (反光贴地标) 普通区域非强锚只沿弱轴拉回, 强锚才完整观测.
enum class AbsoluteGateMode { kIgnore, kWeakAxisOnly, kFull };

inline AbsoluteGateMode absoluteObservationGate(bool abs_strong, bool elevator_mode,
                                                bool corridor_weak_mode,
                                                bool trusted = false) {
    if (elevator_mode) return AbsoluteGateMode::kFull;
    if (corridor_weak_mode) return AbsoluteGateMode::kWeakAxisOnly;
    if (!trusted) return AbsoluteGateMode::kIgnore;
    return abs_strong ? AbsoluteGateMode::kFull : AbsoluteGateMode::kWeakAxisOnly;
}

/// 把平移修正 (dx,dy) 投影到弱轴 (wx,wy) 上; 弱轴无效时输出 0 并返回 false.
inline bool projectTranslationOntoAxis(double dx, double dy, double wx, double wy,
                                       double& ox, double& oy) {
    ox = 0.0;
    oy = 0.0;
    const double n = std::hypot(wx, wy);
    if (!(n > 1e-6)) return false;
    const double ux = wx / n, uy = wy / n;
    const double along = dx * ux + dy * uy;
    ox = along * ux;
    oy = along * uy;
    return true;
}

// ==================== 3D 匹配平移多帧一致性 ====================
//
// 长走廊/对称结构里 3D 配准沿廊可能有两个局部解, 单帧交替切换 (A,B,A,B...).
// 这里不加新门限/配置, 只用固定短窗口的时间一致性: 匹配残差 (match - guess)
// 与已确认残差一致就跟随; 若突然跳到另一处, 作为候选观察, 连续 3 帧都落在同一
// 候选附近才切换 (确认), 期间输出沿用已确认残差 + 当前 guess 运动预测 -> 不来回跳.
class PlanarMatchConsensus {
public:
    static constexpr double kAgreeMeters = 0.50;   // 残差一致容差 (实现细节, 非配置门限)
    static constexpr int    kConfirmFrames = 3;    // 新解连续确认帧数
    static constexpr double kResetGapSec = 0.5;    // 断帧/重定位后重新起算

    void reset() {
        m_valid = false;
        m_pending = false;
        m_pending_count = 0;
        m_has_time = false;
    }

    void force(double t, double gx, double gy, double cx, double cy) {
        m_valid = true;
        m_commit_x = cx - gx;
        m_commit_y = cy - gy;
        m_pending = false;
        m_pending_count = 0;
        m_last_t = t;
        m_has_time = true;
    }

    void update(double t, double gx, double gy, double cx, double cy,
                double& ox, double& oy) {
        const double dx = cx - gx;
        const double dy = cy - gy;
        if (!m_valid || (m_has_time &&
                         (t - m_last_t > kResetGapSec || t < m_last_t - kResetGapSec))) {
            force(t, gx, gy, cx, cy);
            ox = cx;
            oy = cy;
            return;
        }
        m_last_t = t;
        m_has_time = true;
        if (std::hypot(dx - m_commit_x, dy - m_commit_y) <= kAgreeMeters) {
            m_commit_x = dx;
            m_commit_y = dy;
            m_pending = false;
            m_pending_count = 0;
            ox = cx;
            oy = cy;
            return;
        }
        if (m_pending && std::hypot(dx - m_pend_x, dy - m_pend_y) <= kAgreeMeters) {
            ++m_pending_count;
            m_pend_x = dx;
            m_pend_y = dy;
        } else {
            m_pending = true;
            m_pending_count = 1;
            m_pend_x = dx;
            m_pend_y = dy;
        }
        if (m_pending_count >= kConfirmFrames) {
            m_commit_x = dx;
            m_commit_y = dy;
            m_pending = false;
            m_pending_count = 0;
            ox = cx;
            oy = cy;
            return;
        }
        // 候选未确认: 保持已确认残差, 随当前 guess 运动预测输出.
        ox = gx + m_commit_x;
        oy = gy + m_commit_y;
    }

private:
    bool m_valid = false;
    double m_commit_x = 0.0;
    double m_commit_y = 0.0;
    bool m_pending = false;
    int m_pending_count = 0;
    double m_pend_x = 0.0;
    double m_pend_y = 0.0;
    double m_last_t = 0.0;
    bool m_has_time = false;
};

}  // namespace rosiwit_slam
