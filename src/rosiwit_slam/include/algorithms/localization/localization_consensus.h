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
#include <algorithm>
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
                                                bool trusted = false,
                                                bool corridor_2d_enabled = true) {
    if (elevator_mode) return AbsoluteGateMode::kFull;
    if (corridor_weak_mode) {
        // 长走廊独立 2D 开关: 只影响不可信 2D (AMCL/NDT); 可信反光贴绝对观测仍可按弱轴注入.
        if (!trusted && !corridor_2d_enabled) return AbsoluteGateMode::kIgnore;
        return AbsoluteGateMode::kWeakAxisOnly;
    }
    if (!trusted) return AbsoluteGateMode::kIgnore;
    return abs_strong ? AbsoluteGateMode::kFull : AbsoluteGateMode::kWeakAxisOnly;
}

/// 只有实际完整采纳的强锚才能豁免整帧判丢/种子复核.
/// 走廊弱轴注入只约束纵向, 不能把 m_abs_strong 置 true (2026-12-25 L05).
inline bool absoluteStrongAnchorApplies(bool abs_strong, AbsoluteGateMode gate) {
    return abs_strong && gate == AbsoluteGateMode::kFull;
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

/// 抗差协方差注入: 2D 绝对观测沿弱轴的新息过大时不设固定步长截断,
/// 而是按 Cauchy 权重平滑放大观测方差 R_eff = R * (1 + (innovation/scale)^2):
///   ESKF 增益 K=P/(P+R_eff) 自然随新息增大而降低, 多帧渐进收敛;
///   极远错锁 (如 300m) 方差被放大到极大, 几乎不移动位姿.
inline double robustAbsCovScale(double innovation, double scale) {
    if (!std::isfinite(innovation)) return 1.0;
    if (!(scale > 1e-6)) return 1.0;
    const double r = innovation / scale;
    return 1.0 + r * r;
}

/// 弱轴 2D 观测的协方差下限: mode1 走廊 hold 会让先验沿轴方差 P 持续增长,
/// 单用 R_eff = R*Cauchy 仍可能让 K=P/(P+R_eff) 顶到 gain_trans=0.6, 一次注入就
/// 跳 0.5~0.9m。按当前 P_along 反推所需 R 使沿轴单步增益不超过 gain_max,
/// 仍是协方差注入 (没有硬拒绝/固定步长), 只是承认 2D 沿廊观测本身很粗。
inline double weakAxisCovarianceFloor(double p_along, double gain_max) {
    if (!(p_along > 0.0) || !(gain_max > 0.0)) return 0.0;
    const double g = std::min(0.99, gain_max);
    return (1.0 / g - 1.0) * p_along;
}

// ==================== 长走廊纵向弱轴融合 (2026-12-23 重做) ====================
//
// 旧实现的问题:
//   1) 只对 2D 绝对位姿与当前 3D 位姿做差, 没有按观测时间对齐; 2D 估计滞后/冻结时,
//      残差随车运动持续增大并被当成"纵向误差"确认;
//   2) 确认后仍用无上限 Cauchy 方差放大 (现场 robust_scale=0.05), 1~2m 的真实残差
//      方差被放大 100~1800 倍, ESKF 增益只剩千分之几, 确认了也修不动;
//   3) 对 2D 与 3D 的运动是否一致没有任何检查, 2D 冻结期间会给出持续同向假残差;
//   4) 直接注入 6x6 各向异性 onAbsolute, 没有统一的单拍步长上限.
//
// 新实现:
//   - 用观测时刻的 3D 估计 (由调用方按 m_abs_time 插值) 计算沿轴残差;
//   - 检查相邻 2D 绝对观测的沿轴位移是否与 3D 估计位移一致 (motion gate), 拒收滞后/冻结源;
//   - 连续 confirm_frames 次同号且变化 <= consistency_m 才确认, 超大残差 (max_offset_m) 拒收;
//   - 确认后输出 (along, sigma, max_step) 交给 ESKF 的 onAxisObservation 做协方差更新;
//     鲁棒性由时序/运动/offset 门限负责, 不再用无上限方差放大把已确认观测压没;
//     单拍修正由 max_step 硬限幅 (仍无跳变).
struct WeakAxisLongitudinalConfig {
    int    confirm_frames = 2;          // 连续一致帧数
    double confirm_timeout_s = 2.5;     // 相邻样本最大间隔 (s)
    double consistency_m = 0.5;         // 相邻残差允许变化 (m)
    double max_offset_m = 2.0;          // > 此值的沿轴残差视为坏观测 (m)
    double min_sigma_m = 0.15;          // 观测 sigma 下限 (m)
    double max_step_m = 0.25;           // 单次确认更新的沿轴步长上限 (m)
    double motion_slack_m = 0.35;       // 2D 与 3D 位移差的固定容差 (m)
    double motion_ratio = 0.25;         // 2D 与 3D 位移差的相对容差 (按 |d_est|)
};

struct WeakAxisLongitudinalResult {
    bool   update = false;        // 本帧是否可注入 ESKF
    bool   motion_reject = false; // 2D 与 3D 位移不一致 (冻结/滞后/坏源)
    bool   offset_reject = false; // 沿轴残差超过 max_offset_m
    bool   duplicate_or_stale = false; // 重复/倒序时间戳, 未增加确认次数
    double along = 0.0;           // 沿轴残差 (m), 正值沿弱轴正方向
    double sigma = 0.0;           // 观测 sigma (m), 交给 onAxisObservation
    double max_step = 0.0;        // 单拍步长上限 (m)
    double axis_x = 0.0;          // 实际使用的弱轴 (已与上一帧对齐符号)
    double axis_y = 0.0;
    int    streak = 0;
};

class WeakAxisLongitudinalFilter {
public:
    void reset() {
        m_have_prev = false;
        m_prev_t = 0.0;
        m_prev_abs_x = m_prev_abs_y = 0.0;
        m_prev_est_x = m_prev_est_y = 0.0;
        m_have_axis = false;
        m_axis_x = m_axis_y = 0.0;
        m_valid = false;
        m_streak = 0;
        m_have_last_t = false;
        m_last_t = 0.0;
        m_prev_along = 0.0;
    }

    WeakAxisLongitudinalResult update(double t,
                                      double abs_x, double abs_y,
                                      double est_x, double est_y,
                                      double wx, double wy, double var_along,
                                      const WeakAxisLongitudinalConfig& cfg) {
        WeakAxisLongitudinalResult out;
        if (!std::isfinite(t) || !std::isfinite(abs_x) || !std::isfinite(abs_y) ||
            !std::isfinite(est_x) || !std::isfinite(est_y) ||
            !std::isfinite(var_along)) {
            reset();
            return out;
        }
        const double n = std::hypot(wx, wy);
        if (!(n > 1e-6) || !std::isfinite(wx) || !std::isfinite(wy)) {
            reset();
            return out;
        }
        const double ux = wx / n, uy = wy / n;
        // 先与上一帧轴对齐符号: 特征向量正负都合法, 反号会让有符号残差/点积判断失效.
        double ax = ux, ay = uy;
        if (m_have_axis) {
            const double sign_dot = ax * m_axis_x + ay * m_axis_y;
            if (sign_dot < 0.0) { ax = -ax; ay = -ay; }
        }
        out.axis_x = ax;
        out.axis_y = ay;
        // 走廊方向改变 (转弯/换走廊): 旧 streak/参考作废.
        if (m_have_axis && (ax * m_axis_x + ay * m_axis_y) < 0.985) {
            m_valid = false;
            m_streak = 0;
            m_have_prev = false;
        }
        m_have_axis = true;
        m_axis_x = ax;
        m_axis_y = ay;

        const double dx = abs_x - est_x;
        const double dy = abs_y - est_y;
        const double along = dx * ax + dy * ay;
        out.along = along;

        // 重复时间戳: 同一条消息被消费两次不能算两次证据, 也不能覆盖运动参考.
        if (m_have_last_t && t <= m_last_t + 1e-9) {
            if (t >= m_last_t - 1e-9) {
                out.duplicate_or_stale = true;
                out.streak = m_streak;
                return out;
            }
            // 时间轴倒退/重置: 清历史后把本帧当作新起点.
            m_have_prev = false;
            m_valid = false;
            m_streak = 0;
            m_prev_along = 0.0;
            m_have_last_t = false;
        }

        const double gate = (cfg.max_offset_m > 0.0 && std::isfinite(along) &&
                             std::fabs(along) > cfg.max_offset_m);
        if (gate) {
            m_valid = false;
            m_streak = 0;
            storePrev(t, abs_x, abs_y, est_x, est_y);
            out.offset_reject = true;
            out.along = along;
            out.streak = 0;
            return out;
        }

        // 2D 绝对源运动一致性: 2D 的沿轴位移应与同期 3D 估计的沿轴位移一致.
        if (m_have_prev && t > m_prev_t + 1e-6) {
            const double dt = t - m_prev_t;
            const double max_dt = std::max(cfg.confirm_timeout_s * 2.0, 3.0);
            if (dt <= max_dt) {
                const double d_abs = (abs_x - m_prev_abs_x) * ax + (abs_y - m_prev_abs_y) * ay;
                const double d_est = (est_x - m_prev_est_x) * ax + (est_y - m_prev_est_y) * ay;
                const double tol = std::max(0.05, cfg.motion_slack_m) +
                                   std::max(0.0, cfg.motion_ratio) * std::fabs(d_est);
                if (std::fabs(d_abs - d_est) > tol) {
                    m_valid = false;
                    m_streak = 0;
                    storePrev(t, abs_x, abs_y, est_x, est_y);
                    out.motion_reject = true;
                    out.along = along;
                    return out;
                }
            }
        }
        storePrev(t, abs_x, abs_y, est_x, est_y);

        bool consistent = false;
        if (m_valid && t >= m_last_t && (t - m_last_t) <= std::max(0.01, cfg.confirm_timeout_s)) {
            if (m_prev_along * along > 0.0 &&
                std::fabs(along - m_prev_along) <= std::max(0.01, cfg.consistency_m)) {
                consistent = true;
            }
        }
        m_streak = consistent ? (m_streak + 1) : 1;
        m_valid = true;
        m_have_last_t = true;
        m_last_t = t;
        m_prev_along = along;
        out.streak = m_streak;
        if (m_streak < std::max(1, cfg.confirm_frames)) return out;

        const double base = std::max(std::sqrt(std::max(0.0, var_along)),
                                     std::max(1e-6, cfg.min_sigma_m));
        out.along = along;
        out.sigma = base;
        out.max_step = std::max(0.0, cfg.max_step_m);
        out.update = true;
        return out;
    }

private:
    void storePrev(double t, double ax, double ay, double ex, double ey) {
        m_have_prev = true;
        m_prev_t = t;
        m_prev_abs_x = ax;
        m_prev_abs_y = ay;
        m_prev_est_x = ex;
        m_prev_est_y = ey;
    }

    bool   m_have_prev = false;
    double m_prev_t = 0.0;
    double m_prev_abs_x = 0.0, m_prev_abs_y = 0.0;
    double m_prev_est_x = 0.0, m_prev_est_y = 0.0;
    bool   m_have_axis = false;
    double m_axis_x = 0.0, m_axis_y = 0.0;
    bool   m_valid = false;
    int    m_streak = 0;
    bool   m_have_last_t = false;
    double m_last_t = 0.0;
    double m_prev_along = 0.0;
};

// ==================== 3D 匹配平移多帧一致性 ====================
//
// 长走廊/对称结构里 3D 配准沿廊可能有两个局部解, 单帧交替切换 (A,B,A,B...).
// 这里不加新门限/配置, 只用固定短窗口的时间一致性: 匹配残差 (match - guess)
// 与已确认残差一致就跟随; 若突然跳到另一处, 作为候选观察, 连续 3 帧都落在同一
// 候选附近才切换。未确认时不生成观测，先前的修正已包含在当前预测中。
class PlanarMatchConsensus {
public:
    // 比较的是已扣除运动预测的残差。走廊内突变超过 25 cm 时先等多帧确认。
    static constexpr double kAgreeMeters = 0.25;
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

    void cancelPending() {
        m_pending = false;
        m_pending_count = 0;
    }

    // 只判定是否采用当前观测，不合成观测，也不重复施加已融合的残差。
    bool confirm(double t, double gx, double gy, double cx, double cy) {
        const double dx = cx - gx;
        const double dy = cy - gy;
        if (!m_valid || (m_has_time &&
                         (t - m_last_t > kResetGapSec || t < m_last_t - kResetGapSec))) {
            force(t, gx, gy, cx, cy);
            return true;
        }
        if (t <= m_last_t) return false;
        m_last_t = t;
        m_has_time = true;
        if (std::hypot(dx - m_commit_x, dy - m_commit_y) <= kAgreeMeters) {
            m_commit_x = dx;
            m_commit_y = dy;
            cancelPending();
            return true;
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
            force(t, gx, gy, cx, cy);
            return true;
        }
        return false;
    }

    // 兼容需要保留上次确认坐标的调用方，候选期间不写输出参数。
    bool update(double t, double gx, double gy, double cx, double cy,
                double& ox, double& oy) {
        if (!confirm(t, gx, gy, cx, cy)) return false;
        ox = cx;
        oy = cy;
        return true;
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

// ==================== 不可信 2D 大修正的连续确认 (2026-12-25 E05/E09) ====================
//
// 电梯里 NDT/AMCL 的位姿协方差可以很小, 但近方形轿厢里旋转 90°/180° 的别名同样能解释扫描;
// 旧实现的大修正分支 (> reset_trans) 直接拿整份观测重锚, 把"不可信方向"和"不可信航向"也一起
// 拉走 (反例: X/Y sigma 0.05/0.8m, 残差 (1.2, 2.0) -> 方向门控只留 X, 重锚却把 Y 也拉了 2m).
// 现在: 大修正只注入通过方向门的分量, 且不可信来源要先过这里的确认 ——
//   - 每份观测必须是"锚点级" (strong: 各方向可信, 证据门在源头);
//   - 连续 confirm_frames 份独立观测 (时间戳递增, 间隔 <= confirm_timeout_s) 的残差一致;
//   - 2D 与 3D 的同期位移一致 (排除冻结/滞后的 2D 源; 容差同弱轴纵向融合).
struct AbsBigCorrectionInput {
    bool valid = false;      // 本帧有通过方向/时间检查、修正量 > reset_trans 的观测
    bool strong = false;     // 锚点级 (各方向可信)
    double x = 0.0;          // 观测位姿 (map 系)
    double y = 0.0;
    double est_x = 0.0;      // 观测时刻的估计 (map 系)
    double est_y = 0.0;
    double t = -1.0;         // 观测时间
};

class AbsBigCorrectionTracker {
public:
    void reset() {
        m_streak = 0;
        m_have_prev = false;
        m_prev_t = 0.0;
        m_prev_rx = m_prev_ry = 0.0;
        m_prev_x = m_prev_y = 0.0;
        m_prev_ex = m_prev_ey = 0.0;
    }

    int streak() const { return m_streak; }

    /// 推进一步. 返回 true = 已连续确认, 可以重锚 (只含通过方向/航向检查的分量).
    bool update(const AbsBigCorrectionInput& in, const WeakAxisLongitudinalConfig& cfg) {
        if (!in.valid) {
            reset();
            return false;
        }
        if (!in.strong) {
            // 跟踪级观测: 不累计确认, 但保留运动参考 (下一份锚点级观测仍要过运动门)
            m_streak = 0;
            return false;
        }
        if (!std::isfinite(in.t) || !std::isfinite(in.x) || !std::isfinite(in.y) ||
            !std::isfinite(in.est_x) || !std::isfinite(in.est_y)) {
            reset();
            return false;
        }
        // 重复/倒序时间戳: 同一条消息不算两份证据, 也不覆盖运动参考.
        if (m_have_prev && in.t <= m_prev_t + 1e-9) {
            if (in.t >= m_prev_t - 1e-9) return false;
            reset();
        }
        const double rx = in.x - in.est_x;
        const double ry = in.y - in.est_y;
        int streak = 1;
        if (m_have_prev) {
            const double dt = in.t - m_prev_t;
            const double d_res = std::hypot(rx - m_prev_rx, ry - m_prev_ry);
            const double d_obs_x = in.x - m_prev_x, d_obs_y = in.y - m_prev_y;
            const double d_est_x = in.est_x - m_prev_ex, d_est_y = in.est_y - m_prev_ey;
            const double d_motion = std::hypot(d_obs_x - d_est_x, d_obs_y - d_est_y);
            const double d_est = std::hypot(d_est_x, d_est_y);
            // 运动容差按观测间隔归一 (评审 I-4): motion_slack_m 是走廊 1 Hz 场景标定的"每秒"容差.
            // 固定 0.35m 在相隔 0.1s 的两份观测之间形同虚设 —— 2D 源冻结时车要在一帧里挪 0.35m
            // 以上才会被拒. 0.05m 的下限吸收低速/静止时的里程计与匹配噪声.
            const double tol = std::max(0.05, cfg.motion_slack_m * dt) +
                               std::max(0.0, cfg.motion_ratio) * d_est;
            const bool fresh = dt > 1e-6 && dt <= cfg.confirm_timeout_s;
            const bool consistent = d_res <= cfg.consistency_m && d_motion <= tol;
            if (fresh && consistent) {
                streak = m_streak + 1;
            }
        }
        m_streak = streak;
        m_have_prev = true;
        m_prev_t = in.t;
        m_prev_rx = rx;
        m_prev_ry = ry;
        m_prev_x = in.x;
        m_prev_y = in.y;
        m_prev_ex = in.est_x;
        m_prev_ey = in.est_y;
        return m_streak >= std::max(1, cfg.confirm_frames);
    }

private:
    int m_streak = 0;
    bool m_have_prev = false;
    double m_prev_t = 0.0;
    double m_prev_rx = 0.0, m_prev_ry = 0.0;
    double m_prev_x = 0.0, m_prev_y = 0.0;
    double m_prev_ex = 0.0, m_prev_ey = 0.0;
};

}  // namespace rosiwit_slam
