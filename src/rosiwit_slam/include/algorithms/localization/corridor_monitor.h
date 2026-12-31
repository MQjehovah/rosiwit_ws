// include/algorithms/localization/corridor_monitor.h
//
// 长走廊"模式"判定 (2026-11-30).
//
// 为什么不是"fit 掉了就判丢": 长走廊里两面平行墙始终对得上, fitness 一直 0.9+,
// 节点一直 LOCALIZED, 但纵向自由度没有任何约束 —— 误差静默累积。
// 这里用匹配信息矩阵给出的方向性退化 (trans_ratio + 弱方向) 与"沿弱轴累计位移"
// 共同判定进入走廊模式; 进入后上层才允许做沿轴搜索、并禁止退化帧写图。
//
// 本文件是纯逻辑 (Eigen + std), 不含 PCL/ROS, 便于离线单测与回放。
//
// 语义:
//   Normal   —— 几何可观
//   Suspect  —— 连续 N 帧方向性退化
//   Corridor —— Suspect 且沿弱轴已累计走够 enter_travel_m
// 退出: 连续 exit_frames 帧 trans_ratio >= ratio_exit (滞回, 防阈值抖动);
//       或拿到绝对锚 (反光板/重定位) 时把累计量清零。
#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>

namespace rosiwit_slam {

enum class CorridorState { Normal = 0, Suspect = 1, Corridor = 2 };

struct CorridorConfig {
    bool   enabled = true;
    double ratio_enter = 0.06;     // trans_ratio 低于此判"方向性退化"
    int    suspect_frames = 10;    // 连续退化帧数 -> Suspect
    double enter_travel_m = 2.0;   // 退化期间沿弱轴累计位移 -> Corridor
    double ratio_exit = 0.15;      // trans_ratio 高于此算"恢复可观"
    int    exit_frames = 10;       // 连续恢复帧数 -> Normal
    double max_step_m = 3.0;       // 单帧位移超过此值按"跳变/换图"处理, 不累计
    double min_dir_xy = 0.2;       // 弱方向投到地面后的最小模长, 否则沿用上一次
    // 弱方向绝对不确定度 (m) 下限: >0 时, 除 trans_ratio 低之外还要求沿轴确实
    // "不知道自己在哪" (sigma_axis 大) 才判退化 —— 避免墙密的小房间里 ratio 低
    // 但绝对精度仍然很好时误入走廊模式。<=0 = 只看 ratio (旧行为)。
    double sigma_axis_enter = 0.0;
    double exit_verify_s = 0.0;   // 连续可信观测窗口，0 保留原退出条件
};

struct CorridorInput {
    bool   converged = false;
    double trans_ratio = 1.0;                    // λmin/λmax (平移块); 1=各向同性/未算
    bool   trans_valid = false;                  // trans_ratio 是否真的算过; false 时不能当恢复证据
    Eigen::Vector3d weak_dir = Eigen::Vector3d::UnitX();   // 弱方向 (世界系, 3D)
    double time = 0.0;
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();  // 世界系位姿 (累计位移用)
    bool   exit_observation_ok = false;
    bool   axis_verified = false;
    bool   axis_conflict = false;
    bool   abs_anchor = false;                   // 本帧拿到绝对观测 (反光板/重定位)
    double sigma_axis = -1.0;                    // 弱方向标准差 (m); <0 = 未计算
};

struct CorridorOutput {
    CorridorState state = CorridorState::Normal;
    bool   axis_valid = false;
    bool   verifying_exit = false;
    bool   exit_failed = false;
    bool   entered = false;        // 本次 update 刚进入 Corridor
    bool   exited = false;         // 本次 update 刚回到 Normal
    bool   degenerate = false;     // 本帧方向性退化
    int    degenerate_frames = 0;  // 连续退化帧数
    double axis_travel = 0.0;      // 退化期间沿弱轴累计位移 (m, 单调)
    double since_anchor_m = 0.0;   // 距上次"可观帧/绝对锚"的累计位移 (m)
    double dir_x = 1.0, dir_y = 0.0;   // 弱轴地面方向 (单位向量)
};

class CorridorMonitor {
public:
    void configure(const CorridorConfig& cfg) { m_cfg = cfg; }

    void reset() {
        m_state = CorridorState::Normal;
        m_have_prev = false;
        m_prev_pos.setZero();
        m_dir = Eigen::Vector2d(1.0, 0.0);
        m_axis_valid = false;
        resetExit();
        m_travel = 0.0;
        m_since_anchor = 0.0;
        m_deg_frames = 0;
        m_good_frames = 0;
    }

    /// 拿到一次锚 (走廊沿轴重锁 / 大绝对修正) 但**不退出**走廊:
    /// 只清累计量与计数, 保留当前状态 —— 仍处在退化区时不要因为一次重锁
    /// 就重新打开写图/联合目标 (否则随后 2m 的退化段又会被自证写进去)。
    void onAnchor() {
        resetExit();
        m_have_prev = false;
        m_travel = 0.0;
        m_since_anchor = 0.0;
        m_deg_frames = 0;
        m_good_frames = 0;
    }

    CorridorOutput update(const CorridorInput& in) {
        CorridorOutput out;
        out.state = m_state;
        out.axis_valid = m_axis_valid;
        out.dir_x = m_dir.x();
        out.dir_y = m_dir.y();
        out.axis_travel = m_travel;
        out.since_anchor_m = m_since_anchor;

        if (!m_cfg.enabled) return out;
        // 非有限输入不能用于连续验证。
        if (!in.pos.allFinite() || !in.weak_dir.allFinite() || !std::isfinite(in.trans_ratio) ||
            !std::isfinite(in.time)) {
            m_good_frames = 0;
            resetExit();
            return out;
        }

        // ---- 弱轴: 投到地面; 竖直/无效时沿用上一次有效方向 ----
        const Eigen::Vector2d wd(in.weak_dir.x(), in.weak_dir.y());

        // ---- 单帧位移 ----
        Eigen::Vector3d dp = Eigen::Vector3d::Zero();
        if (m_have_prev) dp = in.pos - m_prev_pos;
        const double step = dp.head<2>().norm();
        const bool teleport =
            m_have_prev && (!std::isfinite(step) || step > m_cfg.max_step_m);
        m_prev_pos = in.pos;
        m_have_prev = true;

        // 未测得平移可观测性: 不能把默认 ratio=1 当成"已恢复", 也不能用占位弱轴发起重锁.
        // 这种帧既不算退化也不算恢复, 并打断连续恢复计数.
        if (teleport) m_axis_valid = false;
        if (!in.trans_valid) {
            resetExit();
            out.axis_valid = m_axis_valid;
            m_good_frames = 0;
            m_deg_frames = 0;   // 未知帧打断"连续退化"计数
            if (teleport) {
                // 未知帧上的跳变仍然要作废旧累计, 否则重定位前的里程会留到下一段.
                m_travel = 0.0;
                m_since_anchor = 0.0;
            }
            return out;
        }

        const bool degenerate = in.converged && in.trans_ratio < m_cfg.ratio_enter &&
                                (m_cfg.sigma_axis_enter <= 0.0 || in.sigma_axis < 0.0 ||
                                 in.sigma_axis >= m_cfg.sigma_axis_enter);
        const bool recovered = in.converged && in.trans_ratio >= m_cfg.ratio_exit;
        out.degenerate = degenerate;
        // 恢复可观时弱特征向量可能旋转 90 度，出口仍须验证原走廊轴。
        if (degenerate && wd.norm() >= m_cfg.min_dir_xy) {
            m_dir = wd.normalized();
            m_axis_valid = true;
        }
        const bool verify = m_cfg.exit_verify_s > 0 && m_state == CorridorState::Corridor;
        const bool checking = verify && recovered && !teleport && in.exit_observation_ok && !in.abs_anchor;
        if (!checking || in.time <= m_exit_last || in.time - m_exit_last > 1.) {
            if (verify) m_good_frames = 0;
            resetExit();
        }
        bool can_exit = !verify;
        if (checking) {
            if (!m_checking) m_exit_start = in.time;
            m_checking = true;
            m_exit_last = in.time;
            // A late first conflict cannot immediately force LOST. If features
            // disappear, two full windows of clean 3D recovery can replace it.
            if (in.axis_conflict) {
                if (!m_conflict) m_conflict_start = in.time;
                m_conflict = true;
                m_verified = false;
            }
            else if (in.axis_verified) { m_verified = true; m_conflict = false; }
            const bool elapsed = in.time - m_exit_start >= m_cfg.exit_verify_s;
            if (m_conflict && !in.axis_conflict && in.time - m_conflict_start >= 2*m_cfg.exit_verify_s)
                m_conflict = false;
            can_exit = !m_conflict && (m_verified || elapsed);
            out.verifying_exit = true;
            // 仅持续到窗口结束且再次确认的冲突才交给原有恢复流程。
            out.exit_failed = in.axis_conflict && in.time - m_conflict_start >= m_cfg.exit_verify_s;
        }

        if (teleport) {
            // 跳变 (重定位/换图/丢帧后恢复): 之前的累计不再代表连续行驶。
            m_travel = 0.0;
            m_since_anchor = 0.0;
            m_deg_frames = 0;
            m_good_frames = 0;
        } else if (degenerate) {
            ++m_deg_frames;
            m_good_frames = 0;
            // 沿弱轴的有向位移取绝对值: 往返走也算走过 (里程碑间距不分方向)。
            // Maximum excursion from the segment origin, not total variation
            // of a noisy stationary pose. Axis sign flips are immaterial.
            // 每段新的连续退化序列都从当前帧重新起算原点与累计量，不能复用上一段的旧值。
            if (m_deg_frames == 1) {
                m_origin = in.pos - dp;
                m_travel = 0.0;
                m_since_anchor = 0.0;
            }
            const Eigen::Vector2d net = (in.pos - m_origin).head<2>();
            m_travel = std::max(m_travel, std::fabs(net.dot(m_dir)));
            m_since_anchor = std::max(m_since_anchor, net.norm());
        } else if (recovered && (!verify || checking)) {
            ++m_good_frames;
            m_deg_frames = 0;
            m_since_anchor = 0.0;   // 可观帧 = 一次"锚机会"
            // Normal 段确认恢复时清掉上一段退化里程, 避免跨正常路段累加后
            // 原地退化直接凭旧里程进入 Corridor.
            if (m_state == CorridorState::Normal) m_travel = 0.0;
        } else {
            // 中间地带/未收敛: 不累计、不计数, 并打断连续恢复与连续退化计数。
            m_good_frames = 0;
            m_deg_frames = 0;
        }

        if (in.abs_anchor) {
            m_travel = 0.0;
            m_since_anchor = 0.0;
            m_deg_frames = 0;
            m_good_frames = 0;
            if (m_state != CorridorState::Normal) {
                m_state = CorridorState::Normal;
                out.exited = true;
            }
        }

        // ---- 状态迁移 ----
        if (m_state == CorridorState::Normal) {
            if (m_deg_frames >= m_cfg.suspect_frames) m_state = CorridorState::Suspect;
        } else if (m_state == CorridorState::Suspect) {
            // 只有当前帧确实退化才允许进入 Corridor: 旧里程不能让一个已恢复的帧进入.
            if (degenerate && m_travel >= m_cfg.enter_travel_m) {
                m_state = CorridorState::Corridor;
                out.entered = true;
            }
        }
        if (can_exit && m_state != CorridorState::Normal && m_good_frames >= m_cfg.exit_frames) {
            m_state = CorridorState::Normal;
            m_travel = 0.0;
            m_since_anchor = 0.0;
            m_deg_frames = 0;
            m_good_frames = 0;
            out.exited = true;
        }

        if (m_state == CorridorState::Normal && !degenerate) m_axis_valid = false;
        if (out.exited) {
            out.verifying_exit = false;
            resetExit();
        }
        out.axis_valid = m_axis_valid;
        out.state = m_state;
        out.degenerate_frames = m_deg_frames;
        out.axis_travel = m_travel;
        out.since_anchor_m = m_since_anchor;
        out.dir_x = m_dir.x();
        out.dir_y = m_dir.y();
        return out;
    }

    CorridorState state() const { return m_state; }
    double axisTravel() const { return m_travel; }
    double sinceAnchor() const { return m_since_anchor; }

private:
    void resetExit() { m_checking = m_conflict = m_verified = false; }
    bool m_axis_valid = false, m_checking = false, m_conflict = false, m_verified = false;
    double m_exit_start = 0, m_exit_last = -1e9, m_conflict_start = 0;
    CorridorConfig m_cfg{};
    CorridorState m_state = CorridorState::Normal;
    bool m_have_prev = false;
    Eigen::Vector3d m_origin = Eigen::Vector3d::Zero();
    Eigen::Vector3d m_prev_pos = Eigen::Vector3d::Zero();
    Eigen::Vector2d m_dir = Eigen::Vector2d(1.0, 0.0);
    double m_travel = 0.0;
    double m_since_anchor = 0.0;
    int m_deg_frames = 0;
    int m_good_frames = 0;
};

}  // namespace rosiwit_slam
