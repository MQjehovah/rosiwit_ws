// include/algorithms/localization/base_reanchor_arbiter.h
//
// 纯底图 GICP 周期重锚仲裁 (2026-12-24).
//
// 背景:
//   桥接态当前位姿由"底图 ∪ 会话子图"联合目标自证, fitness 可以很高, 但位姿相对
//   底图可能已经漂移/错位. 后台 probe 每 1s 对纯底图做一次 GICP, 得到优化后位姿
//   与得分 base_after; 同时用同一目标/同一扫描口径评估当前位姿在纯底图上的得分
//   base_before. 只有 base_after 相对 base_before 有明确收益, 且连续多帧修正量一致、
//   非退化、roll/pitch 与跳变幅度合理时, 才真正改动位姿/子图. 不确定时保持不动.
//
// 该文件只放纯决策逻辑, 不依赖管线/配置读取, 便于单测.
#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

struct ReanchorGateCfg {
    // 复用现有配置 (不新增 YAML 门限参数):
    //   gain_margin      <- accept.residual_margin
    //   min_base_after   <- accept.min_coverage
    //   confirm_frames   <- accept.consistent_frames
    //   consist_*        <- accept.escape_consist_*
    //   small_*          <- session_map 写图单帧修正上限 (sm_write_corr_*)
    //   max_trans_m      <- accept.escape_max_jump
    //   min_trans_ratio  <- accept.degenerate_trans_ratio
    double gain_margin = 0.10;
    double min_base_after = 0.30;
    int    confirm_frames = 2;
    double consist_trans_m = 0.20;
    double consist_rot_deg = 5.0;
    double small_trans_m = 0.25;
    double small_rot_deg = 3.0;
    double max_trans_m = 8.0;
    double max_rot_deg = 180.0;
    double min_trans_ratio = 0.06;
    // 丢弃子图是破坏性操作: 绝对支撑必须达到更高线 (复用 global.relocation_fitness).
    double drop_min_after = 0.80;
};

struct ReanchorObservation {
    bool   valid = false;          // 探测任务有效
    bool   converged = false;      // 纯底图 GICP 收敛/评分成功
    bool   degenerate = false;     // 退化解
    bool   time_limited = false;   // 求解被时间预算截断
    double base_before = -1.0;     // 当前联合位姿在纯底图上的得分
    double base_after = -1.0;      // 纯底图 GICP 优化后位姿的得分
    double trans_ratio = 1.0;      // 平移可观测性 λmin/λmax
    int    inliers = -1;           // 内点数 (诊断/可扩展门控)
    // 修正量的"机器人自身"口径 (不是世界系 C 的平移, 后者含绕原点的杠杆臂):
    //   robot_disp = |after.trans.xy - before.trans.xy|
    //   yaw_deg    = 修正前后 yaw 差 (deg, 带符号)
    //   tilt_deg   = 原始解的 roll/pitch 倾斜 (deg)
    // <0 表示未填, 回退到 correction 矩阵计算 (单测/旧调用方).
    double robot_disp = -1.0;
    double yaw_deg = -1.0;
    double tilt_deg = -1.0;
    // 有符号的机器人平面位移, 用于多帧一致性 (只比较模长会放过 +d/-d 翻转).
    Eigen::Vector2d robot_dxy = Eigen::Vector2d::Zero();
    bool has_robot_dxy = false;
    Eigen::Matrix4d correction = Eigen::Matrix4d::Identity();  // world: T_after * T_before^-1
};

// 把探测位姿差转成"只含 yaw + 平移"的世界系修正:
//   纯底图 GICP 的解可能带 solver tilt; 该 tilt 之后会被平面约束投影掉, 但如果直接
//   把含 tilt 的 C 作用到子图, 子图会被整体转斜 (现场大角度坏子图的根因之一).
//   这里保留修正后的目标位置, 旋转只取绕世界 Z 的 yaw.
inline Eigen::Matrix4d planarReanchorCorrection(const PoseStamped& before,
                                                const PoseStamped& after) {
    const Eigen::Matrix3d R_before = before.rot;
    const Eigen::Matrix3d R_after = after.rot;
    const Eigen::Matrix3d R_corr = R_after * R_before.transpose();
    const double yaw = std::atan2(R_corr(1, 0), R_corr(0, 0));
    const Eigen::Matrix3d R_yaw =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Matrix4d C = Eigen::Matrix4d::Identity();
    C.block<3, 3>(0, 0) = R_yaw;
    // 保证 C * before 的位置精确落在探测解的位置 (只替换旋转, 不改变目标点).
    C.block<3, 1>(0, 3) = after.trans - R_yaw * before.trans;
    return C;
}

// 当前位姿是否已被纯底图可信支撑 (用于"无修正退出桥接"的连续计数).
inline bool baseSupportCredible(const ReanchorObservation& obs, double credible_fitness) {
    return obs.valid && obs.converged && !obs.degenerate && !obs.time_limited &&
           obs.base_before >= credible_fitness;
}

enum class ReanchorAction {
    kHold = 0,       // 不动位姿/子图
    kAlignSubmap,    // 小修正: 位姿修正 + 子图段级对齐
    kDropSubmap,     // 大修正/异常但已确认: 丢弃子图, 重锚底图并重建
};

struct ReanchorDecision {
    ReanchorAction action = ReanchorAction::kHold;
    Eigen::Matrix4d correction = Eigen::Matrix4d::Identity();
    int confirm_streak = 0;
    const char* reason = "";
    bool confirmed() const { return action != ReanchorAction::kHold; }
};

namespace detail {
inline double reanchorRotAngleDeg(const Eigen::Matrix3d& R) {
    const double c = std::max(-1.0, std::min(1.0, (R.trace() - 1.0) * 0.5));
    return std::acos(c) * 57.29577951308232;
}
inline double reanchorYawDeg(const Eigen::Matrix3d& R) {
    return std::atan2(R(1, 0), R(0, 0)) * 57.29577951308232;
}
// 世界系左乘修正拆成"绕世界 Z 的 yaw + 残余倾斜 (roll/pitch)".
inline double reanchorTiltAngleDeg(const Eigen::Matrix3d& R) {
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const Eigen::Matrix3d Rz =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return reanchorRotAngleDeg(Rz.transpose() * R);
}
inline double wrapDeg180(double d) {
    while (d > 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return d;
}
}  // namespace detail

class BaseReanchorArbiter {
public:
    void reset() {
        m_streak = 0;
        m_pending = Eigen::Matrix4d::Identity();
        m_pending_disp = -1.0;
        m_pending_yaw = -1.0;
        m_pending_dxy.setZero();
        m_pending_has_dxy = false;
    }

    int streak() const { return m_streak; }

    ReanchorDecision observe(const ReanchorObservation& obs, const ReanchorGateCfg& cfg) {
        ReanchorDecision hold;
        hold.reason = "hold";

        if (!obs.valid || !obs.converged) {
            reset();
            hold.reason = "invalid";
            return hold;
        }
        if (obs.degenerate || obs.time_limited ||
            (cfg.min_trans_ratio > 0.0 && obs.trans_ratio < cfg.min_trans_ratio)) {
            reset();
            hold.reason = "degenerate";
            return hold;
        }
        if (!std::isfinite(obs.base_before) || !std::isfinite(obs.base_after) ||
            obs.base_before < 0.0 || obs.base_after < 0.0) {
            reset();
            hold.reason = "invalid_base";
            return hold;
        }
        if (obs.base_after < cfg.min_base_after) {
            reset();
            hold.reason = "low_base_after";
            return hold;
        }
        if (obs.base_after - obs.base_before < cfg.gain_margin) {
            reset();
            hold.reason = "no_gain";
            return hold;
        }
        if (!obs.correction.allFinite()) {
            reset();
            hold.reason = "nonfinite_correction";
            return hold;
        }

        const Eigen::Matrix3d R = obs.correction.block<3, 3>(0, 0);
        const Eigen::Vector3d t = obs.correction.block<3, 1>(0, 3);
        const double trans = (obs.robot_disp >= 0.0) ? obs.robot_disp : t.norm();
        const double yaw_signed =
            (obs.yaw_deg >= -180.0 && obs.yaw_deg <= 180.0 && obs.yaw_deg != -1.0)
                ? obs.yaw_deg
                : detail::reanchorYawDeg(R);
        const double yaw_deg = std::fabs(yaw_signed);
        const Eigen::Vector2d dxy =
            obs.has_robot_dxy ? obs.robot_dxy : t.head<2>();
        // tilt 不作为门控: 修正应用时由 planarReanchorCorrection 只取 yaw+平移,
        // solver tilt 不会进入子图; 真正需要拒绝的是位置/yaw 跳变.
        if (trans > cfg.max_trans_m || yaw_deg > cfg.max_rot_deg) {
            reset();
            hold.reason = "implausible_correction";
            return hold;
        }

        if (m_streak > 0) {
            const double dt = (dxy - m_pending_dxy).norm();
            const double dr = std::fabs(detail::wrapDeg180(yaw_signed - m_pending_yaw));
            if (dt > cfg.consist_trans_m || dr > cfg.consist_rot_deg) {
                // 修正量跳变: 不确认, 以当前观测重新起算.
                m_pending = obs.correction;
                m_pending_disp = trans;
                m_pending_yaw = yaw_signed;
                m_pending_dxy = dxy;
                m_pending_has_dxy = obs.has_robot_dxy;
                m_streak = 1;
                hold.confirm_streak = m_streak;
                hold.reason = "inconsistent";
                return hold;
            }
            m_pending = obs.correction;
            m_pending_disp = trans;
            m_pending_yaw = yaw_signed;
            m_pending_dxy = dxy;
            m_pending_has_dxy = obs.has_robot_dxy;
            ++m_streak;
        } else {
            m_pending = obs.correction;
            m_pending_disp = trans;
            m_pending_yaw = yaw_signed;
            m_pending_dxy = dxy;
            m_pending_has_dxy = obs.has_robot_dxy;
            m_streak = 1;
            hold.confirm_streak = m_streak;
            hold.reason = "pending";
            return hold;
        }

        const int need = std::max(1, cfg.confirm_frames);
        hold.confirm_streak = m_streak;
        if (m_streak < need) {
            hold.reason = "pending";
            return hold;
        }

        ReanchorDecision d;
        d.correction = obs.correction;
        d.confirm_streak = m_streak;
        if (trans <= cfg.small_trans_m && yaw_deg <= cfg.small_rot_deg) {
            d.action = ReanchorAction::kAlignSubmap;
            d.reason = "confirmed_small";
        } else {
            // 破坏性路径要求更高的绝对底图支撑, 防止重复结构别名把子图丢掉.
            if (obs.base_after < cfg.drop_min_after) {
                reset();
                hold.reason = "low_base_after_for_drop";
                return hold;
            }
            d.action = ReanchorAction::kDropSubmap;
            d.reason = "confirmed_large";
        }
        // 一次纠正完成: 后续再漂移需要重新多帧确认 (取消一次性限制).
        reset();
        return d;
    }

private:
    int m_streak = 0;
    Eigen::Matrix4d m_pending = Eigen::Matrix4d::Identity();
    double m_pending_disp = -1.0;
    double m_pending_yaw = -1.0;
    Eigen::Vector2d m_pending_dxy = Eigen::Vector2d::Zero();
    bool m_pending_has_dxy = false;
};

}  // namespace rosiwit_slam
