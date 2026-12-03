// include/algorithms/localization/motion_prior/odom_vel_window.h
//
// odom 速度观测的窗口差分 (2026-12-03).
//
// 背景 (14004361 实机日志 2026-12-03): 轮式里程计的速度观测原来用**相邻两帧** odom 位姿
// 相减算 z = Δp/dt。这台车的 odom 位姿经常"一帧不动、下一帧走双倍"(编码器更新率低于
// odom 发布率), 单帧差分出来的观测就在 0 与 2v 之间交替:
//     [odom] v=(1.6033,-0.0015) z=(0.0000,0.0000)      <- 车在走, 观测却是 0
//     [odom] v=(0.9636,-0.0069) z=(1.8480,0.0015)      <- 真速 ~0.9, 观测 1.8
// 卡方门控把这些观测挡在外面(当天 6.2 万次), 速度状态只能靠偶尔过门的样本更新,
// 沿走廊方向(fusion.trans_update_mode=1 下匹配不修沿轴)就全靠这个不可靠的速度。
//
// 做法: 只在**位置发生更新的时刻**之间做差分。阶梯状里程计的更新间隔就是它的真实
// 更新周期, 两个更新时刻之间的位移/时间 = 真实速度, 没有相位误差。
// 窗口按"样本数 + 时间"双约束: 至少留 kMinSamples 个样本, 目标时距取
// max(max_span, 2×更新周期 + min_span), 硬上限 kHardSpan —— 10/15 Hz 的平滑里程计、
// 2:1/3:1 的阶梯里程计都能产生观测 (旧实现 max_span=0.15 只留 2 个样本, 10 Hz 永远
// 不出观测, 3:1 会把"还没更新"误判成停车 -> 零速度)。
// 停车判据: 距最近一次位置更新 >= max(min_span, 2×更新周期), 不再硬编码"两帧不动"。
// 纯 Eigen, 无 ROS/PCL 依赖, 便于离线单测。
#pragma once

#include <deque>
#include <Eigen/Eigen>

namespace rosiwit_slam {

class OdomVelWindow {
public:
    /// @param min_span 产生观测所需的最小时距 (s)
    /// @param max_span 参与差分的目标时距下限 (s); 实际窗口按更新周期自适应放大
    void configure(double min_span, double max_span) {
        min_span_ = std::max(0.0, min_span);
        max_span_ = std::max(min_span_, max_span);
    }

    void reset() {
        hist_.clear();
        upd_t_.clear();
        upd_p_.clear();
        upd_yaw_.clear();
        period_ = 0.0;
        last_upd_t_ = -1.0;
    }

    /// 压入一个 odom 样本: base 原点在 odom 系的平面位置 + base 在 odom 系的 yaw。
    /// 同时尝试产生速度观测 (体体系 2D): ok=false 表示窗口还不够长 (样本已压入)。
    bool push(double t, const Eigen::Vector2d& p_base_odom, double yaw_base_odom,
              Eigen::Vector2d& v_body, double& span) {
        if (!std::isfinite(t) || !p_base_odom.allFinite() || !std::isfinite(yaw_base_odom)) {
            return false;
        }
        // 同一时刻重复样本 (时间没推进): 忽略, 不会产生 0 速度
        if (!hist_.empty() && !(t > hist_.back().t)) return false;
        // 数据流中断 (> 硬上限): 旧样本与中断后第一个样本之间的位移不是速度, 清空重来
        if (!hist_.empty() && t - hist_.back().t > kHardSpan) {
            hist_.clear();
            upd_t_.clear();
            upd_p_.clear();
            upd_yaw_.clear();
            last_upd_t_ = -1.0;
        }

        const bool moved =
            !hist_.empty() && (p_base_odom - hist_.back().p).norm() > kMoveEps;
        hist_.push_back(Sample{t, p_base_odom, yaw_base_odom});

        if (moved) {
            if (!upd_t_.empty()) {
                const double dt = t - upd_t_.back();
                if (dt > 1e-6) period_ = (period_ > 0.0) ? (0.5 * period_ + 0.5 * dt) : dt;
            }
            upd_t_.push_back(t);
            upd_p_.push_back(p_base_odom);
            upd_yaw_.push_back(yaw_base_odom);
            last_upd_t_ = t;
        }

        prune(t);

        // 停车: 距最近一次位置更新已超过 2×更新周期 (阶梯里程计的"一帧不动"是常态,
        // 必须等满两个周期才能确认停)。last_upd_t_ 独立于窗口保留, 否则更新时刻被
        // 裁掉后永远判不了停车。停车优先于速度: 不能把停车前的最后一段速度继续报。
        const double win = t - hist_.front().t;
        const bool stopped = last_upd_t_ >= 0.0 && period_ > 1e-6 &&
            (t - last_upd_t_) >= 2.0 * period_ * (1.0 - 1e-9);
        // 从头就没动过 (没有更新时刻, period 未知): 窗口首尾位置不变也算静止
        const bool window_static = hist_.size() >= kMinSamples &&
            win >= min_span_ * (1.0 - 1e-9) &&
            (hist_.back().p - hist_.front().p).norm() <= kMoveEps;
        if ((stopped || window_static) && win >= min_span_ * (1.0 - 1e-9)) {
            v_body.setZero();
            span = win;
            return true;
        }

        // 更新时刻之间的首尾差分
        if (upd_p_.size() >= 2) {
            const double dt = upd_t_.back() - upd_t_.front();
            if (dt >= min_span_ * (1.0 - 1e-9) && dt > 1e-6) {
                v_body = toBody(upd_p_.back() - upd_p_.front(), upd_yaw_.front()) / dt;
                span = dt;
                return v_body.allFinite();
            }
        }
        // 起步/静止后的第一次移动: 只有一个更新时刻, 用**上一个样本**当起点
        // (静止时它就是上一位置; 用窗口首样本会把起步速度摊薄)。
        if (upd_p_.size() == 1 && hist_.size() >= 2) {
            const Sample& prev = hist_[hist_.size() - 2];
            const double dt = upd_t_.back() - prev.t;
            if (dt >= min_span_ * (1.0 - 1e-9) && dt > 1e-6) {
                v_body = toBody(upd_p_.back() - prev.p, prev.yaw) / dt;
                span = dt;
                return v_body.allFinite();
            }
        }
        return false;
    }

private:
    struct Sample {
        double t;
        Eigen::Vector2d p;
        double yaw;
    };
    static Eigen::Vector2d toBody(const Eigen::Vector2d& dp, double yaw) {
        const double c = std::cos(yaw), s = std::sin(yaw);
        return Eigen::Vector2d(c * dp.x() + s * dp.y(), -s * dp.x() + c * dp.y());
    }
    void prune(double t) {
        // 目标时距: max_span 与"两个更新周期 + min_span"取大者, 保证 2:1/3:1 都能
        // 覆盖两个更新时刻; 至少留 kMinSamples 个样本 (低频里程计)。
        const double target = std::max(max_span_, 2.0 * period_ + min_span_);
        while (hist_.size() > kMinSamples && t - hist_.front().t > target) {
            hist_.pop_front();
        }
        while (hist_.size() > 2 && t - hist_.front().t > kHardSpan) {
            hist_.pop_front();
        }
        // 更新时刻只保留窗口内的 (中断/裁剪后不拿旧位置算速度); 少于 2 个就不差分
        const double t0 = hist_.empty() ? t : hist_.front().t;
        while (!upd_t_.empty() && upd_t_.front() < t0 - 1e-9) {
            upd_t_.pop_front();
            upd_p_.pop_front();
            upd_yaw_.pop_front();
        }
    }

    static constexpr double kMoveEps = 1e-4;   // m: 小于它算"位置没更新"
    static constexpr size_t kMinSamples = 4;   // 低频里程计至少留的样本数
    static constexpr double kHardSpan = 0.5;   // s: 窗口硬上限
    std::deque<Sample> hist_;
    std::deque<double> upd_t_;
    std::deque<Eigen::Vector2d> upd_p_;
    std::deque<double> upd_yaw_;
    double period_ = 0.0;                      // 更新周期的 EMA (s)
    double last_upd_t_ = -1.0;                 // 最近一次位置更新时刻 (停车判据)
    double min_span_ = 0.08;
    double max_span_ = 0.15;
};

}  // namespace rosiwit_slam
