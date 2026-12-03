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
// 更新周期, 两个更新时刻之间的位移/时间 = 真实速度, 没有相位误差; 平滑里程计每帧都
// 更新, 退化为普通的窗口首尾差分。窗口不够长时**不产生观测**(而不是产生一个错的)。
// 纯 Eigen, 无 ROS/PCL 依赖, 便于离线单测。
#pragma once

#include <deque>
#include <Eigen/Eigen>

namespace rosiwit_slam {

class OdomVelWindow {
public:
    /// @param min_span 产生观测所需的最小时距 (s)
    /// @param max_span 参与差分的最老样本时距上限 (s)
    void configure(double min_span, double max_span) {
        min_span_ = std::max(0.0, min_span);
        max_span_ = std::max(min_span_, max_span);
    }

    void reset() { hist_.clear(); }

    /// 压入一个 odom 样本: base 原点在 odom 系的平面位置 + base 在 odom 系的 yaw。
    /// 同时尝试产生速度观测 (体体系 2D): ok=false 表示窗口还不够长 (样本已压入)。
    bool push(double t, const Eigen::Vector2d& p_base_odom, double yaw_base_odom,
              Eigen::Vector2d& v_body, double& span) {
        // 同一时刻重复样本 (时间没推进): 忽略, 不会产生 0 速度
        if (!hist_.empty() && !(t > hist_.back().t)) return false;
        hist_.push_back(Sample{t, p_base_odom, yaw_base_odom});
        // 只保留 max_span 以内的历史 (中断后旧样本一个都不留: 它和中断后第一个样本的
        // "位移"不是速度); 至少留 1 个
        while (hist_.size() > 1 && t - hist_.front().t > max_span_) hist_.pop_front();

        // 窗口里的"更新时刻": 位置相对上一个样本发生了变化的样本 (下标 >= 1, 前一个已知)
        int first_upd = -1, last_upd = -1;
        for (size_t i = 1; i < hist_.size(); ++i) {
            if ((hist_[i].p - hist_[i - 1].p).norm() > kMoveEps) {
                if (first_upd < 0) first_upd = static_cast<int>(i);
                last_upd = static_cast<int>(i);
            }
        }
        const int n = static_cast<int>(hist_.size());
        // 最新两个样本都没动: 车停了 -> 观测为 0 (不再沿用最后一段的速度)
        const bool stopped = last_upd >= 0 && last_upd < n - 2;
        if (last_upd < 0 || stopped) {
            if (n >= 2 && t - hist_.front().t >= min_span_ * (1.0 - 1e-9)) {
                v_body.setZero();
                span = t - hist_.front().t;
                return true;
            }
            return false;
        }
        // 只有 1 个更新时刻 (刚起步): 还算不出速度, 不猜
        if (first_upd == last_upd) return false;
        const Sample& a = hist_[static_cast<size_t>(first_upd)];
        const Sample& b = hist_[static_cast<size_t>(last_upd)];
        const double dt = b.t - a.t;
        // 浮点边界: 4 个 0.02 相减可能得到 0.0799...
        if (dt < min_span_ * (1.0 - 1e-9) || dt <= 1e-6) return false;
        v_body = toBody(b.p - a.p, a.yaw) / dt;
        span = dt;
        return v_body.allFinite();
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
    static constexpr double kMoveEps = 1e-4;   // m: 小于它算"位置没更新"
    std::deque<Sample> hist_;
    double min_span_ = 0.08;
    double max_span_ = 0.15;
};

}  // namespace rosiwit_slam
