// include/algorithms/localization/timed_odom_history.h
//
// 带时间戳的平面里程计队列 (纯标准库, 便于单测: test_timed_odom_history.cpp).
//
// 用途 (2026-12-25 E06): 2D 定位 (AMCL / NDT) 的运动预测要用**扫描时刻**的轮速位姿, 而不是
// 处理时刻的最新值 —— 两者相差一个传输/排队延迟, 车在动时先验就带着 v·延迟 的误差.
// ROS 接口层在 chassisOdomCB 里 push, 在 2D 定位任务里 at(扫描时间戳) 插值.
//
// 规则:
//   - 非有限值、比队尾还早 (乱序) 或重复的时间戳: 丢弃, 队列始终按时间递增;
//   - 相邻样本平移跳变 > 10m 或航向跳变 > π: 视为里程计复位/换系, 清空后从新样本重新起算
//     (断点两侧没有可插值的运动);
//   - at(t): 只在 [队首, 队尾 + max_future] 内有定义; 略晚于队尾取队尾 (不外推);
//     跨度过大 (两侧样本间隔 > max_gap) 的区间不插值; 航向走最短弧.
#pragma once
#include <cmath>
#include <cstddef>
#include <deque>

namespace rosiwit_slam {

struct TimedPlanarOdom {
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

class TimedOdomHistory {
public:
    /// 相邻样本平移跳变超过它视为里程计复位 (m).
    static constexpr double kJumpTrans = 10.0;
    /// 最多保留的样本数 (200Hz 里程计下约 1s, 50Hz 下约 4s).
    static constexpr std::size_t kMaxSize = 200;

    void clear() { m_q.clear(); }
    bool empty() const { return m_q.empty(); }
    std::size_t size() const { return m_q.size(); }

    void push(double t, double x, double y, double yaw) {
        if (!std::isfinite(t) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
            return;
        }
        if (!m_q.empty()) {
            const TimedPlanarOdom& last = m_q.back();
            if (t <= last.t + 1e-9) return;   // 乱序 / 重复: 丢弃
            const double dyaw = std::remainder(yaw - last.yaw, kTwoPi);
            if (std::hypot(x - last.x, y - last.y) > kJumpTrans ||
                std::fabs(dyaw) > kTwoPi * 0.5 - 1e-6) {
                m_q.clear();                  // 里程计复位 / 换系: 跨断点不插值
            }
        }
        m_q.push_back(TimedPlanarOdom{t, x, y, yaw});
        if (m_q.size() > kMaxSize) m_q.pop_front();
    }

    /// 插值到时刻 t. 失败 (返回 false, 输出不改): 空 / t 早于队首 / t 晚于队尾 + max_future /
    /// 所在区间的两个样本间隔 > max_gap.
    bool at(double t, double max_gap, double max_future, double& x, double& y, double& yaw) const {
        if (m_q.empty() || !std::isfinite(t)) return false;
        const TimedPlanarOdom& back = m_q.back();
        if (t > back.t + std::max(0.0, max_future)) return false;
        if (t >= back.t) {
            x = back.x;
            y = back.y;
            yaw = back.yaw;
            return true;
        }
        if (t < m_q.front().t) return false;
        std::size_t lo = 0, hi = m_q.size() - 1;
        while (hi - lo > 1) {
            const std::size_t mid = (lo + hi) / 2;
            if (m_q[mid].t <= t) lo = mid;
            else hi = mid;
        }
        const TimedPlanarOdom& a = m_q[lo];
        const TimedPlanarOdom& b = m_q[hi];
        const double d = b.t - a.t;
        if (d > max_gap) return false;
        const double u = (d > 1e-9) ? (t - a.t) / d : 0.0;
        x = a.x + u * (b.x - a.x);
        y = a.y + u * (b.y - a.y);
        yaw = a.yaw + u * std::remainder(b.yaw - a.yaw, kTwoPi);
        return true;
    }

    /// 插值不到时的回退: 最新一份样本 (空队列返回 false). 里程计延迟大 / 断档 / 时间戳来自未来时,
    /// 调用方用它继续推进, 而不是静默失去运动模型.
    bool latest(double& x, double& y, double& yaw) const {
        if (m_q.empty()) return false;
        const TimedPlanarOdom& b = m_q.back();
        x = b.x;
        y = b.y;
        yaw = b.yaw;
        return true;
    }

private:
    static constexpr double kTwoPi = 6.28318530717958647692;
    std::deque<TimedPlanarOdom> m_q;
};

}  // namespace rosiwit_slam
