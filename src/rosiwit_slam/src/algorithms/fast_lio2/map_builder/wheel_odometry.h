// src/algorithms/fast_lio2/map_builder/wheel_odometry.h
//
// 轮式里程计 -> 建图前端的轮速量测 (2026-12-06).
// 设计: docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D1.
//
// 量测模型 (导航里标准的里程计速度量测, 推广到任意安装角):
//   speed   = |p_b - p_a| / (t_b - t_a)                   里程计"位置发生更新"的时刻之间的差分
//   dir_imu = R_odom_imu(t_b)^T (p_b - p_a) / |p_b - p_a|  行进方向, IMU 系单位向量
//   z = speed,  h(x) = (R_wi * dir_imu)^T * v_w           -> IESKF::updateSpeedAlong
// 不需要安装外参, 不用轮速航向: 底盘按它自己报告的航向积分位置, 方向又用同一个航向转回 IMU 系,
// 底盘航向误差抵消. 倒车时 dir_imu 自然指向后. 原地自转时量到的是 IMU 原点绕自转中心的切向速度,
// 与状态 (IMU 原点的速度) 一致. 坡道上量的是沿坡面的速度大小.
//
// 阶梯里程计 (编码器更新率低于发布率, 大量样本位置重复): 只在位置真的变了的更新事件之间差分,
// 端点没有相位误差. 窗口至少 min_span (>= 2 个编码器周期), 至多 max_span.
// 停车: 距最近一次位置更新 >= stop_span, 且数据流还在 (最近一条样本距今 <= stop_span) -> 零速 (调用方施加水平零速);
// 数据流中断期间不出任何量测.
// 速度低于 min_speed 时行进方向没有意义, 不出速度.
// 纯 Eigen, 无 ROS/PCL 依赖. push (里程计线程) 与 at (跟踪线程) 由调用方加锁.
#pragma once
#include <cmath>
#include <deque>

#include <Eigen/Eigen>

#include "algorithms/fast_lio2/map_builder/commons.h"

namespace rosiwit_slam {

class WheelOdometry {
public:
    struct Config {
        double min_span = 0.10;    // s: 差分窗口最短时距 (>= 2 个编码器周期; 10 Hz 里程计也够)
        double max_span = 0.20;    // s: 差分窗口最长时距 (越长量化噪声越小, 加速段的滞后越大)
        double stop_span = 0.25;   // s: 距最近一次位置更新超过它判停车
        double min_speed = 0.05;   // m/s: 低于它行进方向没有意义, 不出速度量测
        double gap_reset = 1.0;    // s: 里程计数据中断超过它, 清空历史
    };
    enum class Kind { None, Stopped, Speed };
    struct Observation {
        Kind kind = Kind::None;
        double speed = 0.0;           // m/s, 非负
        V3D dir_imu = V3D::UnitX();   // 行进方向, IMU 系单位向量
    };

    void configure(const Config& cfg) { cfg_ = cfg; }

    void reset() {
        events_.clear();
        have_last_ = false;
        first_t_ = last_t_ = last_event_t_ = -1.0;
    }

    /// 一条里程计位姿: IMU 原点在 odom 系的位置, IMU 系在 odom 系的旋转. 时间不前进的样本被忽略.
    void push(double t, const V3D& trans_odom, const M3D& rot_odom_imu) {
        if (!std::isfinite(t) || !trans_odom.allFinite() || !rot_odom_imu.allFinite()) return;
        if (have_last_ && !(t > last_t_)) return;
        if (have_last_ && t - last_t_ > cfg_.gap_reset) {
            reset();   // 中断前后的位置差不是速度
        }
        if (!have_last_) {
            first_t_ = t;
        } else if ((trans_odom - last_p_).norm() > kMoveEps) {
            events_.push_back(Event{t, trans_odom, rot_odom_imu});
            last_event_t_ = t;
        }
        last_t_ = t;
        last_p_ = trans_odom;
        have_last_ = true;
        // 只留最近 max_span 内的事件 (至少留最新一个)
        while (events_.size() > 1 && events_.back().t - events_.front().t > cfg_.max_span) events_.pop_front();
    }

    /// t 时刻的观测. 只用不晚于 t 的事件.
    /// 停车判定的前提是数据流还在: 最近一条样本距 t 不超过 stop_span. 数据流断了 (CAN 掉线 / 驱动重启)
    /// 就分不清"停车"和"没数据", 中断期间既不出速度也不出零速 (行驶中的假零速会把滤波器速度往 0 拖).
    Observation at(double t) const {
        Observation o;
        if (!have_last_) return o;
        const bool stream_alive = (t - last_t_) <= cfg_.stop_span;
        if (last_event_t_ < 0.0) {                       // 从头就没动过
            if (stream_alive && t - first_t_ >= cfg_.stop_span) o.kind = Kind::Stopped;
            return o;
        }
        if (t - last_event_t_ >= cfg_.stop_span) {       // 动过, 已停下 (且数据流还在)
            if (stream_alive) o.kind = Kind::Stopped;
            return o;
        }
        const Event* b = nullptr;                        // 最新一个不晚于 t 的事件
        for (auto it = events_.rbegin(); it != events_.rend(); ++it) {
            if (it->t <= t) { b = &*it; break; }
        }
        if (!b) return o;
        const Event* a = &events_.front();               // 窗口内最早的事件 (时距不超过 max_span)
        for (const Event& e : events_) {
            if (e.t >= b->t - cfg_.max_span) { a = &e; break; }
        }
        const double span = b->t - a->t;
        if (span < cfg_.min_span) return o;              // 起步 / 事件太少: 窗口不够
        const V3D d = b->p - a->p;
        const double dist = d.norm();
        const double speed = dist / span;
        if (!(speed >= cfg_.min_speed) || dist < kMoveEps) return o;
        o.kind = Kind::Speed;
        o.speed = speed;
        o.dir_imu = (b->rot.transpose() * d) / dist;
        return o;
    }

private:
    struct Event {
        double t;
        V3D p;
        M3D rot;
    };
    static constexpr double kMoveEps = 1e-4;   // m: 小于它算"位置没更新"

    Config cfg_;
    std::deque<Event> events_;
    bool have_last_ = false;
    double first_t_ = -1.0;       // 当前这段连续数据的第一个样本时刻
    double last_t_ = -1.0;
    double last_event_t_ = -1.0;  // 最近一次位置更新; <0 表示从未动过
    V3D last_p_ = V3D::Zero();
};

}  // namespace rosiwit_slam
