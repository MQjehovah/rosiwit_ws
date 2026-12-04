// src/algorithms/fast_lio2/map_builder/wheel_velocity_obs.h
//
// 轮速里程计 -> 建图 ESKF 的水平速度观测 (2026-12-04).
//
// 背景 (remap_20261203 离线回放, 建图前端逐帧日志 [MAPTR]): 电梯里建图前端的速度状态错了
// 0.5~2.7 m/s (轮速里程计显示车没动), 但没有任何量测约束速度. 激光只观测位姿; 轮速融合
// (updateOdomPos/updateYawDelta) 只约束位置/转角增量; 速度全靠加速度计积分. 结果车静止 4 s
// 位姿滑了 1.0 m, 点云去畸变用了错的速度, 轿厢在图里被抹糊.
//
// 做法: 里程计**位姿**在窗口内差分出车体系速度 (复用定位侧的 OdomVelWindow: twist 不可用,
// 且要处理"一帧不动、下一帧走双倍"的阶梯里程计), 再按车体 x 轴在世界系的 yaw 旋到世界系,
// 作为水平速度的 2 维量测交给 IESKF::updateHorizontalVelocity. 车停时是零速观测 (ZUPT).
//
// 坐标对齐与位置融合相同: 位置融合用 d_meas = R(yaw_ekf - yaw_odom)·d_raw, 这里是
// v_world = R(yaw_ekf)·v_body = R(yaw_ekf - yaw_odom)·R(yaw_odom)·v_body, 同一个旋转.
// 纯 Eigen, 无 ROS/PCL 依赖, 便于离线单测.
#pragma once

#include <cmath>
#include <Eigen/Eigen>

#include "algorithms/localization/motion_prior/odom_vel_window.h"

namespace rosiwit_slam {

class WheelVelocityObs {
public:
    struct Config {
        double sigma_move = 0.10;   // m/s, 行驶时速度观测噪声
        double sigma_stop = 0.03;   // m/s, 停车 (零速) 观测噪声
        double stop_thresh = 0.0;   // m/s, 车速低于它按停车处理; 0 = 不启用零速收紧
        double dist_scale = 1.0;    // 轮距里程尺度 (已知距离 / 里程计距离)
    };

    void configure(const Config& cfg) { cfg_ = cfg; }
    void reset() { win_.reset(); }

    /// 压入一个里程计样本并尝试产生世界系水平速度观测.
    /// @param t         样本时间 (s); 与上一样本相同时忽略
    /// @param p_odom    车体原点在 odom 系的平面位置 (m)
    /// @param yaw_odom  车体 x 轴在 odom 系的 yaw (rad)
    /// @param yaw_world 车体 x 轴在世界 (地图) 系的 yaw (rad), 即建图 EKF 的 yaw
    /// @param v_world   [out] 世界系水平速度 (m/s)
    /// @param sigma     [out] 观测噪声标准差 (m/s)
    /// @return 窗口足够长时为 true
    bool push(double t, const Eigen::Vector2d& p_odom, double yaw_odom, double yaw_world,
              Eigen::Vector2d& v_world, double& sigma) {
        Eigen::Vector2d v_body = Eigen::Vector2d::Zero();
        double span = 0.0;
        if (!win_.push(t, p_odom, yaw_odom, v_body, span)) return false;
        // 停车: 窗口差分本身给 0 (OdomVelWindow 的停车判据), 或车速低于停车阈值.
        // 停车优先: 不能把停车前的最后一段速度继续当观测.
        const double speed = v_body.norm();
        const bool stopped = speed < 1e-9 || (cfg_.stop_thresh > 0.0 && speed < cfg_.stop_thresh);
        Eigen::Vector2d vb = v_body * cfg_.dist_scale;
        if (stopped) vb.setZero();
        // v_world = R(yaw_world)·v_body, 与位置融合 d_meas = R(yaw_ekf - yaw_odom)·d_raw 同一个对齐
        const double c = std::cos(yaw_world), s = std::sin(yaw_world);
        v_world = Eigen::Vector2d(c * vb.x() - s * vb.y(), s * vb.x() + c * vb.y());
        sigma = (stopped && cfg_.stop_thresh > 0.0) ? cfg_.sigma_stop : cfg_.sigma_move;
        return true;
    }

private:
    Config cfg_;
    OdomVelWindow win_;
};

}  // namespace rosiwit_slam
