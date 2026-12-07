// ============================================================================
// pose_ekf.hpp — 位姿 EKF + 时延补偿缓冲 (纯 C++, 可单测)
//
// 解决什么问题: 定位/里程计位姿"到达"控制器的时刻, 比它的"采样"时刻晚
// (串口/网络/话题排队, 实测 80~150ms). 若直接拿最新到达的位姿当当前位姿,
// 车越快错得越多:
//   v = 0.8 m/s, 时延 120ms -> 位置偏 9.6 cm
//   ω = 0.8 rad/s, 时延 120ms -> 航向偏 5.5°
// 在 0.6m 的门洞里, 5.5° 足以把门框点"转"进门洞 7cm -> 幻影障碍 -> 停车.
//
// 本模块拆成两件事:
//   1) PoseEkf    : 状态 [x, y, θ, v, ω]. 用差速模型预测, 用位姿测量修正,
//                   velocity() 给出滤波后的 (v, ω), 供时延外推使用.
//   2) PoseBuffer : 按时间戳保存历史位姿. at() 线性插值回放 (角度走最短弧),
//                   extrapolate() 从最新样本按 (v, ω) 外推到"传感器时刻".
// 节点里正确的用法是:
//   位姿回调 -> buffer.push(采样时刻 t, 位姿) + ekf.update(位姿, t)
//   控制周期 -> ekf.predict(cmd, dt)
//   需要"当前位姿" -> buffer.extrapolate(now, ekf.velocity())
//                  或 buffer.at(传感器时刻, pose)
// 而不是直接用回调里最后收到的那一帧.
// ============================================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE__POSE_EKF_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE__POSE_EKF_HPP_

#include <cstddef>
#include <vector>

#include <Eigen/Dense>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

struct PoseEkfConfig
{
  double var_v = 0.02;      // 线速度过程噪声 (m²/s², 随机游走)
  double var_w = 0.05;      // 角速度过程噪声 (rad²/s²)
  double var_pose = 0.01;   // 位置测量噪声 (m²)
  double var_yaw = 0.01;    // 航向测量噪声 (rad²)
  double max_v = 1.2;
  double max_w = 1.2;
};

/**
 * @brief 5 状态位姿 EKF, 不用 ROS 类型, 可独立单测.
 *
 * 预测步把 cmd 当成"已知控制输入"(差速底盘), 把 v/ω 观测为状态的一部分;
 * 测量只有 [x, y, θ]. v/ω 靠 predict 时与 cmd 对齐 + update 的
 * 位姿-速度协方差耦合来修正, 因此不会因为"没有直接测速"永远停在初值.
 */
class PoseEkf
{
public:
  /// 用初始位姿/时刻/速度重置. 之后 initialized() == true.
  void reset(const Pose2D & pose, double t, const VelocityCommand & cmd);

  /// 按 cmd 做差速预测; dt <= 1e-6 或未初始化时忽略.
  void predict(const VelocityCommand & cmd, double dt);

  /// 用位姿测量修正. t 只用于时间戳推进/跳变判断, 见 update() 实现里的说明.
  void update(const Pose2D & meas, double t);

  bool initialized() const { return initialized_; }

  /// 未初始化时返回全 0 位姿 (不抛异常, 方便节点冷启动直接调用).
  Pose2D pose() const;

  /// 滤波后的 (v, ω); lateral_y 恒为 0 (差速底盘).
  VelocityCommand velocity() const;

  double stamp() const { return t_; }

  void setConfig(const PoseEkfConfig & cfg) { config_ = cfg; }

private:
  void clampVelocity();
  void symmetrize();

  PoseEkfConfig config_;
  bool initialized_ = false;
  double t_ = 0.0;
  Eigen::Matrix<double, 5, 1> x_ = Eigen::Matrix<double, 5, 1>::Zero();
  Eigen::Matrix<double, 5, 5> P_ = Eigen::Matrix<double, 5, 5>::Identity();
};

struct TimedPose
{
  double t = 0.0;
  Pose2D pose;
};

/**
 * @brief 带时间戳的位姿环形历史, 用于时延补偿.
 *
 * push() 允许乱序 (内部插入排序); at() 插值; extrapolate() 外推.
 * 线程安全: 不保证. 节点里通常只在定位回调/控制周期两个线程访问,
 * 需要自己加锁 (与仓库其它核心类一致).
 */
class PoseBuffer
{
public:
  void push(double t, const Pose2D & pose);

  /// 线性插值 (角度走最短弧). 空或 t 早于最旧样本 -> false.
  /// t 晚于最新样本时返回最新样本 (不做外推, 外推请用 extrapolate).
  bool at(double t, Pose2D & out) const;

  /// 从最新样本按 (v, ω) 做差速外推. 空 buffer 返回全 0 位姿;
  /// t 早于最新样本时直接返回最新样本 (不倒退).
  Pose2D extrapolate(double t, const VelocityCommand & cmd) const;

  /// 丢掉 now - keep_s 之前的样本; 至少保留最新一帧 (外推锚点).
  void prune(double now, double keep_s = 3.0);

  bool empty() const { return buffer_.empty(); }
  size_t size() const { return buffer_.size(); }

private:
  std::vector<TimedPose> buffer_;
};

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE__POSE_EKF_HPP_
