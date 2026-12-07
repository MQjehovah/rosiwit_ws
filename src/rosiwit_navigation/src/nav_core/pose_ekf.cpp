#include "rosiwit_navigation/nav_core/pose_ekf.hpp"

#include <algorithm>
#include <cmath>

namespace rosiwit_navigation
{
namespace core
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

/// 测量与预测位置差超过它 (m) 就按"重定位/绑架"处理, 直接 reset.
/// 2m 远超正常定位抖动 (cm 级) 与门洞尺度, 又小于常见地图长度.
constexpr double kJumpResetDist = 2.0;

/// reset 时的初始不确定度: 位姿基本可信, 速度先按配置的过程噪声给.
constexpr double kInitialPoseVar = 1e-4;
constexpr double kInitialYawVar = 1e-4;

/// 归一化到 [-pi, pi). 用 fmod 而不是 while, 大角度也不会卡死;
/// NaN/inf 归 0, 避免一个坏测量把整个状态污染成 NaN.
inline double normalizeAngle(double a)
{
  if (!std::isfinite(a)) { return 0.0; }
  a = std::fmod(a + kPi, kTwoPi);
  if (a < 0.0) { a += kTwoPi; }
  return a - kPi;
}

inline double clampValue(double v, double limit)
{
  const double lim = std::abs(limit);
  if (!std::isfinite(v)) { return 0.0; }
  if (lim <= 0.0) { return v; }
  return std::max(-lim, std::min(lim, v));
}

}  // namespace

// ---------------------------------------------------------------------------
// PoseEkf
// ---------------------------------------------------------------------------

void PoseEkf::reset(const Pose2D & pose, double t, const VelocityCommand & cmd)
{
  const double x = std::isfinite(pose.x) ? pose.x : 0.0;
  const double y = std::isfinite(pose.y) ? pose.y : 0.0;
  x_ << x, y, normalizeAngle(pose.theta),
    clampValue(cmd.linear_x, config_.max_v),
    clampValue(cmd.angular_z, config_.max_w);

  // 刚 reset 时位置/航向"基本等于测量", 速度则保留配置量级的不确定度:
  // 如果速度方差给成 0, 之后 update() 永远推不动 v (K 的速度行恒为 0).
  P_.setZero();
  P_.diagonal() << kInitialPoseVar, kInitialPoseVar, kInitialYawVar,
    std::max(config_.var_v, 1e-6), std::max(config_.var_w, 1e-6);

  t_ = std::isfinite(t) ? t : 0.0;
  initialized_ = true;
}

void PoseEkf::predict(const VelocityCommand & cmd, double dt)
{
  if (!initialized_ || !(dt > 1e-6) || !std::isfinite(dt)) { return; }

  const double v = clampValue(cmd.linear_x, config_.max_v);
  const double w = clampValue(cmd.angular_z, config_.max_w);

  // cmd 作为已知控制输入: 速度状态对齐到 cmd, 再积分位姿.
  // 这不是"KF 不滤波速度"——update() 的位姿残差通过 F 的 ∂f/∂v、∂f/∂ω
  // 仍会在同一周期内把 v/ω 拉走; predict 只是把下一周期的先验重新锚到指令.
  x_(3) = v;
  x_(4) = w;

  const double theta = x_(2);
  // 中点积分: 用半步后的航向算位移. 纯 Euler 在 ω*dt 较大时会明显"抄近道"
  // (0.8rad/s * 0.1s 偏 ~4mm/步, 1s 累积 ~4cm), 中点把这项误差降到二阶.
  const double theta_mid = theta + 0.5 * w * dt;
  const double c_mid = std::cos(theta_mid);
  const double s_mid = std::sin(theta_mid);
  x_(0) += v * dt * c_mid;
  x_(1) += v * dt * s_mid;
  x_(2) = normalizeAngle(theta + w * dt);

  // F = ∂f/∂x (5x5). 两个非零块:
  //   * 位姿对 θ 的依赖 (车头方向变 -> 同样的 v 走不同方向)
  //   * 位姿对 v/ω 的依赖 (速度不确定 -> 位移不确定, 这是 update 修正 v 的通道)
  Eigen::Matrix<double, 5, 5> F = Eigen::Matrix<double, 5, 5>::Identity();
  F(0, 2) = -v * dt * s_mid;
  F(1, 2) = v * dt * c_mid;
  F(0, 3) = dt * c_mid;
  F(1, 3) = dt * s_mid;
  F(2, 4) = dt;

  P_ = F * P_ * F.transpose();

  // 过程噪声只加在速度上 (v/ω 随机游走): 单位是 (m/s)^2 与 (rad/s)^2,
  // 乘 dt 后才是每步方差. 位姿的不确定度已经由 F*P*F^T 传播, 不重复加,
  // 否则位置方差会随 dt 平方级虚高, 让滤波器过度信任测量.
  P_(3, 3) += std::max(config_.var_v, 0.0) * dt;
  P_(4, 4) += std::max(config_.var_w, 0.0) * dt;

  symmetrize();
  t_ += dt;
}

void PoseEkf::update(const Pose2D & meas, double t)
{
  if (!std::isfinite(meas.x) || !std::isfinite(meas.y) ||
    !std::isfinite(meas.theta))
  {
    return;
  }
  if (!initialized_) {
    reset(meas, t, VelocityCommand());
    return;
  }

  const double dx = meas.x - x_(0);
  const double dy = meas.y - x_(1);

  // ---- 跳变处理策略: 超过 2m 直接 reset, 不用常规 K 做"慢速修正" ----
  // 这么做的理由:
  //   * 线性化只在残差小时有效; 5m 的残差下 H/K 推出来的状态既不靠预测也
  //     不靠测量, 下一帧残差反向, 来回拉扯 -> 位置震荡/速度被带飞.
  //   * 2m 级跳变在实践中只有两种来源: 重定位 (AMCL 全局匹配) 或绑架,
  //     两种情况下"旧状态"都已失效, 保留它的唯一价值是速度, 所以只保留速度.
  //   * 代价: 单帧离群点 (2m 以上的定位错误) 会造成一次真跳变. 上游应先做
  //     简单的离群点剔除; 本模块选择"宁可跳, 不可发散".
  if (std::hypot(dx, dy) > kJumpResetDist) {
    x_(0) = meas.x;
    x_(1) = meas.y;
    x_(2) = normalizeAngle(meas.theta);
    // 速度保留 (刚重定位时速度先验仍然有效), 协方差按测量噪声 + 过程噪声重建,
    // 保证有限且正定, 下一帧 update 还能继续修正.
    const double qv = std::max(config_.var_v, 1e-6);
    const double qw = std::max(config_.var_w, 1e-6);
    P_.setZero();
    P_.diagonal() << std::max(config_.var_pose, 1e-6),
      std::max(config_.var_pose, 1e-6),
      std::max(config_.var_yaw, 1e-6), qv, qw;
    t_ = std::max(t_, t);
    return;
  }

  Eigen::Matrix<double, 3, 5> H = Eigen::Matrix<double, 3, 5>::Zero();
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;
  H(2, 2) = 1.0;

  Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
  R(0, 0) = std::max(config_.var_pose, 1e-9);
  R(1, 1) = std::max(config_.var_pose, 1e-9);
  R(2, 2) = std::max(config_.var_yaw, 1e-9);

  Eigen::Vector3d residual;
  // 航向残差必须先归一化, 否则 179° vs -179° 会被当成 358° 的大残差,
  // 一帧就把车头拽反.
  residual << dx, dy, normalizeAngle(meas.theta - x_(2));

  const Eigen::Matrix3d S = H * P_ * H.transpose() + R;
  // 3x3 求逆, 每帧代价可忽略; 用 ldlt 而不是 inverse() 保留对称正定语义.
  const Eigen::Matrix<double, 5, 3> K =
    P_ * H.transpose() * S.ldlt().solve(Eigen::Matrix3d::Identity());

  x_ += K * residual;
  x_(2) = normalizeAngle(x_(2));
  clampVelocity();

  // Joseph 形式: P = (I-KH)P(I-KH)^T + K R K^T.
  // 比 (I-KH)P 的数值稳定性好, 长时间运行也不会把 P 跑成非对称/非正定.
  const Eigen::Matrix<double, 5, 5> IKH =
    Eigen::Matrix<double, 5, 5>::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();
  symmetrize();

  // t 只前进不后退: update 用的是"当前状态 + 新测量", 不是按测量时刻回放.
  // 迟到的测量 (t < t_) 仍然参与修正, 但不再把 stamp 拨回去 —— 真正的
  // "按时刻取位姿"由 PoseBuffer::at()/extrapolate() 负责.
  if (t > t_) { t_ = t; }
}

Pose2D PoseEkf::pose() const
{
  if (!initialized_) { return Pose2D(); }
  return Pose2D(x_(0), x_(1), x_(2));
}

VelocityCommand PoseEkf::velocity() const
{
  if (!initialized_) { return VelocityCommand(); }
  return VelocityCommand(x_(3), 0.0, x_(4));
}

void PoseEkf::clampVelocity()
{
  x_(3) = clampValue(x_(3), config_.max_v);
  x_(4) = clampValue(x_(4), config_.max_w);
}

void PoseEkf::symmetrize()
{
  P_ = 0.5 * (P_ + P_.transpose());
}

// ---------------------------------------------------------------------------
// PoseBuffer
// ---------------------------------------------------------------------------

void PoseBuffer::push(double t, const Pose2D & pose)
{
  if (!std::isfinite(t)) { return; }

  TimedPose sample;
  sample.t = t;
  sample.pose = Pose2D(
    std::isfinite(pose.x) ? pose.x : 0.0,
    std::isfinite(pose.y) ? pose.y : 0.0,
    normalizeAngle(pose.theta));

  // 常见路径: 时间单调递增, 直接追加 (O(1) 摊还).
  if (buffer_.empty() || t > buffer_.back().t) {
    buffer_.push_back(sample);
    return;
  }
  if (t == buffer_.back().t) {
    buffer_.back() = sample;  // 同一时刻重复到达: 用新值覆盖
    return;
  }

  // 乱序: 插到第一个 t 更大的样本前面. 位姿回调偶尔会因为多线程/网络
  // 乱序到达, 不排序会让 at() 的插值区间算错 (span 为负).
  const auto it = std::upper_bound(
    buffer_.begin(), buffer_.end(), t,
    [](double value, const TimedPose & element) { return value < element.t; });
  buffer_.insert(it, sample);
}

bool PoseBuffer::at(double t, Pose2D & out) const
{
  if (buffer_.empty() || !std::isfinite(t)) { return false; }
  if (t < buffer_.front().t) { return false; }
  // 晚于最新样本: 不做外推 (那是 extrapolate 的职责), 保持最新值.
  if (t >= buffer_.back().t) {
    out = buffer_.back().pose;
    return true;
  }

  const auto hi = std::upper_bound(
    buffer_.begin(), buffer_.end(), t,
    [](double value, const TimedPose & element) { return value < element.t; });
  const TimedPose & b = *hi;
  const TimedPose & a = *(hi - 1);

  const double span = b.t - a.t;
  const double ratio = span > 1e-9 ? (t - a.t) / span : 0.0;
  out.x = a.pose.x + ratio * (b.pose.x - a.pose.x);
  out.y = a.pose.y + ratio * (b.pose.y - a.pose.y);
  // 角度用最短弧: 3.10 -> -3.10 应该走 +0.083 的短边, 而不是 -6.2 的长边.
  out.theta = normalizeAngle(
    a.pose.theta + ratio * normalizeAngle(b.pose.theta - a.pose.theta));
  return true;
}

Pose2D PoseBuffer::extrapolate(double t, const VelocityCommand & cmd) const
{
  if (buffer_.empty()) { return Pose2D(); }

  const TimedPose & last = buffer_.back();
  const double dt = t - last.t;
  // t 早于最新样本 / 时间戳非法: 直接返回最新, 不倒退也不产生 NaN.
  if (!std::isfinite(dt) || dt <= 0.0) { return last.pose; }
  if (!std::isfinite(cmd.linear_x) || !std::isfinite(cmd.angular_z)) {
    return last.pose;
  }

  const double v = cmd.linear_x;
  const double w = cmd.angular_z;
  const double theta = last.pose.theta;
  Pose2D out;

  if (std::abs(w) < 1e-6) {
    // 直线: 用局部航向投影 (Euler 在 v 恒定下就是精确解).
    out.x = last.pose.x + v * dt * std::cos(theta);
    out.y = last.pose.y + v * dt * std::sin(theta);
    out.theta = theta;
  } else {
    // 差速圆弧的闭式解 (积分 vx=cosθ, vy=sinθ, θ'=ω), 比 Euler 外推准:
    // 半径 r = v/ω, 走 ω*dt 的弧.
    const double r = v / w;
    out.x = last.pose.x + r * (std::sin(theta + w * dt) - std::sin(theta));
    out.y = last.pose.y - r * (std::cos(theta + w * dt) - std::cos(theta));
    out.theta = normalizeAngle(theta + w * dt);
  }
  return out;
}

void PoseBuffer::prune(double now, double keep_s)
{
  if (buffer_.empty() || !std::isfinite(now)) { return; }

  const double cutoff = now - std::max(keep_s, 0.0);
  // 至少保留最新一帧: 没有锚点就既不能插值也不能外推.
  size_t drop = 0;
  while (drop + 1 < buffer_.size() && buffer_[drop].t < cutoff) { ++drop; }
  if (drop > 0) {
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(drop));
  }
}

}  // namespace core
}  // namespace rosiwit_navigation
