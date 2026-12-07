// ============================================================================
// cbf_safety_filter.hpp — 差速底盘上的 CBF 风格安全滤波 (ROS 无关)
//
// 职责
//   包在任意控制器输出之后, 把 (v, ω) 修正到"安全可行集"里:
//     * 在加速度窗口内采样候选 (v, ω);
//     * 对每条候选做前向仿真 (速度障碍思想);
//     * 轨迹上 footprint 到障碍/代价地图的最小距离必须 >= min_dist;
//     * 轨迹末端继续按 brake_decel 减速到 0, 验证"沿轨迹能停住";
//     * 在可行候选里选最接近 desired 的一条;
//     * 可行集为空时回退到"最大减速", 而不是瞬时归零.
//
// 这是一个工程近似的 CBF: 严格 CBF 需要连续动力学 + 控制仿射约束求解,
// 这里用离散候选 + 前向仿真代替, 算子只保证"预测轨迹不进入障碍膨胀区
// 且能停下", 不提供形式化不变性证明.
//
// 约束
//   * 只依赖 nav_core 的类型/代价地图/footprint/距离场, 不含任何 ROS 头;
//   * 非线程安全: 每个控制通道一个实例.
// ============================================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE__CBF_SAFETY_FILTER_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE__CBF_SAFETY_FILTER_HPP_

#include <utility>
#include <vector>

#include "rosiwit_navigation/nav_core/obstacle_distance.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

struct CbfConfig
{
  // ---- 必需参数 ----
  double max_v = 0.8;             // 线速度绝对上限 (m/s)
  double max_w = 1.2;             // 角速度绝对上限 (rad/s)
  double max_accel = 0.6;         // 线加速度上限 (m/s^2)
  double min_dist = 0.10;         // footprint 到障碍/代价地图的最小允许距离 (m)
  double horizon = 0.8;           // 前向仿真时长 (s)
  double dt = 0.1;                // 仿真积分步长 (s); 调用方 dt 非法时也用它

  // ---- 可选调参 ----
  // 角加速度上限 (rad/s^2): 防止安全层把 ω 从 +1 瞬间翻到 -1.
  double max_angular_accel = 1.5;
  // 仿真末端"能否停住"的制动减速度 (m/s^2); <=0 时用 max_accel.
  double brake_decel = 0.6;
  // 候选网格分辨率 (每轴采样数, 至少 3). 越大越平滑, 计算量线性增长.
  int v_samples = 7;
  int w_samples = 11;
  // ω 平滑项权重: 抑制在两条代价接近的候选之间左右跳.
  double w_smooth_weight = 0.15;
  // 车体轮廓 (base 系, 米). 为空时退化为"只看中心点".
  Footprint footprint;
  double footprint_spacing = 0.10;  // 轮廓边采样间距 (m)
};

class CbfSafetyFilter
{
public:
  CbfSafetyFilter() = default;

  /// 校验参数并预计算 footprint 采样点. 参数非法时返回 false 且保持未初始化.
  bool initialize(const CbfConfig & config);

  /// 过滤一拍控制器指令.
  /// @param pose     当前位姿 (map 系)
  /// @param desired  控制器原始指令 (lateral_y 会被清零: 差速底盘没有横移)
  /// @param costmap  局部代价地图 (可无效/空: 此时只检查 predicted_obstacles)
  /// @param predicted_obstacles 预测障碍圆 (map 系, 半径已包含膨胀余量;
  ///                            本拍前向仿真内按静止圆处理, 动态障碍请传预测位置)
  /// @param dt       距上一拍的真实时间 (s); <=0 时用 config.dt
  /// @return 安全可行且最接近 desired 的指令; 无可行解时为最大减速指令
  VelocityCommand filter(const Pose2D & pose,
                         const VelocityCommand & desired,
                         const CostmapGrid & costmap,
                         const ObstacleArray & predicted_obstacles,
                         double dt);

  /// 清空内部速度记忆 (切换任务/恢复后调用). 不会改变参数.
  void reset();

  const CbfConfig & config() const { return config_; }

  /// 上一拍实际输出 (加速度限幅的起点).
  const VelocityCommand & lastCommand() const { return last_; }

  /// 上一拍是否走了"无解 -> 最大减速"回退分支 (诊断用).
  bool fallbackActive() const { return fallback_active_; }

  /// 上一拍所选轨迹的最小 clearance (m); 回退时是当前位姿的 clearance.
  /// 没有代价地图且没有障碍物时为一个大数 (1e9).
  double lastMinClearance() const { return last_min_clearance_; }

private:
  /// 仿真一条常速圆弧 + 末端制动轨迹, 检查全程 clearance >= min_dist.
  /// 返回 false 表示不可行; min_clearance 返回轨迹上的最小值.
  bool trajectorySafe(const Pose2D & start, double v, double w,
                      const ObstacleArray & obstacles,
                      double & min_clearance) const;

  /// 位姿处 footprint 到障碍/代价地图的最小距离.
  /// 代价地图窗口外返回 -1 (按不可行处理: fail-safe).
  double poseClearance(const Pose2D & pose,
                       const ObstacleArray & obstacles) const;

  /// 没有可行解时的最大减速: v 向 0 靠, ω 向 0 靠, 各自受加速度限幅.
  VelocityCommand brakeFallback(double dt) const;

  CbfConfig config_;
  std::vector<std::pair<double, double>> footprint_samples_;
  ObstacleDistance distance_;  // 每拍用当前 costmap 重建
  bool initialized_ = false;
  VelocityCommand last_;
  bool fallback_active_ = false;
  double last_min_clearance_ = 0.0;
};

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE__CBF_SAFETY_FILTER_HPP_
