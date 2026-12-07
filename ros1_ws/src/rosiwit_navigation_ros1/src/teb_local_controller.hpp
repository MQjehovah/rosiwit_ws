// TEB（官方 teb_local_planner 源码）在新节点里的控制器实现。
// 直接使用 vendored 的 teb_local_planner 0.8.4 的 TebOptimalPlanner 核心：
//   - 每一拍把「机器人当前位姿 + 前方路径」作为 initial plan 喂进去；
//   - 用新节点自己的局部 costmap 生成 ObstContainer（PointObstacle）；
//   - 调 planner.plan() + getVelocityCommand() 得到 (v, w)。
// 不是包一层预编译 .so，而是复用仓库里的官方源码。
#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <teb_local_planner/homotopy_class_planner.h>
#include <teb_local_planner/obstacles.h>
#include <teb_local_planner/optimal_planner.h>
#include <teb_local_planner/robot_footprint_model.h>
#include <teb_local_planner/teb_config.h>

#include "rosiwit_navigation/nav_core/i_controller.hpp"
#include "rosiwit_navigation/nav_core/obstacle_predictor.hpp"

namespace rosiwit_navigation
{
namespace controllers
{

class TebLocalController : public core::IControllerStrategy
{
public:
  bool initialize(const core::ControllerConfig & config) override;
  void setPath(const core::Path & path) override;
  core::VelocityCommand computeVelocityCommand(
      const core::Pose2D & current_pose,
      const core::VelocityCommand & current_velocity) override;
  bool isGoalReached(const core::Pose2D & current_pose) const override;
  size_t getCurrentWaypointIndex() const override { return idx_; }
  double getProgress() const override;
  void reset() override;
  void setVelocityLimit(double linear_x, double angular_z) override;
  std::string getName() const override { return "teb_local"; }
  std::string getVersion() const override { return "0.8.4"; }
  void setObstacles(const core::ObstacleArray & /*obstacles*/) override {}
  void setLocalCostmap(const core::CostmapGrid & grid) override { costmap_ = grid; }
  bool supportsFootprint() const override { return true; }
  bool supportsMultiDirection() const override { return false; }

  // ---- 动态障碍 (轨迹预测 -> TEB 障碍容器) ----
  // 两种接法, 任选其一:
  //   1) setTrackedObstacles(): 给一帧带速度的跟踪障碍, 控制器每拍用当前位姿
  //      自己预测 (推荐: 位姿永远是最新的, 节点侧只需一行转换).
  //   2) setPredictedObstacles(): 节点侧已经预测好, 直接注入预测帧.
  void setTrackedObstacles(const std::vector<core::ObstacleMotion> & obstacles);
  void setPredictedObstacles(const core::PredictionFrame & frame);
  bool hasTrackedObstacles() const { return !tracked_obstacles_.empty(); }
  /// 总开关 (默认开)。
  void setDynamicObstaclePrediction(bool enable) { predict_dynamic_ = enable; }
  bool dynamicObstaclePrediction() const { return predict_dynamic_; }
  /// 预测时长 (s); 会同步裁掉超过它的采样时刻。
  void setPredictionHorizon(double horizon);
  /// 每拍最多往 TEB 里加多少个预测点障碍 (默认 120)。
  void setMaxPredictionObstacles(size_t n) { max_prediction_obstacles_ = n; }
  /// 最近一拍真实加入 TEB 的预测点数量 (诊断用)。
  size_t predictedObstacleCount() const { return predicted_count_; }
  std::string getDiagnostics() const override;

private:
  void updateProgress(const core::Pose2D & pose);
  /// 把动态障碍在未来时刻的位置铺成 PointObstacle 追加到 obstacles_。
  void appendPredictedObstacles(const core::Pose2D & pose, double stamp);

  core::ControllerConfig cfg_;
  core::Path path_;
  core::CostmapGrid costmap_;
  teb_local_planner::TebConfig tcfg_;
  teb_local_planner::HomotopyClassPlanner planner_;
  teb_local_planner::ObstContainer obstacles_;
  teb_local_planner::RobotFootprintModelPtr robot_model_;
  size_t idx_ = 0;
  double max_vx_ = 0.8;
  double max_vw_ = 1.0;
  double goal_tol_ = 0.1;
  bool init_done_ = false;

  // 动态障碍预测
  core::ObstaclePredictor predictor_;
  std::vector<core::ObstacleMotion> tracked_obstacles_;
  core::PredictionFrame predicted_frame_;
  int predicted_frame_ttl_ = 0;          ///< 注入帧还能消费几拍 (防过期走廊)
  bool predict_dynamic_ = true;
  size_t max_prediction_obstacles_ = 120;
  size_t predicted_count_ = 0;
  double clock_ = 0.0;                   ///< 内部单调时钟 (由 control_dt 累加)
};

}  // namespace controllers
}  // namespace rosiwit_navigation
