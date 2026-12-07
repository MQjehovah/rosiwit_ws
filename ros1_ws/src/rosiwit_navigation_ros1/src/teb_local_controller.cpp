#include "teb_local_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <boost/make_shared.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <tf/transform_datatypes.h>

#include "rosiwit_navigation/nav_core/costmap_layer.hpp"

namespace rosiwit_navigation
{
namespace controllers
{

namespace
{
double normAngle(double a)
{
  while (a > M_PI) { a -= 2.0 * M_PI; }
  while (a < -M_PI) { a += 2.0 * M_PI; }
  return a;
}
}  // namespace

bool TebLocalController::initialize(const core::ControllerConfig & config)
{
  cfg_ = config;
  max_vx_ = config.max_linear_velocity > 0.0 ? config.max_linear_velocity : 0.8;
  max_vw_ = config.max_angular_velocity > 0.0 ? config.max_angular_velocity : 1.0;
  goal_tol_ = config.xy_goal_tolerance > 0.0 ? config.xy_goal_tolerance : 0.1;

  // 参数按老项目 robot_tebplanner.yaml 的量级
  tcfg_.trajectory.teb_autosize = true;
  tcfg_.trajectory.dt_ref = 0.25;
  tcfg_.trajectory.max_samples = 100;
  tcfg_.trajectory.global_plan_overwrite_orientation = true;
  tcfg_.trajectory.allow_init_with_backwards_motion = false;
  tcfg_.trajectory.global_plan_viapoint_sep = 0.5;
  tcfg_.trajectory.via_points_ordered = true;
  tcfg_.trajectory.max_global_plan_lookahead_dist = 6.0;
  tcfg_.trajectory.control_look_ahead_poses = 1;
  tcfg_.trajectory.feasibility_check_no_poses = 4;

  // 全套 TEB: 开启同伦类（多种绕行拓扑）+ 多候选
  tcfg_.hcp.enable_homotopy_class_planning = true;
  tcfg_.hcp.max_number_classes = 3;

  tcfg_.robot.max_vel_x = max_vx_;
  tcfg_.robot.max_vel_x_backwards = 0.0;
  tcfg_.robot.max_vel_y = 0.0;
  tcfg_.robot.max_vel_theta = max_vw_;
  tcfg_.robot.acc_lim_x = config.max_accel_x > 0.0 ? config.max_accel_x : 0.3;
  tcfg_.robot.acc_lim_theta = config.max_accel_theta > 0.0 ? config.max_accel_theta : 0.5;
  tcfg_.robot.min_turning_radius = 0.0;

  tcfg_.goal_tolerance.xy_goal_tolerance = goal_tol_;
  tcfg_.goal_tolerance.complete_global_plan = false;

  tcfg_.obstacles.min_obstacle_dist =
      config.teb_min_obstacle_dist > 0.0 ? config.teb_min_obstacle_dist : 0.2;
  tcfg_.obstacles.inflation_dist =
      config.teb_inflation_dist > 0.0 ? config.teb_inflation_dist : 0.21;
  tcfg_.obstacles.include_costmap_obstacles = false;   // 障碍由本类手动喂
  tcfg_.obstacles.include_dynamic_obstacles = false;
  tcfg_.obstacles.obstacle_poses_affected = 25;

  tcfg_.optim.no_inner_iterations = 4;
  tcfg_.optim.no_outer_iterations = 3;
  tcfg_.optim.weight_optimaltime = config.teb_weight_time > 0.0 ? config.teb_weight_time : 2.0;
  tcfg_.optim.weight_shortest_path =
      config.teb_weight_shortest > 0.0 ? config.teb_weight_shortest : 10.0;
  tcfg_.optim.weight_obstacle =
      config.teb_weight_obstacle > 0.0 ? config.teb_weight_obstacle : 100.0;
  tcfg_.optim.weight_viapoint =
      config.teb_weight_path > 0.0 ? config.teb_weight_path : 500.0;
  tcfg_.optim.weight_kinematics_nh =
      config.teb_weight_kinematics > 0.0 ? config.teb_weight_kinematics : 1000.0;
  tcfg_.optim.weight_kinematics_forward_drive = 500.0;

  if (config.footprint.size() >= 3) {
    teb_local_planner::Point2dContainer verts;
    verts.reserve(config.footprint.size());
    for (const auto & p : config.footprint) {
      verts.emplace_back(p.first, p.second);
    }
    robot_model_ = boost::make_shared<teb_local_planner::PolygonRobotFootprint>(verts);
  } else {
    robot_model_ = boost::make_shared<teb_local_planner::PointRobotFootprint>();
  }

  static bool g2o_registered = false;
  if (!g2o_registered) {
    teb_local_planner::TebOptimalPlanner::registerG2OTypes();
    g2o_registered = true;
  }
  planner_.initialize(tcfg_, &obstacles_, robot_model_);
  init_done_ = true;
  return true;
}

void TebLocalController::setPath(const core::Path & path)
{
  path_ = path;
  idx_ = 0;
  planner_.clearPlanner();
}

void TebLocalController::reset()
{
  idx_ = 0;
  planner_.clearPlanner();
}

void TebLocalController::setVelocityLimit(double linear_x, double angular_z)
{
  if (linear_x > 0.0) {
    max_vx_ = linear_x;
    tcfg_.robot.max_vel_x = linear_x;
  }
  if (angular_z > 0.0) {
    max_vw_ = angular_z;
    tcfg_.robot.max_vel_theta = angular_z;
  }
}

double TebLocalController::getProgress() const
{
  if (path_.points.size() < 2) { return 1.0; }
  return static_cast<double>(idx_) / static_cast<double>(path_.points.size() - 1);
}

void TebLocalController::updateProgress(const core::Pose2D & pose)
{
  const size_t n = path_.points.size();
  if (n < 2) { return; }
  // 线段投影 (不是最近顶点): 直角弯处不会卡在弯顶
  size_t best_i = idx_;
  double best_d2 = std::numeric_limits<double>::max();
  const size_t end = std::min(n - 1, idx_ + 120);
  for (size_t i = idx_; i < end; ++i) {
    const auto & a = path_.points[i].pose;
    const auto & b = path_.points[i + 1].pose;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double l2 = dx * dx + dy * dy;
    if (l2 < 1e-12) { continue; }
    double t = ((pose.x - a.x) * dx + (pose.y - a.y) * dy) / l2;
    t = std::max(0.0, std::min(1.0, t));
    const double qx = a.x + t * dx, qy = a.y + t * dy;
    const double d2 = (pose.x - qx) * (pose.x - qx) + (pose.y - qy) * (pose.y - qy);
    if (d2 < best_d2) { best_d2 = d2; best_i = i; }
  }
  if (best_i > idx_) { idx_ = best_i; }
}

core::VelocityCommand TebLocalController::computeVelocityCommand(
    const core::Pose2D & pose, const core::VelocityCommand & current_velocity)
{
  if (!init_done_ || path_.points.size() < 2) { return {0.0, 0.0, 0.0}; }
  updateProgress(pose);
  const size_t n = path_.points.size();

  // initial plan: [机器人当前位姿] + 前方 ~6m 路径 (map 系)
  std::vector<geometry_msgs::PoseStamped> plan;
  plan.reserve(80);
  {
    geometry_msgs::PoseStamped s;
    s.header.frame_id = "map";
    s.pose.position.x = pose.x;
    s.pose.position.y = pose.y;
    s.pose.orientation = tf::createQuaternionMsgFromYaw(pose.theta);
    plan.push_back(s);
  }
  double acc = 0.0;
  for (size_t i = idx_; i < n; ++i) {
    const auto & q = path_.points[i].pose;
    const auto & prev = plan.back().pose.position;
    acc += std::hypot(q.x - prev.x, q.y - prev.y);
    if (acc > 6.0) { break; }
    geometry_msgs::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = q.x;
    p.pose.position.y = q.y;
    p.pose.orientation = tf::createQuaternionMsgFromYaw(q.theta);
    plan.push_back(p);
  }
  if (plan.size() < 2) { return {0.0, 0.0, 0.0}; }

  // 局部 costmap -> PointObstacle (隔点采样, 控制数量)
  obstacles_.clear();
  if (costmap_.data.size() >= 2 && costmap_.info.resolution > 1e-6) {
    const int w = static_cast<int>(costmap_.info.width);
    const int h = static_cast<int>(costmap_.info.height);
    const double res = costmap_.info.resolution;
    const double ox = costmap_.info.origin.position.x;
    const double oy = costmap_.info.origin.position.y;
    const int stride = 2;
    for (int gy = 0; gy < h; gy += stride) {
      for (int gx = 0; gx < w; gx += stride) {
        const int idx = gy * w + gx;
        if (idx < 0 || idx >= static_cast<int>(costmap_.data.size())) { continue; }
        if (costmap_.data[idx] >= core::kCostLethal) {
          const double wx = ox + (gx + 0.5) * res;
          const double wy = oy + (gy + 0.5) * res;
          obstacles_.push_back(boost::make_shared<teb_local_planner::PointObstacle>(wx, wy));
        }
      }
    }
    // 防止障碍太多拖垮优化
    if (obstacles_.size() > 600) {
      obstacles_.erase(obstacles_.begin() + 600, obstacles_.end());
    }
  }
  // HomotopyClassPlanner 在 initialize 时持有 &obstacles_ 指针, 原地更新即可

  geometry_msgs::Twist start_vel;
  start_vel.linear.x = current_velocity.linear_x;
  start_vel.angular.z = current_velocity.angular_z;
  if (!planner_.plan(plan, &start_vel, false)) {
    return {0.0, 0.0, 0.0};
  }
  double vx = 0.0, vy = 0.0, w = 0.0;
  if (!planner_.getVelocityCommand(vx, vy, w, 1)) {
    return {0.0, 0.0, 0.0};
  }
  vx = std::max(-max_vx_, std::min(max_vx_, vx));
  w = std::max(-max_vw_, std::min(max_vw_, w));
  (void)normAngle;
  return {vx, 0.0, w};
}

bool TebLocalController::isGoalReached(const core::Pose2D & pose) const
{
  if (path_.points.empty()) { return true; }
  if (idx_ + 3 < path_.points.size()) { return false; }
  const auto & g = path_.points.back().pose;
  return std::hypot(g.x - pose.x, g.y - pose.y) < goal_tol_;
}

}  // namespace controllers
}  // namespace rosiwit_navigation
