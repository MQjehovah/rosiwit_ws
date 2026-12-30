// ============================================================================
// rosiwit_navigation_ros1_node.cpp
// rosiwit_navigation 的 ROS1 接口层: 仅做 ROS1 <-> 算法核心(NavigationFactory)
// 的桥接. 算法核心完全 ROS 无关, 与 ROS2 节点 (ros_interface/navigation_node)
// 共享同一份代码 (源码由 ../../../src/rosiwit_navigation 内联构建).
//
// 两套入口共用同一控制循环:
//   * 原生: /goal_pose, /nav_stop, /cmd_vel ...
//   * robot_movebase 兼容: /RobotNaviCmdAction + /movebase_cmd_vel 等旧话题
//     (报文解析在 movebase_protocol, ROS 收发在 movebase_interface;
//      运行状态机在算法层 core::ActionTask, 不在本文件里做行为决策).
// ============================================================================
#include <ros/ros.h>

#include <deque>
#include <map>
#include <mutex>
#include <thread>
#include <atomic>
#include <chrono>
#include <condition_variable>

#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <visualization_msgs/MarkerArray.h>
#include <boost/property_tree/json_parser.hpp>
#include <std_msgs/String.h>
#include <rosiwit_navigation_ros1/CoveragePermit.h>
#include <rosiwit_navigation_ros1/MotionFeedback.h>
#include "rosiwit_navigation/nav_core/angular_braking.hpp"
#include "rosiwit_navigation/nav_core/cleaning_motion.hpp"
#include "rosiwit_navigation/nav_core/cleaning_supervision.hpp"
#include <geometry_msgs/TwistStamped.h>
#include <std_srvs/Trigger.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <queue>
#include <fstream>
#include <sstream>
#include <string>
#include <future>
#include <utility>
#include <vector>

#include <boost/bind.hpp>

#include "rosiwit_navigation/nav_core/navigation_factory.hpp"
#include "rosiwit_navigation/nav_core/rpp_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"
#include "rosiwit_navigation/nav_core/safety_monitor.hpp"
#include "rosiwit_navigation/nav_core/velocity_shaper.hpp"
#include "rosiwit_navigation/nav_core/straight_tracking.hpp"
#include "rosiwit_navigation/nav_core/obstacle_tracker.hpp"
#include "rosiwit_navigation/nav_core/voxel_layer.hpp"
#include "rosiwit_navigation/nav_core/rgbd_obstacle_filter.hpp"
#include "rosiwit_navigation/nav_core/charger_detector.hpp"
#include "rosiwit_navigation/nav_core/docking_controller.hpp"
#include "rosiwit_navigation/nav_core/costmap_layer.hpp"
#include "rosiwit_navigation/nav_core/layered_costmap.hpp"
#include "rosiwit_navigation/nav_core/costmap_layers.hpp"
#include "rosiwit_navigation/nav_core/planner_view_cache.hpp"
#include "rosiwit_navigation/nav_core/obstacle_window.hpp"
#include "rosiwit_navigation/nav_core/planning_attempts.hpp"
#include "rosiwit_navigation/nav_core/action_task.hpp"
#include "rosiwit_navigation/nav_core/coverage_grid.hpp"
#include "rosiwit_navigation/nav_core/motion_metrics.hpp"
#include "rosiwit_navigation/nav_core/motion_guard.hpp"
#include "rosiwit_navigation/nav_core/pose_ekf.hpp"
#include "rosiwit_navigation/nav_core/speed_profile.hpp"
#include "rosiwit_navigation/nav_core/cbf_safety_filter.hpp"
#include "rosiwit_navigation/nav_core/footprint.hpp"
#include "rosiwit_navigation/nav_core/localization_health.hpp"
#include "rosiwit_navigation/nav_core/edge_cleaning.hpp"
#include "rosiwit_navigation/nav_core/edge_transitions.hpp"
#include "rosiwit_navigation/nav_core/confined_navigation.hpp"
#include "constraint_host.hpp"
#include "planner_config.hpp"
#include "rosiwit_navigation/nav_core/path_centering.hpp"
#include <xzrobot_ros_dependency/SlamInfo.h>
#include <xzrobot_ros_dependency/VirtualObstacles.h>
#include <xzrobot_ros_dependency/ChassisInfo.h>
#include "path_smoother.hpp"
#include "trajectory_parameterizer.hpp"
#include "movebase_protocol.h"
#include "crash_handler.h"
#include "movebase_interface.h"
#include "follow_path_sequence.h"
#include "teb_local_controller.hpp"
#include "pure_pursuit_controller.hpp"
#include "mppi_sampler.hpp"
#ifdef ROSIWIT_NAV_STALL_TEST
#include "../test/nav_stall_injector.hpp"
#endif

// 算法核心命名空间 (ROS2 薄层同样使用 rosiwit_navigation 前缀).
using namespace rosiwit_navigation;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace
{

double yawFromQuat(const geometry_msgs::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

geometry_msgs::Quaternion quatFromYaw(double yaw)
{
  geometry_msgs::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

double normalizeAngle(double a)
{
  while (a > M_PI) { a -= 2.0 * M_PI; }
  while (a < -M_PI) { a += 2.0 * M_PI; }
  return a;
}

std::vector<std::pair<double, double>> toPolygon(const std::vector<double> & flat)
{
  std::vector<std::pair<double, double>> polygon;
  for (size_t i = 0; i + 1 < flat.size(); i += 2) {
    polygon.emplace_back(flat[i], flat[i + 1]);
  }
  return polygon;
}

bool pointInPolygon(double x, double y, const core::Footprint & polygon)
{
  bool inside = false;
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const double xi = polygon[i].first, yi = polygon[i].second;
    const double xj = polygon[j].first, yj = polygon[j].second;
    if (((yi > y) != (yj > y)) &&
        (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) {
      inside = !inside;
    }
  }
  return inside;
}

double pointSegmentDistance(double px, double py,
                            double ax, double ay, double bx, double by)
{
  const double dx = bx - ax;
  const double dy = by - ay;
  const double len2 = dx * dx + dy * dy;
  if (len2 <= 1e-12) { return std::hypot(px - ax, py - ay); }
  double t = ((px - ax) * dx + (py - ay) * dy) / len2;
  t = std::max(0.0, std::min(1.0, t));
  return std::hypot(px - (ax + t * dx), py - (ay + t * dy));
}

double pointPolygonDistance(double x, double y, const core::Footprint & polygon)
{
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    best = std::min(best, pointSegmentDistance(
      x, y, polygon[j].first, polygon[j].second,
      polygon[i].first, polygon[i].second));
  }
  return best;
}

}  // namespace

class RosiwitNavigationRos1Node
{
public:
  RosiwitNavigationRos1Node(ros::NodeHandle & nh, ros::NodeHandle & pnh)
  : nh_(nh), pnh_(pnh), tf_listener_(tf_buffer_), is_navigating_(false), is_paused_(false)
  {
    loadParams();
    setupCore();
    setupRos();
    control_spinner_ = std::make_unique<ros::AsyncSpinner>(1, &control_queue_);
    // Start workers only after setupRos has installed both velocity publishers.
    try {
      command_watchdog_thread_ = std::thread(
        &RosiwitNavigationRos1Node::commandWatchdogLoop, this);
      costmap_worker_ = std::thread(&RosiwitNavigationRos1Node::costmapWorkerLoop, this);
      control_spinner_->start();
      if (action_spinner_) action_spinner_->start();
      ROS_INFO("[rosiwit_navigation_ros1] node started (planner=%s, controller=%s; "
               "costmap worker off the ROS spinner)", planner_name_.c_str(),
               controller_name_.c_str());
    } catch (...) {
      stopWorkers();
      throw;
    }
  }

private:
  // ---- 参数 ----
  void loadParams()
  {
    pnh_.param<double>("controller_frequency", controller_frequency_, 20.0);
    pnh_.param<double>("planner_frequency", planner_frequency_, 1.0);
    pnh_.param<double>("max_velocity_x", max_velocity_x_, 0.5);
    pnh_.param<double>("min_velocity_x", min_velocity_x_, -0.5);
    pnh_.param<double>("max_velocity_theta", max_velocity_theta_, 1.0);
    pnh_.param<double>("goal_tolerance_xy", goal_tolerance_xy_, 0.1);
    pnh_.param<double>("goal_tolerance_yaw", goal_tolerance_yaw_, 0.1);
    pnh_.param<double>("lookahead_distance", lookahead_distance_, 0.6);
    pnh_.param<double>("min_lookahead_distance", min_lookahead_distance_, 0.3);
    pnh_.param<double>("max_lookahead_distance", max_lookahead_distance_, 0.9);
    // 前瞻 = clamp(offset + gain*|v|, min, max). gain 以前写死 1.0, 于是
    // min_lookahead_distance 在 rpp 里永远不生效 (rpp 还额外写死 0.35 硬底)。
    pnh_.param<double>("lookahead_gain", lookahead_gain_, 0.8);
    // nav2 RPP: 前瞻按 v*lookahead_time 缩放, 夹在 [min,max]
    pnh_.param<bool>("use_velocity_scaled_lookahead_dist", use_velocity_scaled_lookahead_dist_, true);
    pnh_.param<double>("lookahead_time", lookahead_time_, 1.5);
    // nav2 rotation_shim 语义: 航向差 > rotate_to_heading_min_angle 且车没走 -> 原地转
    pnh_.param<bool>("use_rotate_to_heading", use_rotate_to_heading_, true);
    pnh_.param<double>("rotate_to_heading_min_angle", rotate_to_heading_min_angle_, 0.3925);
    pnh_.param<double>("rotate_to_heading_angular_vel", rotate_to_heading_angular_vel_, 1.8);
    // nav2 RPP 调速: 曲率 / 碰撞检测 / 末段
    pnh_.param<double>("regulated_linear_scaling_min_radius", regulated_linear_scaling_min_radius_, 0.9);
    pnh_.param<double>("regulated_linear_scaling_min_speed", regulated_linear_scaling_min_speed_, 0.2);
    pnh_.param<double>("approach_velocity_scaling_dist", approach_velocity_scaling_dist_, 0.6);
    pnh_.param<double>("min_approach_linear_velocity", min_approach_linear_velocity_, 0.05);
    // RPP path-following obstacle avoidance must see obstacles before the safety
    // stop margin (front footprint + safety_stop_margin) is entered. Otherwise
    // the controller follows a path with only footprint clearance, safety stop
    // triggers, and the robot deadlocks close to the obstacle.
    pnh_.param<double>("rpp_front_safety_margin", rpp_front_safety_margin_, 0.15);
    // 门区直穿 (窄口 lane / door mode)
    pnh_.param<bool>("door_lane_enabled", door_lane_enabled_, true);
    pnh_.param<double>("lane_width", lane_width_, 0.95);
    pnh_.param<double>("lane_engage_dist", lane_engage_dist_, 1.0);
    pnh_.param<double>("lane_exit_dist", lane_exit_dist_, 0.4);
    pnh_.param<double>("lane_max_speed", lane_max_speed_, 0.20);
    pnh_.param<double>("lane_max_omega", lane_max_omega_, 0.03);
    pnh_.param<double>("lane_freeze_max_heading", lane_freeze_max_heading_, 0.25);
    pnh_.param<double>("inflation_radius", inflation_radius_, 0.5);
    // nav2 inflation_layer: 膨胀代价 = 100*exp(-factor*(d - inscribed))。
    // 越小 -> 势场越宽越"温和", 规划器越愿意走通道中轴 (窄道推荐做法)。
    pnh_.param<double>("inflation_cost_scaling_factor", inflation_cost_scaling_factor_, 1.0);
    pnh_.param<double>("robot_radius", robot_radius_, 0.21);
    pnh_.param<int>("planner_max_iterations", planner_max_iterations_, 200000);
    pnh_.param<double>("planner_timeout", planner_timeout_, 2.0);
    // 加权 A* 倍率: 以前只用了成员默认 2.0, YAML 同名键无效 (改配置不生效)
    pnh_.param<double>("planner_heuristic_weight", planner_heuristic_weight_,
                       planner_heuristic_weight_);
    // 运动 profile: clean(清洁导航, 禁止倒车) | free(自由导航, 允许倒车)
    pnh_.param<std::string>("motion_profile", motion_profile_, "clean");
    pnh_.param<std::string>("free_planner", free_planner_, "hybrid_astar");
    pnh_.param<std::string>("clean_planner", clean_planner_, "astar");
    pnh_.param<bool>("planner_allow_reverse", planner_allow_reverse_, true);
    pnh_.param<double>("planner_max_reverse_distance", planner_max_reverse_distance_, 1.0);
    pnh_.param<double>("max_accel_x", max_accel_x_, 0.4);
    pnh_.param<double>("max_accel_theta", max_accel_theta_, 0.8);
    pnh_.param<int>("mppi_horizon", mppi_horizon_, 30);
    pnh_.param<int>("mppi_samples", mppi_samples_, 300);
    pnh_.param<double>("mppi_dt", mppi_dt_, 0.0);
    pnh_.param("mppi_async_hz", mppi_hz_, 0.);
    pnh_.param("mppi_command_ttl", mppi_ttl_, .2);
    pnh_.param<double>("mppi_lambda", mppi_lambda_, 0.2);
    pnh_.param<double>("mppi_sigma_v", mppi_sigma_v_, 0.25);
    pnh_.param<double>("mppi_sigma_w", mppi_sigma_w_, 0.12);
    pnh_.param<double>("mppi_path_weight", mppi_path_weight_, 10.0);
    pnh_.param<double>("mppi_heading_weight", mppi_heading_weight_, 5.0);
    pnh_.param<double>("mppi_obstacle_weight", mppi_obstacle_weight_, 20.0);
    pnh_.param<double>("mppi_control_weight", mppi_control_weight_, 0.05);
    pnh_.param<double>("mppi_speed_weight", mppi_speed_weight_, 2.0);
    pnh_.param<double>("mppi_goal_weight", mppi_goal_weight_, 15.0);
    pnh_.param<double>("mppi_angular_weight", mppi_angular_weight_, 2.0);
    pnh_.param<double>("mppi_clearance_ref", mppi_clearance_ref_, 0.35);
    pnh_.param<double>("mppi_twirl_weight", mppi_twirl_weight_, 0.1);
    // NMPC (path_controller_name=nmpc 时生效)
    pnh_.param<int>("nmpc_horizon", nmpc_horizon_, 25);
    pnh_.param<int>("nmpc_iterations", nmpc_iterations_, 3);
    pnh_.param<double>("nmpc_weight_path", nmpc_weight_path_, 10.0);
    pnh_.param<double>("nmpc_weight_heading", nmpc_weight_heading_, 6.0);
    pnh_.param<double>("nmpc_weight_velocity", nmpc_weight_velocity_, 4.0);
    pnh_.param<double>("nmpc_weight_accel", nmpc_weight_accel_, 0.5);
    pnh_.param<double>("nmpc_weight_jerk", nmpc_weight_jerk_, 0.5);
    pnh_.param<double>("nmpc_weight_alpha", nmpc_weight_alpha_, 0.3);
    pnh_.param<double>("nmpc_weight_obstacle", nmpc_weight_obstacle_, 50.0);
    pnh_.param<double>("nmpc_obstacle_dist", nmpc_obstacle_dist_, 0.35);
    pnh_.param<double>("nmpc_goal_tolerance", nmpc_goal_tolerance_, 0.10);
    // DWA (controller_name/path_controller_name=dwa)
    pnh_.param<double>("dwa_sim_time", dwa_sim_time_, 1.0);
    pnh_.param<int>("dwa_v_samples", dwa_v_samples_, 10);
    pnh_.param<int>("dwa_w_samples", dwa_w_samples_, 10);
    pnh_.param<double>("dwa_weight_carrot", dwa_weight_carrot_, 1.0);
    pnh_.param<double>("dwa_weight_heading", dwa_weight_heading_, 0.6);
    pnh_.param<double>("dwa_weight_path", dwa_weight_path_, 0.8);
    pnh_.param<double>("dwa_weight_clearance", dwa_weight_clearance_, 0.5);
    pnh_.param<double>("dwa_weight_twirl", dwa_weight_twirl_, 0.15);
    pnh_.param<double>("dwa_weight_smooth", dwa_weight_smooth_, 0.15);
    pnh_.param<double>("dwa_weight_speed", dwa_weight_speed_, 0.2);
    pnh_.param<double>("dwa_weight_oscillation", dwa_weight_oscillation_, 0.8);
    pnh_.param<double>("dwa_weight_progress", dwa_weight_progress_, 0.5);
    pnh_.param<double>("dwa_weight_stall", dwa_weight_stall_, 0.5);

    pnh_.param<std::string>("global_frame", global_frame_, "map");
    pnh_.param<std::string>("robot_frame", robot_frame_, "base_link");
    pnh_.param<std::string>("map_frame", map_frame_, "map");
    pnh_.param<std::string>("planner_name", planner_name_, "astar");
    pnh_.param<std::string>("controller_name", controller_name_, "pure_pursuit");
    // 沿清洁路径 (navi_cmd=3) 用的控制器; 空 = 与 controller_name 相同.
    pnh_.param<std::string>("path_controller_name", path_controller_name_, "lqr");
    pnh_.param<std::string>("odom_topic", odom_topic_, "/odom");
    pnh_.param<std::string>("map_topic", map_topic_, "/map");
    pnh_.param<std::string>("scan_topic", scan_topic_, "/scan");
    pnh_.param<std::string>("goal_topic", goal_topic_, "/goal_pose");
    pnh_.param<std::string>("nav_stop_service", nav_stop_service_, "/nav_stop");
    pnh_.param<std::string>("global_path_topic", global_path_topic_, "/global_path");
    pnh_.param<std::string>("local_path_topic", local_path_topic_, "/local_path");
    pnh_.param<std::string>("global_costmap_topic", global_costmap_topic_, "/global_costmap");
    pnh_.param<std::string>("local_costmap_topic", local_costmap_topic_, "/local_costmap");
    pnh_.param<std::string>("goal_status_topic", goal_status_topic_, "/goal_status");
    pnh_.param<std::string>("diagnostics_topic", diagnostics_topic_, "/nav_diagnostics");
    pnh_.param<std::string>("nav_debug_state_topic", nav_debug_state_topic_, "/nav/debug/state");
    pnh_.param<double>("nav_debug_state_rate", nav_debug_state_rate_, 2.0);
    nav_debug_state_rate_ = std::min(10.0, std::max(0.5, nav_debug_state_rate_));
    // 运动指标 (jerk/横向加速度/跟踪误差/停车次数): 只读日志, 不影响控制
    pnh_.param<bool>("motion_metrics_enabled", motion_metrics_enabled_, true);
    pnh_.param<std::string>("motion_metrics_csv", motion_metrics_csv_, "");
    // 位姿 EKF + 时延补偿 (默认关闭, 实车标定噪声后再开)
    pnh_.param<bool>("pose_ekf_enabled", pose_ekf_enabled_, false);
    pose_ekf_cfg_.var_v = pnh_.param<double>("pose_ekf_var_v", pose_ekf_cfg_.var_v);
    pose_ekf_cfg_.var_w = pnh_.param<double>("pose_ekf_var_w", pose_ekf_cfg_.var_w);
    pose_ekf_cfg_.var_pose = pnh_.param<double>("pose_ekf_var_pose", pose_ekf_cfg_.var_pose);
    pose_ekf_cfg_.var_yaw = pnh_.param<double>("pose_ekf_var_yaw", pose_ekf_cfg_.var_yaw);
    pose_ekf_.setConfig(pose_ekf_cfg_);
    // CBF 安全层 (控制器输出后、applySafety 前的平滑安全滤波)
    pnh_.param<bool>("cbf_enabled", cbf_enabled_, false);
    pnh_.param<double>("cbf_min_dist", cbf_min_dist_, 0.10);
    pnh_.param<double>("cbf_horizon", cbf_horizon_, 0.8);
    pnh_.param<double>("cbf_max_accel", cbf_max_accel_, max_accel_x_);
    pnh_.param<int>("cbf_v_samples", cbf_v_samples_, 7);
    pnh_.param<int>("cbf_w_samples", cbf_w_samples_, 11);
    pnh_.param<std::string>("tracked_obstacles_topic", tracked_obstacles_topic_,
                            "/tracked_obstacles");

    // 传感器 fail-safe
    pnh_.param<double>("map_timeout", map_timeout_, 0.0);
    pnh_.param<double>("scan_timeout", scan_timeout_, 0.5);
    pnh_.param<double>("cloud_timeout", cloud_timeout_, 1.0);
    pnh_.param<bool>("require_scan", require_scan_, true);
    pnh_.param<bool>("require_cloud", require_cloud_, false);

    // 重规划滞回
    pnh_.param<double>("replan_max_interval", replan_max_interval_, 30.0);
    pnh_.param<bool>("resume_replan_speed", resume_replan_speed_, true);
    pnh_.param<double>("replan_min_interval", replan_min_interval_, 1.5);
    pnh_.param<bool>("replan_on_blocked", replan_on_blocked_, true);
    // 阻塞只检查机器人前方一段, 且连续 N 次才重规划 (避免单帧噪声/身后路径触发)
    pnh_.param<double>("replan_lookahead", replan_lookahead_, 3.0);
    pnh_.param<double>("replan_skip_distance", replan_skip_distance_, 0.5);
    pnh_.param<int>("replan_blocked_frames", replan_blocked_frames_, 2);
    // 目标点容错 (m): 目标压在墙脚/膨胀带/未建图边时, 规划器在半径内找
    // 最近的 footprint-free 格. 对齐 nav2_navfn_planner 的 tolerance.
    pnh_.param<double>("planner_goal_tolerance", planner_goal_tolerance_, 0.5);

    // costmap 构建节流 (scan 回调不再每个 scan 都做完整聚类)
    pnh_.param<double>("costmap_update_rate", costmap_update_rate_, 10.0);

    // RViz "2D Nav Goal" 默认发 /move_base_simple/goal (不是 /goal_pose).
    pnh_.param<std::string>("rviz_goal_topic", rviz_goal_topic_,
                            "/move_base_simple/goal");
    pnh_.param<bool>("rviz_goal_align_yaw", rviz_goal_align_yaw_, true);

    pnh_.param<bool>("safety_enabled", safety_enabled_, true);
    pnh_.param<bool>("safety_slowdown_enabled", safety_slowdown_enabled_, true);
    // 只做"传感器盲区"过滤 (0.10m). 车身轮廓由 body_polygon 排除 ——
    // 以前 0.25m 的圆 + 大矩形自过滤会把整块安全区一起吃掉, STOP 永不触发.
    pnh_.param<double>("safety_self_filter_radius", safety_self_filter_radius_, 0.10);
    pnh_.param<bool>("safety_fail_safe_on_timeout", safety_fail_safe_on_timeout_, true);
    pnh_.param<double>("safety_source_timeout", safety_source_timeout_, 0.5);
    pnh_.param<double>("safety_slowdown_ratio", safety_slowdown_ratio_, 0.5);
    pnh_.param<bool>("safety_approach_enabled", safety_approach_enabled_, true);
    pnh_.param<double>("safety_time_before_collision", safety_time_before_collision_, 2.0);
    pnh_.param<bool>("controller_debug_probe", controller_debug_probe_, false);
    // 滞回 (nav2 trigger/release_consecutive_points): 连续 N 帧才进入/释放,
    // 单帧噪声不会再让 stop/slow 来回跳.
    // 原地转安全半径 = max|footprint 顶点| + 该余量. 0 = 退回矩形旋转区.
    pnh_.param<double>("safety_rotation_radius_margin", safety_rotation_radius_margin_, 0.10);
    // 点数阈值: 以前只在代码里写死 (4/6), YAML 里的同名键完全无效
    pnh_.param<int>("safety_stop_max_points", safety_stop_max_points_, safety_stop_max_points_);
    pnh_.param<int>("safety_slowdown_max_points", safety_slowdown_max_points_,
                    safety_slowdown_max_points_);
    pnh_.param<int>("safety_stop_trigger_frames", safety_stop_trigger_frames_, 1);
    pnh_.param<int>("safety_stop_release_frames", safety_stop_release_frames_, 3);
    pnh_.param<int>("safety_slowdown_trigger_frames", safety_slowdown_trigger_frames_, 1);
    pnh_.param<int>("safety_slowdown_release_frames", safety_slowdown_release_frames_, 2);
    // 动态安全区: 按车体几何 + 制动距离生成, 避免固定多边形与巷道宽度打架
    pnh_.param<bool>("safety_dynamic_geometry", safety_dynamic_geometry_, true);
    pnh_.param<bool>("safety_swept_geometry", safety_swept_geometry_, false);
    pnh_.param<double>("safety_brake_decel", safety_brake_decel_, 0.8);
    pnh_.param<double>("safety_reaction_time", safety_reaction_time_, 0.2);
    pnh_.param<double>("safety_stop_margin", safety_stop_margin_, 0.05);
    pnh_.param<double>("safety_side_margin", safety_side_margin_, 0.03);
    pnh_.param<double>("safety_turn_margin", safety_turn_margin_, 0.05);
    pnh_.param<double>("safety_slowdown_extra", safety_slowdown_extra_, 0.30);
    // 扫掠减速"看多远"(s): 以前 slowdown_extra 只写进没人读的 cfg.slowdown_extra,
    // 扫掠分支用的是硬编码 0.8 -> 减速距离完全无法调。现在两者指向同一处。
    pnh_.param<double>("safety_slowdown_lookahead", safety_slowdown_lookahead_,
                       safety_slowdown_extra_);
    pnh_.param<double>("safety_scale_slew_rate", safety_scale_slew_rate_, 1.0);
    pnh_.param<double>("safety_scale_dt", safety_scale_dt_, 0.1);
    // 近障碍限速 (legacy v*=d/1.8 / nav2 collision_monitor 的连续降速):
    // 用 2D 激光在行进走廊里的最近距离直接压线速度, 避免"规划能过、控制器
    // 却按 0.5m/s 贴过去, 安全层只能硬停" (2026-11-03 实车贴墙事故).
    pnh_.param<bool>("clearance_speed_limit", clearance_speed_limit_, true);
    pnh_.param<double>("clearance_brake_decel", clearance_brake_decel_, 0.8);
    pnh_.param<double>("clearance_front_offset", clearance_front_offset_, 0.45);
    pnh_.param<double>("clearance_stop_margin", clearance_stop_margin_, 0.15);
    pnh_.param<double>("clearance_side_buffer", clearance_side_buffer_, 0.02);
    // 车身轮廓外扩: 只排除轮廓内的点 (nav2 exclusion_zones.robot_body)
    pnh_.param<double>("safety_body_margin", safety_body_margin_, 0.02);
    pnh_.param<double>("motion_response_timeout", motion_response_timeout_, 0.8);
    std::vector<double> stop_poly, slow_poly, footprint;
    // 侧向 0.345 = 车体半宽 0.33 + 15mm: 0.8m 门洞 (±0.40) 能过, 车体扫掠内仍有保护
    std::vector<double> default_stop{0.55, -0.345, 0.95, -0.345, 0.95, 0.345, 0.55, 0.345};
    std::vector<double> default_slow{0.55, -0.55, 1.15, -0.55, 1.15, 0.55, 0.55, 0.55};
    const std::vector<double> default_footprint{-0.25, -0.22, 0.25, -0.22, 0.25, 0.22, -0.25, 0.22};
    pnh_.param<std::vector<double>>("safety_stop_polygon", stop_poly, default_stop);
    pnh_.param<std::vector<double>>("safety_slowdown_polygon", slow_poly, default_slow);
    pnh_.param<std::vector<double>>("safety_footprint", footprint, default_footprint);
    // 按运动状态切换的 STOP 区 (nav2 VelocityPolygon)
    std::vector<double> default_back{-0.75, -0.345, -0.35, -0.345, -0.35, 0.345, -0.75, 0.345};
    std::vector<double> default_rot{-0.50, -0.55, 0.80, -0.55, 0.80, 0.55, -0.50, 0.55};
    std::vector<double> back_poly, rot_poly;
    pnh_.param<std::vector<double>>("safety_stop_polygon_backward", back_poly, default_back);
    pnh_.param<std::vector<double>>("safety_stop_polygon_rotation", rot_poly, default_rot);
    safety_stop_poly_ = stop_poly;
    safety_slow_poly_ = slow_poly;
    safety_back_poly_ = back_poly;
    safety_rot_poly_ = rot_poly;

    // ---- 指令整形 / 死手 / 仲裁 (nav2 velocity_smoother + twist_mux) ----
    pnh_.param<double>("velocity_timeout", velocity_timeout_, 0.6);
    pnh_.param<double>("deadband_velocity_v", deadband_velocity_v_, 0.0);
    pnh_.param<double>("deadband_velocity_w", deadband_velocity_w_, 0.0);
    pnh_.param<std::string>("teleop_topic", teleop_topic_, "");
    pnh_.param<double>("teleop_timeout", teleop_timeout_, 0.5);
    // 恢复: 清图 / 原地转 / 等待 (nav2 行为树的系统级恢复)
    pnh_.param<bool>("recovery_clear_costmaps", recovery_clear_costmaps_, true);
    pnh_.param<double>("recovery_spin_angle_deg", recovery_spin_angle_deg_, 60.0);
    pnh_.param<double>("recovery_spin_timeout", recovery_spin_timeout_, 6.0);
    pnh_.param<double>("recovery_wait_sec", recovery_wait_sec_, 2.0);
    // 配置自检: 生效值与 yaml 不一致/非法时直接报错 (strict 时退出)
    pnh_.param<bool>("strict_config", strict_config_, false);

    // 与 3D 前端相同的车体自过滤: /scan 在 base 系下落在车体包围盒内的点
    // 不进入 costmap/safety. 只过滤车体内部, 车外近障碍仍保留.
    pnh_.param<bool>("scan_self_filter_enabled", scan_self_filter_enabled_, true);

pnh_.param<double>("scan_self_x_min", scan_self_x_min_, -0.45);
    pnh_.param<double>("scan_self_x_max", scan_self_x_max_, 0.75);
    pnh_.param<double>("scan_self_y_min", scan_self_y_min_, -0.55);
    pnh_.param<double>("scan_self_y_max", scan_self_y_max_, 0.55);

    safety_footprint_poly_ = footprint;   // APPROACH 模型用的车体轮廓

    pnh_.param<bool>("tracking_enabled", tracking_enabled_, true);
    pnh_.param<double>("tracking_horizon", tracking_horizon_, 0.5);
    pnh_.param<double>("tracking_cluster_distance", tracking_cluster_distance_, 0.35);
    pnh_.param<int>("tracking_confirm_hits", tracking_confirm_hits_, 3);
    pnh_.param<double>("tracking_max_radius", tracking_max_radius_, 1.2);
    pnh_.param<double>("tracking_min_prediction_speed", tracking_min_prediction_speed_, 0.15);
    core::ObstacleTrackerConfig tracking_cfg;
    tracking_cfg.cluster_distance = tracking_cluster_distance_;
    tracking_cfg.confirm_hits = tracking_confirm_hits_;
    tracking_cfg.max_radius = tracking_max_radius_;
    tracking_cfg.min_prediction_speed = tracking_min_prediction_speed_;
    tracker_.setConfig(tracking_cfg);

    pnh_.param<bool>("voxel_enabled", voxel_enabled_, true);
    pnh_.param<std::string>("voxel_cloud_topic", voxel_cloud_topic_, "/world_cloud");
    pnh_.param<double>("voxel_resolution", voxel_resolution_, 0.10);
    pnh_.param<double>("voxel_min_height", voxel_min_height_, -0.20);
    pnh_.param<double>("voxel_max_height", voxel_max_height_, 2.00);
    pnh_.param<double>("voxel_decay", voxel_decay_, 2.0);
    pnh_.param<double>("voxel_inflation", voxel_inflation_, 0.15);
    pnh_.param<int>("voxel_max_points", voxel_max_points_, 200000);
    core::VoxelLayerConfig voxel_cfg;
    voxel_cfg.resolution = voxel_resolution_;
    voxel_cfg.min_height = voxel_min_height_;
    voxel_cfg.max_height = voxel_max_height_;
    voxel_cfg.decay_time = voxel_decay_;
    voxel_cfg.inflation = voxel_inflation_;
    voxel_layer_.setConfig(voxel_cfg);

    // ---- RGB-D 点云辅助障碍源 (导航自己订阅 /camera_0X/depth/points) ----
    // 默认五路全开; 后视 03 只在倒车时计入; 只进局部代价地图, 不进全局/安全停车/fail-safe.
    pnh_.param<bool>("rgbd_obstacle_enabled", rgbd_obstacle_enabled_, true);
    pnh_.param<std::vector<std::string>>("rgbd_obstacle_cameras", rgbd_camera_ids_,
                                         std::vector<std::string>{"01", "02", "03", "04", "05"});
    pnh_.param<std::vector<std::string>>("rgbd_obstacle_reverse_only_cameras",
                                         rgbd_reverse_only_ids_,
                                         std::vector<std::string>{"03"});
    pnh_.param<std::string>("rgbd_obstacle_topic_prefix", rgbd_obstacle_topic_prefix_,
                            "/camera_");
    pnh_.param<double>("rgbd_obstacle_rate", rgbd_obstacle_rate_, 5.0);
    pnh_.param<double>("rgbd_obstacle_min_range", rgbd_obstacle_min_range_, 0.3);
    pnh_.param<double>("rgbd_obstacle_max_range", rgbd_obstacle_max_range_, 3.0);
    pnh_.param<double>("rgbd_obstacle_min_height", rgbd_obstacle_min_height_, 0.10);
    pnh_.param<double>("rgbd_obstacle_max_height", rgbd_obstacle_max_height_, 1.20);
    pnh_.param<double>("rgbd_obstacle_voxel", rgbd_obstacle_voxel_, 0.05);
    pnh_.param<int>("rgbd_obstacle_min_cell_points", rgbd_obstacle_min_cell_points_, 2);
    pnh_.param<int>("rgbd_obstacle_confirm_hits", rgbd_obstacle_confirm_hits_, 2);
    pnh_.param<int>("rgbd_obstacle_confirm_window", rgbd_obstacle_confirm_window_, 3);
    pnh_.param<double>("rgbd_obstacle_self_margin", rgbd_obstacle_self_margin_, 0.05);
    pnh_.param<double>("rgbd_obstacle_decay", rgbd_obstacle_decay_, 1.5);
    pnh_.param<int>("rgbd_obstacle_max_points", rgbd_obstacle_max_points_, 2000);
    if (rgbd_obstacle_enabled_) {
      core::VoxelLayerConfig rgbd_voxel_cfg;
      rgbd_voxel_cfg.resolution = rgbd_obstacle_voxel_;
      // 高度已在 core::RgbdObstacleFilter 里按相对车体高度过滤; 这里不重复卡 z.
      rgbd_voxel_cfg.min_height = -1e6;
      rgbd_voxel_cfg.max_height = 1e6;
      rgbd_voxel_cfg.decay_time = rgbd_obstacle_decay_;
      rgbd_voxel_cfg.inflation = 0.0;
      rgbd_voxel_cfg.max_voxels = 50000;
      rgbd_voxel_layer_ = std::make_unique<core::VoxelLayer>(rgbd_voxel_cfg);
    }

    // ---- 充电桩识别 / 对桩退桩 (action navi_cmd=10 对桩 / 11 退桩; 旧 robot_movebase 移植) ----
    pnh_.param<double>("charge_intensity_threshold", charge_intensity_threshold_, 450.0);
    pnh_.param<double>("charge_distance_threshold", charge_distance_threshold_, 1.8);
    pnh_.param<double>("charge_angle_threshold", charge_angle_threshold_, 0.85);
    pnh_.param<double>("charge_min_range", charge_min_range_, 0.05);
    pnh_.param<std::string>("chassis_info_topic", chassis_info_topic_,
                            "/driver/chassis/info");
    pnh_.param<double>("dock_approach_distance", dock_approach_distance_, 1.0);
    pnh_.param<double>("dock_approach_speed", dock_approach_speed_, 0.15);
    pnh_.param<double>("dock_forward_speed", dock_forward_speed_, 0.05);
    pnh_.param<double>("dock_turn_speed", dock_turn_speed_, 0.30);
    pnh_.param<double>("dock_jump_threshold", dock_jump_threshold_, 0.20);
    pnh_.param<double>("dock_timeout", dock_timeout_, 25.0);
    pnh_.param<double>("dock_charger_timeout", dock_charger_timeout_, 0.8);
    pnh_.param<double>("dock_contact_timeout", dock_contact_timeout_, 1.0);
    pnh_.param<double>("dock_max_push_distance", dock_max_push_distance_, 1.2);
    pnh_.param<double>("dock_set_dist", dock_set_dist_, 2.3);
    pnh_.param<double>("dock_check_reach_dist", dock_check_reach_dist_, 0.3);
    pnh_.param<double>("dock_undock_max_yaw_diff", dock_undock_max_yaw_diff_, 0.64);
    {
      core::ChargerDetectorConfig ccfg;
      ccfg.intensity_threshold = charge_intensity_threshold_;
      ccfg.max_distance = charge_distance_threshold_;
      ccfg.max_angle = charge_angle_threshold_;
      ccfg.min_range = charge_min_range_;
      charger_detector_.setConfig(ccfg);
      core::DockingConfig dcfg;
      dcfg.approach_distance = dock_approach_distance_;
      dcfg.approach_speed = dock_approach_speed_;
      dcfg.forward_speed = dock_forward_speed_;
      dcfg.turn_speed = dock_turn_speed_;
      dcfg.jump_threshold = dock_jump_threshold_;
      dcfg.perception_timeout = dock_timeout_;
      dcfg.dock_set_dist = dock_set_dist_;
      dcfg.check_reach_dist = dock_check_reach_dist_;
      dcfg.undock_max_yaw_diff = dock_undock_max_yaw_diff_;
      docking_controller_.setConfig(dcfg);
    }

    // ---- 分层代价地图 (B1): 同一个层集合, 不同视图 ----
    pnh_.param<bool>("keepout_enabled", keepout_enabled_, true);
    pnh_.param<std::string>("virtual_obstacles_topic", virtual_obstacles_topic_,
                            "/virtual_obstacles");
    pnh_.param<std::string>("keepout_frame", keepout_frame_, "map");
    {
      std::vector<std::string> specs;
      pnh_.param<std::vector<std::string>>(
        "speed_limit_zones", specs, std::vector<std::string>());
      std::vector<core::SpeedLimitLayer::Zone> zones;
      for (const auto & spec : specs) {
        core::SpeedLimitLayer::Zone zone;
        if (core::SpeedLimitLayer::parseRectZone(spec, zone, max_velocity_x_)) {
          zones.push_back(zone);
        } else {
          ROS_WARN("[rosiwit_navigation_ros1] bad speed_limit_zones entry: %s",
                   spec.c_str());
        }
      }
      speed_limit_layer_.setZones(zones);
      if (!zones.empty()) {
        ROS_INFO("[rosiwit_navigation_ros1] speed limit zones: %zu", zones.size());
      }
    }
    keepout_layer_ = std::make_shared<core::KeepoutLayer>();
    keepout_layer_->setActive(keepout_enabled_);
    planner_static_layer_ = std::make_shared<core::StaticLayer>(true);
    local_static_layer_ = std::make_shared<core::StaticLayer>(false);
    local_scan_layer_ = std::make_shared<core::PointsLayer>("scan", 0.0);
    local_track_layer_ = std::make_shared<core::CirclesLayer>("tracked");
    local_voxel_layer_ = std::make_shared<core::PointsLayer>("voxel", 0.0);
    // 规划视图: 静态地图 + 禁行区 (规划器自己按 footprint 膨胀)
    planner_layers_.addLayer(planner_static_layer_);
    planner_layers_.addLayer(keepout_layer_);
    // 控制视图: 静态 + 激光 + 跟踪 + 体素 + 禁行区, 不膨胀 (footprint 负责车体)
    local_layers_.addLayer(local_static_layer_);
    local_layers_.addLayer(local_scan_layer_);
    local_layers_.addLayer(local_track_layer_);
    local_layers_.addLayer(local_voxel_layer_);
    local_layers_.addLayer(keepout_layer_);

    // ---- robot_movebase 兼容层 ----
    pnh_.param<bool>("movebase_compat_enabled", movebase_compat_enabled_, true);
    pnh_.param<std::string>("cmd_vel_topic", cmd_vel_topic_, "/cmd_vel");
    pnh_.param<double>("movebase_default_speed", movebase_default_speed_, 0.0);
    pnh_.param<double>("movebase_back_speed", movebase_back_speed_, 0.1);
    pnh_.param<double>("movebase_rotate_speed", movebase_rotate_speed_, 0.6);
    pnh_.param<double>("movebase_stuck_timeout", movebase_stuck_timeout_, 60.0);
    pnh_.param<double>("movebase_goal_yaw_tolerance", movebase_goal_yaw_tolerance_,
                       goal_tolerance_yaw_);
    // 末端对齐限时: 位置已到、但原地转被安全层拦住时, 不能无限等 (实测窄处
    // 旋转圆 0.757m > 通道一半 -> 每拍 STOP)。超时后按"位置到达"收尾并告警。
    pnh_.param<double>("final_rotate_timeout", final_rotate_timeout_, 3.0);
    pnh_.param<double>("movebase_rotate_tolerance", movebase_rotate_tolerance_, 0.05);
    std::vector<double> movebase_footprint;
    pnh_.param<std::vector<double>>("movebase_robot_footprint", movebase_footprint, footprint);
    movebase_footprint_.clear();
    for (size_t i = 0; i + 1 < movebase_footprint.size(); i += 2) {
      geometry_msgs::Point point;
      point.x = movebase_footprint[i];
      point.y = movebase_footprint[i + 1];
      point.z = 0.0;
      movebase_footprint_.push_back(point);
    }
    if (movebase_default_speed_ <= 0.0) { movebase_default_speed_ = max_velocity_x_; }

    // ---- 动态覆盖清洁 (navi_cmd=20) ----
    pnh_.param<double>("coverage_sweep_width", coverage_sweep_width_, 0.5);
    pnh_.param<double>("coverage_max_speed", coverage_max_speed_, 0.4);
    pnh_.param("coverage_use_app_map_area", coverage_use_app_map_area_, true);
    coverage_config_.tool_width = coverage_sweep_width_;
    pnh_.param("coverage_tool_x", coverage_config_.tool_offset_x, 0.0);
    pnh_.param("coverage_tool_y", coverage_config_.tool_offset_y, 0.0);
    pnh_.param("coverage_overlap", coverage_config_.overlap, 0.0);
    pnh_.param("coverage_skip_rows", coverage_config_.skip_rows, false);
    pnh_.param("coverage_smooth_turns", coverage_config_.smooth_turns, false);
    pnh_.param("coverage_max_turn_curvature", coverage_config_.max_turn_curvature, 0.);
    pnh_.param("coverage_optimize_order", coverage_config_.optimize_order, false);
    pnh_.param("coverage_joint_order", coverage_config_.joint_order, false);
    pnh_.param("coverage_order_budget_ms", coverage_config_.order_budget_ms, 20.);
    pnh_.param("coverage_compensate_tool", coverage_config_.compensate_tool, false);
    pnh_.param("coverage_async_plan", coverage_async_, false);
    pnh_.param("coverage_cleaning_routes", coverage_config_.cleaning_routes, false);
    pnh_.param("coverage_route_budget_ms", coverage_config_.route_budget_ms, 250.);
    pnh_.param("coverage_edge_side", coverage_edge_side_, 0);
    pnh_.param("edge_supervision", edge_supervision_, false);
    pnh_.param("edge_boundary_transitions", edge_transitions_, false);
    pnh_.param("coverage_swing_feedback", swing_feedback_, false);
    pnh_.param("coverage_recovery_arm", coverage_config_.recovery_arm, 0.);
    pnh_.param("coverage_confirm_candidates", confirm_candidates_, false);
    pnh_.param("coverage_verify_clean", verify_clean_, false);
    pnh_.param("coverage_retry_seconds", retry_seconds_, 60.);
    coverage_config_.retry_limit = std::max(0,pnh_.param<int>("coverage_retry_cells",100));
    pnh_.param("drive_slip_linear_limit", linear_slip_limit_, 0.);
    pnh_.param("coverage_recovery_x", coverage_config_.recovery_x, 0.0);
    pnh_.param("coverage_recovery_y", coverage_config_.recovery_y, 0.0);
    pnh_.param("coverage_recovery_width", coverage_config_.recovery_width, 0.0);
    pnh_.param("coverage_quality_feedback", coverage_config_.quality_feedback, false);
    pnh_.param("coverage_post_pass_inspection", coverage_config_.post_pass_inspection, false);
    pnh_.param("coverage_resweep_dirt", coverage_config_.resweep_dirt, false);
    pnh_.param("clean_feedback_required", clean_required_, false);
    pnh_.param("clean_feedback_timeout", clean_timeout_, 0.5);
    constraint_.load(nh_,pnh_,robot_frame_);
    pnh_.param("cleaning_constrain_follow_path",constrain_follow_,true);
    if (constraint_.ready()) {
      const auto g=constraint_->geometry();
      coverage_sweep_width_=coverage_config_.tool_width=g.brush_width;
      coverage_config_.tool_offset_x=g.brush_x;
      coverage_config_.tool_offset_y=g.brush_y;
      coverage_config_.recovery_width=g.bar_width;
      coverage_config_.recovery_x=g.bar_x;
      coverage_config_.recovery_y=g.bar_y;
      coverage_config_.recovery_arm=g.arm;
      const double k=constraint_->curvatureLimit();
      if (coverage_config_.max_turn_curvature<=0 || coverage_config_.max_turn_curvature>k)
        coverage_config_.max_turn_curvature=k;
      clean_required_=true;
      swing_feedback_=g.measured_joint;
    }
    pnh_.param("drive_track", track_, 0.0);
    pnh_.param("drive_wheel_limit", wheel_limit_, 0.0);
    pnh_.param("drive_wheel_dynamics", wheel_dynamics_, false);
    pnh_.param("drive_wheel_accel", wheel_accel_, 0.6);
    pnh_.param("drive_wheel_jerk", wheel_jerk_, 2.0);
    pnh_.param("drive_slip_yaw_limit", slip_limit_, 0.0);
    pnh_.param("drive_load_feedback", load_feedback_, false);
    pnh_.param("drive_adaptive_limits", adaptive_enabled_, false);
    pnh_.param("mppi_smooth_weight", smooth_weight_, 0.0);
    pnh_.param("mppi_increment_sampling", increment_sampling_, false);
    pnh_.param<double>("coverage_resolution", coverage_resolution_, 0.05);
    pnh_.param<double>("coverage_replan_period", coverage_replan_period_, 10.0);
    pnh_.param<double>("coverage_horizon", coverage_horizon_, 2.5);
    pnh_.param<double>("coverage_retry_timeout", coverage_retry_timeout_, 10.0);
    pnh_.param<double>("coverage_blocked_retry_seconds",
                       coverage_blocked_retry_seconds_, 30.0);
    // 旋转被安全层挡住多久开始后退脱困 / 退多快多久 / 最多几次
    pnh_.param<double>("coverage_rot_blocked_timeout", cov_rot_blocked_timeout_, 1.2);
    pnh_.param<double>("coverage_backoff_speed", cov_backoff_speed_, 0.12);
    pnh_.param<double>("coverage_backoff_time", cov_backoff_time_, 0.7);
    pnh_.param<double>("coverage_rot_hold_time", cov_rot_hold_time_, 0.25);
    pnh_.param<int>("coverage_backoff_max", cov_backoff_max_, 2);
    pnh_.param<double>("coverage_complete_rate", coverage_complete_rate_, 0.99);
    pnh_.param<double>("coverage_obstacle_lookahead", coverage_obstacle_lookahead_, 2.0);
    pnh_.param<double>("coverage_blocked_inflation", coverage_blocked_inflation_, 0.10);
    pnh_.param<double>("coverage_plan_inflation", coverage_plan_inflation_, 0.0);
    pnh_.param<double>("coverage_plan_robot_radius", coverage_plan_robot_radius_, 0.0);
    // 行间掉头: 0 = 原地转; 0.25 = 半圆弧 (R = 行距/2, 需要行端有 R 的转弯余量)
    pnh_.param<double>("coverage_turn_radius", coverage_turn_radius_, 0.0);
    // headland 环宽度: 0 = 不做; = sweep 时先绕边界一圈. 规则矩形区域行线本来
    // 就能贴到边界, 开环只增加 8~10m 空跑; 边带漏的时候才开.
    pnh_.param<double>("coverage_headland_width", coverage_headland_width_, 0.0);
    // 门洞切分: 可通行宽度 <= 该值就切单元. 实测(两室一门洞 26 m²)覆盖率
    // 只 +0.04%、路径 +9%、原地转 16->29 次, 默认关闭; 需要时再开.
    pnh_.param<double>("coverage_doorway_width", coverage_doorway_width_, 0.0);
    pnh_.param<std::string>("coverage_controller_name", coverage_controller_name_,
                            "pure_pursuit");
    pnh_.param<std::string>("coverage_report_path", coverage_report_path_, "");

    // 长方形车体的 footprint-aware 控制: 控制器按 footprint 采样点查 raw costmap.
    pnh_.param<bool>("footprint_aware_control", footprint_aware_control_, false);
    pnh_.param<bool>("dwa_use_footprint", dwa_use_footprint_, true);
    pnh_.param<bool>("cusp_rotate_enabled", cusp_rotate_enabled_, false);
    // 往返路径的折返改为"原路倒车" (默认开; 关掉回退到 cusp_rotate/直线跟踪)
    pnh_.param<bool>("back_and_forth_enabled", back_and_forth_enabled_, true);
    // 起步原地旋转默认关: 车头离墙 15cm 时转 30° 就把前角扫进墙里
    // (实车 2026-11-04 12:59 "起步旋转撞墙"). 直接交给控制器边走边纠向.
    pnh_.param<bool>("initial_rotate_enabled", initial_rotate_enabled_, false);
    pnh_.param<double>("footprint_sample_spacing", footprint_sample_spacing_, 0.05);
    // 负余量: 轮廓内缩后做碰撞检查. 0=严格按车体; 0.02 允许贴边 2cm,
    // 是 0.75m 车身过 0.75m 通道的必要条件 (栅格离散本身占 ~0.1m).
    pnh_.param<double>("footprint_shrink", footprint_shrink_, 0.0);
    // 规划余量: 规划器用"车体轮廓 + margin"生成路径, 保证控制器(车体轮廓 +
    // 实时 scan)跟得上; 0.66m 车体 + 0.06m -> 0.78m 巷道仍可规划.
    pnh_.param<double>("planner_footprint_margin", planner_footprint_margin_, 0.06);
    pnh_.param<double>("path_resample_step", path_resample_step_, 0.08);
    // 规划器只看位置, 末端航向交给 final_rotate (nav2 goal_checker 分工)
    pnh_.param<bool>("plan_goal_yaw_from_bearing", plan_goal_yaw_from_bearing_, true);
    // 路径 ESDF 居中: 把路径推到通道几何中轴 (窄门/窄通道决定性)。
    // max_shift 限住单点偏移, 防止把路径推进门的另一侧。
    pnh_.param<bool>("path_centering_enabled", path_centering_enabled_, true);
    pnh_.param<double>("path_centering_max_shift", path_centering_max_shift_, 0.15);
    configured_footprint_.clear();
    controller_footprint_.clear();  // 实际是否启用由 setupCore 按控制器能力决定
    // 规划器/控制器统一车体轮廓；优先读显式 footprint，缺失时回退到
    // movebase_robot_footprint / safety_footprint（166 三处目前是同一组点）。
    std::vector<double> robot_footprint;
    pnh_.param<std::vector<double>>("footprint", robot_footprint,
                                    std::vector<double>{});
    if (robot_footprint.empty()) robot_footprint = movebase_footprint;
    if (robot_footprint.empty()) robot_footprint = footprint;
    configured_footprint_ = toPolygon(robot_footprint);
    if (footprint_shrink_ > 1e-6) {
      configured_footprint_ = insetFootprint(configured_footprint_, footprint_shrink_);
    }

    // 车身排除区 = 真实 footprint 的包围盒外扩 safety_body_margin.
    // 只排除轮廓内的点, 车外近处障碍全部保留 -> STOP 区才可能被触发.
    // 车体圆模型自检: 内切(原点->边最小) / 外接(原点->顶点最大) / 半宽.
    // robot_radius 只是 A* 兜底用的圆模型, 与真实轮廓差太多会分别导致
    // "走廊被判死" 或 "车头方向不够保守".
    {
      double inscribed = 1e9;
      double circum = 0.0;
      double half_w = 0.0;
      for (size_t i = 0; i < configured_footprint_.size(); ++i) {
        const auto & a = configured_footprint_[i];
        const auto & b = configured_footprint_[(i + 1) % configured_footprint_.size()];
        const double ex = b.first - a.first;
        const double ey = b.second - a.second;
        const double l2 = ex * ex + ey * ey;
        double tp = l2 > 1e-12 ? -(a.first * ex + a.second * ey) / l2 : 0.0;
        tp = std::max(0.0, std::min(1.0, tp));
        inscribed = std::min(inscribed, std::hypot(a.first + tp * ex, a.second + tp * ey));
        circum = std::max(circum, std::hypot(a.first, a.second));
        half_w = std::max(half_w, std::fabs(a.second));
      }
      ROS_INFO("[nav] footprint 圆模型: 内切 %.3f / 外接 %.3f / 半宽 %.3f m; "
               "robot_radius=%.3f (A* 兜底用)", inscribed, circum, half_w, robot_radius_);
      if (robot_radius_ + 1e-6 < inscribed) {
        ROS_WARN("[nav] robot_radius < 内切圆: 圆模型会在车体投影内放行, 依赖 footprint 检查兜底");
      } else if (robot_radius_ > half_w + 0.05) {
        ROS_WARN("[nav] robot_radius(%.3f) 明显大于车体半宽(%.3f): 0.8m 级门洞可能被 A* 判死",
                 robot_radius_, half_w);
      }
    }
    buildBodyPolygon();
    configureSafetyLayer();
    {
      core::VelocityShaperConfig scfg;
      scfg.max_v = max_velocity_x_;
      scfg.max_w = max_velocity_theta_;
      scfg.max_acc_v = max_accel_x_;
      scfg.max_acc_w = max_accel_theta_;
      scfg.max_jerk_v = pnh_.param<double>("velocity_shaper_jerk_v", 0.0);
      scfg.max_jerk_w = pnh_.param<double>("velocity_shaper_jerk_w", 0.0);
      scfg.deadband_v = deadband_velocity_v_;
      scfg.deadband_w = deadband_velocity_w_;
      velocity_shaper_.configure(scfg);
      ROS_INFO("[rosiwit_navigation_ros1] footprint inset %.3fm for collision checks "
               "(窄道通过能力: 车身 + 2x栅格离散)", footprint_shrink_);
    }
    // 规划器用外扩轮廓: 路径离墙 >= planner_footprint_margin, 保证控制器
    // (用车身轮廓 + 实时 scan) 能跟得上; 0.66m 车体 + 0.06m 余量 -> 0.78m
    // 巷道仍可规划, 满足 0.8~0.85m 场景.
    planner_footprint_ = insetFootprint(configured_footprint_, -planner_footprint_margin_);
    if (footprint_aware_control_) {
      controller_footprint_ = configured_footprint_;
    }

    core::ActionTaskConfig task_cfg;
    task_cfg.goal_yaw_tolerance = movebase_goal_yaw_tolerance_;
    task_cfg.rotate_tolerance = movebase_rotate_tolerance_;
    task_cfg.stuck_timeout = movebase_stuck_timeout_;
    task_cfg.progress_distance = 0.25;
    task_cfg.progress_yaw = 0.15;
    task_cfg.back_speed = movebase_back_speed_;
    task_cfg.rotate_speed = movebase_rotate_speed_;
    action_task_.configure(task_cfg);

    pnh_.param<bool>("recovery_enabled", recovery_enabled_, true);
    pnh_.param<int>("recovery_max_attempts", recovery_max_attempts_, 2);
    // 恢复只允许规划得到的倒车路径. 不再保留 primitive 后退/旋转后备.
    pnh_.param<double>("recovery_back_distance", recovery_back_distance_, 0.60);
    pnh_.param<double>("recovery_timeout", recovery_timeout_, 20.0);
    pnh_.param("narrow_passage_speed", passage_speed_, .18);
    pnh_.param("recovery_turnaround", turnaround_enabled_, true);
    pnh_.param("recovery_blocked_timeout", blocked_timeout_, 60.0);
    // 运动看门狗 / 安全停障恢复 / 定位健康门控
    pnh_.param<double>("nav_no_progress_timeout", no_progress_timeout_, 8.0);
    pnh_.param<double>("nav_safety_stop_timeout", safety_stop_timeout_, 2.0);
    pnh_.param<double>("slam_info_timeout", slam_info_timeout_, 2.0);
  pnh_.param<bool>("require_localization_source", require_localization_source_, true);
  pnh_.param<int>("localization_init_policy", localization_init_policy_, 1);
  pnh_.param<int>("localization_no_score_policy", localization_no_score_policy_, 1);
  pnh_.param<bool>("localization_teleop_bypass", localization_teleop_bypass_, true);
  pnh_.param<bool>("edge_cleaning_enabled", edge_cleaning_enabled_, false);
    if (constraint_.ready() && configured_footprint_.size()>=3) {
      auto body=core::footprintBounds(configured_footprint_,{});
      const auto tools=constraint_->envelope();
      for (const auto & q:tools) {
        body.min_x=std::min(body.min_x,q.first);
        body.max_x=std::max(body.max_x,q.first);
        body.min_y=std::min(body.min_y,q.second);
        body.max_y=std::max(body.max_y,q.second);
      }
      process_envelope_={{body.min_x,body.min_y},{body.max_x,body.min_y},
                         {body.max_x,body.max_y},{body.min_x,body.max_y}};
    }
    edge_config_.body = configured_footprint_;
    pnh_.param("edge_predictive", edge_config_.predictive, false);
    edge_config_.tool_x = coverage_config_.tool_offset_x;
    edge_config_.tool_y = coverage_config_.tool_offset_y;
    edge_config_.tool_radius = coverage_sweep_width_*0.5;
    pnh_.param("edge_target_gap", edge_config_.target_gap, 0.05);
    pnh_.param("edge_min_clearance", edge_config_.min_clearance, 0.04);
    if (edge_config_.body.size() < 3 || edge_config_.min_clearance < 0 ||
        edge_config_.target_gap < 0 || !(coverage_sweep_width_ > 0)) edge_cleaning_enabled_ = false;
  // odom 看门狗: 超过它就判 STOPPED_ODOM 结束任务。SLAM 后端做 Ceres 优化 /
  // 重建栅格时 /lio_odom 会短暂停顿, 0.6s 会误杀目标(实测 7m 目标中途偶发),
  // 仿真里放宽到 2.0s。
  pnh_.param<double>("odom_timeout", odom_timeout_, 0.6);
    pnh_.param<double>("slam_degrade_matching", slam_degrade_matching_, 0.65);
    pnh_.param<double>("slam_degrade_scale", slam_degrade_scale_, 0.5);
    pnh_.param<std::string>("slam_motion_gate", motion_gate_, "observe");
    pnh_.param("slam_motion_timeout", motion_timeout_, .5);
    pnh_.param("slam_motion_stop_m", motion_stop_m_, .5);
    // 恢复规划: 当前 footprint 压住的栅格视为 free, 否则反向 escape
    // 会在起点直接报 Start in obstacle. 正常规划不使用这个副本.
    pnh_.param<bool>("recovery_clear_start_footprint", recovery_clear_start_footprint_, true);
    pnh_.param<double>("recovery_start_clear_margin", recovery_start_clear_margin_, 0.05);
    pnh_.param<double>("recovery_start_relax_radius", recovery_start_relax_radius_, 1.0);
    // Normal planning also ignores the cells already under the current
    // footprint at the start; otherwise a robot parked in a narrow corridor
    // fails with "Start in obstacle" forever.  This does NOT relax obstacles
    // along the rest of the path.
    pnh_.param<bool>("planning_clear_start_footprint", planning_clear_start_footprint_, true);
    pnh_.param<double>("planning_start_clear_margin", planning_start_clear_margin_, 0.05);
    // Start-only footprint relaxation for normal planning: a robot parked
    // closer than its footprint to a mapped wall must still be able to plan
    // out.  This does not relax the rest of the route.
    pnh_.param<double>("planning_start_relax_radius", planning_start_relax_radius_, 0.0);
    pnh_.param<double>("planner_turn_step_deg", planner_turn_step_deg_, 30.0);
    // unknown(-1) 处理: false = 保持"未知区阻断规划"(旧行为); true = 折成
    // unknown_cost 的高代价, 让规划器尽量绕开但不因为空洞直接拒绝整条路径。
    pnh_.param<bool>("allow_unknown", allow_unknown_, false);
    pnh_.param<int>("unknown_cost", unknown_cost_, 99);
    // 路径轮廓检查的起点豁免半径: 贴墙/门框起步时, 车自身足迹压在墙上属正常。
    pnh_.param<double>("path_footprint_check_skip", path_footprint_check_skip_, 0.0);
    // 两点导航到点后是否对齐目标航向 (旧行为 false: 只到点, 不管车头朝哪)
    pnh_.param<bool>("two_point_final_rotate", two_point_final_rotate_, false);
    // 路径跟踪 (navi_cmd=3) 走完后是否对齐终点位姿的 yaw
    pnh_.param<bool>("path_final_rotate", path_final_rotate_, false);
    // 单点导航末端朝向来源: true = 用 tracking_path[0]->[1] 的方向 (APP 常用它表示
    // "下一段延线往哪走"); false = 用 tracking_path[0].theta 原值。
    pnh_.param<bool>("final_yaw_from_next_point", final_yaw_from_next_point_, true);
    // cmd=1 带多个点时: 用最后一点当目标 (APP 常见的 [当前位置, 目的地] 写法)
    pnh_.param<bool>("single_point_use_last_pose", single_point_use_last_pose_, false);

    // 孤立激光点滤波: 只保留与相邻扫描点足够近的点.
    pnh_.param<bool>("laser_filter_enabled", laser_filter_enabled_, true);
    pnh_.param<double>("laser_filter_radius", laser_filter_radius_, 0.15);
    pnh_.param<int>("laser_filter_min_neighbors", laser_filter_min_neighbors_, 1);
    pnh_.param<int>("laser_filter_window", laser_filter_window_, 2);

    // 实车参数必须能从启动日志一眼核对 (否则很容易又跑成仿真值).
    if (!movebase_footprint_.empty()) {
      double min_x = std::numeric_limits<double>::max();
      double max_x = std::numeric_limits<double>::lowest();
      double min_y = std::numeric_limits<double>::max();
      double max_y = std::numeric_limits<double>::lowest();
      for (const auto & point : movebase_footprint_) {
        min_x = std::min(min_x, point.x);
        max_x = std::max(max_x, point.x);
        min_y = std::min(min_y, point.y);
        max_y = std::max(max_y, point.y);
      }
      ROS_INFO("[rosiwit_navigation_ros1] footprint(%zu pts) x[%.2f,%.2f] y[%.2f,%.2f] "
               "robot_radius=%.2f inflation_radius=%.2f safety_footprint=%zu pts "
               "footprint_aware=%d configured_pts=%zu",
               movebase_footprint_.size(), min_x, max_x, min_y, max_y,
               robot_radius_, inflation_radius_, footprint.size() / 2,
               static_cast<int>(footprint_aware_control_), configured_footprint_.size());
      if (max_x > 0.55 + 0.01 || max_y > 0.34 || min_x < -0.26) {
        ROS_WARN("[rosiwit_navigation_ros1] footprint 与实车 (x[-0.25,0.55] y[-0.33,0.33]) "
                 "不一致, 请确认不是仿真参数");
      }
    }
  }

  // ---- 核心策略 (来自算法核心, ROS 无关) ----
  // 凸多边形内缩 (负余量): 让车体轮廓在碰撞检查时可以贴近/轻微贴边,
  // 这是"0.75m 车身过 0.75m 通道"的前提 (0.05m 栅格离散本身就需要 ~0.1m
  // 余量). 逆时针多边形, 内法向 = (-dy, dx).
  static core::Footprint insetFootprint(const core::Footprint & poly, double d)
  {
    // d>0 内缩, d<0 外扩 (规划余量)
    if (poly.size() < 3 || std::fabs(d) <= 1e-6) return poly;
    const size_t n = poly.size();
    core::Footprint out;
    out.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      const auto & a = poly[(i + n - 1) % n];
      const auto & b = poly[i];
      const auto & c = poly[(i + 1) % n];
      auto line = [&](const std::pair<double, double> & p,
                      const std::pair<double, double> & q) {
        double dx = q.first - p.first, dy = q.second - p.second;
        double len = std::hypot(dx, dy);
        if (len < 1e-9) len = 1e-9;
        dx /= len; dy /= len;
        return std::array<double, 4>{p.first - dy * d, p.second + dx * d, dx, dy};
      };
      const auto l1 = line(a, b);
      const auto l2 = line(b, c);
      const double denom = l1[2] * l2[3] - l1[3] * l2[2];
      if (std::fabs(denom) < 1e-9) { out.push_back(b); continue; }
      const double t = ((l2[0] - l1[0]) * l2[3] - (l2[1] - l1[1]) * l2[2]) / denom;
      out.emplace_back(l1[0] + t * l1[2], l1[1] + t * l1[3]);
    }
    return out;
  }

  void setupCore()
  {
    planner_strategy_ = nav_core::NavigationFactory::createPlanner(planner_name_);
    if (planner_strategy_) {
      const core::PlannerConfig cfg = rosiwit_navigation_ros1::makePlannerConfig(
          planner_name_, planner_allow_reverse_, planner_max_iterations_,
          planner_timeout_, planner_max_reverse_distance_,
          planning_start_relax_radius_, planner_turn_step_deg_,
          planner_goal_tolerance_, planner_heuristic_weight_);
      planner_strategy_->initialize(cfg);
      planner_strategy_->setInflationRadius(inflation_radius_);
      planner_strategy_->setRobotRadius(robot_radius_);
      if (planner_strategy_->supportsFootprint() && !configured_footprint_.empty()) {
        planner_strategy_->setRobotFootprint(planner_footprint_);
        ROS_INFO("[rosiwit_navigation_ros1] planner '%s' footprint-aware (%zu pts)",
                 planner_name_.c_str(), configured_footprint_.size());
      } else {
        ROS_INFO("[rosiwit_navigation_ros1] planner '%s' circular robot_radius=%.2f",
                 planner_name_.c_str(), robot_radius_);
      }
    } else {
      ROS_WARN("[rosiwit_navigation_ros1] planner '%s' not found", planner_name_.c_str());
    }

    // The async planner receives its snapshot only on the planning worker.
    async_planner_ = nav_core::NavigationFactory::createPlanner(planner_name_);
    if (async_planner_) {
      const core::PlannerConfig acfg = rosiwit_navigation_ros1::makePlannerConfig(
          planner_name_, planner_allow_reverse_, planner_max_iterations_,
          planner_timeout_, planner_max_reverse_distance_,
          planning_start_relax_radius_, planner_turn_step_deg_,
          planner_goal_tolerance_, planner_heuristic_weight_);
      async_planner_->initialize(acfg);
      async_planner_->setInflationRadius(inflation_radius_);
      async_planner_->setRobotRadius(robot_radius_);
      // nav2 inflation_layer 语义: 内切半径内视为贴死, 外面按指数衰减 (温和势场)
      async_planner_->setInscribedRadius(robot_radius_);
      async_planner_->setCostScalingFactor(inflation_cost_scaling_factor_);
      if (async_planner_->supportsFootprint() && !configured_footprint_.empty()) {
        async_planner_->setRobotFootprint(planner_footprint_);
      }
    }

    // Recovery planner: reverse-only Hybrid A*. It is independent from the
    // normal planner so recovery cannot change the main navigation policy.
    recovery_planner_ = nav_core::NavigationFactory::createPlanner("hybrid_astar");
    if (recovery_planner_) {
      const core::PlannerConfig rcfg = rosiwit_navigation_ros1::makePlannerConfig(
          "hybrid_astar", true, planner_max_iterations_,
          planner_timeout_ > 0.0 ? std::min(planner_timeout_, 2.0) : 2.0,
          planner_max_reverse_distance_, recovery_start_relax_radius_,
          planner_turn_step_deg_, planner_goal_tolerance_,
          planner_heuristic_weight_, true);
      ROS_INFO("[rosiwit_navigation_ros1] recovery planner config: reverse_only=%d "
               "start_relax_radius=%.2f timeout=%.2f",
               static_cast<int>(rcfg.reverse_only),
               rcfg.start_relax_radius, rcfg.timeout);
      recovery_planner_->initialize(rcfg);
      recovery_planner_->setInflationRadius(inflation_radius_);
      recovery_planner_->setRobotRadius(robot_radius_);
      if (!configured_footprint_.empty()) {
        recovery_planner_->setRobotFootprint(configured_footprint_);
      }
    }

    // Recovery path is reverse-only.  MPPI's local-costmap collision term is
    // intentionally conservative and refuses to follow a recovery path that
    // starts inside the occupied map cells, so recovery execution gets its own
    // path follower.  It still goes through applySafety() (scan stop/slowdown).
    recovery_controller_ = nav_core::NavigationFactory::createController("diff_drive");
    if (recovery_controller_) {
      core::ControllerConfig rcc;
      rcc.lookahead_distance = 0.35;
      rcc.xy_goal_tolerance = 0.12;
      rcc.slow_down_distance = 0.20;
      rcc.max_lookahead_distance = 0.60;
      rcc.min_lookahead_distance = 0.20;
      rcc.lookahead_gain = 1.0;
      rcc.kinematics.max_velocity_x = 0.30;
      rcc.kinematics.max_velocity_theta = max_velocity_theta_;
      rcc.max_linear_velocity = 0.30;
      rcc.max_angular_velocity = std::max(0.35, max_velocity_theta_);
      rcc.path_resample_step = 0.08;
      rcc.allow_reverse = true;
      recovery_controller_->initialize(rcc);
      ROS_INFO("[rosiwit_navigation_ros1] recovery controller: diff_drive "
               "vmax=%.2f lookahead=%.2f", rcc.max_linear_velocity,
               rcc.lookahead_distance);
    }

    controller_strategy_.reset();
    if (!initController(controller_name_, controller_strategy_, true)) {
      ROS_WARN("[rosiwit_navigation_ros1] controller '%s' not found", controller_name_.c_str());
    } else {
      active_controller_name_ = controller_name_;
    }
    if (footprint_aware_control_ && controller_name_ == "dwa" && !dwa_use_footprint_) {
      ROS_WARN("[rosiwit_navigation_ros1] DWA 关闭 footprint (dwa_use_footprint=false), "
               "回退为圆形膨胀: 车角不受保护");
    }
    // 避障兜底 A*: 仅在 RPP 横向偏移无解时使用, 全局地图上沿原路径找重入点.
    avoid_replan_enabled_ = pnh_.param<bool>("avoid_replan_enabled", true);
    if (avoid_replan_enabled_) {
      avoid_replanner_ = nav_core::NavigationFactory::createPlanner("astar");
    }
    if (avoid_replanner_) {
      core::PlannerConfig acfg;
      acfg.name = "astar";
      acfg.resolution = 0.05;
      acfg.max_iterations = planner_max_iterations_;
      acfg.timeout = std::min(0.15, planner_timeout_);
      acfg.allow_reverse = false;
      acfg.heuristic_weight = planner_heuristic_weight_;
      acfg.goal_tolerance = 0.15;
      acfg.start_relax_radius = planning_start_relax_radius_;
      avoid_replanner_->initialize(acfg);
      avoid_replanner_->setInflationRadius(inflation_radius_);
      avoid_replanner_->setRobotRadius(robot_radius_);
      avoid_replanner_->setInscribedRadius(robot_radius_);
      avoid_replanner_->setCostScalingFactor(inflation_cost_scaling_factor_);
      if (avoid_replanner_->supportsFootprint() && !planner_footprint_.empty()) {
        avoid_replanner_->setRobotFootprint(planner_footprint_);
      }
    }

    // 覆盖模式单独一个控制器: 覆盖路径是长直线/行段, pure_pursuit 比
    // MPPI 更稳; 正常导航仍用 controller_name 指定的 MPPI.
    const std::string cov_ctrl = coverage_controller_name_.empty() ?
      controller_name_ : coverage_controller_name_;
    coverage_controller_ = nav_core::NavigationFactory::createController(cov_ctrl);
    if (coverage_controller_) {
      core::ControllerConfig ccfg;
      ccfg.lookahead_distance = lookahead_distance_;
      ccfg.xy_goal_tolerance = 0.15;
      ccfg.slow_down_distance = 1.0;
      ccfg.lookahead_gain = lookahead_gain_;
      ccfg.max_lookahead_distance = max_lookahead_distance_;
      ccfg.min_lookahead_distance = min_lookahead_distance_;
      ccfg.use_velocity_scaled_lookahead_dist = use_velocity_scaled_lookahead_dist_;
      ccfg.lookahead_time = lookahead_time_;
      ccfg.max_linear_velocity = std::max(0.1, coverage_max_speed_);
      ccfg.max_angular_velocity = max_velocity_theta_;
      ccfg.max_accel_x = max_accel_x_;
      ccfg.max_accel_theta = max_accel_theta_;
      ccfg.kinematics.max_velocity_x = max_velocity_x_;
      ccfg.kinematics.max_velocity_theta = max_velocity_theta_;
      ccfg.path_resample_step = path_resample_step_;
      // 覆盖率控制器以前完全没有车体轮廓/障碍视野, 只能贴几何线走, 全靠安全层兜底
      // (一有人/一贴墙就 STOP -> 6s 无进展 -> 该条带被永久标 BLOCKED)。
      ccfg.footprint = configured_footprint_;
      ccfg.footprint_sample_spacing = footprint_sample_spacing_;
      applyMppiParams(ccfg);
      applyStraightParams(ccfg, cov_ctrl);
      applyNmpcParams(ccfg);
      ccfg.control_dt = 1.0/std::max(1., controller_frequency_);
      ccfg.tool_x = coverage_config_.tool_offset_x;
      ccfg.tool_y = coverage_config_.tool_offset_y;
      ccfg.drive_track = track_;
      pnh_.param("coverage_tool_weight", ccfg.nmpc_tool_weight, 0.);
      pnh_.param("coverage_wheel_jerk_weight", ccfg.nmpc_wheel_jerk_weight, 0.);
      pnh_.param("coverage_contouring", ccfg.nmpc_contouring, false);
      pnh_.param("coverage_continuous_progress", ccfg.nmpc_continuous_progress, false);
      pnh_.param("coverage_joint_progress", ccfg.nmpc_joint_progress, false);
      pnh_.param("coverage_nmpc_budget_ms", ccfg.nmpc_budget_ms, 0.);
      if (!coverage_controller_->initialize(ccfg)) {
        ROS_ERROR("[coverage] invalid controller configuration");
        coverage_controller_.reset();
      }
    } else {
      ROS_WARN("[coverage] controller '%s' not found", cov_ctrl.c_str());
    }

    ROS_INFO("[rosiwit_navigation_ros1] footprint_aware: requested=%d active=%d controller=%s",
             static_cast<int>(footprint_aware_control_),
             static_cast<int>(!controller_footprint_.empty()),
             controller_name_.c_str());
    // 按 profile 应用规划器/控制器的倒车策略 (启动即生效)
    applyMotionProfile(motion_profile_);
  }

  // 控制器/规划器的统一装配 (启动与运行时切换共用)
  void applyStraightParams(core::ControllerConfig & c, const std::string & name)
  {
    if (name == "mppi" || name == "rpp") {
      c.straight_tracking = pnh_.param<bool>(name + "_straight_tracking", true);
      c.resume_replan_speed = resume_replan_speed_;
    }
  }

  void applyMppiParams(core::ControllerConfig & c)
  {
    c.mppi_horizon = mppi_horizon_;
    c.mppi_samples = mppi_samples_;
    c.mppi_dt = mppi_dt_ > 0 ? mppi_dt_ :
      1. / std::max(1.,mppi_hz_ > 0 ? mppi_hz_ : controller_frequency_);
    c.mppi_lambda = mppi_lambda_;
    c.mppi_sigma_v = mppi_sigma_v_;
    c.mppi_sigma_w = mppi_sigma_w_;
    c.mppi_path_weight = mppi_path_weight_;
    c.mppi_heading_weight = mppi_heading_weight_;
    c.mppi_obstacle_weight = mppi_obstacle_weight_;
    c.mppi_smooth_weight = smooth_weight_;
    c.mppi_increment_sampling = increment_sampling_;
    c.mppi_control_weight = mppi_control_weight_;
    c.mppi_speed_weight = mppi_speed_weight_;
    c.mppi_goal_weight = mppi_goal_weight_;
    c.mppi_angular_weight = mppi_angular_weight_;
    c.mppi_clearance_ref = mppi_clearance_ref_;
    c.mppi_twirl_weight = mppi_twirl_weight_;
  }

  void applyNmpcParams(core::ControllerConfig & c)
  {
    c.nmpc_horizon = nmpc_horizon_;
    c.nmpc_iterations = nmpc_iterations_;
    c.nmpc_weight_path = nmpc_weight_path_;
    c.nmpc_weight_heading = nmpc_weight_heading_;
    c.nmpc_weight_velocity = nmpc_weight_velocity_;
    c.nmpc_weight_accel = nmpc_weight_accel_;
    c.nmpc_weight_jerk = nmpc_weight_jerk_;
    c.nmpc_weight_alpha = nmpc_weight_alpha_;
    c.nmpc_weight_obstacle = nmpc_weight_obstacle_;
    c.nmpc_obstacle_dist = nmpc_obstacle_dist_;
    c.nmpc_goal_tolerance = nmpc_goal_tolerance_;
  }

  void applyDwaParams(core::ControllerConfig & c)
  {
    c.dwa_sim_time = dwa_sim_time_;
    c.dwa_v_samples = dwa_v_samples_;
    c.dwa_w_samples = dwa_w_samples_;
    c.dwa_weight_carrot = dwa_weight_carrot_;
    c.dwa_weight_heading = dwa_weight_heading_;
    c.dwa_weight_path = dwa_weight_path_;
    c.dwa_weight_clearance = dwa_weight_clearance_;
    c.dwa_weight_twirl = dwa_weight_twirl_;
    c.dwa_weight_smooth = dwa_weight_smooth_;
    c.dwa_weight_speed = dwa_weight_speed_;
    c.dwa_weight_oscillation = dwa_weight_oscillation_;
    c.dwa_weight_progress = dwa_weight_progress_;
    c.dwa_weight_stall = dwa_weight_stall_;
  }

  static core::Footprint extendFrontFootprint(const core::Footprint & poly, double margin)
  {
    if (poly.empty() || margin <= 1e-6) return poly;
    double max_x = poly.front().first;
    for (const auto & p : poly) max_x = std::max(max_x, p.first);
    core::Footprint out = poly;
    for (auto & p : out) {
      if (p.first >= max_x - 1e-6) p.first += margin;
    }
    return out;
  }

  bool initController(const std::string & name,
                      std::unique_ptr<core::IControllerStrategy> & out,
                      bool allow_reverse)
  {
    if (name == "teb_local") {
      out = std::unique_ptr<core::IControllerStrategy>(
          new rosiwit_navigation::controllers::TebLocalController());
    } else {
      out = nav_core::NavigationFactory::createController(name);
    }
    if (!out) return false;
    // footprint-aware 只对真正实现了 footprint 代价的控制器生效.
    // DWA 同样实现了矩形采样 (simulate() 里逐个 footprint 点算 clearance),
    // 以前被排除, 只能看到 0.26m 的圆形膨胀: 车长 0.906m 的前角被完全忽略,
    // 实车前右角离墙 0.10m 时 DWA 还认为有 0.26m 余量 (2026-11-03 22:20).
    controller_footprint_.clear();
    const bool dwa_fp = (name != "dwa") || dwa_use_footprint_;
    if (footprint_aware_control_ && dwa_fp && out->supportsFootprint()) {
      controller_footprint_ = configured_footprint_;
    }
    core::ControllerConfig cfg;
    cfg.lookahead_distance = lookahead_distance_;
    cfg.xy_goal_tolerance = goal_tolerance_xy_;
    cfg.slow_down_distance = 1.5;
    cfg.lookahead_gain = lookahead_gain_;
    cfg.use_velocity_scaled_lookahead_dist = use_velocity_scaled_lookahead_dist_;
    cfg.lookahead_time = lookahead_time_;
    cfg.use_rotate_to_heading = use_rotate_to_heading_;
    cfg.rotate_to_heading_min_angle = rotate_to_heading_min_angle_;
    cfg.rotate_to_heading_angular_vel = rotate_to_heading_angular_vel_;
    cfg.regulated_linear_scaling_min_radius = regulated_linear_scaling_min_radius_;
    cfg.regulated_linear_scaling_min_speed = regulated_linear_scaling_min_speed_;
    cfg.approach_velocity_scaling_dist = approach_velocity_scaling_dist_;
    cfg.min_approach_linear_velocity = min_approach_linear_velocity_;
    cfg.door_lane_enabled = door_lane_enabled_;
    cfg.lane_width = lane_width_;
    cfg.lane_engage_dist = lane_engage_dist_;
    cfg.lane_exit_dist = lane_exit_dist_;
    cfg.lane_max_speed = lane_max_speed_;
    cfg.lane_max_omega = lane_max_omega_;
    cfg.lane_freeze_max_heading = lane_freeze_max_heading_;
    // 路径避障 (RPP): 前方被挡时左右绕行
    cfg.path_avoidance = pnh_.param<bool>("path_avoidance", cfg.path_avoidance);
    cfg.avoid_max_offset = pnh_.param<double>("avoid_max_offset", cfg.avoid_max_offset);
    cfg.avoid_trigger_dist = pnh_.param<double>("avoid_trigger_dist", cfg.avoid_trigger_dist);
    cfg.avoid_rate = pnh_.param<double>("avoid_rate", cfg.avoid_rate);
    cfg.max_lookahead_distance = max_lookahead_distance_;
    cfg.min_lookahead_distance = min_lookahead_distance_;
    cfg.max_linear_velocity = max_velocity_x_;
    cfg.max_angular_velocity = max_velocity_theta_;
    cfg.max_accel_x = max_accel_x_;
    cfg.max_accel_theta = max_accel_theta_;
    cfg.kinematics.max_velocity_x = max_velocity_x_;
    cfg.kinematics.max_velocity_theta = max_velocity_theta_;
    cfg.footprint = controller_footprint_;
    if (name == "rpp" && !cfg.footprint.empty() && rpp_front_safety_margin_ > 1e-6) {
      cfg.footprint = extendFrontFootprint(cfg.footprint, rpp_front_safety_margin_);
    }
    // 模型型控制器 (LQR) 的离散 dt 由控制频率决定, 不在控制器里硬编码
    cfg.control_dt = 1.0 / std::max(1.0, controller_frequency_);
    // ---- TEB 参数 (从 yaml 同名键读取; 未配置时用 ControllerConfig 的默认值) ----
    cfg.teb_weight_path = pnh_.param<double>("teb_weight_path", cfg.teb_weight_path);
    cfg.teb_weight_obstacle = pnh_.param<double>("teb_weight_obstacle", cfg.teb_weight_obstacle);
    cfg.teb_weight_kinematics =
      pnh_.param<double>("teb_weight_kinematics", cfg.teb_weight_kinematics);
    cfg.teb_weight_velocity = pnh_.param<double>("teb_weight_velocity", cfg.teb_weight_velocity);
    cfg.teb_weight_acceleration =
      pnh_.param<double>("teb_weight_acceleration", cfg.teb_weight_acceleration);
    cfg.teb_weight_time = pnh_.param<double>("teb_weight_time", cfg.teb_weight_time);
    cfg.teb_weight_shortest = pnh_.param<double>("teb_weight_shortest", cfg.teb_weight_shortest);
    cfg.teb_min_obstacle_dist =
      pnh_.param<double>("teb_min_obstacle_dist", cfg.teb_min_obstacle_dist);
    cfg.teb_inflation_dist = pnh_.param<double>("teb_inflation_dist", cfg.teb_inflation_dist);
    cfg.teb_max_deviation = pnh_.param<double>("teb_max_deviation", cfg.teb_max_deviation);
    cfg.teb_homotopy_classes =
      pnh_.param<int>("teb_homotopy_classes", cfg.teb_homotopy_classes);
    cfg.teb_homotopy_offset = pnh_.param<double>("teb_homotopy_offset", cfg.teb_homotopy_offset);
    cfg.teb_max_iterations = pnh_.param<int>("teb_max_iterations", cfg.teb_max_iterations);
    cfg.teb_max_samples = pnh_.param<int>("teb_max_samples", cfg.teb_max_samples);
    cfg.teb_dt_ref = pnh_.param<double>("teb_dt_ref", cfg.teb_dt_ref);
    // ---- LQR 权重 (只对 lqr 控制器生效) ----
    cfg.lqr_q_x = pnh_.param<double>("lqr_q_x", cfg.lqr_q_x);
    cfg.lqr_q_y = pnh_.param<double>("lqr_q_y", cfg.lqr_q_y);
    cfg.lqr_q_theta = pnh_.param<double>("lqr_q_theta", cfg.lqr_q_theta);
    cfg.lqr_r_v = pnh_.param<double>("lqr_r_v", cfg.lqr_r_v);
    cfg.lqr_r_w = pnh_.param<double>("lqr_r_w", cfg.lqr_r_w);
    cfg.lqr_tangent_window =
      pnh_.param<double>("lqr_tangent_window_m", cfg.lqr_tangent_window);
    cfg.lqr_curvature_window =
      pnh_.param<double>("lqr_curvature_window_m", cfg.lqr_curvature_window);
    cfg.lqr_kappa_filter = pnh_.param<double>("lqr_kappa_filter", cfg.lqr_kappa_filter);
    cfg.lqr_path_smooth_window =
      pnh_.param<double>("lqr_path_smooth_window_m", cfg.lqr_path_smooth_window);
    cfg.lqr_lat_accel = pnh_.param<double>("lqr_lat_accel", cfg.lqr_lat_accel);
    cfg.lqr_feedforward_preview =
      pnh_.param<double>("lqr_feedforward_preview_m", cfg.lqr_feedforward_preview);
    path_max_lat_accel_ = pnh_.param<double>("path_max_lat_accel", path_max_lat_accel_);
    path_max_jerk_ = pnh_.param<double>("path_max_jerk", path_max_jerk_);
    path_max_decel_ = pnh_.param<double>("path_max_decel", path_max_decel_);
    path_curvature_window_ =
      pnh_.param<double>("path_curvature_window", path_curvature_window_);
    speed_profile_backend_ =
      pnh_.param<std::string>("speed_profile_backend", speed_profile_backend_);
    cfg.footprint_sample_spacing = footprint_sample_spacing_;
    cfg.path_resample_step = path_resample_step_;
    cfg.allow_reverse = allow_reverse;
    cfg.debug_probe = controller_debug_probe_;
    applyMppiParams(cfg);
    applyStraightParams(cfg, name);
    applyNmpcParams(cfg);
    applyDwaParams(cfg);
    out->initialize(cfg);
    out->setVelocityLimit(max_velocity_x_, max_velocity_theta_);
    return true;
  }

  // ---- 运动 profile / 控制器运行时切换 ----
  // clean: 后面挂清洁组件, 只允许前进 (倒车只在 recovery);
  // free : 自由导航, 允许前进/倒车灵活走位.
  // 任务开始时按需切换控制器 (控制器无跨任务状态, 每次任务都会重新 setPath,
  // 重建成本微秒级; 单 spinner 线程, 不存在并发使用).
  // 分工: 单点导航用 controller_name (MPPI, 避障/绕行强);
  //       沿清洁路径用 path_controller_name (LQR, 贴线精度高, 支持倒车段).
  void ensureController(const std::string & name)
  {
    if (name.empty() || name == active_controller_name_) return;
    std::unique_ptr<core::IControllerStrategy> next;
    if (!initController(name, next, /*allow_reverse=*/true)) {
      ROS_WARN("[nav] controller '%s' not found, keep '%s'", name.c_str(),
               active_controller_name_.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> cl(controller_mu_);
      if (!current_core_path_.points.empty()) {
        next->setPath(current_core_path_);
      } else if (!current_path_.poses.empty()) {
        next->setPath(toCorePath(current_path_));
      }
      next->setVelocityLimit(max_velocity_x_, max_velocity_theta_);
      controller_strategy_ = std::move(next);
      local_layout_.store(0);
    }
    active_controller_name_ = name;
    ROS_INFO("[nav] controller -> %s", name.c_str());
  }

  bool switchController(const std::string & name)
  {
    if (name.empty()) return true;
    if (name == controller_name_ && controller_strategy_) return true;
    std::unique_ptr<core::IControllerStrategy> next;
    if (!initController(name, next, motion_profile_ != "clean")) {
      ROS_WARN("[rosiwit_navigation_ros1] unknown controller: %s", name.c_str());
      return false;
    }
    if (!current_core_path_.points.empty()) {
      next->setPath(current_core_path_);   // 已带 velocity_x 方向标记
    } else if (!current_path_.poses.empty()) {
      next->setPath(toCorePath(current_path_));
    }
    next->setVelocityLimit(max_velocity_x_, max_velocity_theta_);
    {
      std::lock_guard<std::mutex> lk(controller_mu_);
      controller_strategy_ = std::move(next);
      local_layout_.store(0);
    }
    controller_name_ = name;
    active_controller_name_ = name;
    ROS_WARN("[rosiwit_navigation_ros1] controller -> %s (profile=%s)",
             controller_name_.c_str(), motion_profile_.c_str());
    controller_strategy_->setVelocityLimit(max_velocity_x_, max_velocity_theta_);
    // 能力变化可能改变规划器的双向策略 (例如 MPPI -> RPP 才允许倒车)
    applyMotionProfile(motion_profile_);
    return true;
  }

  // 窄通道/长距离回落: 非 grid 规划器配一个 A* 备用.
  // 以前只在 applyMotionProfile 的"规划器切换"分支里创建; 启动默认配置
  // hybrid_astar + clean 时条件不成立, fallback_planner_ 一直是空的,
  // Hybrid A* 超时后不会走 A* 兜底, 直接报规划失败.
  void initFallbackPlanner(const std::string & planner)
  {
    fallback_planner_.reset();
    if (planner == "astar" || planner == "a_star" || planner == "navfn") return;
    auto fb = nav_core::NavigationFactory::createPlanner("astar");
    if (!fb) return;
    core::PlannerConfig fcfg;
    fcfg.name = "astar";
    fcfg.resolution = 0.05;
    fcfg.max_iterations = planner_max_iterations_;
    fcfg.timeout = planner_timeout_;
    fcfg.allow_reverse = false;
    fcfg.heuristic_weight = planner_heuristic_weight_;
    fcfg.goal_tolerance = planner_goal_tolerance_;
    fb->initialize(fcfg);
    fb->setRobotRadius(robot_radius_);
    fb->setInflationRadius(inflation_radius_);
    fallback_planner_ = std::move(fb);
    ROS_INFO("[plan] fallback planner ready: astar (for narrow passages)");
  }

  bool applyMotionProfile(const std::string & profile)
  {
    if (profile != "free" && profile != "clean") {
      ROS_WARN("[rosiwit_navigation_ros1] unknown profile: %s", profile.c_str());
      return false;
    }
    // 规划在后台跑时不要替换 planner/controller 对象: 虽然 lambda 已按值捕获 planner,
    // controller_strategy_ 仍可能被 setPath 并发使用。等它跑完 (< timeout) 或拒绝。
    if (async_plan_future_.valid() &&
        async_plan_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      ROS_WARN("[nav] refuse profile switch '%s': a plan is still running", profile.c_str());
      return false;
    }
    motion_profile_ = profile;
    // 能力契约: 双向路径只有当控制器支持 cusp 跟踪时才允许规划.
    // MPPI/DWA/pure_pursuit 不支持 -> 规划器只生成单向路径 + 原地旋转.
    bool ctrl_multi = false;
    {
      std::lock_guard<std::mutex> cl(controller_mu_);
      ctrl_multi = controller_strategy_ &&
                   controller_strategy_->supportsMultiDirection();
    }
    const bool allow_reverse = (profile != "clean") && ctrl_multi;
    // 规划器: clean 用纯前进 A*; free 用 Hybrid A* (允许倒车)
    const std::string planner = allow_reverse ? free_planner_ : clean_planner_;
    if (async_planner_ &&
        (planner != planner_name_ || allow_reverse != planner_allow_reverse_)) {
      auto next = nav_core::NavigationFactory::createPlanner(planner);
      if (!next) {
        ROS_WARN("[rosiwit_navigation_ros1] planner '%s' not found", planner.c_str());
      } else {
        const core::PlannerConfig acfg = rosiwit_navigation_ros1::makePlannerConfig(
            planner, allow_reverse, planner_max_iterations_, planner_timeout_,
            planner_max_reverse_distance_, planning_start_relax_radius_,
            planner_turn_step_deg_, planner_goal_tolerance_,
            planner_heuristic_weight_);
        next->initialize(acfg);
        next->setInflationRadius(inflation_radius_);
        next->setRobotRadius(robot_radius_);
        next->setInscribedRadius(robot_radius_);
        next->setCostScalingFactor(inflation_cost_scaling_factor_);
        if (next->supportsFootprint() && !configured_footprint_.empty()) {
          next->setRobotFootprint(planner_footprint_);
        }
        async_planner_ = std::move(next);
        // 窄通道回落: 非 grid 规划器配一个 A* 备用 (栅格 A* 穿窄门是 ms 级)
        initFallbackPlanner(planner);
        planner_name_ = planner;
        planner_allow_reverse_ = allow_reverse;
      }
    } else if (!fallback_planner_) {
      // 启动默认配置下 planner 未变化, 也要创建 A* 兜底.
      initFallbackPlanner(planner);
    }
    // 控制器重建: allow_reverse 在 initialize 时固化.
    // 规划器保持单向 (clean 只前进), 但控制器必须能倒车: 车头离墙只剩
    // 15cm 时唯一的安全动作是退, 而不是原地转 (会扫到墙).
    // 任务执行中不替换控制器: 当前可能是 path_controller 的 lqr/nmpc,
    // 换成 controller_name_ 会让正在跟踪的路径丢失进度.
    if (!task_active_) {
      std::unique_ptr<core::IControllerStrategy> next_ctrl;
      if (initController(controller_name_, next_ctrl, /*allow_reverse=*/true)) {
        if (!current_core_path_.points.empty()) {
          next_ctrl->setPath(current_core_path_);
        } else if (!current_path_.poses.empty()) {
          next_ctrl->setPath(toCorePath(current_path_));
        }
        std::lock_guard<std::mutex> cl(controller_mu_);
        controller_strategy_ = std::move(next_ctrl);
        local_layout_.store(0);
        active_controller_name_ = controller_name_;
      }
    }    ROS_WARN("[rosiwit_navigation_ros1] profile -> %s (allow_reverse=%d planner=%s)",
             motion_profile_.c_str(), static_cast<int>(allow_reverse), planner_name_.c_str());
    return true;
  }

  void permitCallback(const rosiwit_navigation_ros1::CoveragePermit::ConstPtr & m)
  {
    std::lock_guard<std::recursive_mutex> lock(state_mu_);
    const auto now = ros::Time::now();
    if (m->header.frame_id != robot_frame_ || m->header.stamp <= clean_received_ ||
        m->header.stamp > now || (now-m->header.stamp).toSec() > clean_timeout_) return;
    clean_received_ = m->header.stamp;
    tools_.valid = m->valid;
    tools_.brushing = m->primary_pass;
    tools_.spraying = m->wet_pass;
    tools_.collecting = m->recovery_pass;
    if (!tools_.valid || (!tools_.brushing && !tools_.collecting)) coverage_grid_.breakSweep();
    if (load_feedback_ && m->valid && m->load_ratio >= 0)
      load_monitor_.observe(clean_received_.toSec(), 0, 0, m->load_ratio, 0, 1.0);
  }

  void driveCallback(const rosiwit_navigation_ros1::MotionFeedback::ConstPtr & m)
  {
    std::lock_guard<std::recursive_mutex> lock(state_mu_);
    const double now = ros::Time::now().toSec(), stamp = m->header.stamp.toSec();
    if (m->header.frame_id != robot_frame_ || stamp <= drive_stamp_ ||
        stamp > now || now-stamp > .15) return;
    drive_stamp_ = stamp;
    if (slip_limit_ > 0)
      slip_monitor_.observe(stamp, m->wheel_yaw_rate, m->inertial_yaw_rate, 0, slip_limit_, 0);
    if (linear_slip_limit_ > 0 && ground_stamp_ > ground_used_ &&
        ground_stamp_ <= stamp && stamp-ground_stamp_ < .15) {
      linear_monitor_.observe(ground_stamp_,m->wheel_speed,ground_speed_,0,linear_slip_limit_,0);
      ground_used_ = ground_stamp_;
    }
  }

  void groundCallback(const geometry_msgs::TwistStamped::ConstPtr & m) {
    std::lock_guard<std::recursive_mutex> lk(state_mu_);
    if (m->header.frame_id != robot_frame_ || !std::isfinite(m->twist.linear.x) ||
        m->header.stamp > ros::Time::now() || m->header.stamp.toSec() <= ground_stamp_) return;
    ground_stamp_ = m->header.stamp.toSec();
    ground_speed_ = m->twist.linear.x;
  }

  void swingCallback(const geometry_msgs::PointStamped::ConstPtr & m) {
    std::lock_guard<std::recursive_mutex> lk(state_mu_);
    if (m->header.frame_id != robot_frame_ || !(std::fabs(m->point.z) <= M_PI/2) ||
        m->header.stamp > ros::Time::now() || m->header.stamp <= swing_stamp_) return;
    swing_stamp_ = m->header.stamp;
    tools_.swing = m->point.z;
  }

  void candidateCallback(const geometry_msgs::PointStamped::ConstPtr & m) {
    inspect(m,true);
  }

  void qualityCallback(const geometry_msgs::PointStamped::ConstPtr & m) {
    inspect(m,false);
  }

  void inspect(const geometry_msgs::PointStamped::ConstPtr & m, bool candidate)
  {
    std::lock_guard<std::recursive_mutex> lock(state_mu_);
    const auto received = ros::Time::now();
    if (candidate && m->point.z==0) return;  // a shadow detector cannot confirm clean
    if (m->header.stamp > received || m->header.stamp <= quality_epoch_) return;
    const double age = (received-m->header.stamp).toSec();
    if (!coverage_active_ || m->header.frame_id != global_frame_ ||
        age > clean_timeout_ ||
        ((!verify_clean_ || m->point.z != 0) && m->point.z != 1 && m->point.z != 2) || pose_jump_pending_.load() ||
        localizationHealthState() == core::LocalizationHealth::LOST ||
        localizationHealthState() == core::LocalizationHealth::HOLD) return;
    core::Pose2D p(m->point.x,m->point.y,0);
    if (candidate && !votes_.observe(p,static_cast<int>(m->point.z),
        m->header.stamp.toSec(),coverage_grid_.info().resolution)) return;
    const bool per_cell = coverage_config_.post_pass_inspection;
    if (!per_cell && m->header.stamp < last_defect_) return;
    if (m->point.z == 0) {
      if (per_cell || m->header.stamp > last_defect_)
        coverage_grid_.confirmClean(p,m->header.stamp.toSec());
      return;
    }
    last_defect_ = std::max(last_defect_,m->header.stamp);
    if (coverage_grid_.observeDefect(p,m->point.z == 2,m->header.stamp.toSec())) {
      retry_pending_ = true;
    }
  }

  void edgeCleaningCallback(const std_msgs::String::ConstPtr & msg)
  {
    if (!edge_cleaning_enabled_) return;
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    const std::string cmd = msg->data;
    const int side = cmd == "left" ? 1 : (cmd == "right" ? -1 : 0);
    if (!side) {
      if (edge_side_) { edge_side_ = 0; publishHardStop(); setGoalStatus("STOPPED"); }
      return;
    }
    if (task_active_ || is_navigating_ || planning_active_ || coverage_active_ ||
        recovery_stage_ != RecoveryStage::NONE || teleopActive()) return;
    publishHardStop();
    edge_state_ = {};
    edge_guard_ = {};
    edge_side_ = side;
    setGoalStatus("EDGE_CLEANING");
  }

  void edgeCleaningTimer(const ros::TimerEvent &)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    if (!edge_cleaning_enabled_ || edge_side_ == 0 || is_navigating_ ||
        task_active_ || planning_active_ || is_paused_ || coverage_active_ ||
        recovery_stage_ != RecoveryStage::NONE) {
      return;
    }
    beginControlTick();
    std::string status;
    int result_code = 0;
    const auto now = ros::Time::now();
    if (teleopActive() || motionBlocked() || pose_jump_pending_.load() || slamHealthLost() ||
        (require_localization_source_ && localizationHealthState()==core::LocalizationHealth::HOLD) ||
        (motion_gate_=="apply" && motionHealth()==core::LocalizationHealth::HOLD) ||
        !updateCurrentPose() ||
        current_pose_.header.frame_id != global_frame_ ||
        last_odom_stamp_.isZero() || now < last_odom_stamp_ ||
        (now-last_odom_stamp_).toSec() > odom_timeout_ ||
        !sensorFailSafe(status, result_code)) {
      edge_side_ = 0;
      setGoalStatus("EDGE_INTERRUPTED");
      publishHardStop();
      return;
    }
    core::VelocityCommand command;
    if (!edgeCommand(edge_side_,edge_supervision_,edge_state_,edge_guard_,command)) {
      publishHardStop();
      if (edge_guard_.phase() == core::EdgePhase::Exit) {
        edge_side_ = 0;
        setGoalStatus("EDGE_LOST");
      }
      return;
    }
    publishCommand(toRosTwist(command), true);
  }

  bool edgeCommand(int side, bool supervise, core::EdgeCleaningState & state,
                   core::EdgeSupervisor & guard, core::VelocityCommand & command) {
    snapshotScan();
    const auto & pts_map = tick_safety_override_.empty() ? tick_scan_ : tick_safety_override_;
    const core::Pose2D pose = toCorePose(current_pose_);
    const double cy = std::cos(pose.theta), sy = std::sin(pose.theta);
    std::vector<std::pair<double, double>> base_pts;
    base_pts.reserve(pts_map.size());
    for (const auto & p : pts_map) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
      const double dx = p.x - pose.x, dy = p.y - pose.y;
      const double bx = cy * dx + sy * dy;
      const double by = -sy * dx + cy * dy;
      if (edge_transitions_) {
        if (std::fabs(bx)<=1.8 && std::fabs(by)<=1.5) base_pts.emplace_back(bx,by);
        continue;
      }
      if (bx < -0.5 || bx > 1.5) continue;
      if (side > 0 && (by < 0.03 || by > 1.2)) continue;
      if (side < 0 && (by > -0.03 || by < -1.2)) continue;
      base_pts.emplace_back(bx, by);
    }
    const double t = ros::Time::now().toSec();
    const auto out = edge_transitions_
      ? core::followBoundary(pose,side,base_pts,t,edge_config_,state)
      : core::computeEdgeCommand(pose,side,base_pts,t,edge_config_,state);
    if ((supervise || edge_transitions_) && !guard.update(t,tick_scan_stamp_.toSec(),out.tracking,
          std::atan2(state.line.tangent_y,state.line.tangent_x),edge_config_.lost_timeout))
      return false;
    command = out.command;
    return out.tracking;
  }

  void profileCallback(const std_msgs::String::ConstPtr & msg)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    // 格式: "clean" | "free" | "clean,mppi" | ",dwa" (逗号后为控制器名, 可省略)
    std::string s = msg->data;
    std::string profile = s, ctrl;
    const auto comma = s.find(',');
    if (comma != std::string::npos) {
      profile = s.substr(0, comma);
      ctrl = s.substr(comma + 1);
    }
    if (!profile.empty() && !applyMotionProfile(profile)) { return; }
    if (!ctrl.empty()) { switchController(ctrl); }
  }

  void setupRos()
  {
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>(cmd_vel_topic_, 1);
    path_pub_ = nh_.advertise<nav_msgs::Path>(local_path_topic_, 1);
    global_path_pub_ = nh_.advertise<nav_msgs::Path>(global_path_topic_, 1);
    global_costmap_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(global_costmap_topic_, 1, true);
    local_costmap_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(local_costmap_topic_, 1, true);
    goal_status_pub_ = nh_.advertise<std_msgs::String>(goal_status_topic_, 1, true);
    diagnostics_pub_ = nh_.advertise<std_msgs::String>(diagnostics_topic_, 1);
    nav_debug_pub_ = nh_.advertise<std_msgs::String>(nav_debug_state_topic_, 1);
    tracked_obs_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(tracked_obstacles_topic_, 1);
    // 车体轮廓: idle 也按 1Hz 发布, 供 RViz 调试 (与兼容层同话题, 数据一致)
    footprint_pub_ = nh_.advertise<geometry_msgs::PolygonStamped>("robot_footprint", 1);

    odom_sub_ = nh_.subscribe(odom_topic_, 1, &RosiwitNavigationRos1Node::odomCallback, this);
    map_sub_ = nh_.subscribe(map_topic_, 1, &RosiwitNavigationRos1Node::mapCallback, this);
    scan_sub_ = nh_.subscribe(scan_topic_, 1, &RosiwitNavigationRos1Node::scanCallback, this);
    if (!chassis_info_topic_.empty()) {
      chassis_info_sub_ = nh_.subscribe(chassis_info_topic_, 1,
                                        &RosiwitNavigationRos1Node::chassisInfoCallback, this);
    }
    // 禁行区 (App/遥控器画的虚拟墙): 多边形列表, 直接进入两个代价地图视图.
    if (!virtual_obstacles_topic_.empty()) {
      virtual_obstacles_sub_ = nh_.subscribe(
        virtual_obstacles_topic_, 1,
        &RosiwitNavigationRos1Node::virtualObstaclesCallback, this);
    }
    // 分区限速: "x,y,w,h,v;x,y,w,h,v" (空串=清空). 与 yaml 的 speed_limit_zones 同格式.
    speed_limit_sub_ = nh_.subscribe(
      "/speed_limit_zones", 1, &RosiwitNavigationRos1Node::speedLimitCallback, this);
    // 定位健康: LOST -> 停车; matching 低 -> 限速
    slam_info_sub_ = nh_.subscribe("/slam/info", 1,
                                   &RosiwitNavigationRos1Node::slamInfoCallback, this);
    if (motion_gate_ == "observe" || motion_gate_ == "apply")
      motion_sub_ = nh_.subscribe("/slam/motion_quality", 1,
        &RosiwitNavigationRos1Node::motionCallback, this);
    // 运行时切换运动 profile / 控制器: std_msgs/String "clean|free[,controller]"
    profile_sub_ = nh_.subscribe("/set_motion_profile", 1,
                                 &RosiwitNavigationRos1Node::profileCallback, this);
    // Optional business decisions and calibrated motion estimates only.
    if (clean_required_ || load_feedback_)
      permit_sub_ = nh_.subscribe("nav/coverage_permit", 1, &RosiwitNavigationRos1Node::permitCallback, this);
    if (swing_feedback_)
      swing_sub_ = nh_.subscribe("nav/coverage_offset",1,&RosiwitNavigationRos1Node::swingCallback,this);
    if (linear_slip_limit_ > 0)
      ground_sub_ = nh_.subscribe("ground_velocity",1,&RosiwitNavigationRos1Node::groundCallback,this);
    if (confirm_candidates_ && coverage_config_.quality_feedback)
      candidate_sub_ = nh_.subscribe("nav/revisit_candidate",32,&RosiwitNavigationRos1Node::candidateCallback,this);
    if (linear_slip_limit_ > 0 || slip_limit_ > 0)
      drive_sub_ = nh_.subscribe("nav/motion_feedback", 1, &RosiwitNavigationRos1Node::driveCallback, this);
    if (coverage_config_.quality_feedback)
      quality_sub_ = nh_.subscribe("nav/cell_status", coverage_config_.post_pass_inspection ? 256 : 16,
        &RosiwitNavigationRos1Node::qualityCallback, this);
    if (edge_cleaning_enabled_) {
      edge_cmd_sub_ = nh_.subscribe("/edge_cleaning_cmd", 1,
                                    &RosiwitNavigationRos1Node::edgeCleaningCallback, this);
      edge_timer_ = nh_.createTimer(ros::Duration(0.1),
                                    &RosiwitNavigationRos1Node::edgeCleaningTimer, this);
    }
    if (voxel_enabled_ && !voxel_cloud_topic_.empty()) {
      voxel_sub_ = nh_.subscribe(voxel_cloud_topic_, 1,
                                 &RosiwitNavigationRos1Node::voxelCallback, this);
    }
    if (rgbd_obstacle_enabled_ && !rgbd_camera_ids_.empty()) {
      core::RgbdObstacleConfig rgbd_cfg;
      rgbd_cfg.min_range = rgbd_obstacle_min_range_;
      rgbd_cfg.max_range = rgbd_obstacle_max_range_;
      rgbd_cfg.min_height = rgbd_obstacle_min_height_;
      rgbd_cfg.max_height = rgbd_obstacle_max_height_;
      rgbd_cfg.voxel_size = rgbd_obstacle_voxel_;
      rgbd_cfg.min_cell_points = rgbd_obstacle_min_cell_points_;
      rgbd_cfg.confirm_hits = rgbd_obstacle_confirm_hits_;
      rgbd_cfg.confirm_window = rgbd_obstacle_confirm_window_;
      rgbd_cfg.self_margin = rgbd_obstacle_self_margin_;
      rgbd_cfg.footprint = configured_footprint_;
      rgbd_cfg.max_points = static_cast<size_t>(std::max(0, rgbd_obstacle_max_points_));
      rgbd_cameras_.reserve(rgbd_camera_ids_.size());
      for (const auto & id : rgbd_camera_ids_) {
        RgbdCameraState cam;
        cam.id = id;
        cam.topic = rgbd_obstacle_topic_prefix_ + id + "/depth/points";
        cam.reverse_only = std::find(rgbd_reverse_only_ids_.begin(),
                                     rgbd_reverse_only_ids_.end(), id) !=
                           rgbd_reverse_only_ids_.end();
        cam.filter.setConfig(rgbd_cfg);
        rgbd_cameras_.push_back(std::move(cam));
      }
      for (size_t i = 0; i < rgbd_cameras_.size(); ++i) {
        rgbd_cameras_[i].sub = nh_.subscribe<sensor_msgs::PointCloud2>(
          rgbd_cameras_[i].topic, 2,
          boost::bind(&RosiwitNavigationRos1Node::rgbdCloudCallback, this, _1, i));
        ROS_INFO("[rosiwit_navigation_ros1] rgbd obstacle source: %s (rate %.1fHz)",
                 rgbd_cameras_[i].topic.c_str(), rgbd_obstacle_rate_);
      }
    } else if (rgbd_obstacle_enabled_) {
      ROS_WARN("[rosiwit_navigation_ros1] rgbd_obstacle_enabled=true but "
               "rgbd_obstacle_cameras is empty");
    }
    goal_sub_ = nh_.subscribe(goal_topic_, 1, &RosiwitNavigationRos1Node::goalCallback, this);
    if (!rviz_goal_topic_.empty() && rviz_goal_topic_ != "/goal_pose") {
      rviz_goal_sub_ = nh_.subscribe(
        rviz_goal_topic_, 1, &RosiwitNavigationRos1Node::rvizGoalCallback, this);
    }
    nav_stop_srv_ = nh_.advertiseService(
      nav_stop_service_, &RosiwitNavigationRos1Node::navStopCallback, this);

    // 控制/看门狗放独立回调队列: scan/cloud 等重回调阻塞主 spinner 时,
    // 控制环仍能按周期跑 (之前单队列下 velocity_timeout 形同虚设).
    ros::NodeHandle control_nh(nh_);
    control_nh.setCallbackQueue(&control_queue_);
#ifdef ROSIWIT_NAV_STALL_TEST
    stalls_.connect(control_nh);
#endif
    control_timer_ = control_nh.createTimer(
      ros::Duration(1.0 / std::max(1.0, controller_frequency_)),
      &RosiwitNavigationRos1Node::controlLoop, this);
    replanning_timer_ = nh_.createTimer(
      ros::Duration(1.0 / std::max(0.1, planner_frequency_)),
      &RosiwitNavigationRos1Node::replanningCheck, this);
    diagnostics_timer_ = nh_.createTimer(
      ros::Duration(1.0), &RosiwitNavigationRos1Node::diagnosticsCallback, this);
    nav_debug_timer_ = nh_.createTimer(
      ros::Duration(1.0 / std::max(0.5, nav_debug_state_rate_)),
      &RosiwitNavigationRos1Node::navDebugStateCallback, this);
    if (!teleop_topic_.empty()) {
      teleop_sub_ = nh_.subscribe(teleop_topic_, 5,
                                  &RosiwitNavigationRos1Node::teleopCallback, this);
      ROS_INFO("[nav] teleop arbitration enabled: %s (priority over nav, timeout %.2fs)",
               teleop_topic_.c_str(), teleop_timeout_);
    }

    // robot_movebase 兼容层: action + 旧话题. 未启用时全部是空操作.
    // A blocked state_mu_ can occupy every sensor callback thread. Let
    // actionlib retire a cancelled handle before waiting for the state lock.
    ros::NodeHandle action_nh(nh_);
    const int action_threads = std::clamp(pnh_.param<int>("movebase_action_threads", 2), 0, 2);
    if (action_threads) action_nh.setCallbackQueue(&action_queue_);
    mb_.reset(new movebase::Interface(action_nh, pnh_));
    if (mb_->enabled()) {
      if (action_threads) {
        action_spinner_ = std::make_unique<ros::AsyncSpinner>(action_threads, &action_queue_);
      }
      mb_->configure(
        boost::bind(&RosiwitNavigationRos1Node::movebaseGoalCallback, this, _1),
        boost::bind(&RosiwitNavigationRos1Node::movebaseCancelCallback, this, _1));
    }

    validateConfig();
  }

  // 启动自检: 把"生效配置"打出来, 并对非法/自相矛盾的组合报错.
  // 背景: 真机 yaml 写 hybrid_astar, 但代码默认 motion_profile=clean +
  // clean_planner=astar, 会静默覆盖 -> 真机实际跑 A*. 这类漂移必须启动就暴露.
public:
  ~RosiwitNavigationRos1Node()
  {
    stopWorkers();
  }

private:
  void stopWorkers()
  {
    // A control callback can still own state or launch a planner during shutdown.
    // Drain it before touching futures, controllers or any of the worker threads.
    control_timer_.stop();
    if (control_spinner_) control_spinner_->stop();
    if (action_spinner_) action_spinner_->stop();
    command_watchdog_stop_.store(true);
    if (command_watchdog_thread_.joinable()) command_watchdog_thread_.join();
    costmap_worker_stop_ = true;
    costmap_worker_cv_.notify_all();
    if (costmap_worker_.joinable()) costmap_worker_.join();
    // 规划/逃逸规划的 lambda 都捕获了 this: 关停时必须先等它们结束再析构,
    // 否则正在跑的 plan() 回来会写已释放的成员 (UAF)。先 cancel 再有限等待。
    ++plan_cancel_epoch_;
    if (async_planner_) { async_planner_->cancel(); }
    if (async_plan_future_.valid()) {
      if (async_plan_future_.wait_for(std::chrono::seconds(3)) !=
          std::future_status::ready) {
        ROS_WARN("[nav] shutdown: planner still running after 3s (will wait)");
      }
      try { (void)async_plan_future_.get(); } catch (...) {}
    }
    if (recovery_plan_future_.valid()) {
      try { (void)recovery_plan_future_.get(); } catch (...) {}
    }
    if (avoid_plan_future_.valid()) {
      try { (void)avoid_plan_future_.get(); } catch (...) {}
    }
    // graveyard 里的 future 由 deque 析构等待 (std::async 语义), 这里先显式取一遍
    for (auto & f : recovery_plan_graveyard_) {
      try { (void)f.get(); } catch (...) {}
    }
  }

private:
  void validateConfig()
  {
    const std::string effective_planner =
      (motion_profile_ == "clean") ? clean_planner_ : free_planner_;
    ROS_INFO("[nav] config fingerprint: profile=%s planner=%s(clean=%s free=%s) "
             "controller=%s odom=%s frames=%s/%s footprint_pts=%zu "
             "safety_stop(f/b/r)=%zu/%zu/%zu velocity_timeout=%.2f",
             motion_profile_.c_str(), effective_planner.c_str(),
             clean_planner_.c_str(), free_planner_.c_str(),
             controller_name_.c_str(), odom_topic_.c_str(),
             map_frame_.c_str(), robot_frame_.c_str(), configured_footprint_.size(),
             safety_stop_poly_.size() / 2, safety_back_poly_.size() / 2,
             safety_rot_poly_.size() / 2, velocity_timeout_);

    bool fatal = false;
    if (wheel_dynamics_ && (!(track_ > 0 && wheel_limit_ > 0 && wheel_accel_ > 0 &&
        wheel_jerk_ >= 0) || !std::isfinite(track_+wheel_limit_+wheel_accel_+wheel_jerk_))) {
      ROS_ERROR("[nav] invalid wheel dynamics calibration, drive commands inhibited");
      fatal = true;
    }
    if (mppi_hz_ > 0 && (!(mppi_ttl_ > 1./mppi_hz_ && mppi_ttl_ <= .5) ||
        !std::isfinite(mppi_hz_) || mppi_hz_ > controller_frequency_)) {
      ROS_ERROR("[nav] invalid mppi_async_hz/mppi_command_ttl for controller_frequency");
      fatal = true;
    }
    if (motion_profile_ != "clean" && motion_profile_ != "free") {
      ROS_ERROR("[nav] motion_profile='%s' 非法 (只支持 clean/free)", motion_profile_.c_str());
      fatal = true;
    }
    const std::string planners[2] = {clean_planner_, free_planner_};
    for (const auto & name : planners) {
      if (!nav_core::NavigationFactory::createPlanner(name)) {
        ROS_ERROR("[nav] planner '%s' 不存在", name.c_str());
        fatal = true;
      }
    }
    if (effective_planner == "astar" && controller_name_ == "rpp") {
      ROS_WARN("[nav] planner=astar + controller=rpp: A* 路径方向已标 +1, 若仍爬行请检查 "
               "trajectory_parameterizer 的 velocity_x 语义");
    }
    if (velocity_timeout_ <= 0.0) {
      ROS_WARN("[nav] velocity_timeout<=0: 死手(静默停车)已关闭, 节点卡死时底盘会保持最后指令");
    }
    if (odom_topic_ == "/odom") {
      ROS_WARN("[nav] odom_topic=/odom: 若定位走 /lio_odom, SLAM 停更时本节点检测不到"
               "(轮速 odom 仍在)");
    }
    if (fatal && strict_config_) {
      ROS_FATAL("[nav] 配置自检失败 (strict_config=true), 退出");
      std::exit(EXIT_FAILURE);
    }
  }

  // ---- 回调 ----
  void chassisInfoCallback(const ros::MessageEvent<const xzrobot_ros_dependency::ChassisInfo> & event)
  {
    // ChassisInfo has no header. Use ROS transport receipt, not callback
    // execution time, so queued feedback cannot cross a docking handoff.
    const auto received_ms = steadyMs();
    const auto & msg = event.getMessage();
    if (!msg) return;
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    chassis_dock_ = msg->dock;
    dock_contact_stamp_ = event.getReceiptTime();
    dock_contact_ms_ = received_ms;
  }

  void odomCallback(const nav_msgs::Odometry::ConstPtr & msg)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    const auto now = ros::Time::now();
    if (!std::isfinite(msg->twist.twist.linear.x) || !std::isfinite(msg->twist.twist.angular.z) ||
        msg->header.stamp.isZero() || msg->header.stamp > now ||
        msg->header.stamp <= last_odom_stamp_ || (now-msg->header.stamp).toSec() > odom_timeout_) return;
    last_odom_stamp_ = msg->header.stamp;
    odom_receive_ms_ = steadyMs();
    current_velocity_ = msg->twist.twist;
    // /odom 是 odom 系: 原样收在 odom_pose_ 里 (里程/打滑/诊断用)。
    // 不能写进 current_pose_: 那个变量的所有消费者 (规划起点/代价地图/
    // robot_footprint 发布) 都按 global_frame_(map) 解释, 不看 frame_id。
    // 本机 map->odom 的 yaw ≈ -90°, 混用就表现为"footprint 与 SLAM 位姿差 90°"。
    odom_pose_.header = msg->header;
    odom_pose_.pose = msg->pose.pose;
  }

  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr & msg)
  {
    const unsigned int w = msg->info.width;
    const unsigned int h = msg->info.height;
    const double res = msg->info.resolution;
    const size_t expected = static_cast<size_t>(w) * static_cast<size_t>(h);
    if (w == 0 || h == 0 || expected / w != h ||
        !std::isfinite(res) || res <= 0.0 ||
        !std::isfinite(msg->info.origin.position.x) ||
        !std::isfinite(msg->info.origin.position.y) ||
        msg->data.size() != expected) {
      ROS_ERROR("[rosiwit_navigation_ros1] reject malformed map: %ux%u res=%.3f data=%zu",
                w, h, res, msg->data.size());
      return;
    }
    const double oyaw = 2.0 * std::atan2(msg->info.origin.orientation.z,
                                         msg->info.origin.orientation.w);
    if (std::fabs(std::remainder(oyaw, 2.0 * M_PI)) > 0.02) {
      ROS_ERROR("[rosiwit_navigation_ros1] reject rotated map origin yaw=%.3f", oyaw);
      return;
    }
    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_ &&
        msg->header.frame_id != global_frame_) {
      ROS_ERROR("[rosiwit_navigation_ros1] reject map frame '%s'",
                msg->header.frame_id.c_str());
      return;
    }
    // Build an immutable snapshot before publishing it to concurrent readers.
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    const nav_msgs::OccupancyGrid::ConstPtr snapshot = msg;
    {
      std::lock_guard<std::mutex> mp(map_ptr_mu_);
      current_map_ = snapshot;
      ++map_seq_;
      ++layout_revision_;
    }
    last_map_stamp_ = ros::Time::now();
    if (coverage_active_ && coverage_grid_.ready()) {
      // Detect a replacement here, even if another map or a cancel arrives
      // before the next control tick. Never attach old cells to new metadata.
      const auto & a = msg->info;
      const auto & b = coverage_grid_.info();
      if (a.width != b.width || a.height != b.height || a.resolution != b.resolution ||
          a.origin.position.x != b.origin.position.x || a.origin.position.y != b.origin.position.y) {
        abortCoverageMapChange(movebase::RESULT_GLOBAL_MAP_ERROR, "COVERAGE_MAP_CHANGED");
      } else {
        coverage_map_dirty_.store(true);
      }
    }
    global_dirty_.store(true);
    wakeCostmapWorker();
    ROS_INFO("[rosiwit_navigation_ros1] map received: %d x %d, res=%.3f",
             static_cast<int>(w), static_cast<int>(h), res);
  }

  void virtualObstaclesCallback(
    const xzrobot_ros_dependency::VirtualObstacles::ConstPtr & msg)
  {
    if (!keepout_layer_) { return; }
    // VirtualForm.form 是多边形顶点; 少于 3 点无法围成区域.
    bool need_tf = !keepout_frame_.empty() && keepout_frame_ != map_frame_;
    geometry_msgs::TransformStamped tf;
    if (need_tf) {
      try {
        tf = tf_buffer_.lookupTransform(map_frame_, keepout_frame_, ros::Time(0),
                                        ros::Duration(0.1));
      } catch (tf2::TransformException & ex) {
        ROS_WARN_THROTTLE(2.0,
          "[rosiwit_navigation_ros1] keepout tf %s->%s failed: %s (ignore)",
          keepout_frame_.c_str(), map_frame_.c_str(), ex.what());
        return;
      }
    }
    std::vector<std::vector<core::Point2D>> polygons;
    polygons.reserve(msg->list.size());
    for (const auto & form : msg->list) {
      if (form.form.size() < 3) { continue; }
      std::vector<core::Point2D> poly;
      poly.reserve(form.form.size());
      for (const auto & p : form.form) {
        geometry_msgs::Point mp = p;
        if (need_tf) {
          geometry_msgs::PointStamped in, out;
          in.point = p;
          tf2::doTransform(in, out, tf);
          mp = out.point;
        }
        poly.push_back({mp.x, mp.y});
      }
      polygons.push_back(std::move(poly));
    }
    {
      std::lock_guard<std::mutex> lk(layers_mu_);
      keepout_layer_->setPolygons(polygons);
      ++layout_revision_;
      coverage_map_dirty_.store(true);
    }
    // 禁行区变化必须立刻重建规划视图, 否则最多等 1Hz 的常规刷新.
    global_dirty_.store(true);
    wakeCostmapWorker();
    // 下面读的是 worker 上一次构建的结果(异步), 只做日志用.
    {
      std::lock_guard<std::mutex> lk(layers_mu_);
      ROS_INFO("[rosiwit_navigation_ros1] virtual obstacles -> %zu keepout polygons",
               keepout_layer_->polygonCount());
      if (keepout_layer_->polygonCount() > 0) {
        ROS_INFO("[rosiwit_navigation_ros1] keepout marked %u cells (last view %ux%u @ %.3f)",
                 keepout_layer_->lastMarkedCells(),
                 planner_layers_.config().width, planner_layers_.config().height,
                 planner_layers_.config().resolution);
      }
    }
  }

  void speedLimitCallback(const std_msgs::String::ConstPtr & msg)
  {
    std::vector<core::SpeedLimitLayer::Zone> zones;
    std::stringstream ss(msg->data);
    std::string item;
    bool malformed = false;
    while (std::getline(ss, item, ';')) {
      if (item.empty()) { continue; }
      core::SpeedLimitLayer::Zone zone;
      if (core::SpeedLimitLayer::parseRectZone(item, zone, max_velocity_x_)) {
        zones.push_back(zone);
      } else {
        ROS_WARN("[rosiwit_navigation_ros1] bad speed limit zone (drop message): %s",
                 item.c_str());
        malformed = true;
      }
    }
    if (malformed) return;
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    speed_limit_layer_.setZones(zones);
    ROS_INFO("[rosiwit_navigation_ros1] speed limit zones -> %zu", zones.size());
  }

  void scanCallback(const sensor_msgs::LaserScan::ConstPtr & msg)  {
    if (msg->header.stamp.isZero() || msg->header.frame_id.empty() ||
        !(msg->range_max > msg->range_min) || !std::isfinite(msg->angle_min) ||
        !std::isfinite(msg->angle_increment) || msg->angle_increment == 0) return;
    geometry_msgs::TransformStamped tf;
    try {
      tf = tf_buffer_.lookupTransform(map_frame_, msg->header.frame_id,
                                      msg->header.stamp, ros::Duration(0.1));
    } catch (tf2::TransformException &) {
      return;
    }
    // 只有成功转换到 map 的扫描才算 fresh; 否则 safety/局部 costmap
    // 会误以为仍有实时数据.
    // 注意: 时间戳必须在**整帧处理成功之后**再更新。以前在这里先更新、
    // 下面 base_tf 失败却直接 return, 结果 new_scan_points 还是上一帧的旧点,
    // 安全层却用"新位姿 + 旧点"变换 -> 幻影障碍 -> 随机停车。
    // (时间戳更新移到 base_tf 成功之后)
    // 一次性自检: 停止区阈值是**绝对点数**, 但每束雷达在 0.95m 处能采到的点数
    // 取决于 angle_increment。注释里的"0.8m 处 10cm 障碍约 20 点"只在 0.36°/束成立;
    // 换成 0.5~1°/束的雷达后, 细障碍永远凑不够点数 -> 安全层静默漏检。
    if (!scan_geom_logged_ && msg->angle_increment > 1e-6f) {
      scan_geom_logged_ = true;
      const double far = 0.95;   // 前向停止区远端
      const double expect = 0.05 / (far * static_cast<double>(msg->angle_increment));
      ROS_INFO("[safety] scan angle_increment=%.4f rad (%.2f deg): 5cm 障碍在 %.2fm "
               "处约 %.1f 点; 阈值 stop=%d slow=%d (含义: >N 点判停)",
               msg->angle_increment, msg->angle_increment * 57.2957795, far, expect,
               safety_stop_max_points_, safety_slowdown_max_points_);
      if (expect < safety_stop_max_points_) {
        ROS_WARN("[safety] 角分辨率不足: 5cm 障碍在该距离只有 %.1f 点, 而阈值是 %d 点 "
                 "-> 细障碍/区远端会静默漏检 (请按现场雷达降 safety_stop_max_points)",
                 expect, safety_stop_max_points_);
      }
    }

    // /scan 与 3D 前端使用同一套 base 系车体包围盒自过滤.
    geometry_msgs::TransformStamped base_tf;
    if (scan_self_filter_enabled_) {
      try {
        base_tf = tf_buffer_.lookupTransform(robot_frame_, msg->header.frame_id,
                                             msg->header.stamp, ros::Duration(0.05));
      } catch (tf2::TransformException &) {
        // 扫描时刻的 TF 偶发不可用: 先用最新 TF 顶上, 不丢整帧。
        try {
          base_tf = tf_buffer_.lookupTransform(robot_frame_, msg->header.frame_id,
                                               ros::Time(0), ros::Duration(0.05));
          ROS_WARN_THROTTLE(2.0, "[scan] TF at scan stamp unavailable, using latest TF");
        } catch (tf2::TransformException &) {
          // 两个都拿不到: 保留上一帧点云 + 旧时间戳 (二者仍自洽), 不更新 fresh;
          // 超过 scan_timeout 后由 sensorFailSafe/applySafety 统一 fail-safe 停车。
          ROS_WARN_THROTTLE(2.0, "[scan] TF unavailable (stamp+latest); frame skipped");
          return;
        }
      }
    }
    // 整帧确认可用后才更新时间戳 (见上方注释)
    // unique_lock: 处理完就放锁, 不让 worker 在本线程发布 marker 时干等.
    // Validate source timestamp without holding data_mu_ during heavy filtering.
    {
      std::lock_guard<std::mutex> lk(data_mu_);
      const ros::Time recv_now = ros::Time::now();
      if (!msg->header.stamp.isZero()) {
        if (!last_scan_source_stamp_.isZero() &&
            msg->header.stamp <= last_scan_source_stamp_) {
          return;
        }
        if (msg->header.stamp > recv_now) return;
        if (recv_now - msg->header.stamp >
            ros::Duration(std::max(scan_timeout_, safety_source_timeout_))) {
          return;
        }
      }
    }

    const double tyaw = yawFromQuat(tf.transform.rotation);
    const double tx = tf.transform.translation.x;
    const double ty = tf.transform.translation.y;
    const double cy = std::cos(tyaw);
    const double sy = std::sin(tyaw);

    // /scan 正常约 1000 点，但异常/测试源可能给出超大 ranges。vector::clear()
    // 只清元素不释放容量，一次异常大帧就会把容量永久撑到数 GB。这里做
    // 上限 + stride 抽样，并在容量异常时真正 shrink.
    constexpr size_t kMaxScanPoints = 4000;
    std::vector<geometry_msgs::Point> new_scan_points;
    new_scan_points.reserve(1024);
    new_scan_points.clear();
    const size_t total_ranges = msg->ranges.size();
    const size_t scan_stride = total_ranges > kMaxScanPoints ?
      std::max<size_t>(1, total_ranges / kMaxScanPoints) : 1;
    double angle = msg->angle_min;
    size_t finite_ranges = 0;
    size_t self_filtered = 0;
    for (size_t i = 0; i < total_ranges; i += scan_stride,
         angle += msg->angle_increment * static_cast<double>(scan_stride)) {
      const float r = msg->ranges[i];
      if (!std::isfinite(r)) { continue; }
      if (r < msg->range_min || r > msg->range_max || r <= 0) continue;
      ++finite_ranges;
      const double lx = r * std::cos(angle);
      const double ly = r * std::sin(angle);
      if (scan_self_filter_enabled_) {
        geometry_msgs::PointStamped lp;
        lp.header = msg->header;
        lp.point.x = lx;
        lp.point.y = ly;
        geometry_msgs::PointStamped bp;
        tf2::doTransform(lp, bp, base_tf);
        // 只排除车身轮廓内的点 (nav2 exclusion_zones.robot_body).
        // 以前用 [-0.45..0.75, +-0.55] 的大矩形, 把 safety_stop_polygon 整个吃掉了.
        bool is_self = false;
        if (body_polygon_.size() >= 3) {
          is_self = core::pointInPolygon(bp.point.x, bp.point.y, body_polygon_);
        } else {
          is_self = (bp.point.x >= scan_self_x_min_ && bp.point.x <= scan_self_x_max_ &&
                     bp.point.y >= scan_self_y_min_ && bp.point.y <= scan_self_y_max_);
        }
        if (is_self) { ++self_filtered; continue; }
      }
      geometry_msgs::Point p;
      p.x = tx + lx * cy - ly * sy;
      p.y = ty + lx * sy + ly * cy;
      p.z = 0.0;
      new_scan_points.push_back(p);
    }
    // Thin obstacles may return just one beam. Keep the self-filtered scan
    // for braking, independently of costmap/tracker noise suppression.
    std::vector<geometry_msgs::Point> safety_points;
    if (laser_filter_enabled_ && new_scan_points.size() >= 3) {
      std::vector<geometry_msgs::Point> filtered;
      filtered.reserve(new_scan_points.size());
      const int window = std::max(1, laser_filter_window_);
      const int min_neighbors = std::max(1, laser_filter_min_neighbors_);
      const double radius2 = laser_filter_radius_ * laser_filter_radius_;
      for (size_t i = 0; i < new_scan_points.size(); ++i) {
        int neighbors = 0;
        for (int k = -window; k <= window && neighbors < min_neighbors; ++k) {
          if (k == 0) { continue; }
          const long j = static_cast<long>(i) + k;
          if (j < 0 || j >= static_cast<long>(new_scan_points.size())) { continue; }
          const double dx = new_scan_points[i].x - new_scan_points[j].x;
          const double dy = new_scan_points[i].y - new_scan_points[j].y;
          if (dx * dx + dy * dy <= radius2) { ++neighbors; }
        }
        if (neighbors >= min_neighbors) { filtered.push_back(new_scan_points[i]); }
      }
      if (new_scan_points.size() != filtered.size()) {
        safety_points.swap(new_scan_points);
        new_scan_points.swap(filtered);
      }
    }
    // 充电桩反光板识别: 用原始扫描索引/强度, 点转到 map 系后交给 core::ChargerDetector.
    core::ChargerPose charger_pose;
    {
      geometry_msgs::TransformStamped robot_tf;
      bool have_robot_tf = false;
      try {
        robot_tf = tf_buffer_.lookupTransform(map_frame_, robot_frame_,
                                              msg->header.stamp, ros::Duration(0.05));
        have_robot_tf = true;
      } catch (tf2::TransformException &) {
        try {
          robot_tf = tf_buffer_.lookupTransform(map_frame_, robot_frame_,
                                                ros::Time(0), ros::Duration(0.05));
          have_robot_tf = true;
        } catch (tf2::TransformException &) {}
      }
      if (have_robot_tf) {
        core::Pose2D robot_pose;
        robot_pose.x = robot_tf.transform.translation.x;
        robot_pose.y = robot_tf.transform.translation.y;
        robot_pose.theta = yawFromQuat(robot_tf.transform.rotation);
        std::vector<core::ChargerScanPoint> samples(total_ranges);
        double a = msg->angle_min;
        for (size_t i = 0; i < total_ranges; ++i, a += msg->angle_increment) {
          core::ChargerScanPoint & sp = samples[i];
          const float r = msg->ranges[i];
          if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max || r <= 0) {
            continue;
          }
          const double lx = r * std::cos(a);
          const double ly = r * std::sin(a);
          sp.x = tx + lx * cy - ly * sy;
          sp.y = ty + lx * sy + ly * cy;
          sp.range = r;
          sp.intensity = i < msg->intensities.size() ? msg->intensities[i] : 0.0;
          sp.valid = true;
        }
        charger_pose = charger_detector_.detect(samples, robot_pose);
      }
    }
    {
      std::unique_lock<std::mutex> data_lk(data_mu_);
      if (!msg->header.stamp.isZero() && !last_scan_source_stamp_.isZero() &&
          msg->header.stamp <= last_scan_source_stamp_) {
        return;
      }
      if (!finite_ranges || (self_filtered && new_scan_points.empty() && safety_points.empty())) return;
      {
        safety_scan_override_.swap(safety_points);
        new_scan_points.swap(laser_points_);
        last_scan_stamp_ = msg->header.stamp;
        scan_receive_ms_ = steadyMs();
        last_scan_source_stamp_ = msg->header.stamp;
        // The docking controller owns target association. An unrelated
        // reflector must never refresh the timestamp of the previous target.
        charger_pose_ = charger_pose;
        ++scan_observation_seq_;
      }
      if (tracking_enabled_) {
        tracker_points_.clear();
        tracker_points_.reserve(laser_points_.size());
        for (const auto & p : laser_points_) {
          core::Point2D tp; tp.x = p.x; tp.y = p.y;
          tracker_points_.push_back(tp);
        }
        tracker_.update(tracker_points_, msg->header.stamp.toSec());
        tracker_points_.clear();
      }
      data_lk.unlock();
    }
    if (tracking_enabled_) publishTrackedObstacles();
  }

  void voxelCallback(const sensor_msgs::PointCloud2::ConstPtr & msg)
  {
    if (!voxel_enabled_) return;
    const auto stamp = msg->header.stamp;
    const auto now = ros::Time::now();
    if (stamp.isZero() || stamp > now || (now-stamp).toSec() > cloud_timeout_ ||
        msg->header.frame_id.empty() || msg->is_bigendian || msg->point_step < 12 ||
        !msg->width || !msg->height ||
        size_t(msg->point_step)*msg->width != msg->row_step ||
        size_t(msg->row_step)*msg->height != msg->data.size()) return;
    unsigned int fields = 0;
    for (const auto & f : msg->fields) {
      const unsigned int bit = f.name=="x" ? 1 : f.name=="y" ? 2 : f.name=="z" ? 4 : 0;
      if (!bit) continue;
      if ((fields & bit) || f.datatype != sensor_msgs::PointField::FLOAT32 || f.count != 1 ||
          f.offset > msg->point_step-4) return;
      fields |= bit;
    }
    if (fields != 7) return;

    double tx = 0.0, ty = 0.0, tz = 0.0;
    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
      try {
        const auto tf = tf_buffer_.lookupTransform(map_frame_, msg->header.frame_id,
                                                  msg->header.stamp, ros::Duration(0.05));
        tx = tf.transform.translation.x;
        ty = tf.transform.translation.y;
        tz = tf.transform.translation.z;
        qx = tf.transform.rotation.x; qy = tf.transform.rotation.y;
        qz = tf.transform.rotation.z; qw = tf.transform.rotation.w;
      } catch (tf2::TransformException &) {
        return;
      }
    }
    const double xx = 1.0 - 2.0 * (qy * qy + qz * qz);
    const double xy = 2.0 * (qx * qy - qz * qw);
    const double xz = 2.0 * (qx * qz + qy * qw);
    const double yx = 2.0 * (qx * qy + qz * qw);
    const double yy = 1.0 - 2.0 * (qx * qx + qz * qz);
    const double yz = 2.0 * (qy * qz - qx * qw);
    const double zx = 2.0 * (qx * qz - qy * qw);
    const double zy = 2.0 * (qy * qz + qx * qw);
    const double zz = 1.0 - 2.0 * (qx * qx + qy * qy);

    // /world_cloud can be a very large accumulated cloud.  Never materialize
    // the whole cloud: cap the number of points and stride-sample large frames.
    // Otherwise a single callback can allocate GBs and push the whole robot
    // into swap (which also delays the control/safety timers).
    const size_t total_points = static_cast<size_t>(msg->width) * msg->height;
    const size_t max_points = static_cast<size_t>(
      std::max(1000, voxel_max_points_));
    const size_t stride = total_points > max_points ?
      std::max<size_t>(1, total_points / max_points) : 1;
    const size_t reserve_count = std::min(total_points, max_points);
    std::vector<core::Point3D> points;
    points.reserve(reserve_count);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");
    size_t index = 0;
    for (; ix != ix.end() && points.size() < max_points;
         ++ix, ++iy, ++iz, ++index) {
      if (stride > 1 && (index % stride) != 0) continue;
      const double px = *ix, py = *iy, pz = *iz;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) continue;
      core::Point3D p;
      p.x = xx * px + xy * py + xz * pz + tx;
      p.y = yx * px + yy * py + yz * pz + ty;
      p.z = zx * px + zy * py + zz * pz + tz;
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) points.push_back(p);
    }
    if (points.empty()) return;
    std::lock_guard<std::mutex> lock(layers_mu_);
    if (stamp <= last_cloud_stamp_) return;
    voxel_layer_.update(points, stamp.toSec());
    last_cloud_stamp_ = stamp;
    cloud_receive_ms_.store(steadyMs());
  }

  void rgbdCloudCallback(const sensor_msgs::PointCloud2::ConstPtr & msg, size_t index)
  {
    if (!rgbd_obstacle_enabled_ || index >= rgbd_cameras_.size()) return;
    if (!rgbd_voxel_layer_) return;
    const auto stamp = msg->header.stamp;
    if (stamp.isZero() || msg->header.frame_id.empty() || msg->is_bigendian ||
        msg->point_step < 12 || !msg->width || !msg->height ||
        size_t(msg->point_step) * msg->width != msg->row_step ||
        size_t(msg->row_step) * msg->height != msg->data.size()) return;
    bool has_x = false, has_y = false, has_z = false;
    for (const auto & f : msg->fields) {
      if (f.datatype != sensor_msgs::PointField::FLOAT32 || f.count != 1 ||
          f.offset > msg->point_step - 4) continue;
      if (f.name == "x") has_x = true;
      else if (f.name == "y") has_y = true;
      else if (f.name == "z") has_z = true;
    }
    if (!has_x || !has_y || !has_z) return;

    RgbdCameraState & cam = rgbd_cameras_[index];
    if (cam.reverse_only) {
      // 后视相机只在倒车时考虑: 当前发布的指令不是倒车就跳过, 旧体素按时间衰减.
      double cmd_vx = 0.0;
      {
        std::lock_guard<std::mutex> olk(output_mu_);
        cmd_vx = last_published_cmd_.linear.x;
      }
      if (cmd_vx > -0.02) return;
    }
    const int64_t now_ms = steadyMs();
    const double min_period_ms = 1000.0 / std::max(0.1, rgbd_obstacle_rate_);
    if (cam.last_process_ms != 0 && now_ms - cam.last_process_ms < min_period_ms) return;

    geometry_msgs::TransformStamped sensor_tf;
    geometry_msgs::TransformStamped robot_tf;
    try {
      sensor_tf = tf_buffer_.lookupTransform(map_frame_, msg->header.frame_id,
                                             stamp, ros::Duration(0.05));
      robot_tf = tf_buffer_.lookupTransform(map_frame_, robot_frame_,
                                            stamp, ros::Duration(0.05));
    } catch (tf2::TransformException &) {
      return;
    }
    const auto & q = sensor_tf.transform.rotation;
    const double xx = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    const double xy = 2.0 * (q.x * q.y - q.z * q.w);
    const double xz = 2.0 * (q.x * q.z + q.y * q.w);
    const double yx = 2.0 * (q.x * q.y + q.z * q.w);
    const double yy = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
    const double yz = 2.0 * (q.y * q.z - q.x * q.w);
    const double zx = 2.0 * (q.x * q.z - q.y * q.w);
    const double zy = 2.0 * (q.y * q.z + q.x * q.w);
    const double zz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    const double tx = sensor_tf.transform.translation.x;
    const double ty = sensor_tf.transform.translation.y;
    const double tz = sensor_tf.transform.translation.z;

    std::vector<core::Point3D> map_points;
    map_points.reserve(static_cast<size_t>(msg->width) * msg->height);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      const double px = *ix, py = *iy, pz = *iz;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) continue;
      core::Point3D p;
      p.x = xx * px + xy * py + xz * pz + tx;
      p.y = yx * px + yy * py + yz * pz + ty;
      p.z = zx * px + zy * py + zz * pz + tz;
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        map_points.push_back(p);
      }
    }
    if (map_points.empty()) return;

    core::RgbdRobotPose robot_pose;
    robot_pose.x = robot_tf.transform.translation.x;
    robot_pose.y = robot_tf.transform.translation.y;
    robot_pose.z = robot_tf.transform.translation.z;
    robot_pose.yaw = yawFromQuat(robot_tf.transform.rotation);
    core::Point3D sensor_origin;
    sensor_origin.x = tx;
    sensor_origin.y = ty;
    sensor_origin.z = tz;

    std::lock_guard<std::mutex> lock(layers_mu_);
    if (!cam.last_stamp.isZero() && stamp <= cam.last_stamp) return;
    cam.last_stamp = stamp;
    cam.last_process_ms = now_ms;
    const auto confirmed = cam.filter.process(map_points, sensor_origin, robot_pose);
    if (confirmed.empty()) return;
    rgbd_voxel_layer_->update(confirmed, stamp.toSec());
  }

  bool transformGoalToMap(geometry_msgs::PoseStamped & goal, const char * source)
  {
    if (goal.header.frame_id.empty()) {
      goal.header.frame_id = map_frame_;
      return true;
    }
    if (goal.header.frame_id == map_frame_) { return true; }
    try {
      tf_buffer_.transform(goal, goal, map_frame_, ros::Duration(0.1));
    } catch (tf2::TransformException & ex) {
      ROS_ERROR("[rosiwit_navigation_ros1] %s frame transform failed: %s",
                source, ex.what());
      return false;
    }
    return true;
  }

  // Common navigate-task entry.  /goal_pose and RobotNaviCmdAction both
  // reach this function; the only differences are already encoded in the
  // ActionTaskCommand, the start pose override and the result adapter.
  bool beginNavigationTask(const geometry_msgs::PoseStamped & goal,
                           const core::ActionTaskCommand & command,
                           const core::Pose2D & start,
                           bool allow_initial_rotate,
                           const core::Pose2D * start_override,
                           double speed)
  {
    task_active_ = true;
    resetTerminalAdjustment(/*reset_attempts=*/true);
    recovery_attempts_ = 0;
    action_speed_ = speed > 0.01 ? speed : movebase_default_speed_;
    if (action_speed_ > max_velocity_x_) {
      action_speed_ = max_velocity_x_;
    }
    if (controller_strategy_) {
      controller_strategy_->setVelocityLimit(action_speed_, max_velocity_theta_);
    }
    action_traveled_.clear();
    action_traveled_.push_back(current_pose_);
    if (!action_task_.start(command, start, ros::Time::now().toSec())) {
      failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PLAN");
      return false;
    }
    goal_pose_ = goal;
    has_effective_goal_ = false;
    effective_goal_pose_ = geometry_msgs::PoseStamped();
    goal_snapped_ = false;
    goal_still_since_ = ros::Time();
    final_rotate_since_ = ros::Time();
    if (!current_path_.poses.empty()) {
      current_path_.poses.clear();
      global_path_pub_.publish(current_path_);
    }
    setGoalStatus("ACCEPTED");
    startPlanning(goal_pose_, allow_initial_rotate, /*restart=*/true, start_override);
    if (task_active_) {
      effective_goal_pose_ = goal;
      has_effective_goal_ = true;
      goal_snapped_ = false;
    }
    return true;
  }

  // 原生 goal (RViz /goal_pose 或 /move_base_simple/goal) 统一走 ActionTask:
  // 与 action 单点共用进度/卡死/末端航向逻辑, 只是没有 action handle.
  void startNativeGoal(const geometry_msgs::PoseStamped & goal,
                       const char * source, bool align_yaw)
  {
    if (task_active_) {
      ROS_WARN("[rosiwit_navigation_ros1] 收到 %s, 结束进行中的任务", source);
      stopNavigation();
      if (mb_) mb_->preempted(action_goal_.request_id);
      clearActionState();
    }
    if (!updateCurrentPose()) {
      setGoalStatus("FAILED_POSE");
      return;
    }

    core::ActionTaskCommand task_command;
    task_command.kind = core::ActionKind::NAVIGATE;
    task_command.final_rotate = align_yaw;
    task_command.final_yaw = yawFromQuat(goal.pose.orientation);

    action_interface_active_ = false;
    action_goal_ = movebase::Goal();
    action_cmd_ = movebase::Decoded();
    ROS_INFO("[rosiwit_navigation_ros1] %s goal: (%.2f, %.2f, yaw=%.2f) align_yaw=%d",
             source, goal.pose.position.x, goal.pose.position.y,
             task_command.final_yaw, static_cast<int>(align_yaw));
    beginNavigationTask(goal, task_command, toCorePose(current_pose_),
                        /*allow_initial_rotate=*/true, nullptr,
                        movebase_default_speed_);
  }

  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr & msg)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    geometry_msgs::PoseStamped goal = *msg;
    if (!transformGoalToMap(goal, "goal_pose")) {
      setGoalStatus("REJECTED_FRAME");
      return;
    }
    startNativeGoal(goal, "goal_pose", /*align_yaw=*/true);
  }

  void rvizGoalCallback(const geometry_msgs::PoseStamped::ConstPtr & msg)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    geometry_msgs::PoseStamped goal = *msg;
    if (!transformGoalToMap(goal, "rviz_goal")) {
      setGoalStatus("REJECTED_FRAME");
      return;
    }
    startNativeGoal(goal, "rviz_goal", rviz_goal_align_yaw_);
  }

  bool navStopCallback(std_srvs::Trigger::Request &, std_srvs::Trigger::Response & res)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    // 空闲期调 /nav_stop 不应覆盖上一次的 FAILED_* 结论
    const bool was_active = task_active_ || is_navigating_ || planning_active_;
    stopNavigation();
    if (task_active_) {
      if (mb_) mb_->preempted(action_goal_.request_id);
      clearActionState();
    }
    if (was_active) { setGoalStatus("STOPPED"); }
    res.success = true;
    res.message = "navigation stopped";
    return true;
  }

  // ==========================================================================
  // robot_movebase action 兼容层 (薄)
  //   职责边界:
  //     接口层 (这里): goal 字段 -> 核心命令的映射、ROS 输出、action 生命周期;
  //     算法层 (core::ActionTask): 运行状态、进度、到位判定、末端航向、卡死看门狗.
  //   语义: 成功与失败都 setSucceeded, 失败只体现在 tracking_path_result
  //         (照抄旧实现 src/RobotMovebaseNode.cpp: ExecuteCb()).
  // ==========================================================================
  // CBF 安全层: 参数/足迹在 loadParams 之后才能确定, 首次使用时初始化.
  bool ensureCbfInitialized()
  {
    if (!cbf_enabled_ || cbf_failed_.load()) return false;
    if (cbf_initialized_) return true;
    core::CbfConfig c;
    c.max_v = max_velocity_x_;
    c.max_w = max_velocity_theta_;
    c.max_accel = cbf_max_accel_;
    c.min_dist = cbf_min_dist_;
    c.horizon = cbf_horizon_;
    c.dt = 1.0 / std::max(1.0, controller_frequency_);
    c.v_samples = cbf_v_samples_;
    c.w_samples = cbf_w_samples_;
    c.footprint = configured_footprint_;
    c.footprint_spacing = footprint_sample_spacing_;
    if (!cbf_filter_.initialize(c)) {
      ROS_ERROR("[cbf] initialize failed, disabled");
      cbf_failed_.store(true);
      return false;
    }
    cbf_initialized_ = true;
    ROS_INFO("[cbf] enabled: min_dist=%.2f horizon=%.2f v=%d w=%d",
             c.min_dist, c.horizon, c.v_samples, c.w_samples);
    return true;
  }

  static int64_t steadyMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void beginControlTick() {
    control_tick_gen_ = motion_generation_.load();
    tick_start_ms_ = steadyMs();
    tick_layout_ = layout_revision_.load();
    sample_waiting_ = sample_used_ = false;
    tick_scan_ready_ = false;
    // The costmap worker only produces snapshots. Mutable controller state
    // belongs to this thread, including path changes and applied feedback.
    std::shared_ptr<ControllerInputs> inputs;
    {
      std::lock_guard<std::mutex> lk(inputs_mu_);
      inputs.swap(pending_inputs_);
    }
    if (inputs && inputs->revision == tick_layout_) {
      auto & grid = inputs->grid;
      if (controller_strategy_) {
        controller_strategy_->setObstacles(inputs->obstacles);
        if (controller_footprint_.empty()) grid.data.swap(inputs->inflated);
        controller_strategy_->setLocalCostmap(grid);
        if (controller_footprint_.empty()) grid.data.swap(inputs->inflated);
      }
      if (coverage_controller_) {
        coverage_controller_->setObstacles(inputs->obstacles);
        if (!coverage_controller_->supportsFootprint()) grid.data.swap(inputs->inflated);
        coverage_controller_->setLocalCostmap(grid);
      }
      local_layout_.store(inputs->revision);
    }
  }

  void snapshotScan() {
    if (tick_scan_ready_) return;
    {
      std::lock_guard<std::mutex> lk(data_mu_);
      tick_scan_ = laser_points_;
      tick_safety_override_ = safety_scan_override_;
      tick_scan_stamp_ = last_scan_stamp_;
      tick_scan_seq_ = scan_observation_seq_;
      tick_charger_ = charger_pose_;
      tick_scan_ms_ = scan_receive_ms_;
    }
    if (voxel_enabled_ && require_cloud_) {
      std::lock_guard<std::mutex> lk(layers_mu_);
      tick_cloud_stamp_ = last_cloud_stamp_;
      tick_cloud_ms_ = cloud_receive_ms_.load();
    }
    tick_scan_ready_ = true;
  }

  void projectProcessCommand(geometry_msgs::Twist & cmd)
  {
    if (constraint_.active() && !teleopActive() && cmd.linear.x>0 &&
        !constraint_->accepts(toCoreVelocity(cmd))) {
      // Constrain curvature after independent v/w shaping. Never add motion
      // to a turn/stop, and never replace a detour without a swept map check.
      const auto pose=toCorePose(current_pose_);
      core::Costmap local{};
      if (currentLiveGrid(local)) {
        const double cap=cmd.linear.x*constraint_->curvatureLimit()*.99;
        const double w=std::clamp(cmd.angular.z,-cap,cap);
        for (double scale:{1.,.75,.50,.25,0.}) {
          auto candidate=cmd;
          candidate.angular.z=scale*w;
          if (!constraint_->accepts(toCoreVelocity(candidate))) continue;
          core::Path arc;
          for (int i=0;i<=8;++i) {
            const double t=.1*i, a=candidate.angular.z*t, d=candidate.linear.x*t;
            arc.points.emplace_back(core::Pose2D(pose.x+d*std::cos(pose.theta+.5*a),
              pose.y+d*std::sin(pose.theta+.5*a),pose.theta+a));
          }
          if (pathFootprintClear(arc,nullptr,nullptr,&local)) { cmd=candidate; break; }
        }
      }
    }
  }

  void publishCommand(const geometry_msgs::Twist & cmd_in, bool limit_clearance = false,
                      bool bypass_safety = false)
  {
    const uint64_t gen = control_tick_gen_;
    const ros::Time now = ros::Time::now();
    geometry_msgs::Twist cmd = applySpeedLimit(cmd_in);
    if (teleopActive()) {
      cmd = applySpeedLimit(teleop_cmd_);
    }
    adaptive_ = {};
    if (!teleopActive() && adaptive_enabled_) {
      if (slip_limit_>0) adaptive_.include(slip_monitor_,now.toSec());
      if (linear_slip_limit_>0) adaptive_.include(linear_monitor_,now.toSec());
      if (load_feedback_) adaptive_.include(load_monitor_,now.toSec());
      cmd.linear.x *= adaptive_.speed;
      cmd.angular.z *= adaptive_.turn;
    } else if (!teleopActive() &&
               (linear_monitor_.limited() || slip_monitor_.limited() || load_monitor_.limited())) {
      cmd.linear.x *= 0.6;
      cmd.angular.z *= 0.6;
    }
    if (motion_gate_ == "apply" && !teleopActive() &&
        motionHealth() == core::LocalizationHealth::LIMITED) {
      adaptive_.severity = std::max(adaptive_.severity,.5);
      adaptive_.acceleration = std::min(adaptive_.acceleration,.5);
      adaptive_.speed = std::min(adaptive_.speed,.5);
      adaptive_.turn = std::min(adaptive_.turn,.5);
      cmd.linear.x *= .5;
      cmd.angular.z *= .5;
    }
    const int64_t now_ms = steadyMs();
    core::VelocityShaper next;
    core::WheelEnvelope wheels;
    geometry_msgs::Twist previous_output;
    {
      std::lock_guard<std::mutex> lk(output_mu_);
      if (gen != motion_generation_.load()) return;
      next = velocity_shaper_;
      wheels = wheels_;
      previous_output = last_published_cmd_;
    }
    const int64_t prev_ms = last_cmd_steady_ms_.load();
    const double dt = prev_ms > 0
      ? std::max(1e-3, std::min(0.5, static_cast<double>(now_ms - prev_ms) / 1000.0))
      : 0.1;
    last_cmd_stamp_ = now;
    if (adaptive_.severity>0) {
      cmd.linear.x = adaptive_.ramp(cmd.linear.x,previous_output.linear.x,max_accel_x_,dt);
      cmd.angular.z = adaptive_.ramp(cmd.angular.z,previous_output.angular.z,max_accel_theta_,dt);
    }
    core::VelocityCommand shaped =
      next.shape(toCoreVelocity(cmd), dt);
    if (constraint_.active()) {
      auto request=toRosTwist(shaped);
      projectProcessCommand(request);
      shaped=toCoreVelocity(request);
    }
    if (wheel_dynamics_) {
      auto request = toRosTwist(shaped);
      wheels.project(track_, wheel_limit_, wheel_accel_, wheel_jerk_, dt,
                     request.linear.x, request.angular.z);
      shaped = toCoreVelocity(applySpeedLimit(request));
    }
    if (adaptive_.severity>0) {
      const double v = max_velocity_x_*adaptive_.speed;
      const double w = max_velocity_theta_*adaptive_.turn;
      shaped.linear_x = std::clamp(shaped.linear_x,-v,v);
      shaped.angular_z = std::clamp(shaped.angular_z,-w,w);
    }
    core::VelocityCommand safe_cmd = shaped;
    // 对桩前怼阶段跳过 CBF (充电桩本身在前向安全区内), 但不再跳过
    // SafetyMonitor: applySafety() 仍运行, 只把检测到的充电桩附近的点排除,
    // 这样人/新障碍物进入前方仍会触发 STOP.
    if (!bypass_safety && ensureCbfInitialized()) {
      core::CostmapGrid cm;
      core::ObstacleArray obs;
      {
        std::lock_guard<std::mutex> cl(cbf_mu_);
        cm = cbf_costmap_;
        obs = cbf_obstacles_;
      }
      if (!cm.data.empty()) {
        std::lock_guard<std::mutex> fl(cbf_filter_mu_);
        safe_cmd = cbf_filter_.filter(toCorePose(current_pose_), shaped, cm, obs, dt);
      }
    }
    // Partition speed limits are checked again after shaping: smoother history
    // must not carry a higher speed into a newly entered slow zone.
    geometry_msgs::Twist shaped_ros = applySpeedLimit(toRosTwist(safe_cmd));
    core::limitWheels(track_, wheel_limit_, shaped_ros.linear.x, shaped_ros.angular.z);
    snapshotScan();
    // Limit the velocity actually sent, including residual motion from shaping.
    const double before_clearance = shaped_ros.linear.x;
    if (limit_clearance && !teleopActive()) shaped_ros = applyClearanceSpeedLimit(shaped_ros);
    geometry_msgs::Twist out = applySafety(shaped_ros, teleopActive(), bypass_safety);
    // 近障限速把线速度压零后，MPPI 仍可能留下一个很小的角速度（如 0.04rad/s），
    // 低于底盘死区/运动响应看门狗阈值，机器人实际上不动；旧条件要求角速度 <1e-4，
    // 因此不会进入 CLEARANCE_STOP，也不会触发倒车恢复，表现为原地卡死。
    const double clearance_angular_deadband =
        std::max(0.06, std::abs(deadband_velocity_w_));
    if (std::abs(before_clearance) >= 1e-3 && shaped_ros.linear.x == 0.0 &&
        std::abs(out.angular.z) < clearance_angular_deadband && !last_safety_hard_stop_) {
      out = geometry_msgs::Twist();
      last_safety_state_ = "CLEARANCE_STOP";
      last_safety_scale_ = 0.0;
      last_safety_hard_stop_ = true;
    }
    if (sample_used_ && (out.linear.x || out.angular.z)) {
      std::lock_guard<std::mutex> lk(controller_mu_);
      auto * mppi = dynamic_cast<controllers::MppiController *>(activeController());
      if (!mppi || !controllers::MppiSampler::clear(*mppi,toCorePose(current_pose_),
                                                   toCoreVelocity(out),mppi_ttl_)) {
        out = geometry_msgs::Twist();
        last_safety_hard_stop_ = true;
        last_safety_state_ = "SAMPLE_BLOCKED";
        last_safety_scale_ = 0;
      }
    }
    // Final veto sees the actual output, including shaper history, CBF,
    // clearance and wheel limits. It may only remove motion.
    if (constraint_.active() && !teleopActive() && !constraint_->accepts(toCoreVelocity(out))) {
      ROS_WARN_THROTTLE(.5,"[constraint] veto v=%.3f w=%.3f kmax=%.3f joint=%.3f pending=%zu",
        out.linear.x,out.angular.z,constraint_->curvatureLimit(),constraint_->jointAngle(),
        constraint_->pending());
      if (constraint_blocked_.isZero()) constraint_blocked_=now;
      out=geometry_msgs::Twist();
      last_safety_hard_stop_=true;
      last_safety_state_="KINEMATIC_STOP";
      last_safety_scale_=0;
    } else if (constraint_.active() && (out.linear.x || out.angular.z)) {
      constraint_blocked_=ros::Time();
    }
    if (constraint_.active() && (out.linear.x || out.angular.z)) {
      // Include the wider pickup assembly even on an App-supplied route.
      core::Costmap local{};
      core::Path arc;
      auto p=toCorePose(current_pose_);
      arc.points.emplace_back(p);
      for (int i=0;i<6;++i) {
        const double a=p.theta+.05*out.angular.z;
        p.x+=.1*out.linear.x*std::cos(a);
        p.y+=.1*out.linear.x*std::sin(a);
        p.theta+=.1*out.angular.z;
        arc.points.emplace_back(p);
      }
      if (!currentLiveGrid(local) || !pathFootprintClear(arc,nullptr,nullptr,&local)) {
        out=geometry_msgs::Twist();
        last_safety_hard_stop_=true;
        last_safety_scale_=0;
        last_safety_state_="PROCESS_FOOTPRINT_STOP";
      }
    }
    if (coverage_active_ && (out.linear.x || out.angular.z)) {
      auto p = toCorePose(current_pose_);
      for (int i=0; i<6; ++i) {
        const double mid = p.theta+.05*out.angular.z;
        const core::Pose2D q(p.x+.1*out.linear.x*std::cos(mid),
          p.y+.1*out.linear.x*std::sin(mid),p.theta+.1*out.angular.z);
        if (!coverage_grid_.sweptClear(p,q)) {
          out = geometry_msgs::Twist();
          last_safety_hard_stop_ = true;
          last_safety_state_ = "BODY_BLOCKED";
          last_safety_scale_ = 0;
          break;
        }
        p = q;
      }
    }
    std::string reason;
    int code = 0;
    const auto checked = ros::Time::now();
    const bool valid = !last_odom_stamp_.isZero() && last_odom_stamp_ <= checked &&
      (checked-last_odom_stamp_).toSec() <= odom_timeout_ &&
      (!action_interface_active_ || (mb_ && mb_->hasGoal(action_goal_.request_id))) &&
      sensorFailSafe(reason, code);
#ifdef ROSIWIT_NAV_STALL_TEST
    stalls_.beforeOutput();  // state_mu_ held, output_mu_ still free
#endif
    {
      std::lock_guard<std::mutex> lk(output_mu_);
      const auto published = steadyMs();
      if (gen != motion_generation_.load()) return; // watchdog already published zero
      if (!valid || pose_jump_pending_.load() ||
          odom_receive_ms_ <= watchdog_cutoff_ms_ ||
          ((require_scan_ || (safety_enabled_ && safety_fail_safe_on_timeout_)) &&
           tick_scan_ms_ <= watchdog_cutoff_ms_) ||
          published-odom_receive_ms_ > odom_timeout_*1000 ||
          (require_scan_ && published-tick_scan_ms_ > scan_timeout_*1000) ||
          (safety_enabled_ && safety_fail_safe_on_timeout_ &&
           published-tick_scan_ms_ > safety_source_timeout_*1000) ||
          (voxel_enabled_ && require_cloud_ && (tick_cloud_ms_ <= watchdog_cutoff_ms_ ||
            published-tick_cloud_ms_ > cloud_timeout_*1000)) ||
          tick_layout_ != layout_revision_.load() || tick_layout_ != built_layout_.load() ||
          tick_layout_ != local_layout_.load() ||
          !core::freshCommand(gen, motion_generation_.load(), tick_start_ms_, published, velocity_timeout_)) {
        out = geometry_msgs::Twist();
        last_safety_hard_stop_ = true;
        last_safety_state_ = "STALE";
        last_safety_scale_ = 0;
      }
      if (last_safety_hard_stop_) next.reset();
      else next.reconcile(toCoreVelocity(out));
      velocity_shaper_ = next;
      if (wheel_dynamics_) wheels_.applied(track_, dt, out.linear.x, out.angular.z);
      cmd_vel_pub_.publish(out);
      if (mb_) mb_->publishCmdVel(out);
      last_published_cmd_ = out;
      last_published_nonzero_ = out.linear.x != 0 || out.angular.z != 0;
      last_cmd_input_zero_ = std::fabs(cmd_in.linear.x)<1e-3 && std::fabs(cmd_in.angular.z)<1e-3;
      last_cmd_steady_ms_.store(published);
    }
    if (auto * controller = activeController()) controller->appliedCommand(toCoreVelocity(out), dt);
    if (motion_metrics_enabled_) {
      core::MotionSample sample;
      sample.t = now.toSec();
      sample.pose = toCorePose(current_pose_);
      sample.cmd = toCoreVelocity(out);
      const size_t idx = controller_strategy_
        ? controller_strategy_->getCurrentWaypointIndex() : 0;
      if (!current_core_path_.points.empty() && idx < current_core_path_.points.size()) {
        sample.ref_v = current_core_path_.points[idx].velocity_x;
        sample.has_ref = true;
      }
      motion_metrics_.add(sample);
    }
  }

  // Independent steady-clock watchdog: never waits for state_mu_, planner,
  // map locks, TF or disk.  A single short output critical section publishes
  // zero and advances the motion epoch so late old commands cannot revive.
  void commandWatchdogLoop()
  {
    while (!command_watchdog_stop_.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      if (velocity_timeout_ <= 0.0) { continue; }
      const int64_t last_ms = last_cmd_steady_ms_.load();
      if (last_ms <= 0) { continue; }
      const int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      if (static_cast<double>(now_ms - last_ms) / 1000.0 < velocity_timeout_) continue;
      std::lock_guard<std::mutex> olk(output_mu_);
      if (!last_published_nonzero_) continue;
      const int64_t last_ms2 = last_cmd_steady_ms_.load();
      if (static_cast<double>(now_ms - last_ms2) / 1000.0 < velocity_timeout_) continue;
      ++motion_generation_;
      watchdog_cutoff_ms_ = now_ms;
      velocity_shaper_.reset();
      wheels_.reset();
      geometry_msgs::Twist zero;
      cmd_vel_pub_.publish(zero);
      if (mb_) { mb_->publishCmdVel(zero); }
      last_published_cmd_ = zero;
      last_published_nonzero_ = false;
      last_cmd_input_zero_ = true;
    }
  }

  void buildBodyPolygon()
  {
    body_polygon_.clear();
    // 必须用 monitor 建停障区用的**同一份**轮廓 (safety_footprint_poly_, 未内缩),
    // 不能用 configured_footprint_ (已按 footprint_shrink 内缩 2cm): 否则车身排除框
    // 比停障框小一圈, 自身回波正好落在那条缝里 -> stop_count 恒超阈值 -> 永久 STOP
    // (2026-11-03 实测: 37 点 @ base x=0.600 = 停障框前沿, body 框右边界只有 0.58,
    //  结果每拍 cmd_vel 被清零, 机器人一步都不动, 恢复也永远 "spin blocked")。
    const core::Footprint fp_from_param = toPolygon(safety_footprint_poly_);
    const core::Footprint & bfp =
      fp_from_param.size() >= 3 ? fp_from_param : configured_footprint_;
    if (bfp.size() < 3) { return; }
    double x0 = bfp[0].first;
    double x1 = x0;
    double y0 = bfp[0].second;
    double y1 = y0;
    for (const auto & p : bfp) {
      x0 = std::min(x0, p.first);
      x1 = std::max(x1, p.first);
      y0 = std::min(y0, p.second);
      y1 = std::max(y1, p.second);
    }
    // Self echoes only. Adding the braking envelope here masks real obstacles.
    const double m = std::max(0.0, safety_body_margin_);
    body_polygon_ = {{x0 - m, y0 - m}, {x1 + m, y0 - m}, {x1 + m, y1 + m}, {x0 - m, y1 + m}};
    ROS_INFO("[safety] body exclusion box x[%.2f, %.2f] y[%.2f, %.2f] (margin %.2f)",
             x0 - m, x1 + m, y0 - m, y1 + m, m);
  }

  void configureSafetyLayer()
  {
    core::SafetyMonitorConfig cfg;
    cfg.enabled = safety_enabled_;
    cfg.stop_enabled = safety_enabled_;
    cfg.slowdown_enabled = safety_slowdown_enabled_;
    // Filtering twice could drop a valid obstacle that moved inside the
    // body mask between acquisition and the decision-time transform.
    if (!scan_self_filter_enabled_) cfg.body_polygon = body_polygon_;
    cfg.stop_polygon = toPolygon(safety_stop_poly_);
    cfg.stop_polygon_backward = toPolygon(safety_back_poly_);
    cfg.stop_polygon_rotation = toPolygon(safety_rot_poly_);
    cfg.stop_max_points = safety_stop_max_points_;
    cfg.slowdown_polygon = toPolygon(safety_slow_poly_);
    cfg.slowdown_max_points = safety_slowdown_max_points_;
    cfg.slowdown_ratio = safety_slowdown_ratio_;
    cfg.approach_enabled = safety_approach_enabled_;
    cfg.time_before_collision = safety_time_before_collision_;
    cfg.simulation_time_step = 0.1;
    cfg.footprint = toPolygon(safety_footprint_poly_);
    // 旋转区用扫掠圆: 半径 = 车体最远顶点 + 余量 (矩形会在对角方向多判 0.3m+)
    if (safety_rotation_radius_margin_ > 0.0 && configured_footprint_.size() >= 3) {
      double r = 0.0;
      for (const auto & v : configured_footprint_) {
        r = std::max(r, std::hypot(v.first, v.second));
      }
      cfg.stop_radius_rotation = r + safety_rotation_radius_margin_;
      ROS_INFO("[safety] rotation zone = circle r=%.2f (swept %.2f + margin %.2f)",
               cfg.stop_radius_rotation, r, safety_rotation_radius_margin_);
    }
    cfg.stop_trigger_frames = safety_stop_trigger_frames_;
    cfg.stop_release_frames = safety_stop_release_frames_;
    cfg.slowdown_trigger_frames = safety_slowdown_trigger_frames_;
    cfg.slowdown_release_frames = safety_slowdown_release_frames_;
    cfg.dynamic_geometry = safety_dynamic_geometry_;
    // 可选: 更严格的扫掠区 (nav2 collision_monitor 不做这件事, 默认关)
    cfg.swept_geometry = safety_swept_geometry_;
    cfg.brake_decel = safety_brake_decel_;
    cfg.reaction_time = safety_reaction_time_;
    cfg.stop_margin = safety_stop_margin_;
    cfg.side_margin = safety_side_margin_;
    cfg.turn_margin = safety_turn_margin_;
    cfg.slowdown_extra = safety_slowdown_extra_;
    cfg.slowdown_lookahead = safety_slowdown_lookahead_;
    cfg.scale_slew_rate = safety_scale_slew_rate_;
    cfg.scale_dt = safety_scale_dt_;
    safety_monitor_.configure(cfg);
    ROS_INFO("[safety] zones: stop_fwd=%zu stop_back=%zu stop_rot=%zu slowdown=%zu "
             "hysteresis=%d/%d body=%zu",
             cfg.stop_polygon.size(), cfg.stop_polygon_backward.size(),
             cfg.stop_polygon_rotation.size(), cfg.slowdown_polygon.size(),
             cfg.stop_trigger_frames, cfg.stop_release_frames, cfg.body_polygon.size());
  }

  bool teleopActive() const
  {
    if (teleop_topic_.empty() || teleop_stamp_.isZero()) { return false; }
    return (ros::Time::now() - teleop_stamp_).toSec() < teleop_timeout_;
  }

  void teleopCallback(const geometry_msgs::Twist::ConstPtr & msg)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    teleop_cmd_ = *msg;
    teleop_stamp_ = ros::Time::now();
  }

  void movebaseCancelCallback(const std::string & id)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    if (!action_interface_active_ || id != action_goal_.request_id) return;
    ROS_INFO("[movebase_iface] 取消当前导航");
    // 以前这里不写 /goal_status: 取消后状态永远停在 ACCEPTED, 上位机按它判状态会误判。
    setGoalStatus("CANCELED");
    stopNavigation();
    clearActionState();
  }

  // ---- 位姿历史: 安全层要把"扫描时刻"的点云换到 base 系 ----
  struct PoseSample { ros::Time t; double x, y, yaw; };
  std::deque<PoseSample> pose_hist_;
  bool scan_geom_logged_ = false;

  void recordPoseSample(const ros::Time & t)
  {
    std::lock_guard<std::mutex> hist_lk(pose_hist_mu_);
    PoseSample s;
    s.t = t;
    s.x = current_pose_.pose.position.x;
    s.y = current_pose_.pose.position.y;
    s.yaw = yawFromQuat(current_pose_.pose.orientation);
    pose_hist_.push_back(s);
    while (!pose_hist_.empty() && (t - pose_hist_.front().t).toSec() > 3.0) {
      pose_hist_.pop_front();
    }
  }

  /// 取 t 时刻(或之前最近)的位姿; 找不到返回 false。
  bool poseAt(const ros::Time & t, double & x, double & y, double & yaw) const
  {
    std::lock_guard<std::mutex> hist_lk(pose_hist_mu_);
    for (auto it = pose_hist_.rbegin(); it != pose_hist_.rend(); ++it) {
      if (it->t <= t) { x = it->x; y = it->y; yaw = it->yaw; return true; }
    }
    return false;
  }

  core::ActionTaskCommand toTaskCommand(const movebase::Decoded & decoded,
                                        const core::Pose2D & target) const
  {
    core::ActionTaskCommand command;
    switch (decoded.command) {
      case movebase::Command::SINGLE_POINT:
        command.kind = core::ActionKind::NAVIGATE;
        command.final_rotate = true;   // 单点导航到位后对齐目标航向
        command.final_yaw = target.theta;
        // 单点导航规则 (APP 协议): 目标 = path[0]; 若存在 path[1], 目标朝向 = p0->p1.
        // 内联两点路径的 theta 常常是 0(未填), 所以这里强制用 p0->p1 的方向;
        // 文件路径分支在 startActionNavigation 里同样按 tail[0]->tail[1] 计算.
        if (final_yaw_from_next_point_ && action_goal_.tracking_path.size() >= 2) {
          const size_t last_pair = action_goal_.tracking_path.size() - 2;
          const size_t i0 = std::min<size_t>(
            static_cast<size_t>(std::max<long>(0, action_goal_.path_index)), last_pair);
          const core::Pose2D & a = action_goal_.tracking_path[i0];
          const core::Pose2D & b = action_goal_.tracking_path[i0 + 1];
          const double dx = b.x - a.x;
          const double dy = b.y - a.y;
          if (std::hypot(dx, dy) > 1e-3) {
            command.final_yaw = std::atan2(dy, dx);
            ROS_INFO("[movebase_iface] final_yaw 取 p%d->p%d 方向 = %.1fdeg (app theta=%.1fdeg)",
                     static_cast<int>(i0), static_cast<int>(i0 + 1),
                     command.final_yaw * 57.2957795, target.theta * 57.2957795);
          }
        }
        break;
      case movebase::Command::TWO_POINTS:
        command.kind = core::ActionKind::NAVIGATE;
        // 两点导航历史上只保证"到点", 不对齐末端航向 -> 若最后一段是倒车/大角度切入,
        // 到点时车头可能是反的 (实测 2026-10-31: 末端 yaw 与目标差 ~180°)。
        // 用参数控制: 打开后到点再原地对齐到目标位姿的 yaw。
        command.final_rotate = two_point_final_rotate_;
        command.final_yaw = target.theta;
        break;
      case movebase::Command::FOLLOW_PATH:
        command.kind = core::ActionKind::FOLLOW_PATH;
        break;
      case movebase::Command::ROTATE_180:
        command.kind = core::ActionKind::ROTATE;
        command.rotate_angle = M_PI;
        break;
      case movebase::Command::BACK_OFF:
        command.kind = core::ActionKind::BACK_OFF;
        command.back_distance = decoded.back_distance;
        break;
      default:
        command.kind = core::ActionKind::IDLE;
        break;
    }
    return command;
  }

  void movebaseGoalCallback(const movebase::Goal & goal)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    if (!mb_ || !mb_->hasGoal(goal.request_id)) return;
    ROS_INFO("[movebase_iface] 收到 navi_cmd=%d vel=%.2f poses=%zu file='%s' "
             "path_segment_index=%ld path_index=%ld",
             goal.navi_cmd, goal.robot_vel, goal.tracking_path.size(),
             goal.file_path.c_str(), goal.path_segment_index, goal.path_index);
    // 把起点/终点打出来: 只有这样才能区分"APP 让车去远处"和"APP 发了个原地目标"
    // (实测 2026-10-31: 连续几条 navi_cmd 都在同一个点 '到达', 车其实没动)。
    if (!goal.tracking_path.empty()) {
      const core::Pose2D & s = goal.tracking_path.front();
      const core::Pose2D & t = goal.tracking_path.back();
      ROS_INFO("[movebase_iface]   path[0]=(%.2f,%.2f,yaw=%.1fdeg) path[last]=(%.2f,%.2f,yaw=%.1fdeg)",
               s.x, s.y, s.theta * 57.2957795, t.x, t.y, t.theta * 57.2957795);
    }

    // actionlib 在收到新 goal 前会先触发 preempt; 这里再清一次, 保证状态干净.
    if (task_active_ || planning_active_ || is_navigating_) stopNavigation();
    clearActionState();
    action_interface_active_ = true;
    action_traveled_.clear();
    action_goal_ = goal;
    action_goal_.single_point_use_last_pose = single_point_use_last_pose_;
    action_cmd_ = movebase::decodeGoal(action_goal_);

    if (!action_cmd_.valid || !action_cmd_.supported) {
      ROS_WARN("[movebase_iface] navi_cmd=%d 当前核心不支持或参数非法, 回 result=%d",
               goal.navi_cmd, action_cmd_.reject_result);
      finishTask(action_cmd_.reject_result, "REJECTED");
      return;
    }
    if (action_cmd_.command == movebase::Command::CANCEL) {
      stopNavigation();
      finishTask(movebase::RESULT_SUCCESS, "CANCELED");   // 结果码是老契约, 状态串要如实
      return;
    }

    if (!updateCurrentPose()) {
      ROS_ERROR("[movebase_iface] 获取坐标失败");
      failTask(movebase::RESULT_POSE_ERROR, "FAILED_POSE");
      return;
    }
    if (!current_map_) {
      ROS_ERROR("[movebase_iface] 全局地图未就绪");
      failTask(movebase::RESULT_GLOBAL_MAP_ERROR, "FAILED_MAP");
      return;
    }

    task_active_ = true;
    action_traveled_.push_back(current_pose_);
    action_speed_ = action_cmd_.speed > 0.01 ? action_cmd_.speed : movebase_default_speed_;
    if (action_speed_ > max_velocity_x_) {
      ROS_WARN("[movebase_iface] 请求速度 %.2f 超过上限, 收敛到 %.2f",
               action_speed_, max_velocity_x_);
      action_speed_ = max_velocity_x_;
    }
    if (controller_strategy_) {
      controller_strategy_->setVelocityLimit(action_speed_, max_velocity_theta_);
    }

    switch (action_cmd_.command) {
      case movebase::Command::SINGLE_POINT:
      case movebase::Command::TWO_POINTS:
        startActionNavigation();
        break;
      case movebase::Command::FOLLOW_PATH:
        startActionFollowPath();
        break;
      case movebase::Command::ROTATE_180:
        startActionRotate();
        break;
      case movebase::Command::BACK_OFF:
        startActionBackOff();
        break;
      case movebase::Command::DOCKING:
        startActionDocking();
        break;
      case movebase::Command::UNDOCKING:
        startActionUndocking();
        break;
      case movebase::Command::COVERAGE:
        startActionCoverage();
        break;
      default:
        failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PLAN");
        break;
    }
  }

  void startActionNavigation()
  {
    core::Pose2D target = action_cmd_.target;

    // 单点命令的 file_path 分支: 取 [path_segment_index][path_index].
    if (action_cmd_.use_file) {
      std::vector<std::vector<core::Pose2D>> segments;
      std::string error;
      if (!movebase::loadPathFile(action_goal_.file_path, segments, &error)) {
        ROS_ERROR("[movebase_iface] 加载路径文件失败: %s", error.c_str());
        failTask(movebase::RESULT_FILE_ERROR, "FAILED_FILE");
        return;
      }
      if (segments.empty()) {
        failTask(movebase::RESULT_FILE_ERROR, "FAILED_FILE");
        return;
      }
      const size_t seg = std::min<size_t>(
        static_cast<size_t>(action_cmd_.path_segment_index), segments.size() - 1);
      const std::vector<core::Pose2D> tail =
        movebase::slicePath(segments[seg], action_cmd_.path_index);
      if (tail.empty()) {
        failTask(movebase::RESULT_FILE_ERROR, "FAILED_FILE");
        return;
      }
      target = tail.front();
      // 单点导航规则: 目标点 = path[0], 目标朝向 = path[0]->path[1] 的方向.
      // 文件里每个点只有 x/y (theta 由 fillPathYaw 估算), 这里按剩余路径的
      // 前两点再显式算一次, 保证"到点后车头沿路径前进方向".
      if (tail.size() >= 2) {
        const double dx = tail[1].x - tail[0].x;
        const double dy = tail[1].y - tail[0].y;
        if (std::hypot(dx, dy) > 1e-3) { target.theta = std::atan2(dy, dx); }
      }
    }

    const core::Pose2D start = action_cmd_.has_start
      ? action_cmd_.start : toCorePose(current_pose_);
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = map_frame_;
    goal.header.stamp = ros::Time::now();
    goal.pose.position.x = target.x;
    goal.pose.position.y = target.y;
    goal.pose.position.z = 0.0;
    goal.pose.orientation = quatFromYaw(target.theta);

    const core::Pose2D * start_override = action_cmd_.has_start ? &action_cmd_.start : nullptr;
    // 两点导航的起点由调用方给定, 与车头朝向无关, 不做起步原地旋转.
    const bool allow_initial_rotate =
      (action_cmd_.command == movebase::Command::SINGLE_POINT);
    // ★ 最终朝向必须在**规划时**就定下来, 而不是到位后再原地转:
    //   Hybrid A* 的状态含 θ (goal 接受判据 dtheta<=0.45rad, 且末点 pose 直接
    //   吸附到 goal), 所以把 final_yaw 塞进 goal.orientation, 路径会自己收尾到
    //   目标朝向; 否则会先按 app 给的 theta(=0) 规划, 到位后再原地转 180°
    //   (实测 2026-10-31: 15 s 原地旋转)。
    core::ActionTaskCommand task_cmd = toTaskCommand(action_cmd_, target);
    if (task_cmd.final_rotate) {
      target.theta = task_cmd.final_yaw;
      goal.pose.orientation = quatFromYaw(task_cmd.final_yaw);
    }
    beginNavigationTask(goal, task_cmd, start,
                        allow_initial_rotate, start_override, action_speed_);
  }

  // 清洁路径是"往返"式 (车道间距 0.46m, 尽头 180° 折返), 但 Path 里没有
  // "同一位置连续点"的旋转段 —— executeRotationSegment() 靠这种点识别原地
  // 旋转, 没有就永远不触发, 控制器只能自己猜掉头方向 (实车 22:42 在车道尽头
  // 冲出路径 1.8m, 又转不回来). 这里按几何方向重算每点朝向, 并在折返点插入
  // 一段原地旋转 (同一位置, theta 从入向渐变到出向).
  static void insertCuspRotationSegments(std::vector<core::Pose2D> & path)
  {
    const size_t n = path.size();
    if (n < 4) { return; }
    // App 路径的 theta 不可靠, 一律按几何方向重算.
    for (size_t i = 0; i + 1 < n; ++i) {
      const double dx = path[i + 1].x - path[i].x;
      const double dy = path[i + 1].y - path[i].y;
      if (std::hypot(dx, dy) > 1e-4) { path[i].theta = std::atan2(dy, dx); }
    }
    path[n - 1].theta = path[n - 2].theta;

    std::vector<core::Pose2D> out;
    out.reserve(n + 16);
    size_t i = 0;
    while (i < n) {
      // 前视 0.8m 的路径方向变化: 往返式路径的掉头是半径 ~0.23m 的半圆,
      // 相邻点只转 ~10°, 单点判定抓不到, 必须按 0.8m 弧长累计.
      size_t j = i + 1;
      double acc = 0.0;
      while (j + 1 < n && acc < 0.8) {
        acc += std::hypot(path[j + 1].x - path[j].x, path[j + 1].y - path[j].y);
        ++j;
      }
      const double turn = normalizeAngle(path[j].theta - path[i].theta);
      if (j <= i + 1 || std::fabs(turn) < 2.6) {
        out.push_back(path[i]);
        ++i;
        continue;
      }
      // 弧顶 = 离入口最远的点: 先把车开到车道尽头, 再原地掉头.
      size_t apex = i;
      double best = -1.0;
      for (size_t k = i; k <= j; ++k) {
        const double dd = std::hypot(path[k].x - path[i].x, path[k].y - path[i].y);
        if (dd > best) { best = dd; apex = k; }
      }
      for (size_t k = i; k < apex; ++k) { out.push_back(path[k]); }
      const int steps = std::max(3, static_cast<int>(std::ceil(std::fabs(turn) / 0.35)));
      for (int k = 0; k <= steps; ++k) {
        core::Pose2D q = path[apex];
        q.theta = normalizeAngle(path[i].theta + turn * (static_cast<double>(k) / steps));
        out.push_back(q);
      }
      ROS_INFO("[movebase_iface] 折返点 (%.2f,%.2f): 插入原地掉头 %.0f°",
               path[apex].x, path[apex].y, std::fabs(turn) * 180.0 / M_PI);
      i = j + 1;
    }
    if (out.empty() || out.back().x != path[n - 1].x || out.back().y != path[n - 1].y) {
      out.push_back(path[n - 1]);
    }
    path.swap(out);
  }

  // 往返式清洁路径的 180° 折返执行方式: **沿原线倒车**.
  // 取第一段直线到折返点, 再把这段原样倒着走回去 (几何不变, 只是顺序相反)。
  // 返回每个点是否倒车; path 的 theta 统一是【车头朝向】(倒车段也保持原朝向)。
  //
  // 为什么不是原地掉头: 车长 0.906m, 外接圆 1.454m; 走廊 1.52m, 居中余量仅 3cm,
  // 物理上不可行 (2026-11-04 实车: 原地转把前角扫进墙 -> 定位丢失)。
  // 为什么不是三点掉头: 需要额外一整套状态机, 且 0.46m 车道间距下收益有限。
  static std::vector<char> buildBackAndForthPath(std::vector<core::Pose2D> & path)
  {
    const size_t n = path.size();
    std::vector<char> reverse(n, 0);
    if (n < 6) { return reverse; }

    // 1) 按几何方向重算每点朝向 (App 的 theta 不可靠)
    for (size_t i = 0; i + 1 < n; ++i) {
      const double dx = path[i + 1].x - path[i].x;
      const double dy = path[i + 1].y - path[i].y;
      if (std::hypot(dx, dy) > 1e-4) { path[i].theta = std::atan2(dy, dx); }
    }
    path[n - 1].theta = path[n - 2].theta;

    // 2) 找折返: 0.8m 弧长内航向变化 > 150°.
    // 只在**恰好一个**折返时把"去程+原路倒回"转成倒车段; 多个折返说明这是
    // 弓字多行路径, 转换会丢掉后面的行段. 多折返直接保持原样(全前进).
    std::vector<size_t> apexes;
    {
      size_t i = 0;
      while (i + 1 < n) {
        size_t j = i + 1;
        double acc = 0.0;
        while (j + 1 < n && acc < 0.8) {
          acc += std::hypot(path[j + 1].x - path[j].x, path[j + 1].y - path[j].y);
          ++j;
        }
        const double turn = normalizeAngle(path[j].theta - path[i].theta);
        if (j > i + 1 && std::fabs(turn) > 2.6) {
          apexes.push_back(j);
          i = j;
        } else {
          ++i;
        }
      }
    }
    if (apexes.empty()) { return reverse; }   // 没有折返: 原样前进
    if (apexes.size() > 1) {
      ROS_WARN("[movebase_iface] 段内有 %zu 个折返, 保持原路径前进 (不做单折返倒车转换)",
               apexes.size());
      return reverse;
    }
    const size_t apex = apexes.front();

    // 3) 0..apex 前进, 然后原路倒回 (车头保持在切线 + 180°)
    double leg_len = 0.0;
    for (size_t k = 1; k <= apex; ++k) {
      leg_len += std::hypot(path[k].x - path[k - 1].x, path[k].y - path[k - 1].y);
    }
    std::vector<core::Pose2D> out;
    out.reserve(apex * 2 + 2);
    std::vector<char> rev_out;
    rev_out.reserve(apex * 2 + 2);
    for (size_t k = 0; k <= apex; ++k) {
      out.push_back(path[k]);
      rev_out.push_back(0);
    }
    for (size_t k = apex; k-- > 0; ) {
      core::Pose2D q = path[k];
      // 倒车段的 theta = **车头朝向** = 原去程切线 (车没转过, 一直朝这个方向).
      // 索引顺序的切线在倒车段是它的反方向, LQR 里 ref_yaw = tangent + π 正好还原.
      q.theta = path[k].theta;
      out.push_back(q);
      rev_out.push_back(1);
    }
    ROS_INFO("[movebase_iface] 折返点 (%.2f,%.2f): 改为原路倒车 (去程 %.1fm)",
             path[apex].x, path[apex].y, leg_len);
    path.swap(out);
    return rev_out;
  }

  // ---- navi_cmd=3 多段执行 ----
  // path.json 的 "path" 是若干段 (延边 / 内部弓字 / 收尾). 厂商节点在一段结束后
  // path_segment_index+1, 用 A* 连到下一段起点继续跟, 只有最后一段才 setSucceeded.
  // 这里按同样语义执行; follow_segments_ 在 startActionFollowPath() 里填入.
  static core::Path corePathFromPoses(const std::vector<core::Pose2D> & poses,
                                      double v_nom)
  {
    core::Path p;
    p.points.reserve(poses.size());
    for (const auto & pose : poses) {
      core::PathPoint pp;
      pp.pose = pose;
      pp.velocity_x = v_nom;
      p.points.push_back(pp);
    }
    return p;
  }

  /// 给路径写一份速度剖面 (曲率/角速度/加减速), 存回每个点的 velocity_x:
  /// 符号保留 (倒车为负), 幅值 = 该点的参考速度. LQR 直接跟随.
  core::TimedTrajectory applySpeedProfile(
      core::Path & path, double vmax, double start_speed = 0.0) const
  {
    if (path.points.size() < 2) { return core::TimedTrajectory(); }
    if (speed_profile_backend_ == "jerk") {
      core::SpeedProfileLimits limits;
      limits.start_speed = start_speed;
      limits.max_v = std::max(0.05, vmax);
      limits.max_accel = std::max(0.10, max_accel_x_);
      limits.max_decel = std::max(0.10, path_max_decel_);
      limits.max_jerk = std::max(0.10, path_max_jerk_);
      limits.max_lat_accel = std::max(0.05, path_max_lat_accel_);
      limits.max_w = std::max(0.05, max_velocity_theta_);
      limits.curvature_window_m = std::max(0.05, path_curvature_window_);
      const core::SpeedProfileResult prof = core::computeSpeedProfile(path, limits);
      if (prof.valid && prof.points.size() == path.points.size()) {
        core::TimedTrajectory traj;
        traj.points.resize(path.points.size());
        for (size_t i = 0; i < path.points.size(); ++i) {
          core::TimedPoint & tp = traj.points[i];
          tp.pose = path.points[i].pose;
          tp.s = prof.points[i].s;
          tp.t = prof.points[i].t;
          tp.v = prof.points[i].v;
          tp.w = prof.points[i].w;
          const double orig = path.points[i].velocity_x;
          if (std::fabs(orig) < 1e-6) {
            path.points[i].velocity_x = 0.0;
            tp.v = 0.0;
            tp.w = 0.0;
            continue;
          }
          // 与 legacy 一致: 保方向下限定 0.12, 倒车段末端的参考航向才不会被翻 180°.
          const double sign = orig > 0.0 ? 1.0 : -1.0;
          const double v = std::fabs(prof.points[i].v);
          path.points[i].velocity_x = sign * v;
          tp.v = sign * v;
          tp.w = sign * v * prof.points[i].kappa;
        }
        traj.duration = prof.duration;
        traj.valid = true;
        return traj;
      }
      ROS_WARN_THROTTLE(2.0, "[speed_profile] jerk backend invalid (%s), fallback legacy",
                        prof.error.c_str());
    }
    core::TrajectoryLimits limits;
    limits.max_v = std::max(0.05, vmax);
    limits.max_accel = std::max(0.10, max_accel_x_);
    limits.max_w = std::max(0.05, max_velocity_theta_);
    limits.max_alpha = std::max(0.10, max_accel_theta_);
    limits.max_lat_accel = std::max(0.05, path_max_lat_accel_);
    const core::TimedTrajectory traj = planners::parameterizeTrajectory(path, limits);
    if (!traj.valid || traj.points.size() != path.points.size()) {
      return core::TimedTrajectory();
    }
    for (size_t i = 0; i < path.points.size(); ++i) {
      const double orig = path.points[i].velocity_x;
      if (std::fabs(orig) < 1e-6) { path.points[i].velocity_x = 0.0; continue; }
      const double sign = orig > 0.0 ? 1.0 : -1.0;
      // 0.12 下限: 倒车段末端 v->0 时也要保住"倒车方向", 否则 LQR 会把参考航向翻 180°.
      const double v = std::max(std::fabs(traj.points[i].v), 0.12);
      path.points[i].velocity_x = sign * v;
    }
    return traj;
  }

  /// 把一段路径变成 FOLLOW_PATH 任务. apply_back_and_forth=true 时按
  /// back_and_forth_enabled_/cusp_rotate_enabled_ 处理折返 (与旧行为一致).
  void beginFollowPath(const core::Path & core_path_in, bool is_last_segment,
                       bool apply_back_and_forth, bool validated_detour = false)
  {
    core::Path core_path = core_path_in;
    if (core_path.points.size() < 2) {
      ROS_ERROR("[movebase_iface] 跟踪路径点数不足 (%zu)", core_path.points.size());
      failTask(movebase::RESULT_POSE_ERROR, "FAILED_POSE");
      return;
    }
    if (apply_back_and_forth && (back_and_forth_enabled_ || cusp_rotate_enabled_)) {
      std::vector<core::Pose2D> poses;
      poses.reserve(core_path.points.size());
      for (const auto & p : core_path.points) { poses.push_back(p.pose); }
      std::vector<char> reverse_flags;
      if (back_and_forth_enabled_) {
        reverse_flags = buildBackAndForthPath(poses);
      } else {
        insertCuspRotationSegments(poses);
      }
      const double v_nom = std::max(0.05, max_velocity_x_);
      core_path.points.clear();
      core_path.points.reserve(poses.size());
      for (size_t i = 0; i < poses.size(); ++i) {
        core::PathPoint pp;
        pp.pose = poses[i];
        const bool rev = i < reverse_flags.size() && reverse_flags[i] != 0;
        pp.velocity_x = rev ? -v_nom : v_nom;
        core_path.points.push_back(pp);
      }
      if (core_path.points.size() < 2) {
        failTask(movebase::RESULT_POSE_ERROR, "FAILED_POSE");
        return;
      }
    }
    // 段路径也做一次 ESDF 居中 + 足迹复核: 之前只有 A*/Hybrid 的规划结果做,
    // app 直接下发的 FOLLOW_PATH 分段会绕过, 窄门/贴墙段存在风险.
    const bool constrained_path=constraint_.active() ||
      (constraint_.enabled() && constrain_follow_ && motion_profile_=="clean");
    if (constrained_path) constraint_.start();
    // FOLLOW_PATH did not necessarily run a global plan. Never inherit a
    // prior task's cleared start, dynamic obstacle snapshot or old map.
    core::Costmap follow_map;
    {
      std::lock_guard<std::mutex> map_lk(map_mu_);
      follow_map = planner_costmap_;
    }
    // A validated detour already includes the live obstacle layer.
    // Re-centering against only the static map could move it back into a hit.
    if (path_centering_enabled_ && !validated_detour) {
      core::CostmapGrid center_grid;
      if (follow_map.grid) center_grid = *follow_map.grid;
      if (!center_grid.data.empty()) {
        core::ObstacleDistance esdf;
        esdf.update(center_grid);
        core::CenteringConfig cc;
        cc.max_shift = path_centering_max_shift_;
        core::Path centered = core_path;
        if (core::centerPathAlongClearance(&centered, esdf, planner_footprint_, cc)) {
          std::string c_why;
          size_t c_bad = 0;
          if (pathFootprintClear(centered, &c_why, &c_bad, &follow_map)) {
            core_path = centered;
          } else {
            ROS_WARN("[movebase_iface] centered path rejected: %s @%zu",
                     c_why.c_str(), c_bad);
          }
        }
      }
    }
    {
      std::string why;
      size_t bad = 0;
      if (!pathFootprintClear(core_path, &why, &bad, &follow_map)) {
        ROS_ERROR("[movebase_iface] FOLLOW_PATH footprint check failed: %s @%zu/%zu",
                  why.c_str(), bad, core_path.points.size());
        failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PATH_FOOTPRINT");
        return;
      }
    }

    if (constrained_path) {
      if (!constraint_.ready() || !constraint_.plan(core_path,{},std::max(.15,goal_tolerance_xy_))) {
        failTask(movebase::RESULT_PLAN_FAILED,"FAILED_CONSTRAINT_PLAN");
        return;
      }
    }
    // 速度剖面: 曲率/角速度/加减速 (参数同速度整形器), 写回 velocity_x.
    const core::TimedTrajectory profile = applySpeedProfile(
        core_path, action_speed_ > 0.01 ? action_speed_ : max_velocity_x_);

    nav_msgs::Path ros_path;
    ros_path.header.frame_id = map_frame_;
    ros_path.header.stamp = ros::Time::now();
    for (const auto & pp : core_path.points) {
      geometry_msgs::PoseStamped stamped;
      stamped.header = ros_path.header;
      stamped.pose.position.x = pp.pose.x;
      stamped.pose.position.y = pp.pose.y;
      stamped.pose.orientation = quatFromYaw(pp.pose.theta);
      ros_path.poses.push_back(stamped);
    }
    // 换路径必须同时刷新 ROS 与 core 两份 (见 2026-11-03 20:34:45 的旧路径坑).
    current_path_ = ros_path;
    current_core_path_ = core_path;
    rotation_tracker_.reset();
    ++path_seq_;   // 作废在途的避障重规划结果
    motion_metrics_.setPath(current_core_path_);

    // 反馈里的段号: 当前正在跑的段 (多段时逐段 +1).
    action_goal_.path_segment_index = static_cast<long>(follow_segment_index_);

    core::ActionTaskCommand task_command;
    task_command.kind = core::ActionKind::FOLLOW_PATH;
    // 中间段不做末端原地对齐: 下一段通常从另一个方向开始, 在这里转过去毫无意义;
    // 最后一段沿用 path_final_rotate_.
    task_command.final_rotate = is_last_segment ? path_final_rotate_ : false;
    task_command.final_yaw = core_path.points.back().pose.theta;
    if (!action_task_.start(task_command, toCorePose(current_pose_),
                            ros::Time::now().toSec())) {
      failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PLAN");
      return;
    }

    if (controller_strategy_) {
      std::lock_guard<std::mutex> cl(controller_mu_);
      controller_strategy_->setPath(current_core_path_);
      if (profile.valid) { controller_strategy_->setTrajectory(profile); }
    }
    global_path_pub_.publish(current_path_);

    planning_active_ = false;
    is_navigating_ = true;
    is_paused_ = false;
    m_need_initial_rotate_ = false;
    ROS_INFO("[movebase_iface] 开始跟踪路径: 段 %zu/%zu, %zu 点, %.2f m%s",
             follow_segment_index_ +
                 static_cast<size_t>(follow_segments_.empty() ? 0 : 1),
             follow_segments_.empty() ? 1 : follow_segments_.size(),
             current_path_.poses.size(),
             movebase::pathLength(posesOf(core_path)),
             is_last_segment ? " (最后一段)" : "");
  }

  static std::vector<core::Pose2D> posesOf(const core::Path & path)
  {
    std::vector<core::Pose2D> out;
    out.reserve(path.points.size());
    for (const auto & p : path.points) { out.push_back(p.pose); }
    return out;
  }

  void startActionFollowPath()
  {
    // 沿清洁路径用 path_controller_name (LQR): 贴线精度高, 支持倒车段.
    ensureController(path_controller_name_);
    if (!controller_strategy_) {
      failTask(movebase::RESULT_LOCAL_MAP_ERROR, "FAILED_CONTROLLER");
      return;
    }

    if (action_cmd_.use_file) {
      std::vector<std::vector<core::Pose2D>> segments;
      std::vector<core::Pose2D> map_area;
      std::string error;
      if (!movebase::loadPathFile(action_goal_.file_path, segments, &error, &map_area)) {
        ROS_ERROR("[movebase_iface] 加载路径文件失败: %s", error.c_str());
        failTask(movebase::RESULT_FILE_ERROR, "FAILED_FILE");
        return;
      }
      if (segments.empty()) {
        failTask(movebase::RESULT_FILE_ERROR, "FAILED_FILE");
        return;
      }
      // App cleaning task: navi_cmd=3 path.json 里带 map_area 区域多边形.
      // 新任务从 path_index=0 开始, 优先用导航自己的区域覆盖规划;
      // 规划启动失败 (多边形/起点/覆盖配置异常) 时回退跟踪原 app path.
      if (coverage_use_app_map_area_ && map_area.size() >= 3 &&
          action_cmd_.path_segment_index == 0 && action_cmd_.path_index == 0) {
        action_cmd_.polygon = map_area;
        ROS_INFO("[movebase_iface] app path 含 map_area(%zu 顶点), 转区域自动覆盖规划",
                 map_area.size());
        if (startActionCoverage(/*fallback_to_path=*/true)) {
          return;
        }
        action_cmd_.polygon.clear();
        ROS_WARN("[movebase_iface] 区域覆盖规划启动失败, 回退跟踪 app path");
      }
      follow_segments_ = segments;
      const size_t start = std::min<size_t>(
        static_cast<size_t>(std::max<long>(0, action_cmd_.path_segment_index)),
        segments.size() - 1);
      follow_segment_index_ = start;
      // 整条路径进度: 用**未切片**的原始段点 (app 的 execution_index 就是
      // 这些点串起来的下标).
      follow_progress_.setSegments(segments);
      // path_index 只作用于起始段 (厂商语义), 切片后回写这一段.
      const size_t segment_points_before = follow_segments_[start].size();
      follow_segments_[start] = movebase::slicePath(
        follow_segments_[start], std::max<long>(0, action_cmd_.path_index));
      if (follow_segments_[start].size() < 2) {
        // path_index 落在段末/段外：没有剩余路径可跟踪。旧实现返回
        // RESULT_POSE_ERROR(-1)，业务层会误报 0x30400002“导航侧位姿获取异常”。
        // 没有剩余路径时按“该段已完成”返回成功，而不是伪造定位故障。
        if (segment_points_before > 0 && action_cmd_.path_index >=
            static_cast<long>(segment_points_before) - 1) {
          ROS_INFO("[movebase_iface] path_segment=%zu path_index=%ld 已到段末 (%zu 点)，按该段完成处理",
                   start, action_cmd_.path_index, segment_points_before);
          finishTask(movebase::RESULT_SUCCESS);
          return;
        }
        failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PATH_EMPTY");
        return;
      }
      follow_progress_.beginSegment(
        start, static_cast<size_t>(std::max<long>(0, action_cmd_.path_index)));
      beginFollowPath(corePathFromPoses(follow_segments_[start],
                                        std::max(0.05, max_velocity_x_)),
                      follow_segment_index_ + 1 >= follow_segments_.size(),
                      /*apply_back_and_forth=*/true);
      return;
    }

    follow_segments_.clear();
    follow_segment_index_ = 0;
    // 单段路径 (直接给 tracking_path): 原始点就是 action_goal_.tracking_path,
    // path_index 只影响起点.
    follow_progress_.setSegments({action_goal_.tracking_path});
    follow_progress_.beginSegment(
      0, static_cast<size_t>(std::max<long>(0, action_cmd_.path_index)));
    beginFollowPath(corePathFromPoses(action_cmd_.path, std::max(0.05, max_velocity_x_)),
                    /*is_last_segment=*/true, /*apply_back_and_forth=*/true);
  }

  /// 起一个到"下一段起点"的异步规划 (连接段). 用 hybrid/A* 规划到下一段
  /// 起点的位姿, 目标朝向 = 下一段起始切线 (pending_has_start_override_ 用来
  /// 关掉 plan_goal_yaw_from_bearing_ 的覆盖).
  void startSegmentConnectionPlan()
  {
    if (!task_active_) { return; }
    if (follow_segment_index_ >= follow_segments_.size()) { return; }
    const std::vector<core::Pose2D> & seg = follow_segments_[follow_segment_index_];
    if (seg.size() < 2) {
      failTask(movebase::RESULT_POSE_ERROR, "FAILED_POSE");
      return;
    }
    // 先停车 (硬停), 同时清掉旧的 pending/在途规划; 不动 follow_segments_.
    ensureController(path_controller_name_);
    stopNavigation();

    const core::Pose2D start = toCorePose(current_pose_);
    const core::Pose2D & p0 = seg.front();
    const double goal_yaw = movebase::segmentStartYaw(seg);
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = map_frame_;
    goal.header.stamp = ros::Time::now();
    goal.pose.position.x = p0.x;
    goal.pose.position.y = p0.y;
    goal.pose.orientation = quatFromYaw(goal_yaw);

    pending_goal_ = goal;
    pending_has_start_override_ = true;   // 关掉 bearing 覆盖, 保住目标朝向
    pending_start_override_ = start;
    pending_allow_initial_rotate_ = false;
    segment_connection_active_ = true;
    segment_connection_relaunch_ = false;
    segment_connection_retries_ = 0;
    plan_start_time_ = ros::Time::now().toSec();
    ++plan_generation_;
    planning_active_ = true;
    ROS_INFO("[movebase_iface] 段 %zu 完成 -> 规划到下一段起点 (%.2f, %.2f, yaw=%.1fdeg)",
             follow_segment_index_ + 1, p0.x, p0.y, goal_yaw * 57.2957795);
    if (async_plan_future_.valid()) {
      // 旧规划还在跑: 取消, 让 pollPlanning 丢掉旧结果后重发 (与 startPlanning 一致).
      segment_connection_relaunch_ = true;
      ++plan_cancel_epoch_;
      async_planner_->cancel();
    } else {
      launchPlan();
    }
  }

  /// 连接规划结果: [连接路径] + [下一段], 作为一条 FOLLOW_PATH 交给 LQR.
  void applySegmentConnection(const core::Path & route)
  {
    if (follow_segment_index_ >= follow_segments_.size()) { return; }
    std::vector<core::Pose2D> seg_poses = follow_segments_[follow_segment_index_];
    std::vector<char> reverse_flags;
    if (back_and_forth_enabled_) {
      reverse_flags = buildBackAndForthPath(seg_poses);
    } else if (cusp_rotate_enabled_) {
      insertCuspRotationSegments(seg_poses);
    }
    const double v_nom = std::max(0.05, max_velocity_x_);
    core::Path seg_path;
    seg_path.points.reserve(seg_poses.size());
    for (size_t i = 0; i < seg_poses.size(); ++i) {
      core::PathPoint pp;
      pp.pose = seg_poses[i];
      const bool rev = i < reverse_flags.size() && reverse_flags[i] != 0;
      pp.velocity_x = rev ? -v_nom : v_nom;
      seg_path.points.push_back(pp);
    }
    if (seg_path.points.size() < 2) {
      failTask(movebase::RESULT_POSE_ERROR, "FAILED_POSE");
      return;
    }

    core::Path combined = movebase::composePathConnection(route, seg_path);
    ROS_INFO("[movebase_iface] 连接段 %zu 点 + 段 %zu (%zu 点), 合计 %.2f m",
             route.points.size(), follow_segment_index_ + 1,
             seg_path.points.size(),
             movebase::pathLength(posesOf(combined)));
    beginFollowPath(combined,
                    follow_segment_index_ + 1 >= follow_segments_.size(),
                    /*apply_back_and_forth=*/false);
  }

  /// 当前段完成时调用: 还有下一段就连接/续跟, 否则交回 finishTask.
  bool startNextFollowSegment()
  {
    if (follow_segments_.empty()) { return false; }
    if (follow_segment_index_ + 1 >= follow_segments_.size()) { return false; }
    ++follow_segment_index_;
    const std::vector<core::Pose2D> & seg = follow_segments_[follow_segment_index_];
    if (seg.size() < 2) {
      failTask(movebase::RESULT_POSE_ERROR, "FAILED_POSE");
      return true;
    }
    follow_progress_.beginSegment(follow_segment_index_, 0);
    const double dx = seg.front().x - current_pose_.pose.position.x;
    const double dy = seg.front().y - current_pose_.pose.position.y;
    const double dist = std::hypot(dx, dy);
    if (dist <= std::max(goal_tolerance_xy_, 0.10)) {
      // 下一段起点就在跟前 (闭环/首尾相接): 直接续跟, 不规划.
      ROS_INFO("[movebase_iface] 段 %zu 起点就在 %.2fm 内 -> 直接续跟",
               follow_segment_index_ + 1, dist);
      beginFollowPath(corePathFromPoses(seg, std::max(0.05, max_velocity_x_)),
                      follow_segment_index_ + 1 >= follow_segments_.size(),
                      /*apply_back_and_forth=*/true);
      return true;
    }
    segment_connection_retries_ = 0;
    startSegmentConnectionPlan();
    return true;
  }

  void startActionRotate()
  {
    core::ActionTaskCommand task_command;
    task_command.kind = core::ActionKind::ROTATE;
    const core::Pose2D pose = toCorePose(current_pose_);
    if (!action_task_.start(task_command, pose, ros::Time::now().toSec())) {
      failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PLAN");
      return;
    }
    planning_active_ = false;
    is_navigating_ = true;
    is_paused_ = false;
    m_need_initial_rotate_ = false;
    current_path_.poses.clear();
    global_path_pub_.publish(current_path_);
    ROS_INFO("[movebase_iface] 原地旋转 180°: %.2f -> %.2f",
             pose.theta, action_task_.rotationTarget());
  }

  void startActionBackOff()
  {
    core::ActionTaskCommand task_command;
    task_command.kind = core::ActionKind::BACK_OFF;
    task_command.back_distance = action_cmd_.back_distance;
    if (!action_task_.start(task_command, toCorePose(current_pose_),
                            ros::Time::now().toSec())) {
      failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PLAN");
      return;
    }
    planning_active_ = false;
    is_navigating_ = true;
    is_paused_ = false;
    m_need_initial_rotate_ = false;
    current_path_.poses.clear();
    global_path_pub_.publish(current_path_);
    ROS_INFO("[movebase_iface] 倒车 %.2f m (速度 %.2f m/s)",
             action_cmd_.back_distance, movebase_back_speed_);
  }

  void startActionDocking()
  {
    docking_started_at_ = ros::Time::now();
    dock_contact_stamp_ = ros::Time();
    docking_controller_.start(docking_started_at_.toSec());
    docking_candidate_ = {};
    docking_candidate_stamp_ = ros::Time();
    last_docking_phase_ = core::DockPhase::IDLE;
    docking_push_anchor_valid_ = false;
    docking_active_ = true;
    action_task_.reset();
    planning_active_ = false;
    is_navigating_ = true;
    is_paused_ = false;
    m_need_initial_rotate_ = false;
    current_path_.poses.clear();
    current_core_path_.points.clear();
    global_path_pub_.publish(current_path_);
    ROS_INFO("[movebase_iface] 开始对桩 (等待激光强度识别充电桩)");
  }

  void startActionUndocking()
  {
    const core::UndockPlan plan = core::planUndocking(
      docking_controller_.config(), toCorePose(current_pose_), action_cmd_.target);
    if (!plan.ok) {
      ROS_WARN("[movebase_iface] 退桩目标非法: %s (target %.2f,%.2f yaw=%.1fdeg)",
               plan.error.c_str(), action_cmd_.target.x, action_cmd_.target.y,
               action_cmd_.target.theta * 57.2957795);
      failTask(movebase::RESULT_DOCKING_POSE_ERROR, "FAILED_DOCK_POSE");
      return;
    }
    if (plan.already_reached) {
      ROS_INFO("[movebase_iface] 退桩目标已在 %.2fm 内, 直接完成", plan.distance);
      finishTask(movebase::RESULT_SUCCESS);
      return;
    }
    core::ActionTaskCommand task_command;
    task_command.kind = core::ActionKind::BACK_OFF;
    task_command.back_distance = plan.distance;
    if (!action_task_.start(task_command, toCorePose(current_pose_),
                            ros::Time::now().toSec())) {
      failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PLAN");
      return;
    }
    planning_active_ = false;
    is_navigating_ = true;
    is_paused_ = false;
    m_need_initial_rotate_ = false;
    current_path_.poses.clear();
    global_path_pub_.publish(current_path_);
    ROS_INFO("[movebase_iface] 退桩 %.2f m (速度 %.2f m/s)", plan.distance,
             movebase_back_speed_);
  }

  void dockingControlStep()
  {
    snapshotScan();
    const auto & charger = tick_charger_;
    const auto now = ros::Time::now();
    // Without contact feedback even a good panel detection cannot authorize
    // forward motion. WAIT_PERCEPTION hard-stops and retains the task timeout.
    const bool contact_fresh = dock_contact_stamp_ > docking_started_at_ &&
      dock_contact_stamp_ <= now && (now-dock_contact_stamp_).toSec() <= dock_contact_timeout_ &&
      steadyMs() - dock_contact_ms_ <= 1000.0 * dock_contact_timeout_;
    bool charger_valid = contact_fresh && charger.valid && tick_scan_stamp_ > docking_started_at_ &&
      tick_scan_stamp_ <= now && (now-tick_scan_stamp_).toSec() <= dock_charger_timeout_;
    if (!docking_controller_.target().valid) {
      // Acquire from two independent, consistent post-handoff scans.
      const bool confirmed = charger_valid && docking_candidate_.valid &&
        tick_scan_stamp_ > docking_candidate_stamp_ &&
        (tick_scan_stamp_-docking_candidate_stamp_).toSec() <= dock_charger_timeout_ &&
        std::hypot(charger.x-docking_candidate_.x,charger.y-docking_candidate_.y) <=
          dock_jump_threshold_ * .5 &&
        std::fabs(normalizeAngle(charger.yaw-docking_candidate_.yaw)) <= .15;
      docking_candidate_ = charger_valid ? charger : core::ChargerPose();
      docking_candidate_stamp_ = tick_scan_stamp_;
      charger_valid = confirmed;
    }
    const bool dock_now = contact_fresh && chassis_dock_;
    const core::DockingOutput out = docking_controller_.step(
      toCorePose(current_pose_), charger_valid ? charger : core::ChargerPose(),
      dock_now, ros::Time::now().toSec());
    if (out.phase != last_docking_phase_) {
      ROS_INFO("[movebase_iface] docking phase %d -> %d (charger=%d dock=%d)",
               static_cast<int>(last_docking_phase_), static_cast<int>(out.phase),
               charger_valid ? 1 : 0, dock_now ? 1 : 0);
      last_docking_phase_ = out.phase;
    }
    if (out.finished) {
      if (out.success) {
        ROS_INFO("[movebase_iface] 对桩成功 (底盘 dock 信号置位)");
        finishTask(movebase::RESULT_SUCCESS);
      } else {
        ROS_WARN("[movebase_iface] 对桩失败 result=%d", out.result_code);
        failTask(out.result_code, "FAILED_DOCK_TIMEOUT");
      }
      return;
    }
    if (out.phase == core::DockPhase::WAIT_PERCEPTION) {
      // Zero through the velocity shaper can still leave residual forward motion.
      publishHardStop(false);
      publishActionOutputs();
      return;
    }
    const core::Pose2D dock_pose = toCorePose(current_pose_);
    if (out.phase == core::DockPhase::PUSH) {
      if (!docking_push_anchor_valid_) {
        docking_push_anchor_ = dock_pose;
        docking_push_anchor_valid_ = true;
      } else if (dock_pose.distanceTo(docking_push_anchor_) >
                 std::max(0.4, dock_max_push_distance_)) {
        ROS_WARN("[movebase_iface] 对桩前推超过 %.2fm 仍未收到 dock 信号, 中止",
                 dock_pose.distanceTo(docking_push_anchor_));
        failTask(movebase::RESULT_DOCKING_POSE_ERROR, "FAILED_DOCK_PUSH_DISTANCE");
        return;
      }
    }
    // 相位短暂抖动 (PUSH -> WAIT/APPROACH) 不清零前推锚点: 预算按本次
    // docking_active_ 累计, 防止充电桩检测抖动反复重置距离上限.
    geometry_msgs::Twist cmd;
    cmd.linear.x = out.linear_x;
    cmd.angular.z = out.angular_z;
    publishCommand(cmd, /*limit_clearance=*/false, /*bypass_safety=*/out.bypass_safety);
    recordActionTraveled();
    publishActionOutputs();
  }

  void clearActionState()
  {
    constraint_.stop();
    process_pose_stamp_=ros::Time();
    constraint_blocked_=ros::Time();
    final_rotate_since_ = ros::Time();
    if (coverage_active_) { stopCoverageInternal(); }
    coverage_state_ = "IDLE";
    last_coverage_rate_ = 0.0;
    last_clean_area_ = 0.0;
    docking_active_ = false;
    docking_controller_.reset();
    docking_push_anchor_valid_ = false;
    last_docking_phase_ = core::DockPhase::IDLE;
    task_active_ = false;
    action_interface_active_ = false;
    action_task_.reset();
    // action_goal_/action_cmd_ 可能持有 FOLLOW_PATH/COVERAGE 的整条路径.
    // 任务结束后必须释放, 否则一次异常大 goal 会永久占住内存.
    action_goal_ = movebase::Goal();
    action_cmd_ = movebase::Decoded();
    action_traveled_.clear();
    // 多段路径: 任务结束/取消时释放 (中间段切换不走 clearActionState, 不会误清).
    follow_segments_.clear();
    follow_segment_index_ = 0;
    follow_progress_.clear();
    segment_connection_active_ = false;
    segment_connection_relaunch_ = false;
    segment_connection_retries_ = 0;
    resetRecovery();
    recovery_attempts_ = 0;
    if (controller_strategy_) {
      controller_strategy_->setVelocityLimit(max_velocity_x_, max_velocity_theta_);
    }
  }

  core::IControllerStrategy * activeController() const
  {
    if (coverage_active_ && coverage_controller_) { return coverage_controller_.get(); }
    return controller_strategy_.get();
  }

  core::VelocityCommand trackCommand(core::IControllerStrategy & controller,
                                     const core::Pose2D & pose, const core::VelocityCommand & v) {
    auto * mppi = dynamic_cast<controllers::MppiController *>(&controller);
    if (!mppi || !(mppi_hz_ > 0)) return controller.computeVelocityCommand(pose,v);
    core::VelocityCommand out;
    sample_used_ = true;
    sample_waiting_ = !sampler_.poll(*mppi,pose,v,control_tick_gen_,tick_layout_,
                                     steadyMs(),mppi_hz_,mppi_ttl_,out);
    return out;
  }

  geometry_msgs::Twist coverageCommand()
  {
    if (!coverage_controller_) { return geometry_msgs::Twist(); }
    // worker 会并发给这个实例注入局部代价地图.
    auto velocity = toCoreVelocity(current_velocity_);
    if (coverage_controller_->usesCommandedVelocity()) {
      std::lock_guard<std::mutex> out_lock(output_mu_);
      velocity = toCoreVelocity(last_published_cmd_);
    }
    std::lock_guard<std::mutex> cl(controller_mu_);
    return toRosTwist(trackCommand(*coverage_controller_,toCorePose(current_pose_),velocity));
  }

  double actionProgress() const
  {
    if (coverage_active_) {
      return coverage_grid_.ready() ? coverage_grid_.stats().coverageRate() : 0.0;
    }
    if (coverage_state_ == "DONE" || coverage_state_ == "PARTIAL" || coverage_state_ == "STOPPED") {
      return last_coverage_rate_;
    }
    // 多段路径: app 要的是**整条路径**的进度 (所有段串起来), 不是当前段内的
    // 进度. 以前每换一段 execution_percent 就从 0 重来.
    if (follow_progress_.active() && task_active_ &&
        action_task_.kind() == core::ActionKind::FOLLOW_PATH) {
      return follow_progress_.percent();
    }
    return task_active_ ? action_task_.progress() : 0.0;
  }

  /// 多段 FOLLOW_PATH 的"整条路径进度"是否可用 (反馈里的 execution_index 用它).
  bool followProgressActive() const
  {
    return follow_progress_.active() && task_active_ &&
           action_task_.kind() == core::ActionKind::FOLLOW_PATH &&
           !action_task_.backing();
  }

  void updateFollowProgress()
  {
    if (recovery_stage_ != RecoveryStage::NONE || !follow_progress_.active()) { return; }
    if (!task_active_ && !segment_connection_active_) { return; }
    if (task_active_ && action_task_.kind() != core::ActionKind::FOLLOW_PATH) { return; }
    follow_progress_.update(toCorePose(current_pose_));
  }

  movebase::Feedback actionFeedback() const
  {
    movebase::Feedback feedback;
    feedback.execution_percent = actionProgress();
    feedback.execution_path_segment_index = action_goal_.path_segment_index;
    long ctrl_index = 0;
    if (activeController()) {
      ctrl_index = static_cast<long>(activeController()->getCurrentWaypointIndex());
    }
    // execution_index = 整条多段路径上的下标 (app 拿它显示/断点用).
    // 局部路径切片仍用控制器在**当前路径**上的下标, 两者不能混.
    feedback.execution_index =
      followProgressActive() ? static_cast<long>(follow_progress_.globalIndex()) : ctrl_index;
    if (action_task_.backing()) {
      // 倒车没有路径索引, 用剩余距离的百分比作为下标语义没有意义, 保持 0.
      feedback.execution_index = 0;
    }
    for (const auto & pose : action_traveled_) {
      feedback.execution_path.emplace_back(
        pose.pose.position.x, pose.pose.position.y,
        yawFromQuat(pose.pose.orientation));
    }
    const size_t index = static_cast<size_t>(std::max<long>(0, ctrl_index));
    const size_t limit = std::min(current_path_.poses.size(), index + 200);
    for (size_t i = index; i < limit; ++i) {
      feedback.local_path.emplace_back(
        current_path_.poses[i].pose.position.x,
        current_path_.poses[i].pose.position.y,
        yawFromQuat(current_path_.poses[i].pose.orientation));
    }
    feedback.clean_area = last_clean_area_;
    feedback.navi_state =
      (last_safety_state_ != "PASS" || last_safety_scale_ < 0.999 ||
       (coverage_active_ && coverage_grid_.dynamicCount() > 0)) ? 2 : 1;
    return feedback;
  }

  movebase::Outcome actionOutcome(int result_code) const
  {
    movebase::Outcome outcome;
    outcome.tracking_path_result = result_code;
    outcome.execution_percent = actionProgress();
    outcome.execution_path_segment_index = action_goal_.path_segment_index;
    outcome.clean_area = last_clean_area_;
    if (activeController() && !action_task_.backing()) {
      outcome.execution_index = followProgressActive()
        ? static_cast<long>(follow_progress_.globalIndex())
        : static_cast<long>(activeController()->getCurrentWaypointIndex());
    }
    for (const auto & pose : action_traveled_) {
      outcome.execution_path.emplace_back(
        pose.pose.position.x, pose.pose.position.y,
        yawFromQuat(pose.pose.orientation));
    }
    return outcome;
  }

  // One completion path for /goal_pose and RobotNaviCmdAction.  The action
  // server is only an output adapter; behaviour/state lives in ActionTask.
  void finishTask(int result_code, const std::string & status = "SUCCEEDED")
  {
    if (result_code==movebase::RESULT_SUCCESS && status=="SUCCEEDED" &&
        constraint_.active() && constraint_->pending()) {
      finishTask(movebase::RESULT_NO_PROGRESS,"FAILED_UNCOLLECTED");
      return;
    }
    if (action_interface_active_ && mb_ && mb_->hasGoal(action_goal_.request_id)) {
      mb_->succeed(action_goal_.request_id, actionOutcome(result_code));
    }
    setGoalStatus(status);
    stopNavigation();
    clearActionState();
  }

  void failTask(int result_code, const std::string & status)
  {
    finishTask(result_code, status);
  }

  // 只做"已走过轨迹"的展示采样; 进度/卡死判定在 core::ActionTask.
  void recordActionTraveled()
  {
    if (!task_active_) { return; }
    if (action_traveled_.empty()) {
      action_traveled_.push_back(current_pose_);
      return;
    }
    const auto & last = action_traveled_.back();
    const double moved = std::hypot(
      current_pose_.pose.position.x - last.pose.position.x,
      current_pose_.pose.position.y - last.pose.position.y);
    if (moved > 0.1) {
      action_traveled_.push_back(current_pose_);
      if (action_traveled_.size() > 5000) { action_traveled_.erase(action_traveled_.begin()); }
    }
  }

  void publishActionOutputs()
  {
    if (!action_interface_active_ || !mb_) { return; }
    // footprint 不依赖任务状态: 有订阅者就发, 方便 RViz 在 idle 时也能看到车体轮廓
    mb_->publishFootprints(current_pose_, current_velocity_, movebase_footprint_);
    if (!task_active_) { return; }
    mb_->publishFeedback(action_goal_.request_id, actionFeedback());
    mb_->publishTraveledPath(action_traveled_);

    // 参考点: 当前路径上前视 0.6m 的点 (没路径时用车头前方 0.6m 近似)
    geometry_msgs::PointStamped reference;
    reference.header.frame_id = map_frame_;
    reference.header.stamp = ros::Time::now();
    geometry_msgs::PoseStamped lookahead;
    if (findLookaheadPose(0.6, lookahead)) {
      reference.point = lookahead.pose.position;
    } else {
      const double yaw = yawFromQuat(current_pose_.pose.orientation);
      reference.point.x = current_pose_.pose.position.x + 0.6 * std::cos(yaw);
      reference.point.y = current_pose_.pose.position.y + 0.6 * std::sin(yaw);
    }
    mb_->publishLookahead(reference);

    // 预测路径: 有参考路径时取前方一段, 否则按当前速度外推 1s.
    nav_msgs::Path prediction;
    prediction.header.frame_id = map_frame_;
    prediction.header.stamp = ros::Time::now();
    if (!current_path_.poses.empty() && activeController()) {
      const size_t index = std::min(
        activeController()->getCurrentWaypointIndex(), current_path_.poses.size() - 1);
      const size_t limit = std::min(current_path_.poses.size(), index + 50);
      for (size_t i = index; i < limit; ++i) {
        prediction.poses.push_back(current_path_.poses[i]);
      }
    } else {
      const double yaw = yawFromQuat(current_pose_.pose.orientation);
      for (int i = 0; i <= 10; ++i) {
        geometry_msgs::PoseStamped pose;
        pose.header = prediction.header;
        const double t = 0.1 * i;
        pose.pose.position.x = current_pose_.pose.position.x +
          current_velocity_.linear.x * t * std::cos(yaw);
        pose.pose.position.y = current_pose_.pose.position.y +
          current_velocity_.linear.x * t * std::sin(yaw);
        pose.pose.orientation = quatFromYaw(yaw + current_velocity_.angular.z * t);
        prediction.poses.push_back(pose);
      }
    }
    mb_->publishPredictionPath(prediction);

    if (action_task_.backing()) {
      nav_msgs::Path back_path;
      back_path.header = prediction.header;
      const double yaw = yawFromQuat(current_pose_.pose.orientation);
      for (int i = 0; i <= 10; ++i) {
        geometry_msgs::PoseStamped pose;
        pose.header = back_path.header;
        const double distance = -0.1 * i;  // 10 步 x 0.1m
        pose.pose.position.x = current_pose_.pose.position.x + distance * std::cos(yaw);
        pose.pose.position.y = current_pose_.pose.position.y + distance * std::sin(yaw);
        pose.pose.orientation = current_pose_.pose.orientation;
        back_path.poses.push_back(pose);
      }
      mb_->publishBackOffPath(back_path);
    }
  }

  bool findLookaheadPose(double distance, geometry_msgs::PoseStamped & out) const
  {
    if (!activeController() || current_path_.poses.empty()) { return false; }
    size_t index = std::min(
      activeController()->getCurrentWaypointIndex(), current_path_.poses.size() - 1);
    double accumulated = 0.0;
    for (size_t i = index + 1; i < current_path_.poses.size(); ++i) {
      const auto & prev = current_path_.poses[i - 1].pose.position;
      const auto & cur = current_path_.poses[i].pose.position;
      accumulated += std::hypot(cur.x - prev.x, cur.y - prev.y);
      if (accumulated >= distance) {
        out = current_path_.poses[i];
        return true;
      }
    }
    out = current_path_.poses.back();
    return true;
  }

  // 旋转/倒车的速度指令由算法层给出 primitive, 接口层只负责发出去.
  void publishRotationStep()
  {
    geometry_msgs::Twist cmd;
    cmd.angular.z = action_task_.rotationCommand(toCorePose(current_pose_));
    const double err = normalizeAngle(action_task_.rotationTarget() -
                                      yawFromQuat(current_pose_.pose.orientation));
    const double limit = core::angularBrakeLimit(err, max_accel_theta_,
                                                 1.0/std::max(1.0, controller_frequency_));
    cmd.angular.z = std::clamp(cmd.angular.z, -limit, limit);
    publishCommand(cmd);
    recordActionTraveled();
    publishActionOutputs();
  }

  void publishBackOffStep()
  {
    geometry_msgs::Twist cmd;
    cmd.linear.x = action_task_.backOffCommand();
    publishCommand(cmd);
    recordActionTraveled();
    publishActionOutputs();
  }


  // ==========================================================================
  // 动态覆盖清洁 (navi_cmd=20)
  //   tracking_path = 区域多边形; robot_vel = 最大速度 (<=0 用参数)
  //   宽度/重规划/超时等全部走私有参数; 不新增 action/service.
  // ==========================================================================
  void refreshCoverageMap() {
    const auto & info = current_map_->info;
    auto data = current_map_->data;
    core::LayerConfig cfg;
    cfg.width = info.width;
    cfg.height = info.height;
    cfg.resolution = info.resolution;
    cfg.map_origin_x = info.origin.position.x;
    cfg.map_origin_y = info.origin.position.y;
    {
      std::lock_guard<std::mutex> lk(layers_mu_);
      if (keepout_enabled_) keepout_layer_->stamp(cfg,data);
    }
    coverage_grid_.updateStaticObstacles(data);
    ++coverage_epoch_;
  }

  bool startActionCoverage(bool fallback_to_path = false)
  {
    auto failCoverage = [&](int result_code, const char * status) -> bool {
      if (!fallback_to_path) { failTask(result_code, status); }
      return false;
    };
    if (constraint_.enabled() && !constraint_.ready()) {
      failTask(movebase::RESULT_PLAN_FAILED,"FAILED_CONSTRAINT_CONFIG");
      return true;  // terminal rejection; do not fall through to an unconstrained App path
    }
    if (!coverage_controller_ || !(coverage_max_speed_ > 0) ||
        !(coverage_sweep_width_ > 0) || !(clean_timeout_ > 0) ||
        (swing_feedback_ && !(coverage_config_.recovery_width > 0)) ||
        (coverage_edge_side_ && ((coverage_edge_side_ != 1 && coverage_edge_side_ != -1) ||
          edge_config_.body.size() < 3 || !(coverage_headland_width_ > 0))) ||
        ((verify_clean_ || confirm_candidates_ || coverage_config_.resweep_dirt) &&
         !coverage_config_.quality_feedback) ||
        (coverage_config_.post_pass_inspection &&
          (!clean_required_ || !verify_clean_ || !coverage_config_.quality_feedback)) ||
        (coverage_config_.resweep_dirt && !(retry_seconds_ > 0)) ||
        (coverage_config_.recovery_width > 0 && !clean_required_)) {
      return failCoverage(movebase::RESULT_POSE_ERROR, "FAILED_COVERAGE_CONFIG");
    }
    if (!current_map_) {
      return failCoverage(movebase::RESULT_GLOBAL_MAP_ERROR, "FAILED_MAP");
    }
    if (action_cmd_.polygon.size() < 3) {
      ROS_ERROR("[coverage] 多边形顶点不足 (%zu)", action_cmd_.polygon.size());
      return failCoverage(movebase::RESULT_POSE_ERROR, "FAILED_COVERAGE_POLYGON");
    }
    if (!updateCurrentPose()) {
      return failCoverage(movebase::RESULT_POSE_ERROR, "FAILED_POSE");
    }

    core::CostmapGridInfo info;
    info.width = current_map_->info.width;
    info.height = current_map_->info.height;
    info.resolution = current_map_->info.resolution;
    info.origin.position.x = current_map_->info.origin.position.x;
    info.origin.position.y = current_map_->info.origin.position.y;
    if (std::fabs(coverage_resolution_ - info.resolution) > 1e-3) {
      ROS_WARN("[coverage] coverage_resolution=%.3f 与地图分辨率 %.3f 不一致, 按地图分辨率",
               coverage_resolution_, info.resolution);
    }

    action_speed_ = action_cmd_.speed > 0.01 ? action_cmd_.speed : coverage_max_speed_;
    action_speed_ = std::min({action_speed_, coverage_max_speed_, max_velocity_x_});
    coverage_config_.planning_speed=action_speed_;
    coverage_config_.planning_yaw_rate=max_velocity_theta_;
    coverage_config_.sweep_width = coverage_sweep_width_;
    coverage_config_.turn_radius = coverage_turn_radius_;
    double headland_width = coverage_headland_width_;
    // 大区域加边环路径，让车体中心离区域边界 >= 边环宽度/2；否则行端/掉头
    // footprint 容易顶到区域边界外的墙/未知区，导致整条路线 sweptClear 失败。
    // 小区域（合成/局部小任务）自动关闭边环，保持原行为。
    {
      double min_x = action_cmd_.polygon[0].x, max_x = action_cmd_.polygon[0].x;
      double min_y = action_cmd_.polygon[0].y, max_y = action_cmd_.polygon[0].y;
      for (const auto & p : action_cmd_.polygon) {
        min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
      }
      if (std::min(max_x - min_x, max_y - min_y) < 1.5) { headland_width = 0.0; }
    }
    coverage_config_.headland_width = headland_width;
    coverage_config_.doorway_width = coverage_doorway_width_;
    coverage_config_.obstacle_dilation = coverage_blocked_inflation_;
    // v1: 允许目标到区域边缘, 由下面的“预测位姿越界即停”守卫防止车体中心跑出.
    coverage_config_.center_inset = 0.0;
    // 但**离墙**必须有车体半径的内缩: 否则行会贴着墙选, 车体站不下,
    // 同一行被反复规划直到超时 (实测卡在 y=-0.29 那一行, 覆盖率 13%).
    {
      double half_width = 0.0;
      for (const auto & p : configured_footprint_) {
        half_width = std::max(half_width, std::fabs(p.second));
      }
      if (half_width <= 0.01) { half_width = robot_radius_ * 0.85; }
      coverage_config_.half_width = half_width;
      coverage_config_.front = coverage_config_.rear = 0.;
      for (const auto & p : configured_footprint_) {
        coverage_config_.front = std::max(coverage_config_.front,p.first);
        coverage_config_.rear = std::max(coverage_config_.rear,-p.first);
      }
      if (configured_footprint_.size() < 3) {
        coverage_config_.half_width = coverage_config_.front = coverage_config_.rear = robot_radius_;
      }
      for (const auto & p:process_envelope_) {
        half_width=std::max(half_width,std::fabs(p.second));
        coverage_config_.front=std::max(coverage_config_.front,p.first);
        coverage_config_.rear=std::max(coverage_config_.rear,-p.first);
      }
      coverage_config_.half_width=half_width;
      coverage_config_.robot_inset = half_width;
      ROS_INFO("[coverage] robot_inset=%.2f m, sweep_width=%.2f m (footprint half-width)",
               coverage_config_.robot_inset, coverage_config_.sweep_width);
    }
    if (!coverage_grid_.initialize(info, action_cmd_.polygon, coverage_config_)) {
      return failCoverage(movebase::RESULT_POSE_ERROR, "FAILED_COVERAGE_AREA");
    }
    coverage_map_dirty_.store(false);
    refreshCoverageMap();
    {
      const auto st0 = coverage_grid_.stats();
      const double r0 = current_map_->info.resolution;
      ROS_INFO("[coverage] grid stats: total=%.2f m2 uncovered=%.2f obstacle=%.2f "
               "unknown=%.2f outside=%.2f blocked=%.2f",
               st0.total * r0 * r0, st0.uncovered * r0 * r0, st0.obstacle * r0 * r0,
               st0.unknown * r0 * r0, st0.outside * r0 * r0, st0.blocked * r0 * r0);
    }
    const core::Pose2D pose = toCorePose(current_pose_);
    if (!coverage_grid_.contains(pose)) {
      ROS_ERROR("[coverage] 起点 (%.2f, %.2f) 不在区域内或落在障碍上",
                pose.x, pose.y);
      return failCoverage(movebase::RESULT_PLAN_FAILED, "FAILED_COVERAGE_START");
    }
    coverage_display_polygon_ = action_cmd_.polygon;
    coverage_grid_.breakSweep();
    quality_epoch_ = ros::Time::now();
    order_report_ = {};
    inspection_wait_ = {};
    votes_ = {};
    last_defect_ = quality_epoch_;
    first_retry_ = ros::Time();
    coverage_edge_guard_ = {};
    coverage_edge_state_ = {};
    in_edge_leg_ = false;
    last_sweep_time_ = {};
    retry_pending_ = false;
    coverage_partial_ = false;
    coverage_completion_reason_.clear();

    coverage_route_.clear();
    coverage_active_ = true;
    constraint_.start();
    coverage_state_ = "COVERING";
    coverage_last_plan_ = ros::Time(0);
    coverage_last_progress_ = ros::Time::now();
    coverage_last_status_ = ros::Time(0);
    coverage_last_dynamic_ = ros::Time(0);
    coverage_obstruction_scan_ = 0;
    coverage_obstruction_stamp_ = ros::Time();
    coverage_obstruction_points_.clear();
    coverage_obstruction_pending_ = false;
    coverage_last_covered_count_ = 0;
    coverage_last_progress_pose_ = pose;
    coverage_last_motion_pose_ = pose;
    coverage_last_motion_time_ = ros::Time::now();
    coverage_has_target_ = false;
    last_clean_area_ = 0.0;

    if (coverage_controller_) {
      coverage_controller_->setVelocityLimit(action_speed_, max_velocity_theta_);
      coverage_controller_->reset();
    }
    current_path_.poses.clear();
    is_navigating_ = true;
    is_paused_ = false;
    planning_active_ = false;

    ROS_INFO("[coverage] start: %zu vertices, sweep=%.2f m, speed=%.2f m/s, horizon=%.1f m",
             action_cmd_.polygon.size(), coverage_sweep_width_, action_speed_,
             coverage_horizon_);
    publishCoverageOutputs(ros::Time::now(), false);
    coveragePlanTick();
    return true;
  }

  // 覆盖规划/保护用的实时动态障碍点: 只取区域内真正在动的跟踪目标.
  // 不能把原始激光点/静止跟踪轨迹写进覆盖 dynamic_——静态墙点会让
  // stampTools() 跳过覆盖统计, 重现"同一行反复规划、覆盖率卡住"的旧问题.
  std::vector<core::Pose2D> collectCoverageDynamicPoints()
  {
    std::vector<core::Pose2D> points;
    if (!tracking_enabled_ || !coverage_grid_.ready()) { return points; }
    const double min_speed = std::max(0.05, tracking_min_prediction_speed_);
    std::lock_guard<std::mutex> dk(data_mu_);
    for (const auto & t : tracker_.tracked(true)) {
      if (t.speed() < min_speed) { continue; }
      if (coverage_grid_.contains(core::Pose2D(t.x, t.y, 0.0))) {
        points.emplace_back(t.x, t.y, 0.0);
      }
    }
    return points;
  }

  // 规划副本用的障碍点: 除运动目标外, 还包含区域内未建图的静态激光障碍
  // (椅子/柱子/临时墙). 只用于 plan_grid 的绕障规划, 不写入覆盖统计的
  // dynamic_ (否则静态回波会让 stampTools 跳过覆盖, 重现覆盖率卡住).
  // 靠近区域边界的点交给边界 inset 处理, 避免墙点把 headland 全部封死.
  std::vector<core::Pose2D> collectCoveragePlanObstacles()
  {
    std::vector<core::Pose2D> points = collectCoverageDynamicPoints();
    if (!coverage_grid_.ready() || action_cmd_.polygon.size() < 3) {
      return points;
    }
    std::vector<geometry_msgs::Point> scan;
    {
      std::lock_guard<std::mutex> dk(data_mu_);
      scan = laser_points_;
    }
    const auto & poly = action_cmd_.polygon;
    const double boundary_margin = std::max(0.55, coverage_config_.half_width + 0.20);
    for (const auto & p : scan) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) { continue; }
      if (!coverage_grid_.contains(core::Pose2D(p.x, p.y, 0.0))) { continue; }
      double min_edge = std::numeric_limits<double>::max();
      for (size_t i = 0; i < poly.size(); ++i) {
        const auto & a = poly[i];
        const auto & b = poly[(i + 1) % poly.size()];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double len2 = dx * dx + dy * dy;
        double t = 0.0;
        if (len2 > 1e-12) {
          t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
          t = std::max(0.0, std::min(1.0, t));
        }
        min_edge = std::min(min_edge,
          std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy)));
      }
      if (min_edge < boundary_margin) { continue; }
      points.emplace_back(p.x, p.y, 0.0);
    }
    return points;
  }

  // Only the planning copy gets these returns. A stationary chair is not
  // necessarily tracked as moving and may straddle the cleaning boundary.
  bool coverageRouteObstructed(const ros::Time & now)
  {
    if (!(coverage_obstacle_lookahead_ > 0) || coverage_route_.empty()) return false;
    snapshotScan();
    if (tick_scan_seq_ == coverage_obstruction_scan_) return false;
    coverage_obstruction_scan_ = tick_scan_seq_;
    if (tick_scan_stamp_.isZero() || tick_scan_stamp_ > now ||
        (now-tick_scan_stamp_).toSec() > scan_timeout_) {
      coverage_obstruction_pending_ = false;
      return false;
    }
    const auto & scan = tick_safety_override_.empty() ? tick_scan_ : tick_safety_override_;
    auto hits = core::coverageObstructions(coverage_route_, coverage_cursor_, scan,
      coverage_obstacle_lookahead_, coverage_config_.half_width + .06,
      coverage_config_.front);
    const bool blocked = hits.size() >= 3;
    const bool confirmed = blocked && coverage_obstruction_pending_ &&
      (now-coverage_obstruction_stamp_).toSec() <= .5;
    coverage_obstruction_pending_ = blocked;
    if (!blocked) return false;
    coverage_obstruction_stamp_ = now;
    if (!confirmed) return false;
    coverage_obstruction_pending_ = false;
    coverage_obstruction_points_.swap(hits);
    ROS_WARN_THROTTLE(1., "[coverage] %zu scan hits on remaining strip, replanning before stop zone",
                      coverage_obstruction_points_.size());
    return true;
  }

  void coverageControlStep()
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    if (!coverage_active_) { return; }
    const ros::Time now = ros::Time::now();
    const core::Pose2D pose = toCorePose(current_pose_);
    coverage_grid_.expireBlocked(now.toSec());
    if (coverage_map_dirty_.exchange(false) && current_map_) {
      refreshCoverageMap();
      coverage_route_.clear();
      current_path_.poses.clear();
      coverage_controller_->reset();
      coverage_grid_.breakSweep();
      publishHardStop();
      return;
    }

    const double elapsed = (now-last_sweep_time_).toSec();
    if (last_sweep_time_.isZero() || elapsed <= 0 || elapsed > clean_timeout_ ||
        pose.distanceTo(last_sweep_pose_) > max_velocity_x_*elapsed + .10 ||
        std::fabs(normalizeAngle(pose.theta-last_sweep_pose_.theta)) >
          max_velocity_theta_*elapsed + .15) coverage_grid_.breakSweep();
    last_sweep_pose_ = pose;
    last_sweep_time_ = now;
    if (clean_required_) {
      if (clean_received_ <= quality_epoch_ || now < clean_received_ ||
          (now-clean_received_).toSec() > clean_timeout_ || !tools_.valid) {
        coverage_grid_.breakSweep();
        publishHardStop();
        coverage_state_ = "WAIT_CLEAN_FEEDBACK";
        if ((now-std::max(clean_received_, quality_epoch_)).toSec() > coverage_retry_timeout_ ||
            (!tools_.valid && clean_received_ > quality_epoch_))
          failTask(movebase::RESULT_PERCEPTION_TIMEOUT, "FAILED_CLEAN_FEEDBACK");
        return;
      }
      if (swing_feedback_ && (swing_stamp_ <= quality_epoch_ || now < swing_stamp_ ||
          (now-swing_stamp_).toSec() > clean_timeout_)) {
        coverage_grid_.breakSweep();
        publishHardStop();
        coverage_state_ = "WAIT_SQUEEGEE";
        if ((now-std::max(quality_epoch_,swing_stamp_)).toSec() > coverage_retry_timeout_)
          failTask(movebase::RESULT_PERCEPTION_TIMEOUT,"FAILED_SQUEEGEE");
        return;
      }
      if (constraint_.active()) tools_.swing=constraint_->jointAngle();
      tools_.stamp = now.toSec();
      tools_.feedback_stamp = clean_received_.toSec();
      coverage_grid_.updateTools(pose, tools_);
    } else {
      coverage_grid_.updateCovered(pose);
    }
    if (constraint_.draining()) {
      executeRunout(pose);
      return;
    }
    if (!coverage_route_.empty()) {
      // Keep edge following and obstruction checks on the same leg as tracking.
      if (auto * pp = dynamic_cast<controllers::PurePursuitController *>(coverage_controller_.get()))
        coverage_cursor_ = std::min(pp->getCurrentWaypointIndex(), coverage_route_.size()-1);
      else
        coverage_cursor_ = core::obstructionIndex(coverage_route_, pose, coverage_cursor_, 0);
    }
    recordActionTraveled();

    if (coverage_last_dynamic_.isZero() ||
        (now - coverage_last_dynamic_).toSec() >= 0.2) {
      // 只把**真正在动的目标**当动态障碍. 以前这里喂的是全部激光点, 等于把
      // 静态墙也标成 dynamic_; 而 markDisk() 用 skip_dynamic=true 记录覆盖,
      // 于是靠墙的格子永远标记不成 "已覆盖" -> 同一行反复规划, 最后到
      // 81% 就放弃 (2026-10-25 实测: 同一行被规划 3 次).
      std::vector<core::Pose2D> dynamic_points = collectCoverageDynamicPoints();
      coverage_grid_.updateDynamicObstacles(dynamic_points);
      coverage_last_dynamic_ = now;
    }

    const auto stats = coverage_grid_.stats();
    if (stats.covered > coverage_last_covered_count_) {
      coverage_last_covered_count_ = stats.covered;
      coverage_last_progress_ = now;
      coverage_last_progress_pose_ = pose;
    } else if (pose.distanceTo(coverage_last_progress_pose_) > 0.3) {
      coverage_last_progress_ = now;
      coverage_last_progress_pose_ = pose;
    }
    if (coverage_last_diag_.isZero() || (now - coverage_last_diag_).toSec() >= 2.0) {
      // 诊断: dynamic_cells 若长期 >0, 说明跟踪器把静态环境当成了动态目标,
      // 而 markDisk(skip_dynamic=true) 会跳过这些格子 -> 扫过也不算覆盖.
      const auto r = current_map_->info.resolution;
      ROS_INFO("[coverage] diag: covered=%.2f/%.2f m2 rate=%.1f%% dynamic=%zu "
               "state=%s pose=(%.2f,%.2f)",
               stats.covered * r * r, stats.total * r * r,
               stats.coverageRate() * 100.0, coverage_grid_.dynamicCount(),
               coverage_state_.c_str(), pose.x, pose.y);
      coverage_last_diag_ = now;
    }
    if (pose.distanceTo(coverage_last_motion_pose_) > 0.1) {
      coverage_last_motion_pose_ = pose;
      coverage_last_motion_time_ = now;
    }
    last_clean_area_ = stats.coveredArea(current_map_->info.resolution);

    // 最后几个格子可能永远在边界/盲区里打转; 达到完成阈值就收尾,
    // 把剩余未覆盖标成不可达并写进报告.
    // Budget only additional cleaning time, never abort primary coverage
    // simply because the first defect was seen early in a long job.
    retry_pending_ = stats.retry_uncovered != 0;
    if (!inspection_wait_.isZero()) {
      if (retry_pending_) inspection_wait_ = {};
      else { finishCoverage(); return; }
    }
    if (retry_pending_ && stats.retry_uncovered == stats.uncovered) {
      if (first_retry_.isZero()) first_retry_ = now;
      if ((now-first_retry_).toSec() >= retry_seconds_) {
        publishHardStop();
        finishCoverage();
        return;
      }
    }
    if (!retry_pending_ && stats.coverageRate() >= coverage_complete_rate_ &&
        stats.uncovered > 0) {
      // Unwashed cells can still be traversable during collection.
      // Defer final classification until the pickup path has finished.
      if (!constraint_.active()) coverage_grid_.markAllUncoveredBlocked();
      finishCoverage();
      return;
    }

    if (coverage_last_status_.isZero() ||
        (now - coverage_last_status_).toSec() >= 1.0) {
      publishCoverageOutputs(now, false);
      coverage_last_status_ = now;
    }

    if (coverageRouteObstructed(now)) {
      // Stop before exchanging the path. Do not mark uncleaned cells as
      // blocked or reset the progress timeout on each unsuccessful retry.
      publishHardStop();
      ++coverage_epoch_;
      coverage_route_.clear();
      coverage_legs_.clear();
      coverage_path_core_.points.clear();
      current_path_.poses.clear();
      current_core_path_.points.clear();
      coverage_controller_->reset();
      cov_backoff_until_ = ros::Time();
      cov_rot_engaged_ = false;
      coverage_state_ = "WAITING_OBSTACLE";
      publishActionOutputs();
      return;
    }
    const bool path_done = current_path_.poses.size() < 2 ||
      (coverage_controller_ && coverage_controller_->isGoalReached(pose));
    // 2s 就重规划会把 MPPI 的加速过程反复打断; 给当前段足够时间走完.
    const bool no_motion = current_path_.poses.size() >= 2 &&
      (now - coverage_last_motion_time_).toSec() > 6.0 &&
      (now - coverage_last_plan_).toSec() > 3.0;
    const bool replan_due = coverage_last_plan_.isZero() ||
      (now - coverage_last_plan_).toSec() >= coverage_replan_period_ ||
      no_motion;
    if (path_done || replan_due) {
      coveragePlanTick();
      if (!coverage_active_ || constraint_.draining() || !inspection_wait_.isZero()) { return; }
    }
    if (coverage_future_.valid() && coverage_route_.empty()) {
      publishHardStop();
      return;
    }

    // 全图可达性 BFS 不必 20Hz 重跑: 栅格只在覆盖/障碍更新时变化, 而"不可达"的
    // 处理路径本来就由 coverage_retry_timeout_ (秒级) 兜底。缓存 0.5s 或车移动
    // 超过 0.15m 再重算, 把每帧 O(栅格) 的 BFS 降到 2Hz。
    if (coverage_reach_check_time_.isZero() ||
        (now - coverage_reach_check_time_).toSec() >= 0.5 ||
        pose.distanceTo(coverage_reach_pose_) > 0.15) {
      coverage_reach_check_time_ = now;
      coverage_reach_pose_ = pose;
      coverage_reach_result_ = coverage_grid_.hasUncoveredReachable(pose, true);
    }
    if (!coverage_reach_result_) {
      if (coverage_grid_.hasAnyUncovered()) {
        if ((now - coverage_last_progress_).toSec() > coverage_retry_timeout_) {
          ROS_WARN("[coverage] %.0fs 内没有进展, 把剩余未覆盖标为不可达",
                   coverage_retry_timeout_);
          if (!constraint_.active()) coverage_grid_.markAllUncoveredBlocked();
          finishCoverage();
        } else {
          coverage_state_ = "WAITING_OBSTACLE";
          publishCommand(geometry_msgs::Twist());
          publishActionOutputs();
        }
        return;
      }
      finishCoverage();
      return;
    }

    // 行末"停一拍": 旋转点即使不需要转 (朝向已对齐), 也要先把速度收掉,
    // 否则 pure_pursuit 会直接切向下一段的远点 -> 行末过冲 0.2~0.4m,
    // 实测冲出覆盖区域后贴在障碍上, 旋转扫掠圆 (0.64m) 里就有东西 -> 卡死.
    if (!cov_rot_hold_until_.isZero() && now < cov_rot_hold_until_) {
      coverage_state_ = "ROT_HOLD";
      publishCommand(geometry_msgs::Twist());
      publishActionOutputs();
      return;
    }

    // 脱困后退优先: 转不开时先沿车尾方向退一点 (仍在安全层管辖下)
    if (!cov_backoff_until_.isZero() && now < cov_backoff_until_) {
      geometry_msgs::Twist back;
      back.linear.x = -std::fabs(cov_backoff_speed_);
      coverage_state_ = "BACKOFF";
      publishCommand(back);
      publishActionOutputs();
      return;
    }

    if (current_path_.poses.size() >= 2) {
      // 旋转点优先: 显式停-转, 不要交给 pure_pursuit 抹成弧线
      double w_rot = 0.0;
      if (executeCoverageRotation(pose, w_rot)) {
        geometry_msgs::Twist rot;
        rot.linear.x = 0.0;
        rot.angular.z = w_rot;
        coverage_state_ = "ROTATING";
        // 行末贴障碍时, 车体旋转扫掠圆 (0.64m) 可能真的转不开; 安全层会 STOP.
        // 先沿原方向退一点再转 (nav2 的 BackUp-then-Spin 同理); 退完仍转不开
        // 就把该旋转点标 blocked 并重规划, 避免一直原地左右摆头到 10s 超时.
        bool rot_failed_replan = false;
        if (last_safety_state_ == "STOP" || last_safety_state_ == "STALE") {
          if (cov_rot_blocked_since_.isZero()) { cov_rot_blocked_since_ = now; }
          const double blocked_s = (now - cov_rot_blocked_since_).toSec();
          if (cov_backoff_count_ < cov_backoff_max_ &&
              blocked_s > cov_rot_blocked_timeout_) {
            ROS_WARN("[coverage] 原地转被挡住 %.1fs -> 后退 %.2fs 脱困 (#%d)",
                     blocked_s, cov_backoff_time_, cov_backoff_count_ + 1);
            cov_backoff_until_ = now + ros::Duration(cov_backoff_time_);
            cov_rot_blocked_since_ = ros::Time(0);
            cov_rot_engaged_ = false;      // 退完重新对正
            cov_rot_dir_ = 0;
            ++cov_backoff_count_;
          } else if (cov_backoff_count_ >= cov_backoff_max_ &&
                     blocked_s > 0.5 * cov_rot_blocked_timeout_) {
            core::Pose2D bad = pose;
            if (cov_rot_idx_ < coverage_path_core_.points.size()) {
              bad = coverage_path_core_.points[cov_rot_idx_].pose;
            }
            ROS_WARN("[coverage] 旋转点 (%.2f,%.2f) 被障碍阻挡, 标记并重规划",
                     bad.x, bad.y);
            coverage_grid_.markBlockedAround(
              bad, std::max(0.20, coverage_sweep_width_ * 0.5),
              now.toSec(), coverage_blocked_retry_seconds_);
            coverage_last_progress_ = now;
            coverage_route_.clear();
            coverage_path_core_.points.clear();
            current_path_.poses.clear();
            current_core_path_.points.clear();
            coverage_controller_->reset();
            cov_rot_engaged_ = false;
            cov_rot_dir_ = 0;
            cov_next_turn_ = 0;
            cov_backoff_count_ = 0;
            cov_rot_blocked_since_ = ros::Time(0);
            cov_rot_hold_until_ = now + ros::Duration(cov_rot_hold_time_);
            coverage_state_ = "WAITING_OBSTACLE";
            rot.angular.z = 0.0;
            rot_failed_replan = true;
          }
        } else {
          cov_rot_blocked_since_ = ros::Time(0);
        }
        publishCommand(rot);
        if (rot_failed_replan) {
          publishActionOutputs();
          return;
        }
        publishActionOutputs();
        return;
      }
      cov_rot_dir_ = 0;
      cov_rot_blocked_since_ = ros::Time(0);
      // executeCoverageRotation may have started the hold on this very tick.
      // Do not leak one tracking command before the hold takes effect.
      if (now < cov_rot_hold_until_) {
        coverage_state_ = "ROT_HOLD";
        publishCommand(geometry_msgs::Twist());
        publishActionOutputs();
        return;
      }

      coverage_state_ = "COVERING";
      geometry_msgs::Twist cmd = coverageCommand();
      if (sample_waiting_) { publishHardStop(false); return; }
      const bool edge = coverage_edge_side_ && coverage_cursor_ < coverage_legs_.size() &&
        coverage_legs_[coverage_cursor_] == core::CleaningLeg::Edge;
      if (edge != in_edge_leg_) {
        coverage_edge_guard_ = {};
        coverage_edge_state_ = {};
        in_edge_leg_ = edge;
      }
      if (edge && coverage_edge_guard_.phase() != core::EdgePhase::Exit) {
        core::VelocityCommand follow;
        if (!edgeCommand(coverage_edge_side_,true,coverage_edge_state_,coverage_edge_guard_,follow)) {
          coverage_state_ = "EDGE_ACQUIRE";
          publishHardStop();
          return;
        }
        // Stay on the validated ring. Never accelerate or reverse the path follower.
        if (cmd.linear.x > 0 && pose.distanceTo(coverage_route_[coverage_cursor_]) < .15 &&
            std::fabs(normalizeAngle(coverage_route_[coverage_cursor_].theta-pose.theta)) < .35) {
          cmd.linear.x = std::min(cmd.linear.x,follow.linear_x);
          cmd.angular.z = follow.angular_z;
          coverage_state_ = "EDGE_TRACK";
        }
      }
      if (coverage_controller_ && coverage_controller_->hardStopRequested()) {
        coverage_state_ = "BLOCKED";
        publishHardStop();
        publishActionOutputs();
        return;
      }
      if (!edge) guidePassage(cmd);
      // 预测一步: 如果车体中心会跑出区域/撞进障碍, 停线速度 (保留转向).
      // 预测时域 0.1s 太短 (0.3m/s 只有 3cm), 控制超调后车体早已出界;
      // 而且原来只在 `contains(pose)` 成立时才守 —— 一旦出界就完全不守了
      // (实测跑到 x=2.53, 区域边界 1.5, 然后在区域外原地死等).
      {
        const double dt = 0.6;
        core::Pose2D next(pose.x + cmd.linear.x * std::cos(pose.theta) * dt,
                          pose.y + cmd.linear.x * std::sin(pose.theta) * dt,
                          pose.theta + cmd.angular.z * dt);
        const bool inside_now = coverage_grid_.contains(pose);
        const bool inside_next = coverage_grid_.contains(next);
        if (!inside_now) {
          // 罕见情况: 被超调带到界外. 朝区域内目标"边转边走"(限速), 不要冻结.
          // 界外格子是 OUTSIDE, markDisk 会跳过, 不会把界外算成已清洁.
          const double tx = coverage_target_.x - pose.x;
          const double ty = coverage_target_.y - pose.y;
          const double err = normalizeAngle(std::atan2(ty, tx) - pose.theta);
          cmd.linear.x = (std::fabs(err) < 0.6) ? std::min(0.12, action_speed_) : 0.0;
          cmd.angular.z = std::max(-max_velocity_theta_,
            std::min(max_velocity_theta_, 1.5 * err));
          coverage_state_ = "OUT_OF_AREA";
        } else if (!inside_next) {
          cmd.linear.x *= 0.5;
          if (std::fabs(cmd.angular.z) < 1e-4) cmd.angular.z = 0.0;
        }
        // 注意: 以前这里还有 "下一步出界就停 v" 的 BOUNDARY 分支 —— 它是死锁源:
        // 机器人正好压在边界上、路径是直线 (w≈0) 时会被冻结在边界上.
        // 现在改由几何保证不出界: 行线内缩 sweep/2 (0.25m) + 端点内缩 0.20m
        // + coverage_max_speed 0.25 (刹车距离 ~0.06m).
      }
      publishCommand(cmd);
      path_pub_.publish(current_path_);
      global_path_pub_.publish(current_path_);
      publishActionOutputs();
    } else {
      publishCommand(geometry_msgs::Twist());
      publishActionOutputs();
    }
  }

  // Keep the full route for obstacle/edge indexing. A mandatory pivot is
  // released only by the rotation executor, never by a nearest-point search.
  void loadCoverageLeg(size_t first)
  {
    const auto & points = coverage_path_core_.points;
    if (first >= points.size()) return;
    const size_t end = core::coverageLegEnd(coverage_path_core_, first) + 1;
    cov_next_turn_ = end;
    coverage_cursor_ = first;
    if (auto * pp = dynamic_cast<controllers::PurePursuitController *>(coverage_controller_.get())) {
      pp->setCoverageLeg(first, end - 1);
      return;
    }
    if (coverage_controller_->getName() != "nmpc") return;
    core::Path leg;
    leg.points.assign(points.begin()+first, points.begin()+end);
    if (leg.points.size() < 2) return; // initial coincident pivot is consumed first
    leg.points.front().velocity_x = 1.0;
    const auto traj = applySpeedProfile(leg, action_speed_);
    coverage_controller_->reset();
    coverage_controller_->setPath(leg);
    if (traj.valid && traj.points.size()==leg.points.size())
      coverage_controller_->setTrajectory(traj);
  }

  bool executeCoverageRotation(const core::Pose2D & pose, double & w_out)
  {
    const auto & pts = coverage_path_core_.points;
    if (cov_next_turn_ >= pts.size() || !coverage_controller_) return false;
    if (!cov_rot_engaged_) {
      auto * pp = dynamic_cast<controllers::PurePursuitController *>(coverage_controller_.get());
      const bool nmpc = coverage_controller_->getName() == "nmpc";
      // Arc distance works for both sparse and densely sampled coverage rows.
      if (pp && pp->remainingLegDistance() > 0.10) return false;
      if (!pp && !nmpc && cov_next_turn_ > coverage_controller_->getCurrentWaypointIndex() + 8)
        return false;
      const double capture = pp ? 0.10 : (nmpc ? 0.12 : 0.25);
      const auto & base = pts[cov_next_turn_].pose;
      if (pose.distanceTo(base) > capture || std::fabs(current_velocity_.linear.x) >= 0.12)
        return false;
      size_t end = cov_next_turn_;
      while (end + 1 < pts.size() && pts[end+1].pose.distanceTo(base) < 1e-3) ++end;
      cov_rot_engaged_ = true;
      cov_rot_idx_ = end;
      cov_rot_target_ = pts[end].pose.theta;
      cov_rot_dir_ = 0;
    }

    const double err = normalizeAngle(cov_rot_target_ - pose.theta);
    const auto step = core::coverageTurnStep(err, current_velocity_.angular.z, cov_rot_dir_);
    if (step.settled) {
      cov_rot_engaged_ = false;
      cov_rot_dir_ = 0;
      cov_rot_blocked_since_ = ros::Time(0);
      cov_backoff_count_ = 0;
      loadCoverageLeg(cov_rot_idx_);
      cov_rot_hold_until_ = ros::Time::now() + ros::Duration(cov_rot_hold_time_);
      return false;
    }
    if (step.direction) cov_rot_dir_ = step.direction;
    w_out = step.direction * std::min({max_velocity_theta_, 2.0 * std::fabs(err),
      core::angularBrakeLimit(err, max_accel_theta_, 1.0/std::max(1.0, controller_frequency_))});
    return true;
  }

  // 覆盖路线: 一次生成整条剩余路线 (boustrophedon), 不再"每行一次规划".
  //
  // 原因: nav2 的跟踪律 (弧长前视 + 曲率限速 + 接近收缩 + 原地转) 假设一条
  // **稳定的**路径; 逐行重规划会让前视点跳到相邻行/approach 段上, 机器人跟
  // 一条不存在的线 (实测轨迹 162m, 覆盖率 22%).
  // 参考 fields2cover (SwathGenerator + Route) / opennav_coverage (一次出 route).
  void coveragePlanTick()
  {
    if (!coverage_active_ || !current_map_ || !coverage_grid_.ready() ||
        !coverage_controller_) {
      return;
    }
    const ros::Time now = ros::Time::now();
    const core::Pose2D pose = toCorePose(current_pose_);

    std::vector<core::Pose2D> route;

    // ---- 已有活动路线: 先决定"继续跟"还是"重建" ----
    // 注意: 以前 buildRoute() 是每个 tick 都调一次再把结果丢掉 (一次要跑
    // BFS+chamfer+单元分解, 几十 ms), 现在只在真正需要重建时才算.
    if (!coverage_route_.empty()) {
      double best = std::numeric_limits<double>::max();
      for (const auto & rp : coverage_route_) {
        best = std::min(best, pose.distanceTo(rp));
      }
      const auto * pp = dynamic_cast<controllers::PurePursuitController *>(coverage_controller_.get());
      const bool finished = coverage_route_.size() > 1 &&
        cov_next_turn_ >= coverage_path_core_.points.size() &&
        (pp ? pp->isGoalReached(pose) : pose.distanceTo(coverage_route_.back()) < 0.15);
      if (!finished && best <= 0.8) {
        // 路线还在, 但已经完全没进展 -> 只把"前方那一条带"标 blocked, 下次重建绕开它
        if ((now - coverage_last_progress_).toSec() > coverage_retry_timeout_) {
          const size_t ahead = core::obstructionIndex(coverage_route_, pose, coverage_cursor_, 0.5);
          ROS_WARN("[coverage] no progress for %.1fs -> mark strip ahead (%.2f,%.2f) blocked",
                   (now - coverage_last_progress_).toSec(),
                   coverage_route_[ahead].x, coverage_route_[ahead].y);
          coverage_grid_.markBlockedAround(coverage_route_[ahead],
                                           std::max(0.20, coverage_sweep_width_ * 0.5),
                                           now.toSec(),
                                           coverage_blocked_retry_seconds_);
          coverage_last_progress_ = now;
          coverage_route_.clear();
          current_path_.poses.clear();
          current_core_path_.points.clear();
          coverage_controller_->reset();
        }
        return;
      }
      coverage_route_.clear();
    }

    std::vector<core::CleaningLeg> legs;
    bool have_route = false;
    // 规划用带实时障碍叠加的副本: 覆盖过程中出现未建图障碍(人/椅子/局部墙)
    // 时, 后续路线会绕开而不是一直贴上去被安全层 STOP.
    core::CoverageGrid plan_grid = coverage_grid_;
    const std::vector<core::Pose2D> live_points = collectCoverageDynamicPoints();
    auto plan_points = collectCoveragePlanObstacles();
    if (!coverage_obstruction_points_.empty() &&
        (now-coverage_obstruction_stamp_).toSec() <= 1.0) {
      plan_points.insert(plan_points.end(), coverage_obstruction_points_.begin(),
                         coverage_obstruction_points_.end());
    }
    // 规划副本的禁行包络按足印外接半径膨胀: 路线中心线避开包络后, 车体
    // 在任何朝向下都不会碰到真实障碍点; sweptClear 只校验静态硬障碍.
    const double footprint_extent =
      std::hypot(std::max(coverage_config_.front, coverage_config_.rear),
                 coverage_config_.half_width);
    // 除车体足印外还要避开前向/旋转安全停障区, 否则路线中心看着有间隙,
    // 安全层会先 STOP, 现场表现就是"朝障碍物撞上去然后停住".
    double safety_extent = 0.0;
    for (size_t i = 0; i + 1 < safety_stop_poly_.size(); i += 2) {
      safety_extent = std::max(
        safety_extent, std::hypot(safety_stop_poly_[i], safety_stop_poly_[i + 1]));
    }
    const double avoidance_extent = std::max(footprint_extent, safety_extent);
    const double plan_clearance = std::max(
      coverage_blocked_inflation_,
      avoidance_extent > 0.01 ? avoidance_extent + 0.10 : robot_radius_ + 0.10);
    plan_grid.updateDynamicObstacles(plan_points, plan_clearance);
    // 若车已经停在包络边缘(例如障碍是后来才被雷达看到的), 给起点留出
    // 一小块出口, 否则 BFS 起点的邻居全不可通行, buildRoute 会直接失败.
    plan_grid.clearDynamicAround(pose, 0.18);
    if (!plan_points.empty()) {
      ROS_INFO_THROTTLE(2.0, "[coverage] plan obstacles=%zu (moving=%zu) clearance=%.2fm",
                        plan_points.size(), live_points.size(), plan_clearance);
    }
    core::WorkPreview preview;
    if (constraint_.active() && coverage_config_.cleaning_routes && !coverage_future_.valid())
      preview=constraint_->workPreview();
    if (!coverage_async_) {
      have_route = plan_grid.buildRoute(pose,route,&legs,&order_report_,preview) && route.size() >= 2;
    } else if (!coverage_future_.valid()) {
      const auto epoch = coverage_epoch_;
      const auto revision = layout_revision_.load();
      coverage_state_ = "PLANNING";
      try {
        coverage_future_ = std::async(std::launch::async,
          [grid=std::move(plan_grid),preview=std::move(preview),
           pose,epoch,revision]() mutable {
            CoveragePlan plan;
            plan.start = pose;
            plan.epoch = epoch;
            plan.revision = revision;
            plan.ok = grid.buildRoute(pose,plan.route,&plan.legs,&plan.order,preview);
            return plan;
          });
      } catch (...) {
        failTask(movebase::RESULT_PLAN_FAILED,"COVERAGE_WORKER_FAILED");
      }
      return;
    } else {
      if (coverage_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
      CoveragePlan plan;
      try { plan = coverage_future_.get(); }
      catch (...) { failTask(movebase::RESULT_PLAN_FAILED,"COVERAGE_WORKER_FAILED"); return; }
      if (plan.epoch != coverage_epoch_ || plan.revision != layout_revision_.load() ||
          pose.distanceTo(plan.start) > .05 ||
          std::fabs(normalizeAngle(pose.theta-plan.start.theta)) > .1) return;
      order_report_ = plan.order;
      route.swap(plan.route);
      legs.swap(plan.legs);
      have_route = plan.ok && route.size() >= 2;
    }

    if (!have_route) {
      coverage_last_plan_ = now;
      if (coverage_grid_.hasAnyUncovered()) {
        if ((now - coverage_last_progress_).toSec() > coverage_retry_timeout_) {
          // 到这时确实没有可执行的路线: 标掉不可达的格子后收尾.
          // 以前这里"若还有可达未覆盖就继续等", 而 buildRoute 又生成不出行段,
          // 结果永远在 WAITING_OBSTACLE 空转 (实测卡在 98%).
          if (!constraint_.active()) coverage_grid_.markUnreachable(pose);
          coverage_state_ = "WAITING_OBSTACLE";
          finishCoverage();
        } else {
          coverage_state_ = "WAITING_OBSTACLE";
          current_path_.poses.clear();
          current_core_path_.points.clear();
          coverage_controller_->reset();
        }
      } else {
        finishCoverage();
      }
      return;
    }

    // 起步方向对齐: buildRoute 用最近 headland 点起头, 若机器人停在区域边线旁
    // 且已朝区域走向, 它会把"横向并到 headland"排成第一段 (典型: 到位朝南
    // yaw=-85°, 首段却朝西). 节点随后要求原地转 ~90~180°, 车头长悬伸在墙边
    // 被安全层判撞/原地不动. 若首段与当前朝向夹角大, 直接在当前朝向上找后续
    // 最近航点直线接入, 裁掉横向并线段; 前进清扫本身会扫过被裁掉区域.
    auto apply_start_trim = [&](size_t pick, const char * why) {
      if (pick >= route.size() || pick == 0) { return false; }
      const core::Pose2D target = route[pick];
      const double dist = std::hypot(target.x - pose.x, target.y - pose.y);
      if (dist < 0.05) { return false; }
      const double bearing = std::atan2(target.y - pose.y, target.x - pose.x);
      std::vector<core::Pose2D> trimmed;
      std::vector<core::CleaningLeg> trimmed_legs;
      trimmed.push_back(pose);
      trimmed.front().theta = pose.theta;
      trimmed_legs.push_back(core::CleaningLeg::Transit);
      const int steps = std::max(1, static_cast<int>(std::ceil(dist / 0.10)));
      for (int s = 1; s < steps; ++s) {
        const double t = static_cast<double>(s) / static_cast<double>(steps);
        core::Pose2D p;
        p.x = pose.x + t * (target.x - pose.x);
        p.y = pose.y + t * (target.y - pose.y);
        p.theta = bearing;
        trimmed.push_back(p);
        trimmed_legs.push_back(core::CleaningLeg::Transit);
      }
      for (size_t j = pick; j < route.size(); ++j) {
        trimmed.push_back(route[j]);
        trimmed_legs.push_back(legs[j]);
      }
      ROS_INFO("[coverage] 起步裁掉%s: 沿 %.1fdeg 直达 (%.2f,%.2f), 共 %.2fm (%zu -> %zu 点)",
               why, bearing * 57.2957795, target.x, target.y, dist,
               route.size(), trimmed.size());
      route.swap(trimmed);
      legs.swap(trimmed_legs);
      return true;
    };
    bool start_trimmed = false;
    // Do not discard the initial working rows selected by the cleaning planner.
    if (!coverage_config_.cleaning_routes && route.size() >= 4 && legs.size() == route.size()) {
      const double first_hd = std::atan2(route[1].y - route[0].y,
                                         route[1].x - route[0].x);
      if (std::fabs(normalizeAngle(first_hd - pose.theta)) > 0.60) {
        size_t pick = route.size();
        for (size_t k = 2; k < route.size() && k < 300; ++k) {
          const double dx = route[k].x - pose.x;
          const double dy = route[k].y - pose.y;
          const double dist = std::hypot(dx, dy);
          if (dist < 0.50) { continue; }
          if (dist > 4.0) { break; }
          const double bearing = std::atan2(dy, dx);
          if (std::fabs(normalizeAngle(bearing - pose.theta)) > 0.22) { continue; }
          if (std::fabs(normalizeAngle(route[k].theta - bearing)) > 0.60) { continue; }
          core::Pose2D target = route[k];
          target.theta = bearing;
          if (!plan_grid.centerLineClear(pose, target) || !plan_grid.sweptClear(pose, target)) { continue; }
          pick = k;
          break;
        }
        start_trimmed = apply_start_trim(pick, "横向并线段");
      }
      // 贴边重规划时即使当前朝向与横向并线同向, 先朝墙挪几厘米再 90° 拐弯
      // 也会被前向停止余量卡死 (结果每 10s 标一次 blocked 重规划同一路线).
      // 若第一段是 <0.35m 的短并线且紧接着明显折角, 直接从车位置接到折角
      // 之后沿新走向的航点; 需要原地转向时安全层用旋转圆判定.
      if (!start_trimmed && route.size() >= 8) {
        double acc = 0.0;
        bool sharp = false;
        size_t turn_i = 0;
        const size_t scan_max = std::min<size_t>(route.size() - 2, 20);
        for (size_t i = 1; i <= scan_max; ++i) {
          acc += std::hypot(route[i].x - route[i - 1].x,
                            route[i].y - route[i - 1].y);
          if (acc > 0.35) { break; }
          const double hd = std::atan2(route[i + 1].y - route[i].y,
                                       route[i + 1].x - route[i].x);
          if (std::fabs(normalizeAngle(hd - first_hd)) > 0.60) {
            sharp = true;
            turn_i = i;
            break;
          }
        }
        if (sharp) {
          double total = 0.0;
          size_t k0 = turn_i + 1;
          for (size_t j = 1; j < route.size(); ++j) {
            total += std::hypot(route[j].x - route[j - 1].x,
                                route[j].y - route[j - 1].y);
            if (total >= 0.45) { k0 = j; break; }
          }
          size_t pick = route.size();
          for (size_t k = k0; k < route.size() && k <= k0 + 12; ++k) {
            const double dx = route[k].x - pose.x;
            const double dy = route[k].y - pose.y;
            if (std::hypot(dx, dy) < 0.35) { continue; }
            const double bearing = std::atan2(dy, dx);
            double seg_hd = route[k].theta;
            if (k + 1 < route.size()) {
              const double sx = route[k + 1].x - route[k].x;
              const double sy = route[k + 1].y - route[k].y;
              if (std::hypot(sx, sy) > 1e-3) { seg_hd = std::atan2(sy, sx); }
            }
            if (std::fabs(normalizeAngle(bearing - seg_hd)) > 0.60) { continue; }
            core::Pose2D target = route[k];
            target.theta = bearing;
            if (!plan_grid.centerLineClear(pose, target) || !plan_grid.sweptClear(pose, target)) { continue; }
            pick = k;
            break;
          }
          if (apply_start_trim(pick, "贴边短并线+折角")) { start_trimmed = true; }
        }
      }
    }

    core::Path path;
    if (core::turnEvent(pose, route.front())) {
      route.insert(route.begin(),pose);
      legs.insert(legs.begin(),core::CleaningLeg::Turn);
    }
    coverage_legs_.swap(legs);
    in_edge_leg_ = false;
    path.points.reserve(route.size());
    core::Pose2D prev = pose;
    for (const auto & p : route) {
      core::PathPoint pt;
      pt.pose = p;
      // 位置不变 = 原地转 (velocity_x=0), 其余前进 (覆盖不倒车)
      const double step = std::hypot(p.x - prev.x, p.y - prev.y);
      pt.velocity_x = (step < 1e-3) ? 0.0 : 1.0;
      path.points.push_back(pt);
      prev = p;
    }
    if (path.points.size() < 2) {
      current_path_.poses.clear();
      current_core_path_.points.clear();
      coverage_controller_->reset();
      return;
    }

    if (constraint_.active()) {
      std::vector<bool> work;
      for (const auto leg:coverage_legs_)
        work.push_back(leg==core::CleaningLeg::Sweep || leg==core::CleaningLeg::Edge);
      if (!constraint_.plan(path,work,.15)) {
        ROS_WARN("[coverage] no collectible pass: %s",constraint_->reason().c_str());
        publishHardStop();
        failTask(movebase::RESULT_PLAN_FAILED,"FAILED_CONSTRAINT_PLAN");
        return;
      }
    }
    coverage_last_plan_ = now;
    coverage_cursor_ = 0;
    coverage_obstruction_pending_ = false;
    coverage_obstruction_points_.clear();
    coverage_route_ = route;
    coverage_path_core_ = path;
    cov_rot_engaged_ = false;
    cov_next_turn_ = 0;
    cov_rot_dir_ = 0;
    cov_rot_blocked_since_ = ros::Time(0);
    cov_backoff_until_ = ros::Time(0);
    cov_backoff_count_ = 0;
    cov_rot_hold_until_ = ros::Time(0);
    coverage_target_ = route.back();
    coverage_has_target_ = true;
    const core::TimedTrajectory cov_profile = applySpeedProfile(path, action_speed_);
    current_path_ = toRosPath(path, map_frame_, now);
    current_core_path_ = path;
    global_path_pub_.publish(current_path_);
    // Keep the original event geometry independent of the timed velocity profile.
    if (coverage_controller_->getName() != "nmpc") {
      coverage_controller_->setPath(path);
      if (cov_profile.valid && cov_profile.points.size() == path.points.size())
        coverage_controller_->setTrajectory(cov_profile);
    }
    loadCoverageLeg(0);
    coverage_state_ = "COVERING";
    ROS_INFO("[coverage] route: %zu pts (turns=%zu), target=(%.2f,%.2f)", path.points.size(),
             static_cast<size_t>(std::count_if(path.points.begin(), path.points.end(),
          [](const core::PathPoint & p) { return std::fabs(p.velocity_x) < 1e-6; })),
             coverage_target_.x, coverage_target_.y);
  }

  // 覆盖路线统一由 CoverageGrid::buildRoute 生成; 旧 coverage_planner_/buildCoverageCostmap
  // 从未被调用, 已移除 (见架构文档"覆盖三套实现"收敛).

  void publishCoverageOutputs(const ros::Time & stamp, bool force_report, bool same_map = true)
  {
    if (!mb_ || !coverage_grid_.ready() || !current_map_) { return; }
    const auto stats = coverage_grid_.stats();
    const double res = coverage_grid_.info().resolution;
    last_clean_area_ = stats.coveredArea(res);
    last_coverage_rate_ = stats.coverageRate();

    if (same_map) {
      nav_msgs::OccupancyGrid map_msg;
      map_msg.header.frame_id = map_frame_;
      map_msg.header.stamp = stamp;
      map_msg.info = current_map_->info;
      map_msg.data = coverage_grid_.encode();
      mb_->publishCoverageMap(map_msg);
    }
    mb_->publishCoveredArea(same_map ? last_clean_area_ : 0.0);

    const auto quality = coverage_grid_.cleaningStats();
    std::ostringstream os;
    os << "{\"state\":\"" << coverage_state_ << "\","
       << "\"coverage_rate\":" << stats.coverageRate() << ","
       << "\"reachable_rate\":" << (stats.covered + stats.uncovered > 0
         ? static_cast<double>(stats.covered) /
           static_cast<double>(stats.covered + stats.uncovered) : 1.0) << ","
       << "\"covered_area\":" << last_clean_area_ << ","
       << "\"total_area\":" << stats.total * res * res << ","
       << "\"uncovered_area\":" << stats.uncovered * res * res << ","
       << "\"blocked_area\":" << stats.blocked * res * res << ","
       << "\"obstacle_area\":" << stats.obstacle * res * res << ","
       << "\"dynamic_cells\":" << coverage_grid_.dynamicCount() << ","
       << "\"feedback_required\":" << (clean_required_ ? "true" : "false") << ","
       << "\"pending_recovery_m2\":" << quality.pending*res*res << ","
       << "\"collected_pass_m2\":" << quality.collected*res*res << ","
       << "\"wet_alert_cells\":" << quality.wet_alerts << ","
       << "\"dirt_alert_cells\":" << quality.dirt_alerts << ","
       << "\"retry_cells\":" << quality.retries << ","
       << "\"verified_cells\":" << quality.verified << ","
       << "\"unresolved_cells\":" << quality.unresolved << ","
       << "\"route_variant\":" << order_report_.variant << ","
       << "\"route_candidates\":" << order_report_.candidates << ","
       << "\"route_ms\":" << order_report_.planning_ms << ","
       << "\"planned_new_m2\":" << order_report_.cleaning.new_area << ","
       << "\"planned_overlap_m2\":" << order_report_.cleaning.overlap_area << ","
       << "\"planned_transit_m\":" << order_report_.cleaning.transit_m << ","
       << "\"planned_pivots\":" << order_report_.cleaning.pivots << ","
       << "\"planned_starts\":" << order_report_.cleaning.starts << ","
       << "\"planned_seconds\":" << order_report_.cleaning.seconds << ","
       << "\"route_budget_reached\":" << order_report_.budget_reached << ","
       << "\"order_groups\":" << order_report_.partitions << ","
       << "\"order_ms\":" << order_report_.elapsed_ms << ","
       << "\"order_cost\":" << order_report_.cost << ","
       << "\"order_selected\":" << (order_report_.selected ? "true" : "false") << ","
       << "\"order_timeout\":" << (order_report_.timeout ? "true" : "false") << ","
       << "\"order_fallback\":" << (order_report_.fallback ? "true" : "false") << ","
       << "\"linear_slip_limited\":" << (linear_monitor_.limited() ? "true" : "false") << ","
       << "\"slip_limited\":" << (slip_monitor_.limited() ? "true" : "false") << ","
       << "\"load_limited\":" << (load_monitor_.limited() ? "true" : "false") << ","
       << "\"partial\":" << (coverage_partial_ ? "true" : "false") << ","
       << "\"completion_reason\":\"" << coverage_completion_reason_ << "\","
       << "\"dynamic_area\":" << coverage_grid_.dynamicCount() * res * res << ","
       << "\"unreachable\":[";
    const auto regions = coverage_grid_.blockedRegions(1);
    for (size_t r = 0; r < regions.size(); ++r) {
      if (r > 0) { os << ","; }
      os << "[";
      for (size_t i = 0; i < regions[r].size(); ++i) {
        if (i > 0) { os << ","; }
        os << "[" << regions[r][i].x << "," << regions[r][i].y << "]";
      }
      os << "]";
    }
    os << "]}";
    const std::string json = os.str();
    mb_->publishCoverageStatus(json);

    if (!coverage_report_path_.empty() &&
        (force_report || coverage_state_ == "DONE" || coverage_state_ == "STOPPED")) {
      std::ofstream out(coverage_report_path_ + "/coverage_report.json");
      if (out.is_open()) { out << json; }
    }
  }

  // Receding-horizon runout. Each candidate must collect all outstanding
  // samples, stay inside this job and clear both the local and global maps.
  void executeRunout(const core::Pose2D & pose)
  {
    if (!constraint_->pending()) {
      publishHardStop();
      if (std::fabs(current_velocity_.linear.x)<.025 &&
          std::fabs(current_velocity_.angular.z)<.05) finishCoverage();
      return;
    }
    coverage_state_="DRAINING";
    const auto map=buildStartClearedCostmap(pose,0.,false,true);
    for (const auto & path:constraint_->runouts()) {
      const auto & pts=path.points;
      if (pts.size()<2 || !pathFootprintClear(path,nullptr,nullptr,&map)) continue;
      bool clear=true;
      for (size_t i=1;i<pts.size();++i) {
        if (!coverage_grid_.contains(pts[i].pose) ||
            !coverage_grid_.sweptClear(pts[i-1].pose,pts[i].pose)) { clear=false; break; }
      }
      if (!clear) continue;
      const double ds=pose.distanceTo(pts[1].pose);
      if (ds<1e-6) continue;
      const double k=normalizeAngle(pts[1].pose.theta-pose.theta)/ds;
      geometry_msgs::Twist cmd;
      cmd.linear.x=std::min({action_speed_,constraint_.speed(),
        std::max(.04,pose.distanceTo(pts.back().pose)*.8)});
      cmd.angular.z=cmd.linear.x*k;
      if (!constraint_->accepts(toCoreVelocity(cmd))) continue;
      current_path_=toRosPath(path,map_frame_,ros::Time::now());
      path_pub_.publish(current_path_);
      publishCommand(cmd,true);
      recordActionTraveled();
      publishActionOutputs();
      return;
    }
    ROS_WARN_THROTTLE(1.,"[coverage] runout unavailable at (%.2f,%.2f,%.2f) pending=%zu",
                      pose.x,pose.y,pose.theta,constraint_->pending());
    coverage_state_="DRAIN_BLOCKED";
    publishHardStop();
    publishActionOutputs();
  }

  void finishCoverage()
  {
    if (!coverage_active_) { return; }
    publishHardStop();
    if (constraint_.active() && !constraint_.draining()) {
      constraint_.drain();
      coverage_state_="DRAIN_WAIT";
      return;
    }
    if (coverage_config_.post_pass_inspection && !retry_pending_ &&
        coverage_grid_.cleaningStats().unresolved) {
      const auto now=ros::Time::now();
      if (inspection_wait_.isZero()) inspection_wait_=now;
      if ((now-inspection_wait_).toSec()<1.) {
        coverage_state_="WAIT_INSPECTION";
        return;
      }
    }
    const core::Pose2D pose = toCorePose(current_pose_);
    coverage_grid_.markUnreachable(pose);
    const auto reachable_stats = coverage_grid_.stats();
    const double reachable_cells = static_cast<double>(
      reachable_stats.covered + reachable_stats.uncovered);
    const double reachable_rate = reachable_cells > 0.0
      ? static_cast<double>(reachable_stats.covered) / reachable_cells : 1.0;
    if (coverage_grid_.hasAnyUncovered()) {
      coverage_grid_.markAllUncoveredBlocked();
    }
    const auto final_stats = coverage_grid_.stats();
    const auto quality = coverage_grid_.cleaningStats();
    const bool check_water = quality.pending || quality.wet_alerts;
    const bool unverified = verify_clean_ && quality.unresolved;
    const bool partial = unverified || check_water ||
      reachable_rate < coverage_complete_rate_ ||
      (quality.retries && final_stats.blocked > 0);
    coverage_partial_ = partial;
    coverage_completion_reason_ = unverified ? "inspection_unverified" : check_water ? "recovery_unverified" :
      (partial ? "uncovered_remaining_or_timeout" : "threshold_reached");
    coverage_state_ = partial ? "PARTIAL" : "DONE";
    publishCoverageOutputs(ros::Time::now(), true);
    coverage_active_ = false;
    coverage_has_target_ = false;
    current_path_.poses.clear();
    if (coverage_controller_) { coverage_controller_->reset(); }
    finishTask(partial ? movebase::RESULT_NO_PROGRESS : movebase::RESULT_SUCCESS,
               partial ? "PARTIAL" : "SUCCEEDED");
    const double res = current_map_ ? current_map_->info.resolution : 0.05;
    ROS_INFO("[coverage] %s: rate=%.3f reachable_rate=%.3f covered=%.2f m2 blocked=%.2f m2",
             partial ? "partial" : "done", final_stats.coverageRate(), reachable_rate,
             static_cast<double>(final_stats.covered) * res * res,
             static_cast<double>(final_stats.blocked) * res * res);
  }

  void abortCoverageMapChange(int code, const std::string & reason)
  {
    if (!coverage_active_) return;
    publishHardStop();
    ++coverage_epoch_;
    coverage_grid_.breakSweep();
    coverage_partial_ = true;
    coverage_completion_reason_ = "map_changed";
    // Retain the old task's final statistics only in its report and action result.
    stopCoverageInternal(false);
    failTask(code, reason);
  }

  void stopCoverageInternal(bool same_map = true)
  {
    if (!coverage_active_) { return; }
    coverage_active_ = false;
    coverage_state_ = "STOPPED";
    coverage_has_target_ = false;
    current_path_.poses.clear();
    if (coverage_controller_) { coverage_controller_->reset(); }
    publishCoverageOutputs(ros::Time::now(), true, same_map);
  }

  std::string navigationStateName() const
  {
    if (coverage_active_) { return coverage_state_; }
    if (recovery_stage_ != RecoveryStage::NONE) { return "RECOVERY"; }
    if (planning_active_) { return "PLANNING"; }
    if (safety_waiting_) { return "WAITING_OBSTACLE"; }
    if (is_navigating_) { return "NAVIGATING"; }
    if (goal_status_.rfind("FAILED", 0) == 0) { return "FAILED"; }
    if (goal_status_.rfind("STOPPED", 0) == 0) { return "STOPPED"; }
    return "IDLE";
  }

  void setGoalStatus(const std::string & status)
  {
    goal_status_ = status;
    std_msgs::String msg;
    msg.data = status;
    if (goal_status_pub_) goal_status_pub_.publish(msg);
  }

  void publishTrackedObstacles()
  {
    if (!tracked_obs_pub_) return;
    visualization_msgs::MarkerArray arr;
    std::vector<core::TrackedObstacle> tracks;
    {
      std::lock_guard<std::mutex> dk(data_mu_);
      tracks = tracker_.tracked();
    }
    for (const auto & t : tracks) {
      visualization_msgs::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = ros::Time::now();
      m.ns = "tracked_obstacles";
      m.id = t.id;
      m.type = visualization_msgs::Marker::CYLINDER;
      m.action = visualization_msgs::Marker::ADD;
      m.pose.position.x = t.x;
      m.pose.position.y = t.y;
      m.pose.position.z = 0.25;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = 2.0 * t.radius;
      m.scale.z = 0.5;
      m.color.a = 0.65;
      m.color.r = 1.0;
      m.color.g = t.speed() > 0.15 ? 0.2 : 0.8;
      m.color.b = 0.2;
      m.lifetime = ros::Duration(0.5);
      arr.markers.push_back(m);
    }
    tracked_obs_pub_.publish(arr);
  }

  void publishFootprintPolygon()
  {
    if (!footprint_pub_ || movebase_footprint_.empty()) { return; }
    // 必须与 /local_costmap、/global_costmap 同系 (map), 否则叠图会差 map->odom 的旋转。
    if (current_pose_.header.frame_id != global_frame_) { return; }
    geometry_msgs::PolygonStamped msg;
    msg.header = current_pose_.header;
    msg.header.stamp = ros::Time::now();
    const double yaw = yawFromQuat(current_pose_.pose.orientation);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    msg.polygon.points.reserve(movebase_footprint_.size());
    for (const auto & p : movebase_footprint_) {
      geometry_msgs::Point32 q;
      q.x = static_cast<float>(current_pose_.pose.position.x + p.x * cy - p.y * sy);
      q.y = static_cast<float>(current_pose_.pose.position.y + p.x * sy + p.y * cy);
      q.z = 0.0f;
      msg.polygon.points.push_back(q);
    }
    footprint_pub_.publish(msg);
  }

  std::string controlTimingJson() const
  {
    std::vector<double> v;
    {
      std::lock_guard<std::mutex> lk(timing_mu_);
      v.assign(control_ms_window_.begin(), control_ms_window_.end());
    }
    if (v.empty()) return "{\"samples\":0}";
    std::sort(v.begin(), v.end());
    auto pct = [&](double p) {
      const double s = p * static_cast<double>(v.size() - 1);
      const size_t lo = static_cast<size_t>(std::floor(s));
      const size_t hi = std::min(v.size() - 1, static_cast<size_t>(std::ceil(s)));
      const double f = s - static_cast<double>(lo);
      return v[lo] * (1.0 - f) + v[hi] * f;
    };
    int over100 = 0;
    for (double x : v) if (x > 100.0) ++over100;
    std::ostringstream os;
    os << "{\"samples\":" << v.size()
       << ",\"p50_ms\":" << pct(0.50)
       << ",\"p95_ms\":" << pct(0.95)
       << ",\"p99_ms\":" << pct(0.99)
       << ",\"max_ms\":" << v.back()
       << ",\"over_100ms\":" << over100 << "}";
    return os.str();
  }

  static std::string navJsonEscape(const std::string & in)
  {
    std::ostringstream o;
    for (unsigned char c : in) {
      switch (c) {
        case '"': o << "\\\""; break;
        case '\\': o << "\\\\"; break;
        case '\n': o << "\\n"; break;
        case '\r': o << "\\r"; break;
        case '\t': o << "\\t"; break;
        default:
          if (c < 0x20) { o << ' '; }
          else { o << static_cast<char>(c); }
          break;
      }
    }
    return o.str();
  }

  static const char * localizationHealthName(core::LocalizationHealth h)
  {
    switch (h) {
      case core::LocalizationHealth::READY: return "READY";
      case core::LocalizationHealth::LIMITED: return "LIMITED";
      case core::LocalizationHealth::HOLD: return "HOLD";
      case core::LocalizationHealth::LOST: return "LOST";
    }
    return "UNKNOWN";
  }

  /// /nav/debug/state (std_msgs/String, JSON): one topic for debug_hmi nav plugin
  /// + canvas overlay. Geometry is in map frame; footprint is in base frame.
  void navDebugStateCallback(const ros::TimerEvent &)
  {
    publishNavDebugState();
  }

  void publishNavDebugState()
  {
    if (!nav_debug_pub_) { return; }
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    updateCurrentPose();
    const ros::Time now = ros::Time::now();
    const double px = current_pose_.pose.position.x;
    const double py = current_pose_.pose.position.y;
    const double pyaw = yawFromQuat(current_pose_.pose.orientation);
    const bool pose_valid = current_pose_.header.frame_id == global_frame_;
    const double cy = std::cos(pyaw), sy = std::sin(pyaw);
    auto jnum = [](double v) {
      if (!std::isfinite(v)) { return std::string("null"); }
      std::ostringstream s; s << v; return s.str();
    };
    auto jstr = [](const std::string & v) {
      return std::string("\"") + navJsonEscape(v) + "\"";
    };
    auto write_poly = [&](std::ostream & o, const std::vector<std::pair<double, double>> & poly) {
      o << "[";
      for (size_t i = 0; i < poly.size(); ++i) {
        if (i) { o << ","; }
        o << "[" << jnum(poly[i].first) << "," << jnum(poly[i].second) << "]";
      }
      o << "]";
    };
    auto transform_poly = [&](const std::vector<std::pair<double, double>> & src) {
      std::vector<std::pair<double, double>> out;
      out.reserve(src.size());
      for (const auto & q : src) {
        out.emplace_back(px + cy * q.first - sy * q.second,
                         py + sy * q.first + cy * q.second);
      }
      return out;
    };

    geometry_msgs::Twist cmd_snapshot;
    bool cmd_input_zero = true;
    {
      std::lock_guard<std::mutex> olk(output_mu_);
      cmd_snapshot = last_published_cmd_;
      cmd_input_zero = last_cmd_input_zero_.load();
    }

    const geometry_msgs::PoseStamped & gpose =
      (has_effective_goal_ && !effective_goal_pose_.header.frame_id.empty())
      ? effective_goal_pose_ : goal_pose_;
    const bool goal_valid = !gpose.header.frame_id.empty();
    const double gx = gpose.pose.position.x;
    const double gy = gpose.pose.position.y;
    const double gyaw = yawFromQuat(gpose.pose.orientation);

    const auto & ros_path = current_path_.poses;
    const size_t path_n = ros_path.size();
    const size_t path_max = 240;
    const size_t path_stride = path_n > path_max ? (path_n + path_max - 1) / path_max : 1;
    std::ostringstream path_os;
    path_os << "[";
    size_t path_emitted = 0;
    for (size_t i = 0; i < path_n; i += path_stride) {
      const auto & q = ros_path[i];
      if (path_emitted++) { path_os << ","; }
      path_os << "[" << jnum(q.pose.position.x) << "," << jnum(q.pose.position.y)
              << "," << jnum(yawFromQuat(q.pose.orientation)) << "]";
    }
    if (path_n > 0 && (path_n - 1) % path_stride != 0) {
      const auto & q = ros_path[path_n - 1];
      if (path_emitted++) { path_os << ","; }
      path_os << "[" << jnum(q.pose.position.x) << "," << jnum(q.pose.position.y)
              << "," << jnum(yawFromQuat(q.pose.orientation)) << "]";
    }
    path_os << "]";

    const core::LocalizationHealth lh = localizationHealthState();
    std::vector<std::pair<double, double>> stop_map, slow_map;
    const bool safety_zone_valid = safety_enabled_ &&
      (last_safety_state_ == "STOP" || last_safety_state_ == "SLOWDOWN" ||
       last_safety_state_ == "APPROACH");
    if (safety_zone_valid) {
      stop_map = transform_poly(safety_monitor_.lastStopPolygon());
      slow_map = transform_poly(safety_monitor_.lastSlowPolygon());
    }
    const core::EdgeCleaningState & active_edge =
      coverage_active_ ? coverage_edge_state_ : edge_state_;
    const core::CoverageStats cov_stats =
      (coverage_grid_.ready() ? coverage_grid_.stats() : core::CoverageStats{});

    std::ostringstream os;
    os << "{\"version\":1,\"stamp\":" << jnum(now.toSec())
       << ",\"frame\":" << jstr(global_frame_)
       << ",\"state\":" << jstr(navigationStateName())
       << ",\"goal_status\":" << jstr(goal_status_)
       << ",\"navigating\":" << (is_navigating_ ? "true" : "false")
       << ",\"planning\":" << (planning_active_ ? "true" : "false")
       << ",\"paused\":" << (is_paused_ ? "true" : "false")
       << ",\"task_active\":" << (task_active_ ? "true" : "false")
       << ",\"recovery\":{\"stage\":" << static_cast<int>(recovery_stage_)
       << ",\"attempts\":" << recovery_attempts_
       << ",\"replan_count\":" << replan_count_
       << ",\"replan_fail\":" << replan_fail_count_ << "}"
       << ",\"pose\":{\"valid\":" << (pose_valid ? "true" : "false")
       << ",\"x\":" << jnum(px) << ",\"y\":" << jnum(py)
       << ",\"yaw\":" << jnum(pyaw) << "}"
       << ",\"goal\":{\"valid\":" << (goal_valid ? "true" : "false")
       << ",\"x\":" << jnum(gx) << ",\"y\":" << jnum(gy)
       << ",\"yaw\":" << jnum(gyaw) << "}"
       << ",\"velocity\":{\"cmd_v\":" << jnum(cmd_snapshot.linear.x)
       << ",\"cmd_w\":" << jnum(cmd_snapshot.angular.z)
       << ",\"input_zero\":" << (cmd_input_zero ? "true" : "false")
       << ",\"v\":" << jnum(current_velocity_.linear.x)
       << ",\"w\":" << jnum(current_velocity_.angular.z) << "}"
       << ",\"planner\":{\"name\":" << jstr(planner_name_)
       << ",\"profile\":" << jstr(motion_profile_)
       << ",\"controller\":" << jstr(active_controller_name_.empty() ? controller_name_ : active_controller_name_)
       << ",\"path_controller\":" << jstr(path_controller_name_)
       << ",\"coverage_controller\":" << jstr(coverage_controller_name_)
       << ",\"plan_ms\":" << jnum(last_plan_ms_)
       << ",\"path_points\":" << path_n
       << ",\"path_turn_deg\":" << jnum(last_path_turn_deg_)
       << ",\"fallback\":" << (last_plan_used_fallback_.load() ? "true" : "false")
       << ",\"plan_truncated\":" << (plan_truncated_ ? "true" : "false")
       << ",\"goal_tolerance\":" << jnum(planner_goal_tolerance_)
       << ",\"robot_radius\":" << jnum(robot_radius_)
       << ",\"inflation_radius\":" << jnum(inflation_radius_)
       << ",\"footprint_aware\":" << ((planner_strategy_ && planner_strategy_->supportsFootprint()) ? "true" : "false")
       << "}"
       << ",\"localization\":{\"health\":" << jstr(localizationHealthName(lh))
       << ",\"health_id\":" << static_cast<int>(lh)
       << ",\"scale\":" << jnum(slamHealthScale())
       << ",\"motion_gate\":" << jstr(motion_gate_)
       << ",\"motion_health\":" << static_cast<int>(motionHealth())
       << ",\"axis_error_budget_m\":" << jnum(motion_risk_.error_m)
       << ",\"motion_reason\":" << jstr(motion_reason_)
       << ",\"matching\":" << jnum(last_slam_matching_)
       << ",\"degrade_matching\":" << jnum(slam_degrade_matching_)
       << ",\"loc_status\":" << static_cast<int>(last_slam_status_)
       << ",\"slam_mode\":" << static_cast<int>(last_slam_pipeline_mode_)
       << ",\"source_age\":" << jnum(last_slam_info_stamp_.isZero() ? -1.0 : (now - last_slam_info_stamp_).toSec())
       << "}"
       << ",\"goal_pose\":[" << jnum(gx) << "," << jnum(gy) << "," << jnum(gyaw) << "]"
       << ",\"path\":" << path_os.str()
       << ",\"footprint\":[";
    for (size_t i = 0; i < configured_footprint_.size(); ++i) {
      if (i) { os << ","; }
      os << "[" << jnum(configured_footprint_[i].first) << ","
         << jnum(configured_footprint_[i].second) << "]";
    }
    os << "],\"safety\":{\"enabled\":" << (safety_enabled_ ? "true" : "false")
       << ",\"state\":" << jstr(last_safety_state_)
       << ",\"scale\":" << jnum(last_safety_scale_)
       << ",\"hard_stop\":" << (last_safety_hard_stop_ ? "true" : "false")
       << ",\"stop_count\":" << safety_monitor_.lastStopCount()
       << ",\"slow_count\":" << safety_monitor_.lastSlowCount()
       << ",\"point_count\":" << safety_monitor_.lastPointCount()
       << ",\"threshold\":" << safety_monitor_.lastThreshold()
       << ",\"slowdown_enabled\":" << (safety_slowdown_enabled_ ? "true" : "false")
       << ",\"dynamic\":" << (safety_dynamic_geometry_ ? "true" : "false")
       << ",\"geometry_kind\":" << jstr(safety_monitor_.lastGeometryKind())
       << ",\"stop_polygon\":";
    write_poly(os, stop_map);
    os << ",\"slow_polygon\":";
    write_poly(os, slow_map);
    os << "}"
       << ",\"coverage\":{\"active\":" << (coverage_active_ ? "true" : "false")
       << ",\"state\":" << jstr(coverage_state_)
       << ",\"partial\":" << (coverage_partial_ ? "true" : "false")
       << ",\"completion_reason\":" << jstr(coverage_completion_reason_)
       << ",\"ready\":" << (coverage_grid_.ready() ? "true" : "false")
       << ",\"rate\":" << jnum(cov_stats.coverageRate())
       << ",\"total\":" << cov_stats.total
       << ",\"covered\":" << cov_stats.covered
       << ",\"uncovered\":" << cov_stats.uncovered
       << ",\"blocked\":" << cov_stats.blocked
       << ",\"obstacle\":" << cov_stats.obstacle
       << ",\"unknown\":" << cov_stats.unknown
       << ",\"dynamic_cells\":" << (coverage_grid_.ready() ? coverage_grid_.dynamicCount() : 0)
       << ",\"sweep_width\":" << jnum(coverage_sweep_width_)
       << ",\"tool_offset_x\":" << jnum(coverage_config_.tool_offset_x)
       << ",\"tool_offset_y\":" << jnum(coverage_config_.tool_offset_y)
       << ",\"tool_width\":" << jnum(coverage_config_.tool_width)
       << ",\"polygon\":[";
    for (size_t i = 0; i < coverage_display_polygon_.size(); ++i) {
      if (i) { os << ","; }
      os << "[" << jnum(coverage_display_polygon_[i].x) << ","
         << jnum(coverage_display_polygon_[i].y) << "]";
    }
    os << "]"
       << "}"
       << ",\"edge\":{\"enabled\":" << (edge_cleaning_enabled_ ? "true" : "false")
       << ",\"active\":" << ((edge_side_ != 0 || (coverage_active_ && coverage_edge_side_ != 0)) ? "true" : "false")
       << ",\"side\":" << (coverage_active_ && coverage_edge_side_ ? coverage_edge_side_ : edge_side_)
       << ",\"tracking\":" << (active_edge.tracking ? "true" : "false")
       << ",\"lost\":" << (active_edge.lost ? "true" : "false")
       << ",\"gap\":" << jnum(active_edge.gap)
       << ",\"confidence\":" << jnum(active_edge.confidence)
       << ",\"reason\":" << jstr(active_edge.reason)
       << "}"
       << "}";
    std_msgs::String msg;
    msg.data = os.str();
    nav_debug_pub_.publish(msg);
  }

  void diagnosticsCallback(const ros::TimerEvent &)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);    // footprint 与任务状态无关: 1Hz 直发 (体积极小), RViz 在 idle 时也能看到车体轮廓
    // 位姿只认 TF: idle 时控制环不跑, 这里补一次刷新, 保证 footprint 是最新的 map 位姿。
    updateCurrentPose();
    publishFootprintPolygon();
    if (!diagnostics_pub_) return;
    size_t track_count = 0, scan_pts = 0, scan_cap = 0, track_cap = 0;
    size_t voxels = 0, zones = 0;
    {
      std::lock_guard<std::mutex> lk(layers_mu_);
      voxels = voxel_layer_.size();
      zones = keepout_layer_ ? keepout_layer_->polygonCount() : 0;
    }
    {
      std::lock_guard<std::mutex> dk(data_mu_);
      track_count = tracker_.tracked().size();
      scan_pts = laser_points_.size();
      scan_cap = laser_points_.capacity();
      track_cap = tracker_points_.capacity();
    }
    std::ostringstream os;
    os << "{\"state\":\"" << (is_navigating_ ? "NAVIGATING" : "IDLE")
       << "\",\"goal_status\":\"" << goal_status_
       << "\",\"safety\":\"" << last_safety_state_
       << "\",\"safety_scale\":" << last_safety_scale_
       // health_scale: 定位退化时的速度缩放 (1.0 = 未降速). 现场"为什么慢"
       // 先看这两个数: safety_scale(安全层) 与 health_scale(定位质量)
       << ",\"health_scale\":" << slamHealthScale()
       // recovery: 卡住时最需要知道"恢复跑到第几次/哪一步", 否则现场只看到车不动
       << ",\"recovery_attempts\":" << recovery_attempts_
       << ",\"recovery_stage\":" << static_cast<int>(recovery_stage_)
       << ",\"replan_count\":" << replan_count_
       << ",\"replan_fail\":" << replan_fail_count_
       << ",\"plan_ms\":" << last_plan_ms_
       << ",\"path_points\":" << current_path_.poses.size()
       << ",\"path_turn_deg\":" << last_path_turn_deg_
       << ",\"planner\":\"" << planner_name_ << "\""
       << ",\"profile\":\"" << motion_profile_ << "\""
       << ",\"controller\":\"" << controller_name_ << "\""
       << ",\"planner_footprint\":" << configured_footprint_.size()
       << ",\"tracks\":" << track_count
       << ",\"task_state\":\"" << navigationStateName() << "\""
       << ",\"voxels\":" << voxels
       << ",\"keepout\":" << zones
       << ",\"speed_zones\":" << speed_limit_layer_.size()
       << ",\"loc_health\":" << static_cast<int>(last_slam_status_)
       << ",\"loc_gate\":" << static_cast<int>(localizationHealthState())
       << ",\"loc_state\":" << (last_slam_info_stamp_.isZero() ? 0 : 1)
       << ",\"scan_pts\":" << scan_pts
       << ",\"scan_cap\":" << scan_cap
       << ",\"track_pts_cap\":" << track_cap
       << ",\"map_w\":" << (current_map_ ? static_cast<int>(current_map_->info.width) : -1)
       << ",\"map_h\":" << (current_map_ ? static_cast<int>(current_map_->info.height) : -1)
       << ",\"goal_path\":" << action_goal_.tracking_path.size()
       << ",\"cmd_path\":" << action_cmd_.path.size()
       << ",\"odom_age\":" << (last_odom_stamp_.isZero() ? -1.0 : (ros::Time::now() - last_odom_stamp_).toSec())
       // odom 系位姿 (frame_id 会打出 "odom"): 与 map 系位姿对照, 便于现场区分"两系混用"
       << ",\"odom_pose\":{\"frame\":\"" << odom_pose_.header.frame_id << "\""
       << ",\"x\":" << odom_pose_.pose.position.x
       << ",\"y\":" << odom_pose_.pose.position.y
       << ",\"yaw\":" << (yawFromQuat(odom_pose_.pose.orientation) * 57.2957795) << "}"
       << ",\"drive_severity\":" << adaptive_.severity
       << ",\"drive_confidence\":" << adaptive_.confidence
       << ",\"drive_speed_scale\":" << adaptive_.speed
       << ",\"drive_turn_scale\":" << adaptive_.turn
       << ",\"drive_accel_scale\":" << adaptive_.acceleration
       << ",\"edge_observation\":\"" << (coverage_active_ ? coverage_edge_state_.reason :
                                              edge_state_.reason) << "\""
       << ",\"metrics\":" << motion_metrics_.toJsonSummary()
       << ",\"control_timing\":" << controlTimingJson()
       << "}";
    std_msgs::String msg;
    msg.data = os.str();
    diagnostics_pub_.publish(msg);
  }

  // ---- costmap ----
  void wakeCostmapWorker()
  {
    {
      std::lock_guard<std::mutex> lk(costmap_worker_mu_);
      costmap_worker_wake_ = true;
    }
    costmap_worker_cv_.notify_one();
  }

  void costmapWorkerLoop()
  {
    const double rate = costmap_update_rate_ > 0.0 ? costmap_update_rate_ : 10.0;
    const auto period = std::chrono::duration<double>(1.0 / rate);
    while (true) {
      {
        std::unique_lock<std::mutex> lk(costmap_worker_mu_);
        costmap_worker_cv_.wait_for(lk, period, [this] {
          return costmap_worker_stop_.load() || costmap_worker_wake_;
        });
        if (costmap_worker_stop_.load()) break;
        costmap_worker_wake_ = false;
      }
      updateCostmap();
      publishLocalCostmap(ros::TimerEvent());
    }
  }

  // 规划视图去孤立障碍: 占据格若 8 邻域里 <=1 个占据格, 判为建图噪点并清空.
  // 3D 雷达斜装、原地转向和行人拖影都会在栅格上留下 1~2 格的假障碍; 规划器
  // 按 100=碰撞判定, 一个孤立格就能让 Hybrid A* 报 "Start/Goal in obstacle",
  // 或者把 2.3m 的货架通道切成互不连通的小块. /map 本身不做修改.
  static void removeIsolatedObstacles(std::vector<int8_t> & data,
                                      unsigned int w, unsigned int h)
  {
    if (data.size() != static_cast<size_t>(w) * h) { return; }
    const std::vector<int8_t> src = data;
    const auto occupied = [&](int x, int y) -> int {
      if (x < 0 || y < 0 || x >= static_cast<int>(w) || y >= static_cast<int>(h)) { return 0; }
      return src[static_cast<size_t>(y) * w + x] > 50 ? 1 : 0;
    };
    for (unsigned int y = 0; y < h; ++y) {
      for (unsigned int x = 0; x < w; ++x) {
        const size_t i = static_cast<size_t>(y) * w + x;
        if (src[i] <= 50) { continue; }
        int neighbors = 0;
        for (int dy = -1; dy <= 1 && neighbors <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) { continue; }
            neighbors += occupied(static_cast<int>(x) + dx, static_cast<int>(y) + dy);
          }
        }
        if (neighbors <= 1) { data[i] = core::kCostFree; }
      }
    }
  }

  void updateCostmap()
  {
    std::lock_guard<std::mutex> costmap_lk(costmap_mu_);
    const auto revision = layout_revision_.load();
    nav_msgs::OccupancyGrid::ConstPtr map;
    uint64_t map_seq = 0;
    {
      std::lock_guard<std::mutex> mp(map_ptr_mu_);
      map = current_map_;
      map_seq = map_seq_;
    }
    if (!map) { return; }
    std::vector<geometry_msgs::Point> scan_points;
    ros::Time scan_stamp;
    {
      std::lock_guard<std::mutex> dk(data_mu_);
      scan_points = laser_points_;
      scan_stamp = last_scan_stamp_;
    }
    std::lock_guard<std::mutex> map_lk(map_mu_);

    const unsigned int w = map->info.width;
    const unsigned int h = map->info.height;
    const float res = map->info.resolution;
    const double ox = map->info.origin.position.x;
    const double oy = map->info.origin.position.y;
    if (w == 0 || h == 0 ||
        static_cast<uint64_t>(w) * static_cast<uint64_t>(h) > 4000000ULL) {
      ROS_ERROR_THROTTLE(2.0,
        "[rosiwit_navigation_ros1] rejecting abnormal map %ux%u for costmap", w, h);
      return;
    }

    const bool refresh_layout = global_dirty_.exchange(false) || revision != built_layout_.load() ||
      planner_static_seq_ != map_seq || !planner_smooth_grid_;
    const bool need_global = refresh_layout || last_global_costmap_update_.isZero() ||
      (ros::Time::now() - last_global_costmap_update_).toSec() >= 1.0;
    if (planner_strategy_ && need_global) {
      if (!planner_static_layer_ || !keepout_layer_) { return; }
      // Only static + keepout layers participate here. Local sensors are refreshed below.
      if (refresh_layout) {
        // B1: 规划视图 = StaticLayer + KeepoutLayer.
        // 未配置禁行区时输出与旧实现逐格相同 (0/254/255).
        core::LayerConfig cfg;
        cfg.width = w;
        cfg.height = h;
        cfg.resolution = res;
        cfg.map_origin_x = ox;
        cfg.map_origin_y = oy;
        cfg.window_x = 0;
        cfg.window_y = 0;
        // StaticLayer::setOccupancy 是**整图 vector 拷贝**; 以前 1Hz(规划)+5Hz(局部)
        // 各拷一次, 大地图上是几十 MB/s 的无谓 memcpy。按 map 版本去重。
        if (planner_static_seq_ != map_seq) {
          planner_static_layer_->setOccupancy(map->data, w, h);
          planner_static_seq_ = map_seq;
        }
        std::vector<int8_t> semantic;
        {
          std::lock_guard<std::mutex> lk(layers_mu_);
          keepout_layer_->setActive(keepout_enabled_);
          planner_layers_.configure(cfg, core::kCostFree);
          planner_layers_.update(ros::Time::now().toSec());
          semantic = planner_layers_.combined();
        }

        // 规划视图清理（只影响规划/发布的可视化，不动 /map）:
        //   1) 去掉孤立占据格 —— 仿真里 3D 雷达斜装 + 原地转向 + 行人拖影会留下
        //      单格假障碍，规划器按 100=碰撞处理，会判 "Start/Goal in obstacle"，
        //      也会把 2.3m 货架通道切碎；
        //   2) 把机器人脚下清空 —— 自身残影常驻在当前位姿，导致每次规划都
        //      "Start in obstacle"，而机器人所在位置在物理上必然是空的。
        // 真实近处障碍仍由 /scan 安全层（safety_*）实时兜底。
        removeIsolatedObstacles(semantic, w, h);
        planner_view_cache_.reset(cfg, std::move(semantic));
      }
      std::vector<int8_t> semantic;
      bool changed = false;
      {
        double sx = 0.0, sy = 0.0;
        bool have_pose = false;
        try {
          const geometry_msgs::TransformStamped tf = tf_buffer_.lookupTransform(
            map_frame_, robot_frame_, ros::Time(0), ros::Duration(0.02));
          sx = tf.transform.translation.x;
          sy = tf.transform.translation.y;
          have_pose = true;
        } catch (tf2::TransformException &) {
          have_pose = false;
        }
        changed = planner_view_cache_.refresh(have_pose, sx, sy, robot_radius_ + 0.05, semantic);
      }

      if (changed) {
        auto grid = std::make_shared<core::CostmapGrid>();
        grid->info.width = w;
        grid->info.height = h;
        grid->info.resolution = res;
        grid->info.origin.position.x = ox;
        grid->info.origin.position.y = oy;
        grid->data = map->data;

        core::Costmap cm;
        cm.grid = grid;
        cm.width = w;
        cm.height = h;
        cm.resolution = res;
        cm.origin_x = ox;
        cm.origin_y = oy;
        cm.data = semantic;
        // unknown(-1) 策略: 以前整条链路都按"100=碰撞"处理, 只要路径/足迹碰到一块
        // 没扫到的地方就整条路径作废 (实测 2026-10-31: 机器人停在未建图的口袋旁边,
        // 每次规划都在"第 5 点车体压到 cost=-1"处被拒 -> FAILED_PATH_FOOTPRINT)。
        // 语义上 -1 只是"没有数据", 既不是墙也不是代价; 这里按参数把它折成高代价
        // (默认 99), 规划器会尽量避免, 但不会因为一块空洞就拒绝整条路径。
        // 真实障碍仍由 100 与安全层(实时 /scan)兜底。
        const int8_t unknown_repl = static_cast<int8_t>(
          std::max(1, std::min(99, unknown_cost_)));
        const auto fixUnknown = [&](std::vector<int8_t> & v) {
          if (!allow_unknown_) { return; }
          for (auto & c : v) { if (c < 0) { c = unknown_repl; } }
        };
        // 规划器两套数组都要改: hybrid 的 isObstacle 读 data(), 足迹检查读 grid->data.
        fixUnknown(cm.data);
        if (grid) { fixUnknown(grid->data); }
        // /scan 是实时传感器障碍层: 只进入 local costmap/controller/safety,
        // 不能直接写成 global planner 的 lethal。否则 15Hz 的瞬态点会被 A*
        // 当成全局永久障碍, 形成大面积假墙并让全局路径无法生成.
        // The capability probe never plans. Only the actual worker needs
        // planner-specific distance fields or search buffers.
        planner_costmap_ = std::move(cm);
        m_has_planner_costmap_ = true;

        // 膨胀并发布供 RViz 可视化
        const int inflate_cells = static_cast<int>(std::ceil(inflation_radius_ / res));
        const int safety_cells = std::max(1, static_cast<int>(std::ceil(robot_radius_ / res)));
        std::vector<int8_t> display =
          core::inflatedCostmap(semantic, w, h, safety_cells, inflate_cells);
        // 显示/平滑视图与规划器保持同一套数值: 否则 /makeplan_map 上还是一片 -1,
        // 现场看到的"未知区"和规划器实际用的"99 代价"不一致, 排查时会被误导。
        fixUnknown(display);

        // 平滑器只看得见传进去的栅格: 以前传的是 raw (0/100) 的 planner_costmap_.grid,
        // 于是它把回退 A* 的折线"拉直"进 99 膨胀区 —— 用户看到的就是"规划穿过代价区"。
        // 这里存一份膨胀后的图 (display, 99=内切/膨胀带), 平滑必须在这上面判定。
        {
          auto smooth_grid = std::make_shared<core::CostmapGrid>();
          smooth_grid->info = grid->info;
          smooth_grid->data = std::move(display);
          planner_smooth_grid_ = std::move(smooth_grid);
        }
      }

      // Keep the original publication cadence even when the grid is unchanged.
      nav_msgs::OccupancyGrid costmap_msg;
      costmap_msg.header.frame_id = map_frame_;
      costmap_msg.header.stamp = ros::Time::now();
      costmap_msg.info.resolution = res;
      costmap_msg.info.width = w;
      costmap_msg.info.height = h;
      costmap_msg.info.origin.position.x = ox;
      costmap_msg.info.origin.position.y = oy;
      costmap_msg.info.origin.orientation.w = 1.0;
      costmap_msg.data = planner_smooth_grid_->data;
      global_costmap_pub_.publish(costmap_msg);
      if (mb_) { mb_->publishPlanMap(costmap_msg); }
      last_global_costmap_update_ = ros::Time::now();
      built_layout_.store(revision);
    }

    // 局部障碍物聚类, 供控制器避障
    double rx = 0.0, ry = 0.0;
    try {
      const geometry_msgs::TransformStamped tf = tf_buffer_.lookupTransform(
        map_frame_, robot_frame_, ros::Time(0), ros::Duration(0.05));
      rx = tf.transform.translation.x;
      ry = tf.transform.translation.y;
    } catch (tf2::TransformException &) {
      return;
    }

    const double win_width = 6.0;
    const int win_half = static_cast<int>(std::ceil(win_width * 0.5 / res));
    const int cx = static_cast<int>(std::floor((rx - ox) / res));
    const int cy = static_cast<int>(std::floor((ry - oy) / res));

    // /scan 停止后不能把最后一帧点云永久当成实时障碍; safety 会停车,
    // 局部 costmap/聚类也不能继续使用陈旧点.
    const bool scan_fresh = !scan_stamp.isZero() &&
      (ros::Time::now() - scan_stamp).toSec() <= safety_source_timeout_;

    core::ObstacleArray obstacles;
    // Only the clipped 6 m window participates in clustering. Keep scan and
    // visited state in one byte per local cell, even on a multi-million-cell map.
    core::ObstacleWindow window(static_cast<int>(w), static_cast<int>(h), cx, cy, win_half);
    const int step = std::max(1, static_cast<int>(0.3 / res));
    if (scan_fresh) {
      // 按**米**膨胀 (5cm 物理半径), 不能按格写死 3x3: res=0.05 时每点扩 0.15m,
      // res=0.10 时就是 0.30m —— 0.8m 门洞两侧各被吃掉 0.15m, 直接过不去。
      // 用 floor 而不是 round: res=0.1 时 0.05/0.1=0.5 会被 round 成 1 格 (0.10m),
      // 又回到"按格放大"的老问题; floor 才是"最多扩到 5cm 半径"。
      const int scan_dilate = std::max(0, static_cast<int>(std::floor(0.05 / res)));
      for (const auto & pt : scan_points) {
        const int lx = static_cast<int>((pt.x - ox) / res);
        const int ly = static_cast<int>((pt.y - oy) / res);
        window.markScan(lx, ly, scan_dilate);
      }
    }

    for (int dy = -win_half; dy <= win_half; dy += step) {
      for (int dx = -win_half; dx <= win_half; dx += step) {
        const int mx = cx + dx;
        const int my = cy + dy;
        if (!window.claim(mx, my, map->data)) { continue; }

        std::queue<std::pair<int, int>> cluster_q;
        cluster_q.push({mx, my});
        // 每个连通域再按 0.5m 分块, 每块一个小圆。
        // 以前一个连通域只出一个"质心 + 半径=包围盒半对角"的圆: 6m 长的一整面墙
        // 会变成 r≈3m 的巨圆, DWA 的 clearance = |p-obs| - r 直接变负 -> 候选全丢,
        // 表现就是"实车用 dwa 时原地不动"。
        const double kBlockM = 0.5;
        const int block_cells = std::max(1, static_cast<int>(std::lround(kBlockM / res)));
        struct BlockAcc { int x0 = 1 << 30, x1 = -1, y0 = 1 << 30, y1 = -1; };
        std::map<std::pair<int, int>, BlockAcc> blocks;
        while (!cluster_q.empty()) {
          const std::pair<int, int> c = cluster_q.front(); cluster_q.pop();
          BlockAcc & acc = blocks[std::make_pair(c.first / block_cells, c.second / block_cells)];
          acc.x0 = std::min(acc.x0, c.first); acc.x1 = std::max(acc.x1, c.first);
          acc.y0 = std::min(acc.y0, c.second); acc.y1 = std::max(acc.y1, c.second);
          const int nx4[4] = {c.first - 1, c.first + 1, c.first, c.first};
          const int ny4[4] = {c.second, c.second, c.second - 1, c.second + 1};
          for (int i = 0; i < 4; ++i) {
            const int nx = nx4[i];
            const int ny = ny4[i];
            // 聚类必须限制在机器人附近的窗口内: 整面连通墙会一路蔓延到全图
            // (实测 30 万格), 分块 map 再叠加一次, 单线程 spinner 会被拖住。
            if (window.claim(nx, ny, map->data)) { cluster_q.push({nx, ny}); }
          }
        }

        for (const auto & kv : blocks) {
          const BlockAcc & b = kv.second;
          core::Obstacle obs;
          obs.x = ox + (0.5 * (b.x0 + b.x1) + 0.5) * res;
          obs.y = oy + (0.5 * (b.y0 + b.y1) + 0.5) * res;
          const double ww = (b.x1 - b.x0 + 1) * res;
          const double hh = (b.y1 - b.y0 + 1) * res;
          obs.radius = 0.5 * std::hypot(ww, hh);
          obstacles.push_back(obs);
        }
      }
    }
    // 分块后数量可能上百: 只保留离车最近的 128 个, 避免 DWA 每采样 × 每障碍的
    // 三重循环把 10Hz 控制环吃满。
    const size_t kMaxObstacles = 128;
    if (obstacles.size() > kMaxObstacles) {
      std::sort(obstacles.begin(), obstacles.end(),
                [rx, ry](const core::Obstacle & a, const core::Obstacle & b) {
                  const double da = std::hypot(a.x - rx, a.y - ry) - a.radius;
                  const double db = std::hypot(b.x - rx, b.y - ry) - b.radius;
                  return da < db;
                });
      obstacles.resize(kMaxObstacles);
    }
    worker_obstacles_ = std::move(obstacles);
    worker_revision_ = revision;
  }

  void publishLocalCostmap(const ros::TimerEvent &)
  {
    std::lock_guard<std::mutex> costmap_lk(costmap_mu_);
    const auto revision = layout_revision_.load();
    nav_msgs::OccupancyGrid::ConstPtr map;
    uint64_t map_seq = 0;
    {
      std::lock_guard<std::mutex> mp(map_ptr_mu_);
      map = current_map_;
      map_seq = map_seq_;
    }
    if (!map) { return; }
    std::vector<geometry_msgs::Point> scan_points;
    ros::Time scan_stamp;
    std::vector<core::TrackedObstacle> tracks;
    std::vector<core::TrackedObstacle> tracked_now;
    std::vector<core::Point2D> voxel_points;
    {
      std::lock_guard<std::mutex> dk(data_mu_);
      scan_points = laser_points_;
      scan_stamp = last_scan_stamp_;
      tracks = tracker_.predicted(tracking_horizon_);
      tracked_now = tracker_.tracked();
    }
    {
      std::lock_guard<std::mutex> lk(layers_mu_);
      if (voxel_enabled_) voxel_points = voxel_layer_.occupancyPoints();
      if (rgbd_obstacle_enabled_ && rgbd_voxel_layer_) {
        // 相机停发时没有新回调, 由这里按时间衰减清掉辅助体素.
        rgbd_voxel_layer_->prune(ros::Time::now().toSec());
        const auto rgbd_points = rgbd_voxel_layer_->occupancyPoints();
        voxel_points.insert(voxel_points.end(), rgbd_points.begin(), rgbd_points.end());
      }
    }
    if (!local_static_layer_ || !local_scan_layer_ || !local_track_layer_ ||
        !local_voxel_layer_ || !keepout_layer_) { return; }
    const unsigned int w = map->info.width;
    const unsigned int h = map->info.height;
    const float res = map->info.resolution;
    const double ox = map->info.origin.position.x;
    const double oy = map->info.origin.position.y;

    double rx = 0.0, ry = 0.0;
    try {
      const geometry_msgs::TransformStamped tf = tf_buffer_.lookupTransform(
        map_frame_, robot_frame_, ros::Time(0), ros::Duration(0.05));
      rx = tf.transform.translation.x;
      ry = tf.transform.translation.y;
    } catch (tf2::TransformException &) {
      return;
    }

    const double win_width = 6.0;
    const int win_half = static_cast<int>(std::ceil(win_width * 0.5 / res));
    const int cx = static_cast<int>(std::floor((rx - ox) / res));
    const int cy = static_cast<int>(std::floor((ry - oy) / res));

    // 与 updateCostmap 一致: 超时的 /scan 不再写入实时障碍.
    const bool scan_fresh = !scan_stamp.isZero() &&
      (ros::Time::now() - scan_stamp).toSec() <= safety_source_timeout_;

    const int lw = win_half * 2 + 1;

    nav_msgs::OccupancyGrid local_costmap;
    local_costmap.header.frame_id = map_frame_;
    local_costmap.header.stamp = ros::Time::now();
    local_costmap.info.resolution = res;
    local_costmap.info.width = lw;
    local_costmap.info.height = lw;
    local_costmap.info.origin.position.x = ox + (cx - win_half) * res;
    local_costmap.info.origin.position.y = oy + (cy - win_half) * res;
    local_costmap.info.origin.orientation.w = 1.0;

    // B2: 控制视图 = Static(window) + Scan + Tracked + Voxel + Keepout, 不膨胀.
    // 与规划视图共用同一批层, 只是窗口/子集/膨胀参数不同.
    core::LayerConfig cfg;
    cfg.width = static_cast<unsigned int>(lw);
    cfg.height = static_cast<unsigned int>(lw);
    cfg.resolution = res;
    cfg.map_origin_x = ox;
    cfg.map_origin_y = oy;
    cfg.window_x = cx - win_half;
    cfg.window_y = cy - win_half;

    if (local_static_seq_ != map_seq) {
      local_static_layer_->setOccupancy(map->data, w, h);
      local_static_seq_ = map_seq;
    }
    if (scan_fresh) {
      scan_layer_points_.clear();
      scan_layer_points_.reserve(scan_points.size());
      for (const auto & p : scan_points) { scan_layer_points_.push_back({p.x, p.y}); }
      local_scan_layer_->setPoints(scan_layer_points_);
    } else {
      local_scan_layer_->clear();
    }
    if (tracking_enabled_) {
      local_track_layer_->setCircles(tracks);
    } else {
      local_track_layer_->clear();
    }
    if (voxel_enabled_ || (rgbd_obstacle_enabled_ && rgbd_voxel_layer_)) {
      local_voxel_layer_->setPoints(voxel_points);
    } else {
      local_voxel_layer_->clear();
    }
    std::vector<int8_t> raw;
    {
      std::lock_guard<std::mutex> lk(layers_mu_);
      keepout_layer_->setActive(keepout_enabled_);
      local_layers_.configure(cfg, core::kCostFree);
      local_layers_.update(ros::Time::now().toSec());
      raw = local_layers_.combined();
    }

    // 窗口内但在地图外的栅格: 旧实现视为致命 (不可穿越), 保持等价.
    for (int y = 0; y < lw; ++y) {
      const int my = cy - win_half + y;
      for (int x = 0; x < lw; ++x) {
        const int mx = cx - win_half + x;
        if (mx < 0 || mx >= static_cast<int>(w) || my < 0 || my >= static_cast<int>(h)) {
          raw[static_cast<size_t>(y) * lw + x] = core::kCostLethal;
        }
      }
    }

    // 清掉机器人自身中心附近的自点/噪点; 碰撞仍由安全层和硬边界负责.
    const int clear_cells = std::max(1, static_cast<int>(std::ceil(0.2 / res)));
    for (int dy = -clear_cells; dy <= clear_cells; ++dy)
      for (int dx = -clear_cells; dx <= clear_cells; ++dx) {
        if (dx * dx + dy * dy > clear_cells * clear_cells) continue;
        const int gx = win_half + dx, gy = win_half + dy;
        if (gx >= 0 && gx < lw && gy >= 0 && gy < lw) raw[gy * lw + gx] = 0;
      }

    // 给"RPP 无解 -> 全局 A* 找重入点"用的实时障碍快照: 只有这个窗口内的
    // scan/track/voxel 是已知的, 全局地图其余部分仍用 planner_costmap_.
    {
      std::lock_guard<std::mutex> map_lk(map_mu_);
      live_grid_.info.width = local_costmap.info.width;
      live_grid_.info.height = local_costmap.info.height;
      live_grid_.info.resolution = local_costmap.info.resolution;
      live_grid_.info.origin.position.x = local_costmap.info.origin.position.x;
      live_grid_.info.origin.position.y = local_costmap.info.origin.position.y;
      live_grid_.data = raw;
      live_grid_stamp_ = ros::Time::now();
    }

    const int l_inflate = std::max(
      static_cast<int>(std::ceil(inflation_radius_ / res)),
      std::max(1, static_cast<int>(std::ceil(robot_radius_ / res))) + 1);
    const int l_safety = std::max(1, static_cast<int>(std::ceil(robot_radius_ / res)));
    local_costmap.data =
      core::inflatedCostmap(raw, static_cast<unsigned int>(lw),
                            static_cast<unsigned int>(lw), l_safety, l_inflate);

    local_costmap_pub_.publish(local_costmap);
    if (mb_) { mb_->publishLocalMap(local_costmap); }

    // CBF 安全层快照: 未膨胀 raw 栅格 + 当前跟踪障碍 (map 系).
    if (cbf_enabled_) {
      core::CostmapGrid cg;
      cg.info.width = local_costmap.info.width;
      cg.info.height = local_costmap.info.height;
      cg.info.resolution = local_costmap.info.resolution;
      cg.info.origin.position.x = local_costmap.info.origin.position.x;
      cg.info.origin.position.y = local_costmap.info.origin.position.y;
      cg.data = raw;
      core::ObstacleArray obs;
      obs.reserve(tracked_now.size());
      for (const auto & t : tracked_now) {
        obs.push_back(core::Obstacle{t.x, t.y, t.radius});
      }
      std::lock_guard<std::mutex> cl(cbf_mu_);
      cbf_costmap_ = std::move(cg);
      cbf_obstacles_ = std::move(obs);
    }

    // ROS2 同类节点会把局部 costmap 注入控制器; ROS1 之前漏了这一步,
    // DWA/MPPI 只能看到 RViz, 看不到真实局部障碍.
    {
      auto inputs = std::make_shared<ControllerInputs>();
      inputs->revision = revision;
      if (worker_revision_ == revision) inputs->obstacles = worker_obstacles_;
      auto & grid = inputs->grid;
      grid.info.width = local_costmap.info.width;
      grid.info.height = local_costmap.info.height;
      grid.info.resolution = local_costmap.info.resolution;
      grid.info.origin.position.x = local_costmap.info.origin.position.x;
      grid.info.origin.position.y = local_costmap.info.origin.position.y;
      grid.data = std::move(raw);
      inputs->inflated = std::move(local_costmap.data);
      std::lock_guard<std::mutex> lk(inputs_mu_);
      pending_inputs_.swap(inputs);
    }
  }

  // ---- 导航 ----
  void waitForAsyncPlan()
  {
    if (!async_plan_future_.valid()) return;
    try { (void)async_plan_future_.get(); }
    catch (const std::exception & e) {
      ROS_WARN("[rosiwit_navigation_ros1] async planning exception: %s", e.what());
    }
  }

  void launchPlan()
  {
    if (!planning_active_ || async_plan_future_.valid()) return;
    if (built_layout_.load() != layout_revision_.load()) {
      wakeCostmapWorker();
      return;
    }
    active_plan_layout_ = built_layout_.load();
    if (!async_planner_ || !m_has_planner_costmap_) {
      ROS_ERROR("[rosiwit_navigation_ros1] planner/costmap not ready");
      planning_active_ = false;
      if (task_active_) {
        failTask(movebase::RESULT_GLOBAL_MAP_ERROR, "FAILED_PLAN");
      } else {
        setGoalStatus("FAILED_PLAN");
        stopNavigation();
      }
      return;
    }
    const core::Pose2D start = pending_has_start_override_
      ? pending_start_override_ : toCorePose(current_pose_);
    core::Pose2D goal = toCorePose(pending_goal_);
    // 规划器只负责"走到位置", 目标航向由末端 final_rotate 负责 (nav2 的
    // goal_checker + RotateToGoal 分工)。若把目标航向原样交给规划器,
    // "沿 +y 进门却要求末端朝 +x" 会被它提前 1.5m 拐成一条大弧:
    // 实测门前方 1.5m 处偏出 24cm, 到门平面还剩 28° 航向差 -> 0.75m 门洞必碰。
    if (plan_goal_yaw_from_bearing_ && !pending_has_start_override_) {
      const double dxg = goal.x - start.x;
      const double dyg = goal.y - start.y;
      if (std::hypot(dxg, dyg) > 0.5) { goal.theta = std::atan2(dyg, dxg); }
    }
    core::Costmap planning_costmap = buildStartClearedCostmap(
      start, planning_start_clear_margin_, planning_clear_start_footprint_);
    {
      // pathFootprintClear() 会在控制线程读它; 与上面的构建/复核同锁
      std::lock_guard<std::mutex> map_lk(map_mu_);
      last_planning_costmap_ = planning_costmap;
    }
    active_plan_generation_ = plan_generation_;
    const uint64_t cancel_epoch = plan_cancel_epoch_.load();
    // 按值捕获 planner 与名字: 之后即使 async_planner_ 被替换/析构, 本任务仍持有对象。
    auto planner = async_planner_;
    auto fallback = fallback_planner_;
    const std::string pname = planner_name_;
    const core::Footprint tight_fp = configured_footprint_;
    const core::Footprint full_fp = planner_footprint_;
    // A* 是圆模型(无航向维度), 单个圆无法同时满足"安全"与"过窄门":
    //   外接圆 r≈0.58: 任何朝向都不碰, 但需要 ~1.16m 通道 -> 0.8m 门洞必然无解;
    //   内切圆 r=robot_radius(0.33): 能过门, 但车头(0.55)转弯时可插进墙 ~0.22m。
    // 所以先用外接圆(安全), 无解再退内切圆, 由上层 pathFootprintClear() 逐点校验。
    double a_star_circum = 0.0;
    for (const auto & v : tight_fp) {
      a_star_circum = std::max(a_star_circum, std::hypot(v.first, v.second));
    }
    a_star_circum += std::max(0.0, footprint_shrink_);   // tight_fp 是内缩过的
    const double a_star_inner = robot_radius_;
    async_plan_future_ = std::async(std::launch::async,
      [this, planner, fallback, pname, start, goal, tight_fp, full_fp,
       a_star_circum, a_star_inner, cancel_epoch, snapshot = std::move(planning_costmap)]() {
      ROS_WARN("[plan-dbg] lambda begin");
      auto cancelled = [&]() { return plan_cancel_epoch_.load() != cancel_epoch; };
      if (!planner) {
        return core::Result<core::Path>::error(
          core::ErrorCode::PLANNING_FAILED, "planner gone");
      }
#ifdef ROSIWIT_NAV_STALL_TEST
      stalls_.beforePlan();
#endif
      auto outcome = core::planOnSnapshot(*planner, fallback.get(), snapshot, start, goal,
                                          tight_fp, full_fp, a_star_inner, a_star_circum, cancelled);
      if (outcome.stage != core::PlanStage::Cancelled) {
        const bool used_fallback = outcome.stage == core::PlanStage::InnerRadius ||
                                   outcome.stage == core::PlanStage::OuterRadius;
        last_plan_used_fallback_.store(used_fallback);
        if (used_fallback && outcome.result.is_ok()) {
          ROS_WARN("[plan] %s failed (%s), fallback to A* r=%.3f, pending footprint check",
                   pname.c_str(), outcome.primary_error.c_str(),
                   outcome.stage == core::PlanStage::InnerRadius ? a_star_inner : a_star_circum);
        } else if (used_fallback) {
          ROS_WARN("[plan] A* fallback failed after %s (%s)",
                   pname.c_str(), outcome.primary_error.c_str());
        }
      }
      return std::move(outcome.result);
    });
  }

  void startPlanning(const geometry_msgs::PoseStamped & goal, bool allow_initial_rotate,
                     bool restart, const core::Pose2D * start_override = nullptr)
  {
    // restart=true: 新目标, 先停旧路径; false: 周期重规划, 继续沿旧路径控制.
    planning_is_replan_ = !restart;
    // 单点导航用 controller_name (MPPI): 如果上一单是沿清洁路径 (LQR), 这里切回来.
    ensureController(controller_name_);
    if (restart) {
      safety_monitor_.reset();
      replan_blocked_count_ = 0;
    }
    if (planning_is_replan_) ++replan_count_;
    plan_start_time_ = ros::Time::now().toSec();
    if (restart) {
      const geometry_msgs::PoseStamped saved_effective = effective_goal_pose_;
      const bool saved_has_effective = has_effective_goal_;
      const bool saved_goal_snapped = goal_snapped_;
      stopNavigation();
      effective_goal_pose_ = saved_effective;
      has_effective_goal_ = saved_has_effective;
      goal_snapped_ = saved_goal_snapped;   // ⚠ 它会清 pending_has_start_override_, 所以 override 必须在它之后写
      current_path_.poses.clear();
      global_path_pub_.publish(current_path_);
      last_motion_stamp_ = ros::Time::now();
      safety_stop_since_ = ros::Time();
    } else {
      is_navigating_ = true;  // 重规划期间旧路径继续可用
    }
    pending_has_start_override_ = (start_override != nullptr);
    if (start_override != nullptr) { pending_start_override_ = *start_override; }
    if (!updateCurrentPose()) {
      ROS_ERROR("[rosiwit_navigation_ros1] cannot get current pose for planning");
      if (task_active_) {
        failTask(movebase::RESULT_POSE_ERROR, "FAILED_POSE");
      } else {
        setGoalStatus("FAILED_POSE");
        stopNavigation();
      }
      return;
    }
    pending_goal_ = goal;
    pending_allow_initial_rotate_ = allow_initial_rotate;
    ++plan_generation_;
    planning_active_ = true;
    if (async_plan_future_.valid()) {
      // 旧规划仍在跑: 取消并等 pollPlanning 丢弃, 不阻塞控制定时器.
      ++plan_cancel_epoch_;
      async_planner_->cancel();
      return;
    }
    launchPlan();
  }

  void pollPlanning()
  {
    if (!async_plan_future_.valid()) {
      if (planning_active_) launchPlan();
      return;
    }
    if (async_plan_future_.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready) {
      return;
    }
    core::Result<core::Path> result = core::Result<core::Path>::error(
      core::ErrorCode::PLANNING_FAILED, "async planning exception");
    try { result = async_plan_future_.get(); }
    catch (const std::exception & e) {
      ROS_ERROR("[rosiwit_navigation_ros1] async planning exception: %s", e.what());
    }
    planning_active_ = false;

    // Draining a cancelled planning future during recovery must not restart
    // the old global planner over a reverse escape or replace its path.
    if (recovery_stage_ != RecoveryStage::NONE) return;

    // 结果属于旧目标: 丢弃。只有"仍在导航且有新目标"时才对最新目标重启规划,
    // 否则 /nav_stop 之后的旧结果会把车重新开出去 (见 stopNavigation 注释)。
    if (active_plan_generation_ == plan_generation_ &&
        active_plan_layout_ != layout_revision_.load()) {
      planning_active_ = true;
      launchPlan();
      return;
    }
    if (active_plan_generation_ != plan_generation_) {
      if (segment_connection_active_ && segment_connection_relaunch_) {
        // 连接规划是"取消旧 future 后要重发": 丢掉旧结果, 起新的一代.
        segment_connection_relaunch_ = false;
        planning_active_ = true;
        launchPlan();
      } else if (segment_connection_active_) {
        // 连接规划还没落地就被作废 (切图/取消/位姿跳变): 段队列已经没有意义.
        segment_connection_active_ = false;
        if (task_active_) { failTask(movebase::RESULT_POSE_ERROR, "FAILED_SEGMENT_PLAN"); }
      } else if (!pending_goal_.header.frame_id.empty() &&
                 (is_navigating_ || task_active_ || planning_active_)) {
        planning_active_ = true;
        launchPlan();
      }
      return;
    }

    // 段间连接: 结果不是 NAVIGATE 的路径, 而是"到下一段起点"的连接段.
    if (segment_connection_active_) {
      if (!result.is_ok()) {
        ROS_ERROR("[movebase_iface] 段间连接规划失败: %s", result.error_message().c_str());
        if (segment_connection_retries_ < 1) {
          ++segment_connection_retries_;
          startSegmentConnectionPlan();
        } else {
          segment_connection_active_ = false;
          if (recovery_attempts_ < 1 && startRecovery()) {
            ROS_WARN("[movebase_iface] 段间连接失败 -> recovery 一次后再试");
          } else {
            failTask(movebase::RESULT_PLAN_FAILED, "FAILED_SEGMENT_PLAN");
          }
        }
        return;
      }
      segment_connection_active_ = false;
      segment_connection_relaunch_ = false;
      applySegmentConnection(result.value());
      return;
    }

    if (!result.is_ok()) {
      // plan_ms 在失败时也记录: 以前只在成功路径写, 失败永远显示 -1,
      // 现场会误判成"规划没跑"(2026-11-01 doorway 排查踩过).
      last_plan_ms_ = (ros::Time::now().toSec() - plan_start_time_) * 1000.0;
      ROS_ERROR("[rosiwit_navigation_ros1] planner '%s' failed: %s",
                planner_name_.c_str(), result.error_message().c_str());
      // 周期重规划失败 != 当前路径失效。旧路径仍可安全跟踪时, 只记录并延后
      // 下一次重规划; 以前这里直接 recovery/FAILED_PLAN, 表现为"走一半突然
      // 后退重规划/整单失败", 是现场"经常重规划、规划失败"的主要来源之一。
      if (planning_is_replan_ && !current_core_path_.points.empty()) {
        ROS_WARN("[plan] replan failed (%s); keep current path, retry later",
                 result.error_message().c_str());
        ++replan_fail_count_;
        last_plan_ms_ = (ros::Time::now().toSec() - plan_start_time_) * 1000.0;
        last_plan_time_ = ros::Time::now();   // 避免 blocked 每 1s 连续重试
        planning_active_ = false;
        return;
      }
      if (startRecovery()) {
        ROS_WARN("[rosiwit_navigation_ros1] planning failed, reverse escape recovery then retry");
        return;
      }
      if (task_active_) {
        failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PLAN");
      } else {
        setGoalStatus("FAILED_PLAN");
        stopNavigation();
      }
      return;
    }
    last_plan_ms_ = (ros::Time::now().toSec() - plan_start_time_) * 1000.0;
    applyPlanningResult(result, pending_allow_initial_rotate_);
  }

  void applyPlanningResult(const core::Result<core::Path> & result, bool allow_initial_rotate)
  {
    // 规划结果可能来自已被取消的那一代 (stopNavigation / 新目标 / 位姿跳变都 ++generation)。
    // pollPlanning 已挡一层, 这里再挡一层: 结果一旦过期, 绝不能落到 current_path_。
    if (active_plan_generation_ != plan_generation_) {
      ROS_WARN("[nav] drop stale planning result (gen %lu != %lu)",
               static_cast<unsigned long>(active_plan_generation_),
               static_cast<unsigned long>(plan_generation_));
      return;
    }
    core::Path planned = result.value();
    size_t reverse_points = 0;
    for (const auto & p : planned.points) {
      if (p.velocity_x < 0.0) { ++reverse_points; }
    }
    const bool first_reverse = planned.points.size() > 1 &&
      planned.points[1].velocity_x < 0.0;

    // Smooth positions for every path, then restore each point's heading and
    // forward/reverse sign.  Hybrid A* 路径本身就是圆弧基元, 已经平滑; 再平滑
    // 只会把路径拉进高代价膨胀区 (smoother 只看 raw grid 的 0/100, 看不到
    // 膨胀代价), 表现为"旁边有空地却贴着代价区走".
    bool smoothed = false;
    bool smoothing_rejected = false;   // 平滑会把代价抬高 -> 保留原路径, 不能谎报 smoothed
    // 回退到 A* 时必须平滑: A* 是栅格折线, 不平滑会一路切角; 而 planner_name_ 仍是
    // 配置里的 hybrid_astar, 以前这个条件把回退路径的平滑整个跳过了 (smoothed=0)。
    if (planned.points.size() >= 3 &&
        (planner_name_ != "hybrid_astar" || last_plan_used_fallback_.load())) {
      std::lock_guard<std::mutex> map_lk(map_mu_);
      const core::Path raw = planned;
      planners::SmootherConfig smoother;
      smoother.max_iterations = 60;
      smoother.alpha_start = 0.45;
      smoother.alpha_end = 0.10;
      smoother.max_cost_increase = 0;
      const auto smooth_map =
        planner_smooth_grid_ ? planner_smooth_grid_ : planner_costmap_.grid;
      core::Path candidate = planners::smoothPath(raw, smooth_map, smoother);
      // 双保险: 平滑结果的最高代价不得高于原始路径 (99=膨胀带, 100=障碍)。
      // smoothPath 内部的 max_cost_increase 是按段比的, 这里按整条路径再兜一层。
      if (candidate.points.size() == raw.points.size() && smooth_map) {
        const auto maxCost = [&smooth_map](const core::Path & p) -> int {
          int worst = 0;
          const auto & gi = smooth_map->info;
          for (const auto & pt : p.points) {
            const int gx = static_cast<int>((pt.pose.x - gi.origin.position.x) / gi.resolution);
            const int gy = static_cast<int>((pt.pose.y - gi.origin.position.y) / gi.resolution);
            if (gx < 0 || gy < 0 || gx >= static_cast<int>(gi.width) ||
                gy >= static_cast<int>(gi.height)) {
              continue;
            }
            const int v = static_cast<int>(
              smooth_map->data[static_cast<size_t>(gy) * gi.width + gx]);
            // 与 path_smoother 的 cellCost 同一语义: 负数(unknown)按阻断算,
            // 否则"平滑进未知区"不会被这道校验拦住。
            worst = std::max(worst, v < 0 ? 100 : v);
          }
          return worst;
        };
        const int raw_cost = maxCost(raw);
        const int new_cost = maxCost(candidate);
        if (new_cost > raw_cost) {
          ROS_WARN("[plan] 平滑会把路径代价从 %d 抬到 %d (99=膨胀带): 放弃平滑, 保留原始路径",
                   raw_cost, new_cost);
          candidate = raw;
          smoothing_rejected = true;
        } else if (raw_cost >= 99) {
          ROS_WARN("[plan] 原始路径已穿过膨胀带 (cost=%d, 99=内切/膨胀): "
                   "这是回退规划器(A*)的能力边界, 建议保留 hybrid_astar", raw_cost);
        }
      }
      if (!smoothing_rejected && candidate.points.size() == raw.points.size()) {
        for (size_t i = 0; i < candidate.points.size(); ++i) {
          candidate.points[i].pose.theta = raw.points[i].pose.theta;
          candidate.points[i].velocity_x = raw.points[i].velocity_x;
        }
        planned = candidate;
        smoothed = true;
      }
    }

    // 最后一道闸: 路径不得让**实际车体轮廓**压到真实障碍。
    // (hybrid 本来就按 planner_footprint_=configured+0.06 检查, 能过;
    //  会失败的基本只有回退 A* 的圆模型路径 —— 实测它会让车头插进墙里。)
    std::string fp_why;
    size_t fp_bad = 0;
    if (!pathFootprintClear(planned, &fp_why, &fp_bad)) {
      // 重规划(1Hz)被拒 != 任务失败: 旧路径仍然可用, 直接丢掉这一版继续走,
      // 下一拍再规划。以前每条被拒的重规划都会进恢复并最终 FAILED_PATH_FOOTPRINT
      // (实测 2026-10-31: 走了 1 m 之后被重规划拒掉, 整单结束 -> "走一半停了")。
      if (planning_is_replan_ && !current_core_path_.points.empty()) {
        ROS_WARN("[plan] 重规划被轮廓检查拒绝 (%s), 保留旧路径继续走", fp_why.c_str());
        planning_active_ = false;
        ++plan_generation_;
        return;
      }
      // 首版规划被拒: 若前段是干净的 (>=4 点且 >=1.0m), 截到最后一个安全点先走,
      // 并让 replanningCheck 立刻重规划 (plan_truncated_)。
      // 依据 (2026-11-01 仿真): hybrid 自己按 planner_footprint_ 验证过的路径,
      // 在 d_start=358cm 处被判 cost=100 -> 直接 FAILED_PATH_FOOTPRINT (3/3)。
      // 直接失败对用户没有价值: 前 3.5m 明明是清的。
      // 门槛从 0.40m 提到 1.00m: 2026-11-03 实车 7.5m 目标只剩 0.46m 清白前段,
      // 车按这段朝墙蹭过去 (safety 连续 STOP), 还被我加的 goal 同步误判成到达。
      // 截断点同时保留 0.5m 停车余量 (评审 finding 1)。
      if (fp_bad >= 4) {
        // 从被拒点往回退, 直到"截断点到被拒点" >= 0.5m: 留停车余量, 别把车
        // 停在贴着障碍的位置 (评审 finding 1: 规划基元 0.1~0.3m + 半格容差)。
        const core::Pose2D & pb = planned.points[fp_bad].pose;
        size_t k = fp_bad;
        while (k > 1) {
          const core::Pose2D & q = planned.points[k - 1].pose;
          if (std::hypot(pb.x - q.x, pb.y - q.y) >= 0.50) { break; }
          --k;
        }
        const core::Pose2D & p0 = planned.points.front().pose;
        const core::Pose2D & pk = planned.points[k - 1].pose;
        const double clear_len = std::hypot(pk.x - p0.x, pk.y - p0.y);
        if (k >= 4 && clear_len >= 1.00) {
          ROS_WARN("[plan] 轮廓检查在 %s 处失败 -> 只走清白前段 %.2fm (%zu/%zu 点), "
                   "立即重规划", fp_why.c_str(), clear_len, k, planned.points.size());
          planned.points.resize(k);
          plan_truncated_ = true;
        } else {
          ROS_WARN("[plan] 清白前段太短 (k=%zu, %.2fm), 不走截断 (%s)",
                   k, clear_len, fp_why.c_str());
        }
      }
      if (!plan_truncated_) {
        ROS_ERROR("[plan] 拒绝执行: 路径让车体轮廓压到障碍 (%s) -> 后退重规划",
                  fp_why.c_str());
        planning_active_ = false;
        ++plan_generation_;
        // 只允许"后退重规划"一次: 以前每次拒绝都进恢复, 而回退 A* 的路径在窄处
        // 反正过不了闸 -> 恢复 -> 再拒绝 -> 无限循环, 表现为"下目标没反应"。
        if (recovery_attempts_ < 1 && startRecovery()) { return; }
        if (task_active_) {
          failTask(movebase::RESULT_PLAN_FAILED, "FAILED_PATH_FOOTPRINT");
        } else {
          setGoalStatus("FAILED_PATH_FOOTPRINT");
          stopNavigation();
        }
        return;
      }
    }
    // plan_truncated_ 交给 replanningCheck 消费 (见那里的 due); 这里不能拨
    // last_plan_time_ —— 本函数末尾会无条件把它重置为 now (评审 finding 3)。

    // ESDF 居中: 规划器只保证"不撞", 不保证"走在通道中间";
    // 窄门/窄通道下单边余量只有几厘米, 居中能直接决定过不过得去。
    if (path_centering_enabled_) {
      core::CostmapGrid center_grid;
      {
        std::lock_guard<std::mutex> map_lk(map_mu_);
        if (last_planning_costmap_.grid) { center_grid = *last_planning_costmap_.grid; }
      }
      if (center_grid.data.size() > 0) {
        core::ObstacleDistance esdf;
        esdf.update(center_grid);
        core::CenteringConfig cc;
        cc.max_shift = path_centering_max_shift_;
        core::Path centered = planned;
        if (core::centerPathAlongClearance(&centered, esdf, planner_footprint_, cc)) {
          std::string c_why;
          size_t c_bad = 0;
          if (pathFootprintClear(centered, &c_why, &c_bad)) {
            planned = centered;
          } else {
            ROS_WARN("[plan] centering rejected by final footprint check: %s @%zu",
                     c_why.c_str(), c_bad);
          }
        }
      }
    }
    // 诊断: 折角过大 (=路径锯齿) 是"控制器甩头 -> 安全层判撞"的直接原因,
    // 现场只看路径点看不出锯齿, 所以把最大折角打进 /nav_diagnostics。
    last_path_turn_deg_ = core::detail::pathMaxTurnDegrees(planned);
    current_path_ = toRosPath(planned, pending_goal_.header.frame_id, ros::Time::now());
    // 目标容错: 规划器可能把目标吸附到 tolerance 内的 free 格 (hybrid/astar 的
    // snapGoalToFree). 到点判定 isGoalReached() 用的是 goal_pose_, 这里必须同步,
    // 否则车停在吸附点却永远判"没到" -> 60s 后 FAILED_STUCK.
    if (!planned.points.empty() && !goal_pose_.header.frame_id.empty() &&
        (!task_active_ || action_task_.kind() == core::ActionKind::NAVIGATE)) {
      effective_goal_pose_ = goal_pose_;
      goal_snapped_ = false;
      const auto & end = planned.points.back().pose;
      const double gdx = end.x - goal_pose_.pose.position.x;
      const double gdy = end.y - goal_pose_.pose.position.y;
      const double gd = std::hypot(gdx, gdy);
      // 只跟随"规划器真正吸附的那一点点" (<= goal_tolerance)。路径被轮廓检查
      // 截断时 (plan_truncated_) 末端只是"清白前段"的末点, 把 goal_pose_ 挪过去
      // 会让车走 0.5m 就报到达, 然后按 App 路径直接朝墙开。
      if (!plan_truncated_ && gd <= planner_goal_tolerance_ + 0.25 &&
          gd > 0.02) {
        ROS_WARN("[plan] effective goal differs from requested by %.2fm: "
                 "requested=(%.2f,%.2f) effective=(%.2f,%.2f)",
                 gd, goal_pose_.pose.position.x, goal_pose_.pose.position.y,
                 end.x, end.y);
        effective_goal_pose_ = goal_pose_;
        effective_goal_pose_.pose.position.x = end.x;
        effective_goal_pose_.pose.position.y = end.y;
        effective_goal_pose_.pose.orientation = quatFromYaw(end.theta);
        goal_snapped_ = true;
      }
    }
    current_core_path_ = planned;
    rotation_tracker_.reset();
    motion_metrics_.setPath(current_core_path_);

    // 直接把核心路径交给控制器, 不能用 toCorePath(ROS Path) 转一圈: ROS
    // Path 没有前进/倒车方向字段, 会把 Hybrid A* 的反向段丢成“前进”.
    if (controller_strategy_) {
      std::lock_guard<std::mutex> cl(controller_mu_);
      controller_strategy_->setPath(planned);
    }
    // A2: 时间参数化 (cusp/旋转段/末段由轨迹接管; 控制器可选消费)
    {
      const double vmax = action_speed_ > 0.01
          ? std::min(action_speed_, max_velocity_x_) : max_velocity_x_;
      double start_speed = 0.0;
      if (resume_replan_speed_ && speed_profile_backend_ == "jerk" &&
          planning_is_replan_ && !plan_truncated_ &&
          controller_strategy_ && (controller_strategy_->getName() == "mppi" ||
                                   controller_strategy_->getName() == "rpp")) {
        std::lock_guard<std::mutex> lk(output_mu_);
        if (steadyMs() - last_cmd_steady_ms_.load() <= 250) {
          start_speed = core::prepareStraightReplan(
              current_core_path_, toCorePose(current_pose_), toCoreVelocity(last_published_cmd_));
        }
      }
      const core::TimedTrajectory traj = applySpeedProfile(current_core_path_, vmax, start_speed);
      if (controller_strategy_ && traj.valid &&
          traj.points.size() == current_core_path_.points.size()) {
        std::lock_guard<std::mutex> cl(controller_mu_);
        controller_strategy_->setPath(current_core_path_);
        controller_strategy_->setTrajectory(traj);
      }
    }
    global_path_pub_.publish(current_path_);

    m_need_initial_rotate_ = false;
    // 起步原地旋转只在"路还长"时值得做: 目标就在车边上 (实测 cmd=1 的
    // tracking_path[0] 距车 0.2 m) 时先转 180° 再挪 20 cm, 纯属浪费 7 秒,
    // 而且会和末端对齐叠成"原地绕很久"。
    double path_span = 0.0;
    if (planned.points.size() >= 2) {
      const auto & a = planned.points.front().pose;
      const auto & b = planned.points.back().pose;
      path_span = std::hypot(b.x - a.x, b.y - a.y);
    }
    // A planned pivot already defines the start direction. Never infer it
    // from atan2(0,0) or rotate twice via the separate initial-turn policy.
    const bool planned_pivot = planned.points.size() > 1 &&
      planned.points[0].pose.distanceTo(planned.points[1].pose) < 1e-6;
    if (!planned_pivot && allow_initial_rotate && initial_rotate_enabled_ && planned.points.size() > 2 &&
        !first_reverse && path_span > 0.6 && !goal_pose_.header.frame_id.empty()) {
      const double current_yaw = yawFromQuat(current_pose_.pose.orientation);
      const double dx = planned.points[1].pose.x - planned.points[0].pose.x;
      const double dy = planned.points[1].pose.y - planned.points[0].pose.y;
      const double path_yaw = std::atan2(dy, dx);
      // 起步朝向: 取"沿路径约 1m 处"的方向, 不要用目标方位角。
      // 目标方位角可能指向障碍: 2026-11-03 实车路径前方干净, 却按 bearing
      // 往左转, 左侧正好有障碍 -> 安全层连续 STOP, 车被自己逼停。
      // 路径本身是规划器验证过可走的, 沿它取前瞻方向才是安全的。
      double target_yaw = path_yaw;
      if (path_span > 1.0 && planned.points.size() >= 2) {
        const auto & p0 = planned.points.front().pose;
        double acc = 0.0;
        size_t k = 1;
        for (; k + 1 < planned.points.size(); ++k) {
          const auto & a = planned.points[k].pose;
          const auto & b = planned.points[k + 1].pose;
          acc += std::hypot(b.x - a.x, b.y - a.y);
          if (acc >= 1.0) break;
        }
        const auto & pk = planned.points[k].pose;
        if (std::hypot(pk.x - p0.x, pk.y - p0.y) > 0.30) {
          target_yaw = std::atan2(pk.y - p0.y, pk.x - p0.x);
        }
      }
      if (std::abs(normalizeAngle(target_yaw - current_yaw)) > 0.35) {
        m_need_initial_rotate_ = true;
        m_initial_rotate_target_ = target_yaw;
      }
    }

    last_plan_time_ = ros::Time::now();
    is_navigating_ = true;
    is_paused_ = false;
    ROS_INFO("[rosiwit_navigation_ros1] path planned with %zu points "
             "(reverse=%zu smoothed=%d)", current_path_.poses.size(),
             reverse_points, static_cast<int>(smoothed));
  }

  bool pathBlocked() const
  {
    std::lock_guard<std::mutex> map_lk(map_mu_);
    const core::Costmap & cm = planner_costmap_;
    if (current_path_.poses.empty() || cm.data.empty() || cm.resolution <= 0.0) {
      return false;
    }
    const ros::Time now = ros::Time::now();
    const bool live_fresh = !live_grid_stamp_.isZero() &&
      (now - live_grid_stamp_).toSec() <= 0.5;
    const core::Pose2D robot_pose = toCorePose(current_pose_);
    // Find the closest path point, then only inspect the forward remaining
    // arc.  Euclidean radius alone could skip a loop returning near the start.
    size_t nearest = 0;
    double best = 1e30;
    for (size_t i = 0; i < current_path_.poses.size(); ++i) {
      const auto & p = current_path_.poses[i].pose.position;
      const double d = std::hypot(p.x - robot_pose.x, p.y - robot_pose.y);
      if (d < best) { best = d; nearest = i; }
    }
    double arc = 0.0;
    geometry_msgs::Point prev = current_path_.poses[nearest].pose.position;
    for (size_t i = nearest; i < current_path_.poses.size(); ++i) {
      const auto & p = current_path_.poses[i].pose.position;
      if (i > nearest) {
        arc += std::hypot(p.x - prev.x, p.y - prev.y);
        prev = p;
      }
      if (arc < replan_skip_distance_) continue;
      if (arc > replan_lookahead_) break;
      const int mx = static_cast<int>(std::floor((p.x - cm.origin_x) / cm.resolution));
      const int my = static_cast<int>(std::floor((p.y - cm.origin_y) / cm.resolution));
      if (mx < 0 || my < 0 || mx >= static_cast<int>(cm.width) ||
          my >= static_cast<int>(cm.height)) return true;
      const int8_t c = cm.data[static_cast<size_t>(my) * cm.width + mx];
      if (c >= 100) return true;
      if (live_fresh && live_grid_.info.resolution > 1e-6) {
        const double lres = live_grid_.info.resolution;
        const int lx = static_cast<int>(std::floor(
          (p.x - live_grid_.info.origin.position.x) / lres));
        const int ly = static_cast<int>(std::floor(
          (p.y - live_grid_.info.origin.position.y) / lres));
        const int lw = static_cast<int>(live_grid_.info.width);
        const int lh = static_cast<int>(live_grid_.info.height);
        if (lx >= 0 && ly >= 0 && lx < lw && ly < lh &&
            live_grid_.data[static_cast<size_t>(ly) * lw + lx] >= 100) {
          return true;
        }
      }
    }
    return false;
  }

  void replanningCheck(const ros::TimerEvent &)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    if (coverage_active_) return;
    // 恢复期间禁止周期重规划, 否则会打断 backoff/rotate 并再次报 Start in obstacle.
    if (recovery_stage_ != RecoveryStage::NONE) return;
    if (!is_navigating_ || is_paused_ || m_need_initial_rotate_ || planning_active_) return;
    if (terminalAdjustmentActive()) return;
    // A pose discontinuity must not reactivate the previous map's goal.
    if (pose_jump_pending_.load()) return;
    // 只有"规划到目标点"的任务会周期重规划; 跟踪固定路径/旋转/倒车不重规划.
    if (task_active_ &&
        (action_task_.kind() != core::ActionKind::NAVIGATE || action_task_.rotating())) return;
    if (goal_pose_.header.frame_id.empty() || !m_has_planner_costmap_) return;
    const ros::Time now = ros::Time::now();
    const bool path_empty = current_path_.poses.empty();
    const bool blocked_raw = replan_on_blocked_ && pathBlocked();
    if (blocked_raw) {
      ++replan_blocked_count_;
    } else {
      replan_blocked_count_ = 0;
    }
    const bool blocked = replan_blocked_count_ >= std::max(1, replan_blocked_frames_);
    const double since_plan = last_plan_time_.isZero() ? 1e9 :
      (now - last_plan_time_).toSec();
    // 快到位时不再按周期重规划: 末段换路径会让 MPPI 参考点跳变, 表现为
    // 到点前"蹭/抖"。只有真的 blocked 才重规划。
    const double gx = goal_pose_.pose.position.x - current_pose_.pose.position.x;
    const double gy = goal_pose_.pose.position.y - current_pose_.pose.position.y;
    const bool near_goal = std::hypot(gx, gy) < 0.8;
    // plan_truncated_: 首版规划被轮廓检查截断 (只走了清白前段), 必须马上重规划,
    // 不能等 replan_max_interval_ (20~30s), 也不能被 near_goal 抑制。
    const bool due = path_empty || plan_truncated_ ||
                     (!near_goal && since_plan >= replan_max_interval_);
    const bool blocked_due = blocked && since_plan >= replan_min_interval_;
    if (!due && !blocked_due) return;
    plan_truncated_ = false;
    startPlanning(goal_pose_, /*allow_initial_rotate=*/false, /*restart=*/false);
  }

  void executeNavigation(const geometry_msgs::PoseStamped & goal,
                         bool allow_initial_rotate = true)
  {
    startPlanning(goal, allow_initial_rotate, /*restart=*/true);
  }

  void resetRecovery()
  {
    // 作废所有在飞的逃逸规划: 它们的起点位姿/地图坐标系可能已经失效
    // (切图、重定位、新目标都会走到这里)。只递增 generation 不够 —— future 还活着,
    // launchReverseEscape 以前会直接复用它。
    ++recovery_plan_gen_;
    recovery_rot_blocked_since_ = ros::Time();
    discardRecoveryPlan();
    recovery_stage_ = RecoveryStage::NONE;
    recovery_direct_reverse_ = false;
    recovery_allow_blind_reverse_ = false;
    turn_after_reverse_ = false;
    checked_retreat_ = false;
    turnaround_dir_ = 0;
    turn_check_after_ = ros::Time();
    recovery_core_path_.points.clear();
    if (recovery_controller_) { recovery_controller_->reset(); }
    recovery_started_ = ros::Time(0);
  }

  /// 把在飞的逃逸规划移进 graveyard: 不能在控制环里 get() 等它 (最长 ~6s),
  /// 也不能原地析构 (async future 的析构会阻塞). 已完成的顺手回收。
  void discardRecoveryPlan()
  {
    if (recovery_plan_future_.valid()) {
      recovery_plan_graveyard_.push_back(std::move(recovery_plan_future_));
    }
    for (auto it = recovery_plan_graveyard_.begin();
         it != recovery_plan_graveyard_.end();) {
      if (it->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try { (void)it->get(); } catch (...) {}
        it = recovery_plan_graveyard_.erase(it);
      } else {
        ++it;
      }
    }
  }

  // Recovery-only costmap: deep-copy the global planner costmap and mark all
  // cells under the current robot footprint as free.  The robot is physically
  // standing there already; if the static map still marks those cells as
  // occupied, a reverse escape path cannot even get a valid start.  Both
  // Costmap::data and the shared grid copy must be cleared because Hybrid A*
  // uses data for cell checks and grid for footprint-corner checks.
  /// 用车体轮廓逐点验证路径。回退规划器 A* 只有圆形模型 (robot_radius=0.33),
  /// 而车体是 0.55 前 / 0.25 后 —— 它给的路径可能让车头插进墙里 (实测撞上过)。
  /// 这种路径必须拒绝: 宁可后退重规划, 也不能下发。
  bool pathFootprintClear(const core::Path & path, std::string * why = nullptr,
                          size_t * fail_index = nullptr,
                          const core::Costmap * strict_snapshot = nullptr) const
  {
    std::unique_lock<std::mutex> map_lk(map_mu_, std::defer_lock);
    if (!strict_snapshot) map_lk.lock();
    const core::Costmap & snapshot = strict_snapshot ? *strict_snapshot :
      (last_planning_costmap_.data.empty() ? planner_costmap_ : last_planning_costmap_);
    if (path.points.size() < 2) {
      if (why) *why = "invalid_path_geometry";
      return false;
    }
    if (configured_footprint_.size() < 3) {
      if (why) *why = "invalid_footprint";
      return false;
    }
    if (snapshot.data.empty() || snapshot.resolution <= 0.0 ||
        snapshot.data.size() != static_cast<size_t>(snapshot.width) * snapshot.height) {
      if (why) *why = "map_missing";
      return false;
    }
    const core::Costmap & cm = snapshot;
    const double res = cm.resolution;
    const bool from_fallback = strict_snapshot || last_plan_used_fallback_.load();
    const double sample_step = std::min(0.05, res);
    const core::Footprint & check_fp = strict_snapshot && constraint_.active() && !process_envelope_.empty()
      ? process_envelope_ : ((from_fallback || planner_footprint_.size() < 3)
      ? configured_footprint_ : planner_footprint_);
    const double fp_tol = from_fallback ? 0.0 : std::min(0.02, 0.5 * res);
    const core::Footprint check_fp_tol = insetFootprint(check_fp, fp_tol);
    const std::vector<std::pair<double, double>> samples =
      core::sampleFootprint(check_fp_tol, sample_step);
    if (samples.empty()) {
      if (why) *why = "empty_footprint_samples";
      return false;
    }
    const double skip = strict_snapshot ? 0.0 : std::max(0.0, path_footprint_check_skip_);
    double prefix_arc = 0.0;
    for (size_t i = 1; i < path.points.size(); ++i) {
      const core::Pose2D & a = path.points[i - 1].pose;
      const core::Pose2D & b = path.points[i].pose;
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double seg_len = std::hypot(dx, dy);
      const double dtheta = normalizeAngle(b.theta - a.theta);
      const int steps = std::max(1, static_cast<int>(std::ceil(std::max(
        seg_len / sample_step, std::fabs(dtheta) / 0.05))));
      for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        const double arc = prefix_arc + t * seg_len;
        // Start exception only for the continuous leading prefix.
        if (skip > 0.0 && arc <= skip && seg_len > 0 &&
            !(i+1 == path.points.size() && k == steps)) continue;
        core::Pose2D p;
        p.x = a.x + t * dx;
        p.y = a.y + t * dy;
        p.theta = normalizeAngle(a.theta + t * dtheta);
        const double c = std::cos(p.theta), sn = std::sin(p.theta);
        // Also test occupied-cell centers inside the footprint polygon.  A thin
        // wall can pass through the polygon interior without touching any
        // boundary sample point.
        {
          const auto bounds = core::footprintBounds(check_fp_tol, p);
          const int cx0 = static_cast<int>(std::floor((bounds.min_x-cm.origin_x)/res)) - 1;
          const int cx1 = static_cast<int>(std::floor((bounds.max_x-cm.origin_x)/res)) + 1;
          const int cy0 = static_cast<int>(std::floor((bounds.min_y-cm.origin_y)/res)) - 1;
          const int cy1 = static_cast<int>(std::floor((bounds.max_y-cm.origin_y)/res)) + 1;
          for (int iy = std::max(0, cy0); iy <= std::min(static_cast<int>(cm.height) - 1, cy1); ++iy) {
            for (int ix = std::max(0, cx0); ix <= std::min(static_cast<int>(cm.width) - 1, cx1); ++ix) {
              const int v = cm.data[static_cast<size_t>(iy) * cm.width + ix];
              if (v < 100 && v >= 0) continue;
              const double wx = cm.origin_x + (ix + 0.5) * res;
              const double wy = cm.origin_y + (iy + 0.5) * res;
              const double dx = wx - p.x, dy = wy - p.y;
              const double lx = c * dx + sn * dy;
              const double ly = -sn * dx + c * dy;
              if (pointInPolygon(lx, ly, check_fp_tol)) {
                if (why) {
                  *why = "cell-center pt " + std::to_string(i) +
                         " cell=" + std::to_string(ix) + "," + std::to_string(iy) +
                         " cost=" + std::to_string(v);
                }
                if (fail_index) *fail_index = i;
                return false;
              }
            }
          }
        }
        for (const auto & q : samples) {
          const double wx = p.x + c * q.first - sn * q.second;
          const double wy = p.y + sn * q.first + c * q.second;
          const int gx = static_cast<int>(std::floor((wx - cm.origin_x) / res));
          const int gy = static_cast<int>(std::floor((wy - cm.origin_y) / res));
          if (gx < 0 || gy < 0 || gx >= static_cast<int>(cm.width) ||
              gy >= static_cast<int>(cm.height)) {
            if (why) {
              *why = "oob pt " + std::to_string(i) + " xy=(" +
                     std::to_string(wx) + "," + std::to_string(wy) + ")";
            }
            if (fail_index) *fail_index = i;
            return false;
          }
          const int v = cm.data[static_cast<size_t>(gy) * cm.width + gx];
          if (v >= 100 || v < 0) {
            if (why) {
              *why = "pt " + std::to_string(i) + " d_start=" + std::to_string(arc) +
                     " cell=" + std::to_string(gx) + "," + std::to_string(gy) +
                     " cost=" + std::to_string(v);
            }
            if (fail_index) *fail_index = i;
            return false;
          }
        }
      }
      prefix_arc += seg_len;
    }
    return true;
  }


  core::Costmap buildStartClearedCostmap(const core::Pose2D & pose,
                                         double margin,
                                         bool enabled, bool require_live = false)
  {
    core::Costmap cm;
    core::CostmapGrid live_grid;
    bool live_fresh = false;
    {
      std::lock_guard<std::mutex> map_lk(map_mu_);
      cm = planner_costmap_;
      const ros::Time now = ros::Time::now();
      live_fresh = !live_grid_stamp_.isZero() && live_grid_stamp_ <= now &&
        (now - live_grid_stamp_).toSec() <= 0.5 &&
        live_grid_.info.width > 0 && !live_grid_.data.empty();
      if (require_live && !live_fresh) return core::Costmap{};
      if (live_fresh) { live_grid = live_grid_; }
    }
    if (cm.data.empty() || cm.width == 0 || cm.height == 0 ||
        cm.resolution <= 0.0) {
      return cm;
    }
    if (cm.grid) {
      cm.grid = std::make_shared<core::CostmapGrid>(*cm.grid);
    }
    // 把当前局部实时障碍 (scan/track/voxel/RGB-D) 叠加进本次规划快照:
    // 全局规划地图本身只含静态图/禁区, 若不叠加, 全局路径会穿过局部 costmap
    // 里已经判定不可通的障碍, 控制器/安全层拒绝执行 -> 卡死并反复重规划出同一条路.
    // 只改本次 snapshot (grid 已深拷贝), 不污染 planner_costmap_ 与持久地图.
    if (live_fresh) {
      mergeLiveObstacles(cm, live_grid, /*include_grid=*/true);
    }
    if (!enabled) {
      return cm;
    }
    // 清除盒必须覆盖**规划器实际使用的轮廓** (planner_footprint_ = configured 外扩
    // planner_footprint_margin_), 再加半格取整余量。以前用 configured_footprint_ + 0.05,
    // 而规划器按 configured + 0.06 判定, 所以保险杠距墙 5~6cm 时 start 必被判进障碍。
    const std::vector<std::pair<double, double>> & clear_fp =
      planner_footprint_.size() >= 3 ? planner_footprint_ : configured_footprint_;
    // 多边形本身已经含 planner_footprint_margin_(0.06), 这里只补半格取整误差;
    // 再叠加 planning_start_clear_margin_(0.05) 会把真实墙多挖掉 5cm, 反而给
    // "起步就贴着墙穿过去"开了口子。margin(带 0.05) 只留给下面的圆模型兜底。
    const double poly_margin = 0.5 * cm.resolution;

    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    margin = std::max(0.0, margin);
    const double res = cm.resolution;

    auto clear_cell = [&](int ix, int iy) {
      if (ix < 0 || iy < 0 ||
          ix >= static_cast<int>(cm.width) || iy >= static_cast<int>(cm.height)) {
        return;
      }
      const size_t idx = static_cast<size_t>(iy) * cm.width + ix;
      if (idx < cm.data.size()) { cm.data[idx] = 0; }
      if (cm.grid && idx < cm.grid->data.size()) { cm.grid->data[idx] = 0; }
    };

    if (clear_fp.size() >= 3) {
      double min_x = std::numeric_limits<double>::max();
      double max_x = std::numeric_limits<double>::lowest();
      double min_y = std::numeric_limits<double>::max();
      double max_y = std::numeric_limits<double>::lowest();
      for (const auto & v : clear_fp) {
        const double wx = pose.x + c * v.first - s * v.second;
        const double wy = pose.y + s * v.first + c * v.second;
        min_x = std::min(min_x, wx);
        max_x = std::max(max_x, wx);
        min_y = std::min(min_y, wy);
        max_y = std::max(max_y, wy);
      }
      const int x0 = static_cast<int>(std::floor(
        (min_x - poly_margin - cm.origin_x) / res));
      const int x1 = static_cast<int>(std::ceil(
        (max_x + poly_margin - cm.origin_x) / res));
      const int y0 = static_cast<int>(std::floor(
        (min_y - poly_margin - cm.origin_y) / res));
      const int y1 = static_cast<int>(std::ceil(
        (max_y + poly_margin - cm.origin_y) / res));
      for (int iy = y0; iy <= y1; ++iy) {
        for (int ix = x0; ix <= x1; ++ix) {
          const double wx = cm.origin_x + (ix + 0.5) * res;
          const double wy = cm.origin_y + (iy + 0.5) * res;
          const double dx = wx - pose.x;
          const double dy = wy - pose.y;
          const double lx = c * dx + s * dy;
          const double ly = -s * dx + c * dy;
          if (pointInPolygon(lx, ly, clear_fp) ||
              pointPolygonDistance(lx, ly, clear_fp) <= poly_margin) {
            clear_cell(ix, iy);
          }
        }
      }
    } else {
      const double radius = std::max(0.0, robot_radius_) + margin;
      const int x0 = static_cast<int>(std::floor(
        (pose.x - radius - cm.origin_x) / res));
      const int x1 = static_cast<int>(std::ceil(
        (pose.x + radius - cm.origin_x) / res));
      const int y0 = static_cast<int>(std::floor(
        (pose.y - radius - cm.origin_y) / res));
      const int y1 = static_cast<int>(std::ceil(
        (pose.y + radius - cm.origin_y) / res));
      for (int iy = y0; iy <= y1; ++iy) {
        for (int ix = x0; ix <= x1; ++ix) {
          const double wx = cm.origin_x + (ix + 0.5) * res;
          const double wy = cm.origin_y + (iy + 0.5) * res;
          if (std::hypot(wx - pose.x, wy - pose.y) <= radius) {
            clear_cell(ix, iy);
          }
        }
      }
    }
    return cm;
  }

  core::Costmap buildRecoveryCostmap()
  {
    return buildStartClearedCostmap(
      toCorePose(current_pose_), recovery_start_clear_margin_,
      recovery_clear_start_footprint_);
  }

  // ---- 反向逃逸规划 (在后台线程执行, 不阻塞控制环) ----
  struct RecoveryPlanOutcome {
    uint64_t gen = 0;      // 生成它的 recovery_plan_gen_, 回来时要校验
    bool ok = false;
    core::Path path;
    size_t candidate = 0;
    double target_distance = 0.0;
    std::string error;
  };

  RecoveryPlanOutcome planReverseEscape(
      const core::Pose2D & pose, const core::Costmap & costmap,
      const std::vector<core::Pose2D> & targets,
      const std::vector<std::pair<double, double>> & footprint_samples,
      double planning_budget)
  {
    RecoveryPlanOutcome out;
    auto planner = nav_core::NavigationFactory::createPlanner("hybrid_astar");
    if (!planner) { out.error = "no recovery planner"; return out; }
    core::PlannerConfig rcfg;
    rcfg.name = "hybrid_astar";
    rcfg.resolution = 0.05;
    rcfg.max_iterations = planner_max_iterations_;
    rcfg.timeout = planner_timeout_ > 0.0 ? std::min(planner_timeout_, 2.0) : 2.0;
    rcfg.allow_reverse = true;
    rcfg.reverse_only = true;
    rcfg.start_relax_radius = recovery_start_relax_radius_;
    rcfg.goal_tolerance = planner_goal_tolerance_;
    if (!planner->initialize(rcfg)) { out.error = "recovery planner init failed"; return out; }
    planner->setInflationRadius(inflation_radius_);
    planner->setRobotRadius(robot_radius_);
    planner->setRobotFootprint(configured_footprint_);
    planner->setCostmap(costmap);
    auto target_free = [&](const core::Pose2D & target) {
      if (footprint_samples.empty() || !costmap.grid) { return true; }
      return core::footprintCost(*costmap.grid, target, footprint_samples) < 100;
    };
    const ros::Time started = ros::Time::now();
    for (size_t i = 0; i < targets.size(); ++i) {
      if ((ros::Time::now() - started).toSec() > planning_budget) {
        out.error = "planning budget exceeded";
        ROS_WARN("[rosiwit_navigation_ros1] reverse escape planning budget %.1fs "
                 "exceeded after %zu candidates", planning_budget, i);
        break;
      }
      if (!target_free(targets[i])) { continue; }
      const auto result = planner->plan(pose, targets[i]);
      if (!result.is_ok()) {
        out.error = result.error_message();
        ROS_WARN("[rosiwit_navigation_ros1] reverse escape candidate=%zu failed: %s",
                 i + 1, result.error_message().c_str());
        continue;
      }
      out.ok = true;
      out.path = result.value();
      out.candidate = i;
      out.target_distance = std::hypot(targets[i].x - pose.x, targets[i].y - pose.y);
      return out;
    }
    if (out.error.empty()) { out.error = "no valid escape target"; }
    return out;
  }

  bool startRecovery(bool direct_reverse = false, bool allow_blind_reverse = false)
  {
    if (!recovery_enabled_ || coverage_active_ ||
        recovery_attempts_ >= recovery_max_attempts_) {
      return false;
    }
    // Recovery is for navigation/path tasks only.  This uses the algorithm
    // layer's ActionTask kind, so /goal_pose and RobotNaviCmdAction take the
    // same path; only ROTATE/BACK_OFF primitives are excluded.
    if (task_active_ &&
        action_task_.kind() != core::ActionKind::NAVIGATE &&
        action_task_.kind() != core::ActionKind::FOLLOW_PATH) {
      return false;
    }
    if (!recovery_planner_ || !recovery_controller_ || !updateCurrentPose()) return false;
    {
      std::lock_guard<std::mutex> map_lk(map_mu_);
      if (planner_costmap_.data.empty()) return false;
    }
    publishHardStop();
    ++path_seq_;  // Invalidate in-flight detours before entering recovery.
    ++recovery_attempts_;
    recovery_started_ = ros::Time::now();
    recovery_start_pose_ = toCorePose(current_pose_);
    planning_active_ = false;
    ++plan_generation_;
    ++plan_cancel_epoch_;
    if (async_planner_) { async_planner_->cancel(); }
    is_navigating_ = true;
    m_need_initial_rotate_ = false;

    // 安全停车触发的恢复直接倒车退出，不再先原地旋转（近障时旋转扫掠区
    // 必然被安全层挡住，白等 2s+ 且无法脱困）。普通无运动恢复保持原流程。
    recovery_direct_reverse_ = direct_reverse;
    recovery_allow_blind_reverse_ = allow_blind_reverse;
    recovery_spin_angle_ = recovery_spin_angle_deg_ * M_PI / 180.0;
    recovery_stage_ = RecoveryStage::CLEAR;
    recovery_phase_since_ = ros::Time::now();
    if (direct_reverse) {
      ROS_WARN("[recovery] %d/%d: clear costmaps -> direct reverse escape (safety stop)",
               recovery_attempts_, recovery_max_attempts_);
    } else {
      ROS_WARN("[recovery] %d/%d: clear costmaps -> spin %.0fdeg -> wait %.1fs -> reverse escape",
               recovery_attempts_, recovery_max_attempts_,
               recovery_spin_angle_ * 180.0 / M_PI, recovery_wait_sec_);
    }
    return true;
  }

  void clearRecoveryCostmaps()
  {
    // 清掉"动态层残留": 体素、跟踪目标、scan 缓存. 规划视图本身是 static+keepout,
    // 重建一次即可 (可能上一次因地图更新没刷到).
    {
      std::lock_guard<std::mutex> dk(data_mu_);
      tracker_.clear();
      // Raw safety scan is never cleared by recovery.
    }
    {
      std::lock_guard<std::mutex> lk(layers_mu_);
      voxel_layer_.clear();
      if (rgbd_voxel_layer_) rgbd_voxel_layer_->clear();
      for (auto & cam : rgbd_cameras_) cam.filter.reset();
    }
    global_dirty_.store(true);
    updateCostmap();
    publishLocalCostmap(ros::TimerEvent());
    ROS_WARN("[recovery] costmaps cleared (voxel/tracked/scan) + planner view rebuilt");
  }

  // 倒车前用实时点云校验倒车走廊 (nav2 BackUp 的 simulate_ahead_time 思路).
  core::BodyScan bodyScan()
  {
    snapshotScan();
    const auto now = ros::Time::now();
    if (tick_scan_stamp_.isZero() || tick_scan_stamp_ > now ||
        (now-tick_scan_stamp_).toSec()>safety_source_timeout_) return {};
    const auto pose = toCorePose(current_pose_);
    const double c=std::cos(pose.theta), s=std::sin(pose.theta);
    const auto & scan = tick_safety_override_.empty() ? tick_scan_ : tick_safety_override_;
    core::BodyScan out;
    out.reserve(scan.size());
    for (const auto & p : scan) {
      const double dx=p.x-pose.x, dy=p.y-pose.y;
      if (std::isfinite(dx+dy)) out.emplace_back(c*dx+s*dy, c*dy-s*dx);
    }
    return out;
  }

  bool currentLiveGrid(core::Costmap & local)
  {
    std::lock_guard<std::mutex> lk(map_mu_);
    const auto now=ros::Time::now();
    if (live_grid_stamp_.isZero() || live_grid_stamp_>now ||
        (now-live_grid_stamp_).toSec()>.5 || live_grid_.data.empty()) return false;
    local.width=live_grid_.info.width;
    local.height=live_grid_.info.height;
    local.resolution=live_grid_.info.resolution;
    local.origin_x=live_grid_.info.origin.position.x;
    local.origin_y=live_grid_.info.origin.position.y;
    local.data=live_grid_.data;
    return true;
  }

  // Run only on gentle forward tracking. Keep the original controller in
  // charge at junctions, during turns, and whenever its detour is necessary.
  void guidePassage(geometry_msgs::Twist & cmd)
  {
    if (passage_speed_<=0 || cmd.linear.x<.05 || teleopActive() ||
        configured_footprint_.size()<3 || !safety_enabled_) return;
    auto proposed = toCoreVelocity(cmd);
    if (!core::guideNarrowPassage(bodyScan(), core::footprintBounds(configured_footprint_,{}),
                                  passage_speed_, proposed)) return;
    core::Costmap local{};
    if (!currentLiveGrid(local)) return;
    const auto pose=toCorePose(current_pose_);
    core::Path arc;
    for (int i=0;i<=4;++i) {
      const double t=.2*i, a=proposed.angular_z*t, d=proposed.linear_x*t;
      arc.points.emplace_back(core::Pose2D(pose.x+d*std::cos(pose.theta+a*.5),
        pose.y+d*std::sin(pose.theta+a*.5),pose.theta+a));
    }
    if (pathFootprintClear(arc,nullptr,nullptr,&local)) cmd=toRosTwist(proposed);
  }

  bool rearClearForBackoff(double dist, bool allow_unobserved = false)
  {
    snapshotScan();
    const auto & pts = tick_safety_override_.empty() ? tick_scan_ : tick_safety_override_;
    const auto stamp = tick_scan_stamp_;
    const auto now = ros::Time::now();
    if (pts.empty() || stamp.isZero() || stamp > now ||
        (now - stamp).toSec() > safety_source_timeout_) return false;
    const double yaw = yawFromQuat(current_pose_.pose.orientation);
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const auto body = core::footprintBounds(configured_footprint_, core::Pose2D{});
    const double rear = std::max(.20, -body.min_x);
    const double half_width = std::max(.40, std::max(-body.min_y,body.max_y) + .05);
    int observed = 0;
    for (const auto & p : pts) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
      const double dx = p.x - current_pose_.pose.position.x;
      const double dy = p.y - current_pose_.pose.position.y;
      const double bx = cy * dx + sy * dy;
      const double by = -sy * dx + cy * dy;
      if (bx <= -rear && std::fabs(by) <= half_width) ++observed;
      // Include the rear overhang at the destination. The scan is already
      // self-filtered, so even a single thin obstacle can veto the motion.
      if (bx <= 0 && bx >= -(dist + rear + .10) && std::fabs(by) <= half_width)
        return false;
    }
    if (observed > 2) { return true; }
    if (allow_unobserved) {
      // 2D 雷达前置且扫描扇区不覆盖车后，observed==0 表示"看不到后方"
      // 而不是"确认有障碍"。安全停车恢复按用户要求倒车脱困；后方仍由
      // 代价地图 footprint 检查把关，未知/静态障碍会拒绝倒车。
      ROS_WARN("[recovery] rear unobserved by lidar (FOV), allowing bounded reverse using costmap clearance");
      return true;
    }
    return false;
  }

  bool launchReverseEscape()
  {
      const core::Pose2D pose = toCorePose(current_pose_);
      const double back = std::max(0.30, recovery_back_distance_);
      const double side = std::max(0.20, back * 0.55);
      const double wide = std::max(0.45, back);
      // 先在正后方找目标; 再试更近/更远的目标和后左/后右弧线, 让
      // Hybrid A* 用反向路径绕开障碍, 而不是原地后退/旋转.
      auto behind = [&pose](double distance, double lateral) {
        const double cy = std::cos(pose.theta);
        const double sy = std::sin(pose.theta);
        return core::Pose2D(
          pose.x - cy * distance - sy * lateral,
          pose.y - sy * distance + cy * lateral,
          pose.theta);
      };
      auto behind_turn = [&pose](double distance, double lateral, double dyaw) {
        const double cy = std::cos(pose.theta);
        const double sy = std::sin(pose.theta);
        return core::Pose2D(
          pose.x - cy * distance - sy * lateral,
          pose.y - sy * distance + cy * lateral,
          pose.theta + dyaw);
      };
      const double inner = std::max(0.35, back * 0.83);
      std::vector<core::Pose2D> targets;
      targets.push_back(behind(back, 0.0));
      targets.push_back(behind(back * 0.70, 0.0));   // 后方目标太靠墙时退近一点
      targets.push_back(behind(back * 1.35, 0.0));    // 需要更长距离才能让开
      targets.push_back(behind(back * 0.85, side));   // 反向弧线绕左
      targets.push_back(behind(back * 0.85, -side));  // 反向弧线绕右
      // 贴着墙/充电桩时, 终点朝向也必须允许转开. 只要求目标位置和同一
      // 航向会让反向-only Hybrid A* 必须走 S 形, 短距离内几何不可达.
      // 左/右各试 ±0.6/±0.3rad 的终点航向, footprint 必须 free.
      for (double d : {back, back * 1.33, back * 1.66}) {
        for (double lateral : {-inner, inner}) {
          for (double dyaw : {-0.6, 0.6, -0.3, 0.3, 0.0}) {
            targets.push_back(behind_turn(d, lateral, dyaw));
          }
        }
      }
      // 更宽的侧向逃逸目标 (车身长边贴墙时 0.33m 仍不够).
      targets.push_back(behind(back * 0.70, wide));
      targets.push_back(behind(back * 0.70, -wide));
      targets.push_back(behind(back * 1.05, wide));
      targets.push_back(behind(back * 1.05, -wide));
      targets.push_back(behind(back * 2.0, wide));
      targets.push_back(behind(back * 2.0, -wide));

      if (!rearClearForBackoff(back * 2.0, recovery_allow_blind_reverse_)) {
        ROS_WARN("[recovery] 倒车走廊被实时点云挡住 (%.2fm), 放弃反向逃逸", back);
        return false;
      }
      const core::Costmap recovery_costmap = buildRecoveryCostmap();
      std::vector<std::pair<double, double>> footprint_samples;
      if (!configured_footprint_.empty()) {
        footprint_samples = core::sampleFootprint(
          configured_footprint_, std::max(0.02, footprint_sample_spacing_));
      }
      const double planning_budget = recovery_timeout_ > 0.0
        ? std::min(6.0, recovery_timeout_ * 0.8) : 6.0;
      // 旧规划一律作废, 不复用: 它可能是上一轮恢复、甚至切图/重定位前的位姿算出来的。
      // (以前这里"复用在飞 future", 于是 out.gen 校验对这条路径完全失效。)
      discardRecoveryPlan();
      // 恢复规划放后台线程: 以前在 10Hz 控制定时器里同步跑, 单次最多阻塞
      // 6s, 期间不发 cmd_vel, 底盘继续执行最后一条速度指令 (危险).
      ++recovery_plan_gen_;
      const uint64_t plan_gen = recovery_plan_gen_;
      recovery_layout_ = built_layout_.load();
      recovery_plan_future_ = std::async(std::launch::async,
        [this, pose, recovery_costmap, targets, footprint_samples, planning_budget, plan_gen]() {
          RecoveryPlanOutcome out = planReverseEscape(pose, recovery_costmap, targets,
                                                      footprint_samples, planning_budget);
          out.gen = plan_gen;
          return out;
        });
      recovery_stage_ = RecoveryStage::PLANNING;
      ROS_WARN("[rosiwit_navigation_ros1] recovery planning started in background "
               "(%zu candidates)", targets.size());
      return true;
  }

  // nav2 `BackUp` 的等价物: 反向逃逸规划不可用时, 只要车尾走廊干净就直接直线倒车。
  // 以前这里直接 failRecovery(): 而原地转在窄通道里会被安全层挡住, 41 个候选目标
  // 又常常一个都规划不出来 -> 一次规划失败就判死 ("下目标没反应 / FAILED_RECOVERY")。
  bool startStraightReverseFallback(const char * why, double pocket_distance = 0.)
  {
    if (!recovery_controller_) { return false; }
    const double dist = pocket_distance>0 ? pocket_distance : std::max(0.30, recovery_back_distance_);
    if (pocket_distance<=0 && !rearClearForBackoff(dist, recovery_allow_blind_reverse_)) {
      ROS_WARN("[recovery] straight-reverse fallback blocked (rear %.2fm, %s)",
               dist, why);
      return false;
    }
    const core::Pose2D s = toCorePose(current_pose_);
    const int n = std::max(2, static_cast<int>(std::ceil(dist / 0.10)));
    core::Path path;
    path.points.reserve(static_cast<size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
      const double d = dist * static_cast<double>(i) / static_cast<double>(n);
      core::PathPoint pt;
      pt.pose = core::Pose2D(s.x - std::cos(s.theta) * d,
                             s.y - std::sin(s.theta) * d, s.theta);
      pt.velocity_x = 0.0;
      path.points.push_back(pt);
    }
    std::string fp_why;
    size_t fp_bad = 0;
    const auto snapshot = buildStartClearedCostmap(s, 0., false, pocket_distance>0 || recovery_allow_blind_reverse_);
    if (!pathFootprintClear(path, &fp_why, &fp_bad, &snapshot)) {
      ROS_WARN("[recovery] straight-reverse fallback footprint check failed: %s @%zu",
               fp_why.c_str(), fp_bad);
      return false;
    }
    discardRecoveryPlan();
    checked_retreat_ = pocket_distance>0;
    recovery_core_path_ = path;
    current_path_ = toRosPath(recovery_core_path_, map_frame_, ros::Time::now());
    recovery_controller_->setPath(recovery_core_path_);
    recovery_stage_ = RecoveryStage::FOLLOW;
    ROS_WARN("[recovery] %s -> straight-reverse fallback %.2fm (%zu pts)", why, dist,
             current_path_.poses.size());
    return true;
  }

  void failRecovery()
  {
    resetRecovery();
    failTask(movebase::RESULT_NO_PROGRESS, "FAILED_RECOVERY");
  }

  void finishRecovery()
  {
    // Resume the same high-level ActionTask regardless of whether the goal
    // came from /goal_pose or the RobotNaviCmdAction interface.  NAVIGATE goals
    // both carry goal_pose_; FOLLOW_PATH re-enters the path follower.
    const core::ActionKind kind = action_task_.kind();
    // 恢复成功: 让任务状态机重新计时并解除可能已锁存的 FAILED_STUCK
    // (update() 对非 RUNNING 是直接返回, 不清就会永久"判卡死 -> 恢复"循环)。
    const core::Pose2D now_pose = toCorePose(current_pose_);
    action_task_.noteMotion(now_pose, ros::Time::now().toSec());
    // 预算只在"真的换了个位置"时清零: 逃逸本身是 0.4 m, 所以 >=0.5 m 才算进展。
    // 否则原地打转 (恢复->判卡死->恢复) 会无限循环而不是如实报失败。
    // 恢复完成后先记录锚点, 等车沿任务路线真正前进 >=1m 再归还恢复预算,
    // 避免长任务前段两次小恢复后后段完全不能再脱困.
    // 注意: startPlanning(restart=true) 内部会调用 stopNavigation(), 它会清
    // recovery_progress_anchor_valid_; 所以锚点必须在恢复后的启动调用完成后再写.
    resetRecovery();
    if (task_active_ && kind == core::ActionKind::FOLLOW_PATH) {
      // Recovery owns a separate controller and only replaced the ROS path.
      // Reloading the original App command would replay completed segments.
      if (current_core_path_.points.size() < 2 || !controller_strategy_) {
        failTask(movebase::RESULT_PLAN_FAILED, "FAILED_RESUME_PATH");
        return;
      }
      publishHardStop();
      current_path_ = toRosPath(current_core_path_, map_frame_, ros::Time::now());
      global_path_pub_.publish(current_path_);
      last_motion_stamp_ = last_translation_stamp_ = ros::Time::now();
      last_translation_pose_ = current_pose_.pose.position;
      safety_stop_since_ = ros::Time();
      recovery_progress_anchor_ = now_pose;
      recovery_progress_anchor_valid_ = true;
      return;
    }
    if (task_active_ && !goal_pose_.header.frame_id.empty()) {
      publishHardStop();
      startPlanning(goal_pose_, /*allow_initial_rotate=*/false, /*restart=*/true);
      if (task_active_ && (is_navigating_ || planning_active_)) {
        recovery_progress_anchor_ = now_pose;
        recovery_progress_anchor_valid_ = true;
      }
      return;
    }
    stopNavigation();
  }

  double turnRadius() const
  {
    double radius=0.;
    for (const auto & q : configured_footprint_)
      radius=std::max(radius,std::hypot(q.first,q.second));
    return radius + std::max(.05, safety_monitor_.config().stop_radius_rotation-radius)
                  + std::max(0., footprint_shrink_)*std::sqrt(2.);
  }

  void armTurnaround()
  {
    publishHardStop();
    turn_after_reverse_=false;
    turnaround_dir_=0;
    turn_check_after_=ros::Time::now();
    recovery_stage_=RecoveryStage::TURNAROUND;
  }

  bool tryTurnaround()
  {
    // A reverse escape must not reverse the order of an App route or change
    // the requested terminal yaw. Only handle navigation to a point behind us.
    if (!turnaround_enabled_ || !safety_enabled_ || configured_footprint_.size()<3 ||
        !task_active_ || action_task_.kind()!=core::ActionKind::NAVIGATE ||
        action_task_.rotating() || goal_pose_.header.frame_id.empty()) return false;
    const auto pose=toCorePose(current_pose_);
    const double dx=goal_pose_.pose.position.x-pose.x, dy=goal_pose_.pose.position.y-pose.y;
    const double distance=std::hypot(dx,dy);
    if (distance<.45 || std::fabs(normalizeAngle(std::atan2(dy,dx)-pose.theta))<2.10)
      return false;
    const auto scan=bodyScan();
    const auto snapshot=buildStartClearedCostmap(pose,0.,false,true);
    const double radius=turnRadius();
    if (core::turnScanClear(scan,0.,radius) && core::turnDiskClear(snapshot,pose,radius)) {
      armTurnaround();
      return true;
    }
    // Reserve time for braking and the turn. Include the reverse controller's
    // 12 cm goal tolerance when checking the candidate turning disk.
    const double limit=std::min({2.*recovery_back_distance_, distance-.40,
                                 .12*std::max(0., recovery_timeout_-9.)});
    const double back=core::findTurnPocket(snapshot,scan,pose,
      core::footprintBounds(configured_footprint_,{}), radius+.12, limit);
    if (back>0 && startStraightReverseFallback("turning pocket",back)) {
      turn_after_reverse_=true;
      return true;
    }
    // No turning bay in reach. A short checked retreat may expose the next
    // section of corridor. Never fall through to an unobserved reverse here.
    const double short_back=std::min(recovery_back_distance_,limit);
    if (short_back>=.30 && core::rearObserved(scan,short_back,
        core::footprintBounds(configured_footprint_,{})) &&
        startStraightReverseFallback("verified corridor retreat",short_back)) return true;
    publishHardStop();
    turn_check_after_=ros::Time::now()+ros::Duration(.3);
    return true;
  }

  void turnaroundStep(const ros::Time & now)
  {
    const auto pose=toCorePose(current_pose_);
    const auto scan=bodyScan();
    if (tick_scan_stamp_<=turn_check_after_ || std::fabs(current_velocity_.linear.x)>.03) {
      publishHardStop();
      return;
    }
    if (!turnaround_dir_) {
      const double dx=goal_pose_.pose.position.x-pose.x, dy=goal_pose_.pose.position.y-pose.y;
      recovery_spin_target_=std::atan2(dy,dx);
      if (std::hypot(dx,dy)<.25) { finishRecovery(); return; }
      const auto snapshot=buildStartClearedCostmap(pose,0.,false,true);
      if (!core::turnDiskClear(snapshot,pose,turnRadius())) {
        publishHardStop();
        return;
      }
      turnaround_dir_=normalizeAngle(recovery_spin_target_-pose.theta)>0 ? 1 : -1;
      recovery_phase_since_=now;
    }
    core::Costmap local{};
    if (!core::turnScanClear(scan,0.,turnRadius()) || !currentLiveGrid(local) ||
        !core::turnDiskClear(local,pose,turnRadius())) {
      // A person may have entered the pocket. Recheck the map before resuming.
      armTurnaround();
      return;
    }
    const double err=normalizeAngle(recovery_spin_target_-pose.theta);
    if (std::fabs(err)<.06) {
      publishHardStop();
      if (std::fabs(current_velocity_.angular.z)<.08) finishRecovery();
      return;
    }
    if (std::fabs(err)<M_PI-.25) turnaround_dir_=err>0 ? 1 : -1;
    const double brake=core::angularBrakeLimit(err,max_accel_theta_,1./std::max(1.,controller_frequency_));
    geometry_msgs::Twist cmd;
    if (current_velocity_.angular.z*turnaround_dir_>=-.08)
      cmd.angular.z=turnaround_dir_*std::min({.55,max_velocity_theta_,1.5*std::fabs(err),brake});
    publishCommand(cmd);
    if (task_active_) publishActionOutputs();
  }

  void recoveryControlStep()
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    if (recovery_stage_ == RecoveryStage::NONE) return;
    const ros::Time now = ros::Time::now();
    // 恢复期间的倒车/原地转也是"在动": 明确告诉任务状态机, 否则卡死看门狗
    // 会把恢复耗时算成"无进展", 恢复一结束就判 FAILED_STUCK。
    if (task_active_ && !last_odom_stamp_.isZero()) {
      action_task_.noteMotion(toCorePose(current_pose_), now.toSec());
    }
    // 总超时必须在 stage 分派**之前**: 各 stage 分支都是自己 return, 放在后面只覆盖
    // 最后一个 stage (以前 PLANNING 等后台 future 时没有任何截止时间, 一旦规划线程
    // 卡住就永远停在这一步; noteMotion 又让任务看门狗不响)。
    if (recovery_timeout_ > 0.0 &&
        (now - recovery_started_).toSec() > recovery_timeout_) {
      ROS_WARN("[rosiwit_navigation_ros1] recovery timeout after %.1fs (stage=%d)",
               (now - recovery_started_).toSec(), static_cast<int>(recovery_stage_));
      // This is the total deadline. A new fallback here already has zero
      // execution budget and would immediately fail on the following tick.
      failRecovery();
      return;
    }
    if (recovery_stage_ == RecoveryStage::TURNAROUND) {
      turnaroundStep(now);
      return;
    }
    if (recovery_stage_ == RecoveryStage::CLEAR) {
      snapshotScan();
      const bool fresh_after_entry = !tick_scan_stamp_.isZero() &&
        tick_scan_stamp_ > recovery_started_ &&
        (ros::Time::now()-tick_scan_stamp_).toSec() <= safety_source_timeout_;
      if (!fresh_after_entry || tick_scan_stamp_>now || tick_scan_stamp_<=turn_check_after_) {
        publishHardStop();
        return;
      }
      // Evaluate turning space on the uncleared live map. Do not repeatedly
      // erase dynamic obstacles while waiting for a post-entry scan.
      if (tryTurnaround()) return;
      if (recovery_clear_costmaps_) { clearRecoveryCostmaps(); }
      if (recovery_direct_reverse_) {
        recovery_direct_reverse_ = false;
        recovery_stage_ = RecoveryStage::NONE;
        bool ok = startStraightReverseFallback("safety stop reverse");
        if (!ok) { ok = launchReverseEscape(); }
        if (!ok) {
          // 后方也不可退时不要直接判死：回到安全等待，障碍移除后可原地续跑。
          ROS_WARN("[recovery] safety-stop reverse escape unavailable, holding for obstacle clear");
          resetRecovery();
          safety_stop_since_ = ros::Time::now();
          beginSafetyWait();
          publishHardStop();
        }
        return;
      }
      recovery_spin_target_ = normalizeAngle(
        toCorePose(current_pose_).theta + recovery_spin_angle_);
      recovery_phase_since_ = now;
      recovery_stage_ = RecoveryStage::SPIN;
      publishCommand(geometry_msgs::Twist());
      return;
    }
    if (recovery_stage_ == RecoveryStage::SPIN) {
      const double err = normalizeAngle(
        recovery_spin_target_ - toCorePose(current_pose_).theta);
      const bool done = std::fabs(err) < 0.08 ||
        (now - recovery_phase_since_).toSec() > recovery_spin_timeout_;
      if (done) {
        recovery_stage_ = RecoveryStage::WAIT;
        recovery_phase_since_ = now;
        publishCommand(geometry_msgs::Twist());
        ROS_WARN("[recovery] spin done (residual %.2f rad)", err);
        return;
      }
      geometry_msgs::Twist cmd;
      // 安全层在出口处统一做旋转区判定 (车体扫掠面), 这里只管转
      cmd.angular.z = std::max(-max_velocity_theta_,
                               std::min(max_velocity_theta_, 1.2 * err));
      publishCommand(cmd);
      // 旋转被安全层按住 (窄通道里扫掠圆 0.66m 撞墙): 别等满 recovery_spin_timeout_,
      // 直接进入等待->反向逃逸, 否则每次恢复白烧 6s。
      if (last_safety_scale_ <= 0.01) {
        if (recovery_rot_blocked_since_.isZero()) {
          recovery_rot_blocked_since_ = now;
        } else if ((now - recovery_rot_blocked_since_).toSec() > 0.4) {
          recovery_rot_blocked_since_ = ros::Time();
          recovery_stage_ = RecoveryStage::WAIT;
          recovery_phase_since_ = now;
          ROS_WARN("[recovery] spin blocked by safety -> skip to wait");
        }
      } else {
        recovery_rot_blocked_since_ = ros::Time();
      }
      return;
    }
    if (recovery_stage_ == RecoveryStage::WAIT) {
      publishCommand(geometry_msgs::Twist());
      if ((now - recovery_phase_since_).toSec() >= recovery_wait_sec_) {
        recovery_stage_ = RecoveryStage::NONE;
        ROS_WARN("[recovery] wait done -> plan reverse escape");
        if (!launchReverseEscape()) { failRecovery(); }
      }
      return;
    }
    if (recovery_stage_ == RecoveryStage::PLANNING) {
      if (!recovery_plan_future_.valid()) {
        if (!startStraightReverseFallback("stale escape future")) { failRecovery(); }
        return;
      }
      if (recovery_plan_future_.wait_for(std::chrono::seconds(0)) !=
          std::future_status::ready) {
        // 规划中: 保持停车 (不是保持上一条速度), 控制环不被阻塞
        publishCommand(geometry_msgs::Twist());
        return;
      }
      RecoveryPlanOutcome out;
      try { out = recovery_plan_future_.get(); }
      catch (const std::exception & e) {
        ROS_ERROR("[rosiwit_navigation_ros1] recovery planning exception: %s", e.what());
      }
      if (out.gen != recovery_plan_gen_ || recovery_layout_ != layout_revision_.load()) {
        // 上一轮恢复的规划结果: 位姿/代价地图都已变, 不能拿它当本轮路径。
        ROS_WARN("[recovery] discard stale reverse-escape plan (gen %lu != %lu)",
                 static_cast<unsigned long>(out.gen),
                 static_cast<unsigned long>(recovery_plan_gen_));
        recovery_stage_ = RecoveryStage::NONE;
        if (!launchReverseEscape()) { failRecovery(); }
        return;
      }
      if (!out.ok) {
        ROS_ERROR("[rosiwit_navigation_ros1] reverse escape planning failed (%s)",
                  out.error.c_str());
        if (!startStraightReverseFallback("no escape path")) { failRecovery(); }
        return;
      }
      // The asynchronous search can outlive a scan and uses a cleared
      // start. Validate the entire swept path on a fresh, uncleared map.
      const auto start = toCorePose(current_pose_);
      const auto snapshot = buildStartClearedCostmap(start, 0., false, recovery_allow_blind_reverse_);
      if (out.path.points.empty() || start.distanceTo(out.path.points.front().pose) > .10 ||
          !pathFootprintClear(out.path, nullptr, nullptr, &snapshot)) {
        ROS_WARN("[recovery] escape no longer clear at execution time");
        if (!startStraightReverseFallback("escape invalidated")) failRecovery();
        return;
      }
      recovery_core_path_ = out.path;
      current_path_ = toRosPath(recovery_core_path_, map_frame_, ros::Time::now());
      if (recovery_controller_) { recovery_controller_->setPath(recovery_core_path_); }
      recovery_stage_ = RecoveryStage::FOLLOW;
      ROS_WARN("[rosiwit_navigation_ros1] recovery %d/%d: planned reverse escape "
               "candidate=%zu target_distance=%.2fm (%zu pts)",
               recovery_attempts_, recovery_max_attempts_, out.candidate + 1,
               out.target_distance, current_path_.poses.size());
      return;
    }

    const core::Pose2D pose = toCorePose(current_pose_);

    if (recovery_stage_ == RecoveryStage::FOLLOW) {
      if (!recovery_controller_ || current_path_.poses.empty()) {
        failRecovery();
        return;
      }
      if (recovery_controller_->isGoalReached(pose)) {
        if (turn_after_reverse_) armTurnaround();
        else finishRecovery();
        return;
      }
      if (checked_retreat_) {
        const auto & end=recovery_core_path_.points.back();
        const double remaining=pose.distanceTo(end.pose);
        core::Costmap local{};
        core::Path suffix;
        suffix.points.emplace_back(pose);
        suffix.points.push_back(end);
        if (!core::rearObserved(bodyScan(),remaining,core::footprintBounds(configured_footprint_,{})) ||
            !currentLiveGrid(local) || !pathFootprintClear(suffix,nullptr,nullptr,&local)) {
          publishHardStop();
          return;
        }
      }
      const auto core_cmd = recovery_controller_->computeVelocityCommand(
        pose, toCoreVelocity(current_velocity_));
      if (recovery_controller_->hardStopRequested() || (checked_retreat_ && core_cmd.linear_x>0)) {
        publishHardStop();
        return;
      }
      publishCommand(toRosTwist(core_cmd));
      recordActionTraveled();
      if (task_active_) publishActionOutputs();
      return;
    }

  }

  bool sensorFailSafe(std::string & status, int & result_code)
  {
    snapshotScan();
    const auto scan = tick_scan_stamp_;
    const auto cloud = tick_cloud_stamp_;
    const ros::Time now = ros::Time::now();
    if (!current_map_) {
      status = "STOPPED_MAP";
      result_code = movebase::RESULT_GLOBAL_MAP_ERROR;
      return false;
    }
    // 地图是静态产物, 可能只发一次/latch; map_timeout<=0 表示不按新鲜度判.
    if (map_timeout_ > 0.0 && !last_map_stamp_.isZero() &&
        (now - last_map_stamp_).toSec() > map_timeout_) {
      status = "STOPPED_MAP";
      result_code = movebase::RESULT_GLOBAL_MAP_ERROR;
      return false;
    }
    if (require_scan_ && (scan.isZero() || scan > now || (now-scan).toSec() > scan_timeout_)) {
      status = "STOPPED_SCAN";
      result_code = movebase::RESULT_PERCEPTION_TIMEOUT;
      return false;
    }
    if (voxel_enabled_ && require_cloud_ &&
        (cloud.isZero() || cloud > now || (now-cloud).toSec() > cloud_timeout_)) {
      status = "STOPPED_CLOUD";
      result_code = movebase::RESULT_PERCEPTION_TIMEOUT;
      return false;
    }
    return true;
  }

  void updateMotionWatch(const ros::Time & now)
  {
    const auto & p = current_pose_.pose.position;
    const double yaw = yawFromQuat(current_pose_.pose.orientation);
    const double moved = std::hypot(p.x - last_motion_pose_.x, p.y - last_motion_pose_.y);
    const double turned = std::fabs(normalizeAngle(yaw - last_motion_yaw_));
    // 整体运动计时保留“转动也算动”, 给合法原地转向用.
    if (last_motion_stamp_.isZero() || moved > 0.03 || turned > 0.05) {
      last_motion_pose_ = p;
      last_motion_yaw_ = yaw;
      last_motion_stamp_ = now;
    }
    // 平移进展单独计时: 持续原地转圈也算 yaw 在变, 旧逻辑永远不触发 no-motion.
    const double trans_moved = last_translation_stamp_.isZero()
      ? 1.0
      : std::hypot(p.x - last_translation_pose_.x, p.y - last_translation_pose_.y);
    if (last_translation_stamp_.isZero() || trans_moved > 0.03) {
      last_translation_pose_ = p;
      last_translation_stamp_ = now;
    }
  }

  void motionCallback(const std_msgs::String::ConstPtr & msg)
  {
    core::MotionRisk risk;
    std::string reason;
    try {
      boost::property_tree::ptree fields;
      std::istringstream in(msg->data);
      boost::property_tree::read_json(in, fields);
      risk.stamp = fields.get<double>("stamp");
      risk.error_m = fields.get<double>("axis_error_budget_m");
      risk.blocked = fields.get<bool>("blocked");
      reason = fields.get<std::string>("reason");
    } catch (const boost::property_tree::ptree_error &) {
      ROS_WARN_THROTTLE(5.0,"Invalid /slam/motion_quality");
      return;
    }
    std::lock_guard<std::recursive_mutex> lk(state_mu_);
    const double now = ros::Time::now().toSec();
    if (!(risk.stamp > 0 && risk.stamp <= now) ||
        (motion_risk_.stamp <= now && risk.stamp <= motion_risk_.stamp)) return;
    motion_risk_ = risk;
    motion_reason_ = reason;
  }

  core::LocalizationHealth motionHealth() const
  {
    return motion_risk_.health(ros::Time::now().toSec(), motion_timeout_, motion_stop_m_);
  }

  void slamInfoCallback(const xzrobot_ros_dependency::SlamInfo::ConstPtr & msg)
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    // 唯一来源: /slam/info (SlamInfo, 厂商类型)。
    // 位姿跳变检测: map_name 变化 => 坐标系跳了(切图/重定位), 旧计划立即作废。
    if (has_reloc_baseline_ && !msg->map_name.empty() &&
        msg->map_name != last_map_id_) {
      pending_jump_seq_.store(0);
      motion_risk_ = {};
      pending_jump_reason_.store(1);
      pose_jump_pending_.store(true);
      abortCoverageMapChange(movebase::RESULT_POSE_ERROR, "FAILED_MAP_CHANGED");
    }
    if (!msg->map_name.empty()) {
      last_map_id_ = msg->map_name;
      has_reloc_baseline_ = true;
    }
    last_slam_info_stamp_ = ros::Time::now();
    last_slam_status_ = msg->location_status;
    last_slam_matching_ = msg->matching_degree;
    // SlamInfo.slam_state: 0=MAPPING / 1=LOCALIZATION / 2=ERROR。
    // 用来区分"没有定位(建图)"与"定位中/定位退化": 只凭 health/status 无法区分
    // (建图模式下 LocalizationState 的 health 恒为 INIT)，以前按状态停车会永久停住。
    last_slam_pipeline_mode_ = msg->slam_state;
  }


  /// 位姿跳变 (切图/重定位/手动初始位姿): 旧计划在新坐标系下已经没有意义。
  /// 只作废"计划与跟踪状态", 不清目标 —— 目标是地图坐标, 跳变后仍然有效。
  void onPoseJump(uint32_t seq, const std::string & why)
  {
    ROS_WARN("[nav] pose jump (%s, seq=%u): invalidate plan, stop and replan",
             why.c_str(), seq);
    // A new map invalidates the destination as well as the path. A locked
    // charger is also unsafe to reuse across a frame discontinuity.
    if (task_active_ && (why == "map_switched" || docking_active_)) {
      failTask(movebase::RESULT_POSE_ERROR,
               why == "map_switched" ? "FAILED_MAP_CHANGED" : "FAILED_POSE_JUMP");
    }
    // 段间连接正在规划时切图/重定位: 旧坐标系下的连接段没有意义, 直接结束任务,
    // 不能让 action 挂着一个永远不回来的规划 (is_navigating_=false, 看门狗也不动).
    if (segment_connection_active_) {
      segment_connection_active_ = false;
      if (task_active_) { failTask(movebase::RESULT_POSE_ERROR, "FAILED_POSE_JUMP"); }
    }
    // 1) 作废在途异步规划: 否则旧坐标系下的结果会被 applyPlanningResult 装回来
    if (planning_active_ || async_plan_future_.valid()) {
      planning_active_ = false;
      ++plan_generation_;
      ++plan_cancel_epoch_;
      if (async_planner_) { async_planner_->cancel(); }
    }
    // 2) 清计划/跟踪状态, 控制器从当前位姿重新起算 (避免旧 crosstrack 积分)
    ++path_seq_;
    current_core_path_.points.clear();
    current_path_.poses.clear();
    if (controller_strategy_) { controller_strategy_->reset(); }
    {
      std::lock_guard<std::mutex> hist_lk(pose_hist_mu_);
      pose_hist_.clear();
    }
    edge_side_ = 0;
    if (coverage_active_) {
      coverage_grid_.breakSweep();
      coverage_route_.clear();
      quality_epoch_ = ros::Time::now();
      ++coverage_epoch_;
      votes_ = {};
      last_defect_ = quality_epoch_;
      if (why == "map_switched")
        abortCoverageMapChange(movebase::RESULT_POSE_ERROR, "FAILED_MAP_CHANGED");
    }
    // current_pose_ still belongs to the old frame. Seed from the next TF.
    if (pose_ekf_enabled_) last_ekf_t_ = -1.0;
    resetRecovery();
    safety_monitor_.reset();
    replan_blocked_count_ = 0;
    // 3) 先停车: 不能让跳变前一拍算出的指令继续推机器人
    publishHardStop();
    // 4) 下一拍立刻重规划 (replanningCheck 看 since_plan)
    last_plan_time_ = ros::Time();
    last_pose_jump_ = ros::Time::now();
  }

  core::LocalizationHealth localizationHealthState() const
  {
    const bool received = !last_slam_info_stamp_.isZero();
    const auto now = ros::Time::now();
    const bool fresh = received && now >= last_slam_info_stamp_ &&
      (now - last_slam_info_stamp_).toSec() <= slam_info_timeout_;
    core::SlamMode mode = core::SlamMode::Unknown;
    if (last_slam_pipeline_mode_ == 0) mode = core::SlamMode::Mapping;
    else if (last_slam_pipeline_mode_ == 1) mode = core::SlamMode::Localization;
    else if (last_slam_pipeline_mode_ == 2) mode = core::SlamMode::Error;
    return core::evaluateLocalizationHealth(
      received, fresh, static_cast<int>(last_slam_status_), mode,
      last_slam_matching_, slam_degrade_matching_, pose_jump_pending_.load(),
      require_localization_source_, localization_init_policy_, localization_no_score_policy_);
  }

  bool slamHealthLost() const
  {
    const auto now = ros::Time::now();
    return !last_slam_info_stamp_.isZero() && now >= last_slam_info_stamp_ &&
           (last_slam_status_ == 2 || last_slam_pipeline_mode_ == 2) &&
           (now - last_slam_info_stamp_).toSec() <= slam_info_timeout_;
  }

  double slamHealthScale() const
  {
    // INIT can be LIMITED even when the last matching score is high.
    const auto state = localizationHealthState();
    if (state == core::LocalizationHealth::READY) return 1.0;
    if (state == core::LocalizationHealth::LIMITED)
      return std::isfinite(slam_degrade_scale_) ? std::clamp(slam_degrade_scale_,0.,1.) : 0.;
    return 0.0;
  }

  bool motionBlocked()
  {
    std::lock_guard<std::mutex> lk(output_mu_);
    if (teleopActive()) {
      response_guard_.reset();
      return false;
    }
    return response_guard_.blocked(steadyMs(), motion_response_timeout_,
      toCoreVelocity(last_published_cmd_), toCoreVelocity(current_velocity_));
  }

  // 局部路径: 只发布机器人前方 ~4m 的切片 (之前把整条全局路径发到
  // /local_path, 而且旋转/恢复/末段分支提前 return 时不刷新 -> 话题冻结).
  void publishLocalPathSlice()
  {
    if (current_core_path_.points.size() < 2) return;
    const core::Pose2D cp = toCorePose(current_pose_);
    size_t nearest = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < current_core_path_.points.size(); ++i) {
      const auto & q = current_core_path_.points[i].pose;
      const double d = std::hypot(q.x - cp.x, q.y - cp.y);
      if (d < best) { best = d; nearest = i; }
    }
    nav_msgs::Path out;
    out.header.frame_id = map_frame_;
    out.header.stamp = ros::Time::now();
    double acc = 0.0;
    geometry_msgs::Point prev;
    for (size_t i = nearest; i < current_core_path_.points.size(); ++i) {
      const auto & q = current_core_path_.points[i].pose;
      if (i > nearest) {
        acc += std::hypot(q.x - prev.x, q.y - prev.y);
        if (acc > 4.0) { break; }
      }
      geometry_msgs::PoseStamped ps;
      ps.header = out.header;
      ps.pose.position.x = q.x;
      ps.pose.position.y = q.y;
      ps.pose.position.z = 0.0;
      ps.pose.orientation.z = std::sin(q.theta * 0.5);
      ps.pose.orientation.w = std::cos(q.theta * 0.5);
      out.poses.push_back(ps);
      prev.x = q.x;
      prev.y = q.y;
    }
    if (!out.poses.empty()) { path_pub_.publish(out); }
  }

  // 后台 "RPP 无解 -> 全局 A* 找重入点" 的结果.
  struct AvoidPlanResult {
    uint64_t seq = 0;      // 发起时的 path_seq_, 回来时校验路径有没有换过
    bool ok = false;
    core::Path stitched;   // A* 绕行段 + 原路径重入点之后的部分
    size_t rejoin = 0;
    double rejoin_x = 0.0;
    double rejoin_y = 0.0;
    double start_x = 0.0;
    double start_y = 0.0;
    size_t detour_pts = 0;
    size_t tries = 0;
  };

  // 把局部实时障碍 (scan/track/voxel) 盖到全局规划地图上: 全局 A* 必须看得见
  // 人/车, 否则会规划一条"穿过动态障碍"的绕行段. 只写 cm.data, 不动
  // cm.grid->data (grid 是 planner_costmap_ 共享的, 改了会污染全局地图).
  static void mergeLiveObstacles(core::Costmap & cm, const core::CostmapGrid & live,
                                 bool include_grid = false)
  {
    if (!cm.grid || live.data.empty()) { return; }
    const size_t gw_sz = static_cast<size_t>(cm.grid->info.width);
    const size_t gh_sz = static_cast<size_t>(cm.grid->info.height);
    if (gw_sz == 0 || gh_sz == 0 || cm.data.size() != gw_sz * gh_sz) { return; }
    const double gres = cm.grid->info.resolution;
    const double gox = cm.grid->info.origin.position.x;
    const double goy = cm.grid->info.origin.position.y;
    const double lres = live.info.resolution;
    const double lox = live.info.origin.position.x;
    const double loy = live.info.origin.position.y;
    const int gw = static_cast<int>(gw_sz);
    const int gh = static_cast<int>(gh_sz);
    const int lw = static_cast<int>(live.info.width);
    const int lh = static_cast<int>(live.info.height);
    if (!(gres > 1e-6 && lres > 1e-6) || lw <= 0 || lh <= 0 ||
        live.data.size() != static_cast<size_t>(lw)*lh) return;
    for (int y = 0; y < lh; ++y) {
      const double wy = loy + (y + 0.5) * lres;
      const int gy = static_cast<int>(std::floor((wy - goy) / gres));
      if (gy < 0 || gy >= gh) { continue; }
      for (int x = 0; x < lw; ++x) {
        const int8_t c = live.data[static_cast<size_t>(y) * lw + x];
        if (c <= 0) { continue; }
        const double wx = lox + (x + 0.5) * lres;
        const int gx = static_cast<int>(std::floor((wx - gox) / gres));
        if (gx < 0 || gx >= gw) { continue; }
        const size_t dst_idx = static_cast<size_t>(gy) * gw + gx;
        int8_t & dst = cm.data[dst_idx];
        // Soft inflation must not make an unknown map cell traversable.
        if (dst < 0 && c < 100) continue;
        if (c > dst) {
          dst = c;
          if (include_grid && dst_idx < cm.grid->data.size() &&
              cm.grid->data[dst_idx] < c) {
            cm.grid->data[dst_idx] = c;
          }
        }
      }
    }
  }

  // 重入点 footprint 是否可放: 直接读合并后的 cm.data (含局部实时障碍).
  // 不能用 footprintCost(*cm.grid, ...) — grid->data 是共享的全局图, 没盖实时层.
  static bool footprintFree(const core::Costmap & cm, const core::Pose2D & pose,
                            const std::vector<std::pair<double, double>> & samples)
  {
    if (!cm.grid || cm.data.empty()) { return false; }
    const auto & info = cm.grid->info;
    const double res = info.resolution;
    const double ox = info.origin.position.x;
    const double oy = info.origin.position.y;
    const int w = static_cast<int>(info.width);
    const int h = static_cast<int>(info.height);
    if (!(res > 1e-6) || w <= 0 || h <= 0 ||
        cm.data.size() != static_cast<size_t>(w)*h) return false;
    const auto costAt = [&](double x, double y) -> int {
      const int gx = static_cast<int>(std::floor((x - ox) / res));
      const int gy = static_cast<int>(std::floor((y - oy) / res));
      if (gx < 0 || gy < 0 || gx >= w || gy >= h) { return 100; }
      const int v = cm.data[static_cast<size_t>(gy) * w + gx];
      return v < 0 ? 100 : v;
    };
    if (samples.empty()) { return costAt(pose.x, pose.y) < 100; }
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    for (const auto & sample : samples) {
      const double wx = pose.x + c * sample.first - s * sample.second;
      const double wy = pose.y + s * sample.first + c * sample.second;
      if (costAt(wx, wy) >= 100) { return false; }
    }
    return true;
  }

  // 沿路径从 start_idx 向前 (max_dist 内), 找出最后一个 footprint 压到障碍的
  // 路径点索引. 重入点必须在这之后: 否则 A* 会轻松到达"障碍前"的点, 拼回原
  // 路径后下一拍又被同一个障碍挡住, 形成反复重规划.
  // 返回 -1 表示窗口内没有阻塞.
  static int lastBlockedIndex(const core::Costmap & cm, const core::Path & path,
                              size_t start_idx,
                              const std::vector<std::pair<double, double>> & fp_samples,
                              double max_dist)
  {
    if (!cm.grid || path.points.size() < 2 || fp_samples.empty()) { return -1; }
    const size_t n = path.points.size();
    const size_t s0 = std::min(start_idx, n - 1);
    int last = -1;
    double acc = 0.0;
    for (size_t i = s0; i < n; ++i) {
      if (i > s0) {
        acc += std::hypot(path.points[i].pose.x - path.points[i - 1].pose.x,
                          path.points[i].pose.y - path.points[i - 1].pose.y);
      }
      if (acc > max_dist) { break; }
      if (!footprintFree(cm, path.points[i].pose, fp_samples)) {
        last = static_cast<int>(i);
      }
    }
    return last;
  }

  // 后台线程: 从 first_idx 沿原路径往后 (s 增大方向) 找第一个
  // "重入点 footprint 可放 + 全局 A* 可达" 的点, 拼成新路径.
  AvoidPlanResult planAvoidRejoin(const core::Costmap & costmap,
                                  const core::Pose2D & start_pose,
                                  const core::Path & path_snapshot,
                                  const std::vector<std::pair<double, double>> & fp_samples,
                                  size_t first_idx, uint64_t seq)
  {
    AvoidPlanResult out;
    out.seq = seq;
    out.start_x = start_pose.x;
    out.start_y = start_pose.y;
    if (!avoid_replanner_) { return out; }
    avoid_replanner_->setCostmap(costmap);

    const size_t n = path_snapshot.points.size();
    if (n < 2) { return out; }
    size_t k = std::min(first_idx, n - 1);
    const auto t0 = std::chrono::steady_clock::now();
    const auto budget = std::chrono::milliseconds(600);
    while (k < n) {
      if (std::chrono::steady_clock::now() - t0 > budget) { break; }
      ++out.tries;
      const core::Pose2D goal = path_snapshot.points[k].pose;
      bool goal_free = true;
      if (!fp_samples.empty()) {
        goal_free = footprintFree(costmap, goal, fp_samples);
      }
      if (goal_free) {
        const auto result = avoid_replanner_->plan(start_pose, goal);
        if (result.is_ok() && result.value().points.size() >= 2) {
          out.ok = true;
          out.rejoin = k;
          out.rejoin_x = goal.x;
          out.rejoin_y = goal.y;
          out.detour_pts = result.value().points.size();
          out.stitched = result.value();
          out.stitched.points.reserve(out.stitched.points.size() + (n - k));
          for (size_t q = k; q < n; ++q) {
            const core::Pose2D & p = path_snapshot.points[q].pose;
            if (!out.stitched.points.empty()) {
              const core::Pose2D & last = out.stitched.points.back().pose;
              // Keep co-located heading changes in the remaining route.
              if (p.distanceTo(last) < 1e-3 &&
                  std::fabs(normalizeAngle(p.theta-last.theta)) < 1e-3) continue;
            }
            out.stitched.points.push_back(path_snapshot.points[q]);
          }
          return out;
        }
      }
      // 下一个候选: 至少 0.6m
      double step = 0.0;
      while (k + 1 < n && step < 0.6) {
        step += std::hypot(path_snapshot.points[k + 1].pose.x -
                             path_snapshot.points[k].pose.x,
                           path_snapshot.points[k + 1].pose.y -
                             path_snapshot.points[k].pose.y);
        ++k;
      }
      if (step < 1e-6) { ++k; }
    }
    return out;
  }

  // RPP 横向偏移无解时, 发起一次后台 "全局 A* + 原路径重入点" 搜索.
  // 控制环里绝不能同步跑 A*: 单次 plan() 几十~上百 ms, 会拖死 cmd_vel 和看门狗.
  void tryAvoidReplan()
  {
    if (avoid_planning_) { return; }
    if (!task_active_ || coverage_active_ || planning_active_ ||
        recovery_stage_ != RecoveryStage::NONE) {
      return;
    }
    if (action_task_.kind() != core::ActionKind::FOLLOW_PATH) { return; }
    if (current_core_path_.points.size() < 3 || !avoid_replanner_) { return; }
    const ros::Time now = ros::Time::now();
    if (!last_avoid_replan_.isZero() && (now - last_avoid_replan_).toSec() < 1.5) {
      return;
    }
    size_t tracking = 0;
    {
      std::lock_guard<std::mutex> cl(controller_mu_);
      auto * rpp = dynamic_cast<controllers::RppController *>(controller_strategy_.get());
      if (!rpp || !rpp->avoidNoSolution()) { return; }
      tracking = rpp->getCurrentWaypointIndex();
    }

    core::Costmap cm;
    {
      std::lock_guard<std::mutex> map_lk(map_mu_);
      if (planner_costmap_.data.empty()) { return; }
      cm = planner_costmap_;
      // Do not plan a detour through a missing live obstacle layer.
      if (live_grid_stamp_.isZero() || live_grid_stamp_ > now ||
          (now-live_grid_stamp_).toSec() > .5 || !cm.grid || live_grid_.data.empty()) return;
      cm.grid = std::make_shared<core::CostmapGrid>(*cm.grid);
      mergeLiveObstacles(cm, live_grid_, true);
    }
    if (cm.data.empty() || !cm.grid) { return; }

    const core::Path path_snapshot = current_core_path_;
    const core::Pose2D start_pose = toCorePose(current_pose_);
    const uint64_t seq = path_seq_;
    const size_t n = path_snapshot.points.size();

    // RPP tracks this path. Global nearest can jump to a later parallel row.
    if (tracking >= n) return;
    const std::vector<std::pair<double, double>> fp_samples =
      configured_footprint_.empty() ? std::vector<std::pair<double, double>>()
      : core::sampleFootprint(configured_footprint_,
                              std::max(0.02, footprint_sample_spacing_));

    size_t first = tracking;
    const int blocked_end = lastBlockedIndex(cm, path_snapshot, first,
                                             fp_samples, 6.0);
    if (blocked_end >= 0) {
      first = std::min(static_cast<size_t>(blocked_end + 1), n - 1);
    } else {
      double acc = 0.0;
      while (first + 1 < n && acc < 1.2) {
        acc += std::hypot(path_snapshot.points[first + 1].pose.x -
                            path_snapshot.points[first].pose.x,
                          path_snapshot.points[first + 1].pose.y -
                            path_snapshot.points[first].pose.y);
        ++first;
      }
    }

    avoid_planning_ = true;
    last_avoid_replan_ = now;
    ROS_INFO("[avoid] path blocked before idx %zu, searching A* rejoin from idx %zu",
             tracking, first);
    try {
      avoid_layout_ = built_layout_.load();
      avoid_plan_future_ = std::async(std::launch::async,
        [this, cm, start_pose, path_snapshot, fp_samples, first, seq]() {
          return planAvoidRejoin(cm, start_pose, path_snapshot, fp_samples, first, seq);
        });
    } catch (const std::exception & e) {
      avoid_planning_ = false;
      ROS_WARN("[avoid] failed to start replan thread: %s", e.what());
    }
  }

  // 控制环: 后台 A* 回来就应用; 路径换过/车已经走远就丢弃.
  void pollAvoidReplan()
  {
    if (!avoid_planning_ || !avoid_plan_future_.valid()) { return; }
    if (avoid_plan_future_.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready) {
      return;
    }
    AvoidPlanResult r;
    try {
      r = avoid_plan_future_.get();
    } catch (const std::exception & e) {
      avoid_planning_ = false;
      ROS_WARN("[avoid] replan exception: %s", e.what());
      return;
    } catch (...) {
      avoid_planning_ = false;
      ROS_WARN("[avoid] replan exception");
      return;
    }
    avoid_planning_ = false;
    if (!r.ok) {
      ROS_WARN_THROTTLE(2.0, "[avoid] A* 未找到可达重入点 (%zu 个候选)", r.tries);
      return;
    }
    if (avoid_layout_ != layout_revision_.load() || r.seq != path_seq_ || !task_active_ ||
        recovery_stage_ != RecoveryStage::NONE || is_paused_ ||
        action_task_.kind() != core::ActionKind::FOLLOW_PATH) {
      ROS_INFO("[avoid] 丢弃已过期的 A* 重入结果 (路径已更换)");
      return;
    }
    const core::Pose2D cp = toCorePose(current_pose_);
    if (std::hypot(cp.x - r.start_x, cp.y - r.start_y) > .20) {
      ROS_INFO("[avoid] 丢弃 A* 重入结果 (车已移动 %.2fm)",
               std::hypot(cp.x - r.start_x, cp.y - r.start_y));
      return;
    }
    if (r.stitched.points.size() < 2 || r.detour_pts < 2 ||
        r.detour_pts > r.stitched.points.size()) return;
    // Check the detour and its join again, not the distant unswept rows.
    core::Path prefix;
    const auto count = std::min(r.detour_pts + 1, r.stitched.points.size());
    prefix.points.assign(r.stitched.points.begin(), r.stitched.points.begin()+count);
    prefix.points.front().pose = cp;
    const auto live = buildStartClearedCostmap(cp, 0., false, /*require_live=*/true);
    if (!pathFootprintClear(prefix,nullptr,nullptr,&live)) {
      ROS_WARN_THROTTLE(1., "[avoid] rejected detour: swept footprint blocked");
      return;
    }
    r.stitched.points.front().pose = cp;
    const bool is_last = follow_segments_.empty() ||
      follow_segment_index_ + 1 >= follow_segments_.size();
    ROS_WARN("[avoid] RPP 无解 -> A* 绕行后重入 idx %zu (%.2f,%.2f), 绕行 %zu 点",
             r.rejoin, r.rejoin_x, r.rejoin_y, r.detour_pts);
    beginFollowPath(r.stitched, is_last, false, /*validated_detour=*/true);
  }

  void recordControlMs(double ms)
  {
    std::lock_guard<std::mutex> lk(timing_mu_);
    control_ms_window_.push_back(ms);
    while (control_ms_window_.size() > 500) control_ms_window_.pop_front();
  }
  struct ControlTickGuard
  {
    RosiwitNavigationRos1Node * node;
    std::chrono::steady_clock::time_point t0;
    explicit ControlTickGuard(RosiwitNavigationRos1Node * n)
    : node(n), t0(std::chrono::steady_clock::now()) {}
    ~ControlTickGuard()
    {
      const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
      node->recordControlMs(ms);
    }
  };

  bool terminalAdjustmentActive() const
  {
    return terminal_adjust_phase_ != TerminalAdjustPhase::OFF;
  }

  void resetTerminalAdjustment(bool reset_attempts)
  {
    terminal_adjust_phase_ = TerminalAdjustPhase::OFF;
    terminal_adjust_phase_since_ = ros::Time();
    // Terminal correction can take longer than final_rotate_timeout_. Do not
    // leave the previous final-yaw timer armed for the next rotation.
    final_rotate_since_ = ros::Time();
    best_rotate_error_ = 0.0;
    if (reset_attempts) { terminal_adjust_attempts_ = 0; }
  }

  bool beginTerminalAdjustment()
  {
    if (!task_active_ || action_task_.kind() != core::ActionKind::NAVIGATE ||
        goal_pose_.header.frame_id.empty()) {
      return false;
    }
    if (terminal_adjust_attempts_ >= 5) {
      ROS_WARN("[nav] terminal correction retry budget exhausted");
      return false;
    }
    const core::Pose2D p = toCorePose(current_pose_);
    const core::Pose2D g = toCorePose(goal_pose_);
    const double dist = p.distanceTo(g);
    if (!std::isfinite(dist) || dist > 0.45) {
      ROS_WARN("[nav] terminal correction target too far (%.2fm)", dist);
      return false;
    }
    ++terminal_adjust_attempts_;
    terminal_adjust_phase_ = TerminalAdjustPhase::SETTLE_START;
    terminal_adjust_phase_since_ = ros::Time::now();
    final_rotate_since_ = ros::Time();
    best_rotate_error_ = 0.0;
    ROS_INFO("[nav] final yaw aligned, %.2fm XY residual -> terminal correction attempt %d",
             dist, terminal_adjust_attempts_);
    return true;
  }

  bool armTerminalAdjustmentMove()
  {
    const core::Pose2D p = toCorePose(current_pose_);
    const core::Pose2D g = toCorePose(goal_pose_);
    const core::TerminalAdjustMotion plan = core::planTerminalAdjustMotion(p, g);
    if (!plan.valid) {
      return false;
    }
    terminal_adjust_origin_ = p;
    terminal_adjust_drive_start_ = p;
    terminal_adjust_final_yaw_ = core::terminalAdjustTargetYaw(
        !goal_pose_.header.frame_id.empty(),
        yawFromQuat(goal_pose_.pose.orientation), p.theta);
    terminal_adjust_motion_heading_ = plan.motion_heading;
    terminal_adjust_robot_heading_ = plan.robot_heading;
    terminal_adjust_drive_sign_ = plan.reverse ? -1 : 1;
    terminal_adjust_distance_ = plan.distance;
    terminal_adjust_phase_ = TerminalAdjustPhase::ROTATE_TO_TRAVEL;
    terminal_adjust_phase_since_ = ros::Time::now();
    ROS_INFO("[nav] terminal correction: %.2fm, %s heading %.1fdeg (turn %.1fdeg)",
             plan.distance, plan.reverse ? "reverse" : "forward",
             plan.robot_heading * 57.2957795, plan.turn_angle * 57.2957795);
    return true;
  }

  double terminalAdjustRotationCommand(double target, double current) const
  {
    const double err = normalizeAngle(target - current);
    if (std::fabs(err) < 0.015) { return 0.0; }
    const double dt = 1.0 / std::max(1.0, controller_frequency_);
    const double brake = core::angularBrakeLimit(
        std::fabs(err), max_accel_theta_, dt);
    const double mag = std::min({0.8, max_velocity_theta_,
                                 1.5 * std::fabs(err), brake});
    return std::copysign(std::max(0.0, mag), err);
  }

  void abortTerminalAdjustment(const char * why)
  {
    ROS_WARN("[nav] terminal correction failed: %s", why);
    resetTerminalAdjustment(/*reset_attempts=*/false);
    publishHardStop();
    if (task_active_) {
      failTask(movebase::RESULT_NO_PROGRESS, "FAILED_FINAL_ADJUST");
    } else {
      setGoalStatus("FAILED_FINAL_ADJUST");
      stopNavigation();
    }
  }

  void terminalAdjustmentStep()
  {
    const ros::Time now = ros::Time::now();
    const double elapsed = terminal_adjust_phase_since_.isZero()
      ? 0.0 : (now - terminal_adjust_phase_since_).toSec();
    const auto zero = geometry_msgs::Twist();
    const auto finish_tick = [&]() {
      recordActionTraveled();
      if (task_active_) {
        action_task_.noteMotion(toCorePose(current_pose_), ros::Time::now().toSec());
        publishActionOutputs();
      }
    };
    switch (terminal_adjust_phase_) {
      case TerminalAdjustPhase::OFF:
        return;

      case TerminalAdjustPhase::SETTLE_START: {
        if (elapsed < 0.35) {
          publishCommand(zero);
          finish_tick();
          return;
        }
        const core::Pose2D p = toCorePose(current_pose_);
        const core::Pose2D g = toCorePose(goal_pose_);
        const double goal_yaw = yawFromQuat(goal_pose_.pose.orientation);
        const double yaw_err = std::fabs(normalizeAngle(goal_yaw - p.theta));
        const double yaw_tol = core::terminalYawTolerance(
            goal_tolerance_yaw_, movebase_goal_yaw_tolerance_);
        if (p.distanceTo(g) <= goal_tolerance_xy_ &&
            yaw_err <= yaw_tol) {
          resetTerminalAdjustment(/*reset_attempts=*/false);
          publishCommand(zero);
          finish_tick();
          return;
        }
        if (!armTerminalAdjustmentMove()) {
          abortTerminalAdjustment("no correction geometry");
          return;
        }
        publishCommand(zero);
        finish_tick();
        return;
      }

      case TerminalAdjustPhase::ROTATE_TO_TRAVEL: {
        if (elapsed > 12.0) {
          abortTerminalAdjustment("rotate-to-travel timeout");
          return;
        }
        const double yaw = yawFromQuat(current_pose_.pose.orientation);
        geometry_msgs::Twist cmd;
        cmd.angular.z = terminalAdjustRotationCommand(
            terminal_adjust_robot_heading_, yaw);
        if (std::fabs(cmd.angular.z) < 1e-6) {
          publishCommand(zero);
          terminal_adjust_phase_ = TerminalAdjustPhase::SETTLE_TO_DRIVE;
          terminal_adjust_phase_since_ = now;
          finish_tick();
          return;
        }
        publishCommand(cmd);
        finish_tick();
        return;
      }

      case TerminalAdjustPhase::SETTLE_TO_DRIVE: {
        if (elapsed < 0.25) {
          publishCommand(zero);
          finish_tick();
          return;
        }
        const core::Pose2D p = toCorePose(current_pose_);
        const core::Pose2D g = toCorePose(goal_pose_);
        const double yaw = yawFromQuat(current_pose_.pose.orientation);
        const double motion = normalizeAngle(
            yaw + (terminal_adjust_drive_sign_ < 0 ? M_PI : 0.0));
        const double along = (g.x - terminal_adjust_origin_.x) * std::cos(motion) +
                             (g.y - terminal_adjust_origin_.y) * std::sin(motion);
        if (!std::isfinite(along) || along <= 0.002) {
          abortTerminalAdjustment("non-positive correction travel");
          return;
        }
        terminal_adjust_motion_heading_ = motion;
        terminal_adjust_distance_ = std::min(along, 0.45);
        terminal_adjust_drive_start_ = p;
        terminal_adjust_phase_ = TerminalAdjustPhase::DRIVE;
        terminal_adjust_phase_since_ = now;
        publishCommand(zero);
        finish_tick();
        return;
      }

      case TerminalAdjustPhase::DRIVE: {
        if (elapsed > 10.0) {
          abortTerminalAdjustment("straight correction timeout");
          return;
        }
        const core::Pose2D p = toCorePose(current_pose_);
        const double c = std::cos(terminal_adjust_motion_heading_);
        const double s = std::sin(terminal_adjust_motion_heading_);
        const double progress =
          (p.x - terminal_adjust_drive_start_.x) * c +
          (p.y - terminal_adjust_drive_start_.y) * s;
        const double remaining = terminal_adjust_distance_ - progress;
        if (remaining <= 0.004) {
          publishCommand(zero);
          terminal_adjust_phase_ = TerminalAdjustPhase::ROTATE_FINAL;
          terminal_adjust_phase_since_ = now;
          finish_tick();
          return;
        }
        geometry_msgs::Twist cmd;
        const double speed = std::min(
            0.10, std::max(0.025,
              0.8 * std::sqrt(2.0 * std::max(0.05, max_accel_x_) *
                              std::max(0.0, remaining))));
        cmd.linear.x = terminal_adjust_drive_sign_ * speed;
        publishCommand(cmd);
        finish_tick();
        return;
      }

      case TerminalAdjustPhase::ROTATE_FINAL: {
        if (elapsed > 12.0) {
          abortTerminalAdjustment("rotate-to-final-yaw timeout");
          return;
        }
        const double yaw = yawFromQuat(current_pose_.pose.orientation);
        geometry_msgs::Twist cmd;
        cmd.angular.z = terminalAdjustRotationCommand(
            terminal_adjust_final_yaw_, yaw);
        if (std::fabs(cmd.angular.z) < 1e-6) {
          publishCommand(zero);
          terminal_adjust_phase_ = TerminalAdjustPhase::SETTLE_FINAL;
          terminal_adjust_phase_since_ = now;
          finish_tick();
          return;
        }
        publishCommand(cmd);
        finish_tick();
        return;
      }

      case TerminalAdjustPhase::SETTLE_FINAL: {
        if (elapsed < 0.35) {
          publishCommand(zero);
          finish_tick();
          return;
        }
        const core::Pose2D p = toCorePose(current_pose_);
        const core::Pose2D g = toCorePose(goal_pose_);
        const double goal_yaw = yawFromQuat(goal_pose_.pose.orientation);
        const double yaw_err = std::fabs(normalizeAngle(goal_yaw - p.theta));
        const double yaw_tol = core::terminalYawTolerance(
            goal_tolerance_yaw_, movebase_goal_yaw_tolerance_);
        if (p.distanceTo(g) <= goal_tolerance_xy_ &&
            yaw_err <= yaw_tol) {
          ROS_INFO("[nav] terminal correction complete: residual %.3fm",
                   p.distanceTo(g));
          resetTerminalAdjustment(/*reset_attempts=*/false);
          goal_still_since_ = ros::Time();
          publishCommand(zero);
          finish_tick();
          return;
        }
        if (terminal_adjust_attempts_ < 5) {
          ++terminal_adjust_attempts_;
          if (armTerminalAdjustmentMove()) {
            publishCommand(zero);
            finish_tick();
            return;
          }
        }
        abortTerminalAdjustment("residual outside goal tolerance");
        return;
      }
    }
  }

  void controlLoop(const ros::TimerEvent &)
  {
    ControlTickGuard tick_guard(this);
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    beginControlTick();
    // 单线程 spinner: 代价地图/规划/存图与看门狗共用一条回调队列, 某次回调超时
    // 时看门狗也一起被饿死, 底盘会继续执行最后一条指令。这里在**恢复的第一拍**
    // 立刻补一条硬停, 把"被拖住的这段时间"造成的风险限制在一拍内。
    {
      const ros::Time t0 = ros::Time::now();
      if (!last_control_tick_.isZero()) {
        const double gap = (t0 - last_control_tick_).toSec();
        const double period = 1.0 / std::max(1.0, controller_frequency_);
        bool published_nonzero = false;
        {
          std::lock_guard<std::mutex> olk(output_mu_);
          published_nonzero = last_published_nonzero_;
        }
        if (gap > std::max(0.5, 3.0 * period) && published_nonzero) {
          ROS_WARN_THROTTLE(1.0,
            "[nav] control tick late by %.2fs (spinner blocked?); force zero", gap);
          publishHardStop();
          return;
        }
      }
      last_control_tick_ = t0;
    }
    if (pose_jump_pending_.exchange(false)) {
      onPoseJump(pending_jump_seq_.load(),
                 pending_jump_reason_.load() == 1 ? std::string("map_switched")
                                                 : std::string("relocalized"));
      return;
    }
    if (planning_active_ || async_plan_future_.valid()) pollPlanning();
    // 丢弃已完成但已过期的恢复规划结果 (resetRecovery 不销毁在途 future)
    if (recovery_stage_ == RecoveryStage::NONE && recovery_plan_future_.valid() &&
        recovery_plan_future_.wait_for(std::chrono::seconds(0)) ==
            std::future_status::ready) {
      try { (void)recovery_plan_future_.get(); } catch (...) {}
    }
    if (!is_navigating_ || is_paused_) { return; }
    if (require_localization_source_ && !teleopActive() &&
        (task_active_ || is_navigating_) &&
        localizationHealthState() == core::LocalizationHealth::HOLD) {
      publishHardStop();
      setGoalStatus("WAITING_LOC");
      return;
    }
    if (last_odom_stamp_.isZero() || last_odom_stamp_ > ros::Time::now() ||
        (ros::Time::now() - last_odom_stamp_).toSec() > odom_timeout_) {
      if (task_active_) {
        failTask(movebase::RESULT_PERCEPTION_TIMEOUT, "STOPPED_ODOM");
      } else {
        setGoalStatus("STOPPED_ODOM");
        stopNavigation();
      }
      return;
    }
    // An unresponsive chassis must not transition into spin/backoff recovery.
    // 对桩前怼到桩面后 0.05m/s 低速可能短暂压不出里程计速度, 等 dock 信号
    // 期间不能按"底盘无响应"中止任务; 对桩自身有 dock_timeout 兜底.
    if (!docking_active_ && motionBlocked()) {
      ROS_ERROR("[nav] no odometry response for %.2fs, aborting motion", motion_response_timeout_);
      publishHardStop();
      if (task_active_) failTask(movebase::RESULT_NO_PROGRESS, "FAILED_MOTION_BLOCKED");
      else { setGoalStatus("FAILED_MOTION_BLOCKED"); stopNavigation(); }
      return;
    }
    if (!updateCurrentPose()) {
      // 定位/TF 失效时必须主动发零, 不能保留上一条 cmd_vel.
      if (task_active_) {
        failTask(movebase::RESULT_POSE_ERROR, "FAILED_TF");
      } else {
        setGoalStatus("FAILED_TF");
        stopNavigation();
      }
      return;
    }
    // 恢复后真正沿任务前进超过 1m -> 归还一次连续脱困预算.
    if (task_active_ && recovery_stage_ == RecoveryStage::NONE &&
        recovery_attempts_ > 0 && recovery_progress_anchor_valid_ &&
        toCorePose(current_pose_).distanceTo(recovery_progress_anchor_) > 1.0) {
      ROS_INFO("[recovery] robot made >=1m progress after recovery, reset budget");
      recovery_attempts_ = 0;
      recovery_progress_anchor_valid_ = false;
    }

    // Do not advance path cursors, interpolate sweeps or trigger recovery
    // from apparent odometry progress while the localization gate is held.
    if (motion_gate_ == "apply" && !teleopActive() && !slamHealthLost() &&
        motionHealth() == core::LocalizationHealth::HOLD) {
      last_motion_stamp_ = ros::Time::now();
      last_translation_stamp_ = ros::Time::now();
      last_translation_pose_ = current_pose_.pose.position;
      safety_stop_since_ = ros::Time();
      if (coverage_active_) {
        coverage_last_progress_ = last_motion_stamp_;
        coverage_grid_.breakSweep();
        coverage_state_ = "WAIT_MOTION";
      }
      publishHardStop();
      setGoalStatus("WAITING_LOC");
      return;
    }
    updateMotionWatch(ros::Time::now());
    updateFollowProgress();    // 多段路径: 整条路径的进度索引/百分比
    pollAvoidReplan();         // 后台 A* 回来自动应用
    tryAvoidReplan();          // RPP 横向偏移无解 -> 全局 A* 找重入点
    publishLocalPathSlice();   // 每个控制周期都刷新局部路径切片
    // 定位丢失: /lio_odom 会继续发最后有效位姿, 冻结位姿继续走等于盲开.
    if (slamHealthLost()) {
      if (task_active_) {
        failTask(movebase::RESULT_POSE_ERROR, "FAILED_LOC_LOST");
      } else {
        setGoalStatus("FAILED_LOC_LOST");
        stopNavigation();
      }
      return;
    }

    // 注意 (2026-10-28 回退): 曾把 HEALTH_INIT 当成"不可行驶"在这里停车 + WAITING_LOC。
    // 实测同路线 3/3 全部 TIMEOUT:WAITING_LOC —— 因为 `last_slam_status_` 被**两个**
    // 回调写 (/slam/info 的 location_status 与 LocalizationState 的 health, 语义不同),
    // 运行中会出现 location_status=1 而 health=0(TRACKING) 的组合, 门控就把正常行驶
    // 永久停住。要收这个口子必须先统一状态来源, 不能只看一个数字。
    // 现状: INIT 仍按"可继续行驶"处理; 真正的丢失由 slamHealthLost() (status==2) 兜底。

    {
      std::string status;
      int result_code = movebase::RESULT_PERCEPTION_TIMEOUT;
      if (!sensorFailSafe(status, result_code)) {
        if (task_active_) {
          failTask(result_code, status);
        } else {
          setGoalStatus(status);
          stopNavigation();
        }
        return;
      }
    }

    if (recovery_stage_==RecoveryStage::NONE &&
        blocked_progress_.expired(toCorePose(current_pose_),steadyMs()*.001,blocked_timeout_)) {
      publishHardStop();
      if (task_active_) failTask(movebase::RESULT_NO_PROGRESS,"FAILED_BLOCKED_TIMEOUT");
      else { stopNavigation(); setGoalStatus("FAILED_BLOCKED_TIMEOUT"); }
      return;
    }

    if (constraint_.active()) {
      const auto now=ros::Time::now();
      const auto pose=toCorePose(current_pose_);
      const double elapsed=(now-process_pose_stamp_).toSec();
      const bool gap=!process_pose_stamp_.isZero() &&
        (constraint_->pending() || tools_.brushing || tools_.spraying) &&
        (elapsed<0 || pose.distanceTo(process_pose_)>max_velocity_x_*elapsed+.10 ||
         std::fabs(normalizeAngle(pose.theta-process_pose_.theta))>max_velocity_theta_*elapsed+.15);
      process_pose_=pose;
      process_pose_stamp_=now;
      if (gap) {
        publishHardStop();
        failTask(movebase::RESULT_NO_PROGRESS,"FAILED_KINEMATIC_POSE_GAP");
        return;
      }
      // A coincident pivot and the next sweep share a position. Nearest
      // station can already point to the new row while we're still rotating.
      const bool at_turn=cov_next_turn_<coverage_route_.size() &&
        pose.distanceTo(coverage_route_[cov_next_turn_])<.15;
      const bool work_allowed=!coverage_active_ || (!coverage_route_.empty() &&
        !cov_rot_engaged_ && !at_turn && now>=cov_rot_hold_until_ && now>=cov_backoff_until_);
      const int state=constraint_.update(pose,tools_,clean_received_,swing_stamp_,
                                        clean_timeout_,work_allowed);
      const bool stalled=!constraint_blocked_.isZero() &&
        (ros::Time::now()-constraint_blocked_).toSec()>2.;
      if (state<=0 || stalled) {
        publishHardStop();
        if (state<0 || stalled) {
          ROS_WARN("[constraint] stopped, reason=%s pending=%zu",constraint_->reason().c_str(),
                   constraint_->pending());
          failTask(movebase::RESULT_NO_PROGRESS,"FAILED_KINEMATIC_CONSTRAINT");
        }
        return;
      }
    }
    // ---- 安全等待态: 障碍仍在触发区内就保持硬停, 不跑控制器 ----
    if (safety_waiting_ && recovery_stage_ == RecoveryStage::NONE) {
      if (safetyWaitBlocked()) {
        publishHardStop();
        return;
      }
      safety_waiting_ = false;
      safety_stop_since_ = ros::Time();
      last_motion_stamp_ = ros::Time::now();
      last_translation_stamp_ = ros::Time::now();
      last_translation_pose_ = current_pose_.pose.position;
      if (task_active_) {
        action_task_.noteMotion(toCorePose(current_pose_), ros::Time::now().toSec());
      }
      ROS_INFO("[rosiwit_navigation_ros1] safety obstacle cleared, resuming task");
    }

    if (terminalAdjustmentActive()) {
      terminalAdjustmentStep();
      return;
    }

    // ---- 阻塞兜底: 安全层持续停住 / 有指令但底盘不动 -> 等待或恢复 ----
    const bool safety_stopped = safety_enabled_ && !last_cmd_input_zero_ &&
      (last_safety_scale_ <= 0.01 || last_safety_state_ == "CLEARANCE_STOP");
    if (recovery_stage_ == RecoveryStage::NONE && !coverage_active_ && !docking_active_) {
      const ros::Time now = ros::Time::now();
      if (safety_stopped) {
        if (safety_stop_since_.isZero()) {
          safety_stop_since_ = now;
        } else if ((now - safety_stop_since_).toSec() > safety_stop_timeout_) {
          // 定位质量差的时候保持停车等定位恢复 (与是否进入等待无关)。
          const bool loc_fresh = !last_slam_info_stamp_.isZero() &&
            (now - last_slam_info_stamp_).toSec() <= slam_info_timeout_;
          const bool loc_degraded = loc_fresh && last_slam_pipeline_mode_ == 1 &&
            (last_slam_status_ != 0 ||
             (last_slam_matching_ > 0.0 && last_slam_matching_ < slam_degrade_matching_));
          if (loc_degraded) {
            ROS_WARN_THROTTLE(2.0,
              "[nav] safety stop while localization degraded (matching=%.2f < %.2f): "
              "hold and wait for localization instead of recovery",
              last_slam_matching_, slam_degrade_matching_);
            publishCommand(geometry_msgs::Twist());
            setGoalStatus("WAITING_LOC");
            return;
          }
          // 安全停车超时先走倒车恢复 (直接反向逃逸，不先原地旋转)；
          // 若恢复预算用完/被禁用，则保持任务等待障碍清除，不再直接
          // FAILED_SAFETY_STOP 把任务打死。
          if (startRecovery(/*direct_reverse=*/true, /*allow_blind_reverse=*/true)) {
            safety_waiting_ = false;
            safety_stop_since_ = ros::Time();
            return;
          }
          beginSafetyWait();
          ROS_WARN("[rosiwit_navigation_ros1] safety stop %.1fs, holding until obstacle clears",
                   safety_stop_timeout_);
          publishHardStop();
          return;
        }
      } else {
        safety_stop_since_ = ros::Time();
      }
      const bool explicit_rotate = task_active_ && action_task_.rotating();
      if (!safety_stopped && !safety_waiting_ && !explicit_rotate &&
          !last_translation_stamp_.isZero() &&
          (now - last_translation_stamp_).toSec() > no_progress_timeout_) {
        last_motion_stamp_ = now;   // 防止重复触发
        last_translation_stamp_ = now;
        std::string diag = "n/a";
        if (controller_strategy_) {
          std::lock_guard<std::mutex> cl(controller_mu_);
          diag = controller_strategy_->getDiagnostics();
        }
        ROS_WARN("[rosiwit_navigation_ros1] no motion for %.1fs, start reverse recovery (%s)",
                 no_progress_timeout_, diag.c_str());
        if (startRecovery(/*direct_reverse=*/true, /*allow_blind_reverse=*/true)) { return; }
        // 恢复预算用完后先保持等待, 避免每拍继续输出控制器原地转圈指令;
        // 若没有可等待的安全区 (例如纯卡死), 下一拍复核为已清除后继续尝试.
        beginSafetyWait();
        publishHardStop();
        return;
      }
    }

    if (coverage_active_) {
      coverageControlStep();
      return;
    }

    if (recovery_stage_ != RecoveryStage::NONE) {
      recoveryControlStep();
      return;
    }

    if (docking_active_) {
      dockingControlStep();
      return;
    }

    // ---- movebase action: 状态/进度/到位/卡死全部交给算法层 ----
    if (task_active_) {
      // 安全停车是暂停而不是任务失败: 保持任务看门狗的进度锚点，
      // 否则等待障碍期间会被判 FAILED_STUCK。
      if (safety_stopped) {
        action_task_.noteMotion(toCorePose(current_pose_), ros::Time::now().toSec());
      }
      // 到点判定只依赖当前位姿/路径终点; 以前加了 !planning_active_ 门控,
      // Hybrid A* 单次规划可达数秒, 期间到点也不停 -> 冲过目标点.
      const bool xy_reached = !current_path_.poses.empty() && isGoalReached();
      const bool navigate = action_task_.kind() == core::ActionKind::NAVIGATE;
      // A snapped endpoint may be reachable while the requested goal is not.
      // Accept the substitute only when its error from the requested goal is
      // within the planner's snap tolerance; otherwise keep the strict guard.
      if (navigate && xy_reached && goal_snapped_) {
        const double goal_err = toCorePose(current_pose_).distanceTo(toCorePose(goal_pose_));
        if (!core::snappedGoalErrorAcceptable(true, goal_err, goal_tolerance_xy_,
                                              planner_goal_tolerance_)) {
          ROS_WARN("[nav] reached snapped endpoint outside requested XY tolerance (%.2fm)",
                   goal_err);
          failTask(movebase::RESULT_PLAN_FAILED, "FAILED_GOAL_TOLERANCE");
          return;
        }
        ROS_INFO_THROTTLE(1.0,
          "[nav] reached snapped endpoint %.2fm from requested goal (within %.2fm); accepting arrival",
          goal_err, goal_tolerance_xy_ + planner_goal_tolerance_);
      }
      // Require low measured velocity on distinct odometry samples before
      // handing the base to the next action, including after a final pivot.
      bool stopped = true;
      if (navigate) {
        if (!xy_reached || !(std::fabs(current_velocity_.linear.x) <= .025 &&
                             std::fabs(current_velocity_.angular.z) <= .05)) {
          goal_still_since_ = ros::Time();
        } else if (goal_still_since_.isZero() || last_odom_stamp_ < goal_still_since_) {
          goal_still_since_ = last_odom_stamp_;
        }
        stopped = !goal_still_since_.isZero() &&
          (last_odom_stamp_-goal_still_since_).toSec() >= .10;
      }
      const double controller_progress =
        controller_strategy_ ? controller_strategy_->getProgress() : 0.0;
      const bool was_final_rotating = navigate && action_task_.rotating();
      const core::ActionTaskStatus task_status = action_task_.update(
        toCorePose(current_pose_), ros::Time::now().toSec(),
        xy_reached, controller_progress, stopped);
      if (was_final_rotating && navigate && !action_task_.rotating() &&
          !xy_reached && task_status == core::ActionTaskStatus::RUNNING) {
        if (beginTerminalAdjustment()) {
          publishHardStop();
          return;
        }
      }
      if (navigate && xy_reached && !stopped && !action_task_.rotating() &&
          task_status == core::ActionTaskStatus::RUNNING) {
        publishCommand(geometry_msgs::Twist());
        publishActionOutputs();
        return;
      }

      if (task_status == core::ActionTaskStatus::SUCCEEDED) {
        // 多段路径: 这一段完成但后面还有段 -> 连接/续跟, 先不要结束 action.
        if (action_task_.kind() == core::ActionKind::FOLLOW_PATH &&
            startNextFollowSegment()) {
          return;
        }
        // 打印末端航向与目标航向, 以后"到点朝向不对"能直接从日志看出来。
        const double cur_yaw = yawFromQuat(current_pose_.pose.orientation);
        const double goal_yaw = yawFromQuat(goal_pose_.pose.orientation);
        ROS_INFO("[rosiwit_navigation_ros1] goal reached: pos=(%.2f,%.2f) yaw=%.1fdeg "
                 "goal_yaw=%.1fdeg err=%.1fdeg",
                 current_pose_.pose.position.x, current_pose_.pose.position.y,
                 cur_yaw * 57.2957795, goal_yaw * 57.2957795,
                 normalizeAngle(goal_yaw - cur_yaw) * 57.2957795);
        finishTask(movebase::RESULT_SUCCESS);
        return;
      }
      if (task_status == core::ActionTaskStatus::FAILED_STUCK) {
        if (startRecovery(/*direct_reverse=*/true, /*allow_blind_reverse=*/true)) {
          ROS_WARN("[movebase_iface] 判定卡死, 直接倒车恢复");
          return;
        }
        ROS_WARN("[movebase_iface] 超过 %.0f 秒没有进展且恢复预算用完，等待障碍清除",
                 movebase_stuck_timeout_);
        beginSafetyWait();
        action_task_.noteMotion(toCorePose(current_pose_), ros::Time::now().toSec());
        publishHardStop();
        return;
      }
      // 原地旋转 (navi_cmd=6 / 单点末端对齐) 与倒车 (navi_cmd=7):
      // 速度 primitive 由算法层给出, 这里只做安全过滤与发布.
      if (action_task_.rotating()) {
        // 末端原地对齐限时: 位置已到, 但窄处旋转被安全层每拍 STOP 时不能死等.
        const ros::Time now = ros::Time::now();
        const double error = std::fabs(normalizeAngle(
          action_task_.rotationTarget()-yawFromQuat(current_pose_.pose.orientation)));
        if (final_rotate_since_.isZero() || error+.03 < best_rotate_error_) {
          final_rotate_since_ = now;
          best_rotate_error_ = error;
        }
        if (action_task_.kind() != core::ActionKind::ROTATE && final_rotate_timeout_ > 0 &&
            (now-final_rotate_since_).toSec() > final_rotate_timeout_) {
          const double goal_err =
            toCorePose(current_pose_).distanceTo(toCorePose(goal_pose_));
          if (navigate && goal_snapped_ &&
              core::snappedGoalErrorAcceptable(true, goal_err, goal_tolerance_xy_,
                                                planner_goal_tolerance_)) {
            ROS_WARN("[nav] unreachable snapped goal: final yaw stalled (%.1fdeg), "
                     "pose error %.2fm within %.2fm; accepting arrival",
                     error * 57.2957795, goal_err,
                     goal_tolerance_xy_ + planner_goal_tolerance_);
            finishTask(movebase::RESULT_SUCCESS);
            return;
          }
          if (!safety_stopped) {
            ROS_WARN("[nav] final yaw stalled, remaining error %.3f rad",error);
            failTask(movebase::RESULT_NO_PROGRESS,"FAILED_FINAL_YAW");
            return;
          }
        }
        publishRotationStep();
        return;
      }
      final_rotate_since_ = ros::Time();
      if (action_task_.backing()) {
        publishBackOffStep();
        return;
      }
    } else if (isGoalReached()) {
      ROS_INFO("[rosiwit_navigation_ros1] goal reached");
      setGoalStatus("SUCCEEDED");
      stopNavigation();
      return;
    }

    if (m_need_initial_rotate_) {
      geometry_msgs::Twist rot_cmd;
      const double current_yaw = yawFromQuat(current_pose_.pose.orientation);
      const double angle_error = normalizeAngle(m_initial_rotate_target_ - current_yaw);
      // 对准精度: 起步航向残差会原封不动变成"规划起点的航向", 于是整条路径
      // 从起点就斜着 (实测残差 3.2° -> 路径斜 3.2° -> 沿路径直行 1.2m 漂 8cm ->
      // 门前斜置 3~5°)。0.08rad(4.6°) 太松, 收到 0.02rad(1.1°)。
      if (std::abs(angle_error) < 0.01) {
        m_need_initial_rotate_ = false;
        // 转完必须按新朝向重规划: 否则路径还是"从旧朝向起步"的弧线, 控制器
        // 逼近这段弧时会再次把车甩出 0.2m (等于白转)。
        ROS_INFO("[rosiwit_navigation_ros1] initial rotate done -> replan from new heading");
        startPlanning(goal_pose_, /*allow_initial_rotate=*/false, /*restart=*/true);
        return;
      } else {
        rot_cmd.angular.z = std::max(-0.8, std::min(0.8, 1.5 * angle_error));
        publishCommand(rot_cmd);
        recordActionTraveled();
        if (task_active_) { publishActionOutputs(); }
        return;
      }
    }

    geometry_msgs::Twist cmd;
    const bool pivot = !(controller_strategy_ && controller_strategy_->supportsInPlaceRotation()) &&
      rotation_tracker_.step(current_core_path_, toCorePose(current_pose_),
        movebase_rotate_tolerance_, max_velocity_theta_, max_accel_theta_, cmd.angular.z,
        current_velocity_.angular.z);
    if (!pivot) {
      cmd = computeVelocityCommand();
      if (sample_waiting_) { publishHardStop(false); return; }
      if (controller_strategy_ && controller_strategy_->hardStopRequested()) {
        publishHardStop();
        return;
      }
    }
    if (!pivot) guidePassage(cmd);
    publishCommand(cmd, true);
    recordActionTraveled();
    if (task_active_) { publishActionOutputs(); }
  }

  bool updateCurrentPose()
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    try {
      const geometry_msgs::TransformStamped tf = tf_buffer_.lookupTransform(
        global_frame_, robot_frame_, ros::Time(0), ros::Duration(0.1));
      current_pose_.header.stamp = tf.header.stamp;
      current_pose_.header.frame_id = global_frame_;
      double px = tf.transform.translation.x;
      double py = tf.transform.translation.y;
      double pyaw = yawFromQuat(tf.transform.rotation);
      if (pose_ekf_enabled_) {
        const double t = (tf.header.stamp.isZero() ? ros::Time::now() : tf.header.stamp).toSec();
        const core::Pose2D raw{px, py, pyaw};
        geometry_msgs::Twist last_cmd_copy;
        {
          std::lock_guard<std::mutex> olk(output_mu_);
          last_cmd_copy = last_published_cmd_;
        }
        const core::VelocityCommand cmd = toCoreVelocity(last_cmd_copy);
        const double dt = t - last_ekf_t_;
        if (!pose_ekf_.initialized() || last_ekf_t_ < 0 || dt < 0 || dt >= .5) {
          pose_ekf_.reset(raw, t, cmd);
        } else if (dt > 1e-6) {
          // Repeated control ticks on a single TF observation carry no new evidence.
          pose_ekf_.predict(cmd, dt);
          pose_ekf_.update(raw, t);
        }
        last_ekf_t_ = t;
        const core::Pose2D f = pose_ekf_.pose();
        px = f.x;
        py = f.y;
        pyaw = f.theta;
      }
      current_pose_.pose.position.x = px;
      current_pose_.pose.position.y = py;
      current_pose_.pose.position.z = tf.transform.translation.z;
      current_pose_.pose.orientation = quatFromYaw(pyaw);
      recordPoseSample(ros::Time::now());
      return true;
    } catch (tf2::TransformException & ex) {
      ROS_WARN_THROTTLE(2.0, "[rosiwit_navigation_ros1] tf error: %s", ex.what());
      return false;
    }
  }

  bool isGoalReached()
  {
    // 到点判定必须看**目标点**, 不能只看路径终点: 首版规划被轮廓检查截断时,
    // 路径终点只是"清白前段"的末端 —— 用控制器(按 path_.back())判到会谎报
    // SUCCEEDED (2026-11-01 仿真: 截断到 3.5m, xy_err 2.4m 仍报成功)。
    // 只对 NAVIGATE 生效: FOLLOW_PATH 不设置 goal_pose_, 拿旧目标判会永远
    // "没到" -> 60s 后 FAILED_STUCK (2026-11-01 评审 finding 2)。
    const bool navigate_task =
      !task_active_ || action_task_.kind() == core::ActionKind::NAVIGATE;
    const auto & check_goal = has_effective_goal_ ? effective_goal_pose_ : goal_pose_;
    if (navigate_task && !check_goal.header.frame_id.empty()) {
      const double dx = check_goal.pose.position.x - current_pose_.pose.position.x;
      const double dy = check_goal.pose.position.y - current_pose_.pose.position.y;
      if (std::hypot(dx, dy) > std::max(0.02, goal_tolerance_xy_)) { return false; }
    }
    if (controller_strategy_) {
      return controller_strategy_->isGoalReached(toCorePose(current_pose_));
    }
    const double dx = check_goal.pose.position.x - current_pose_.pose.position.x;
    const double dy = check_goal.pose.position.y - current_pose_.pose.position.y;
    const double distance = std::sqrt(dx * dx + dy * dy);
    const double angle_diff = std::abs(normalizeAngle(
      yawFromQuat(check_goal.pose.orientation) - yawFromQuat(current_pose_.pose.orientation)));
    return distance < goal_tolerance_xy_ && angle_diff < goal_tolerance_yaw_;
  }

  // 近障碍限速: 用最新 2D 激光 (map 系) 在**行进走廊**里找最近点, 按
  // v <= sqrt(2 * a * (d_clear)) 压线速度。d_clear = 最近距离 - 车头偏移 - 停车余量。
  // 只压线速度, 不改 angular: 让控制器保持自己的转向, 避免 (v,w) 曲率失真。
  geometry_msgs::Twist applyClearanceSpeedLimit(const geometry_msgs::Twist & cmd)
  {
    if (!clearance_speed_limit_ || std::fabs(cmd.linear.x) < 1e-3) return cmd;
    if (current_pose_.header.frame_id.empty()) return cmd;

    const auto & pts = tick_safety_override_.empty() ? tick_scan_ : tick_safety_override_;
    if (pts.empty()) return cmd;
    const double yaw = yawFromQuat(current_pose_.pose.orientation);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    const double px = current_pose_.pose.position.x;
    const double py = current_pose_.pose.position.y;
    // 车体包围盒 (base_link): 用实际 footprint, 避免只按"走廊中轴"漏掉
    // 前角/侧面的障碍 (实测前右角 0.45m 处有障碍, 旧逻辑 |lat|<=0.42 把它漏了).
    double x_min = -0.30, x_max = 0.65, y_min = -0.35, y_max = 0.35;
    if (!configured_footprint_.empty()) {
      x_min = 1e9; x_max = -1e9; y_min = 1e9; y_max = -1e9;
      for (const auto & v : configured_footprint_) {
        x_min = std::min(x_min, v.first);
        x_max = std::max(x_max, v.first);
        y_min = std::min(y_min, v.second);
        y_max = std::max(y_max, v.second);
      }
    }
    const bool forward = cmd.linear.x >= 0.0;
    // 只把"行进走廊"里的点当作制动目标: 侧向平行的墙不该压前进速度.
    // 实车 2026-11-03 22:20: 车在 1.52m 走廊里贴左墙 0.18m, 旧逻辑把这条
    // 平行墙算成 clearance=0.00, 每拍 v->0, 车再也走不动 (卡死 6 分钟).
    const double tube_lo = y_min - clearance_side_buffer_;
    const double tube_hi = y_max + clearance_side_buffer_;
    double dmin = 1e9;
    double best_bx = 0.0, best_by = 0.0;
    for (const auto & p : pts) {
      const double dx = p.x - px;
      const double dy = p.y - py;
      const double bx = dx * cy + dy * sy;      // base_link x
      const double by = -dx * sy + dy * cy;     // base_link y
      if (forward ? (bx < 0.0) : (bx > 0.0)) continue;   // 车后/车前的点不影响本方向
      if (by < tube_lo || by > tube_hi) continue;        // 侧向平行墙: 不制动
      // 点到车体矩形的距离 (在矩形内为 0)
      const double ox = forward ? std::max(0.0, bx - x_max)
                                : std::max(0.0, x_min - bx);
      // 只用纵向距离: 刹车是给"前方还有多少路"用的. 侧向余量 (by 落在车宽
      // 之外那点) 不该压速度 -- 实车 22:41 在走廊里被 b(0.66,0.39) 这种
      // "车头侧前方 2cm、侧向 5cm" 的点把 v 压成 0, 卡了 100s.
      const double d = ox;
      // 落在车体轮廓内的点 (自身回波/上一帧残点) 不参与限速: 它给出 d=0
      // 会把速度永久压成 0 (实车 22:20 v 恒为 0); 真正接触由安全层负责.
      if (d <= 1e-6) continue;
      if (d < dmin) { dmin = d; best_bx = bx; best_by = by; }
    }
    if (dmin > 2.9) return cmd;

    const double clear = std::max(0.0, dmin - clearance_stop_margin_);
    double v_cap = std::min(max_velocity_x_,
      std::sqrt(std::max(0.0, 2.0 * clearance_brake_decel_ * clear)));
    // 别把车钉死在窄处: 还有 5cm 以上余量就以 0.06m/s 爬, 更近才真正为 0.
    if (clear > 0.05) v_cap = std::max(0.06, v_cap);
    else v_cap = 0.0;
    geometry_msgs::Twist out = cmd;
    if (cmd.linear.x > 0.0) out.linear.x = std::min(cmd.linear.x, v_cap);
    else out.linear.x = std::max(cmd.linear.x, -v_cap);
    if (std::fabs(out.linear.x - cmd.linear.x) > 0.02) {
      ROS_WARN_THROTTLE(1.0, "[speed] clearance=%.2fm b(%.2f,%.2f) -> v %.2f->%.2f",
                        clear, best_bx, best_by, cmd.linear.x, out.linear.x);
    }
    return out;
  }

  geometry_msgs::Twist computeVelocityCommand()
  {
    if (controller_strategy_) {
      const auto core_pose = toCorePose(current_pose_);
      // MPPI 的采样起点必须是"上一拍实际下发"的速度 (安全层/限速之后): 被压停
      // 后它是 0, 采样才从静止出发. 里程计滞后/被外层限速时, 拿里程计或"控制器
      // 自己上一拍的输出"当状态都会让推演和现实脱节 (现场: 车停在障碍前,
      // MPPI 却按 0.8m/s 推演, 全部样本撞上, 输出每拍在左右之间随机跳).
      // 其它控制器保持用里程计 (RPP 已按里程计调好, 不动).
      const bool feed_cmd = controller_strategy_->usesCommandedVelocity();
      geometry_msgs::Twist last_cmd_copy;
      {
        std::lock_guard<std::mutex> olk(output_mu_);
        last_cmd_copy = last_published_cmd_;
      }
      const auto core_vel = toCoreVelocity(feed_cmd ? last_cmd_copy : current_velocity_);
      std::lock_guard<std::mutex> cl(controller_mu_);
      // 安全层上一拍给的减速比例 -> 控制器速度上限 (它据此重算 omega)
      // action_speed_ = app 请求的速度 (navi_cmd=1 是 0.8, 沿路径是默认值),
      // 不能每拍都被全局上限覆盖, 否则 app 的速度档位无效.
      const double base_limit = action_speed_ > 0.01
          ? std::min(action_speed_, max_velocity_x_) : max_velocity_x_;
      controller_strategy_->setVelocityLimit(
        std::max(0.05, base_limit * safety_speed_scale_), max_velocity_theta_);
      // TEB: 动态障碍注入放在控制线程 (tracker 数据先加锁拷贝, 避免和
      // costmap worker 并发写控制器状态).
      if (auto * teb = dynamic_cast<controllers::TebLocalController *>(
            controller_strategy_.get())) {
        std::vector<core::TrackedObstacle> tracked_now;
        {
          std::lock_guard<std::mutex> dk(data_mu_);
          tracked_now = tracker_.tracked();
        }
        teb->setTrackedObstacles(core::ObstaclePredictor::fromTracked(tracked_now));
      }
      const auto cmd = trackCommand(*controller_strategy_,core_pose,core_vel);
      if (controller_strategy_->hardStopRequested()) return geometry_msgs::Twist();
      return toRosTwist(cmd);
    }

    geometry_msgs::Twist cmd_vel;
    const double dx = goal_pose_.pose.position.x - current_pose_.pose.position.x;
    const double dy = goal_pose_.pose.position.y - current_pose_.pose.position.y;
    const double distance = std::sqrt(dx * dx + dy * dy);
    const double target_angle = std::atan2(dy, dx);
    const double angle_diff = normalizeAngle(target_angle - yawFromQuat(current_pose_.pose.orientation));
    if (std::abs(angle_diff) < M_PI / 4.0) {
      cmd_vel.linear.x = std::min(distance / 1.0, 1.0) * max_velocity_x_;
    }
    cmd_vel.angular.z = 2.0 * angle_diff;
    cmd_vel.linear.x = std::max(min_velocity_x_, std::min(max_velocity_x_, cmd_vel.linear.x));
    cmd_vel.angular.z = std::max(-max_velocity_theta_, std::min(max_velocity_theta_, cmd_vel.angular.z));
    return cmd_vel;
  }

  geometry_msgs::Twist applySpeedLimit(const geometry_msgs::Twist & cmd)
  {
    if (speed_limit_layer_.size() == 0) { return cmd; }
    const double limit = speed_limit_layer_.maxLinearAt(
      current_pose_.pose.position.x, current_pose_.pose.position.y, max_velocity_x_);
    if (limit >= max_velocity_x_ - 1e-6) { return cmd; }
    geometry_msgs::Twist out = cmd;
    out.linear.x = std::max(-limit, std::min(limit, out.linear.x));
    return out;
  }

  geometry_msgs::Twist applySafety(const geometry_msgs::Twist & cmd_in,
                                    bool allow_hold_bypass = false,
                                    bool ignore_docking_charger = false)
  {
    geometry_msgs::Twist cmd = cmd_in;
    auto zero_with_state = [&](const char * state) {
      last_safety_state_ = state;
      last_safety_scale_ = 0.0;
      last_safety_hard_stop_ = true;
      return geometry_msgs::Twist();
    };
    if (!std::isfinite(cmd.linear.x) || !std::isfinite(cmd.linear.y) ||
        !std::isfinite(cmd.angular.z)) {
      return zero_with_state("INVALID");
    }
    if (current_pose_.header.frame_id != global_frame_) {
      return zero_with_state("NO_POSE");
    }
    const core::LocalizationHealth loc = localizationHealthState();
    if (loc == core::LocalizationHealth::HOLD) {
      if (allow_hold_bypass && localization_teleop_bypass_) { /* teleop may move */ }
      else { return zero_with_state("LOC_HOLD"); }
    }
    if (loc == core::LocalizationHealth::LOST) {
      return zero_with_state("LOC_LOST");
    }
    if (!allow_hold_bypass && motion_gate_ == "apply" &&
        motionHealth() == core::LocalizationHealth::HOLD)
      return zero_with_state("SLAM_MOTION");
    if (loc == core::LocalizationHealth::LIMITED) {
      const double s = slamHealthScale();
      cmd.linear.x *= s;
      cmd.angular.z *= s;
    }
    if (!safety_enabled_) { last_safety_hard_stop_ = false; return cmd; }
    if (std::fabs(cmd.linear.x) < 1e-4 && std::fabs(cmd.angular.z) < 1e-4) {
      last_safety_state_ = "PASS";
      last_safety_scale_ = 1.0;
      last_safety_hard_stop_ = false;
      return cmd;
    }
    const ros::Time now = ros::Time::now();
    const auto & scan_snapshot = tick_safety_override_.empty() ? tick_scan_ : tick_safety_override_;
    const uint64_t scan_obs_seq = tick_scan_seq_;
    if (safety_fail_safe_on_timeout_ && (tick_scan_stamp_.isZero() ||
        tick_scan_stamp_ > now || (now-tick_scan_stamp_).toSec() > safety_source_timeout_))
      return zero_with_state("STALE");
    // Scan points are already in the map frame.  Transform them with the
    // decision-time pose so robot motion between acquisition and command is
    // compensated instead of leaving them in the scan-time base frame.
    const double px = current_pose_.pose.position.x;
    const double py = current_pose_.pose.position.y;
    const double pyaw = yawFromQuat(current_pose_.pose.orientation);
    const double yaw = pyaw;
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    // Use the exact target validated on this tick. The scan callback may
    // already be seeing a different reflector by the time safety runs.
    const auto & dock_charger = docking_controller_.target();
    const bool dock_charger_valid = ignore_docking_charger && dock_charger.valid &&
      tick_charger_.valid && tick_scan_stamp_ <= now &&
      (now-tick_scan_stamp_).toSec() <= dock_charger_timeout_;
    std::vector<std::pair<double, double>> points;
    points.reserve(scan_snapshot.size());
    for (const auto & p : scan_snapshot) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
      if (dock_charger_valid &&
          std::hypot(p.x - dock_charger.x, p.y - dock_charger.y) <= 0.35) {
        continue;  // 对桩前怼: 只忽略充电桩本体反光点, 其余障碍照常检查.
      }
      const double dx = p.x - px;
      const double dy = p.y - py;
      const double bx = cy * dx + sy * dy;
      const double by = -sy * dx + cy * dy;
      if (bx * bx + by * by < safety_self_filter_radius_ * safety_self_filter_radius_) continue;
      points.emplace_back(bx, by);
    }

    const core::SafetyResult result = safety_monitor_.filterWithObservation(
      toCoreVelocity(cmd), points, scan_obs_seq);
    last_safety_state_ = result.state;
    last_safety_scale_ = result.scale;
    last_safety_hard_stop_ = (result.scale <= 0.0);

    if (result.scale <= 0.0) {
      const auto & zone = safety_monitor_.lastStopPolygon();
      std::ostringstream os;
      int n = 0;
      for (const auto & pt : points) {
        if (core::pointInPolygon(pt.first, pt.second, zone)) {
          os << " b(" << pt.first << "," << pt.second << ")";
          if (++n >= 3) break;
        }
      }
      ROS_WARN_THROTTLE(1.0,
        "[safety] STOP hits%s pose=(%.2f,%.2f,%.1fdeg) pts=%d/%zu kind=%s "
        "dynamic=%d zone=[%.2f..%.2f]x[%.2f..%.2f]",
        os.str().c_str(), current_pose_.pose.position.x, current_pose_.pose.position.y,
        yaw * 180.0 / M_PI, safety_monitor_.lastStopCount(), points.size(),
        safety_monitor_.lastGeometryKind().c_str(),
        static_cast<int>(safety_monitor_.lastStopIsDynamic()),
        zone.empty() ? 0.0 : zone[0].first, zone.empty() ? 0.0 : zone[1].first,
        zone.empty() ? 0.0 : zone[0].second, zone.empty() ? 0.0 : zone[2].second);
      return geometry_msgs::Twist();
    }

    core::VelocityCommand out = result.command;
    if (result.scale < 0.999) {
      safety_speed_scale_ = std::max(0.05, std::min(1.0, result.scale));
    } else {
      safety_speed_scale_ = 1.0;
    }
    return toRosTwist(out);
  }

  // 安全停车/恢复预算耗尽后进入真正的等待态: 记住触发 STOP 的安全区,
  // 每拍直接用最新 scan 复核障碍是否仍在区内. 旧实现只设 safety_waiting_ 标志,
  // 下一拍 publishHardStop 把最后输入变成 0 -> applySafety 直接 PASS ->
  // safety_stopped 变 false -> 误清标志并继续跑控制器, 形成"停一下又原地
  // 转圈/蹭动"的循环.
  void beginSafetyWait()
  {
    blocked_progress_.begin(toCorePose(current_pose_), steadyMs()*.001);
    safety_waiting_ = true;
    safety_wait_poly_ = safety_monitor_.lastStopPolygon();
    safety_wait_kind_ = safety_monitor_.lastGeometryKind();
    safety_wait_clear_frames_ = 0;
    safety_wait_observation_ = tick_scan_seq_;
  }

  bool safetyWaitBlocked()
  {
    if (!safety_enabled_) { return false; }
    snapshotScan();
    const auto & pts = tick_safety_override_.empty() ? tick_scan_ : tick_safety_override_;
    const ros::Time now = ros::Time::now();
    if (pts.empty() || tick_scan_stamp_.isZero() || tick_scan_stamp_ > now ||
        (now - tick_scan_stamp_).toSec() > safety_source_timeout_) {
      safety_wait_clear_frames_ = 0;
      safety_wait_observation_ = tick_scan_seq_;
      return true;
    }
    const core::SafetyMonitorConfig & cfg = safety_monitor_.config();
    const double px = current_pose_.pose.position.x;
    const double py = current_pose_.pose.position.y;
    const double yaw = yawFromQuat(current_pose_.pose.orientation);
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const bool use_circle = safety_wait_kind_ == "rotation_sweep" &&
      cfg.stop_radius_rotation > 0.0;
    if (!use_circle && safety_wait_poly_.empty()) { return false; }
    const double r2 = use_circle ? cfg.stop_radius_rotation * cfg.stop_radius_rotation : 0.0;
    int hits = 0;
    for (const auto & p : pts) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) { continue; }
      const double dx = p.x - px;
      const double dy = p.y - py;
      const double bx = cy * dx + sy * dy;
      const double by = -sy * dx + cy * dy;
      if (bx * bx + by * by < safety_self_filter_radius_ * safety_self_filter_radius_) { continue; }
      if (!body_polygon_.empty() && core::pointInPolygon(bx, by, body_polygon_)) { continue; }
      if (use_circle) {
        if (bx * bx + by * by <= r2) { ++hits; }
      } else if (core::pointInPolygon(bx, by, safety_wait_poly_)) {
        ++hits;
      }
    }
    if (hits > cfg.stop_max_points) {
      safety_wait_clear_frames_ = 0;
      safety_wait_observation_ = tick_scan_seq_;
      return true;
    }
    if (tick_scan_seq_ == safety_wait_observation_) return true;
    safety_wait_observation_ = tick_scan_seq_;
    const int need = std::max(1, cfg.stop_release_frames);
    if (++safety_wait_clear_frames_ < need) { return true; }
    return false;
  }

  void stopNavigation()
  {
    std::lock_guard<std::recursive_mutex> state_lk(state_mu_);
    // Stop before logging or writing the metrics file. Both may block.
    publishHardStop();
    ROS_WARN("[plan-dbg] stopNavigation active=%d task=%d nav=%d pending='%s'",
             static_cast<int>(planning_active_), static_cast<int>(task_active_),
             static_cast<int>(is_navigating_), pending_goal_.header.frame_id.c_str());
    resetRecovery();
    // 安全层滞回状态 (stop_active_/slow_active_) 不能跨任务残留:
    // 上一次停车/切图时的 STOP 会让新目标前几拍继续零速, 表现为"起步一顿"。
    safety_monitor_.reset();
    docking_active_ = false;
    docking_controller_.reset();
    is_navigating_ = false;
    is_paused_ = false;
    if (motion_metrics_enabled_ && motion_metrics_.summary().samples > 0) {
      ROS_INFO("[metrics] %s", motion_metrics_.toJsonSummary().c_str());
      if (!motion_metrics_csv_.empty()) {
        if (!motion_metrics_.writeCsv(motion_metrics_csv_)) {
          ROS_WARN("[metrics] cannot write %s", motion_metrics_csv_.c_str());
        }
      }
    }
    motion_metrics_.reset();
    {
      std::lock_guard<std::mutex> fl(cbf_filter_mu_);
      cbf_filter_.reset();
    }
    current_core_path_.points.clear();
    last_motion_stamp_ = ros::Time();
    last_translation_stamp_ = ros::Time();
    recovery_progress_anchor_valid_ = false;
    safety_stop_since_ = ros::Time();
    safety_waiting_ = false;
    blocked_progress_ = {};
    safety_wait_poly_.clear();
    safety_wait_kind_.clear();
    safety_wait_clear_frames_ = 0;
    // 取消/结束导航时必须同时作废在途的异步规划, 否则 pollPlanning 会把这个
    // 结果 applyPlanningResult() 回来, 让已经停止的任务重新跑起来.
    // ⚠ 2026-10-28: 只作废 generation 不够 —— pollPlanning 在"generation 不匹配"分支里
    // 看到 pending_goal_ 非空还会 launchPlan() 重启它, 于是 /nav_stop 之后车照样开到
    // 被取消的目标。必须同时清掉"待执行目标"。
    pending_goal_ = geometry_msgs::PoseStamped();
    pending_has_start_override_ = false;
    has_effective_goal_ = false;
    effective_goal_pose_ = geometry_msgs::PoseStamped();
    goal_snapped_ = false;
    goal_still_since_ = ros::Time();
    final_rotate_since_ = ros::Time();
    resetTerminalAdjustment(/*reset_attempts=*/false);
    edge_side_ = 0;
    if (planning_active_ || async_plan_future_.valid()) {
      planning_active_ = false;
      ++plan_generation_;
      ++plan_cancel_epoch_;
      if (async_planner_) { async_planner_->cancel(); }
    }
  }

  /// 取消/结束时的停车: **不能**走速度整形器 —— 整形器对"目标 0"也做加速度限幅
  /// (0.8m/s 时单拍只降到 0.77), 而控制环接着就 return, 0.6s 内一条指令都不发,
  /// 合计约 1.3s / 0.75m 才真停。这里直接把 0 发给底盘。
  void publishHardStop(bool invalidate = true)
  {
    std::lock_guard<std::mutex> olk(output_mu_);
    if (invalidate) ++motion_generation_;
    response_guard_.reset();
    velocity_shaper_.reset();
    wheels_.reset();
    geometry_msgs::Twist z;
    cmd_vel_pub_.publish(z);
    if (mb_) { mb_->publishCmdVel(z); }
    last_published_cmd_ = z;
    last_published_nonzero_ = false;
    last_cmd_input_zero_ = true;
    last_cmd_stamp_ = ros::Time::now();
    last_cmd_steady_ms_.store(std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
    last_safety_scale_ = 1.0;
    last_safety_hard_stop_ = false;
  }

  // ---- 类型转换 (ROS <-> core) ----
  static core::Pose2D toCorePose(const geometry_msgs::PoseStamped & pose)
  {
    return core::Pose2D(pose.pose.position.x, pose.pose.position.y,
                        yawFromQuat(pose.pose.orientation));
  }

  static core::VelocityCommand toCoreVelocity(const geometry_msgs::Twist & twist)
  {
    return core::VelocityCommand(twist.linear.x, twist.linear.y, twist.angular.z);
  }

  static geometry_msgs::Twist toRosTwist(const core::VelocityCommand & cmd)
  {
    geometry_msgs::Twist twist;
    twist.linear.x = cmd.linear_x;
    twist.linear.y = cmd.lateral_y;
    twist.angular.z = cmd.angular_z;
    return twist;
  }

  static core::Path toCorePath(const nav_msgs::Path & path)
  {
    core::Path core_path;
    for (const auto & pose : path.poses) {
      core::PathPoint pt;
      pt.pose = toCorePose(pose);
      // ⚠ PathPoint 默认 velocity_x=0, 而 rpp 把 |velocity_x|<0.1 解释成
      // "原地旋转段" (dirAt()==0 -> 只返回角速度)。ROS Path 里没有方向信息,
      // 从外部灌进来的路径必须显式标成前进, 否则 linear.x 恒为 0: 车只转不走。
      pt.velocity_x = 1.0;
      core_path.points.push_back(pt);
    }
    return core_path;
  }

  static nav_msgs::Path toRosPath(const core::Path & path, const std::string & frame_id,
                                  const ros::Time & stamp)
  {
    nav_msgs::Path ros_path;
    ros_path.header.frame_id = frame_id;
    ros_path.header.stamp = stamp;
    for (const auto & pt : path.points) {
      geometry_msgs::PoseStamped pose;
      pose.header = ros_path.header;
      pose.pose.position.x = pt.pose.x;
      pose.pose.position.y = pt.pose.y;
      pose.pose.position.z = 0.0;
      pose.pose.orientation = quatFromYaw(pt.pose.theta);
      ros_path.poses.push_back(pose);
    }
    return ros_path;
  }

  // ---- 成员 ----
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  rosiwit_navigation_ros1::ConstraintHost constraint_;
  bool constrain_follow_=true;
  core::Footprint process_envelope_;
  ros::Time constraint_blocked_,process_pose_stamp_;
  core::Pose2D process_pose_;

  // Heavy costmap work (4M-grid copy / inflation / layer update) runs on this
  // worker; the ROS spinner only runs control + sensor callbacks.
  std::thread costmap_worker_;
  std::atomic<bool> costmap_worker_stop_{false};
  std::mutex costmap_worker_mu_;
  std::condition_variable costmap_worker_cv_;
  bool costmap_worker_wake_ = false;

  // Minimal shared state between the worker and the ROS spinner.
  mutable std::mutex costmap_mu_;
  mutable std::mutex data_mu_;
  mutable std::mutex map_ptr_mu_;
  mutable std::mutex map_mu_;
  mutable std::mutex controller_mu_;
  struct ControllerInputs {
    uint64_t revision = 0;
    core::CostmapGrid grid;
    std::vector<int8_t> inflated;
    core::ObstacleArray obstacles;
  };
  std::mutex inputs_mu_;
  std::shared_ptr<ControllerInputs> pending_inputs_;
  core::ObstacleArray worker_obstacles_;  // protected by costmap_mu_
  uint64_t worker_revision_ = 0;
  int64_t watchdog_cutoff_ms_ = -1;  // protected by output_mu_
  mutable std::mutex layers_mu_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  double controller_frequency_ = 20.0;
  double planner_frequency_ = 1.0;
  double max_velocity_x_ = 0.5;
  double min_velocity_x_ = -0.5;
  double max_velocity_theta_ = 1.0;
  double goal_tolerance_xy_ = 0.1;
  double goal_tolerance_yaw_ = 0.1;
  double lookahead_distance_ = 0.6;
  double min_lookahead_distance_ = 0.3;
  double lookahead_gain_ = 0.8;
  bool use_velocity_scaled_lookahead_dist_ = true;
  double lookahead_time_ = 1.5;
  bool use_rotate_to_heading_ = true;
  double rotate_to_heading_min_angle_ = 0.3925;
  double rotate_to_heading_angular_vel_ = 1.8;
  double regulated_linear_scaling_min_radius_ = 0.9;
  double regulated_linear_scaling_min_speed_ = 0.2;
  double approach_velocity_scaling_dist_ = 0.6;
  double min_approach_linear_velocity_ = 0.05;
  double rpp_front_safety_margin_ = 0.15;
  bool door_lane_enabled_ = true;
  double lane_width_ = 0.95;
  double lane_engage_dist_ = 1.0;
  double lane_exit_dist_ = 0.4;
  double lane_max_speed_ = 0.20;
  double lane_max_omega_ = 0.03;
  double lane_freeze_max_heading_ = 0.25;
  double max_lookahead_distance_ = 0.9;
  double inflation_radius_ = 0.5;
  double inflation_cost_scaling_factor_ = 1.0;
  double robot_radius_ = 0.21;
  int planner_max_iterations_ = 200000;
  double planner_heuristic_weight_ = 2.0;
  double planner_timeout_ = 2.0;
  double planner_goal_tolerance_ = 0.5;
  bool planner_allow_reverse_ = true;
  double planner_max_reverse_distance_ = 1.0;
  double max_accel_x_ = 0.4;
  double max_accel_theta_ = 0.8;
  int mppi_horizon_ = 30;
  int mppi_samples_ = 300;
  double mppi_dt_ = 0.0;
  double mppi_hz_ = 0, mppi_ttl_ = .2;
  controllers::MppiSampler sampler_;
  bool sample_waiting_ = false, sample_used_ = false;
  double mppi_lambda_ = 0.2;
  double mppi_sigma_v_ = 0.25;
  double mppi_sigma_w_ = 0.12;
  double mppi_path_weight_ = 10.0;
  double mppi_heading_weight_ = 5.0;
  double mppi_obstacle_weight_ = 20.0;
  double mppi_control_weight_ = 0.05;
  double mppi_speed_weight_ = 2.0;
  double mppi_goal_weight_ = 15.0;
  double mppi_angular_weight_ = 2.0;
  double mppi_clearance_ref_ = 0.35;
  double mppi_twirl_weight_ = 0.1;
  int nmpc_horizon_ = 25;
  int nmpc_iterations_ = 3;
  double nmpc_weight_path_ = 10.0;
  double nmpc_weight_heading_ = 6.0;
  double nmpc_weight_velocity_ = 4.0;
  double nmpc_weight_accel_ = 0.5;
  double nmpc_weight_jerk_ = 0.5;
  double nmpc_weight_alpha_ = 0.3;
  double nmpc_weight_obstacle_ = 50.0;
  double nmpc_obstacle_dist_ = 0.35;
  double nmpc_goal_tolerance_ = 0.10;
  double dwa_sim_time_ = 1.0;
  int dwa_v_samples_ = 10;
  int dwa_w_samples_ = 10;
  double dwa_weight_carrot_ = 1.0;
  double dwa_weight_heading_ = 0.6;
  double dwa_weight_path_ = 0.8;
  double dwa_weight_clearance_ = 0.5;
  double dwa_weight_twirl_ = 0.15;
  double dwa_weight_smooth_ = 0.15;
  double dwa_weight_speed_ = 0.2;
  double dwa_weight_oscillation_ = 0.8;
  double dwa_weight_progress_ = 0.5;
  double dwa_weight_stall_ = 0.5;

  bool safety_enabled_ = true;
  bool safety_slowdown_enabled_ = true;  // false = 安全层只 STOP, 平滑减速交给 clearance/CBF
  double safety_self_filter_radius_ = 0.10;
      // ---- 安全层 (nav2_collision_monitor 机制) ----
  std::vector<double> safety_stop_poly_;
  std::vector<double> safety_slow_poly_;
  std::vector<double> safety_back_poly_;
  std::vector<double> safety_rot_poly_;
  std::vector<double> safety_footprint_poly_;
  std::vector<std::pair<double, double>> body_polygon_;   // 车身排除区 (只排除轮廓内)
  double safety_body_margin_ = 0.02;
  double motion_response_timeout_ = 0.8;
  core::MotionResponseGuard response_guard_;  // protected by output_mu_
  double safety_rotation_radius_margin_ = 0.10;
  int safety_stop_max_points_ = 0;
  int safety_slowdown_max_points_ = 6;
  int safety_stop_trigger_frames_ = 1;
  int safety_stop_release_frames_ = 3;
  int safety_slowdown_trigger_frames_ = 1;
  int safety_slowdown_release_frames_ = 2;
  // 动态安全区 (车体+制动距离)
  bool safety_dynamic_geometry_ = true;
  bool safety_swept_geometry_ = false;
  double safety_brake_decel_ = 0.8;
  double safety_reaction_time_ = 0.2;
  double safety_stop_margin_ = 0.05;
  double safety_side_margin_ = 0.03;
  double safety_turn_margin_ = 0.05;
  double safety_slowdown_extra_ = 0.30;
  double safety_slowdown_lookahead_ = 0.8;
  double safety_scale_slew_rate_ = 1.0;
  double safety_scale_dt_ = 0.1;

  // ---- 指令整形 / 死手 / 遥控仲裁 ----
  core::VelocityShaper velocity_shaper_;
  core::MotionMetrics motion_metrics_;
  bool motion_metrics_enabled_ = true;
  std::string motion_metrics_csv_;
  core::PoseEkf pose_ekf_;
  core::PoseEkfConfig pose_ekf_cfg_;
  bool pose_ekf_enabled_ = false;
  double last_ekf_t_ = 0.0;
  core::CbfSafetyFilter cbf_filter_;
  std::mutex cbf_filter_mu_;
  std::mutex cbf_mu_;
  core::CostmapGrid cbf_costmap_;
  core::ObstacleArray cbf_obstacles_;
  bool cbf_enabled_ = false;
  std::atomic<bool> cbf_failed_{false};
  bool cbf_initialized_ = false;
  double cbf_min_dist_ = 0.10;
  double cbf_horizon_ = 0.8;
  double cbf_max_accel_ = 0.6;
  int cbf_v_samples_ = 7;
  int cbf_w_samples_ = 11;
  ros::Time last_cmd_stamp_;
  ros::Time last_control_tick_;   // 上一拍控制开始时刻 (延迟保护)
  uint64_t map_seq_ = 0;          // /map 版本号 (静态层整图拷贝去重)
  uint64_t planner_static_seq_ = 0;
  uint64_t local_static_seq_ = 0;
  double velocity_timeout_ = 0.6;
  double deadband_velocity_v_ = 0.0;
  double deadband_velocity_w_ = 0.0;
  std::string teleop_topic_;
  double teleop_timeout_ = 0.5;
  geometry_msgs::Twist teleop_cmd_;
  ros::Time teleop_stamp_;
  ros::Subscriber teleop_sub_;
  ros::Subscriber permit_sub_, drive_sub_, quality_sub_;
  ros::Subscriber swing_sub_, ground_sub_, candidate_sub_;
  ros::Time swing_stamp_, last_defect_, first_retry_;
  double ground_speed_ = 0, ground_stamp_ = 0, ground_used_ = 0;
  double linear_slip_limit_ = 0, retry_seconds_ = 60;
  bool confirm_candidates_ = false, verify_clean_ = false, swing_feedback_ = false;
  core::InspectionVotes votes_;
  core::CleaningMotion linear_monitor_;
  core::AdaptiveLimits adaptive_;
  bool adaptive_enabled_ = false, edge_transitions_ = false;
  ros::Time inspection_wait_;
  core::OrderReport order_report_;
  bool edge_supervision_ = false, in_edge_leg_ = false;
  int coverage_edge_side_ = 0;
  bool coverage_use_app_map_area_ = true;
  std::vector<core::Pose2D> coverage_display_polygon_;
  core::EdgeSupervisor edge_guard_, coverage_edge_guard_;
  core::EdgeCleaningState coverage_edge_state_;
  struct CoveragePlan {
    core::OrderReport order;
    core::Pose2D start;
    uint64_t epoch = 0, revision = 0;
    bool ok = false;
    std::vector<core::Pose2D> route;
    std::vector<core::CleaningLeg> legs;
  };
  uint64_t coverage_epoch_ = 0;
  bool coverage_async_ = false;
  std::future<CoveragePlan> coverage_future_;
  std::vector<core::CleaningLeg> coverage_legs_;
  core::ToolFeedback tools_;
  core::CleaningMotion slip_monitor_, load_monitor_;
  ros::Time clean_received_, quality_epoch_, last_sweep_time_;
  core::Pose2D last_sweep_pose_;
  bool clean_required_ = false, retry_pending_ = false;
  bool increment_sampling_ = false;
  double clean_timeout_ = 0.5, track_ = 0, wheel_limit_ = 0, smooth_weight_ = 0;
  double slip_limit_ = 0, drive_stamp_ = 0;
  bool load_feedback_ = false;
  size_t coverage_cursor_ = 0;
  double coverage_obstacle_lookahead_ = 2.0;
  uint64_t coverage_obstruction_scan_ = 0;
  bool coverage_obstruction_pending_ = false;
  ros::Time coverage_obstruction_stamp_;
  std::vector<core::Pose2D> coverage_obstruction_points_;
  ros::Subscriber edge_cmd_sub_;
  ros::Timer edge_timer_;
  bool edge_cleaning_enabled_ = false;
  int edge_side_ = 0;
  core::EdgeCleaningConfig edge_config_;
  core::EdgeCleaningState edge_state_;
  bool strict_config_ = false;
  geometry_msgs::Twist last_published_cmd_;
  bool last_published_nonzero_ = false;
  std::thread command_watchdog_thread_;
  std::atomic<bool> command_watchdog_stop_{false};
  std::mutex output_mu_;
  std::atomic<uint64_t> motion_generation_{0};
  uint64_t control_tick_gen_ = 0;
  bool wheel_dynamics_ = false, tick_scan_ready_ = false;
  double wheel_accel_ = 0.6, wheel_jerk_ = 2;
  core::WheelEnvelope wheels_;
  int64_t tick_start_ms_ = 0;
  std::atomic<uint64_t> layout_revision_{0}, built_layout_{0};
  std::atomic<uint64_t> local_layout_{0};
  uint64_t active_plan_layout_ = 0;
  uint64_t recovery_layout_ = 0, avoid_layout_ = 0;
  int64_t scan_receive_ms_ = 0, tick_scan_ms_ = 0, odom_receive_ms_ = 0;
  int64_t tick_cloud_ms_ = 0;
  ros::Time tick_cloud_stamp_;
  std::atomic<int64_t> cloud_receive_ms_{0};
  std::atomic<bool> global_dirty_{true};
  uint64_t tick_layout_ = 0, tick_scan_seq_ = 0;
  ros::Time tick_scan_stamp_;
  std::vector<geometry_msgs::Point> tick_scan_;
  std::vector<geometry_msgs::Point> tick_safety_override_;
  std::atomic<int64_t> last_cmd_steady_ms_{0};

  bool scan_self_filter_enabled_ = true;
  double scan_self_x_min_ = -0.45;
  double scan_self_x_max_ = 0.75;
  double scan_self_y_min_ = -0.55;
  double scan_self_y_max_ = 0.55;
  bool require_localization_source_ = true;
  int localization_init_policy_ = 1;      // 0=HOLD, 1=LIMITED, 2=ALLOW
  int localization_no_score_policy_ = 1;  // 0=HOLD, 1=LIMITED, 2=ALLOW
  bool localization_teleop_bypass_ = true;
  mutable std::mutex timing_mu_;
  std::deque<double> control_ms_window_;
  bool safety_fail_safe_on_timeout_ = true;
  double safety_source_timeout_ = 0.5;
  double safety_slowdown_ratio_ = 0.5;
  bool safety_approach_enabled_ = true;
  double safety_time_before_collision_ = 2.0;
  /// 安全层减速 -> 下一拍控制器速度上限的比例 (1.0 = 不限)
  double safety_speed_scale_ = 1.0;
  /// 控制器内部调试打印 ([RPPProbe]/[RPPClr]) 开关, 默认关.
  bool controller_debug_probe_ = false;
  core::SafetyMonitor safety_monitor_;
  core::ObstacleTracker tracker_;
  core::VoxelLayer voxel_layer_;
  bool voxel_enabled_ = true;
  std::string voxel_cloud_topic_ = "/world_cloud";
  int voxel_max_points_ = 200000;
  double voxel_resolution_ = 0.10;
  double voxel_min_height_ = -0.20;
  double voxel_max_height_ = 2.00;
  double voxel_decay_ = 2.0;
  double voxel_inflation_ = 0.15;

  // ---- RGB-D 点云辅助障碍源 (默认打开, 只进局部代价地图) ----
  struct RgbdCameraState
  {
    std::string id;
    std::string topic;
    bool reverse_only = false;
    core::RgbdObstacleFilter filter;
    ros::Subscriber sub;
    ros::Time last_stamp;
    int64_t last_process_ms = 0;
  };
  bool rgbd_obstacle_enabled_ = true;
  std::vector<std::string> rgbd_camera_ids_ = {"01", "02", "03", "04", "05"};
  std::vector<std::string> rgbd_reverse_only_ids_ = {"03"};
  std::string rgbd_obstacle_topic_prefix_ = "/camera_";
  double rgbd_obstacle_rate_ = 5.0;
  double rgbd_obstacle_min_range_ = 0.3;
  double rgbd_obstacle_max_range_ = 3.0;
  double rgbd_obstacle_min_height_ = 0.10;
  double rgbd_obstacle_max_height_ = 1.20;
  double rgbd_obstacle_voxel_ = 0.05;
  int rgbd_obstacle_min_cell_points_ = 2;
  int rgbd_obstacle_confirm_hits_ = 2;
  int rgbd_obstacle_confirm_window_ = 3;
  double rgbd_obstacle_self_margin_ = 0.05;
  double rgbd_obstacle_decay_ = 1.5;
  int rgbd_obstacle_max_points_ = 2000;
  std::unique_ptr<core::VoxelLayer> rgbd_voxel_layer_;
  std::vector<RgbdCameraState> rgbd_cameras_;

  // ---- 充电桩识别 / 对桩退桩 (action navi_cmd=10/11) ----
  core::ChargerDetector charger_detector_;
  core::DockingController docking_controller_;
  double charge_intensity_threshold_ = 450.0;
  double charge_distance_threshold_ = 1.8;
  double charge_angle_threshold_ = 0.85;
  double charge_min_range_ = 0.05;
  std::string chassis_info_topic_ = "/driver/chassis/info";
  double dock_approach_distance_ = 1.0;
  double dock_approach_speed_ = 0.15;
  double dock_forward_speed_ = 0.05;
  double dock_turn_speed_ = 0.30;
  double dock_jump_threshold_ = 0.20;
  double dock_timeout_ = 25.0;
  double dock_charger_timeout_ = 0.8;
  double dock_max_push_distance_ = 1.2;
  double dock_set_dist_ = 2.3;
  double dock_check_reach_dist_ = 0.3;
  double dock_undock_max_yaw_diff_ = 0.64;
  bool docking_active_ = false;
  core::Pose2D docking_push_anchor_;
  bool docking_push_anchor_valid_ = false;
  core::DockPhase last_docking_phase_ = core::DockPhase::IDLE;
  ros::Subscriber chassis_info_sub_;
  bool chassis_dock_ = false;  // protected with contact timestamps by state_mu_
  ros::Time dock_contact_stamp_;
  int64_t dock_contact_ms_ = 0;
  double dock_contact_timeout_ = 1.0;
  core::ChargerPose charger_pose_;                 // protected by data_mu_
  core::ChargerPose tick_charger_;
  core::ChargerPose docking_candidate_;
  ros::Time docking_candidate_stamp_;
  ros::Time docking_started_at_;

  bool tracking_enabled_ = true;
  double tracking_horizon_ = 0.5;
  double tracking_cluster_distance_ = 0.35;
  int tracking_confirm_hits_ = 3;
  double tracking_max_radius_ = 1.2;
  double tracking_min_prediction_speed_ = 0.15;
  std::vector<core::Point2D> tracker_points_;
  std::string last_safety_state_ = "PASS";
  double last_safety_scale_ = 1.0;
  // ---- 近障碍限速 (clearance speed governor) ----
  bool clearance_speed_limit_ = true;
  double clearance_brake_decel_ = 0.8;    // m/s^2, v<=sqrt(2*a*d)
  double clearance_front_offset_ = 0.45;  // 激光原点到车头的近似距离
  double clearance_stop_margin_ = 0.15;   // 车头到障碍的停车余量
  // 行进走廊的侧向额外宽度: 只有落在 [y_min-buf, y_max+buf] 的点才参与制动,
  // 侧向平行墙不再把前进速度压成 0 (走廊 1.5m 时贴墙 0.18m 也不该停).
  double clearance_side_buffer_ = 0.02;

  // ---- 分层代价地图 (B): 同一批层, planner/controller 两个视图 ----
  bool keepout_enabled_ = true;
  std::string virtual_obstacles_topic_ = "/virtual_obstacles";
  std::string keepout_frame_ = "map";
  std::shared_ptr<core::KeepoutLayer> keepout_layer_;
  std::shared_ptr<core::StaticLayer> planner_static_layer_;
  std::shared_ptr<core::StaticLayer> local_static_layer_;
  std::shared_ptr<core::PointsLayer> local_scan_layer_;
  std::shared_ptr<core::CirclesLayer> local_track_layer_;
  std::shared_ptr<core::PointsLayer> local_voxel_layer_;
  core::LayeredCostmap planner_layers_;
  core::LayeredCostmap local_layers_;
  std::vector<core::Point2D> scan_layer_points_;
  core::SpeedLimitLayer speed_limit_layer_;
  ros::Subscriber virtual_obstacles_sub_;
  ros::Subscriber speed_limit_sub_;

  std::string global_frame_;
  std::string robot_frame_;
  std::string map_frame_;
  std::string planner_name_;
  std::string controller_name_;
  std::string path_controller_name_;   // 沿清洁路径用 (默认 lqr)
  std::string active_controller_name_; // 当前 controller_strategy_ 对应的名字
  std::string odom_topic_;
  std::string map_topic_ = "/map";
  std::string scan_topic_ = "/scan";
  std::string goal_topic_ = "/goal_pose";
  std::string nav_stop_service_ = "/nav_stop";
  std::string global_path_topic_ = "/global_path";
  std::string local_path_topic_ = "/local_path";
  std::string global_costmap_topic_ = "/global_costmap";
  std::string local_costmap_topic_ = "/local_costmap";
  std::string goal_status_topic_ = "/goal_status";
  std::string diagnostics_topic_ = "/nav_diagnostics";
  std::string nav_debug_state_topic_ = "/nav/debug/state";
  double nav_debug_state_rate_ = 2.0;
  std::string tracked_obstacles_topic_ = "/tracked_obstacles";
  double map_timeout_ = 2.0;
  double scan_timeout_ = 0.5;
  double cloud_timeout_ = 1.0;
  bool require_scan_ = true;
  bool require_cloud_ = false;
  double replan_max_interval_ = 30.0;
  bool resume_replan_speed_ = true;
  double replan_min_interval_ = 1.5;
  bool replan_on_blocked_ = true;
  double replan_lookahead_ = 3.0;
  double replan_skip_distance_ = 0.5;
  int replan_blocked_frames_ = 2;
  int replan_blocked_count_ = 0;
  int replan_count_ = 0;
  int replan_fail_count_ = 0;
  double plan_start_time_ = 0.0;
  double last_plan_ms_ = -1.0;
  double costmap_update_rate_ = 10.0;
  std::string rviz_goal_topic_ = "/move_base_simple/goal";
  bool rviz_goal_align_yaw_ = true;
  bool footprint_aware_control_ = false;
  // DWA 是否使用真实矩形轮廓 (默认开). 关掉回退为圆形膨胀, 车角不受保护.
  bool dwa_use_footprint_ = true;
  // 折返点插入原地旋转段 (往返式清洁路径的 180° 掉头)
  bool cusp_rotate_enabled_ = false;
  bool back_and_forth_enabled_ = true;
  bool initial_rotate_enabled_ = false;
  double footprint_sample_spacing_ = 0.05;
  double footprint_shrink_ = 0.0;   // 轮廓内缩(负余量), 窄道通过用
  double planner_footprint_margin_ = 0.06;   // 规划器轮廓外扩(最小离墙余量)
  core::Footprint planner_footprint_;        // 规划用轮廓 = 车体 + margin
  double path_resample_step_ = 0.08;
  double path_max_lat_accel_ = 1.0;   // 速度剖面的横向加速度上限 (m/s^2)
  double path_max_jerk_ = 2.0;        // jerk 上限 (m/s^3)
  double path_max_decel_ = 0.6;       // 制动减速度上限 (m/s^2)
  double path_curvature_window_ = 0.25;  // 曲率估计窗口 (m)
  std::string speed_profile_backend_ = "jerk";  // legacy | jerk
  bool plan_goal_yaw_from_bearing_ = true;
  bool path_centering_enabled_ = true;
  double path_centering_max_shift_ = 0.15;
  /// 最近一条发布路径的最大折角 (度): 诊断"路径锯齿 -> 控制器甩头"
  double last_path_turn_deg_ = 0.0;
  core::Footprint configured_footprint_;
  core::Footprint controller_footprint_;

  std::unique_ptr<core::IPlannerStrategy> planner_strategy_;
  // 规划在 std::async 线程里跑; 这两个必须 shared_ptr + 按值捕获,
  // 否则换 profile 时 unique_ptr 析构会把正在执行的 planner 拆掉 (UAF)。
  std::shared_ptr<core::IPlannerStrategy> async_planner_;

  // RPP 横向偏移无解时的兜底: 在全局地图上沿原路径往后找重入点.
  // A*/拼接放后台线程, 控制环只发起和 poll, 不阻塞 cmd_vel 发布.
  std::shared_ptr<core::IPlannerStrategy> avoid_replanner_;
  bool avoid_replan_enabled_ = true;
  std::future<AvoidPlanResult> avoid_plan_future_;
  bool avoid_planning_ = false;
  ros::Time last_avoid_replan_;
  uint64_t path_seq_ = 0;              // 每换一次跟踪路径 +1
  core::CostmapGrid live_grid_;        // 局部实时障碍 (scan/track/voxel), map_mu_ 保护
  ros::Time live_grid_stamp_;
  // 窄通道回落: hybrid A* 超时/失败时用栅格 A* (见 launchPlan)
  std::shared_ptr<core::IPlannerStrategy> fallback_planner_;
  std::future<core::Result<core::Path>> async_plan_future_;
  bool planning_active_ = false;
  uint64_t plan_generation_ = 0;
  uint64_t active_plan_generation_ = 0;
  std::atomic<uint64_t> plan_cancel_epoch_{0};

  // 恢复规划在后台线程执行; 控制环只 poll, 不再被 plan() 阻塞
  std::future<RecoveryPlanOutcome> recovery_plan_future_;
  uint64_t recovery_plan_gen_ = 0;
  // 被作废但还没结束的逃逸规划 (async future 析构会阻塞, 只能顺带回收)
  std::deque<std::future<RecoveryPlanOutcome>> recovery_plan_graveyard_;

  // 运动看门狗: 指令有效但底盘不动 -> 快速判定阻塞 (替代 60s 位移看门狗)
  ros::Time last_motion_stamp_;
  geometry_msgs::Point last_motion_pose_;
  double last_motion_yaw_ = 0.0;
  ros::Time last_translation_stamp_;
  geometry_msgs::Point last_translation_pose_;
  double no_progress_timeout_ = 8.0;
  core::Pose2D recovery_progress_anchor_;
  bool recovery_progress_anchor_valid_ = false;
  ros::Time safety_stop_since_;
  double safety_stop_timeout_ = 2.0;
  bool safety_waiting_ = false;
  std::vector<std::pair<double, double>> safety_wait_poly_;
  std::string safety_wait_kind_;
  int safety_wait_clear_frames_ = 0;
  uint64_t safety_wait_observation_ = 0;

  // 定位健康: 丢失 -> 停车, 匹配度低 -> 限速
  ros::Subscriber slam_info_sub_;
  ros::Subscriber motion_sub_;
  std::string motion_gate_ = "observe", motion_reason_;
  core::MotionRisk motion_risk_;
  double motion_timeout_ = .5, motion_stop_m_ = .5;
  std::string last_map_id_;              // /slam/info.map_name, 变化 = 位姿跳变
  std::atomic<bool> pose_jump_pending_{false};   // 回调登记, 控制环消费
  std::atomic<uint32_t> pending_jump_seq_{0};
  std::atomic<int> pending_jump_reason_{0};      // 0=重定位 1=切图
  bool has_reloc_baseline_ = false;      // 首帧不算跳变
  ros::Time last_pose_jump_;             // 最近一次跳变时刻 (诊断用)
  ros::Subscriber profile_sub_;      // /set_motion_profile: "clean|free[,controller]"
  std::string motion_profile_ = "clean";
  std::string free_planner_ = "hybrid_astar";
  std::string clean_planner_ = "hybrid_astar";
  // 当前主路径 (核心坐标系): 供旋转段执行器读取 velocity_x 标记
  core::Path current_core_path_;
  core::PathRotationTracker rotation_tracker_;
  ros::Time last_slam_info_stamp_;
  int last_slam_status_ = -1;
  int last_slam_pipeline_mode_ = -1;   // SlamInfo.slam_state: 0=MAPPING 1=LOCALIZATION 2=ERROR
  double last_slam_matching_ = 1.0;
  double slam_info_timeout_ = 2.0;
  double odom_timeout_ = 0.6;        // odom 停滞判死阈值 (s), 仿真配 2.0
  double slam_degrade_matching_ = 0.65;
  double slam_degrade_scale_ = 0.5;
  bool pending_allow_initial_rotate_ = true;
  geometry_msgs::PoseStamped pending_goal_;
  core::Costmap planner_costmap_;
  core::PlannerViewCache planner_view_cache_;  // protected by costmap_mu_ and map_mu_
  std::atomic<bool> m_has_planner_costmap_{false};
  std::unique_ptr<core::IControllerStrategy> controller_strategy_;
  std::unique_ptr<core::IControllerStrategy> coverage_controller_;

  ros::Subscriber odom_sub_;
  ros::Subscriber map_sub_;
  ros::Subscriber scan_sub_;
  ros::Subscriber voxel_sub_;
  ros::Subscriber goal_sub_;
  ros::Subscriber rviz_goal_sub_;
  ros::Publisher cmd_vel_pub_;
  ros::Publisher path_pub_;
  ros::Publisher global_path_pub_;
  ros::Publisher global_costmap_pub_;
  ros::Publisher local_costmap_pub_;
  ros::Publisher goal_status_pub_;
  ros::Publisher diagnostics_pub_;
  ros::Publisher nav_debug_pub_;
  ros::Publisher footprint_pub_;   // /robot_footprint: idle 也发, RViz 调试用
  ros::Publisher tracked_obs_pub_;
  ros::ServiceServer nav_stop_srv_;
  std::string goal_status_ = "IDLE";
  ros::Time last_odom_stamp_;
  ros::Time last_scan_stamp_;
  ros::Time last_scan_source_stamp_;
  uint64_t scan_observation_seq_ = 0;
  ros::Time last_map_stamp_;
  ros::Time last_cloud_stamp_;
  ros::Time last_plan_time_;
  ros::Time last_costmap_build_;
  ros::Time last_global_costmap_update_;
  // Timer::stop removes itself from its queue, including during destruction.
  // Members are destroyed in reverse order, so the queue must be declared first.
  ros::CallbackQueue control_queue_;
#ifdef ROSIWIT_NAV_STALL_TEST
  NavStallInjector stalls_;
#endif
  ros::Timer control_timer_;
  std::unique_ptr<ros::AsyncSpinner> control_spinner_;
  std::recursive_mutex state_mu_;
  mutable std::mutex pose_hist_mu_;
  ros::Timer replanning_timer_;
  ros::Timer diagnostics_timer_;
  ros::Timer nav_debug_timer_;

  nav_msgs::OccupancyGrid::ConstPtr current_map_;
  // ---- 位姿: 两个来源、两个坐标系, 分开存 ----
  // 坐标系链 (实测):
  //   map --(SLAM 发布, 重定位/建图原点决定)--> odom --(底盘轮速)--> base_footprint
  //   base_footprint --(静态)--> base_link --(静态, rpy≈43°/-0.3°/90°)--> lidar / laser
  // 本机实测 map->odom 的 yaw ≈ -90° (地图 origin 锚在建图起始朝向), 所以
  // 把 odom 系的数当成 map 用, 等价于整体差 90°。
  // current_pose_: **只**由 updateCurrentPose() 从 TF(global_frame_<-robot_frame_) 写,
  //   永远是 global_frame_(map); 规划起点/代价地图/RViz 多边形都用它。
  // odom_pose_: /odom 原样 (frame_id=odom), 只用于里程/打滑/诊断, 不许进 map 系计算。
  geometry_msgs::PoseStamped current_pose_;
  geometry_msgs::PoseStamped odom_pose_;
  geometry_msgs::Twist current_velocity_;
  geometry_msgs::PoseStamped goal_pose_;
  geometry_msgs::PoseStamped effective_goal_pose_;
  bool has_effective_goal_ = false;
  bool goal_snapped_ = false;
  nav_msgs::Path current_path_;
  std::vector<geometry_msgs::Point> laser_points_;
  std::vector<geometry_msgs::Point> safety_scan_override_;  // empty when identical to laser_points_

  bool is_navigating_;
  bool is_paused_;
  bool m_need_initial_rotate_ = false;
  /// 首版规划被轮廓检查截断 (只走清白前段), 用来触发 3s 内的重规划
  bool plan_truncated_ = false;
  double m_initial_rotate_target_ = 0.0;

  // ---- robot_movebase 兼容层 (接口层) ----
  // The interface owns ROS handles registered with this queue.
  ros::CallbackQueue action_queue_;
  std::unique_ptr<ros::AsyncSpinner> action_spinner_;
  std::unique_ptr<movebase::Interface> mb_;
  bool movebase_compat_enabled_ = true;
  std::string cmd_vel_topic_ = "/cmd_vel";
  double movebase_default_speed_ = 0.0;
  double movebase_back_speed_ = 0.1;
  double movebase_rotate_speed_ = 0.6;
  double movebase_stuck_timeout_ = 60.0;
  double movebase_goal_yaw_tolerance_ = 0.1;
  double final_rotate_timeout_ = 3.0;
  ros::Time final_rotate_since_;
  ros::Time goal_still_since_;
  double best_rotate_error_ = 0;

  // Final-pose correction after a pivot about an offset wheel axle moved the
  // reported base position out of tolerance.  A pure rotation followed by a
  // straight translation and an equal opposite rotation has a net base
  // displacement along the travel heading independent of the axle offset:
  // rotate -> drive -> rotate back returns to the original heading while
  // cancelling the pivot lever-arm translation.
  enum class TerminalAdjustPhase {
    OFF, SETTLE_START, ROTATE_TO_TRAVEL, SETTLE_TO_DRIVE,
    DRIVE, ROTATE_FINAL, SETTLE_FINAL
  };
  TerminalAdjustPhase terminal_adjust_phase_ = TerminalAdjustPhase::OFF;
  ros::Time terminal_adjust_phase_since_;
  core::Pose2D terminal_adjust_origin_;
  core::Pose2D terminal_adjust_drive_start_;
  double terminal_adjust_motion_heading_ = 0.0;
  double terminal_adjust_robot_heading_ = 0.0;
  double terminal_adjust_final_yaw_ = 0.0;
  double terminal_adjust_distance_ = 0.0;
  int terminal_adjust_drive_sign_ = 1;
  int terminal_adjust_attempts_ = 0;
  double movebase_rotate_tolerance_ = 0.05;
  std::vector<geometry_msgs::Point> movebase_footprint_;

  // 任务执行语义在算法层; 这里只保留接口层状态.
  core::ActionTask action_task_;
  bool task_active_ = false;

  // 恢复只使用规划器产生的反向路径 (Hybrid A*, reverse-only).
  // CLEAR/SPIN/WAIT 是 nav2 行为树里的系统级恢复 (清图/原地转/等待),
  // 之后才进我们自己的反向逃逸规划 (PLANNING -> FOLLOW).
  enum class RecoveryStage { NONE, CLEAR, SPIN, WAIT, PLANNING, FOLLOW, TURNAROUND };
  RecoveryStage recovery_stage_ = RecoveryStage::NONE;
  bool recovery_direct_reverse_ = false;
  bool recovery_allow_blind_reverse_ = false;
  ros::Time recovery_phase_since_;
  double recovery_spin_target_ = 0.0;
  double recovery_spin_angle_ = 1.05;   // 60deg
  bool recovery_clear_costmaps_ = true;
  double recovery_spin_angle_deg_ = 60.0;
  double recovery_spin_timeout_ = 6.0;
  double recovery_wait_sec_ = 2.0;
  // 本次规划是否用了回退规划器 (A*): 决定要不要做节点层平滑
  std::atomic<bool> last_plan_used_fallback_{false};
  // 平滑器用的代价图 (膨胀后, 99=膨胀带): 只做平滑, 不改规划器的判据
  std::shared_ptr<core::CostmapGrid> planner_smooth_grid_;
  std::unique_ptr<core::IPlannerStrategy> recovery_planner_;
  std::unique_ptr<core::IControllerStrategy> recovery_controller_;
  // 覆盖路线统一由 CoverageGrid::buildRoute 生成; 旧的独立 coverage_planner_
  // (A*) 与 buildCoverageCostmap() 从未被调用, 已移除, 避免双实现漂移.
  core::Path recovery_core_path_;
  bool recovery_enabled_ = true;
  int recovery_max_attempts_ = 2;
  int recovery_attempts_ = 0;
  double recovery_back_distance_ = 0.60;
  double recovery_timeout_ = 20.0;
  double passage_speed_ = .18, blocked_timeout_ = 60.;
  core::BlockedProgress blocked_progress_;
  bool turnaround_enabled_ = true, turn_after_reverse_ = false, checked_retreat_ = false;
  int turnaround_dir_ = 0;
  ros::Time turn_check_after_;
  bool recovery_clear_start_footprint_ = true;
  double recovery_start_clear_margin_ = 0.05;
  double recovery_start_relax_radius_ = 1.0;
  bool planning_clear_start_footprint_ = true;
  double planning_start_clear_margin_ = 0.05;
  double planning_start_relax_radius_ = 0.0;
  double planner_turn_step_deg_ = 30.0;   // hybrid 原地转向步长 (deg)
  bool allow_unknown_ = false;            // unknown(-1) 是否按代价放行 (见 updateCostmap)
  int unknown_cost_ = 99;                 // allow_unknown 时给 -1 的代价
  double path_footprint_check_skip_ = 0.0;  // 路径轮廓检查跳过起点附近该半径内 (m)
  bool two_point_final_rotate_ = false;   // 两点导航到点后是否原地对齐目标航向
  bool path_final_rotate_ = false;        // 路径跟踪走完后是否原地对齐终点航向
  bool final_yaw_from_next_point_ = false;  // 单点导航: 用 p0->p1 方向当末端朝向
  bool single_point_use_last_pose_ = false; // 单点导航给了多点时用最后一点当目标
  bool planning_is_replan_ = false;         // 本次在途规划是不是 1Hz 重规划(非新目标)
  core::Costmap last_planning_costmap_;
  bool laser_filter_enabled_ = true;
  double laser_filter_radius_ = 0.15;
  int laser_filter_min_neighbors_ = 1;
  int laser_filter_window_ = 2;
  bool action_interface_active_ = false;
  ros::Time recovery_started_;
  core::Pose2D recovery_start_pose_;   // 本轮恢复开始时的位姿 (判断是否真有进展)


  // ---- 动态覆盖清洁 ----
  bool coverage_active_ = false;
  std::atomic<bool> coverage_map_dirty_{false};
  bool coverage_partial_ = false;
  std::string coverage_completion_reason_ = "running";
  core::CoverageGrid coverage_grid_;
  core::CoverageConfig coverage_config_;
  ros::Time coverage_last_plan_;
  ros::Time coverage_last_progress_;
  // 单行卡死检测: 同一行(0.1m 量化)反复选中且覆盖量不增 -> 只放弃这一条带
  int coverage_row_key_x_ = 0;
  int coverage_row_key_y_ = 0;
  size_t coverage_row_covered_ = 0;
  ros::Time coverage_row_since_;
  ros::Time coverage_last_status_;
  ros::Time coverage_last_dynamic_;
  size_t coverage_last_covered_count_ = 0;
  bool coverage_has_target_ = false;
  core::Pose2D coverage_target_;
  core::Pose2D coverage_last_progress_pose_;
  ros::Time coverage_last_diag_;
  // 全图可达性 BFS 缓存 (见 coverage 执行处的注释)
  ros::Time coverage_reach_check_time_;
  core::Pose2D coverage_reach_pose_;
  bool coverage_reach_result_ = true;
  // 当前活动覆盖路线: 有它就不再周期重建 (每 10s 重建会让机器人反复重跑同一段)
  std::vector<core::Pose2D> coverage_route_;
  // 覆盖路线 (core::Path, 带 velocity_x: 0=原地转 1=前进), 供旋转段执行器读取
  core::Path coverage_path_core_;
  int cov_rot_dir_ = 0;   // 覆盖旋转方向锁存 (避免 ±π 附近左右摆)
  // 旋转执行器锁存: 触发后独占, 直到转到位 (否则和纯跟踪互相抢, 净角速度≈0)
  bool cov_rot_engaged_ = false;
  size_t cov_rot_idx_ = 0;
  double cov_rot_target_ = 0.0;
  size_t cov_next_turn_ = 0;   // 下一旋转点下标, 路线长度表示无后续转点
  // 旋转被挡 -> 后退脱困
  ros::Time cov_rot_blocked_since_;
  ros::Time cov_backoff_until_;
  ros::Time cov_rot_hold_until_;
  double cov_rot_hold_time_ = 0.25;
  double cov_rot_blocked_timeout_ = 1.2;
  double cov_backoff_speed_ = 0.12;
  double cov_backoff_time_ = 0.7;
  int cov_backoff_max_ = 2;
  int cov_backoff_count_ = 0;
  core::Pose2D coverage_last_motion_pose_;
  ros::Time coverage_last_motion_time_;
  std::string coverage_state_ = "IDLE";
  double last_clean_area_ = 0.0;
  double last_coverage_rate_ = 0.0;
  double coverage_sweep_width_ = 0.5;
  double coverage_max_speed_ = 0.4;
  double coverage_resolution_ = 0.05;
  double coverage_replan_period_ = 10.0;
  double coverage_horizon_ = 2.5;
  double coverage_retry_timeout_ = 10.0;
  double coverage_blocked_retry_seconds_ = 30.0;
  double coverage_complete_rate_ = 0.99;
  double coverage_blocked_inflation_ = 0.10;
  double coverage_plan_inflation_ = 0.0;
  double coverage_plan_robot_radius_ = 0.0;
  double coverage_turn_radius_ = 0.0;
  double coverage_headland_width_ = 0.0;
  double coverage_doorway_width_ = 0.0;
  std::string coverage_controller_name_ = "pure_pursuit";
  std::string coverage_report_path_;
  movebase::Goal action_goal_;
  movebase::Decoded action_cmd_;
  double action_speed_ = 0.0;
  std::vector<geometry_msgs::PoseStamped> action_traveled_;
  // navi_cmd=3 多段执行: path.json 的 "path" 数组 + 当前段号 (从 goal 的
  // path_segment_index 开始). 只在 action 任务内有效.
  std::vector<std::vector<core::Pose2D>> follow_segments_;
  size_t follow_segment_index_ = 0;
  // 整条多段路径的进度 (execution_index / execution_percent): 用原始段点串成
  // 一条整路径, 不随换段清零.
  movebase::WholePathProgress follow_progress_;
  bool segment_connection_active_ = false;  // 正在规划"到下一段起点"的连接路径
  bool segment_connection_relaunch_ = false;  // 取消旧 future 后要立刻重发连接规划
  int segment_connection_retries_ = 0;
  bool pending_has_start_override_ = false;
  std::atomic<bool> last_cmd_input_zero_{false};
  bool last_safety_hard_stop_ = false;    // 上一条命令是否被安全层硬停
  ros::Time recovery_rot_blocked_since_;  // 恢复旋转被安全层按住的起始时刻
  core::Pose2D pending_start_override_;
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "rosiwit_navigation_ros1_node");
#ifdef ROSIWIT_NAV_STALL_TEST
  if (ros::this_node::getName() != "/navtest/navtest" ||
      ros::master::getURI().find("http://127.0.0.1:") != 0 ||
      ros::master::getURI().find("http://127.0.0.1:11311") == 0) return 2;
#endif
  // 崩溃时打印带符号的栈 (roswit 现场排查: exit code -11 不能只有一行 died)
  rosiwit_navigation_ros1::installCrashHandler();
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  RosiwitNavigationRos1Node node(nh, pnh);
  // Keep the deployed single-spinner default. Multi-spinner tests exercise
  // sensor snapshots, task serialization and independent command expiry.
  int threads = 1;
  pnh.param<int>("spinner_threads", threads, 1);
  threads = std::max(1, std::min(8, threads));
  ros::AsyncSpinner spinner(threads);
  spinner.start();
  ros::waitForShutdown();
  return 0;
}
