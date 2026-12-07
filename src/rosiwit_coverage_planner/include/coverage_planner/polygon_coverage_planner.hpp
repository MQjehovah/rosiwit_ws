// Copyright (c) 2026. All rights reserved.
// Licensed under the Apache-2.0 license.
//
// PolygonCoveragePlanner — 面向"区域多边形 + 障碍空洞 + 清扫宽度"的
// ROS 无关覆盖路径规划器。
//
// 设计目标 (与现有能力互补, 不重复造轮子):
//   * 现有 coverage_planner::ZigzagPlanner 工作在已栅格化的 GridMap 上,
//     行距按 1 个栅格推进, 没有 sweep_width / headland / 多边形孔洞概念。
//   * 现有 nav_core::CoverageGrid::buildRoute 有 headland + x-monotone 单元
//     分解 + 圆弧掉头, 但它绑定在"实时覆盖状态栅格"上, 没有独立的区域输入,
//     也没有离线指标。
//   本类把"多边形区域 -> 清扫路径"抽成纯算法:
//     - 输入: 外边界多边形 + 任意个孔洞/障碍多边形 + sweep_width
//     - 输出: 一条稠密 PoseStamped 路径 (位置 + 朝向), 可直接转成
//             core::Path / std::vector<core::Pose2D>
//     - 附带: 覆盖率 / 路径长度 / 转弯次数 / 越界检查, 方便离线对比
//
// 算法 (boustrophedon 的升级版):
//   1. 多边形栅格化 (OpenCV fillPoly), 计算到边界/孔洞的距离场。
//   2. headland 环: 在 (k+0.5)*sweep_width 等距线上提取轮廓, 支持多圈,
//      孔洞周围也会生成环 (先扫边带, 内部行线不必贴边)。
//   3. 内部区域按扫掠方向做 x-monotone 单元分解 (Choset/BSA), 分叉/合并/
//      门洞处切单元; 每个单元按自己的长边生成 swath, 行距 = sweep_width
//      并带可配置重叠。
//   4. 蛇形顺序 + 单元最近邻排序; 行间连接优先半圆弧掉头 (半径 = 行距/2),
//      不满足几何/碰撞条件时退回"原地转 + 直线", 直线/ BFS 绕开孔洞。
//   5. 可选 priority: 按脏污/人流权重优先访问高权重单元/行。
//   6. 自动扫掠角: 0° / 90° / PCA 主方向 (±90°) 各规划一次, 取
//      路径长度 + 转弯惩罚最小者。
//
// 说明: 本类只做规划, 不发布话题、不启动控制器、不依赖 ROS。

#ifndef COVERAGE_PLANNER__POLYGON_COVERAGE_PLANNER_HPP_
#define COVERAGE_PLANNER__POLYGON_COVERAGE_PLANNER_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "coverage_planner/msg_types.hpp"

namespace coverage_planner
{

/// 平面点 (米)。
struct Vec2
{
  double x = 0.0;
  double y = 0.0;

  Vec2() = default;
  Vec2(double x_in, double y_in) : x(x_in), y(y_in) {}
};

/// 平面位姿 (米/弧度)。字段布局与 rosiwit_navigation::core::Pose2D 一致,
/// 可直接逐字段转换后交给现有控制器。
struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;

  Pose2D() = default;
  Pose2D(double x_in, double y_in, double theta_in)
  : x(x_in), y(y_in), theta(theta_in) {}
};

/// 一个带孔洞的区域。outer 任意方向 (自动按面积判断顺/逆时针), holes 中
/// 每个多边形是一个不可通行/不需清扫的空洞。
struct PolygonRegion
{
  std::vector<Vec2> outer;
  std::vector<std::vector<Vec2>> holes;
};

/// 可选的优先级区域 (脏污概率 / 人流量)。weight > 1 表示优先清扫。
/// 多个区域重叠时取最大 weight。
struct WeightedZone
{
  std::vector<Vec2> polygon;
  double weight = 1.0;
};

struct PolygonCoverageConfig
{
  // === 核心几何 ===
  double sweep_width = 0.5;       // 清扫宽度 (覆盖盘直径), m
  double resolution = 0.0;        // 规划栅格, 0 = auto: min(0.05, sweep/8)
  double path_overlap = 0.05;     // 行距重叠比例 (0.05 = 行距 0.95*sweep)
  int headland_laps = 0;          // headland 圈数; >0 时优先于 headland_width
  double headland_width = 0.0;    // headland 总边带宽度 (m); headland_laps<=0 时按宽度换算圈数
  double doorway_width = 0.0;     // >0: 切片宽度 <= 该值的门洞处切单元
  double center_clearance = 0.0;  // 车心离墙/孔洞的最小距离 (m); 0 = 不限
  double connect_step = 0.0;      // 路径重采样步长; 0 = max(res, 0.05)

  // === 掉头 ===
  // turn_radius = 0: 原地转 90° + 横移 + 90° (位置重复点 = 停转标记)
  // turn_radius > 0: 优先半圆弧掉头, 实际半径 = 行距/2, 上限为该值。
  // 圆弧必须落在可行区域内, 否则自动退回停转。
  double turn_radius = 0.0;

  // === 扫掠方向 ===
  bool auto_sweep_angle = true;   // 自动比较 0/90/PCA 主方向
  double sweep_angle_deg = 0.0;   // auto=false 时使用, 0 = 沿 +x 扫

  // === 优先级 (可选) ===
  bool weighted_priority = false;
  std::vector<WeightedZone> priorities;

  // === 起点 / 统计 ===
  double start_x = 0.0;
  double start_y = 0.0;
  double start_theta = 0.0;
  bool use_start_pose = false;
  // true: 路径必须严格落在多边形内, 否则视为失败 (默认, 兼容既有测试).
  // false: 允许输出路径, 由调用方用真实 costmap 再做碰撞校验。适用于
  //        从栅格地图自动提取、轮廓简化后可能自交的场景。
  bool require_inside_region = true;
  bool verbose = false;
};

struct PolygonCoverageResult
{
  bool success = false;
  bool path_inside_region = false;

  // 路径: path[i].pose = (points[i].x, points[i].y, headings[i])。
  // 位置连续相同的两个点表示"在该点原地转到后一个点的朝向"。
  std::vector<PoseStamped> path;
  std::vector<Vec2> points;
  std::vector<double> headings;
  // 与 points/headings 等长; 直接对应 core::Path 的 Pose2D 序列。
  std::vector<Pose2D> poses;

  // 指标
  double coverage_rate = 0.0;         // sweep_width 带状扫掠覆盖率 (方端帽)
  double coverage_rate_strict = 0.0;  // sweep/2 圆盘扫掠覆盖率 (保守下界)
  double coverable_area = 0.0;        // m^2
  double covered_area = 0.0;          // m^2
  double path_length = 0.0;           // m
  double overlap_ratio = 0.0;         // swept_area / covered_area - 1
  int turn_count = 0;                 // 航向突变 > 30° 的次数
  int uturn_count = 0;                // > 150° 的掉头次数 (含圆弧掉头)
  int arc_turn_count = 0;             // 成功生成的半圆弧掉头次数
  int turn_events = 0;                // turn_count + arc_turn_count
  int swath_count = 0;                // 覆盖率直线段数
  int cell_count = 0;                 // 单元分解数
  int headland_loops = 0;             // headland 环数 (含孔洞环)
  double planning_time_ms = 0.0;
  double sweep_angle_deg = 0.0;
  std::string error;
};

class PolygonCoveragePlanner
{
public:
  PolygonCoveragePlanner() = default;
  ~PolygonCoveragePlanner() = default;

  /// 规划一条覆盖路径。
  PolygonCoverageResult plan(
    const PolygonRegion & region,
    const PolygonCoverageConfig & config) const;

  /// 矩形快捷入口; holes 为矩形孔洞 (x0,y0,x1,y1)。
  PolygonCoverageResult planRectangle(
    double x0, double y0, double x1, double y1,
    const std::vector<std::vector<Vec2>> & holes,
    const PolygonCoverageConfig & config) const;

  /// 离线指标: 用 sweep_width 带状扫掠 (主指标) 和 sweep/2 圆盘 (保守)
  /// 统计区域内覆盖率。返回 false 仅表示输入非法 (区域为空/宽度<=0 等)。
  static bool evaluateCoverage(
    const PolygonRegion & region,
    const std::vector<Vec2> & path,
    double sweep_width,
    double resolution,
    double & coverage_rate,
    double & coverage_rate_strict,
    double & covered_area,
    double & coverable_area);

  /// 路径是否完全落在区域内 (外边界内、所有孔洞外)。
  static bool pathInsideRegion(
    const PolygonRegion & region,
    const std::vector<Vec2> & path,
    double sample_step,
    Vec2 * first_bad_point = nullptr);

  /// 多边形面积; holes 会被扣除。
  static double regionArea(const PolygonRegion & region);

  /// 单多边形面积 (鞋带公式绝对值)。
  static double polygonArea(const std::vector<Vec2> & polygon);

  /// 点是否在多边形内 (射线法)。
  static bool pointInPolygon(const std::vector<Vec2> & polygon, const Vec2 & p);
};

}  // namespace coverage_planner

#endif  // COVERAGE_PLANNER__POLYGON_COVERAGE_PLANNER_HPP_
