// ============================================================
// 充电桩反光板识别 (旧 robot_movebase costmap::getChargerPose 的移植)
//
// 输入一帧按原始扫描顺序排列的 map 系激光点 (含 range/intensity/valid),
// 在车头前方 charge_angle_threshold 内找连续、等距的高强度反光板段,
// 取最近一段的中点与法向作为充电桩位姿。ROS 无关; 导航/感知节点均可复用。
// ============================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE_CHARGER_DETECTOR_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE_CHARGER_DETECTOR_HPP_

#include <vector>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

struct ChargerDetectorConfig
{
  double intensity_threshold = 450.0;        // 反光板强度阈值 (旧 v2.yaml)
  double max_distance = 1.8;                 // 只检测该距离内 (旧 v2.yaml)
  double max_angle = 0.85;                   // 车头前向半角 (旧 v2.yaml)
  int min_cluster_span = 15;                 // 连续点索引跨度 > 该值 (旧 >15)
  double max_cluster_point_distance = 0.01;  // 相邻点弦长上限 (旧 0.01 m)
  // 激光通常前置于车体; 贴桩接触时反光板距激光约 0.15~0.25m, 不能按车体中心距离设置阈值.
  double min_range = 0.05;                   // 比这更近认为无效近场点信
};

struct ChargerScanPoint
{
  double x = 0.0;  // map 系
  double y = 0.0;
  double range = 0.0;      // 原始 LaserScan 距离
  double intensity = 0.0;  // 原始 LaserScan 强度
  bool valid = false;
};

struct ChargerPose
{
  bool valid = false;
  double x = 0.0;  // 桩面反光板中点 (map 系)
  double y = 0.0;
  double yaw = 0.0;      // 法向 (由车外指向桩)
  double distance = 0.0; // 平均距离
  double width = 0.0;    // 可见反光板弦长 (m)
};

class ChargerDetector
{
public:
  explicit ChargerDetector(const ChargerDetectorConfig & config = ChargerDetectorConfig());

  void setConfig(const ChargerDetectorConfig & config);
  const ChargerDetectorConfig & config() const { return config_; }

  ChargerPose detect(const std::vector<ChargerScanPoint> & samples,
                     const Pose2D & robot_pose) const;

private:
  ChargerDetectorConfig config_;
};

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE_CHARGER_DETECTOR_HPP_
