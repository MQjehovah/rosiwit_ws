// ============================================================================
// sensor_height.h — 建图传感器离地高度 (mapping.frontend.planar.sensor_height) 的推导规则
// (纯计算, 无 ROS; 2026-12-10)
//
// 离地高度是安装外参的一部分, 随机型变, 不写在 yaml 里: ROS1 层按 TF 推导后写进核心要读的那份配置
// (engine/site_config.h 的 materializeConfigWithSensorHeight)。这里只放两件与 ROS 无关的事:
//   * 什么样的高度可以注入 (usableSensorHeight);
//   * 核心的状态原点是 IMU body, 高度怎么从 footprint <- lidar 的 TF 算到 footprint <- IMU。
// 设计: docs/superpowers/specs/2026-12-10-config-naming-align-design.md
// ============================================================================
#pragma once

#include <Eigen/Core>

namespace rosiwit_slam_ros1 {

// 可用离地高度的范围 (m)。
//   下限 0.05: 更小的正值是 URDF 画错 (比如把雷达画在底盘上)。注入它会绕过核心 "z + sensor_height <= 0 按 none
//              处理" 的保护, 把车体锁在 ~0、地面建在 -安装高度。
//   上限 5:    清洁机器人的传感器不会更高; 超出说明 TF 接错了帧。
constexpr double kMinSensorHeight = 0.05;
constexpr double kMaxSensorHeight = 5.0;

/// TF 推导出的高度能不能写进配置。NaN 的两个比较都是 false, 一并挡掉。
inline bool usableSensorHeight(double h) {
    return h >= kMinSensorHeight && h < kMaxSensorHeight;
}

/// IMU body (核心状态原点) 相对 footprint 的离地高度 = T(footprint <- IMU) 的平移 z。
/// 已知的是 T(footprint <- lidar) (TF) 和 T(imu <- lidar) (global.extrinsics 的 r_il / t_il):
/// T(footprint <- IMU) = T(footprint <- lidar) · (imu <- lidar)^-1, 右乘的平移是 -r_il^T · t_il。
/// 外参是单位阵 (IMU 与雷达同轴, 默认) 时就是 t_foot_lidar.z()。
inline double sensorHeightAboveFootprint(const Eigen::Matrix3d& R_foot_lidar,
                                         const Eigen::Vector3d& t_foot_lidar,
                                         const Eigen::Matrix3d& r_il, const Eigen::Vector3d& t_il) {
    return (t_foot_lidar + R_foot_lidar * (-r_il.transpose() * t_il)).z();
}

}  // namespace rosiwit_slam_ros1
