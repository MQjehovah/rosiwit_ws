// include/ros_interface/ros_utils.h
#pragma once
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <builtin_interfaces/msg/time.hpp>

#include <functional>
#include <vector>

#include "slam_core/lidar_beams.h"

// ROS 层专用工具: PointCloud2<->PCL 转换 + 时间戳转换。
// 仅 ROS 接口层 (SlamNode) 使用; 算法层 (algorithms/) 不依赖此头,
// 从而算法层与 rclcpp/sensor_msgs 解耦。
class RosUtils {
public:
    /// 是否用逐点时间做去畸变 (Vanjee 相对秒时间戳实测收益为负, 可关)
    static bool s_use_point_timestamp;
    static double getSec(std_msgs::msg::Header &header);
    /// 将 ROS PointCloud2 转换为 PCL 点云, 支持降采样和距离滤波。
    /// @param scan_period_ms LiDAR 扫描周期 (ms), 用于计算各点时间戳 (写入 curvature)
    static pcl::PointCloud<pcl::PointXYZINormal>::Ptr ros2PCL(
        const sensor_msgs::msg::PointCloud2::SharedPtr msg,
        int filter_num, double min_range = 0.5, double max_range = 20.0,
        float scan_period_ms = 100.0f);
    /// 逐点时间 (ms, 相对帧首), 与点同序。没有可用的逐点时间时返回 false。
    /// 抽稀后的点云和写图用的光束表共用这一份读法。
    static bool readPointTimes(const sensor_msgs::msg::PointCloud2& msg, float scan_period_ms,
                               std::vector<double>& ms);
    /// 写图用的光束表 (2026-12-27): 抽稀之前从整帧消息里取每束光的最近回波。量程判据与 ros2PCL
    /// 相同; extra_removed 是调用方的其它过滤 (例如自车盒)。建表本身是核心的纯函数。
    static rosiwit_slam::BeamTable buildBeams(
        const sensor_msgs::msg::PointCloud2& msg, double min_range, double max_range,
        float scan_period_ms,
        const std::function<bool(const rosiwit_slam::RawPoint&)>& extra_removed = nullptr);
    static builtin_interfaces::msg::Time getTime(const double &sec);
};
