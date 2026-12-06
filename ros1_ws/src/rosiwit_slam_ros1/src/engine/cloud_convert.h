// engine/cloud_convert.h
// sensor_msgs::PointCloud2 -> 核心点云的转换: 跟踪线程逐帧用的就是它 (SlamAlgorithm::ros2Pcl 的函数体),
// 离线基准工具 (tools/bench_mapping.cpp) 也必须走同一份 —— 转换逻辑不允许出现第二份拷贝.
#pragma once
#include <sensor_msgs/PointCloud2.h>

#include "slam_core/slam_types.h"

namespace rosiwit_slam_ros1 {

/// 抽稀 (每 filter_num 取 1) + 去 NaN + 距离裁剪; 逐点时间补到 curvature (ms, 相对帧首) 并按时间稳定排序.
/// scan_period_ms > 0 且点云没有逐点 timestamp 字段时, 按方位角推导逐点时间 (去畸变用).
rosiwit_slam::CloudType::Ptr pointCloud2ToCore(const sensor_msgs::PointCloud2::ConstPtr& msg,
                                               int filter_num, double min_r, double max_r,
                                               double scan_period_ms = 0.0);

}  // namespace rosiwit_slam_ros1
