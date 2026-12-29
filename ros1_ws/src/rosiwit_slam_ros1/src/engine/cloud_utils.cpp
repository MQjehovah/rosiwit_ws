// ============================================================================
// cloud_utils.cpp — 点云工具
//
// 单一职责: ROS 点云 <-> PCL 点云的转换与"机身自过滤"这类纯数据处理,
// 不掺任何状态机、配置或发布逻辑。
// ============================================================================
#include "slam_algorithm.h"

#include <ros/package.h>

#include <yaml-cpp/yaml.h>
#include "slam_core/diagnostics.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sys/stat.h>
#include <sys/types.h>

#include "engine/cloud_convert.h"
#include "engine/beam_extract.h"
#include "slam_core/slam_factory.h"
#include "slam_core/slam_pipeline.h"

namespace rosiwit_slam_ros1 {

using namespace rosiwit_slam;

CloudType::Ptr SlamAlgorithm::ros2Pcl(const sensor_msgs::PointCloud2::ConstPtr& msg,
                                      int filter_num, double min_r, double max_r,
                                      double scan_period_ms) {
    return pointCloud2ToCore(msg, filter_num, min_r, max_r, scan_period_ms);
}

// 函数体与重构前逐字一致 (由 SlamAlgorithm::ros2Pcl 原样搬出, 离线基准工具共用这一份).
CloudType::Ptr pointCloud2ToCore(const sensor_msgs::PointCloud2::ConstPtr& msg,
                                   int filter_num, double min_r, double max_r,
                                   double scan_period_ms) {
    CloudType::Ptr cloud(new CloudType());
    if (!msg) return cloud;
    filter_num = std::max(1, filter_num);

    // 统一按 row_step 逐点读取并校验布局: 行填充点云不会错位, 畸形字段不会被越界读.
    rosiwit_slam_ros1::PointCloud2Layout layout;
    if (!rosiwit_slam_ros1::parsePointCloud2Layout(*msg, layout)) return cloud;
    const size_t n = layout.count;
    if (n == 0) return cloud;

    cloud->resize(n);
    const bool has_intensity = layout.o_intensity >= 0;
    const bool has_pt_time = layout.o_time >= 0;
    const double frame_start = msg->header.stamp.toSec();
    for (size_t i = 0; i < n; ++i) {
        const uint8_t* base = layout.pointAt(i);
        float fx = 0.0f, fy = 0.0f, fz = 0.0f, intensity = 0.0f;
        std::memcpy(&fx, base + layout.ox, 4);
        std::memcpy(&fy, base + layout.oy, 4);
        std::memcpy(&fz, base + layout.oz, 4);
        if (has_intensity) std::memcpy(&intensity, base + layout.o_intensity, 4);
        PointType& dst = cloud->points[i];
        dst.x = fx;
        dst.y = fy;
        dst.z = fz;
        dst.intensity = intensity;
        dst.curvature = 0.0f;
        if (has_pt_time) {
            double t = 0.0;
            std::memcpy(&t, base + layout.o_time, 8);
            dst.curvature = pointTimeMs(t, frame_start, scan_period_ms);
        }
    }
    cloud->width = static_cast<uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = false;

    if (!has_pt_time && scan_period_ms > 1e-6) {
        for (auto& p : cloud->points) {
            const double az = std::atan2(static_cast<double>(p.y), static_cast<double>(p.x));
            p.curvature = static_cast<float>((az + M_PI) / (2.0 * M_PI) * scan_period_ms);
        }
        static bool warned = false;
        if (!warned) {
            warned = true;
            std::cout << "[slam_algo] no timestamp field: synthesized per-point time "
                         "from azimuth (scan_period_ms=" << scan_period_ms << ")"
                      << std::endl;
        }
    }

    if (!cloud->empty()) {
        cloud->points.erase(
            std::remove_if(cloud->points.begin(), cloud->points.end(),
                           [](const PointType& p) { return !std::isfinite(p.curvature); }),
            cloud->points.end());
        cloud->width = static_cast<uint32_t>(cloud->points.size());
        cloud->height = 1;
        std::stable_sort(cloud->points.begin(), cloud->points.end(),
                         [](const PointType& a, const PointType& b) {
                             return a.curvature < b.curvature;
                         });
    }

    CloudType::Ptr out(new CloudType());
    out->reserve(cloud->size() / filter_num + 1);
    const double min2 = min_r * min_r, max2 = max_r * max_r;
    double curv_min = 1e9, curv_max = -1e9;
    for (size_t i = 0; i < cloud->size(); ++i) {
        if (i % filter_num != 0) continue;
        const auto& p = cloud->points[i];
        if (!pcl::isFinite(p)) continue;
        const double d2 = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y +
                          static_cast<double>(p.z) * p.z;
        if (d2 < min2 || d2 > max2) continue;
        if (p.curvature < curv_min) curv_min = p.curvature;
        if (p.curvature > curv_max) curv_max = p.curvature;
        out->push_back(p);
    }
    // 一次性核对日志: 确认逐点时间真的进来了 (0 表示没填上 -> 去畸变失效)
    // backjumps 必须为 0: 核心去畸变要求点按时间升序.
    {
        static int once = 0;
        if (once++ == 0 && !out->empty()) {
            size_t backjumps = 0;
            for (size_t i = 1; i < out->size(); ++i)
                if (out->points[i].curvature < out->points[i - 1].curvature) ++backjumps;
            std::cout << "[slam_algo] point-time check: src=" << msg->width << "x" << msg->height
                      << " kept=" << out->size()
                      << " has_timestamp_field=" << (has_pt_time ? 1 : 0)
                      << " curvature_ms=[" << curv_min << " .. " << curv_max << "]"
                      << " backjumps=" << backjumps << std::endl;
        }
    }
    return out;
}

bool SlamAlgorithm::inSelfBox(const Eigen::Vector3d& q) const {
    return q.x() >= cfg_.self_x_min && q.x() <= cfg_.self_x_max &&
           q.y() >= cfg_.self_y_min && q.y() <= cfg_.self_y_max &&
           q.z() >= cfg_.self_z_min && q.z() <= cfg_.self_z_max;
}

void SlamAlgorithm::applySelfFilter(CloudType::Ptr& cloud) {
    if (!cfg_.self_filter_enabled || !cloud || cloud->empty()) return;
    const RigidTransform& base_lidar = baseLidar();
    if (!base_lidar.valid) {
        static bool warned = false;
        if (!warned) {
            ROS_WARN("[slam_algo] self_filter enabled but base_link <- lidar TF is invalid; skip");
            warned = true;
        }
        return;
    }

    CloudType::Ptr out(new CloudType());
    out->reserve(cloud->size());
    size_t removed = 0;
    for (const auto& p : cloud->points) {
        const Eigen::Vector3d q = base_lidar.R * Eigen::Vector3d(p.x, p.y, p.z) + base_lidar.t;
        if (inSelfBox(q)) { ++removed; continue; }
        out->push_back(p);
    }
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    out->is_dense = false;
    cloud = out;

    static int log_i = 0;
    if (++log_i % 100 == 0) {
        std::cout << "[slam_algo] self_filter removed " << removed << "/"
                  << (removed + cloud->size()) << " points" << std::endl;
    }
}

std::shared_ptr<const rosiwit_slam::BeamTable> SlamAlgorithm::buildBeams(
    const sensor_msgs::PointCloud2::ConstPtr& msg) const {
    // 写图用的光束表 (2026-12-27): 在抽稀和各类过滤之前从整帧消息里取每束光的最近回波。
    // 建表是核心里的纯函数 (buildBeamTable), 这里只做字段提取, 并告诉它哪些点会被接口层的
    // 量程裁剪和自车过滤删掉 —— 判据与 pointCloud2ToCore / applySelfFilter 完全相同。
    std::vector<rosiwit_slam::RawPoint> raw;
    if (!rosiwit_slam_ros1::extractRawPoints(*msg, cfg_.scan_period_ms, raw)) return nullptr;
    const double min2 = cfg_.lidar_min_range * cfg_.lidar_min_range;
    const double max2 = cfg_.lidar_max_range * cfg_.lidar_max_range;
    const bool self = cfg_.self_filter_enabled;
    const RigidTransform base_lidar = self ? baseLidar() : RigidTransform();
    const bool have_tf = base_lidar.valid;
    const rosiwit_slam::BeamTable table = rosiwit_slam::buildBeamTable(
        raw.data(), raw.size(),
        [min2, max2, self, have_tf, base_lidar, this](const rosiwit_slam::RawPoint& p) {
            const double d2 = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y +
                              static_cast<double>(p.z) * p.z;
            if (d2 < min2 || d2 > max2) return true;      // 量程裁剪: 与 pointCloud2ToCore 同一判据
            if (self && have_tf) {
                const Eigen::Vector3d q = base_lidar.R * Eigen::Vector3d(p.x, p.y, p.z) + base_lidar.t;
                if (inSelfBox(q)) return true;            // 自车过滤: 与 applySelfFilter 同一判据
            }
            return false;
        });
    return std::make_shared<const rosiwit_slam::BeamTable>(std::move(table));
}

} // namespace rosiwit_slam_ros1
