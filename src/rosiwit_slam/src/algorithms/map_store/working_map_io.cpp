// src/algorithms/map_store/working_map_io.cpp
#include "algorithms/map_store/working_map_io.h"

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/PCLPointCloud2.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>

namespace rosiwit_slam {

/// 新格式点: 标准 PointXYZINormal 字段 + w + flags
struct EIGEN_ALIGN16 MapPointW {
    PCL_ADD_POINT4D;
    float intensity = 0.0f;
    float normal_x = 0.0f;
    float normal_y = 0.0f;
    float normal_z = 0.0f;
    float curvature = 0.0f;
    float w = 0.0f;
    std::uint8_t flags = 0;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

namespace {

bool hasField(const pcl::PCLPointCloud2& blob, const std::string& name) {
    for (const auto& f : blob.fields) {
        if (f.name == name) return true;
    }
    return false;
}

}  // namespace
}  // namespace rosiwit_slam

POINT_CLOUD_REGISTER_POINT_STRUCT(
    rosiwit_slam::MapPointW,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
        (float, normal_x, normal_x)(float, normal_y, normal_y)
            (float, normal_z, normal_z)(float, curvature, curvature)
                (float, w, w)(std::uint8_t, flags, flags))

namespace rosiwit_slam {

bool loadWorkingMap(const std::string& path, CloudType& points,
                    std::vector<VoxelMeta>& meta, WorkingMapLoadResult* info) {
    points.clear();
    meta.clear();
    if (info) *info = WorkingMapLoadResult{};

    pcl::PCLPointCloud2 blob;
    if (pcl::io::loadPCDFile(path, blob) != 0) {
        std::cerr << "[map_io] cannot read " << path << std::endl;
        return false;
    }

    const bool new_format = hasField(blob, "w");
    if (new_format) {
        pcl::PointCloud<MapPointW> tmp;
        pcl::fromPCLPointCloud2(blob, tmp);
        points.reserve(tmp.size());
        meta.reserve(tmp.size());
        std::size_t finite = 0;
        for (const auto& p : tmp.points) {
            PointType q;
            q.x = p.x; q.y = p.y; q.z = p.z;
            q.intensity = p.intensity;
            q.normal_x = p.normal_x; q.normal_y = p.normal_y;
            q.normal_z = p.normal_z; q.curvature = p.curvature;
            points.push_back(q);
            VoxelMeta m;
            // 临时适配 (任务 5 换成三代格式的正式识别): 磁盘上现在还是旧刻度 (0~255) 的 L1 文件,
            // 内存里已经是 0~1。这里只在文件边界换算一次。
            m.w = p.w / 255.0f;
            m.flags = p.flags;
            meta.push_back(m);
            if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) ++finite;
        }
        if (info) {
            info->legacy = false;
            info->points = points.size();
            info->finite = finite;
        }
        return !points.empty();
    }

    // 旧格式: intensity 承载 w, 反射率不可恢复 (置 0); flags 无信息 (置 0)。
    pcl::PointCloud<pcl::PointXYZINormal> tmp;
    pcl::fromPCLPointCloud2(blob, tmp);
    points.reserve(tmp.size());
    meta.reserve(tmp.size());
    std::size_t finite = 0;
    for (const auto& p : tmp.points) {
        PointType q = p;
        const float w = p.intensity / 255.0f;   // 旧刻度 0~255 -> 0~1 (临时适配, 任务 5 换成正式识别)
        q.intensity = 0.0f;
        points.push_back(q);
        VoxelMeta m;
        m.w = w;
        m.flags = 0;
        meta.push_back(m);
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) ++finite;
    }
    if (info) {
        info->legacy = true;
        info->points = points.size();
        info->finite = finite;
    }
    return !points.empty();
}

bool saveWorkingMap(const std::string& path, const CloudType& points,
                    const std::vector<VoxelMeta>& meta) {
    if (meta.size() != points.size()) {
        std::cerr << "[map_io] meta/points size mismatch (" << meta.size() << " vs "
                  << points.size() << "), refuse to write" << std::endl;
        return false;
    }
    pcl::PointCloud<MapPointW> out;
    out.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& p = points.points[i];
        MapPointW q;
        q.x = p.x; q.y = p.y; q.z = p.z;
        q.intensity = p.intensity;
        q.normal_x = p.normal_x; q.normal_y = p.normal_y;
        q.normal_z = p.normal_z; q.curvature = p.curvature;
        q.w = meta[i].w * 255.0f;   // 临时适配: 内存 0~1 -> 磁盘旧刻度 (任务 5 改为写 U2)
        q.flags = meta[i].flags;
        out.push_back(q);
    }
    out.width = static_cast<std::uint32_t>(out.size());
    out.height = 1;
    out.is_dense = false;
    // 必须二进制: w 是 float, ASCII 往返会有精度损失
    if (pcl::io::savePCDFileBinary(path, out) != 0) {
        std::cerr << "[map_io] cannot write " << path << std::endl;
        return false;
    }
    return true;
}

}  // namespace rosiwit_slam
