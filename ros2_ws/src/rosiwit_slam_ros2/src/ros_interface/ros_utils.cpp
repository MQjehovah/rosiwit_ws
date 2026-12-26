// src/ros_interface/ros_utils.cpp
#include "ros_interface/ros_utils.h"
#include <pcl_conversions/pcl_conversions.h>
#include <cstring>
#include <cmath>
#include <algorithm>

bool RosUtils::s_use_point_timestamp = true;

// 逐点时间的读法只留一份 (2026-12-27): 抽稀后的点云 (ros2PCL) 和写图用的光束表 (buildBeams) 共用。
// 返回 false 表示这一帧没有可用的逐点时间; 为 true 时 ms 是每个点相对帧首的时间 (ms), 与点同序。
bool RosUtils::readPointTimes(const sensor_msgs::msg::PointCloud2& msg, float scan_period_ms,
                              std::vector<double>& ms) {
    ms.clear();
    // 注意: 必须用 width*height, organized point cloud 的 height>1 时
    // 只用 width 会让时间只覆盖 1/height 的点, 后面越界读 (UB)。
    const size_t n = static_cast<size_t>(msg.width) * msg.height;
    std::vector<double> pt_times;
    for (const auto& f : msg.fields) {
        if (f.name == "timestamp" || f.name == "offset_time" || f.name == "t") {
            const int ps = msg.point_step;
            const uint8_t* data = msg.data.data();
            pt_times.reserve(n);
            for (size_t i = 0; i < n; ++i) {
                uint64_t v = 0;
                if (f.datatype == 8) { double d=0; memcpy(&d,data+i*ps+f.offset,8); pt_times.push_back(d); continue; }
                else if (f.datatype == 7) { float fl=0; memcpy(&fl,data+i*ps+f.offset,4); pt_times.push_back(fl); continue; }
                else if (f.datatype == 6) { uint32_t u=0; memcpy(&u,data+i*ps+f.offset,4); v=u; }
                else if (f.datatype == 4) { uint16_t u=0; memcpy(&u,data+i*ps+f.offset,2); v=u; }
                else if (f.datatype == 2 || f.datatype == 1) { v = data[i*ps+f.offset]; }
                else { memcpy(&v,data+i*ps+f.offset,8); }
                pt_times.push_back(static_cast<double>(v));
            }
            break;
        }
    }
    bool have_time = !pt_times.empty();
    if (!RosUtils::s_use_point_timestamp) have_time = false;
    double time_unit_ms = 0.0;   // 每个单位对应多少 ms
    if (have_time) {
        double lo = *std::min_element(pt_times.begin(), pt_times.end());
        double hi = *std::max_element(pt_times.begin(), pt_times.end());
        double span = hi - lo;
        // 单位自适应: 有的驱动发 epoch ns, 有的发"相对扫描起始的秒"(Vanjee 722 实测 0~0.09995).
        if (span > 1e5 && span < 1e10) time_unit_ms = 1e-6;        // ns
        else if (span > 1e2 && span <= 1e5) time_unit_ms = 1e-3;   // us
        else if (span > 1.0 && span <= 1e2) time_unit_ms = 1.0;    // ms
        else if (span > 1e-6 && span <= 1.0) time_unit_ms = 1e3;   // s (Vanjee)
        // 单位换算后的跨度必须与扫描周期同量级 (0.2~5 倍), 否则判为不可用
        const double span_ms = span * time_unit_ms;
        if (time_unit_ms <= 0.0 || span_ms < 0.2 * scan_period_ms ||
            span_ms > 5.0 * scan_period_ms) {
            have_time = false;
        }
        // 防御: 时间数组必须覆盖全部点, 否则回退线性模型 (绝不能越界读)
        if (pt_times.size() < n) have_time = false;
        if (have_time) {
            ms.resize(n);
            for (size_t i = 0; i < n; ++i) ms[i] = (pt_times[i] - lo) * time_unit_ms;
        }
    }
    return have_time;
}

pcl::PointCloud<pcl::PointXYZINormal>::Ptr RosUtils::ros2PCL(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg, int filter_num,
    double min_range, double max_range, float scan_period_ms)
{
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr tmp_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *tmp_cloud);

    const int point_num = tmp_cloud->size();
    if (filter_num < 1) filter_num = 1;

    // 读取逐点时间字段 (timestamp/offset_time): Livox 非重复扫描的逐点时间非线性, 必须用真实时间做去畸变;
    // 若用线性 100ms 假设, 旋转时点云会被严重扭曲导致匹配失败。读法见 readPointTimes。
    std::vector<double> pt_ms;
    const bool have_time = RosUtils::readPointTimes(*msg, scan_period_ms, pt_ms) &&
                           pt_ms.size() >= static_cast<size_t>(point_num);

    cloud->reserve(point_num / filter_num + 1);
    for (int i = 0; i < point_num; i += filter_num) {
        const auto& p = tmp_cloud->points[i];
        // 丢弃无效点: 机械式雷达(如 Vanjee)对无回波点输出 NaN/Inf,
        // 而 NaN 与任何值比较均为 false, 会绕过下面的距离过滤进入建图/GICP KNN 触发断言。
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const float d2 = p.x * p.x + p.y * p.y + p.z * p.z;
        if (d2 < min_range * min_range || d2 > max_range * max_range) continue;
        pcl::PointXYZINormal pt;
        pt.x = p.x; pt.y = p.y; pt.z = p.z;
        pt.intensity = p.intensity;
        if (have_time) {
            // 相对帧首时间: 已按单位换算到 ms
            pt.curvature = static_cast<float>(pt_ms[i]);
        } else {
            pt.curvature = scan_period_ms * static_cast<float>(i) / static_cast<float>(point_num);
        }
        cloud->push_back(pt);
    }
    return cloud;
}

// 写图用的光束表 (2026-12-27, 任务书 4.3 第 1 条): 在抽稀和各类过滤之前, 从整帧消息里取每束光的最近回波。
// 建表是核心的纯函数; 这里只做字段提取, 并用与 ros2PCL 相同的量程判据 (加调用方给的过滤, 例如自车盒)
// 告诉它哪些点会被删掉。
rosiwit_slam::BeamTable RosUtils::buildBeams(
    const sensor_msgs::msg::PointCloud2& msg, double min_range, double max_range, float scan_period_ms,
    const std::function<bool(const rosiwit_slam::RawPoint&)>& extra_removed)
{
    rosiwit_slam::BeamTable table;
    const size_t n = static_cast<size_t>(msg.width) * msg.height;
    if (n == 0) return table;
    int ox = -1, oy = -1, oz = -1, o_ring = -1, ring_type = 0;
    for (const auto& f : msg.fields) {
        if (f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
            if (f.name == "x") ox = static_cast<int>(f.offset);
            else if (f.name == "y") oy = static_cast<int>(f.offset);
            else if (f.name == "z") oz = static_cast<int>(f.offset);
        } else if (f.name == "ring" || f.name == "line" || f.name == "channel") {
            o_ring = static_cast<int>(f.offset);
            ring_type = f.datatype;
        }
    }
    if (ox < 0 || oy < 0 || oz < 0) return table;
    const int ps = static_cast<int>(msg.point_step);
    const uint8_t* data = msg.data.data();
    std::vector<double> pt_ms;
    const bool have_time = RosUtils::readPointTimes(msg, scan_period_ms, pt_ms);
    std::vector<rosiwit_slam::RawPoint> raw;
    raw.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const uint8_t* base = data + i * ps;
        rosiwit_slam::RawPoint p;
        std::memcpy(&p.x, base + ox, 4);
        std::memcpy(&p.y, base + oy, 4);
        std::memcpy(&p.z, base + oz, 4);
        if (o_ring >= 0) {
            uint32_t ring = 0;
            switch (ring_type) {
                case sensor_msgs::msg::PointField::UINT8:  ring = *reinterpret_cast<const uint8_t*>(base + o_ring); break;
                case sensor_msgs::msg::PointField::INT8:   ring = static_cast<uint8_t>(*reinterpret_cast<const int8_t*>(base + o_ring)); break;
                case sensor_msgs::msg::PointField::UINT16: { uint16_t u = 0; std::memcpy(&u, base + o_ring, 2); ring = u; break; }
                case sensor_msgs::msg::PointField::INT16:  { int16_t u = 0; std::memcpy(&u, base + o_ring, 2); ring = static_cast<uint16_t>(u); break; }
                case sensor_msgs::msg::PointField::UINT32:
                case sensor_msgs::msg::PointField::INT32:  { uint32_t u = 0; std::memcpy(&u, base + o_ring, 4); ring = u; break; }
                default: ring = rosiwit_slam::kNoRing; break;
            }
            p.ring = ring >= rosiwit_slam::kNoRing ? static_cast<uint16_t>(ring % 0xFFFEu) : static_cast<uint16_t>(ring);
        }
        // 时间: 与 ros2PCL 写进 curvature 的同一个值 (相对帧首的 ms)。没有逐点时间时不推导
        // (2026-12-27 评审: 前半的裁定是"驱动没有填逐点时间 → 不出自由证据"), t_ms 保持 NaN,
        // 这些束只支持命中; 跟踪点云的去畸变照旧用它自己的按点序兜底。
        if (have_time) p.t_ms = static_cast<float>(pt_ms[i]);
        raw.push_back(p);
    }
    const double min2 = min_range * min_range, max2 = max_range * max_range;
    table = rosiwit_slam::buildBeamTable(
        raw.data(), raw.size(),
        [min2, max2, &extra_removed](const rosiwit_slam::RawPoint& p) {
            const double d2 = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y +
                              static_cast<double>(p.z) * p.z;
            if (d2 < min2 || d2 > max2) return true;
            return extra_removed && extra_removed(p);
        });
    return table;
}

double RosUtils::getSec(std_msgs::msg::Header &header) {
    return static_cast<double>(header.stamp.sec) + static_cast<double>(header.stamp.nanosec) * 1e-9;
}

builtin_interfaces::msg::Time RosUtils::getTime(const double &sec) {
    builtin_interfaces::msg::Time time_msg;
    time_msg.sec = static_cast<int32_t>(sec);
    time_msg.nanosec = static_cast<uint32_t>((sec - time_msg.sec) * 1e9);
    return time_msg;
}
