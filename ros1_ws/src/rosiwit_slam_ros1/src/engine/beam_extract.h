// engine/beam_extract.h
// 写图用的光束表的输入侧 (2026-12-27, 任务书 4.3 第 1 条; 设计决议 5.8):
//   在抽稀和各类过滤**之前**, 从整帧 sensor_msgs::PointCloud2 里取出每个点的 x/y/z、线号和采样时间,
//   交给核心的 buildBeamTable (那一份实现是纯函数, 这里只做字段提取)。
//   跟踪用的点云不受影响。
// 时间字段的判据与 pointCloud2ToCore 相同: 名为 timestamp 的 FLOAT64 (相对帧首的秒数);
// 没有时按方位角和 scan_period_ms 推导 (与 pointCloud2ToCore 一致); 连推导也做不了时给 NaN
// (这样的束不出自由证据)。
#pragma once
#include <sensor_msgs/PointCloud2.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "slam_core/lidar_beams.h"

namespace rosiwit_slam_ros1 {

// 整帧点的 x/y/z 是不是标准的 FLOAT32 三字段; 不是就取不了 (返回 false)。
inline bool hasXyzFields(const sensor_msgs::PointCloud2& msg) {
    bool hx = false, hy = false, hz = false;
    for (const auto& f : msg.fields) {
        if (f.datatype != sensor_msgs::PointField::FLOAT32) continue;
        if (f.name == "x") hx = true;
        else if (f.name == "y") hy = true;
        else if (f.name == "z") hz = true;
    }
    return hx && hy && hz;
}

/// 取出全部点的坐标、线号和采样时间 (ms, 相对帧首)。
inline bool extractRawPoints(const sensor_msgs::PointCloud2& msg, double scan_period_ms,
                             std::vector<rosiwit_slam::RawPoint>& out) {
    if (!hasXyzFields(msg)) return false;
    const size_t n = static_cast<size_t>(msg.width) * msg.height;
    const int ps = static_cast<int>(msg.point_step);
    const uint8_t* data = msg.data.data();
    int ox = -1, oy = -1, oz = -1, o_ring = -1, o_time = -1;
    int ring_type = 0;
    for (const auto& f : msg.fields) {
        if (f.datatype == sensor_msgs::PointField::FLOAT32) {
            if (f.name == "x") ox = static_cast<int>(f.offset);
            else if (f.name == "y") oy = static_cast<int>(f.offset);
            else if (f.name == "z") oz = static_cast<int>(f.offset);
        } else if (f.name == "ring" || f.name == "line" || f.name == "channel") {
            o_ring = static_cast<int>(f.offset);
            ring_type = f.datatype;
        } else if (f.name == "timestamp" && f.datatype == sensor_msgs::PointField::FLOAT64) {
            o_time = static_cast<int>(f.offset);
        }
    }
    const bool synth_time = (o_time < 0) && scan_period_ms > 1e-6;
    out.clear();
    out.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const uint8_t* base = data + i * ps;
        rosiwit_slam::RawPoint p;
        std::memcpy(&p.x, base + ox, 4);
        std::memcpy(&p.y, base + oy, 4);
        std::memcpy(&p.z, base + oz, 4);
        if (o_ring >= 0) {
            uint32_t ring = 0;
            switch (ring_type) {
                case sensor_msgs::PointField::UINT8:  ring = *reinterpret_cast<const uint8_t*>(base + o_ring); break;
                case sensor_msgs::PointField::INT8:   ring = static_cast<uint8_t>(*reinterpret_cast<const int8_t*>(base + o_ring)); break;
                case sensor_msgs::PointField::UINT16: { uint16_t u = 0; std::memcpy(&u, base + o_ring, 2); ring = u; break; }
                case sensor_msgs::PointField::INT16:  { int16_t u = 0; std::memcpy(&u, base + o_ring, 2); ring = static_cast<uint16_t>(u); break; }
                case sensor_msgs::PointField::UINT32:
                case sensor_msgs::PointField::INT32:  { uint32_t u = 0; std::memcpy(&u, base + o_ring, 4); ring = u; break; }
                default: ring = rosiwit_slam::kNoRing; break;
            }
            p.ring = ring >= rosiwit_slam::kNoRing ? static_cast<uint16_t>(ring % 0xFFFEu) : static_cast<uint16_t>(ring);
        }
        if (o_time >= 0) {
            double t = 0.0;
            std::memcpy(&t, base + o_time, 8);
            p.t_ms = static_cast<float>(t * 1000.0);
        } else if (synth_time) {
            const double az = std::atan2(static_cast<double>(p.y), static_cast<double>(p.x));
            p.t_ms = static_cast<float>((az + M_PI) / (2.0 * M_PI) * scan_period_ms);
        }
        // 都没有: t_ms 保持 NaN (RawPoint 的默认值), 这样的束只支持命中
        out.push_back(p);
    }
    return true;
}

}  // namespace rosiwit_slam_ros1
