// engine/beam_extract.h
// 写图用的光束表的输入侧 (2026-12-27, 任务书 4.3 第 1 条; 设计决议 5.8):
//   在抽稀和各类过滤**之前**, 从整帧 sensor_msgs::PointCloud2 里取出每个点的 x/y/z、线号和采样时间,
//   交给核心的 buildBeamTable (那一份实现是纯函数, 这里只做字段提取)。
//   跟踪用的点云不受影响。
// 时间字段的判据与 pointCloud2ToCore 相同: 名为 timestamp 的 FLOAT64 (相对帧首的秒数);
// 没有时给 NaN, 不推导 (前半的裁定: 驱动没有填逐点时间 → 不出自由证据)。
//
// 点云布局统一入口: 按 row_step 逐行寻址并校验字段 offset/数据类型/数据长度,
// extractRawPoints 与 pointCloud2ToCore 共用, 避免行填充点云错位或越界读。
#pragma once
#include <sensor_msgs/PointCloud2.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "slam_core/lidar_beams.h"

namespace rosiwit_slam_ros1 {

struct PointCloud2Layout {
    bool valid = false;
    size_t width = 0;
    size_t height = 0;
    size_t count = 0;
    size_t point_step = 0;
    size_t row_step = 0;
    int ox = -1;
    int oy = -1;
    int oz = -1;
    int o_intensity = -1;
    int o_ring = -1;
    int ring_type = 0;
    int o_time = -1;
    const uint8_t* data = nullptr;

    const uint8_t* pointAt(size_t i) const {
        const size_t row = i / width;
        const size_t col = i % width;
        return data + row * row_step + col * point_step;
    }
};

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

inline size_t pointFieldSize(uint8_t datatype) {
    switch (datatype) {
        case sensor_msgs::PointField::INT8:
        case sensor_msgs::PointField::UINT8: return 1;
        case sensor_msgs::PointField::INT16:
        case sensor_msgs::PointField::UINT16: return 2;
        case sensor_msgs::PointField::INT32:
        case sensor_msgs::PointField::UINT32:
        case sensor_msgs::PointField::FLOAT32: return 4;
        case sensor_msgs::PointField::FLOAT64: return 8;
        default: return 0;
    }
}

// 校验并解析点云布局; 不合法返回 false, out.valid=false.
inline bool parsePointCloud2Layout(const sensor_msgs::PointCloud2& msg, PointCloud2Layout& out) {
    out = PointCloud2Layout();
    if (msg.is_bigendian) return false;
    const size_t ps = msg.point_step;
    int ox = -1, oy = -1, oz = -1;
    int o_intensity = -1, o_ring = -1, ring_type = 0, o_time = -1;
    for (const auto& f : msg.fields) {
        if (f.count != 1 || f.offset < 0) continue;
        const size_t fsz = pointFieldSize(f.datatype);
        if (fsz == 0) continue;
        if (f.name == "x" && f.datatype == sensor_msgs::PointField::FLOAT32) ox = static_cast<int>(f.offset);
        else if (f.name == "y" && f.datatype == sensor_msgs::PointField::FLOAT32) oy = static_cast<int>(f.offset);
        else if (f.name == "z" && f.datatype == sensor_msgs::PointField::FLOAT32) oz = static_cast<int>(f.offset);
        else if (f.name == "intensity" && f.datatype == sensor_msgs::PointField::FLOAT32) o_intensity = static_cast<int>(f.offset);
        else if (f.name == "ring" || f.name == "line" || f.name == "channel") {
            o_ring = static_cast<int>(f.offset);
            ring_type = f.datatype;
        } else if (f.name == "timestamp" && f.datatype == sensor_msgs::PointField::FLOAT64) {
            o_time = static_cast<int>(f.offset);
        }
    }
    if (ox < 0 || oy < 0 || oz < 0) return false;
    const size_t width = msg.width;
    const size_t height = msg.height;
    if (width > 0 && height > 0) {
        if (ps < 12 || ps > (1u << 20)) return false;
        if (static_cast<size_t>(ox) + 4 > ps || static_cast<size_t>(oy) + 4 > ps ||
            static_cast<size_t>(oz) + 4 > ps) return false;
        if (o_intensity >= 0 && static_cast<size_t>(o_intensity) + 4 > ps) o_intensity = -1;
        if (o_ring >= 0) {
            const size_t rsz = pointFieldSize(static_cast<uint8_t>(ring_type));
            if (rsz == 0 || static_cast<size_t>(o_ring) + rsz > ps) {
                o_ring = -1;
                ring_type = 0;
            }
        }
        if (o_time >= 0 && static_cast<size_t>(o_time) + 8 > ps) o_time = -1;
        const size_t packed_row = width * ps;
        if (msg.row_step < packed_row) return false;
        if (msg.data.size() < static_cast<size_t>(msg.row_step) * height) return false;
    } else if (width != 0 || height != 0) {
        return false;
    }
    if (width > 0 && height > 0 && msg.data.empty()) return false;
    out.valid = true;
    out.width = width;
    out.height = height;
    out.count = width * height;
    out.point_step = ps;
    out.row_step = msg.row_step;
    out.ox = ox;
    out.oy = oy;
    out.oz = oz;
    out.o_intensity = o_intensity;
    out.o_ring = o_ring;
    out.ring_type = ring_type;
    out.o_time = o_time;
    out.data = msg.data.data();
    return true;
}

// FLOAT64 timestamp 支持相对帧首的秒和与消息头同一时钟的绝对秒。
// 绝对秒必须先在 double 下减去帧首，再转 float，否则同帧时间会量化成一个数。
// 无法落入帧内的点不给自由空间证据，跟踪侧也不得用它去畸变。
inline float pointTimeMs(double seconds, double start, double period_ms) {
    if (!std::isfinite(seconds)) return NAN;
    if (!(period_ms > 0.)) return static_cast<float>(seconds * 1000.);
    constexpr double tol_ms = 0.001;
    double ms = seconds * 1000.;
    if (ms > period_ms + tol_ms && start > 0.) ms = (seconds - start) * 1000.;
    if (ms < -tol_ms || ms > period_ms + tol_ms) return NAN;
    return static_cast<float>(std::max(0., std::min(ms, period_ms)));
}

/// 取出全部点的坐标、线号和采样时间 (ms, 相对帧首)。
/// 没有逐点时间字段时不推导 (2026-12-27 评审): 前半的裁定是“驱动没有填逐点时间 → 不出自由证据”，
/// 所以这些束带 kBeamNoTime, 只支持命中。跟踪点云的去畸变照旧按方位角推导 (pointCloud2ToCore 自己的事)。
inline bool extractRawPoints(const sensor_msgs::PointCloud2& msg, double scan_period_ms,
                             std::vector<rosiwit_slam::RawPoint>& out) {
    const double frame_start = msg.header.stamp.toSec();
    out.clear();
    PointCloud2Layout layout;
    if (!parsePointCloud2Layout(msg, layout)) return false;
    const size_t n = layout.count;
    if (n == 0) return true;
    out.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const uint8_t* base = layout.pointAt(i);
        rosiwit_slam::RawPoint p;
        std::memcpy(&p.x, base + layout.ox, 4);
        std::memcpy(&p.y, base + layout.oy, 4);
        std::memcpy(&p.z, base + layout.oz, 4);
        if (layout.o_ring >= 0) {
            uint32_t ring = 0;
            switch (layout.ring_type) {
                case sensor_msgs::PointField::UINT8:  ring = *reinterpret_cast<const uint8_t*>(base + layout.o_ring); break;
                case sensor_msgs::PointField::INT8:   ring = static_cast<uint32_t>(*reinterpret_cast<const int8_t*>(base + layout.o_ring)); break;
                case sensor_msgs::PointField::UINT16: { uint16_t u = 0; std::memcpy(&u, base + layout.o_ring, 2); ring = u; break; }
                case sensor_msgs::PointField::INT16:  { int16_t u = 0; std::memcpy(&u, base + layout.o_ring, 2); ring = static_cast<uint32_t>(u); break; }
                case sensor_msgs::PointField::UINT32:
                case sensor_msgs::PointField::INT32:  { uint32_t u = 0; std::memcpy(&u, base + layout.o_ring, 4); ring = u; break; }
                default: ring = rosiwit_slam::kNoRing; break;
            }
            p.ring = ring >= rosiwit_slam::kNoRing ? rosiwit_slam::kNoRing : static_cast<uint16_t>(ring);
        }
        if (layout.o_time >= 0) {
            double t = 0.0;
            std::memcpy(&t, base + layout.o_time, 8);
            p.t_ms = pointTimeMs(t, frame_start, scan_period_ms);
        }
        // 没有逐点时间: t_ms 保持 NaN (RawPoint 的默认值), 这样的束只支持命中
        out.push_back(p);
    }
    return true;
}

}  // namespace rosiwit_slam_ros1
