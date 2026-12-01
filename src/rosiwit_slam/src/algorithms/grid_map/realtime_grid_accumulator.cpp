// src/algorithms/grid_map/realtime_grid_accumulator.cpp
#include "algorithms/grid_map/realtime_grid_accumulator.h"

#include <algorithm>
#include <cmath>
#include <pcl/common/transforms.h>

namespace rosiwit_slam {

int64_t RealtimeGridAccumulator::keyOf(int32_t ix, int32_t iy) {
    return (static_cast<int64_t>(ix) << 32) | static_cast<int64_t>(static_cast<uint32_t>(iy));
}

void RealtimeGridAccumulator::configure(const Config& c) {
    std::lock_guard<std::mutex> lk(m_mu);
    m_cfg = c;
    if (m_cfg.resolution <= 0.0) m_cfg.resolution = 0.05;
    if (m_cfg.voxel <= 0.0) m_cfg.voxel = m_cfg.resolution;
}

void RealtimeGridAccumulator::setTransform(const Eigen::Matrix4f& T) {
    std::lock_guard<std::mutex> lk(m_mu);
    m_T = T;
}

void RealtimeGridAccumulator::reset() {
    std::lock_guard<std::mutex> lk(m_mu);
    m_cells.clear();
    m_have_bbox = false;
    m_minx = m_miny = m_maxx = m_maxy = 0;
    m_total_hits = 0;
    m_dropped = 0;
}

bool RealtimeGridAccumulator::empty() const {
    std::lock_guard<std::mutex> lk(m_mu);
    return m_cells.empty();
}

size_t RealtimeGridAccumulator::cellCount() const {
    std::lock_guard<std::mutex> lk(m_mu);
    return m_cells.size();
}

void RealtimeGridAccumulator::addCloud(const CloudType& cloud) {
    if (cloud.empty()) return;
    std::lock_guard<std::mutex> lk(m_mu);
    const double res = m_cfg.resolution;
    const double inv = 1.0 / res;
    // 喂入去重: 同一体素 (默认 0.1 m) 在多帧里反复出现时只算一次/帧 —— 单帧内部
    // 同一格子的几十个点没有额外信息 (占据是"格"级语义), 先去重能把 CPU 降 3~5 倍。
    const double vinv = 1.0 / std::max(m_cfg.voxel, res);
    std::unordered_map<int64_t, uint8_t> seen;
    seen.reserve(cloud.size() / 4 + 16);

    const bool identity = m_T.isApprox(Eigen::Matrix4f::Identity(), 1e-6f);
    for (const auto& p : cloud.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        double x = p.x, y = p.y, z = p.z;
        if (!identity) {
            const Eigen::Vector4f q(p.x, p.y, p.z, 1.0f);
            const Eigen::Vector4f w = m_T * q;
            x = w.x(); y = w.y(); z = w.z();
        }
        if (z < m_cfg.min_height || z > m_cfg.max_height) { ++m_dropped; continue; }
        const int64_t vk = keyOf(static_cast<int32_t>(std::floor(x * vinv)),
                                 static_cast<int32_t>(std::floor(y * vinv)));
        if (!seen.emplace(vk, 1).second) continue;

        const int32_t ix = static_cast<int32_t>(std::floor(x * inv));
        const int32_t iy = static_cast<int32_t>(std::floor(y * inv));
        Cell& c = m_cells[keyOf(ix, iy)];
        if (c.hits < 0xFFFF) ++c.hits;
        c.used = true;
        if (c.hits >= static_cast<uint16_t>(std::max(1, m_cfg.min_hits))) c.state = 1;
        ++m_total_hits;
        if (!m_have_bbox) {
            m_minx = m_maxx = ix;
            m_miny = m_maxy = iy;
            m_have_bbox = true;
        } else {
            m_minx = std::min(m_minx, ix);
            m_maxx = std::max(m_maxx, ix);
            m_miny = std::min(m_miny, iy);
            m_maxy = std::max(m_maxy, iy);
        }
    }
}

bool RealtimeGridAccumulator::build(GridInfo& out) const {
    std::lock_guard<std::mutex> lk(m_mu);
    if (m_cells.empty() || !m_have_bbox) return false;
    const int w = m_maxx - m_minx + 1;
    const int h = m_maxy - m_miny + 1;
    if (w <= 0 || h <= 0 || static_cast<int64_t>(w) * h > 60000000LL) return false;

    out.width = w;
    out.height = h;
    out.resolution = m_cfg.resolution;
    out.origin_x = static_cast<double>(m_minx) * m_cfg.resolution;
    out.origin_y = static_cast<double>(m_miny) * m_cfg.resolution;
    out.data.assign(static_cast<size_t>(w) * h, static_cast<int8_t>(-1));
    for (const auto& kv : m_cells) {
        const int32_t ix = static_cast<int32_t>(kv.first >> 32);
        const int32_t iy = static_cast<int32_t>(static_cast<uint32_t>(kv.first & 0xFFFFFFFFu));
        const int x = ix - m_minx;
        const int y = iy - m_miny;
        if (x < 0 || x >= w || y < 0 || y >= h) continue;
        const Cell& c = kv.second;
        out.data[static_cast<size_t>(y) * w + x] = c.state ? static_cast<int8_t>(100)
                                                          : static_cast<int8_t>(40);
    }
    return true;
}

}  // namespace rosiwit_slam
