// include/algorithms/map_store/working_map_io.h
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

/// 工作图元数据: 与点下标一一对齐 (meta[i] ↔ points[i])
struct VoxelMeta {
    float   w = 0.0f;   // 持久度
    uint8_t flags = 0;  // static / dead / dynamic / novel
};

/// 工作图文件格式 (2026-11-30):
///   x y z intensity normal_x normal_y normal_z curvature w flags
///   intensity = 反射率, w = 持久度 (FLOAT32), flags = 状态位 (UINT8)
///
/// 旧格式 (只有 intensity, 且 intensity 表示 w) 由 loadWorkingMap 自动识别:
/// 判定依据 = PCD 头里有没有 `w` 字段。旧图按 w=intensity 读入, intensity 置 0
/// (反射率不可恢复), 由调用方决定是否重写为新格式。
struct WorkingMapLoadResult {
    bool legacy = false;        // true = 旧格式 (intensity 当 w 用)
    std::size_t points = 0;
    std::size_t finite = 0;
};

bool loadWorkingMap(const std::string& path, CloudType& points,
                    std::vector<VoxelMeta>& meta, WorkingMapLoadResult* info = nullptr);

bool saveWorkingMap(const std::string& path, const CloudType& points,
                    const std::vector<VoxelMeta>& meta);

}  // namespace rosiwit_slam
