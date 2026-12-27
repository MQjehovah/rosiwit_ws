// include/algorithms/map_store/working_map_io.h
//
// 工作图文件 map.overlay.pcd 的读写（2026-11-30 建立；2026-12-26 升级到 U2，任务书 3.1）。
//
// 三代格式，按 PCD 头里的字段名和类型识别，不按 W 的数值大小猜：
//   L0  x y z intensity normal_x normal_y normal_z curvature                  intensity 承载 0～255 的 W
//   L1  以上 + w(FLOAT32) flags(UINT8)                                         w 是 0～255
//   U2  以上 + v(FLOAT32) wm_version(UINT8，每个点都是 2)                        w、v 都是 0～1
// 内存里的 W 始终是 0～1：L0 / L1 读入时除以 255 并标记待重写；只有 U2 原样读。
// 认不出的文件（只带部分新字段、类型不符、版本混用或未知）拒绝加载，原文件不变。
//
// loadWorkingMap 只对 workingMapPath(...) 的文件调用：原始底图 map.pcd 的字段与 L0 相同，
// 传进来会被当成 L0（反射率被读成 W）。
#pragma once
#include <cstddef>
#include <string>
#include <vector>

#include "slam_core/map_model.h"
#include "slam_core/slam_types.h"

namespace rosiwit_slam {

/// 工作图文件的三代格式。
enum class WorkingMapFormat {
    IntensityWeight = 0,   ///< L0：intensity 承载 0～255 的 W
    FloatW = 1,            ///< L1：float w（0～255）+ flags
    U2 = 2,                ///< float w + float v + uint8 flags + uint8 wm_version（全为 2）
    Unsupported = 99,      ///< 认不出
};

enum class WorkingMapStatus {
    Ok,            ///< 读入成功
    NotFound,      ///< 文件不存在
    Unreadable,    ///< 文件在但读不了（不是 PCD、损坏）
    Unsupported,   ///< 字段不齐、类型不符、只带部分新字段、版本混用或未知
    Invalid,       ///< W 非法：整份拒绝，不按新底图补种
    Empty,         ///< 读入后没有有效的点（文件为空，或全是死亡记录）
};

struct WorkingMapLoadResult {
    WorkingMapFormat format = WorkingMapFormat::Unsupported;
    WorkingMapStatus status = WorkingMapStatus::NotFound;
    bool needs_rewrite = false;   ///< 读入 L0 或 L1 成功：下一个允许保存的时间点升级成 U2
    bool legacy = false;          ///< 兼容输出：format == IntensityWeight
    std::size_t points = 0;       ///< 文件里的点数
    std::size_t kept = 0;         ///< 剔除死亡记录后保留的点数（= points.size()）
    std::size_t finite = 0;       ///< 文件里坐标有限的点数
    std::size_t bad_v = 0;        ///< V 非法、被置成未知（0.5）的点数
    std::string detail;           ///< 失败时的字段或原因
};

/// 读工作图。三种行为：
///   - L0 / L1：W 除以 255，L0 的 intensity 置 0（反射率不可恢复），L1 的反射率、法向、标志原样，
///     新增的状态位与易变标记清零，v 取未知（0.5）。
///   - U2：原样读。V 非法只把该点降级成未知并计数；W 非法则整份拒绝。
///   - 坐标非有限、w <= 0、带 kDead 或 kDrop 的记录读入时剔除，防止重启后复活。
/// 失败时输出清空、返回 false，原文件不变。
bool loadWorkingMap(const std::string& path, CloudType& points, std::vector<VoxelMeta>& meta,
                    WorkingMapLoadResult* info = nullptr);

/// 写工作图（U2）。空的、点与 meta 数量不符的、坐标或 W 非法的模型拒绝写出，不留半截文件。
/// meta 里 V 非法的点按未知写出（0.5，清除占空状态，保留易变隔离）。
bool saveWorkingMap(const std::string& path, const CloudType& points,
                    const std::vector<VoxelMeta>& meta, std::string* error = nullptr);

}  // namespace rosiwit_slam
