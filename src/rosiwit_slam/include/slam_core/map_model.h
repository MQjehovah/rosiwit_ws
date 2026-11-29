// include/slam_core/map_model.h
#pragma once
#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

/// 工作图元数据: 与点下标一一对齐 (meta[i] ↔ points[i])
struct VoxelMeta {
    float   w = 0.0f;   // 持久度 (float: 不把 0~255 的量化塞进语义)
    uint8_t flags = 0;  // 状态位, 见下面常量

    // ---- flags 位 ----
    static constexpr uint8_t kStatic  = 0x01;   // 已确认静态结构 (w >= persistency_anchor)
    static constexpr uint8_t kDead    = 0x02;   // 判死 (w 降到 0, 射线穿过)
    static constexpr uint8_t kDynamic = 0x04;   // 瞬态 (未攒够计票)
    static constexpr uint8_t kNovel   = 0x08;   // 本会话新提交
    static constexpr uint8_t kDrop    = 0x80;   // 落盘压缩标记: 该点不写进工作图 (临时态)
};

struct MapModel;
using MapModelPtr = std::shared_ptr<MapModel>;

/// 统一地图模型 (2026-11-30):///   points[i]  —— 几何 + intensity(反射率) + 法向/曲率   (标准 pcl 点类型, 生态不变)
///   meta[i]    —— w(持久度, float) + flags(状态位)      (与 points 下标一一对齐)
///
/// 为什么不下沉到点类型里: 扫描帧/关键帧只需要 xyz(+法向), 让它们背 8 字节的 w 是浪费;
/// 而地图点需要 w 且必须与点同序。所以 w 放在平行数组里, 只在"地图"这一层存在。
///
/// 不变式: points->size() == meta.size() (所有写入口都走 push()/syncMeta())。
struct MapModel {
    CloudType::Ptr points;
    std::vector<VoxelMeta> meta;

    MapModel() : points(new CloudType()) {}
    explicit MapModel(const CloudType::Ptr& cloud) : points(cloud) { syncMeta(); }

    size_t size() const { return points ? points->size() : 0; }
    bool empty() const { return size() == 0; }
    /// 不变式自检: 下标对齐
    bool aligned() const { return size() == meta.size(); }

    /// 让 meta 与 points 等长 (新点补 fill; 多出的截掉)。载图后/外部改过 points 后调用。
    void syncMeta(const VoxelMeta& fill = VoxelMeta{});

    /// 追加一个点: points 与 meta 一起长, 不会出现只有点没有 w 的中间态。
    void push(const PointType& p, const VoxelMeta& m);
    /// 追加一个点 (w 单给, flags=0)
    void push(const PointType& p, float w) {
        VoxelMeta m;
        m.w = w;
        push(p, m);
    }

    void clear();
    void reserve(size_t n);

    /// 派生: "intensity = w" 的视图 (兼容仍按 intensity 读 w 的在线模块)。
    /// 返回**副本**, 绝不改本模型; 只用于局部/整图的对外导出。
    CloudType::Ptr toWeightedCloud() const;

    /// 深拷贝 (points 与 meta 都拷)。注意: 拷贝构造/赋值是**浅**拷贝 points,
    /// 需要独立副本时用 clone()。
    MapModelPtr clone() const;

    /// 按 meta 过滤: 丢掉 w < min_w 的点 (新结构确认门)。返回新模型。
    std::shared_ptr<MapModel> filterMinWeight(float min_w) const;

    /// 体素降采样 (每体素保留首个点, 与管道既有 voxelDownsample 同口径):
    /// points 与 meta 同步搬迁, 下标仍对齐。
    MapModelPtr downsampleVoxel(float voxel) const;

    /// 去掉 overlay 半径内的点 (叠加处由 overlay 点取代); 原地修改, meta 同步。
    void suppressNear(const CloudType& overlay, double radius);

    // ---- 文件边界 (新格式: intensity=反射率 + w/flags; 旧格式自动识别) ----
    /// legacy 为 true 时表示读的是旧图 (intensity 曾承载 w), 调用方可据此重写为新格式。
    bool load(const std::string& path, bool* legacy = nullptr);
    bool save(const std::string& path) const;
};

}  // namespace rosiwit_slam
