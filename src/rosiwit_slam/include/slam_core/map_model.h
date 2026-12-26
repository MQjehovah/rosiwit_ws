// include/slam_core/map_model.h
#pragma once
#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "slam_core/slam_types.h"
#include "slam_core/map_evidence.h"

namespace rosiwit_slam {

/// 工作图元数据: 与点下标一一对齐 (meta[i] ↔ points[i])
///
/// 字段顺序: 状态位在前, 分数依次排在后面 (持久度 w、变化率 v)。以后再增加分数直接追加到末尾。
/// 注意带值的聚合初始化按这个顺序解释, 写 VoxelMeta{...} 时要写全。
struct VoxelMeta {
    uint8_t flags = 0;  // 状态位, 见下面常量
    float   w = 0.0f;   // 持久度 (float: 不把 0~255 的量化塞进语义); 0 = 未播种占位
    // 变化率 (0~1): 同一位置在相邻可信访问之间有多容易改变占空状态 (任务书 2.1、5.1)。
    // 是否已知由 flags 的占空状态位判断, 所以默认的 0.5 不表示"已知有一半会变"。
    float   v = 0.5f;

    // ---- flags 位 ----
    static constexpr uint8_t kStatic  = 0x01;   // 已确认静态结构 (w >= persistency_anchor)
    static constexpr uint8_t kDead    = 0x02;   // 判死 (w 降到 0, 射线穿过)
    static constexpr uint8_t kDynamic = 0x04;   // 瞬态 (未攒够计票)
    static constexpr uint8_t kNovel   = 0x08;   // 本会话新提交
    // 上次可信占空状态 (两位): 未知 / 上次为空 / 占据待复核 / 连续占据。
    // 进入 V 更新前, 后两态都解释为占据; 从待复核到已复核不算翻转。
    static constexpr uint8_t kOccStateMask = 0x30;
    static constexpr uint8_t kOccUnknown   = 0x00;
    static constexpr uint8_t kOccEmpty     = 0x10;
    static constexpr uint8_t kOccOccupied  = 0x20;
    static constexpr uint8_t kOccConfirmed = 0x30;
    static constexpr uint8_t kVolatile = 0x40;  // 确认易变 (带滞回), 与 kDynamic 分开
    static constexpr uint8_t kDrop    = 0x80;   // 落盘压缩标记: 该点不写进工作图 (临时态)
};

// 状态位的取值只有一份: 证据内核的常量与这里逐位相同 (编解码、资格谓词都在内核里)。
static_assert(VoxelMeta::kOccStateMask == map_evidence::kOccStateMask && VoxelMeta::kOccEmpty == map_evidence::kOccEmpty &&
              VoxelMeta::kOccOccupied == map_evidence::kOccOccupied && VoxelMeta::kOccConfirmed == map_evidence::kOccConfirmed &&
              VoxelMeta::kVolatile == map_evidence::kVolatileFlag && VoxelMeta::kNovel == map_evidence::kNovelFlag &&
              VoxelMeta::kDead == map_evidence::kDeadFlag && VoxelMeta::kDrop == map_evidence::kDropFlag,
              "VoxelMeta 与 map_evidence 的状态位取值必须相同");

/// 这个点现在能不能进匹配目标 (载图、运行期、重建、导出共用这一个判据, 任务书 5.2):
///   - w < map_evidence::kBaseMatchFloor (旧 64/255): 侵蚀掉或旧版未确认的点, 不进 (底图点也一样);
///   - 提交点 (kNovel) 且 w < commit_min_w: 没确认完, 不进;
///   - isolate_volatile (volatility_mode = apply) 时带 kVolatile 的点不进。
/// 两个量都是 0～1 刻度。commit_min_w <= 0: 提交点也只按历史口径。
/// 在线与重启后是同一个门 (W08): 运行期跌破门限的点同样退出, 见 OverlayMapMaintainer::refreshEligibilityLocked。
inline bool mapPointMatchable(const VoxelMeta& m, float commit_min_w, bool isolate_volatile = false) {
    return map_evidence::classify(m.flags, m.w, m.v, commit_min_w, map_evidence::kDefaultAnchorW,
                                  map_evidence::VParams{}, isolate_volatile, false) >= map_evidence::Eligibility::Matchable;
}

struct MapModel;
using MapModelPtr = std::shared_ptr<MapModel>;
struct WorkingMapLoadResult;   // 定义在 algorithms/map_store/working_map_io.h

/// 统一地图模型 (2026-11-30):///   points[i]  —— 几何 + intensity(反射率) + 法向/曲率   (标准 pcl 点类型, 生态不变)
///   meta[i]    —— w(持久度, float) + flags(状态位) + v(变化率, float)   (与 points 下标一一对齐)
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

    // ---- 文件边界: 三代格式自动识别 (见 working_map_io.h), 只写 U2 ----
    /// 载入工作图。失败时清空模型并返回 false, 格式与原因在 info 里; 原文件不变。
    bool load(const std::string& path, WorkingMapLoadResult* info = nullptr);
    /// 写出 U2。空的、点与 meta 数量不符的、含非法值的模型拒绝写出, 原因在 error 里。
    bool save(const std::string& path, std::string* error = nullptr) const;
};

}  // namespace rosiwit_slam
