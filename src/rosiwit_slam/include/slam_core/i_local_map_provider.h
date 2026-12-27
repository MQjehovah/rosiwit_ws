// include/slam_core/i_local_map_provider.h
#pragma once
#include <string>
#include <vector>
#include "slam_core/localization_stage_types.h"
#include "slam_core/map_model.h"

namespace rosiwit_slam {

class IMapStore;

/// 局部地图提供者: 依据当前位姿给出用于配准的目标点云.
/// 全图(global) / 半径子图(radius_submap) / 关键帧子图(keyframe_submap) 等.
class ILocalMapProvider {
public:
    virtual ~ILocalMapProvider() = default;

    virtual std::string name() const = 0;

    virtual bool init(const std::string& /*config_path*/) { return true; }

    /// 载入全局地图 (构建索引/缓存); map_path 供需要读取伴生文件(如 .xzmap)的实现使用
    virtual void setMap(const std::string& map_path, const CloudType::Ptr& global_map) = 0;

    /// 载入**统一地图模型** (点云 + 下标对齐 meta[w])。需要 w 的实现覆写它
    /// (例如关键帧兜底按 w 过滤); 默认退化成 setMap(map_path, model->points)。
    virtual void setModel(const std::string& map_path, const MapModelPtr& model) {
        setMap(map_path, model ? model->points : CloudType::Ptr());
    }

    /// 注入关键帧 (body->world 位姿 + 机体系点云); 默认无操作
    virtual void setKeyframes(const std::vector<LocalKeyframe>& /*keyframes*/) {}

    /// 返回位姿附近的局部地图
    virtual CloudType::Ptr getLocalMap(const PoseStamped& pose) = 0;
    /// 带权重版本: w 与返回点云**同 index** (w 的唯一真源是 MapModel::meta)。
    /// 默认实现不提供 w (返回空), 此时 w_support 保持未填 (-1), 锚定判据跳过。
    virtual CloudType::Ptr getLocalMap(const PoseStamped& pose, std::vector<float>& w) {
        w.clear();
        return getLocalMap(pose);
    }
    /// 注入点云存储 (radius_submap 等实现直接按半径查询, 不再自己拷贝一份全图)
    virtual void setStore(IMapStore* /*store*/) {}
    /// w-map: **已确认**的新结构进分块缓存 (维护器的资格通知, 流水线在帧边界转交; 2026-12-27 之前是
    /// 持有模型锁时调用的 commit sink; 默认无操作)
    virtual void addWorldPoint(float /*x*/, float /*y*/, float /*z*/, float /*w*/) {}
    virtual void upsertWorldPoint(const PointType& p, float w, double /*voxel*/) {
        addWorldPoint(p.x,p.y,p.z,w);
    }
    virtual void setWorkingVoxel(double /*voxel*/) {}
    /// 资格下降 (2026-12-27, 任务书第 6 节: 升降级必须双向传播): 这个位置的点退出局部地图。
    virtual void removeWorldPoint(float /*x*/, float /*y*/, float /*z*/, double /*voxel*/) {}

    virtual void configure(const LocalMapConfig& /*cfg*/) {}

    /// 内存归因 (诊断, 2026-11-30): JSON 片段, 不带外层花括号
    virtual std::string memStatsJson() const { return "{}"; }
};

} // namespace rosiwit_slam

