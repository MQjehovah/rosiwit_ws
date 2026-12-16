#pragma once
#include "slam_core/slam_types.h"
#include "slam_core/pipeline_types.h"
#include "slam_core/i_grid_map_generator.h"
#include <vector>
#include <cstdint>

namespace rosiwit_slam {

class IMapManager {
public:
    virtual ~IMapManager() = default;
    virtual bool init(const std::string& config_path) = 0;
    virtual bool saveMap(const std::string& name) = 0;
    virtual bool loadMap(const std::string& name) = 0;
    /// 多会话地图融合（默认不支持）。
    virtual bool appendMap(const std::string& /*name*/) { return false; }
    virtual bool getGlobalMap(PointVec& out) = 0;
    virtual bool addSubMap(const KeyFrame& kf) = 0;
    /// 地图版本号: 只有关键帧/后端优化改变地图时才递增, 供 /map 事件驱动发布.
    virtual uint64_t getRevision() const { return 0; }

    // 后端位姿图优化完成回调: corrected 为与 addSubMap 交付顺序一致的关键帧修正位姿
    // (只覆盖已交付后端的关键帧). 地图管理器据此用修正位姿重建全局地图, 使回环优化
    // 真正作用到地图上("叠图被拉回"). 默认空实现.
    virtual bool onBackendOptimized(const std::vector<PoseStamped>& /*corrected*/,
                                    bool /*final_pass*/ = false) { return true; }

    // 最近一次优化得到的"前沿锚点" A = G_last * P_last^{-1}: 新的原始位姿 R 应用
    // A∘R 即为其在修正坐标系下的位姿(与最新修正关键帧连续). 默认返回 false.
    virtual bool getCorrectionAnchor(PoseStamped& /*out*/) { return false; }

    // 栅格地图操作 (默认空实现, 由 PcdMapManager 覆写)
    virtual bool saveGridMap(const std::string& /*pgm_path*/, const std::string& /*yaml_path*/, double /*resolution*/) { return false; }
    virtual bool generateGridMap(double /*resolution*/) { return false; }
    /// 与最终 map.pgm 完全相同的流程出一张栅格 (不写盘) -- 实时 /map 用
    virtual bool buildFinalGridLike(double /*resolution*/, GridInfo& /*out*/) { return false; }
    virtual void unlockForMapping() {}
    virtual bool requestRealtimeGrid(double /*resolution*/) { return false; }
    /// 取最近一次完成的栅格。按共享指针交付**不可变快照** (O(1), 不拷贝整图):
    /// 调用方拿到的对象在后续重建中不会被改写, 出锁后仍可安全使用。
    virtual bool pollRealtimeGrid(std::shared_ptr<const GridInfo>& /*out*/) { return false; }
    /// 扩展建图: 会话系 -> 地图系 的变换 (出栅格前应用)。不与其他地图操作争锁。
    virtual void setGridTransform(const Eigen::Affine3d& /*T*/) {}
    /// 扩展建图: 会话系 -> 地图系 的变换 (出栅格前应用, 否则栅格与 scan/位姿对不上)
    virtual GridInfo getGridInfo() const { return {}; }
    // 运行时切换栅格生成策略 (GridMapFactory 注册名)
    virtual bool setGridMapGenerator(const std::string& /*name*/) { return false; }
    /// [可选] 导出全量建图数据 (逐帧观测 origin+cloud + 全局点云 + meta),
    /// 供离线重新生成 pcd/pgm/xzmap, 不需要重跑建图.
    virtual bool dumpMapData(const std::string& /*dir*/) { return false; }

    // ---- 扩展建图 (App 的 update_map_operation) ----
    /// 逐帧观测快照 (射线证据); 合并旧图/新会话时需要连同观测一起搬.
    virtual bool getObservations(std::vector<Observation>& /*out*/) { return false; }
    /// 用合并后的点云+观测替换当前地图 (关键帧由调用方另行合并).
    virtual bool replaceMap(const CloudType::Ptr& /*cloud*/,
                            const std::vector<Observation>& /*obs*/) { return false; }
    /// 用给定点云生成栅格 (不改内部状态): 扩图预览时点云已变换到旧图坐标系.
    /// 用给定点云生成 2D 栅格 (不改内部状态): 扩图预览时点云已变换到旧图坐标系。
    /// use_prior_grid: 是否叠加旧图栅格 (最终图要; 实时预览关掉省时间)。
    virtual bool generateGridFromCloud(const CloudType::Ptr& /*cloud*/, double /*resolution*/,
                                       GridInfo& /*out*/, bool /*final_quality*/ = false,
                                       bool /*use_prior_grid*/ = true) {
        return false;
    }
    /// 旧图 2D 栅格: 扩展建图出栅格时用它补回旧区域 (射线证据只覆盖新会话)。
    virtual bool setPriorGrid(const GridInfo& /*grid*/) { return false; }
};

} // namespace rosiwit_slam
