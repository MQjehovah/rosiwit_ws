// include/algorithms/localization/local_map/radius_submap_provider.h
#pragma once
#include <unordered_map>
#include <cstdint>
#include "slam_core/i_local_map_provider.h"

namespace rosiwit_slam {

/// 半径子图提供者: 按当前位姿从**点云存储**(KD-tree)直接半径查询局部地图。
/// 2026-11-29 内存优化:
///   - 不再自己降采样拷贝一份全图 (setMap 只记指针), 也不再建 cell 分块哈希;
///   - 目标点云直接从 PcdMapStore 的 KD-tree 半径搜索得到, 与整图共享同一份数据。
/// 未注入 store 时才退回老的 cell 分块实现 (兼容旧配置/测试)。
class RadiusSubmapProvider : public ILocalMapProvider {
public:
    std::string name() const override { return "radius_submap"; }
    void configure(const LocalMapConfig& cfg) override { m_cfg = cfg; }
    void setMap(const std::string& map_path, const CloudType::Ptr& global_map) override;
    void setStore(IMapStore* store) override { m_store = store; }
    CloudType::Ptr getLocalMap(const PoseStamped& pose) override;

private:
    static int64_t cellKey(int cx, int cy, int cz);
    CloudType::Ptr getLocalMapFromCells(const PoseStamped& pose);

    LocalMapConfig m_cfg;
    const IMapStore* m_store = nullptr;   // 非拥有: 由 pipeline 持有并保证生命周期
    CloudType::Ptr m_map;
    double m_voxel = 0.3;         // 建块前降采样 (仅 cell 回退路径用)
    double m_cell = 10.0;         // 单元边长(m)
    std::unordered_map<int64_t, CloudType::Ptr> m_cells;
};

} // namespace rosiwit_slam
