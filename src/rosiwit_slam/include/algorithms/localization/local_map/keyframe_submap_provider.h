// include/algorithms/localization/local_map/keyframe_submap_provider.h
#pragma once
#include <array>
#include <cstdint>
#include <vector>
#include <unordered_map>
#include <pcl/kdtree/kdtree_flann.h>
#include "slam_core/i_local_map_provider.h"

namespace rosiwit_slam {

/// 关键帧子图提供者: 以关键帧位姿建立 KD-tree, 按当前位姿取最近 K 帧(受半径约束)
/// 的点云并集作为配准目标. 相比体素半径切片, 每帧是"该视角的完整扫描", 结构更
/// 完整. 关键帧来源: setKeyframes() 注入 (如由 map.xzmap 载入); 若未注入, 则退化为
/// 用全局地图按 cell_size 分块合成"虚拟关键帧", 保证开箱可用.
class KeyframeSubmapProvider : public ILocalMapProvider {
public:
    std::string name() const override { return "keyframe_submap"; }
    void configure(const LocalMapConfig& cfg) override { m_cfg = cfg; }
    void setMap(const std::string& map_path, const CloudType::Ptr& global_map) override;
    /// 统一地图模型: 兜底分块要知道每个点的 w (过滤未确认的新结构)
    void setModel(const std::string& map_path, const MapModelPtr& model) override;
    std::string memStatsJson() const override;
    void setKeyframes(const std::vector<LocalKeyframe>& keyframes) override;
    CloudType::Ptr getLocalMap(const PoseStamped& pose) override;
    /// 带权重版本: w 与返回点云同 index (来自 MapModel::meta)
    CloudType::Ptr getLocalMap(const PoseStamped& pose, std::vector<float>& w) override;
    void setWorkingVoxel(double voxel) override { m_leaf = voxel > 0 ? voxel : .3; m_use_ledger = true; }
    void upsertWorldPoint(const PointType& p, float w, double voxel) override;
    void addWorldPoint(float x, float y, float z, float w) override;
    // A removal shadows every historical keyframe containing that bin.
    void removeWorldPoint(float x, float y, float z, double voxel) override;

private:
    struct Kf {
        PoseStamped pose;      // world
        // 2026-11-29 内存: 关键帧世界系点云用 PointXYZ (16B/点, 只存 xyz)。
        // 2026-12-02 (w 唯一真源): w 不再塞进 intensity, 而是与 world 同 index 的
        // 并行数组 —— 配准器按"点 + w"两条通道收, w_support 才可能非 0。
        pcl::PointCloud<pcl::PointXYZ>::Ptr world;
        std::vector<float> w;
        // Q7 unit normals for independent verification. Unknown normals stay zero.
        std::vector<std::array<int8_t, 3>> normals;
    };
    struct Edit {
        float x = 0, y = 0, z = 0, w = 0;
        std::array<int8_t,3> normal{};
    };
    std::unordered_map<int64_t, Edit> m_edits;
    bool m_use_ledger = false;
    double m_leaf = .3;
    int64_t bin(float x, float y, float z) const;
    void buildFromMapFallback();
    void buildPoseTree();

    LocalMapConfig m_cfg;
    CloudType::Ptr m_map;
    MapModelPtr m_model;   // setModel 注入: 兜底分块按 meta[i].w 过滤
    std::vector<Kf> m_kfs;
    CloudType::Ptr m_pose_cloud;
    pcl::KdTreeFLANN<PointType> m_pose_kdtree;
    bool m_pose_tree_ready = false;
    bool m_have_injected = false;
};

} // namespace rosiwit_slam
