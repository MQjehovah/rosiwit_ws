// include/algorithms/map_store/pcd_map_store.h
#pragma once
#include <unordered_set>
#include <pcl/kdtree/kdtree_flann.h>
#include "slam_core/i_map_store.h"

namespace rosiwit_slam {

/// 点云 + KD 树 存储 (等价现状). 精确近邻/半径查询.
class PcdMapStore : public IMapStore {
public:
    explicit PcdMapStore(double leaf = 0.0) : m_leaf(leaf) {}

    std::string name() const override { return "pcd"; }
    bool buildFromCloud(const CloudType::Ptr& cloud) override;
    /// 接管一份**已经过滤好**的点云 (不拷贝). 载图路径专用: map_adapter 刚建好的
    /// 点云直接交给 store, 省掉一次整图 124 MB 的拷贝 (2026-11-29 内存优化)。
    /// 调用方交出所有权后不得再写这份点云。
    bool adoptCloud(const CloudType::Ptr& cloud);
    CloudType::Ptr queryRadius(const Eigen::Vector3d& center, double radius) const override;
    int nearestK(const PointType& query, int k,
                 std::vector<PointType>& points, std::vector<float>& sqdists) const override;
    double nearestDist2(const PointType& query) const override;
    VoxelStats statsAt(const Eigen::Vector3d& p, double radius) const override;
    bool groundAt(double x, double y, double& z, Eigen::Vector3d& normal) const override;
    void insert(const CloudType::Ptr& world_points, double time = -1.0) override;
    void erase(const CloudType::Ptr& world_points) override;
    uint64_t revision() const override { return m_rev; }
    size_t size() const override { return m_cloud ? m_cloud->size() : 0; }
    bool save(const std::string& path) const override;
    bool load(const std::string& path) override;
    /// 全量点云快照 (MapData 导出用). 返回副本, 不暴露内部 m_cloud.
    CloudType::Ptr exportCloud() const override;

private:
    void ensureTree() const;
    int64_t voxelKey(const PointType& p) const;

    double m_leaf = 0.0;   // >0: erase 时按体素匹配
    CloudType::Ptr m_cloud;
    mutable pcl::KdTreeFLANN<PointType> m_kdt;
    mutable bool m_dirty = true;
    uint64_t m_rev = 0;
};

} // namespace rosiwit_slam
