// include/algorithms/localization/global/triangle_desc_global_localizer.h
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Eigen>
#include <pcl/point_cloud.h>

#include "algorithms/descriptor/triangle_descriptor.h"
#include "slam_core/i_global_localizer.h"

namespace rosiwit_slam {

/// 三角形描述子全局重定位 (STD/BTC 思路, 纯内存, 无落盘缓存).
///
/// - 建库: 按关键帧位姿从全局图裁视野 -> 关键点 -> 三角形描述子;
///   也支持只有全局图时用体素中心合成视野 (供 reloc_bench/无关键帧场景).
/// - 查询: 单帧扫描 -> 描述子 -> 形状匹配 -> 平移×yaw 投票 -> Top-K 位姿.
/// - 时序确认: tick() 每帧缓存一次地点观测, 连续 N 帧指向同一地点才输出候选。
///   这样不依赖里程计, 也不会把单帧的重复货架误锁当成重定位结果。
class TriangleDescGlobalLocalizer : public IGlobalLocalizer {
public:
    std::string name() const override { return "triangle_desc"; }

    void configure(const GlobalLocalizeConfig& cfg) override;
    bool setMap(const std::string& map_path, const CloudType::Ptr& global_map) override;
    bool setMapWithKeyframes(const std::string& map_path, const CloudType::Ptr& global_map,
                             const std::vector<LocalKeyframe>& keyframes) override;

    void tick(const CloudType::Ptr& scan, double time) override;
    bool localize(const CloudType::Ptr& scan, GlobalCandidate& out) override;
    int localizeTopK(const CloudType::Ptr& scan, int max_k,
                     std::vector<GlobalCandidate>& out) override;

    std::string memStatsJson() const override;

private:
    struct Place {
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
    };
    struct Database {
        std::vector<Place> places;
        std::vector<TriangleDescriptor> desc;
        std::vector<int> desc_place;   // 与 desc 对齐: 该描述子属于哪个 place
        std::unordered_map<uint64_t, std::vector<int>> index;
    };
    struct Frame {
        double time = 0.0;
        Eigen::Vector3d place = Eigen::Vector3d::Zero();
        bool has_place = false;
        std::vector<GlobalCandidate> cands;
    };

    bool buildFromCenters(const CloudType::Ptr& map,
                          const std::vector<Eigen::Vector3d>& centers);
    int query(const CloudType::Ptr& scan, std::vector<GlobalCandidate>& out,
              Eigen::Vector3d* place) const;
    std::shared_ptr<const Database> snapshot() const {
        std::lock_guard<std::mutex> lk(m_db_mu);
        return m_db;
    }

    GlobalLocalizeConfig m_cfg;
    TriangleRelocConfig m_tcfg;

    mutable std::mutex m_db_mu;
    std::shared_ptr<const Database> m_db;

    mutable std::mutex m_frame_mu;
    std::vector<Frame> m_frames;
    const void* m_last_tick_scan = nullptr;
    double m_last_tick_time = 0.0;
};

}  // namespace rosiwit_slam
