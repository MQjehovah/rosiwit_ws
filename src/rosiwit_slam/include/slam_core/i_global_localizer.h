// include/slam_core/i_global_localizer.h
#pragma once
#include <string>
#include <vector>
#include "slam_core/localization_stage_types.h"

namespace rosiwit_slam {

/// 全局重定位候选
struct GlobalCandidate {
    PoseStamped pose;      // 全局位姿
    double score = 0.0;    // 打分(越大越好)
    int    id = -1;        // 匹配的关键帧 id
};

/// 全局重定位器: 无初值时在全图找回位姿(冷启动/丢失恢复).
class IGlobalLocalizer {
public:
    virtual ~IGlobalLocalizer() = default;

    virtual std::string name() const = 0;

    virtual bool init(const std::string& /*config_path*/) { return true; }

    /// @param map_path 全局地图路径(用于加载描述子库)
    /// @param global_map 全局点云
    virtual bool setMap(const std::string& map_path, const CloudType::Ptr& global_map) = 0;

    /// 带关键帧的建库入口: ScanContext 这类"地点描述子"库需要关键帧(位姿 + 本体系点云)
    /// 才能在本地现场建库; 默认忽略关键帧, 退化为 setMap.
    virtual bool setMapWithKeyframes(const std::string& map_path,
                                     const CloudType::Ptr& global_map,
                                     const std::vector<LocalKeyframe>& /*keyframes*/) {
        return setMap(map_path, global_map);
    }

    /// 每帧轻量 tick: 供需要"连续多帧一致"的地点识别器缓存描述子 (默认 no-op).
    /// 只在未定位 (INIT/LOST) 时由 pipeline 调用, 现有 localizer 无需实现.
    virtual void tick(const CloudType::Ptr& /*scan*/, double /*time*/) {}

    /// 尝试定位单帧; 命中返回 true 并填充 out
    virtual bool localize(const CloudType::Ptr& scan, GlobalCandidate& out) = 0;

    /// 多候选定位: 返回 Top-K 候选(按分数降序). 默认实现退化为单候选.
    virtual int localizeTopK(const CloudType::Ptr& scan, int /*max_k*/,
                             std::vector<GlobalCandidate>& out) {
        GlobalCandidate c;
        if (localize(scan, c)) { out.assign(1, c); return 1; }
        out.clear();
        return 0;
    }

    /// lifelong: 用叠加层(环境变化)刷新内部地图/索引, 使全局重定位不失效. 默认无操作.
    virtual void updateEnvironment(const CloudType::Ptr& /*overlay*/) {}

    virtual void configure(const GlobalLocalizeConfig& /*cfg*/) {}

    /// 内存归因 (诊断, 2026-11-30): JSON 片段, 不带外层花括号
    virtual std::string memStatsJson() const { return "{}"; }
};

} // namespace rosiwit_slam
