// ============================================================================
// debug_state.h — /slam/debug/state 顶层文档的组装 (纯计算, 无 ROS)
//
// 2026-12-06: 取代 /slam/debug/loc_stats (一行压缩 JSON, 键名缩写, 布尔 0/1, 状态是数字)。
// 结构见 docs/superpowers/specs/2026-12-06-slam-debug-state-design.md:
//   stamp / mode / map / tracking (跟踪线程最近一秒) / features (接口层开关) / config (生效的配置)
//   + 核心给的整块 (SlamPipeline::debugStatsJson(): localization / mapping) 并进来。
// 调用方 (Ros1SlamInterface) 只负责收集输入, 不拼字符串。
// ============================================================================
#pragma once

#include <string>
#include <vector>

#include "engine/site_config.h"
#include "engine/tracking_health.h"
#include "slam_core/debug_json.h"

namespace rosiwit_slam_ros1 {

/// 生成 /slam/debug/state 所需的全部输入
struct DebugStateInputs {
    double stamp = 0.0;                       // ROS 时间 (秒)
    std::string mode;                         // idle | mapping | localization (核心流水线模式)
    std::string map;                          // 当前地图名

    bool have_tracking = false;               // 跟踪线程还没结算过第一个窗口时为 false (省略 tracking 段)
    TrackingWindow tracking;                  // 跟踪线程最近一秒的情况
    size_t tracking_capacity = 0;             // 输入队列容量
    bool tracking_overloaded = false;

    std::string elevator_2d;                  // none | amcl (空 = none)
    bool absolute = false;                    // 绝对约束 (反光板 / 2D 激光 / UWB)
    bool visual_odom = false;

    std::string factory_config;               // 出厂默认 (包里的 default.yaml 或 ~config_file)
    std::string site_config_location;         // 参数 ~site_config (文件或目录)
    SiteConfigReport site;                    // 现场配置的加载情况
    std::string effective_config;             // 实际读的文件

    std::string core_json;                    // SlamPipeline::debugStatsJson() 的整块
};

/// 生成完整的文档 (带格式)。任何输入都不会让它产生非法 JSON:
/// 核心给的块解析不了时, 输出一条 "core_error" 说明, 顶层照常合法。
inline std::string buildDebugStateJson(const DebugStateInputs& in) {
    rosiwit_slam::JsonWriter w;
    w.beginObject();
    w.num("stamp", in.stamp, 3);
    w.str("mode", in.mode);
    w.str("map", in.map);

    if (in.have_tracking) {
        const TrackingWindow& t = in.tracking;
        w.beginObject("tracking");
        w.boolean("overloaded", in.tracking_overloaded);
        w.integer("dropped_frames", static_cast<long long>(t.dropped));
        w.integer("backlog", static_cast<long long>(t.pending));
        w.integer("backlog_capacity", static_cast<long long>(in.tracking_capacity));
        w.integer("backlog_peak", static_cast<long long>(t.peak));
        w.num("core_lock_wait_ms", t.wait_ms_sum);             // 别的线程占着核心锁的时间
        w.num("core_lock_wait_ms_max", t.wait_ms_max);
        w.num("busy_ms", t.busy_ms_sum);                       // 处理耗时 (含被抢占)
        w.num("busy_ms_max", t.busy_ms_max);
        w.num("cpu_ms", t.cpu_ms);                             // 本线程真正用到的 CPU
        w.integer("imu_processed", static_cast<long long>(t.imu));
        w.integer("lidar_processed", static_cast<long long>(t.lidar));
        w.endObject();
    }

    w.beginObject("features");
    w.str("elevator_2d", in.elevator_2d.empty() ? "none" : in.elevator_2d);
    w.boolean("absolute", in.absolute);
    w.boolean("visual_odom", in.visual_odom);
    w.endObject();

    const char* siteState = in.site.state == SiteConfigReport::State::Applied ? "applied"
                          : in.site.state == SiteConfigReport::State::Invalid ? "invalid" : "none";
    if (!in.factory_config.empty() || in.site.state != SiteConfigReport::State::None ||
        !in.effective_config.empty()) {
        w.beginObject("config");
        w.str("factory_defaults", in.factory_config);
        w.str("site_config_location", in.site_config_location);
        w.str("site_state", siteState);
        if (!in.site.path.empty()) w.str("site_file", in.site.path);
        w.integer("overrides_applied", in.site.applied);
        if (!in.site.unknownKeys.empty()) {
            w.beginArray("unknown_keys");                      // 出厂默认里没有的键 (可能有拼写错误)
            for (const auto& k : in.site.unknownKeys) w.value(k);
            w.endArray();
        }
        if (!in.site.rejected.empty()) {
            w.beginArray("rejected_keys");                     // 类型不相容、没有应用的键
            for (const auto& k : in.site.rejected) w.value(k);
            w.endArray();
        }
        if (!in.site.ignored.empty()) {
            w.beginArray("ignored_files");                     // 同目录下被忽略的其它候选文件
            for (const auto& k : in.site.ignored) w.value(k);
            w.endArray();
        }
        if (!in.site.error.empty()) w.str("error", in.site.error);
        if (!in.effective_config.empty()) w.str("effective_config", in.effective_config);
        w.endObject();
    }

    // 核心 (SlamPipeline::debugStatsJson) 给的整块: 取它的成员并进顶层文档
    if (!in.core_json.empty()) {
        std::string frag;
        if (rosiwit_slam::reindentJson(in.core_json, w.memberLevel() - 1, true, frag)) {
            w.rawMembers(frag);
        } else {
            w.str("core_error", "unparseable stats from core");
        }
    }

    w.endObject();
    return w.str();
}

}  // namespace rosiwit_slam_ros1
