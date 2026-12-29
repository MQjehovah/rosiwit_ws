// ============================================================================
// cloud_publisher.cpp — 兼容层的点云 / 栅格输出
//
// 单一职责: 把核心输出变成 legacy 话题 (scan_f_map / curr_scan_point /
// mapping_path / global_map / global_grid_map / /map)。
// 输入回调在 subscribers.cpp; 位姿/健康在 pose_publisher.cpp。
// ============================================================================
#include "ros1_slam_interface.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sys/stat.h>
#include <sys/types.h>

#include <pcl_conversions/pcl_conversions.h>
#include <ros/package.h>
#include <yaml-cpp/yaml.h>

#include <opencv2/opencv.hpp>

#include "convert.h"
#include "internal.h"
#include "map_adapter.h"

using namespace rosiwit_slam;
using namespace rosiwit_slam_ros1::interface_internal;

namespace rosiwit_slam_ros1 {





// ---------------------------------------------------------------- 定时器

void Ros1SlamInterface::timerPublishLocalCloudAndSubmap(const ros::TimerEvent&) {
    startPub();   // legacy.cpp:834
}
void Ros1SlamInterface::timerPublishRealtimeGridMap(const ros::TimerEvent&) {
    // 只触发: 栅格->OccupancyGrid 的转换在 cpu lane, publish 在输出线程
    if (slam_mode_ == SlamMode::MAPPING) scheduleGridJob();   // legacy.cpp:836-838
}

// ---------------------------------------------------------------- 0.1s 分发

void Ros1SlamInterface::startPub() {
    updateModeFromCore();   // 核心是模式的唯一权威

    // 切图装载期间核心会长时间持有 core_mu_ (解析+装图可达数十秒): 此时 startPub 里任何
    // engine_ 调用 (motionQualityJson / debugStatsJson 等) 都会把 io 线程一路卡到装图结束,
    // 心跳/TF/位姿反而全停. 装载期间由 publishMapSwitchPending 负责占位发布, 这里直接跳过.
    if (map_switch_busy_.load()) return;

    // **只触发, 不做转换**:
    //   点云抽稀 / PointCloud(2) 构造 -> cpu lane (buildScanMessages)
    //   publish                      -> 输出线程 (drainHeavyOutbox)
    // 这里原来在 IO 线程上跑 30MB/s 的拷贝+序列化, 会把 IMU 200Hz 回调挤掉。
    const SlamMode mode = slam_mode_.load();
    const bool scan_wanted =
        (mode == SlamMode::LOCALIZATION) ||
        (mode == SlamMode::MAPPING && have_imu_.load() && have_laser_.load());
    if (scan_wanted) scheduleScanJob();
    if (mode == SlamMode::LOCALIZATION && motion_quality_pub_.getNumSubscribers()) {
        std_msgs::String msg;
        msg.data = engine_.motionQualityJson();
        if (!msg.data.empty()) motion_quality_pub_.publish(msg);
    }

    // 1Hz 调试出口: /slam/debug/state (有订阅就发)。带格式的人可读 JSON:
    //   定位状态/位姿/匹配度/长走廊/开关/地图更新/内存 (核心) + 跟踪线程健康度 (引擎) + 生效的配置 (本层)。
    if (debug_publish_ && debug_state_puber_.getNumSubscribers() > 0) {
        static ros::Time last_debug_state_pub;
        const ros::Time now_ds = ros::Time::now();
        if (last_debug_state_pub.isZero() || (now_ds - last_debug_state_pub).toSec() >= 1.0) {
            last_debug_state_pub = now_ds;
            // 各部分的来源: stamp/mode/map/features/config 在本层, tracking 在引擎, 其余在核心。
            // 组装与格式见 debug_state.h (结构说明: docs/superpowers/specs/2026-12-06-slam-debug-state-design.md)。
            DebugStateInputs in;
            in.stamp = now_ds.toSec();
            in.mode = engine_.pipelineMode();
            in.map = mapName();
            in.have_tracking = engine_.trackingWindow(in.tracking, in.tracking_overloaded);
            in.tracking_capacity = engine_.inputCapacity();
            in.elevator_2d = elevator_mode_;
            in.absolute = engine_.useAbsolute();
            in.visual_odom = engine_.useVo();
            in.factory_config = engine_.factoryConfigPath();
            in.site_config_location = engine_.siteConfigLocation();
            in.site = engine_.siteConfigReport();
            in.effective_config = engine_.configPath();
            in.core_json = engine_.debugStatsJson();
            std_msgs::String st;
            st.data = buildDebugStateJson(in);
            if (!st.data.empty()) debug_state_puber_.publish(st);
        }
    }

    // 1Hz 调试出口: 会话地图 (latched, 有订阅者才构建)。
    // overlay_map 已并入 global_map 的整图发布 (统一工作图后只有一张图, 见 publish_jobs.cpp),
    // 这里不再发"新增层", 避免把 latched 整图覆盖成小增量云。
    if (debug_publish_ && mode == SlamMode::LOCALIZATION &&
        session_map_puber_.getNumSubscribers() > 0) {
        const ros::Time now = ros::Time::now();
        if (last_aux_map_pub_.isZero() || (now - last_aux_map_pub_).toSec() >= 1.0) {
            last_aux_map_pub_ = now;
            rosiwit_slam::PointVec pts;
            if (engine_.getSessionMapCloud(pts) && !pts.empty()) {
                CloudType cloud;
                cloud.reserve(pts.size());
                for (const auto& p : pts) cloud.push_back(p);
                ensureCloudDims(cloud);
                session_map_puber_.publish(toPointCloud2(cloud, kMapFrame, now));
            }
        }
    }

    // overlay_map (统一工作图): 首次进定位模式立即发; 之后限频 60s 重发。
    // 2026-11-30: 不再只依赖 revision 变化 —— 自更新 shadow / 静态环境时 revision
    // 不变, latched 首帧一旦错过 (晚订阅/丢帧) 这个话题就永远没数据。
    // 2026-12-01 诊断: 调试发布一直没触发, 把闸门三项打出来 (限频 10s)。
    {
        static double gate_last = 0.0;
        const double t = ros::WallTime::now().toSec();
        if (debug_publish_ && t - gate_last >= 10.0) {   // 只在 debug 打开时打 (2026-12-02 A-13)
            gate_last = t;
            std::cerr << "[overlay_gate] dbg=" << (debug_publish_ ? 1 : 0)
                      << " mode=" << static_cast<int>(mode)
                      << " subs=" << overlay_map_puber_.getNumSubscribers()
                      << " since_pub=" << (t - overlay_map_last_pub_wall_.load())
                      << std::endl;
        }
    }
    if (debug_publish_ && mode == SlamMode::LOCALIZATION &&
        overlay_map_puber_.getNumSubscribers() > 0) {
        const double now_wall = ros::WallTime::now().toSec();
        if (now_wall - overlay_map_last_pub_wall_.load() >= 60.0) {
            scheduleOverlayMapJob();
        }
    }

    // 整图只在 debug 打开时发, 每个模式一次 (legacy.cpp:936)
    // 2026-12-01: 之前是"每个模式只发一次", 结果 /global_map 停在会话开始那一帧
    // (实测看起来像"只有一帧地图", 且与 working_map 坐标系不一致)。
    // 现在: 首次发 + 每 60s 刷新 (与 /slam/debug/overlay_map 同一节奏)。
    if (debug_publish_ &&
        (mode == SlamMode::LOCALIZATION ||
         (mode == SlamMode::MAPPING && have_imu_.load() && have_laser_.load()))) {
        const double now_wall = ros::WallTime::now().toSec();
        const bool never = !debug_map_published_.load();
        const bool stale = (now_wall - global_map_last_pub_wall_.load()) >= 60.0;
        if ((never || stale) && now_wall >= next_debug_map_try_) {
        // 失败(取不到图) 不能置位, 否则一次失败就永远不再重试 -> 定位模式下 /global_map 永远为空
            next_debug_map_try_ = now_wall + 2.0;   // 失败每 2s 重试, 成功由 worker 置位
            scheduleGlobalMapJob();
        }
    }
}

// ---------------------------------------------------------------- 0.01s 位姿 + slam/info

} // namespace rosiwit_slam_ros1
