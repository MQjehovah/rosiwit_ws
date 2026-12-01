// ============================================================================
// mode_state.cpp — 接口层的模式状态机与核心生命周期
//
// 单一职责: 核心模式 <-> 接口模式 (SlamMode) 的同步、切模式时重建核心、
// 定位 latch 复位、以及"地面高度"这类随模式变化的小状态。
// 与 assembly.cpp (启动时跑一次的接线) 分开: 这套状态机在运行期随时被调用。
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

SlamMode Ros1SlamInterface::updateModeFromCore() {
    // 切图过渡：核心先被置 idle 清输出，本层仍保持 LOCALIZATION 语义，
    // 避免 timer 把 slam_mode_ 改成 FREE 后界面状态跳变/地图名被清。
    if (map_switch_busy_.load()) return slam_mode_;
    const std::string m = engine_.pipelineMode();
    if (m == "mapping")           slam_mode_ = SlamMode::MAPPING;
    else if (m == "localization") slam_mode_ = SlamMode::LOCALIZATION;
    else if (m == "idle") {
        slam_mode_ = SlamMode::FREE;
        // 切图过渡期间 core 会短暂 idle；此时不能清掉刚设置的地图状态。
        if (!map_switch_busy_.load() && !relocating_.load()) {
            setMapName(std::string());
            setCurrentMapPath(std::string());
            realtime_grid_map_area_ = 0.0;
            curr_pose_valid_.store(false);
            clearStaticMap();
        }
    } else {
        slam_mode_ = SlamMode::UNKNOWN;
    }
    return slam_mode_;
}

bool Ros1SlamInterface::applyModeToCore(SlamMode m, int wait_ms) {
    const char* core_mode = (m == SlamMode::MAPPING)      ? "mapping"
                          : (m == SlamMode::LOCALIZATION) ? "localization"
                                                          : "idle";
    // 改模式是结构操作: 走持锁入口; wait_ms>0 时允许有界等待.
    if (!engine_.setCorePipelineMode(core_mode, wait_ms)) {
        ROS_WARN_STREAM("[ros1_slam] core rejected/deferred pipeline mode '" << core_mode
                        << "' (busy with map load?)");
        return false;
    }
    return true;
}

bool Ros1SlamInterface::setModeFromConfig(SlamMode m, int wait_ms) {
    // 核心是模式的唯一权威: 只有核心真的切过去了, 本层才改 slam_mode_.
    // 以前先改本层再调核心 (失败只 WARN), 下一拍 updateModeFromCore() 发现核心
    // 还是 idle -> 把模式改回 FREE 并清空地图名/静态图 (一次锁竞争 = 界面状态全丢).
    const bool core_ok = applyModeToCore(m, wait_ms);
    const bool changed = (slam_mode_ != m);
    if (core_ok) {
        slam_mode_ = m;
        if (changed) {
            debug_map_published_ = false;   // 旧实现每进模式重置
            std::cout << "[ros1_slam] mode -> " << modeName(m) << std::endl;
        }
    } else {
        ROS_WARN_STREAM("[ros1_slam] mode -> " << modeName(m)
                        << " NOT applied (core busy); keep " << modeName(slam_mode_.load()));
    }
    return core_ok;
}

void Ros1SlamInterface::clearRuntimeCaches() {
    // 只清**本层**缓存: 实时栅格/静态图/位姿/latch 掩码。
    realtime_grid_.clear();
    clearStaticMap();
    realtime_grid_map_area_ = 0.0;
    {
        // 与 tick 线程(publishMappingPose) / 存图服务(currentPoseSnapshot) 共用
        std::lock_guard<std::mutex> lk(pose_mu_);
        curr_pose_ = Xz3dPose();
    }
    // 这些字段归 slam_pub 线程写 (见 kPubReset*): 这里只置复位掩码,
    // 避免服务/lane 线程与 50Hz 发布线程同时写同一批时间戳与状态位。
    requestPublishReset(kPubResetPoseLatch | kPubResetPath | kPubResetLocStatus |
                        kPubResetInfoThrottle | kPubResetDebugFlags);
}

bool Ros1SlamInterface::resetCoreAndCaches() {
    // **默认开启** (与旧实现语义一致): 旧 xz_3d_slam 每次切建图都 DELETE_PTR(mapping_ptr_)
    // 再 new, 所以上一轮绝不残留。我们单实例, 只能显式重建内部模块达到同样效果。
    //
    // 为什么必须清: 不清的话新一帧点云会**在上一轮的旧图上做配准**, 旧图(已漂过的那一层)
    // 与新图叠在一起, 表现为"进建图先看到残留, 跑一会儿两层越错越开 → 地图全糊"。
    // 实机已复现: 日志里出现 skip core rebuild 后, 地图 occupied/total 长时间完全不变。
    //
    // 历史说明: 早期曾因"重建后地图不再累积"而默认关闭, 但后续实测发现**关闭时同样不累积**,
    // 该观察不可靠; 现按旧实现语义恢复默认开启, 并保留开关便于 A/B:
    //   _reset_on_mode_switch:=false 可退回不清图的行为。
    if (!reset_on_mode_switch_) {
        std::cout << "[ros1_slam] reset_on_mode_switch=false -> 保留上一轮地图 (会有残留)"
                  << std::endl;
        return true;
    }
    std::cout << "[ros1_slam] reset_on_mode_switch=true -> rebuilding core (清空上一轮地图)"
              << std::endl;
    // 注意: 这里必须是 engine_.resetCore(), 不是本函数自己
    const bool core_ok = engine_.resetCore();
    if (!core_ok) {
        std::cout << "[ros1_slam] resetCore FAILED (core busy / unsupported) -> 保留旧 mode, "
                     "不要把本次模式切换报成成功" << std::endl;
    }
    // 普通建图/切图都会重建核心 -> 扩展建图会话结束
    extending_.store(false);
    extend_prior_unknown_frac_ = -1.0;
    clearRuntimeCaches();
    std::cout << "[ros1_slam] core rebuilt + local caches cleared" << std::endl;
    // 之前这里缺少 return: 函数声明为 bool, 默认 reset_on_mode_switch_=true 时
    // 走到末尾是**未定义返回值** -> handleModeSwitch 把成功当失败, 服务回调返回 false,
    // ROS 客户端看到 "service responded with an error" (实机表现: 取消建图/开始建图都失败).
    return core_ok;
}

void Ros1SlamInterface::resetLocalizationLatch() {
    // relocating_ 由 tick 根据核心状态派生 (publishLocationInfo), 这里不再写,
    // 否则会在 100ms 内被覆盖, 只会造成"两个写者"的假象.
    requestPublishReset(kPubResetLocStatus | kPubResetOdomMon);
}

void Ros1SlamInterface::setInputSeen(bool imu, bool laser) {
    if (imu) have_imu_ = true;
    if (laser) have_laser_ = true;
}

void Ros1SlamInterface::computeLidarToBase() {
    // 核心 body 是 IMU; 地图系原点=初始 IMU. 地面 z = -T_base_link_imu.t.z()(base 在地面时).
    if (engine_.computeBaseFrames(/*blocking=*/false) && engine_.baseImu().valid) {
        scan_ground_z_ = -engine_.baseImu().t.z();
    }
}

} // namespace rosiwit_slam_ros1
