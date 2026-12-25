// ============================================================================
// services.cpp — 兼容层的服务处理
//
// 单一职责: 17 个 ROS 服务的入参校验、状态迁移与结果填写
// (/switch_map /relocation /stop_map_operation /slam_mode_switch ...),
// 以及它们需要的"重活投递"(切图/存图走 lane, 见 core_gateway.cpp)。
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
#include "map_switch_rules.h"
#include "slam_core/map_files.h"

using namespace rosiwit_slam;
using namespace rosiwit_slam_ros1::interface_internal;

namespace rosiwit_slam_ros1 {

/// 控制线程与调用方之间传递"存图结果"(超时后闭包仍可能写它, 所以用 shared_ptr)
struct StopResult {
    bool ret = false;      // 处理函数返回值 (与旧实现一致)
    bool success = false;  // response.success
    std::string error;
};
bool Ros1SlamInterface::callTagDetect(std::string& charging_pile_json) {
    charging_pile_json.clear();
    for (int i = 0; i < 10; ++i) {   // 1.0s 超时 (100ms x 10)
        xzrobot_ros_dependency::TagDetect srv;
        if (tag_detect_client_.call(srv)) {
            charging_pile_json = srv.response.charging_pile_json;
            return true;
        }
        ros::Duration(0.1).sleep();
    }
    ROS_WARN("[ros1_slam] get_charging_point unavailable");
    return false;   // 旧行为: 失败给空 charging_pile_json (D14)
}

bool Ros1SlamInterface::callSetDetectMode(int mode) {
    for (int i = 0; i < 5; ++i) {    // 0.5s 超时 + 100ms 重试
        xzrobot_ros_dependency::CommonIntRequestService srv;
        srv.request.mode = static_cast<int8_t>(mode);
        if (set_detect_mode_client_.call(srv)) return srv.response.result;
        ros::Duration(0.1).sleep();
    }
    ROS_WARN("[ros1_slam] set_detect_mode unavailable");
    return false;
}

bool Ros1SlamInterface::callSwitchMapPro(xzrobot_ros_dependency::SwitchMap::Request& req) {
    for (int i = 0; i < 10; ++i) {   // 1.0s 超时
        xzrobot_ros_dependency::SwitchMap srv;
        srv.request = req;
        if (switch_map_pro_client_.call(srv)) return srv.response.success;
        ros::Duration(0.1).sleep();
    }
    ROS_WARN("[ros1_slam] /switch_map_pro unavailable");
    return false;
}

void Ros1SlamInterface::notifyNavSwitchMap(
    const std::string& base, const xzrobot_ros_dependency::SwitchMap::Request& in) {
    const std::string yaml_path = base + ".yaml";
    struct stat st {};
    if (::stat(yaml_path.c_str(), &st) != 0) {
        ROS_WARN_STREAM("[ros1_slam] nav switch skipped, no map yaml: " << yaml_path);
        return;
    }

    xzrobot_ros_dependency::SwitchMap::Request req;
    req.map_name = in.map_name;
    req.map_dir = yaml_path;            // nav 只认 yaml (自己解析 image/resolution/origin)
    req.initial_pose = in.initial_pose;
    req.vir_obs = in.vir_obs;
    if (req.initial_pose.header.frame_id.empty()) req.initial_pose.header.frame_id = kMapFrame;

    // 默认沿用 App 请求; yaml 里有的字段以 yaml 为准 (盘上元数据才是 nav 真正要用的)。
    req.map_resolution = in.map_resolution;
    req.map_origin = in.map_origin;
    req.map_negate = in.map_negate;
    req.map_occupied_thresh = in.map_occupied_thresh;
    req.map_free_thresh = in.map_free_thresh;
    try {
        const YAML::Node y = YAML::LoadFile(yaml_path);
        if (y["resolution"]) req.map_resolution = y["resolution"].as<double>();
        if (y["negate"]) req.map_negate = (y["negate"].as<int>() != 0);
        if (y["occupied_thresh"]) req.map_occupied_thresh = y["occupied_thresh"].as<double>();
        if (y["free_thresh"]) req.map_free_thresh = y["free_thresh"].as<double>();
        if (y["origin"] && y["origin"].IsSequence() && y["origin"].size() >= 2) {
            req.map_origin.resize(3, 0.0);
            for (size_t i = 0; i < 3 && i < y["origin"].size(); ++i) {
                req.map_origin[i] = y["origin"][i].as<double>();
            }
        }
    } catch (const std::exception& e) {
        ROS_WARN_STREAM("[ros1_slam] nav switch: map yaml parse failed (" << yaml_path
                        << "): " << e.what() << ", fallback to request fields");
    }

    // nav 载一张 43M 栅格的大图约 1.5~2s, 同步等待; 与本次切图串行, 不影响 io 线程。
    const bool ok = callSwitchMapPro(req);
    std::cout << "[ros1_slam] /switch_map_pro" << (ok ? " ok: " : " FAILED: ")
              << yaml_path << " res=" << req.map_resolution
              << " origin=(" << (req.map_origin.size() > 0 ? req.map_origin[0] : 0.0) << ","
              << (req.map_origin.size() > 1 ? req.map_origin[1] : 0.0) << ")"
              << std::endl;
}

// ---------------------------------------------------------------- [T8] 8 个 server
void Ros1SlamInterface::applyInitPose(
    const geometry_msgs::PoseWithCovarianceStamped& in, bool zero_if_insane,
    bool count_as_jump) {
    // **不在这里重复实现**: /switch_map、/relocation 与 /initialpose 共用
    // SlamAlgorithm::applyInitPose() —— insane 归零、z 归零、车身->雷达安装变换换算、setInitPose
    // 全部只有一份。这里只保留本路径的差异: z 强制归零。
    if (!engine_.algo()) return;
    engine_.applyInitPose(in, zero_if_insane, /*force_z_zero=*/true, count_as_jump);
}

bool Ros1SlamInterface::applyModeSwitch(int mode) {
    if (mode == 0) {
        // 旧 switchToLocalization (legacy.cpp:2060-2115): 先置 FREE, 再调 /set_detect_mode(0),
        // **要求成功** —— 失败就 result=0 + return false。
        // 旧实现同时 DELETE_PTR 掉了建图/定位实例 -> 我们在这里也重建核心(丢上一轮地图)。
        const bool rebuilt = resetCoreAndCaches();
        const bool mode_ok = setModeFromConfig(SlamMode::FREE, /*wait_ms=*/1000);
        // 不短路: 即使核心重建失败也要把检测模式切回 0, 否则 SLAM 侧状态与
        // 本层 FREE 不一致 (外层只关心整体成败)。
        const bool detect_ok = callSetDetectMode(0);
        return rebuilt && mode_ok && detect_ok;
    }
    if (mode == 1) {
        // 旧 switchToMapping (legacy.cpp:1974-2058): 也调 /set_detect_mode(1), 但
        // "if (!success) return false;" 那行在 2026 是**注释掉的** -> 结果不影响返回值;
        // 随后 run() -> warning_code_start_task_ = true (184), 即重新开启抑制窗口。
        // **关键**: 旧实现先 DELETE_PTR(mapping_ptr_) 再 new 一个全新实例, 所以退出建图再
        // 进建图**不会残留上一轮地图**; 我们单核心实例, 必须显式重建。
        //
        // 扩展建图例外: 核心已由 beginExtendMap 重建并把旧图挂成先验, 这里再重建会把
        // 先验清掉 -> App 先发 update_map_operation 再发 mode_switch(1) 的时序会失效。
        if (extending_.load() && engine_.pipelineMode() == "mapping") {
            callSetDetectMode(1);
            setWarningSuppression(true);
            const bool mode_ok = setModeFromConfig(SlamMode::MAPPING, /*wait_ms=*/1000);
            std::cout << "[ros1_slam] mode_switch(1): 扩展建图会话进行中, 不重建核心 ("
                      << (mode_ok ? "ok" : "FAILED") << ")" << std::endl;
            return mode_ok;
        }
        const bool rebuilt = resetCoreAndCaches();
        callSetDetectMode(1);
        const bool mode_ok = setModeFromConfig(SlamMode::MAPPING, /*wait_ms=*/1000);
        setWarningSuppression(true);
        // 核心没重建成功 / 模式没切过去时不能对外报 MAPPING: 否则"新一帧在旧图上配准"
        // 会静默发生.
        return rebuilt && mode_ok;
    }
    return false;
}

bool Ros1SlamInterface::handleModeSwitch(
    xzrobot_ros_dependency::SlamModeSwitchService::Request& req,
    xzrobot_ros_dependency::SlamModeSwitchService::Response& res) {
    if (req.mode != 0 && req.mode != 1) {
        return false;   // 非法 mode: result 保持默认 0
    }
    const int mode = req.mode;

    // 投到控制线程: 与载图/存图严格串行 (它们都要改核心对象图), 服务线程只等结果。
    // 结果用 shared_ptr 传递: 超时后闭包还在队列里, 不能捕获栈上的 res。
    auto ok = std::make_shared<std::atomic<bool>>(false);
    const bool done = control_.postAndWait(
        [this, mode, ok] { ok->store(applyModeSwitch(mode)); }, /*timeout_ms=*/15000);
    if (!done) {
        // 超时 = 模式没有切过去. 以前这里返回 result=1 (accepted), App 会以为切了,
        // 后续按错误模式发指令. 现在如实返回失败, 让 App 重试/告警.
        ROS_WARN_STREAM("[ros1_slam] /slam/mode_switch: control thread busy > 15s, "
                        "mode " << mode << " NOT applied");
        res.result = 0;
        return true;
    }
    const bool switched = ok->load();
    res.result = switched ? 1 : 0;
    std::cout << "[ros1_slam] /slam/mode_switch: mode " << mode << " -> "
              << (switched ? "ok" : "FAILED") << std::endl;
    return switched;
}

Ros1SlamInterface::MapSwitchContext Ros1SlamInterface::beginMapSwitch(
    const std::string& base, const xzrobot_ros_dependency::SwitchMap::Request& req) {
    MapSwitchContext ctx;
    ctx.base = base;

    // 1. 停用旧定位：核心 idle + 丢弃旧输出，之后任何残留输出都不能进入界面。
    // 结构操作一律走 SlamAlgorithm 的持锁入口 (不能直接拿 algo() 裸指针)
    engine_.cancelCoreMapLoad();
    // 有界等待: 抢不到结构锁说明有别的结构操作在跑, 此时**不能**继续切图
    // (否则核心还在旧模式, 本层却把模式/地图换掉). 失败由调用方返回 false.
    ctx.core_idle_ok = engine_.setCorePipelineMode("idle", /*wait_ms=*/2000);
    if (!ctx.core_idle_ok) {
        ROS_ERROR_STREAM("[ros1_slam] /switch_map: core busy, cannot enter idle -> abort switch");
        return ctx;
    }
    engine_.clearLatestOutput();

    map_switch_busy_.store(true);
    // 加载代号 +1 (2026-12-25 E03): 从这一刻起, 栅格/初值/估计/在途任务都属于"新一层".
    ctx.gen = switch_gen_.fetch_add(1) + 1;
    // 旧楼层的静态栅格立即作废: 即使下面的 PGM 读取失败/读锁超时, 2D 定位 (AMCL/NDT) 也拿不到
    // 上一层的距离场 (旧实现此时保留着上一层的栅格, 轿厢在楼层图里缺关键帧就会用旧层数据定位).
    clearStaticMap();
    ctx.detect_ok = callSetDetectMode(0);

    // 2. 先发布新图 PGM，App/RViz 不必等 xzmap 解析完成。
    rosiwit_slam::GridInfo static_grid;
    {
        // 读 PGM 与"整段写盘"互斥 (I5 读侧): 等不到就跳过静态图, 服务照常继续
        map_adapter::MapIoGuard pgm_guard(/*wait_ms=*/1000);
        ctx.pgm_ok = pgm_guard.ok() &&
                     interface_internal::loadGridPgm(base, static_grid) &&
                     static_grid.width > 0 && static_grid.height > 0;
    }
    if (ctx.pgm_ok) {
        auto pgm_msg = std::make_shared<nav_msgs::OccupancyGrid>(
            toRosGrid(static_grid, kMapFrame));
        realtime_grid_map_area_ =
            static_cast<double>(static_grid.width) * static_grid.height *
            static_grid.resolution * static_grid.resolution;
        pgm_msg->info.origin.position.z = realtime_grid_map_area_ * 0.00001;
        setStaticMap(pgm_msg);              // 零拷贝: 交换 shared_ptr
        realtime_grid_map_puber_.publish(*pgm_msg);
        // /global_grid_map 是老系统兼容别名: 与 /map 同一份内容, 受 debug 开关控制,
        // 只发这一帧 (latched), 不做周期重发.
        if (debug_publish_) grip_map_puber_.publish(*pgm_msg);
        std::cout << "[ros1_slam] /switch_map: published PGM map "
                  << static_grid.width << "x" << static_grid.height
                  << " unknown=" << std::count(static_grid.data.begin(), static_grid.data.end(), -1)
                  << " (load gen " << ctx.gen << ")" << std::endl;
    } else {
        // 目标层栅格缺失 (2026-12-25 E03): 该层的 2D 定位 (AMCL/NDT) 没有距离场, 显式上报;
        // 上面已经 clearStaticMap(), 不会回落到上一层的栅格.
        ROS_ERROR_STREAM("[ros1_slam] /switch_map: target floor grid missing for " << base
                         << " (pgm load failed or busy, load gen " << ctx.gen
                         << "): 2D localization unavailable on this floor until the grid is loaded");
    }

    // 3. 切图默认显示地图零点，清掉上一张图的位姿/高频状态。
    {
        std::lock_guard<std::mutex> lk(pose_mu_);
        curr_pose_ = Xz3dPose();
    }
    // latch 状态交给 slam_pub 线程复位 (服务线程只置掩码, 避免与 50Hz 发布争写)
    requestPublishReset(kPubResetPoseLatch | kPubResetLocStatus |
                        kPubResetOdomMon | kPubResetDebugFlags);

    slam_mode_ = SlamMode::LOCALIZATION;
    extending_.store(false);   // 切图 = 结束扩展建图会话
    extend_prior_unknown_frac_ = -1.0;
    extend_prior_grid_ = rosiwit_slam::GridInfo();
    setCurrentMapPath(req.map_dir);
    publishCurrentMapDir(std::string());   // 换图开始: 先让旧图反光贴失效
    setMapName(req.map_name);
    setWarningSuppression(true);
    publishZeroPoseInfo();   // 只发一次，之后由核心输出接管
    return ctx;
}

// App 给的位姿不合法 (空/非有限) 时用最近一次实际位姿兜底 (都是 base 系)。
// 2026-12-02 B-M2: 同图快路径也要走这个兜底, 否则空位姿仍归零。
// 2026-12-25 (E03): 兜底只允许在**同一张图**上 (allow_last_pose_fallback=true); 跨层切换传 false ——
// "最近一次位姿"是上一层的坐标, 两层原点/朝向不同时就是错误初值, 还会被写进目标层的播种缓存.
// 没有可用初值时给干净的单位四元数: toCoreBodyPose 走 "default_map_pose" 分支 (核心从地图默认
// 位姿起算, 等待重定位), 而不是把 NaN 带进核心.
geometry_msgs::PoseWithCovarianceStamped Ros1SlamInterface::effectiveInitPose(
    const geometry_msgs::PoseWithCovarianceStamped& init_pose, bool allow_last_pose_fallback) {
    geometry_msgs::PoseWithCovarianceStamped eff = init_pose;
    const auto& q = init_pose.pose.pose.orientation;
    const double qn = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    const bool app_ok = map_switch::appInitPoseUsable(init_pose.pose.pose.position.x,
                                                      init_pose.pose.pose.position.y, qn);
    if (app_ok) return eff;
    double age = -1.0;
    {
        std::lock_guard<std::mutex> lk(last_loc_mu_);
        age = last_any_time_.load() > 0.0 ? ros::WallTime::now().toSec() - last_any_time_.load() : -1.0;
        if (map_switch::lastPoseFallbackAllowed(allow_last_pose_fallback, age)) {
            eff.pose.pose.position.x = last_any_pose_.trans.x();
            eff.pose.pose.position.y = last_any_pose_.trans.y();
            eff.pose.pose.position.z = last_any_pose_.trans.z();
            const Eigen::Quaterniond qq(last_any_pose_.rot);
            eff.pose.pose.orientation.x = qq.x();
            eff.pose.pose.orientation.y = qq.y();
            eff.pose.pose.orientation.z = qq.z();
            eff.pose.pose.orientation.w = qq.w();
            std::cout << "[ros1_slam] init pose: app pose invalid -> use last pose (age "
                      << age << " s, same map)" << std::endl;
            return eff;
        }
    }
    if (!allow_last_pose_fallback) {
        ROS_ERROR_STREAM("[ros1_slam] /switch_map: cross-floor switch with INVALID initial pose from the app"
                         " (position/orientation not finite or zero quaternion): the last pose belongs to the"
                         " previous floor and is NOT reused; core starts from the map default pose and waits"
                         " for relocalization. Check the initial_pose in the switch_map request");
    }
    eff.pose.pose.orientation.x = 0.0;
    eff.pose.pose.orientation.y = 0.0;
    eff.pose.pose.orientation.z = 0.0;
    eff.pose.pose.orientation.w = 1.0;   // 没有可用初值: 单位四元数 (让 toCoreBodyPose 走 "default_map_pose" 分支)
    return eff;
}

bool Ros1SlamInterface::runMapLoadInline(
    const MapSwitchContext& ctx,
    const geometry_msgs::PoseWithCovarianceStamped& init_pose) {
    // 在**控制线程**上同步装载: 解析大图 (aarch64 实测可达 25s) + 装进核心。
    // 控制线程不承担延迟敏感的工作, 所以在这里阻塞是允许的; 而且它与存图/切模式
    // 天然串行 (同一个队列), 不需要 generation 那种跨线程仲裁。
    map_switch_busy_.store(true);
    rosiwit_slam::MapData map_data;
    const uint64_t core_gen = engine_.coreGeneration();
    const bool parsed = map_adapter::loadMapData(ctx.base, map_data, keep_keyframe_clouds_);
    if (!parsed) {
        ROS_ERROR_STREAM("[ros1_slam] /switch_map: parse failed: " << ctx.base);
        map_switch_busy_.store(false);
        return false;
    }
    if (!engine_.loadLocalizationMapData(map_data, core_gen)) {
        ROS_ERROR_STREAM("[ros1_slam] /switch_map: loadMap failed: " << ctx.base);
        map_switch_busy_.store(false);
        return false;
    }
    // pipeline 切不过去 = 地图装了但不会定位. 必须返回失败, 否则 App 以为已定位.
    bool mode_ok = engine_.setCorePipelineMode("localization", /*wait_ms=*/3000);
    if (!mode_ok) {
        ROS_WARN_STREAM("[ros1_slam] /switch_map: setPipelineMode(localization) failed, retry once");
        mode_ok = engine_.setCorePipelineMode("localization", /*wait_ms=*/3000);
    }
    if (!mode_ok) {
        ROS_ERROR_STREAM("[ros1_slam] /switch_map: setPipelineMode(localization) FAILED");
        map_switch_busy_.store(false);
        return false;
    }
    // 跨层切换: 不用"最近一次位姿"兜底 (那是上一层的坐标, E03); 初值无效时核心从地图默认位姿起算.
    const geometry_msgs::PoseWithCovarianceStamped eff =
        effectiveInitPose(init_pose, /*allow_last_pose_fallback=*/false);
    {
        const auto& q0 = init_pose.pose.pose.orientation;
        const double qn0 = std::sqrt(q0.x * q0.x + q0.y * q0.y + q0.z * q0.z + q0.w * q0.w);
        const bool app_pose_ok = map_switch::appInitPoseUsable(init_pose.pose.pose.position.x,
                                                               init_pose.pose.pose.position.y, qn0);
        std::lock_guard<std::mutex> lk(switch_seed_mu_);
        // 换层播种: AMCL 必须用这张新图自己的目标位姿, 不能用换图前的核心位姿
        // (现场: 换层后 AMCL 被播到旧图 (-0.5,-53), expl≈0.02, 2D 全被拒 -> LOST).
        // 播种缓存只收应用层给的、可用的初值 (2026-12-25 E03): 兜底位姿/单位四元数都不写;
        // 同时记下它属于哪个加载代号 —— 上一次切换留下的种子不能播种到另一张图.
        if (map_switch::switchSeedUsable(app_pose_ok)) {
            const auto& p = init_pose.pose.pose.position;
            const auto& q = init_pose.pose.pose.orientation;
            switch_seed_x_ = p.x;
            switch_seed_y_ = p.y;
            switch_seed_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            switch_seed_wall_ = ros::WallTime::now().toSec();
            switch_seed_gen_ = ctx.gen;
            switch_seed_valid_ = true;
            std::cout << "[ros1_slam] /switch_map: 2d seed pose (base) = ("
                      << switch_seed_x_ << ", " << switch_seed_y_ << ", "
                      << switch_seed_yaw_ * 180.0 / M_PI << "deg) gen=" << ctx.gen << std::endl;
        } else {
            // 初值无效: 旧种子 (如果有) 也作废, 不能拿它播种这一层.
            switch_seed_valid_ = false;
            std::cout << "[ros1_slam] /switch_map: no valid initial pose for this floor;"
                         " 2D seed not set (gen " << ctx.gen << ")" << std::endl;
        }
    }
    applyInitPose(eff, true);
    map_switch_busy_.store(false);
    publishCurrentMapDir(currentMapPath());   // 新地图就绪: 反光贴节点按此目录加载
    std::cout << "[ros1_slam] /switch_map: localization map ready: " << ctx.base
              << std::endl;
    return true;
}

bool Ros1SlamInterface::handleSwitchMap(
    xzrobot_ros_dependency::SwitchMap::Request& req,
    xzrobot_ros_dependency::SwitchMap::Response& res) {
    if (req.map_dir.empty() || req.map_name.empty()) {
        res.success = false;
        return true;
    }

    // 服务超时后控制线程仍在装载。只合并相同目标的重试，其他请求明确返回忙。
    if (auto pending = pending_switch_.lock()) {
        res.success = sameSwitchTarget(*pending, req);
        if (!res.success) {
            ROS_WARN_STREAM("[ros1_slam] /switch_map: busy loading " << pending->map_dir
                            << ", retry later: " << req.map_dir);
        }
        return true;
    }

    auto request = std::make_shared<const xzrobot_ros_dependency::SwitchMap::Request>(req);
    pending_switch_ = request;
    auto ok = std::make_shared<std::atomic<bool>>(false);
    bool submitted = false;
    const bool done = control_.postAndWait(
        [this, request, ok] {
            const auto& cmd = *request;
            struct ClearBusy {
                std::atomic<bool>& flag;
                ~ClearBusy() { flag.store(false); }
            } clear_busy{map_switch_busy_};
            auto applySameMap = [this, &cmd]() {
                // 同一张图 + 核心确实在定位 + 文件没更新: 只重设初始位姿
                const bool core_is_localization = (engine_.pipelineMode() == "localization");
                if (cmd.map_dir != currentMapPath() ||
                    slam_mode_ != SlamMode::LOCALIZATION || !core_is_localization) {
                    return false;
                }
                struct stat st {};
                const std::string base = xzMapBase(cmd.map_dir);
                double mtime = 0.0;
                if (::stat((base + ".xzmap").c_str(), &st) == 0) {
                    mtime = static_cast<double>(st.st_mtime);
                }
                if (mtime > 0.0 && mtime > loaded_map_mtime_.load()) {
                    ROS_WARN_STREAM("[ros1_slam] /switch_map: 同名地图已更新 (mtime "
                                    << mtime << " > " << loaded_map_mtime_.load()
                                    << "), 强制重载");
                    setCurrentMapPath(std::string());
                    return false;   // 需要真的重载
                }
                applyInitPose(effectiveInitPose(cmd.initial_pose, /*allow_last_pose_fallback=*/true), true);
                // ★同图快路径也必须同步 map_name: 否则 App 用正确名称重切同一张图时,
                //   /slam/info 的 map_name 停留在上一次(可能错的)名称 (2026-11-26 实机:
                //   手动切图错传 uuid 后, 再传正确名称 "1楼" 被快路径忽略)。
                setMapName(cmd.map_name);
                publishCurrentMapDir(currentMapPath());
                // 同一张图也补一次 nav 载图: nav 可能比 SLAM 晚重启, 不能只靠首次切图。
                notifyNavSwitchMap(xzMapBase(cmd.map_dir), cmd);
                return true;
            };

            if (applySameMap()) { ok->store(true); return; }

            {
                struct stat st {};
                const std::string base = xzMapBase(cmd.map_dir);
                loaded_map_mtime_.store((::stat((base + ".xzmap").c_str(), &st) == 0)
                    ? static_cast<double>(st.st_mtime) : 0.0);
            }
            MapSwitchContext ctx = beginMapSwitch(xzMapBase(cmd.map_dir), cmd);
            if (!ctx.core_idle_ok) {
                // 核心没进 idle: 不能继续 (本层会停发位姿, 但核心还在旧模式跑)
                map_switch_busy_.store(false);
                ok->store(false);
                return;
            }
            // 先把 nav 的全局地图切过去 (nav 载图 ~2s), 再做 SLAM 侧 xzmap 重解析,
            // 这样 App 12s 超时返回"已受理"后马上发目标时 nav 已经有图。
            notifyNavSwitchMap(ctx.base, cmd);
            const bool loaded = runMapLoadInline(ctx, cmd.initial_pose);
            // 以前是 loaded || ctx.pgm_ok: PGM 发出去就算成功, xzmap 装载失败也返回
            // success -> App 不会重试, 机器人"有图但不定定位". 现在只有真正装载成功才算.
            ok->store(loaded);
            if (!loaded) {
                ROS_ERROR_STREAM("[ros1_slam] /switch_map: load FAILED: " << ctx.base);
            }
        },
        /*timeout_ms=*/12000, &submitted);
    if (!submitted) {
        res.success = false;
        return true;
    }
    if (done) pending_switch_.reset();
    if (!done) {
        // 大图解析可到 25s: 超过 12s 按"已受理"返回, 装载仍在控制线程继续
        ROS_WARN_STREAM("[ros1_slam] /switch_map: still loading after 12s, "
                        "returning accepted: " << req.map_dir);
        res.success = true;
        return true;
    }
    res.success = ok->load();
    return true;
}

bool Ros1SlamInterface::handleRelocation(
    xzrobot_ros_dependency::Relocation::Request& req,
    xzrobot_ros_dependency::Relocation::Response& res) {
    return applyRelocation(req, res, /*count_as_jump=*/true);
}

bool Ros1SlamInterface::applyRelocation(
    xzrobot_ros_dependency::Relocation::Request& req,
    xzrobot_ros_dependency::Relocation::Response& res, bool count_as_jump) {
    // 旧 relocate (legacy.cpp:2394-2418): relocating_ 置真又立刻置假 (空操作);
    // setInitPose 的 **z 强制 0**; success 恒 true。
    // 注意这里**没有** |x|,|y| > 1e4 归零 —— 那只在 /switch_map 里。
    // relocating_ 现在由 tick 从核心状态派生, 这里不再写; 只开一个 3s 展示窗口,
    // 让手动重定位后界面显示"定位中"而不是立刻回到旧的 LOCALIZED.
    relocating_until_ = ros::WallTime::now().toSec() + 3.0;
    applyInitPose(req.initial_pose, false, count_as_jump);
    // 契约字段 relocalize_count 由 SlamAlgorithm::poseJumpSeq() 单源提供
    // (applyInitPose 里 +1), 这里不再自己计数。
    // [T11] 进入重定位 -> 清 latch (下次真的定位上之前报 1, 不报 0)
    requestPublishReset(kPubResetLocStatus | kPubResetOdomMon);
    res.success = true;
    return true;
}

bool Ros1SlamInterface::handleStopMap(
    xzrobot_ros_dependency::StopMapOperation::Request& req,
    xzrobot_ros_dependency::StopMapOperation::Response& res) {
    // 存图 = 导出整图 + 写 xzmap/pgm + 缩略图 + 调外部服务, 秒级 (大图上限 180s)。
    // 投到控制线程: 与切图/切模式严格串行 (它们改的是同一份核心地图)。
    // 位姿/TF 由 io 线程的心跳定时器照常发布, 所以等待期间对外输出不受影响。
    const auto cmd = req;   // 值拷贝: 超时后闭包仍在队列里
    auto out = std::make_shared<StopResult>();
    // 建图结束时的批量回环精化 (batch_loop_refine.h) 要把全部关键帧两两匹配, 大图需要几分钟到
    // 十几分钟; 默认 180s 等不到就会给客户端回 MAP_SAVE_TIMEOUT (存图仍在后台继续).
    // 可用 ~map_save_timeout_ms 放宽 (超时与否不影响存图结果).
    double save_timeout_ms = 180000.0;
    ros::param::get("~map_save_timeout_ms", save_timeout_ms);
    const bool done = control_.postAndWait(
        [this, cmd, out] {
            // lambda 里 cmd 是 const; doStopMap 要非 const 引用 (旧实现会改 req)
            xzrobot_ros_dependency::StopMapOperation::Request r_req = cmd;
            xzrobot_ros_dependency::StopMapOperation::Response r_res;
            out->ret = doStopMap(r_req, r_res);
            out->success = r_res.success;
            out->error = r_res.error;
        },
        /*timeout_ms=*/static_cast<int>(save_timeout_ms));
    if (!done) {
        res.success = false;
        if (res.error.empty()) res.error = "MAP_SAVE_TIMEOUT";
        ROS_ERROR_STREAM("[ros1_slam] /stop_map_operation: save still running after "
                         << static_cast<int>(save_timeout_ms / 1000.0) << "s: " << req.map_dir);
        return true;
    }
    res.success = out->success;
    res.error = out->error;
    return out->ret;   // 与旧实现一致: mkdir 失败返回 false, 其余失败用 res.error 表达
}

bool Ros1SlamInterface::doStopMap(
    xzrobot_ros_dependency::StopMapOperation::Request& req,
    xzrobot_ros_dependency::StopMapOperation::Response& res) {
    // 旧 stopMap (legacy.cpp:2419-2516)
    const std::string folder = req.map_dir;
    struct stat st;
    const bool exists = (!folder.empty() && ::stat(folder.c_str(), &st) == 0 && S_ISDIR(st.st_mode));
    if (!exists) {
        if (::mkdir(folder.c_str(), 0755) != 0) {
            // 旧实现: 建目录失败 -> return false 且 success 留 false
            ROS_ERROR_STREAM("[ros1_slam] /stop_map_operation: cannot create dir: " << folder);
            return false;
        }
    }
    // 旧实现要求 mapping_ptr_ 非空
    if (slam_mode_ != SlamMode::MAPPING || !engine_.algo()) return false;

    // 旧: mapping_ptr_->saveMap(folderPath, "map") -> 等价于 saveMap("<dir>/map")
    const std::string base = xzMapBase(req.map_dir);

    // 发散的会话: 只报警(日志), 不拦截落盘 (2026-12-07 用户口径)。
    //   扩展建图: 照常并入旧图并保存 —— 是否采用由现场判断, 不由软件拒绝。
    //   普通新建图: 同样只记日志。不上故障码 (告警以日志为主)。
    {
        std::string why;
        if (engine_.isMappingDiverged(&why)) {
            ROS_ERROR_STREAM("[ros1_slam] /stop_map_operation: 本轮建图已发散, 仍按要求保存 "
                             "(地图内容不可信, 请复核): " << why);
        }
    }

    // 建图结束: 存图前先对**本会话**做一次批量回环精化 (全部关键帧两两匹配 + 鲁棒位姿图,
    // 见 batch_loop_refine.h). 在线回环凑不够证据的大修正 (同一面墙被几趟画成几条线)
    // 在这里补上; 扩展建图也要做, 且必须在并入旧图之前完成, 这样合并用的是精化后的会话图.
    {
        const bool refined = engine_.refineLoopsBeforeSave();
        std::cout << "[ros1_slam] /stop_map_operation: batch loop refine "
                  << (refined ? "applied" : "not applied (unsupported / no consistent loops / failed)")
                  << std::endl;
    }

    // 扩展建图: 把精化后的本会话并入旧图 (点云/观测/关键帧)。之后的栅格质量门限、
    // xzmap 导出、pgm 生成看到的都是合并图; finalize 幂等, 重复存图不会二次合并。
    if (engine_.isExtending()) {
        rosiwit_slam::MapMergeStats st;
        if (!engine_.finalizeExtendMap(st)) {
            res.success = false;
            res.error = "MAP_EXTEND_MERGE_FAILED";
            ROS_ERROR_STREAM("[ros1_slam] /stop_map_operation: 扩展建图合并失败: " << base);
            return true;
        }
        std::cout << "[ros1_slam] /stop_map_operation: 扩展建图已合并: 旧 " << st.prior_pts
                  << " + 新 " << st.new_pts << " -> " << st.merged_pts << " 点, 关键帧 "
                  << st.prior_kf << " + " << st.new_kf
                  << (st.dropped_kf ? " (丢弃无点云 " + std::to_string(st.dropped_kf) + ")"
                                    : std::string())
                  << std::endl;
    }

    // ---- 保存前质量门限 ----
    // 以前只要点云非空就写盘并返回 success=true, 空图/全 unknown/墙体断裂的图也会
    // "保存成功", 下一次定位直接对不上. 这里先用同一条栅格生成路径体检.
    {
        rosiwit_slam::GridInfo gi;
        // 2026-12-02 审计 B-I4: 拿不到栅格只是算不出质量指标, 不是不能保存 (saveGridMap 走点云路径照样能存)
        if (!engine_.getCoreGridMap(grid_resolution_, gi) || gi.data.empty()) {
            ROS_WARN_STREAM("[ros1_slam] /stop_map_operation: \u65e0\u6cd5\u751f\u6210\u8d28\u91cf\u6307\u6807\u56fe, \u8df3\u8fc7\u8d28\u91cf\u7edf\u8ba1 (\u4ecd\u4fdd\u5b58)");
        } else {        size_t free_n = 0;
        size_t occ_n = 0;
        size_t unk_n = 0;
        for (const auto v : gi.data) {
            if (v >= 50) { ++occ_n; }
            else if (v >= 0) { ++free_n; }
            else { ++unk_n; }
        }
        const double cell = std::max(1e-6, gi.resolution * gi.resolution);
        const double free_area = static_cast<double>(free_n) * cell;
        const double total = static_cast<double>(gi.data.size());
        const double unknown_all = total > 0.0 ? static_cast<double>(unk_n) / total : 1.0;
        // 2026-12-01: unknown 口径 -> 只统计"观测过的包围盒"内部。
        // 会话路径拉长后, 画布周围全是从未观测的空白,
        // 全画布口径会自然涨到 60%+ 而被拒 (实测 61.5% vs 60%)。
        int kx0 = gi.width, kx1 = -1, ky0 = gi.height, ky1 = -1;
        for (int yy = 0; yy < gi.height; ++yy) {
            for (int xx = 0; xx < gi.width; ++xx) {
                if (gi.data[static_cast<size_t>(yy) * gi.width + xx] >= 0) {
                    if (xx < kx0) kx0 = xx;
                    if (xx > kx1) kx1 = xx;
                    if (yy < ky0) ky0 = yy;
                    if (yy > ky1) ky1 = yy;
                }
            }
        }
        size_t known_unk = 0, known_n = 0;
        for (int yy = ky0; yy <= ky1 && ky1 >= ky0; ++yy) {
            for (int xx = kx0; xx <= kx1 && kx1 >= kx0; ++xx) {
                ++known_n;
                if (gi.data[static_cast<size_t>(yy) * gi.width + xx] < 0) ++known_unk;
            }
        }
        double unknown_frac = known_n > 0
                                  ? static_cast<double>(known_unk) / static_cast<double>(known_n)
                                  : unknown_all;
        std::cout << "[ros1_slam] map quality(unknown): bbox "
                  << (unknown_frac * 100.0) << "% (all " << (unknown_all * 100.0) << "%)"
                  << std::endl;
        // 2026-12-01 修复 (现场: 扩展建图合并成功但被 67%>60% 拒绝):
        // 合并后的画布比旧图大很多 (此例 705x440 -> 807x830),
        // 新增的那一小块周围全是"从未观测", 把 unknown 从 34% 拉到 67%。
        // 口径应该一致: 在**旧图范围内**比 unknown。
        // 2026-12-01: 只要知道旧图范围就用它算 unknown —— 不依赖 extending_
        // (实测: 开关会被模式切换清掉, 结果还是用全画布 60% 导致 60.09% 被拒)
        if (extend_prior_grid_.width > 0 && !extend_prior_grid_.data.empty()) {
            size_t in_n = 0, in_unk = 0;
            for (int yy = 0; yy < gi.height; ++yy) {
                const double wy = gi.origin_y + (yy + 0.5) * gi.resolution;
                const int py = static_cast<int>((wy - extend_prior_grid_.origin_y) / gi.resolution);
                if (py < 0 || py >= extend_prior_grid_.height) continue;
                for (int xx = 0; xx < gi.width; ++xx) {
                    const double wx = gi.origin_x + (xx + 0.5) * gi.resolution;
                    const int px = static_cast<int>((wx - extend_prior_grid_.origin_x) / gi.resolution);
                    if (px < 0 || px >= extend_prior_grid_.width) continue;
                    ++in_n;
                    if (gi.data[static_cast<size_t>(yy) * gi.width + xx] < 0) ++in_unk;
                }
            }
            if (in_n > 0) {
                const double prior_view = static_cast<double>(in_unk) / static_cast<double>(in_n);
                std::cout << "[ros1_slam] map quality(extend): unknown \u5728\u65e7\u56fe\u8303\u56f4\u5185="
                          << (prior_view * 100.0) << "% (\u5168\u753b\u5e03 " << (unknown_frac * 100.0) << "%)"
                          << std::endl;
                unknown_frac = prior_view;
            }
        }
        const double map_quality_free_min_m2 =
          (ros::param::get("~map_quality_free_min_m2", map_quality_free_min_m2_))
            ? map_quality_free_min_m2_ : map_quality_free_min_m2_;
        const double map_quality_unknown_max =
          (ros::param::get("~map_quality_unknown_max", map_quality_unknown_max_))
            ? map_quality_unknown_max_ : map_quality_unknown_max_;
        // 扩展建图: 合并图的画布是 旧图∪会话, unknown 主要由旧图的大片空白边距贡献,
        // 用固定 60% 会把一张合格的老图判成不合格。基准改成"不比旧图更差"。
        const double unknown_limit =
          (extend_prior_unknown_frac_ >= 0.0)
            ? std::max(map_quality_unknown_max, extend_prior_unknown_frac_ + 0.02)
            : map_quality_unknown_max;
        std::cout << "[ros1_slam] map quality: free=" << free_area << " m2 occupied="
                  << static_cast<double>(occ_n) * cell << " m2 unknown="
                  << (unknown_frac * 100.0) << "% (limit " << (unknown_limit * 100.0)
                  << "%, +" << gi.resolution << "m, " << gi.width << "x" << gi.height << ")"
                  << std::endl;
        // 2026-12-01: unknown 占比在"会话图"上完全不可靠:
        // 画布 1364x1348 (68x67m), ray 射到 40m, 但真正有效格子只有 273 m2 ->
        // bbox 内 unknown 天然 93%. 这不是"地图差", 是"还没扫完"。
        // 改成: 靠 free_area + occupied_area 判图是不是"空/坏", unknown 只做警告。
        const double occ_area = static_cast<double>(occ_n) * cell;
        const double occ_min =
          (ros::param::get("~map_quality_occupied_min_m2", map_quality_occupied_min_m2_))
            ? map_quality_occupied_min_m2_ : map_quality_occupied_min_m2_;
        const bool too_empty = (free_area < map_quality_free_min_m2 || occ_area < occ_min);
        const bool almost_nothing = (unknown_frac > 0.98 && free_area < map_quality_free_min_m2 * 4.0);
        // 2026-12-01: **不再拦截保存**。用户建完图要不要存是用户的事,
        // 这里只把指标打出来供参考 (不改 success)。
        if (too_empty || almost_nothing) {
            ROS_WARN_STREAM("[ros1_slam] /stop_map_operation: 地图指标偏弱 (free="
                            << free_area << " m2, occupied=" << occ_area << " m2, unknown="
                            << (unknown_frac * 100.0) << "%) —— 仅提醒, 仍照常保存");
        }
        }   // end quality-metrics else (2026-12-02 B-I4)
    }

    // 整段写盘 (xzmap + pgm/yaml + 缩略图) 与载图/并发写盘互斥:
    // 之前只有 saveMapData 内部那把锁, 重命名/缩略图/PGM 读取都在锁外。
    map_adapter::MapIoGuard io_guard(/*wait_ms=*/5000);
    if (!io_guard.ok()) {
        res.success = false;
        res.error = "MAP_IO_BUSY";
        ROS_ERROR_STREAM("[ros1_slam] /stop_map_operation: map io busy (load in progress): "
                         << base);
        return true;
    }

    rosiwit_slam::MapData map_data;
    if (!engine_.exportCoreMapData(map_data) ||
        !map_adapter::saveMapData(map_data, base)) {
        res.success = false;
        res.error = "MAP_SAVE_XZMAP_FAILED";
        ROS_ERROR_STREAM("[ros1_slam] /stop_map_operation: xzmap export failed: " << base);
        return true;
    }

    // 同时补 map.pgm / map.yaml: 旧实现的地图目录里有这两个文件, 且旧
    // LocalizationSetGridMap() (legacy.cpp:373-455) 会 imread("<base>.pgm") 并读
    // "<base>.yaml" 的 resolution/origin/occupied_thresh。核心的 saveGridMap 写的正是
    // 这个格式 (grid_map_io.cpp:7-39: P5, 首行=最大 y; yaml 含 image/resolution/
    // origin/negate/occupied_thresh/free_thresh/mode)。
    // 先写临时文件再 rename: 掉电/进程被杀时不会留下"新 xzmap + 旧 pgm"的混合.
    const std::string tmp_pgm = base + ".tmp.pgm";
    const std::string tmp_yaml = base + ".tmp.yaml";
    if (!engine_.saveCoreGridMap(tmp_pgm, tmp_yaml, grid_resolution_)) {
        res.success = false;
        res.error = "MAP_SAVE_GRID_FAILED";
        ROS_ERROR_STREAM("[ros1_slam] /stop_map_operation: saveGridMap failed: " << base);
        return true;
    }
    std::remove((base + ".pgm").c_str());
    std::remove((base + ".yaml").c_str());
    if (std::rename(tmp_pgm.c_str(), (base + ".pgm").c_str()) != 0 ||
        std::rename(tmp_yaml.c_str(), (base + ".yaml").c_str()) != 0) {
        res.success = false;
        res.error = "MAP_SAVE_RENAME_FAILED";
        ROS_ERROR_STREAM("[ros1_slam] /stop_map_operation: rename tmp map failed: " << base);
        return true;
    }
    // 2026-12-01 修复: saveGridMap 写的 yaml 里 image 是临时名 (map.tmp.pgm),
    // rename 只改了文件名。导致 map_server / switch_map_pro 找不到图像 ->
    // 现场 /switch_map_pro FAILED。这里把 image 改回正式文件名。
    {
        const std::string yaml_path = base + ".yaml";
        // 2026-12-04: image 写绝对路径。旧加载器/App 在非地图目录的 cwd 下解析
        // 相对路径会找不到 pgm; base 是 /stop_map_operation 传入的绝对地图路径。
        const std::string img = base + ".pgm";
        std::ifstream fin(yaml_path);
        std::string text, line;
        while (std::getline(fin, line)) {
            if (line.compare(0, 6, "image:") == 0) text += "image: " + img + "\n";
            else text += line + "\n";
        }
        fin.close();
        std::ofstream fout(yaml_path);
        fout << text;
    }
    {
        std::cout << "[ros1_slam] saved grid map: " << base << ".pgm / " << base
                  << ".yaml (resolution=" << grid_resolution_ << ")" << std::endl;
        // 旧实现还会从同一张灰度图导出 <base>.jpg 与 <dir>/thumb.png (App 的缩略图)
        writeMapThumbnails(base);
    }

    // 2026-12-02 现场修复: 底图一落盘, 目录里的旧工作图 (<base>.overlay.pcd) 就过期了 ——
    //   它的 w 是对旧几何的, 扩展建图保存后它只有扩展前的范围。加载逻辑 (workingMapIsFresh)
    //   已经按 mtime 判过期, 这里再直接删掉: 不依赖文件系统时间精度/时钟, 下次加载一定从
    //   新底图重建。新建图到新目录时没有这个文件, 是空操作。
    {
        const std::string stale_wm = rosiwit_slam::workingMapPath(base);
        if (::remove(stale_wm.c_str()) == 0) {
            std::cout << "[ros1_slam] /stop_map_operation: 底图已更新, 删除过期工作图 " << stale_wm << std::endl;
        }
    }

    // 存图完成: 旧图基准只对本次扩展有效, 清掉避免下次误用
    extend_prior_grid_ = rosiwit_slam::GridInfo();
    extend_prior_unknown_frac_ = -1.0;
    extending_.store(false);   // 2026-12-02 B-I2: 存完图扩展会话结束, 下次 mode_switch(1) 必须重建核心

    std::string charging_json;
    if (!callTagDetect(charging_json)) {
        std::cout << "XZSlamInterFace::stopMap(), call get_charging_point failed" << std::endl;
        charging_json.clear();   // 旧实现失败时取默认构造的空串
    }

    // curr_pose_ 由 tick 线程发布时更新, 这里是另一条线程 -> 取快照
    Xz3dPose pose_snap = currentPoseSnapshot();
    if (std::fabs(pose_snap.x) < 1e-9 && std::fabs(pose_snap.y) < 1e-9) {
        // 建图模式下 tick 可能还没写过 (或刚被 reset 清过) -> 退回核心最新输出位姿。
        // 不回退的话 App 拿到的 current_pose 是 (0,0), 会以为车在地图原点
        // (实机 2026-12-01 扩展建图存图就是这样)。
        rosiwit_slam::SlamOutput out;
        if (engine_.latestOutput(out) && out.has_new_pose) {
            pose_snap.x = out.pose.trans.x();
            pose_snap.y = out.pose.trans.y();
            pose_snap.z = out.pose.trans.z();
            pose_snap.yaw = std::atan2(out.pose.rot(1, 0), out.pose.rot(0, 0));
            Eigen::Quaterniond q(out.pose.rot);
            q.normalize();
            pose_snap.q = q;
        }
    }
    res.current_pose.header.frame_id = kMapFrame;
    res.current_pose.pose.pose.position.x = pose_snap.x;
    res.current_pose.pose.pose.position.y = pose_snap.y;
    res.current_pose.pose.pose.position.z = pose_snap.z;   // **真实 z**, 不是 -0.07
    res.current_pose.pose.pose.orientation.x = pose_snap.q.x();
    res.current_pose.pose.pose.orientation.y = pose_snap.q.y();
    res.current_pose.pose.pose.orientation.z = pose_snap.q.z();
    res.current_pose.pose.pose.orientation.w = pose_snap.q.w();
    res.charging_pile_json = charging_json;
    // map_resolution / map_origin / map_negate / *_thresh / error 全部留默认空值:
    // 旧代码里那几行是注释掉的 (legacy.cpp:2506-2515), 照旧留空。
    res.success = true;
    return true;
}

bool Ros1SlamInterface::handleGlobalLocalization(std_srvs::Empty::Request&,
                                                       std_srvs::Empty::Response&) {
    // 旧实现 legacy.cpp:2634 就一行 `return true` (真正干活的是老定位模块自己)。
    // 我们把它接成**按需触发一次全局重定位**: 核心侧置 LOST 并清冷却, 下一帧进入冷启动分支
    // (localization.pipeline.relocalizer=bbs 时即全局检索; =none 时退化为有界局部重锁)。
    if (!engine_.algo()) return false;
    engine_.requestRelocalization();
    requestPublishReset(kPubResetOdomMon);
    // 展示窗口: 核心在重定位期间会短暂报 LOST, 用 5s 窗口让界面显示"定位中"(1)
    // 而不是"丢失"(2). 由 tick 读取, 服务线程不再直接写 relocating_.
    relocating_until_ = ros::WallTime::now().toSec() + 5.0;
    std::cout << "[ros1_slam] /global_localization -> relocalization requested" << std::endl;
    return true;
}

bool Ros1SlamInterface::handleDumpRecorder(std_srvs::Trigger::Request&,
                                                 std_srvs::Trigger::Response& res) {
    // 飞行记录仪手动落盘 (诊断; LOST 翻转时已自动落盘, 这里给现场排查主动触发)
    const std::string path = engine_.dumpFlightRecorder("manual");
    res.success = !path.empty();
    res.message = path.empty() ? "no frames recorded" : path;
    return true;
}

bool Ros1SlamInterface::handleFinishTask(
    xzrobot_ros_dependency::CommonBoolService::Request&,
    xzrobot_ros_dependency::CommonBoolService::Response& res) {
    // 旧 finishTask (legacy.cpp:2601-2609): 有定位实例 -> updateMap() + status=true;
    // 否则 return false 且 status 留 false。降级: 定位模式且有核心 -> true。
    if (slam_mode_ != SlamMode::LOCALIZATION || !engine_.algo()) return false;
    res.status = true;
    return true;
}

bool Ros1SlamInterface::handleStartTask(
    xzrobot_ros_dependency::CommonBoolService::Request&,
    xzrobot_ros_dependency::CommonBoolService::Response& res) {
    // 旧 startTask (legacy.cpp:2591-2599): setUpdateMapFlag() + status=true
    if (slam_mode_ != SlamMode::LOCALIZATION || !engine_.algo()) return false;
    res.status = true;
    return true;
}

bool Ros1SlamInterface::handleExpandMap(
    xzrobot_ros_dependency::UpdateMap::Request& req,
    xzrobot_ros_dependency::UpdateMap::Response& res) {
    // 对齐厂商 expandMap (xz_slam_ros1_interface.cpp:2538): 重建建图实例 +
    // 增量扩图标志 + 载入旧图 + 设置初始位姿, 之后在旧图坐标系里继续建图。
    // 我们的建图前端没有"从给定位姿开始建图"的接口 -> 新会话在自身坐标系建图,
    // 输出/保存时按 initial_pose 叠加, 存图前与旧图合并 (finalizeExtendingMap)。
    const std::string base = xzMapBase(req.map_dir);
    if (base.empty()) {
        ROS_ERROR_STREAM("[ros1_slam] update_map_operation: empty map_dir");
        res.status = false;
        return true;
    }
    if (extending_.load()) {
        ROS_WARN_STREAM("[ros1_slam] update_map_operation: 上一个扩展建图会话未保存, 重新开始: "
                        << base);
    }

    // 载旧图 + 重建核心是秒级结构操作: 投到控制线程, 与切图/存图/切模式严格串行。
    const auto cmd = req;   // 值拷贝: 超时后闭包仍在队列里, 不能引用栈对象
    auto ok = std::make_shared<std::atomic<bool>>(false);
    auto err = std::make_shared<std::string>();
    const bool done = control_.postAndWait(
        [this, base, cmd, ok, err] { *ok = doExpandMap(cmd.map_dir, base, cmd.initial_pose, *err); },
        /*timeout_ms=*/90000);
    if (!done) {
        ROS_ERROR_STREAM("[ros1_slam] update_map_operation: control thread busy > 90s, "
                         "NOT started: " << base);
        res.status = false;
        return true;
    }
    res.status = ok->load();
    if (!res.status) {
        ROS_ERROR_STREAM("[ros1_slam] update_map_operation failed: " << *err << " (" << base << ")");
    }
    return true;
}

bool Ros1SlamInterface::doExpandMap(
    const std::string& map_dir,
    const std::string& base,
    const geometry_msgs::PoseWithCovarianceStamped& init_pose,
    std::string& err) {
    if (!engine_.algo()) { err = "CORE_MISSING"; return false; }

    // 1) **先解析旧图** (80MB xzmap, 数秒~十几秒): 这段时间不动核心, 定位照常跑,
    //    不会因为"结构操作 + 传感器积压"让新前端吃到一整段历史 IMU。
    //    必须保留关键帧点云 —— 存回 xzmap 时旧区域要原样写回。
    rosiwit_slam::MapData prior;
    if (!map_adapter::loadMapData(base, prior, /*keep_keyframe_clouds=*/true)) {
        err = "MAP_LOAD_FAILED";
        return false;
    }
    // 旧图 2D 栅格 (pgm): 合并后的栅格里旧区域的 free space 靠它补回。
    // 读不到不算失败 (只有 xzmap 没 pgm 的图), 只是旧区域会显示成 unknown。
    rosiwit_slam::GridInfo prior_grid;
    extend_prior_unknown_frac_ = -1.0;
    {
        map_adapter::MapIoGuard pgm_guard(/*wait_ms=*/1000);
        if (!pgm_guard.ok() ||
            !interface_internal::loadGridPgm(base, prior_grid) ||
            prior_grid.width <= 0 || prior_grid.height <= 0) {
            ROS_WARN_STREAM("[ros1_slam] update_map_operation: 旧图 pgm 不可用, "
                            "合并后旧区域将显示为 unknown: " << base);
            prior_grid = rosiwit_slam::GridInfo();
        } else if (!prior_grid.data.empty()) {
            // 存图质量门限的相对基准: 合并图 unknown 主要由旧图的大片空白边距贡献
            size_t unk = 0;
            for (const auto v : prior_grid.data) { if (v < 0) ++unk; }
            extend_prior_unknown_frac_ =
              static_cast<double>(unk) / static_cast<double>(prior_grid.data.size());
            extend_prior_grid_ = prior_grid;   // stop 时用它把 unknown 统计限定在"旧图范围内"
            std::cout << "[ros1_slam] extend: prior pgm unknown="
                      << extend_prior_unknown_frac_ * 100.0 << "% (" << prior_grid.width << "x"
                      << prior_grid.height << ")" << std::endl;
        }
    }

    // 2) 停掉当前模式 (定位/建图) 并丢弃旧输出
    //
    // ★ 2026-12-01 修复 (实机: 扩展建图后栅格与 scan_f_map 整片旋转错位):
    //   App 给的 initial_pose 的 **yaw 不可信**。AO3 实测: 定位停在
    //   (-2.757, 8.317, -177.3°)、matching 0.924, 而 App 传来的 init 是
    //   (-3.234, 8.295, -87.3°) —— 位置差 0.5 m、**航向差 90°**。于是整段会话被
    //   转了 90° 才并进旧图 (栅格/点云都“对不上”)。
    //   扩展前核心还在定位, 它的位姿已经钉在地图上 -> 优先用它。
    // ★ 2026-12-02 坐标系约定 (这里再也不要动):
    //   - App 传的 initial_pose / 本层缓存的位姿都是 **base_footprint** 系;
    //   - beginExtendMap() 内部用 toCoreBodyPose() 做 base->雷达 (安装 +90° yaw / 杠臂),
    //     因为会话位姿和 m_extend_corr 都是雷达系的。
    //   之前版本把缓存的 base 位姿直接当 init 跳过换算 -> 整段会话错 90°。
    geometry_msgs::PoseWithCovarianceStamped eff_init = init_pose;
    {
        const auto& q = init_pose.pose.pose.orientation;
        const double qn = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        const bool app_valid = qn >= 0.5;
        bool used_cached = false;
        // 2026-12-23 修复: App 给的 yaw/位姿可能是旧的或未经核实 (历史实测偏 90°),
        // 只要当前处于定位模式且有新鲜定位结果, 优先用核心定位位姿做 map<-session 标定.
        // 之前这里只在 App 位姿为空时才回退, 与注释相反; 配合跨会话回环仍未建立时,
        // 会整段会话旋转/偏移后并入旧图 -> 叠图.
        {
            std::lock_guard<std::mutex> lk(last_loc_mu_);
            const double age = ros::WallTime::now().toSec() - last_loc_time_.load();
            const bool fresh = last_loc_time_.load() > 0.0 && age < 120.0;
            if (fresh && slam_mode_ == SlamMode::LOCALIZATION) {
                eff_init.pose.pose.position.x = last_loc_pose_.trans.x();
                eff_init.pose.pose.position.y = last_loc_pose_.trans.y();
                eff_init.pose.pose.position.z = last_loc_pose_.trans.z();
                const Eigen::Quaterniond qq(last_loc_pose_.rot);
                eff_init.pose.pose.orientation.x = qq.x();
                eff_init.pose.pose.orientation.y = qq.y();
                eff_init.pose.pose.orientation.z = qq.z();
                eff_init.pose.pose.orientation.w = qq.w();
                used_cached = true;
                std::cout << "[ros1_slam] extend: prefer last localized pose (age "
                          << age << " s; app "
                          << (app_valid ? "pose ignored" : "pose empty") << ")" << std::endl;
            } else if (!app_valid && fresh) {
                eff_init.pose.pose.position.x = last_loc_pose_.trans.x();
                eff_init.pose.pose.position.y = last_loc_pose_.trans.y();
                eff_init.pose.pose.position.z = last_loc_pose_.trans.z();
                const Eigen::Quaterniond qq(last_loc_pose_.rot);
                eff_init.pose.pose.orientation.x = qq.x();
                eff_init.pose.pose.orientation.y = qq.y();
                eff_init.pose.pose.orientation.z = qq.z();
                eff_init.pose.pose.orientation.w = qq.w();
                used_cached = true;
                std::cout << "[ros1_slam] extend: app pose empty -> use last localized pose (age "
                          << age << " s)" << std::endl;
            }
        }
        if (!used_cached) {
            if (app_valid) {
                std::cout << "[ros1_slam] extend: use app initial_pose ("
                          << init_pose.pose.pose.position.x << ", "
                          << init_pose.pose.pose.position.y << ")" << std::endl;
            } else {
                std::cout << "[ros1_slam] extend: app pose empty and no cached pose -> identity"
                          << std::endl;
            }
        }
    }
    if (!engine_.setCorePipelineMode("idle", /*wait_ms=*/3000)) {
        err = "CORE_BUSY";
        return false;
    }
    engine_.clearLatestOutput();

    // 3) 重建核心 + 注入安装外参 + 挂旧图/初始位姿 -> 切建图 (beginExtendMap 内部)
    if (!engine_.beginExtendMap(prior, prior_grid, eff_init)) {
        err = "EXTEND_BEGIN_FAILED";
        // 2026-12-02 B-I9: 此时核心已经被 resetCore 重建且在 idle, 不回滚就是"停在 FREE 无定位"。
        //   prior 刚解析好直接装回去 + 回到定位模式。
        extending_.store(false);
        const uint64_t gen = engine_.coreGeneration();
        if (engine_.loadLocalizationMapData(prior, gen) &&
            engine_.setCorePipelineMode("localization", 3000)) {
            applyInitPose(eff_init, true);
            setModeFromConfig(SlamMode::LOCALIZATION, 2000);
            clearRuntimeCaches();
            std::cerr << "[ros1_slam] extend begin FAILED -> rolled back to localization ("
                      << base << ")" << std::endl;
        } else {
            std::cerr << "[ros1_slam] extend begin FAILED and rollback FAILED: robot has NO localization ("
                      << base << ")" << std::endl;
        }
        return false;
    }

    // 4) 本层状态与"进建图"一致
    extending_.store(true);
    setCurrentMapPath(map_dir);   // 与 /switch_map 存同一份路径语义 (同一张图的快路径判断)
    publishCurrentMapDir(map_dir);
    callSetDetectMode(1);
    setWarningSuppression(true);
    if (!setModeFromConfig(SlamMode::MAPPING, /*wait_ms=*/2000)) {
        err = "MODE_SWITCH_FAILED";
        extending_.store(false);
        return false;
    }
    clearRuntimeCaches();
    std::cout << "[ros1_slam] update_map_operation: 扩展建图就绪 (" << base << "), init=("
              << init_pose.pose.pose.position.x << ", " << init_pose.pose.pose.position.y
              << ")" << std::endl;
    return true;
}

// ---------------------------------------------------------------- [T9] TF map->odom

} // namespace rosiwit_slam_ros1
