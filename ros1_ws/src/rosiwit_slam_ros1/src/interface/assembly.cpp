// ============================================================================
// assembly.cpp — 兼容层的"接线"
//
// 单一职责: 把发布者/订阅者/服务/定时器注册起来 (init*), 并在构造时完成装配。
// 运行期的模式状态机 (mode_state.cpp) 与具体发布实现 (pose/cloud/services) 都不在这里。
// ============================================================================
#include "ros1_slam_interface.h"
#include "xzrobot_ros_dependency/LocationInfo.h"

#include <algorithm>
#include <atomic>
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
Ros1SlamInterface::Ros1SlamInterface(ros::NodeHandle& nh, ros::NodeHandle& pnh,
                                                 SlamAlgorithm& engine)
    : nh_(nh), pnh_(pnh), srv_nh_(nh), engine_(engine),
      debug_publish_(engine.debugPublish()),
      is_debug_(engine.isDebug()),
      use_tf_(engine.useTf()) {
    initPub();
    loadWarningCodeTable();   // 告警码表 (M6: 从本包 share 读, 不读 /opt)
    initTimerPub();
    initSub();
    initClients();
    // 服务走独立回调队列 (main.cpp 里单独起 spinner): 切图/切模式/存图的
    // 有界等待只阻塞服务线程, 不再让话题回调与定时器跟着停摆。
    srv_nh_.setCallbackQueue(&srv_queue_);
    initServer();
    // 管理命令线程 (载图/切模式/存图): 服务只投命令, 真正的执行在这里串行
    control_.start();
    // 与旧实现一致: 切建图时清空上一轮地图 (见 resetCoreAndCaches 注释)。
    // 默认开启; `_reset_on_mode_switch:=false` 可退回"不清图"的行为做 A/B。
    pnh_.param<bool>("reset_on_mode_switch", reset_on_mode_switch_, true);

    // [T9] TF: 旧实现构造里就建了 listener (legacy.cpp:94) 与 broadcaster
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>();
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>();
    // 旧 node main 第 73 行就是 `node->run()`, 而 run() 末尾会置
    // warning_code_start_task_ = true (legacy.cpp:184) —— 所以**开机时抑制窗口是开的**,
    // 之后 100 个告警 tick (rt_grid 周期, 默认 1s -> 100s) 不发告警。
    setWarningSuppression(true);
    // 地面 z 来自 base_link <- IMU; 避免 cloud timer 早于 pose timer 时用默认值.
    if (engine_.computeBaseFrames(/*blocking=*/false) && engine_.baseImu().valid) {
        scan_ground_z_ = -engine_.baseImu().t.z();
    }

    // 旧实现: 构造里按 slam_init_type_ 定初始 slam_mode_ (legacy.cpp:57-83)
    const std::string init = engine_.slamInitType();
    SlamMode m = SlamMode::FREE;
    if (init == "mapping")           m = SlamMode::MAPPING;
    else if (init == "localization") m = SlamMode::LOCALIZATION;
    setModeFromConfig(m, /*wait_ms=*/2000);
    std::cout << "[ros1_slam] slam_init_type=" << init << " -> mode=" << modeName(m)
              << " debug_publish=" << (debug_publish_ ? 1 : 0)
              << " is_debug=" << (is_debug_ ? 1 : 0)
              << " use_tf=" << (use_tf_ ? 1 : 0) << std::endl;

    // 接口层与核心共用合并后的 YAML，包含载图策略及发布设置。
    std::string yaml = engine_.configPath();
    if (yaml.empty()) yaml = ros::package::getPath("rosiwit_slam_ros1") + "/config/default.yaml";
    try {
        const YAML::Node yc = YAML::LoadFile(yaml);
        if (yc["localization"] && yc["localization"]["local_map"]) {
            const YAML::Node local = yc["localization"]["local_map"];
            keep_keyframe_clouds_ = local["keep_keyframe_clouds"].as<bool>(false);
            if (keep_keyframe_clouds_) {
                ROS_INFO("[ros1_slam] localization.local_map.keep_keyframe_clouds=true");
            } else if (local["use_map_keyframes"].as<bool>(false)) {
                ROS_WARN("[ros1_slam] use_map_keyframes=true but keep_keyframe_clouds=false; "
                         "xzmap keyframe clouds will be discarded during localization map loading");
            }
        }
        const YAML::Node grid = (yc["mapping"] && yc["mapping"]["grid"])
                                    ? yc["mapping"]["grid"] : YAML::Node();
        if (grid && grid["resolution"]) {
            grid_resolution_ = grid["resolution"].as<double>();   // 存 pgm/yaml 用
            realtime_grid_resolution_ = grid_resolution_;
        }
        if (grid && grid["realtime_resolution"]) {
            realtime_grid_resolution_ = grid["realtime_resolution"].as<double>();
        }
        // /scan_f_map 高度带: 按 base_footprint 系过滤 (不是地图系常量地面), 可配置。
        // 2026-11-28 现场要求: 0.15 ~ 2.5 m, 坡道/俯仰时跟着车体走。
        // 2026-12-09: 配置位置 global.output.scan_f_map (配置随版本走; 旧顶层位置不再读)。
        const YAML::Node sf = (yc["global"] && yc["global"]["output"] && yc["global"]["output"]["scan_f_map"])
                                  ? yc["global"]["output"]["scan_f_map"] : YAML::Node();
        if (sf) {
            if (sf["z_min"]) scan_f_z_min_ = sf["z_min"].as<double>();
            if (sf["z_max"]) scan_f_z_max_ = sf["z_max"].as<double>();
        }
        std::cout << "[ros1_slam] grid: save_res=" << grid_resolution_
                  << " realtime_res=" << realtime_grid_resolution_ << std::endl;
        std::cout << "[ros1_slam] scan_f_map: footprint z band = "
                  << scan_f_z_min_ << " ~ " << scan_f_z_max_ << " m" << std::endl;
        // C2b: 2D 平面约束开关 (localization.planar_constraint.enabled).
        if (yc["localization"] && yc["localization"]["planar_constraint"]) {
            const YAML::Node pc = yc["localization"]["planar_constraint"];
            if (pc["enabled"]) planar_constraint_enabled_ = pc["enabled"].as<bool>();
        }
        // 2026-12-31: 长走廊强度 landmark (corridor.reflector_landmark): 2D 激光高强点透传给核心.
        if (yc["localization"] && yc["localization"]["corridor"] &&
            yc["localization"]["corridor"]["reflector_landmark"]) {
            const YAML::Node lm = yc["localization"]["corridor"]["reflector_landmark"];
            if (lm["enabled"]) corridor_landmark_enabled_ = lm["enabled"].as<bool>();
            if (lm["use_scan2d"]) corridor_landmark_scan2d_ = lm["use_scan2d"].as<bool>();
            if (lm["scan2d_intensity_min"]) {
                corridor_landmark_scan2d_intensity_min_ = lm["scan2d_intensity_min"].as<double>();
            }
        }
        if (corridor_landmark_enabled_ && corridor_landmark_scan2d_) {
            pnh_.param<std::string>("lidar_frame", corridor_landmark_lidar_frame_,
                                    corridor_landmark_lidar_frame_);
        }
        // 2026-12-28: AMCL / NDT 是两条独立的辅助定位线, 各有自己的 enabled 开关:
        //   localization.amcl.enabled (默认 false: 关闭 AMCL/2D 激光定位)
        //   localization.ndt.enabled  (默认 true) + localization.ndt.source = 2d_laser | 3d_projection
        // 旧总开关 localization.use_2d_assist 仅在对应新键缺失时作为兼容回落.
        bool amcl_line_enabled = true;
        bool ndt_line_enabled = true;
        rosiwit_slam::NdtSource ndt_source = rosiwit_slam::NdtSource::Projected3d;
        if (yc["localization"]) {
            const YAML::Node loc = yc["localization"];
            const YAML::Node u2 = loc["use_2d_assist"];
            const bool legacy_u2 = (u2 && u2.IsScalar()) ? u2.as<bool>(true) : true;
            const YAML::Node am = loc["amcl"];
            if (am && am["enabled"] && am["enabled"].IsScalar()) {
                amcl_line_enabled = am["enabled"].as<bool>(true);
            } else if (u2 && u2.IsScalar()) {
                amcl_line_enabled = legacy_u2;
            }
            const YAML::Node nd = loc["ndt"];
            if (nd && nd["enabled"] && nd["enabled"].IsScalar()) {
                ndt_line_enabled = nd["enabled"].as<bool>(true);
            } else if (u2 && u2.IsScalar()) {
                ndt_line_enabled = legacy_u2;
            }
            if (nd && nd["source"] && nd["source"].IsScalar()) {
                bool src_ok = true;
                const std::string src_raw = nd["source"].as<std::string>();
                ndt_source = rosiwit_slam::parseNdtSource(src_raw, &src_ok);
                if (!src_ok) {
                    ROS_WARN_STREAM("[ros1_slam] localization.ndt.source='" << src_raw
                                    << "' unknown (2d_laser | 3d_projection) -> 3d_projection");
                }
            }
            // 旧总开关 localization.use_2d_assist=false 仍作为总关闭: 两条线都不生效.
            if (u2 && u2.IsScalar() && !legacy_u2) {
                amcl_line_enabled = false;
                ndt_line_enabled = false;
            }
        }
        ndt_source_2d_laser_ = (ndt_source == rosiwit_slam::NdtSource::Laser2d);
        // 2026-12-05: 电梯/走廊/全局辅助定位的 2D provider (localization.elevator.provider;
        // 兼容旧 localization.elevator.mode): none | amcl | amcl_primary | ndt.
        // "可信"口径与核心的绝对强锚共用 localization.absolute.strong_* (同一份 YAML, 核心直接读).
        std::string elevator_provider_raw;
        std::string elevator_mode_legacy;
        if (yc["localization"] && yc["localization"]["elevator"]) {
            const YAML::Node el = yc["localization"]["elevator"];
            if (el["provider"] && el["provider"].IsScalar()) {
                elevator_provider_raw = el["provider"].as<std::string>();
            }
            if (el["mode"] && el["mode"].IsScalar()) {
                elevator_mode_legacy = el["mode"].as<std::string>();
            }
            if (el["roi_radius"]) amcl_roi_radius_ = el["roi_radius"].as<double>();
            if (el["handover_timeout"]) amcl_handover_timeout_ = el["handover_timeout"].as<double>();
            if (el["init_sigma_xy"]) amcl_init_sigma_xy_ = el["init_sigma_xy"].as<double>();
            if (el["init_sigma_yaw_deg"]) amcl_init_sigma_yaw_deg_ = el["init_sigma_yaw_deg"].as<double>();
            if (el["min_updates"]) amcl_min_updates_ = el["min_updates"].as<int>();
            if (el["healthy_update_hz"]) amcl_healthy_update_hz_ = el["healthy_update_hz"].as<double>();
            if (el["healthy_feed_hz"]) amcl_healthy_feed_hz_ = el["healthy_feed_hz"].as<double>();
            if (el["feed_min_trans"]) amcl_feed_min_trans_ = el["feed_min_trans"].as<double>();
            if (el["feed_min_yaw"]) amcl_feed_min_yaw_ = el["feed_min_yaw"].as<double>();
            if (el["min_explained"]) amcl_min_explained_ = el["min_explained"].as<double>();
            if (el["min_cluster_weight"]) amcl_min_cluster_weight_ = el["min_cluster_weight"].as<double>();
            if (el["amcl"]) {
                const YAML::Node am = el["amcl"];
                if (am["min_particles"]) amcl_min_particles_ = am["min_particles"].as<int>();
                if (am["max_particles"]) amcl_max_particles_ = am["max_particles"].as<int>();
                if (am["sigma_hit"]) amcl_sigma_hit_ = am["sigma_hit"].as<double>();
                if (am["max_beams"]) amcl_max_beams_ = am["max_beams"].as<int>();
                if (am["odom_alpha"]) amcl_odom_alpha_ = am["odom_alpha"].as<double>();
                if (am["recovery"]) amcl_recovery_ = am["recovery"].as<bool>();
            }
            // 试验模式 ndt (2026-12-21): 3D 点云压扁成虚拟 2D 扫描 + 2D NDT 配准的参数
            if (el["ndt"]) {
                const YAML::Node nd = el["ndt"];
                if (nd["z_min"]) ndt_z_min_ = nd["z_min"].as<double>();
                if (nd["z_max"]) ndt_z_max_ = nd["z_max"].as<double>();
                if (nd["scan_min_range"]) ndt_scan_min_range_ = nd["scan_min_range"].as<double>();
                if (nd["scan_max_range"]) ndt_scan_max_range_ = nd["scan_max_range"].as<double>();
                if (nd["bin_deg"]) ndt_scan_bin_rad_ = nd["bin_deg"].as<double>() * M_PI / 180.0;
                if (nd["resolution"]) ndt_resolution_ = nd["resolution"].as<double>();
                if (nd["min_score"]) ndt_min_score_ = nd["min_score"].as<double>();
            }
        }
        // 自过滤盒: 与建图前端 mapping.frontend.self_filter 读同一组数 (压扁 3D 点云时去掉车体自身回波)
        if (yc["mapping"] && yc["mapping"]["frontend"] && yc["mapping"]["frontend"]["self_filter"]) {
            const YAML::Node sf = yc["mapping"]["frontend"]["self_filter"];
            if (sf["enabled"]) ndt_self_filter_ = sf["enabled"].as<bool>();
            if (sf["x_min"]) ndt_self_x_min_ = sf["x_min"].as<double>();
            if (sf["x_max"]) ndt_self_x_max_ = sf["x_max"].as<double>();
            if (sf["y_min"]) ndt_self_y_min_ = sf["y_min"].as<double>();
            if (sf["y_max"]) ndt_self_y_max_ = sf["y_max"].as<double>();
            if (sf["z_min"]) ndt_self_z_min_ = sf["z_min"].as<double>();
            if (sf["z_max"]) ndt_self_z_max_ = sf["z_max"].as<double>();
        }
        // provider: none = 关闭 2D 辅助定位; amcl/amcl_primary = AMCL 线 (2D 激光粒子滤波);
        //           ndt = NDT 线 (source=2d_laser 用 /scan, source=3d_projection 用压扁 3D 点云).
        // 两条线独立启用/关闭, provider 在场景内二选一; 对应线关闭时退化为 none.
        bool mode_recognized = true;
        const std::string elevator_mode_raw =
            rosiwit_slam::resolveElevatorProviderName(elevator_provider_raw, elevator_mode_legacy);
        const rosiwit_slam::Elevator2dMode elevator_mode =
            rosiwit_slam::effectiveElevator2dMode(amcl_line_enabled, ndt_line_enabled,
                                                  elevator_mode_raw, &mode_recognized);
        aux2d_enabled_ = rosiwit_slam::elevator2dEnabled(elevator_mode);
        ndt_mode_ = rosiwit_slam::elevator2dUsesNdt(elevator_mode);
        elevator_mode_ = rosiwit_slam::elevator2dModeName(elevator_mode);
        if (!mode_recognized) {
            ROS_WARN_STREAM("[ros1_slam] localization.elevator.provider='" << elevator_mode_raw
                             << "' unknown (none | amcl | amcl_primary | ndt) -> treated as amcl");
        }
        if (elevator_mode == rosiwit_slam::Elevator2dMode::None && elevator_mode_raw != "none") {
            const rosiwit_slam::Elevator2dMode parsed_provider =
                rosiwit_slam::parseElevator2dMode(elevator_mode_raw);
            if (parsed_provider == rosiwit_slam::Elevator2dMode::Ndt && !ndt_line_enabled) {
                ROS_WARN_STREAM("[ros1_slam] localization.elevator.provider='ndt' but "
                                "localization.ndt.enabled=false -> 2D assist disabled");
            } else if (!amcl_line_enabled) {
                ROS_WARN_STREAM("[ros1_slam] localization.elevator.provider='" << elevator_mode_raw
                                << "' but localization.amcl.enabled=false -> 2D assist disabled");
            }
        }
        const bool elevator_primary2d = rosiwit_slam::elevator2dIsPrimary(elevator_mode);
        if (yc["localization"] && yc["localization"]["absolute"]) {
            const YAML::Node ab = yc["localization"]["absolute"];
            if (ab["strong_sigma"]) amcl_strong_sigma_ = ab["strong_sigma"].as<double>();
            if (ab["strong_yaw_sigma"]) amcl_strong_yaw_sigma_ = ab["strong_yaw_sigma"].as<double>();
        }
        std::cout << "[ros1_slam] 2d: amcl.enabled=" << (amcl_line_enabled ? "on" : "off")
                  << " ndt.enabled=" << (ndt_line_enabled ? "on" : "off")
                  << " ndt.source=" << rosiwit_slam::ndtSourceName(ndt_source)
                  << " provider=" << elevator_mode_raw
                  << " effective=" << elevator_mode_
                  << " (core_2d_primary=" << (elevator_primary2d ? "on" : "off") << ")"
                  << (aux2d_enabled_ ? "" : " (2D localization off)")
                  << (ndt_mode_ ? " (ndt: 2D NDT)" : "")
                  << " amcl_roi_radius=" << amcl_roi_radius_ << "m"
                  << " core_absolute=" << (engine_.useAbsolute() ? "on" : "off")
                  << " handover_timeout=" << amcl_handover_timeout_
                  << " init_sigma_xy=" << amcl_init_sigma_xy_
                  << " init_sigma_yaw=" << amcl_init_sigma_yaw_deg_ << "deg"
                  << " particles=" << amcl_min_particles_ << "~" << amcl_max_particles_ << std::endl;
        if (ndt_mode_) {
            pnh_.param<std::string>("lidar_frame", ndt_lidar_frame_, ndt_lidar_frame_);
            std::cout << "[ros1_slam] ndt: source=" << rosiwit_slam::ndtSourceName(ndt_source)
                      << " z band " << ndt_z_min_ << "~" << ndt_z_max_
                      << "m (base_link), range " << ndt_scan_min_range_ << "~" << ndt_scan_max_range_
                      << "m, bin " << ndt_scan_bin_rad_ * 180.0 / M_PI << "deg, resolution "
                      << ndt_resolution_ << "m, min_score " << ndt_min_score_
                      << ", self_filter=" << (ndt_self_filter_ ? "on" : "off") << std::endl;
        }
        if (aux2d_enabled_ && !engine_.useAbsolute()) {
            ROS_WARN_STREAM("[ros1_slam] localization.elevator.provider=" << elevator_mode_
                            << " but localization.absolute.enabled=false: the 2D pose is ignored by"
                               " the core"
                            << (elevator_primary2d ? " (2D primary needs it; core falls back to amcl)" : ""));
        }
        // ndt source=3d_projection: 订阅 3D 雷达点云 (与引擎订阅同一话题), 压扁成虚拟 2D 扫描.
        // initSub() 在配置解析之前已跑过, 所以放在这里订阅. source=2d_laser 走 /scan 缓存, 不订阅点云.
        if (ndt_mode_ && !ndt_source_2d_laser_) {
            const std::string lidar_topic = engine_.lidarTopic();
            if (!lidar_topic.empty()) {
                lidar_scan_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(
                    lidar_topic, 10, &Ros1SlamInterface::lidarCloudCB, this);
                std::cout << "[ros1_slam] ndt: subscribed 3D lidar cloud '" << lidar_topic << "'"
                          << std::endl;
            } else {
                ROS_WARN("[ros1_slam] ndt: engine lidar topic is empty -> no scan source");
            }
        }
    } catch (const std::exception& e) {
        ROS_WARN_STREAM("[ros1_slam] config parse failed: " << e.what());
    }
    // **实时 /map 走核心的 generateGridMap 路径** (逐帧观测 + 地面处理), 与存 pgm 完全一致。
    // 之前是自己拿合并后的全局点云 gen->build(), 没有地面处理 -> 实时图有地面噪点而 pgm 干净。
    realtime_grid_.setGridSource([this](std::shared_ptr<const rosiwit_slam::GridInfo>& out) {
        if (slam_mode_ != SlamMode::MAPPING) return false;   // 非建图模式没必要算
        // 没人订阅 /map 时不做全量栅格重建: ray casting 是 O(点数) 的重活,
        // 0.05/0.3 反复重建都会挤占后端线程. 最终 0.05 图由 save_grid_map 服务生成.
        if (realtime_grid_map_puber_.getNumSubscribers() == 0) return false;
        // 2026-12-08 14003AO7: 建图前端已经积压时，实时 /map 让路。
        // 它是可选的导航显示；继续以 1Hz 和跟踪线程抢 CPU 会让队列越积越满，
        // 丢帧后 LIO 拿到带间隔的数据直接发散（设备台架: 同场景不开栅格 0 次过载，
        // 开 0.05 栅格 67 次过载/丢 156 帧；前端约 1.3 核，栅格线程约 0.5 核，
        // 整机已接近 8 核上限）。积压解除后自动恢复，健康时仍是 1Hz。
        {
            TrackingWindow tw;
            bool overloaded = false;
            // 2026-12-08 14003AO7: 让路必须有时限 —— 原来 overloaded 为真就一直不重建,
            // /map 会长时间停更 (App 看图像卡死)。现在最多让路 2s, 之后强制重建一次;
            // 0.1.10 的局部射线范围 (窗口+10m) 已经把这个重建的成本压下来。
            static std::atomic<long long> last_ok_ns{0};
            const long long now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            if (engine_.trackingWindow(tw, overloaded) && overloaded &&
                now_ns - last_ok_ns.load() < 2000000000LL) {
                return false;
            }
            last_ok_ns.store(now_ns);
        }
        return engine_.getRealtimeGrid(realtime_grid_resolution_, out);
    });
    // 重算频率与发布频率一致 (旧实现是"发布前若变了就重算")
    realtime_grid_.start(static_cast<double>(engine_.rtGridPublishHz() > 0
                                                 ? engine_.rtGridPublishHz()
                                                 : 1),
                         rosiwit_common::kNiceHeavyBackground);   // 2026-12-05: 重活档 (它取栅格时曾占住跟踪线程的锁)
}

Ros1SlamInterface::~Ros1SlamInterface() {
    // 关停顺序:
    //   1) 控制线程: 关闸 (不再接命令) 并把正在跑的载图/存图做完
    //   2) 线程池任务: 等它们收尾 (任务体捕获 this)
    //   3) 之后才析构发布者/订阅者
    control_.stop();
    waitForAuxJobs();
}

void Ros1SlamInterface::initPub() {
    // legacy.cpp:282-297 逐字: 名字 / 类型 / queue / latch 都不改
    point_map_puber_ = nh_.advertise<sensor_msgs::PointCloud2>("global_map", 1, true);
    grip_map_puber_ = nh_.advertise<nav_msgs::OccupancyGrid>("global_grid_map", 1, true);
    overlay_map_puber_ = nh_.advertise<sensor_msgs::PointCloud2>("slam/debug/overlay_map", 1, true);
    session_map_puber_ = nh_.advertise<sensor_msgs::PointCloud2>("slam/debug/session_map", 1, true);
    // 2026-12-06: 取代 /slam/debug/loc_stats。带格式的人可读 JSON (定位/建图/跟踪线程/生效的配置), 1Hz 有订阅才发。
    motion_quality_pub_ = nh_.advertise<std_msgs::String>("/slam/motion_quality", 1);
    debug_state_puber_ = nh_.advertise<std_msgs::String>("/slam/debug/state", 10);
    amcl_particles_puber_ = nh_.advertise<geometry_msgs::PoseArray>("slam/debug/amcl_particles", 5);
    amcl_pose_puber_ = nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("slam/debug/amcl_pose", 10);
    // [偏离 legacy] 这里加 latching: 厂商原版是非 latched, 靠 1Hz 重发兜底,
    // 但 App/导航在两次重发之间启动会短暂"地图空白"。latching 对消费端无副作用。
    realtime_grid_map_puber_ = nh_.advertise<nav_msgs::OccupancyGrid>("/map", 1, true);
    pointcloud_puber_ = nh_.advertise<sensor_msgs::PointCloud2>("curr_scan_point", 10);
    ros1_pointcloud_puber_ = nh_.advertise<sensor_msgs::PointCloud>("scan_f_map", 10);
    submap_puber_ = nh_.advertise<sensor_msgs::PointCloud2>("curr_submap_point", 10);
    pose_puber_ = nh_.advertise<geometry_msgs::PoseStamped>("curr_localization_pose", 10);
    path_puber_ = nh_.advertise<nav_msgs::Path>("mapping_path", 10);
    slam_info_puber_ = nh_.advertise<xzrobot_ros_dependency::SlamInfo>("slam/info", 10);
    current_map_dir_puber_ = nh_.advertise<std_msgs::String>("/slam/current_map_dir", 1, true);
    publishCurrentMapDir(currentMapPath());
    // 注: 不发布 /location_info —— 厂商节点不发它, App 只订 /slam/info。
    // [偏离 legacy] latched: 瞬时故障码不会因订阅端晚到而漏掉
    warning_code_puber_ = nh_.advertise<std_msgs::String>("slam_warning_code", 1, true);
}

void Ros1SlamInterface::publishCurrentMapDir(const std::string& dir) {
    std_msgs::String msg;
    msg.data = dir;
    current_map_dir_puber_.publish(msg);
}

void Ros1SlamInterface::initTimerPub() {
    // 厂商 legacy.cpp:254-255 先按 publish_hz_ 算, 紧接着硬编码覆盖成 0.1 —— 也就是说真机上
    // 这个参数**从来没生效**。为保持接口时序与真机一致, 这里同样固定 0.1s, 并把配置项删掉
    // (留着会让人以为能调, 实际不生效)。
    const double pub_time_gap = 0.1;
    double rt_hz = static_cast<double>(engine_.rtGridPublishHz());
    if (!(rt_hz > 0.0)) rt_hz = 1.0;
    const double rt_gap = 1.0 / rt_hz;

    std::cout << "[ros1_slam] timers: pub=" << pub_time_gap << "s, pose=tick(20ms), rt_grid="
              << rt_gap << "s (rt_grid_map_publish_hz=" << engine_.rtGridPublishHz()
              << ")" << std::endl;

    point_cloud_mapping_timer_ = nh_.createTimer(
        ros::Duration(pub_time_gap), &Ros1SlamInterface::timerPublishLocalCloudAndSubmap, this);
    // 位姿 / TF / slam/info / 告警码: 20ms 心跳定时器, 跑在 io 线程上。
    // 这些全是小消息 (µs 级序列化), io 线程上的重活已经全部搬进线程池,
    // 所以不会再出现"切图期间界面冻结"。
    heartbeat_timer_ = nh_.createTimer(
        ros::Duration(0.02), &Ros1SlamInterface::timerHeartbeat, this);
    realtime_grid_map_timer_ = nh_.createTimer(
        ros::Duration(rt_gap), &Ros1SlamInterface::timerPublishRealtimeGridMap, this);
    // 告警定时器与 rt_grid 同周期 (legacy.cpp:267)
    warning_code_timer_ = nh_.createTimer(
        ros::Duration(rt_gap), &Ros1SlamInterface::timerPublishWarningCode, this);
}

// ---------------------------------------------------------------- 模式







// ---------------------------------------------------------------- [T6] 输入


// ---------------------------------------------------------------- [T6] 订阅

void Ros1SlamInterface::initSub() {
    // 旧 startSub (legacy.cpp:193-215) 一共 7 个订阅:
    //   imu + lidar (由 laser_type 分两个分支选话题)  -> 已在 SlamAlgorithm 里按 laser_type 复刻
    //   initialpose                                  -> 引擎已经订阅 (行为一致), 不重复
    //   scan / odom / lift/state / lift_type         -> 这里补上
    // 所以可观测的订阅集合与旧实现一致, 只是前 3 个的句柄在引擎里。
    scan_sub_ = nh_.subscribe<sensor_msgs::LaserScan>(
        "scan", 10, &Ros1SlamInterface::laserScanCB, this);
    chassis_odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(
        "odom", 100, &Ros1SlamInterface::chassisOdomCB, this);
    lift_state_sub_ = nh_.subscribe<std_msgs::String>(
        "lift/state", 10, &Ros1SlamInterface::liftStateCB, this);
    lift_type_sub_ = nh_.subscribe<std_msgs::String>(
        "lift_type", 10, &Ros1SlamInterface::liftTypeCB, this);

    // 下视地面 3DoF VO 相对里程 (2026-12-15): 开关与轮速一致, 读
    // global.input.use_vo_odom / vo_odom_topic。关着时零开销。
    vo_odom_topic_.clear();
    if (engine_.useVoOdom() && !engine_.voOdomTopic().empty()) {
        vo_odom_topic_ = engine_.voOdomTopic();
        vo_odom_sub_ = nh_.subscribe<geometry_msgs::PoseWithCovarianceStamped>(
            vo_odom_topic_, 50, &Ros1SlamInterface::voOdomCB, this);
        std::cout << "[ros1_slam] vo odom subscribed: " << vo_odom_topic_ << std::endl;
    } else {
        std::cout << "[ros1_slam] vo odom disabled (global.input.use_vo_odom=false)"
                  << std::endl;
    }
    // 顶视鱼眼辅助 VO: 独立开关和独立话题, 不依赖 use_vo_odom。
    fisheye_vo_topic_.clear();
    if (engine_.useFisheyeVo() && !engine_.fisheyeVoOdomTopic().empty()) {
        fisheye_vo_topic_ = engine_.fisheyeVoOdomTopic();
        fisheye_vo_sub_ = nh_.subscribe<geometry_msgs::PoseWithCovarianceStamped>(
            fisheye_vo_topic_, 50, &Ros1SlamInterface::voOdomCB, this);
        std::cout << "[ros1_slam] fisheye vo subscribed: " << fisheye_vo_topic_
                  << std::endl;
    } else {
        std::cout << "[ros1_slam] fisheye vo disabled (global.input.use_fisheye_vo=false)"
                  << std::endl;
    }

    // 引擎的输入钩子: 复刻旧的 get_imu_data_/get_laser_data_ 门控
    engine_.setInputSeenHook([this](bool is_lidar) {
        if (is_lidar) have_laser_ = true; else have_imu_ = true;
        tickFreqWindow(is_lidar);   // [T7] 1s 频率窗口 -> 20003001/20003002
    });
    std::cout << "[ros1_slam] subscribed: scan, odom, lift/state, lift_type "
              << "(imu/lidar/initialpose 由 SlamAlgorithm 订阅)" << std::endl;
}
void Ros1SlamInterface::initClients() {
    tag_detect_client_ =
        nh_.serviceClient<xzrobot_ros_dependency::TagDetect>("get_charging_point");
    set_detect_mode_client_ =
        nh_.serviceClient<xzrobot_ros_dependency::CommonIntRequestService>("set_detect_mode");
    switch_map_pro_client_ =
        nh_.serviceClient<xzrobot_ros_dependency::SwitchMap>("/switch_map_pro");
}
void Ros1SlamInterface::initServer() {
    // legacy.cpp:235-242 逐字 (注意 update_map_operation 没有前导 '/', 解析到全局同名)
    srv_mode_switch_ = srv_nh_.advertiseService("/slam/mode_switch",
        &Ros1SlamInterface::handleModeSwitch, this);
    srv_switch_map_ = srv_nh_.advertiseService("/switch_map",
        &Ros1SlamInterface::handleSwitchMap, this);
    srv_relocation_ = srv_nh_.advertiseService("/relocation",
        &Ros1SlamInterface::handleRelocation, this);
    srv_stop_map_ = srv_nh_.advertiseService("/stop_map_operation",
        &Ros1SlamInterface::handleStopMap, this);
    srv_global_loc_ = srv_nh_.advertiseService("/global_localization",
        &Ros1SlamInterface::handleGlobalLocalization, this);
    srv_dump_recorder_ = srv_nh_.advertiseService("/slam/dump_recorder",
        &Ros1SlamInterface::handleDumpRecorder, this);
    srv_finish_task_ = srv_nh_.advertiseService("/finish_task",
        &Ros1SlamInterface::handleFinishTask, this);
    srv_start_task_ = srv_nh_.advertiseService("/start_task",
        &Ros1SlamInterface::handleStartTask, this);
    srv_expand_map_ = srv_nh_.advertiseService("update_map_operation",
        &Ros1SlamInterface::handleExpandMap, this);

    // 注: 不再提供 /localization/* 别名服务 —— 真机 App 只用 /relocation 与
    // /switch_map, 多余别名属于「私加接口」(2026-11-20 审计后移除)。
}

} // namespace rosiwit_slam_ros1
