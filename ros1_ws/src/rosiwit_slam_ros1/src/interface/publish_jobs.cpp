// ============================================================================
// publish_jobs.cpp — 低价值/耗时消息: 构造 + 发布都在线程池里做
//
// 线程模型 (§docs/archive/details/ros1/ros1_thread_model.md):
//   io  线程: 订阅回调 + 20ms 心跳 (位姿/TF/slam_info/告警码, 都是小消息)
//   pool     : 点云抽稀/转换、栅格转 msg、2D 匹配、在线标定 —— 含它们自己的 publish
// 大消息不再经过任何"输出线程": ROS1 的 publish() 在调用线程上序列化, 与其来回转手,
// 不如就在算它的那条池线程上发完。这些话题没有顺序要求 (最新状态才有意义)。
//
// 去重: 每类任务一个 busy 标志, 上一份还在算就丢掉本帧。
// 生命周期: 任务体捕获 this -> AuxJobGuard + waitForAuxJobs() 保证析构时已收尾。
// ============================================================================
#include <malloc.h>
#include <chrono>
#include "ros1_slam_interface.h"

#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

#include <memory>

#include <ros/ros.h>

#include "outputs.h"

#include "convert.h"
#include "frame_utils.h"
#include "internal.h"

using namespace rosiwit_slam;
using namespace rosiwit_slam_ros1::interface_internal;

namespace rosiwit_slam_ros1 {

// ---------------------------------------------------------------- 调度 (IO/发布线程)
void Ros1SlamInterface::scheduleScanJob() {
    if (scan_job_busy_.exchange(true)) return;   // 上一帧还在转 -> 丢这帧
    aux_jobs_.submit(engine_, "pool", "scan_pub",
        [this] { buildScanMessages(); },
        [this] { scan_job_busy_.store(false); });
}

void Ros1SlamInterface::scheduleGridJob() {
    if (grid_job_busy_.exchange(true)) return;
    aux_jobs_.submit(engine_, "pool", "grid_pub",
        [this] { buildGridMessage(); },
        [this] { grid_job_busy_.store(false); });
}

void Ros1SlamInterface::scheduleGlobalMapJob() {
    if (global_map_job_busy_.exchange(true)) return;
    aux_jobs_.submit(engine_, "pool", "global_map_pub",
        [this] { buildGlobalMapMessage(); },
        [this] { global_map_job_busy_.store(false); });
}

void Ros1SlamInterface::scheduleOverlayMapJob() {
    if (overlay_map_job_busy_.exchange(true)) {
        static double busy_last = 0.0;
        const double t = ros::WallTime::now().toSec();
        if (t - busy_last >= 10.0) {
            busy_last = t;
            std::cerr << "[overlay_map] job busy, skipped" << std::endl;
        }
        return;
    }
    aux_jobs_.submit(engine_, "pool", "overlay_map_pub",
        [this] { buildOverlayMapMessage(); },
        [this] { overlay_map_job_busy_.store(false); });
}

void Ros1SlamInterface::schedulePlanarJob() {
    if (!planar_constraint_enabled_) return;
    if (planar_job_busy_.exchange(true)) return;
    // 2D 匹配是纯计算 (可能几十 ms): 放在发布线程上会直接顶住位姿/TF
    aux_jobs_.submit(engine_, "pool", "planar_step",
        [this] { planarConstraintStep(); },
        [this] { planar_job_busy_.store(false); });
}

// ---------------------------------------------------------------- 构造 (池线程)
void Ros1SlamInterface::buildScanMessages() {
    SlamOutput out;
    if (!engine_.latestOutput(out) || !out.world_cloud || out.world_cloud->empty()) return;

    const CloudType& world = *out.world_cloud;   // 核心给的就是 map 系下的当前帧
    const ros::Time stamp = out.pose.time > 0 ? ros::Time(out.pose.time) : ros::Time::now();
    const SlamMode mode = slam_mode_.load();

    // /scan_f_map 的高度带: 按机器人**当前 footprint 系**过滤, 而不是地图系里
    // 一个固定的地面 z。T_map_base_footprint = T_map_lidar * T_lidar_base_footprint,
    // 核心位姿 out.pose 是雷达位姿 (r_il = 单位阵)。TF 没准备好时回退到地图系
    // 常量地面 (旧语义), 只影响显示, 不影响匹配。
    Eigen::Matrix3d scan_z_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d scan_z_trans = Eigen::Vector3d::Zero();
    bool have_scan_z = false;
    if (engine_.computeBaseFrames(/*blocking=*/false) && engine_.baseFootprintLidar().valid) {
        // composeRightInv(T_map_lidar, T_base_footprint_lidar) = T_map_base_footprint
        // (与 outputs.cpp preparePose 同一用法; baseFootprintLidar() 给的是 T_bf_lidar).
        const rosiwit_slam::PoseStamped foot =
            composeRightInv(out.pose, engine_.baseFootprintLidar());
        scan_z_rot = foot.rot;
        scan_z_trans = foot.trans;
        have_scan_z = true;
    }

    const bool want_f = ros1_pointcloud_puber_.getNumSubscribers() > 0;              // /scan_f_map
    const bool want_dbg = debug_publish_ && pointcloud_puber_.getNumSubscribers() > 0; // /curr_scan_point

    std::shared_ptr<sensor_msgs::PointCloud2> scan_point;   // /curr_scan_point
    std::shared_ptr<sensor_msgs::PointCloud>  scan_f;       // /scan_f_map
    std::shared_ptr<nav_msgs::Path>           path;         // /mapping_path

    if (mode == SlamMode::LOCALIZATION) {
        // 定位: scan_f_map 保留 z∈(0.15,1.5) 抽稀; curr_scan_point 发**完整** map 系点云,
        // 仍然只在 debug_publish 打开时发 (用于 RViz 对照匹配源, 不做 scanShape).
        if (want_dbg) {
            scan_point = std::make_shared<sensor_msgs::PointCloud2>(
                toPointCloud2(world, kMapFrame, stamp));
        }
        if (want_f) {
            CloudType::Ptr shaped =
                have_scan_z
                    ? scanShape(world, scan_f_z_max_, 1, 0.0, scan_f_z_min_,
                                &scan_z_rot, &scan_z_trans)
                    : scanShape(world, scan_f_z_max_, 1, scan_ground_z_, scan_f_z_min_);
            if (shaped && !shaped->empty()) {
                scan_f = std::make_shared<sensor_msgs::PointCloud>(
                    toOldPointCloud(*shaped, kMapFrame, stamp));
            }
        }
    } else if (mode == SlamMode::MAPPING) {
        // 建图: curr_scan_point 无条件 (有订阅就发), scan_f_map 抽稀
        if (want_dbg) {
            scan_point = std::make_shared<sensor_msgs::PointCloud2>(
                toPointCloud2(world, kMapFrame, stamp));
        }
        if (want_f) {
            CloudType::Ptr shaped =
                have_scan_z
                    ? scanShape(world, scan_f_z_max_, 1, 0.0, scan_f_z_min_,
                                &scan_z_rot, &scan_z_trans)
                    : scanShape(world, scan_f_z_max_, 1, scan_ground_z_, scan_f_z_min_);
            if (shaped && !shaped->empty()) {
                scan_f = std::make_shared<sensor_msgs::PointCloud>(
                    toOldPointCloud(*shaped, kMapFrame, stamp));
            }
        }
        // 轨迹整条重发很贵: 10Hz 触发里只保留 1Hz 实际构造
        const double now = ros::Time::now().toSec();
        if (path_puber_.getNumSubscribers() > 0 &&
            now - last_path_build_s_.load() >= 1.0) {
            nav_msgs::Path msg;
            {
                std::lock_guard<std::mutex> lk(path_mu_);
                if (!mapping_path_msg_.poses.empty()) {
                    mapping_path_msg_.header.frame_id = kMapFrame;
                    msg = mapping_path_msg_;   // 锁内拷贝, 锁外序列化
                }
            }
            if (!msg.poses.empty()) {
                last_path_build_s_.store(now);
                path = std::make_shared<nav_msgs::Path>(std::move(msg));
            }
        }
    } else {
        return;
    }

    // 就地发布: 这些话题都是"最新状态", 丢中间帧不影响语义, 也不需要和别的线程排序
    if (scan_point) pointcloud_puber_.publish(*scan_point);
    if (scan_f)     ros1_pointcloud_puber_.publish(*scan_f);
    if (path)       path_puber_.publish(*path);
}

void Ros1SlamInterface::buildGridMessage() {
    std::shared_ptr<nav_msgs::OccupancyGrid> msg;
    const auto snap = realtime_grid_.latestPtr();
    if (snap) {
        msg = std::make_shared<nav_msgs::OccupancyGrid>(toRosGrid(*snap, kMapFrame));
        const double area = static_cast<double>(snap->width) * snap->height *
                            snap->resolution * snap->resolution;
        realtime_grid_map_area_.store(area);
        // legacy.cpp:1749 把建图面积塞进 origin.position.z
        msg->info.origin.position.z = area * 0.00001;
        setStaticMap(msg);         // shared_ptr: 不再复制 640KB
    } else {
        // 没有新栅格也照发上一张 (legacy.cpp:909 无条件 publish) —— 直接复用快照
        auto cur = staticMapSnapshot();
        if (!cur || cur->data.empty()) return;
        realtime_grid_map_puber_.publish(*cur);
        return;
    }
    realtime_grid_map_puber_.publish(*msg);   // latched: 订阅者随到随取
}

void Ros1SlamInterface::buildGlobalMapMessage() {
    try {
    // 复用缓冲: 整图直接拷进 global_map_buf_, VoxelGrid 直接吃它, 不再经过
    // PointVec 中转 + CloudType 二次拷贝 + makeShared 三次拷贝 (2026-11-29)。
    // ★2026-11-30 内存: 与 /slam/debug/overlay_map 共用**同一份**降采样缓冲 map_ds_
    //   (两份整图 DS 在 259 万点上就是 2x124 MB)。两个发布任务都在 pool 线程上,
    //   用 map_pub_mu_ 串行化 —— 之前只有 overlay 那条加锁, 这里补上 (顺带修了
    //   global_map_buf_ 的并发读写)。
    std::lock_guard<std::mutex> pub_lk(map_pub_mu_);
    if (!global_map_buf_) global_map_buf_.reset(new CloudType());
    if (!map_ds_) map_ds_.reset(new CloudType());
    const auto t0 = std::chrono::steady_clock::now();
    if (!engine_.getGlobalMap(*global_map_buf_) || global_map_buf_->empty()) return;
    const auto t1 = std::chrono::steady_clock::now();
    pcl::VoxelGrid<PointType> vg;
    vg.setLeafSize(0.3f, 0.3f, 0.3f);
    vg.setInputCloud(global_map_buf_);
    vg.filter(*map_ds_);
    ensureCloudDims(*map_ds_);
    const auto t2 = std::chrono::steady_clock::now();
    point_map_puber_.publish(toPointCloud2(*map_ds_, kMapFrame, ros::Time::now()));
    const auto t3 = std::chrono::steady_clock::now();
    debug_map_published_.store(true);
    global_map_last_pub_wall_.store(ros::WallTime::now().toSec());   // 只有真正发出去才算完成, 失败留给 startPub 重试
    {
        using ms_t = std::chrono::duration<double, std::milli>;
        const double get_ms = std::chrono::duration_cast<ms_t>(t1 - t0).count();
        const double grid_ms = std::chrono::duration_cast<ms_t>(t2 - t1).count();
        const double pub_ms = std::chrono::duration_cast<ms_t>(t3 - t2).count();
        if (get_ms + grid_ms + pub_ms > 200.0) {
            // 2026-12-08 性能观测: /global_map 在 pool 线程上取整图+VoxelGrid+序列化;
            // get_ms 那段全程持地图锁, 大会挡住入图/锚点。
            std::cout << "[global_map] raw=" << global_map_buf_->size()
                      << " pts=" << map_ds_->size()
                      << " get_ms=" << get_ms << " voxel_ms=" << grid_ms
                      << " pub_ms=" << pub_ms << std::endl;
        }
    }
    } catch (const std::exception& e) {
        std::cerr << "[global_map] publish FAILED: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "[global_map] publish FAILED (unknown)" << std::endl;
    }
}

// /slam/debug/overlay_map: 统一工作图 (intensity=**当前** w, 含本会话新提交的持久度)。
// 触发 = 首次进定位模式 + 固定 60s 兜底重发 (见 startPub)。
// 2026-11-30: 核心侧直接产出 0.3m 的轻量云 (x/y/z/intensity=当前 w, 16 B/点),
//   这里不再拷整图、不再本地 VoxelGrid。buffer 复用, 稳态下每次发布只剩序列化那一份。
void Ros1SlamInterface::buildOverlayMapMessage() {
    try {
    std::lock_guard<std::mutex> pub_lk(map_pub_mu_);
    constexpr float kOverlayLeaf = 0.3f;   // 与改造前的发布密度一致
    if (!overlay_xi_buf_) overlay_xi_buf_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    const bool ok_xi = engine_.getWorkingMapCloudXI(*overlay_xi_buf_, kOverlayLeaf);
    // 2026-12-02 审计 A-6: 这个话题就是看 w 的。拿不到 w 就不发,
    //   不再用 getGlobalMap (反射率) 冒充 —— 之前的兜底让现场看到"强度一直没变"。
    if (!ok_xi || overlay_xi_buf_->empty()) {
        static ros::WallTime last_warn;
        const ros::WallTime now_w = ros::WallTime::now();
        if (last_warn.isZero() || (now_w - last_warn).toSec() > 10.0) {
            last_warn = now_w;
            std::cerr << "[overlay_map] working map unavailable (skip publish)" << std::endl;
        }
        overlay_map_last_pub_wall_.store(now_w.toSec());   // 空也计一次尝试, 避免每帧重排
        return;
    }

    {
        sensor_msgs::PointCloud2 msg;
        pcl::toROSMsg(*overlay_xi_buf_, msg);
        msg.header.frame_id = kMapFrame;
        msg.header.stamp = ros::Time::now();
        overlay_map_puber_.publish(msg);
    }
    overlay_map_last_pub_wall_.store(ros::WallTime::now().toSec());
    // 2026-12-01 内存: 每次发布都会瞬间分配 40~100 MB (去重/序列化)。
    // glibc 不主动还给 OS, RSS 只涨不降 (AO7 实测跑 1h 涨到 2.4 GB)。
    // 这里主动归还: 发布在池线程上, 不占跟踪实时路径。
    malloc_trim(0);
    } catch (const std::exception& e) {
        std::cerr << "[overlay_map] publish FAILED: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "[overlay_map] publish FAILED (unknown)" << std::endl;
    }
}

void Ros1SlamInterface::waitForAuxJobs() { aux_jobs_.shutdown("Ros1SlamInterface"); }

void Ros1OutputsInterface::scheduleCalibJob() {
    const ros::Time now = ros::Time::now();
    if (!last_calib_update_.isZero() &&
        (now - last_calib_update_).toSec() < 2.0) {
        return;
    }
    if (calib_busy_.exchange(true)) return;
    last_calib_update_ = now;
    // 在线标定是纯计算: 原来在 50Hz 输出线程上跑, 标定变慢会直接拖 /lio_odom
    aux_jobs_.submit(engine_, "pool", "calib",
        [this] { engine_.updateCalibration(); },
        [this] { calib_busy_.store(false); });
}

void Ros1OutputsInterface::waitForAuxJobs() { aux_jobs_.shutdown("Ros1OutputsInterface"); }

}  // namespace rosiwit_slam_ros1
