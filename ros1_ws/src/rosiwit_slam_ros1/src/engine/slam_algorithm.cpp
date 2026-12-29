// ============================================================================
// slam_algorithm.cpp — 算法实例的生命周期
//
// 只负责一件事: 把一个 ROS-free 的核心算法"跑起来"并管住它的线程。
//   * 构造/析构、start()/shutdown() (FrontEnd + 50Hz tick + 50Hz publish);
//   * 输入入队后的处理链入口 (processImu/processLidar 见 input_pipeline.cpp);
//   * 核心输出的快照 (onOutput/latestOutput) 与 initial pose 落地。
// 不在这里做的事: 配置装配 (config_bridge)、外参解析 (mount_frames)、
// 点云转换 (cloud_utils)、与核心的持锁边界 (core_gateway)。
// ============================================================================
#include "slam_algorithm.h"

#include <ros/package.h>

#include <yaml-cpp/yaml.h>
#include "slam_core/diagnostics.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <algorithm>
#include <chrono>
#include <future>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sys/stat.h>
#include <sys/types.h>

#include "slam_core/slam_factory.h"
#include "slam_core/slam_pipeline.h"

namespace rosiwit_slam_ros1 {

using namespace rosiwit_slam;









SlamAlgorithm::SlamAlgorithm(ros::NodeHandle& nh, ros::NodeHandle& pnh,
                             rosiwit_common::IExecutor* executor)
    : nh_(nh), pnh_(pnh), executor_(executor) {

    std::string algo_name = "fast_lio2_pipeline";
    // 顶层算法由 SlamFactory 注册表决定; 目前只有一个实现, 不再用 ROS 参数选择.
    {
        const auto names = SlamFactory::listNames();
        algo_name = names.empty() ? std::string() : names.front();
    }
    if (algo_name.empty()) { ROS_FATAL("no SLAM algorithm registered"); ros::shutdown(); return; }

    // 配置装配拆到 config_bridge.cpp (S1): 校准 / 输入 / 核心注入 三段各自独立,
    // 构造函数只负责"按顺序装配 + 建核心"。
    initCalibrationConfig();
    bool vo_enabled = false, odom_enabled = false, absolute_enabled = false;
    loadInputConfig(vo_enabled, odom_enabled, absolute_enabled);
    prepareCoreConfig();


    algo_ = SlamFactory::create(algo_name);
    if (!algo_) { ROS_FATAL("unknown algo: %s", algo_name.c_str()); ros::shutdown(); return; }
    algo_raw_ = algo_.get();
    // 把线程池交给核心: 重定位建库 / 全局搜索改投池, 核心不再自己 new 线程。
    // (未注入时核心保持原有自带线程行为)
    if (executor_) algo_->setExecutor(executor_);
    base_ = dynamic_cast<SlamBase*>(algo_.get());
    if (!algo_->init(config_path_)) { ROS_FATAL("init failed"); ros::shutdown(); return; }
    applyMountToCore();   // 安装外参(URDF/TF)注入核心: 扫描变换 + 偏航轴统一来源
    algo_->setOutputCallback([this](const SlamOutput& o) { onOutput(o); });

    // 输入订阅由 SlamRosNode 统一负责 (本类只暴露 onXxxMsg), 避免"一个进程两处订阅"。
    // 轮式里程计由 Ros1SlamInterface 统一订阅并喂核心, 避免同一份 /odom 注入两次。
    (void)odom_enabled;
    vo_enabled_ = vo_enabled;
    absolute_enabled_ = absolute_enabled;

    ok_ = true;
    ROS_INFO("rosiwit_slam_ros1 ready: algo=%s imu=%s lidar=%s",
             algo_name.c_str(), cfg_.imu_topic.c_str(), cfg_.lidar_topic.c_str());
    // 必须能被读到: 用 std::cout + endl 而不是 ROS_INFO —— roslaunch 把 stdout 重定向到
    // 管道时是块缓冲的, ROS_INFO 要等缓冲满才落盘, 实测在 `roslaunch ... | head` 里看不到。
    // (约定: 所有"上机器人后要核对"的启动日志都用 std::cout << ... << std::endl)
    std::cout << "[slam_algo] config=" << (config_path_.empty() ? "(none)" : config_path_)
              << " imu=" << cfg_.imu_topic
              << " lidar=" << cfg_.lidar_topic << std::endl;
}

SlamAlgorithm::~SlamAlgorithm() { shutdown(); }

void SlamAlgorithm::start()
{
    if (!ok_ || frontend_) { return; }
    // FrontEnd: 唯一消费帧的线程 (替代原 50Hz processCB 里的 tryPopAndProcess)
    frontend_.reset(new rosiwit_common::Thread("slam_fe",
        [this](rosiwit_common::CancelToken token) { frontendLoop(token); }));
    // 发布不再由引擎驱动: 小消息走 io 线程的 20ms 定时器, 大消息在线程池任务里
    // 就地 publish (见 docs/archive/details/ros1/ros1_thread_model.md)。
    ROS_INFO("[slam_algo] started: frontend thread%s",
             executor_ ? " (+ injected executor)" : "");
}

void SlamAlgorithm::shutdown()
{
    // 顺序: 停止接收 -> 唤醒并等 FrontEnd -> 停 tick。
    // 注意 executor 由组装根关闭, 这里不能碰 (LOST 时还要投递飞行记录)。
    input_.close();
    if (frontend_) { frontend_->requestStop(); frontend_->join(); frontend_.reset(); }
    // 后端的线程是 abandon 语义 (可能卡在 Ceres 里), 退出前给它一个有界窗口,
    // 免得进程在静态对象析构时还有线程在跑 (I6)。
    if (algo_raw_) { algo_raw_->waitForBackgroundIdle(2000); }
}

void SlamAlgorithm::frontendLoop(rosiwit_common::CancelToken token)
{
    // ★跟踪线程优先 (2026-12-05)。这条线程是唯一消费 IMU/雷达帧的线程 (激光-惯性里程计在这里跑):
    //   它被打爆 = 丢 IMU = 里程计发散 (14004361 实测: 扩展建图一动车每秒只处理 28 个 IMU)。
    //   整机过载时它必须排在后台线程前面:
    //     - 尽量 nice(-5): 需要 CAP_SYS_NICE, 设不上就保持 0 (不算错误);
    //     - 后台线程 (栅格重建 / 发布 / 后端) 各自降了优先级 (kNiceBackground / kNiceHeavyBackground)。
    //   不碰 SCHED_FIFO/RR (系统级实时优先级让整机硬重启过, 见部署手册 §4.1)。
    //   结果**必须打日志**: 优先级没生效时要看得出来。
    const int fe_nice = rosiwit_common::setCurrentThreadNice(rosiwit_common::kNiceTracking);
    std::cout << "[slam_algo] tracking thread (slam_fe) nice=" << fe_nice
              << (fe_nice <= rosiwit_common::kNiceTracking
                      ? "" : " (wanted -5: no CAP_SYS_NICE; background threads are lowered instead)")
              << std::endl;
    while (!token.cancelled()) {
        auto item = input_.pop_for(std::chrono::milliseconds(10));
        if (!item.has_value()) {
            if (input_.closed()) { break; }
            continue;
        }
        // 一帧只拿一次 core_mu_, 从头持到尾 (喂帧 + 推进流水线)。
        // 等锁时间 / 处理时间记进健康度: 打爆告警靠这两个数区分"别人占着锁"和"自己慢"。
        using Ms = std::chrono::duration<double, std::milli>;
        const auto t_lock = TrackingMeter::Clock::now();
        {
            std::lock_guard<std::mutex> lk(core_mu_);
            const auto t_run = TrackingMeter::Clock::now();
            fe_meter_.addWait(Ms(t_run - t_lock).count());
            if (item->generation != core_generation_.load(std::memory_order_acquire)) {
                // 切图/装图/重建后拿到锁的旧地图代次帧: 不喂给新核心
            } else if (item->kind == InputKind::IMU) {
                processImuLocked(item->imu);
                fe_meter_.addImu();
            } else if (item->kind == InputKind::LIDAR) {
                processLidarLocked(item->lidar);
                fe_meter_.addLidar();
            } else if (item->kind == InputKind::ODOM) {
                processOdomLocked(item->odom);   // 里程计: 同一个有序队列, 不再从 io 线程抢锁
            } else if (item->kind == InputKind::VO) {
                processVoLocked(item->vo);
            } else {
                processAbsoluteLocked(item->absolute, item->trusted);
            }
            // 建图前端: 有活就推进 (原来在 50Hz 定时器里做的事, 现在跟着帧走)
            if (base_) { while (base_->tryPopAndProcess()) {} }
            fe_meter_.addBusy(Ms(TrackingMeter::Clock::now() - t_run).count());
        }
        fe_meter_.noteQueueSize(input_.size());
        logInputStats();
    }
}
























void SlamAlgorithm::applyInitPose(const geometry_msgs::PoseWithCovarianceStamped& in,
                               bool zero_if_insane, bool force_z_zero,
                               bool count_as_jump) {
    std::lock_guard<std::mutex> core_lk(core_mu_);
    if (!algo_raw_) return;
    // 只有"坐标系真的换了"才计数; 内部 2D 小纠偏 (0.1~0.3m) 不算跳变
    if (count_as_jump) { ++pose_jump_seq_; }
    PoseStamped p;
    toCoreBodyPose(in, zero_if_insane, force_z_zero, p);
    algo_raw_->setInitPose(p);
}

bool SlamAlgorithm::toCoreBodyPose(const geometry_msgs::PoseWithCovarianceStamped& in,
                                   bool zero_if_insane, bool force_z_zero,
                                   rosiwit_slam::PoseStamped& p) {
    double x = in.pose.pose.position.x;
    double y = in.pose.pose.position.y;
    double z = in.pose.pose.position.z;
    if (zero_if_insane && (std::fabs(x) > 1e4 || std::fabs(y) > 1e4)) { x = 0.0; y = 0.0; }
    if (force_z_zero) z = 0.0;

    Eigen::Quaterniond q(in.pose.pose.orientation.w, in.pose.pose.orientation.x,
                         in.pose.pose.orientation.y, in.pose.pose.orientation.z);
    // App 没有下发初始位姿时，四元数通常是全零。它不是 base_link 的 (0,0,0)，
    // 而是"没有设置"的占位值；此时由系统补核心 map/IMU 零点，直接 setInitPose，
    // 不能做 base_link -> IMU 换算（否则会从 yaw=90° 开始，正好偏离地图零点 90°）。
    const bool default_map_pose = (q.norm() < 0.5);

    p = PoseStamped();
    p.time = in.header.stamp.toSec();
    if (default_map_pose) {
        std::cout << "[slam_algo] no initial pose -> core map/IMU identity 0,0,0"
                  << std::endl;
        return true;
    }
    q.normalize();
    p.trans = V3D(x, y, z);
    p.rot = q.toRotationMatrix();

    // 有效初始位姿来自 App，语义为 base_link；核心吃 IMU body 位姿。
    // 车底贴地: App/服务给的 z 是"车体底面"(z=0 = 地面), 核心位姿是雷达系,
    // 两者只差一个**安装高度**。高度值从 TF(base_footprint <- lidar) 取 ——
    // 不写死常量(不同机型安装高度不同), 也不调用 computeBaseFrames()
    // (那个调用会把 base_lidar/base_imu 激活, 连带开启 self_filter 与位姿换算,
    //  等于把 39deg/90deg 安装外参整套打开; 2026-11-22 实机就是这样出错的)。
    // 车底贴地 + 坐标系换算: App 给的位姿是 base_footprint(车底, z=0=地面),
    // 核心位姿是雷达系; 用 T_base_footprint<-lidar(TF) 做一次完整换算
    // (旋转+平移), 与输出侧的 composeRightInv 严格互逆, 不写死任何常量。
    const RigidTransform base = baseFootprintLidar();
    if (base.valid) {
        const double z_b = p.trans.z();
        const double yaw_b = std::atan2(p.rot(1, 0), p.rot(0, 0)) * 180 / M_PI;
        p = composeRight(p, base);
        const double yaw_a = std::atan2(p.rot(1, 0), p.rot(0, 0)) * 180 / M_PI;
        char b[224];
        std::snprintf(b, sizeof(b),
                      "[slam_algo] init pose footprint->lidar: z %.3f->%.3f (+%.3f) "
                      "yaw %.1f->%.1f",
                      z_b, p.trans.z(), base.t.z(), yaw_b, yaw_a);
        std::cout << b << std::endl;
    } else {
        ROS_WARN_STREAM("[slam_algo] TF base_footprint <- lidar unavailable; "
                        "init pose left as given");
    }
    return true;
}





void SlamAlgorithm::onOutput(const SlamOutput& out) {
    if (online_calib_enabled_ && out.has_new_pose && out.pose.time > 0.0) {
        const Eigen::Quaterniond q(out.pose.rot);
        const double yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                      1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
        std::lock_guard<std::mutex> lk(calib_mutex_);
        online_time_calib_.addLioPose(out.pose.time, yaw);
        if (have_imu_yaw_ && std::abs(out.pose.time - last_imu_stamp_) < 0.15) {
            yaw_calib_.addSample(last_imu_yaw_, yaw);
        }
    }
    {
        std::lock_guard<std::mutex> lk(out_mutex_);
        latest_ = out;
        have_output_ = true;
    }
    if (output_hook_) output_hook_(out);
}


bool SlamAlgorithm::latestOutput(SlamOutput& out) const {
    std::lock_guard<std::mutex> lk(out_mutex_);
    if (!have_output_) return false;
    out = latest_;
    return true;
}

void SlamAlgorithm::clearLatestOutput() {
    std::lock_guard<std::mutex> lk(out_mutex_);
    latest_ = SlamOutput();
    have_output_ = false;
}








rosiwit_slam::CalibrationDecision SlamAlgorithm::updateCalibration() {
    std::lock_guard<std::mutex> lk(calib_mutex_);
    const auto t = online_time_calib_.estimate();
    const auto y = yaw_calib_.estimate();
    const auto d = calib_controller_.update(t, y);
    imu_time_offset_.store(d.time_offset);
    return d;
}

rosiwit_slam::TimeCalibrationResult SlamAlgorithm::onlineTimeCalibration() const {
    std::lock_guard<std::mutex> lk(calib_mutex_);
    return online_time_calib_.estimate();
}

rosiwit_slam::YawCalibrationResult SlamAlgorithm::onlineYawCalibration() const {
    std::lock_guard<std::mutex> lk(calib_mutex_);
    return yaw_calib_.estimate();
}




void SlamAlgorithm::clearInputHooks() {
    input_seen_hook_ = nullptr;
}

void SlamAlgorithm::setOutputHook(std::function<void(const SlamOutput&)> hook) {
    output_hook_ = std::move(hook);
}

void SlamAlgorithm::setInputSeenHook(std::function<void(bool)> hook) {
    input_seen_hook_ = std::move(hook);
}

} // namespace rosiwit_slam_ros1