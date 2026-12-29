// ============================================================================
// input_pipeline.cpp — 传感器输入的串行处理链
//
// 单一职责: 从有界队列取出 IMU/LiDAR/odom/vo/absolute, 做完转换后喂给核心,
// 并输出每秒的输入统计。ROS 回调只负责入队 (enqueueInput)。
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
#include <cmath>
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

void SlamAlgorithm::enqueueInput(InputItem item) {
    // 有界队列 + 丢旧保新。计数只统计**真正入队**的帧:
    // 以前在 push 之前自增, 关停后所有被拒的帧也算进去了 (I11)。
    const InputKind kind = item.kind;
    item.generation = core_generation_.load(std::memory_order_acquire);
    if (input_.push(std::move(item))) {
        if (kind == InputKind::IMU) ++input_imu_in_;
        else if (kind == InputKind::LIDAR) ++input_lidar_in_;
        // ODOM 不计入 imu/lidar 统计 (否则 input 1s 的频率会翻倍失真)
    }
}

void SlamAlgorithm::discardPendingInput() {
    const size_t n = input_.clear();
    if (n > 0) {
        std::cout << "[slam_algo] discard pending input: " << n << " frames (fresh start)"
                  << std::endl;
    }
}

void SlamAlgorithm::logInputStats() {
    // 每秒一条, 打印**增量**: 丢弃/拒绝/峰值都能直接看到 (I11)。
    // 以前每 1000 帧才打一条累计值, 关停后丢帧(rejected_closed)完全不可见。
    // 2026-11 修正: imu/lidar 入队数曾是**累计值**(排查 bag 时 200Hz IMU 显示
    // "imu+20373/s" 误导过判断), 改为与其他字段一致的增量。
    // 只在跟踪线程 (frontendLoop) 上调用。
    const auto now = std::chrono::steady_clock::now();
    const bool first_log = (fe_last_log_.time_since_epoch().count() == 0);
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - fe_last_log_).count() < 1000) {
        return;
    }
    fe_last_log_ = now;
    const auto st = input_.stats();
    const unsigned long imu_in = input_imu_in_.load();
    const unsigned long lidar_in = input_lidar_in_.load();
    const unsigned long d_oldest = static_cast<unsigned long>(st.dropped_oldest - fe_prev_stats_.dropped_oldest);
    const unsigned long d_newest = static_cast<unsigned long>(st.dropped_newest - fe_prev_stats_.dropped_newest);
    const unsigned long d_cleared = static_cast<unsigned long>(st.cleared - fe_prev_stats_.cleared);
    const unsigned long d_rejected = static_cast<unsigned long>(st.rejected_closed - fe_prev_stats_.rejected_closed);
    ROS_INFO("[slam_algo] input 1s: imu+%lu lidar+%lu | dropped_oldest+%lu dropped_newest+%lu "
             "cleared+%lu rejected+%lu | pending=%zu peak=%zu",
             static_cast<unsigned long>(imu_in - fe_prev_imu_in_),
             static_cast<unsigned long>(lidar_in - fe_prev_lidar_in_),
             d_oldest, d_newest, d_cleared, d_rejected, input_.size(), st.peak);

    // 跟踪线程健康度 (2026-12-05): 每秒结算一次。丢了帧、或积压到了容量的 1/4, 就是
    // 跟踪线程被打爆 (里程计马上要发散) —— 打 WARN, 并带上时间去向:
    //   core_lock_wait 大 -> 别的线程占着核心锁 (锁的问题); busy 远大于 cpu -> 抢不到 CPU (调度的问题)。
    // 切模式时主动 clear 掉的帧不算。恢复后打一行 INFO。
    const TrackingWindow w = fe_meter_.take(input_.size(), d_oldest + d_newest, d_cleared);
    const bool overloaded = trackingOverloaded(w, kInputCapacity);
    // 跟踪线程整段卡住 (窗口 >1.5s): 即使还没丢帧也要告警. 以前这种窗口会被
    // logInputStats 的 1s 节流吞掉 (下一次 take 才看到), 现场 5s 卡顿变成"无告警".
    const bool stalled = !first_log && w.window_ms >= 1500.0;
    const bool first = !fe_overloaded_;
    const bool due = std::chrono::duration_cast<std::chrono::seconds>(now - fe_last_alarm_).count() >= 5;
    if (overloaded && (first || due)) {
        fe_last_alarm_ = now;
        ROS_WARN_STREAM("[slam_algo] TRACKING OVERLOADED (跟踪线程被打爆): "
                        << describeTracking(w, kInputCapacity));
    } else if (stalled && due) {
        fe_last_alarm_ = now;
        ROS_WARN_STREAM("[slam_algo] TRACKING STALL (跟踪线程卡顿): "
                        << describeTracking(w, kInputCapacity));
    } else if (!overloaded && !stalled && fe_overloaded_) {
        ROS_INFO_STREAM("[slam_algo] tracking recovered: " << describeTracking(w, kInputCapacity));
    }
    fe_overloaded_ = overloaded;
    {
        std::lock_guard<std::mutex> lk(fe_win_mu_);
        fe_last_window_ = w;
        fe_last_overloaded_ = overloaded;
        fe_have_window_ = true;
    }

    fe_prev_stats_ = st;
    fe_prev_imu_in_ = imu_in;
    fe_prev_lidar_in_ = lidar_in;
}

bool SlamAlgorithm::trackingWindow(TrackingWindow& w, bool& overloaded) const {
    std::lock_guard<std::mutex> lk(fe_win_mu_);
    if (!fe_have_window_) return false;
    w = fe_last_window_;
    overloaded = fe_last_overloaded_;
    return true;
}

// 调用方 (frontendLoop) 已持 core_mu_: 跟踪线程对核心的访问整段只拿一次锁, 中间不放手,
// 别的线程也就没机会在"喂了一半 IMU"的时候插进来把锁抢走。
void SlamAlgorithm::processImuLocked(const sensor_msgs::Imu::ConstPtr& msg) {
    if (online_calib_enabled_) {
        std::lock_guard<std::mutex> lk(calib_mutex_);
        online_time_calib_.addImu(msg->header.stamp.toSec(), msg->angular_velocity.z);
        const auto & q = msg->orientation;
        if (std::abs(q.w) + std::abs(q.x) + std::abs(q.y) + std::abs(q.z) > 0.5) {
            last_imu_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                       1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            last_imu_stamp_ = msg->header.stamp.toSec();
            have_imu_yaw_ = true;
        }
    }
    IMUSample s;
    s.acc = V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    s.gyro = V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    s.time = getSec(msg->header.stamp) + imu_time_offset_.load();
    // 加速度合理性窗口 (2026-12-01): 同一颗万集 722 内置 IMU 还会吐 2~3g 尖峰,
    // 甚至瞬时掉零。尖峰进 EKF 会把速度和加速度零偏顶到 200 m/s² 量级, 位姿直接飞
    // (实机: 建图模式 v=1e4 m/s, z=289 km, 之后点云全对不上)。
    // 与 ROS2 接口的 imu_filter_enabled + imu_acc_min/max 同一口径。
    {
        const double an = std::sqrt(s.acc.x() * s.acc.x() + s.acc.y() * s.acc.y() +
                                    s.acc.z() * s.acc.z()) * cfg_.acc_scale;
        const bool bad_hi = cfg_.imu_acc_max > 0.0 && an > cfg_.imu_acc_max;
        const bool bad_lo = cfg_.imu_acc_min > 0.0 && an < cfg_.imu_acc_min;
        if (!std::isfinite(an) || bad_hi || bad_lo) {
            ++imu_acc_dropped_;
            if (imu_acc_dropped_ == 1 || imu_acc_dropped_ % 200 == 0) {
                std::cout << "[ImuGuard] 丢弃加速度异常样本 #" << imu_acc_dropped_
                          << " |a|=" << an << " m/s^2 (窗口 " << cfg_.imu_acc_min << "~"
                          << cfg_.imu_acc_max << ", acc_scale " << cfg_.acc_scale << ")"
                          << std::endl;
            }
            return;
        }
    }
    // 陀螺尖峰过滤 (2026-11-26): 万集 722 内置 IMU 间歇性输出 ±8~10 rad/s 的
    // 尖峰样本 (静止机器物理不可能; 实测 200 样本 std=6.4)。一帧 200Hz 尖峰
    // 积分 5ms 就是 ~2°/帧的幻影旋转, 会同时污染 ESKF 航向、零偏估计和去畸变。
    // 超限样本整包丢弃 (200Hz 丢几个无影响), 计数限频告警。gyro_spike_max<=0 关闭。
    {
        const double gm = std::max(std::abs(s.gyro.x()),
                          std::max(std::abs(s.gyro.y()), std::abs(s.gyro.z())));
        if (!std::isfinite(gm) || (cfg_.gyro_spike_max > 0.0 && gm > cfg_.gyro_spike_max)) {
            ++gyro_spike_dropped_;
            if (gyro_spike_dropped_ == 1 || gyro_spike_dropped_ % 200 == 0) {
                std::cout << "[ImuGuard] 丢弃陀螺尖峰样本 #" << gyro_spike_dropped_
                          << " |g|=" << gm << " rad/s (limit "
                          << cfg_.gyro_spike_max << ")" << std::endl;
            }
            return;
        }
    }
    if (input_seen_hook_) input_seen_hook_(false);
    if (algo_) algo_->onImu(s);
}

// 调用方 (frontendLoop) 已持 core_mu_
void SlamAlgorithm::flushIntensityLandmarksLocked() {
    if (!algo_) return;
    std::deque<IntLmScan> q;
    {
        std::lock_guard<std::mutex> lk(lm2d_mu_);
        q.swap(lm2d_q_);
    }
    for (const auto& s : q) algo_->onIntensityLandmarks(s.pts, s.stamp);
}

// 调用方 (frontendLoop) 已持 core_mu_
void SlamAlgorithm::processLidarLocked(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (!algo_) return;

    // FREE/idle 不跑算法，也不做昂贵的 PointCloud2 -> PCL 转换。
    // 仍调用 input_seen_hook_，保持旧接口的雷达频率统计/告警。
    if (algo_raw_ && algo_raw_->getPipelineMode() == "idle") {
        if (input_seen_hook_) input_seen_hook_(true);
        return;
    }

    LidarFrame f;
    // 写图用的光束表 (2026-12-27): 在抽稀之前从整帧取, 只给写图用; 跟踪照旧用抽稀后的 f.cloud。
    f.beams = buildBeams(msg);
    f.cloud = ros2Pcl(msg, cfg_.lidar_filter_num, cfg_.lidar_min_range, cfg_.lidar_max_range,
                      cfg_.scan_period_ms);
    if (!f.cloud || f.cloud->empty()) return;
    applySelfFilter(f.cloud);
    if (f.cloud->empty()) return;
    f.start_time = getSec(msg->header.stamp);
    f.end_time = f.start_time + cfg_.scan_period_ms / 1000.0;
    if (input_seen_hook_) input_seen_hook_(true);
    flushIntensityLandmarksLocked();
    algo_->onLidar(f);
}

void SlamAlgorithm::onImuMsg(const sensor_msgs::Imu::ConstPtr& msg) {
    enqueueInput(InputItem{InputKind::IMU, msg, nullptr, nullptr});
}

void SlamAlgorithm::onLidarMsg(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    enqueueInput(InputItem{InputKind::LIDAR, nullptr, msg, nullptr});
}

void SlamAlgorithm::onOdomMsg(const nav_msgs::Odometry::ConstPtr& msg) {
    // 2026-12-08 14003AO3: 以前这里直接 lock(core_mu_) 调核心。跟踪线程**整帧持锁**
    // (单帧 150ms~1s), 50Hz 的 odom 回调就排在跟踪线程后面把唯一的 io_spinner 占死:
    // 传感器回调/位姿/TF/实时栅格全部被拖慢 (实测 imu 200->57/s, lidar 10->5/s,
    // /map 2s->19s)。改为和 IMU/雷达一样入队, 由跟踪线程按到达顺序在锁内处理,
    // io 线程不再碰 core_mu_。
    enqueueInput(InputItem{InputKind::ODOM, nullptr, nullptr, msg});
}

// 调用方 (frontendLoop) 已持 core_mu_
void SlamAlgorithm::processOdomLocked(const nav_msgs::Odometry::ConstPtr& msg) {
    if (!algo_) return;
    PoseStamped p;
    p.time = getSec(msg->header.stamp);
    p.trans = V3D(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    if (!p.trans.allFinite() || !normalizeMeasurement(q)) return;
    p.rot = q.toRotationMatrix();
    RigidTransform imu_child;
    if (!imuFromChild(msg->child_frame_id, imu_child)) return;
    algo_->onOdom(composeRight(p, imu_child));
}

void SlamAlgorithm::onVoMsg(const nav_msgs::Odometry::ConstPtr& msg) {
    // 与 IMU/雷达/odom 一样只入队, 由跟踪线程持 core_mu_ 消费:
    // io 线程直抢 core_mu_ 会在切图装载/重建期间被卡住数十秒, 冻住整个 io spinner.
    InputItem it;
    it.kind = InputKind::VO;
    it.vo = msg;
    enqueueInput(std::move(it));
}

void SlamAlgorithm::onAbsoluteMsg(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
    InputItem it;
    it.kind = InputKind::ABSOLUTE;
    it.absolute = msg;
    it.trusted = true;
    enqueueInput(std::move(it));
}

void SlamAlgorithm::onAbsoluteUntrustedMsg(
    const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
    InputItem it;
    it.kind = InputKind::ABSOLUTE;
    it.absolute = msg;
    it.trusted = false;
    enqueueInput(std::move(it));
}

// 调用方 (frontendLoop) 已持 core_mu_
void SlamAlgorithm::processVoLocked(const nav_msgs::Odometry::ConstPtr& msg) {
    if (!algo_ || !msg) return;
    PoseStamped p;
    p.time = getSec(msg->header.stamp);
    p.trans = V3D(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    if (!p.trans.allFinite() || !normalizeMeasurement(q)) return;
    p.rot = q.toRotationMatrix();
    RigidTransform imu_child;
    if (!imuFromChild(msg->child_frame_id, imu_child)) return;
    algo_->onVisualOdometry(p.time, composeRight(p, imu_child));
}

// 调用方 (frontendLoop) 已持 core_mu_
void SlamAlgorithm::processAbsoluteLocked(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg,
                                          bool trusted) {
    if (!algo_ || !msg) return;
    PoseStamped p;
    p.time = getSec(msg->header.stamp);
    p.trans = V3D(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    if (!p.trans.allFinite() || !normalizeMeasurement(q)) return;
    p.rot = q.toRotationMatrix();
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * 1e2;
    auto mi = [](int r) { return r < 3 ? r + 3 : r - 3; };
    for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c)
            cov(r, c) = msg->pose.covariance[mi(r) * 6 + mi(c)];
    if (!cov.allFinite()) return;
    const RigidTransform base_imu = baseFootprintBody();
    if (!base_imu.valid) return;
    p = composeRight(p, base_imu);   // map<-base -> map<-imu
    // 协方差换到核心体系 (2026-12-05 修):
    //   旋转块: 旋转矢量按 base <- imu 的**逆**变换换系 (theta_imu = R^T * theta_base).
    //     原来与平移块一起做 R·cov·R^T, 把旋转矢量当成了随体系正变换的矢量 —— 雷达只有 yaw
    //     安装角时 z 轴不变所以没暴露; 斜装时 (本机俯装 43deg + yaw 90deg) 重力轴分量整个错掉.
    //   平移块: **不转**. 它是 map 系里的位置不确定度 (ROS 约定: 位置协方差表达在
    //     header.frame_id = map 的轴上), 流水线也按 map 系的特征方向采纳. 原来整块旋转时,
    //     雷达斜装会把 z 方向的大方差混进水平方向 (本机水平 sigma 被抬到 >= 0.68m, 超过采纳上限
    //     0.4), 各向异性的绝对观测 (反光板 / 2D 激光 AMCL) 一个方向都采纳不了
    //     (舱内切图回放实测: 强锚一次都没触发).
    // 交叉项也要同步换旋转轴，保留地图系位置轴。
    cov.topRows<3>() = (base_imu.R.transpose() * cov.topRows<3>()).eval();
    cov.leftCols<3>() = (cov.leftCols<3>() * base_imu.R).eval();
    algo_->onAbsolute(p, cov, trusted);
}

void SlamAlgorithm::onInitialPoseMsg(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
    if (!algo_raw_ || algo_raw_->getPipelineMode() != "localization") return;
    // 与 /switch_map、/relocation 共用同一份实现 (换算只写一次)
    applyInitPose(*msg, /*zero_if_insane=*/false, /*force_z_zero=*/false);
}

} // namespace rosiwit_slam_ros1
