// ============================================================================
// mount_frames.cpp — 雷达/IMU/车体之间的外参
//
// 单一职责: 把"安装关系"从 TF / legacy 外参配置里解析出来, 并以无锁快照对外提供。
//   * computeXz3dExtrinsic(): legacy 的 r_il/t_il (给核心的 YAML 用)
//   * computeBaseFrames()/computeBaseFramesLocked(): base_link <- imu/lidar (输出换算用)
//   * imuFromChild(): 任意 child frame -> IMU
// 不在这里做的事: 配置来源的选择 (config_bridge)、点云变换 (cloud_utils)。
// ============================================================================
#include "slam_algorithm.h"

#include <vector>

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

bool SlamAlgorithm::computeBaseFrames(bool blocking) {
    // 三条线程都会调: tick (每 20ms, 非阻塞)、FE/服务 (imuFromChild)、初始位姿 (阻塞 3s)。
    // 解析过程串行, 结果发布成快照; 非阻塞调用者拿不到锁就按"还没解析好"处理,
    // 绝不能因为别人正在等 TF 就把 tick 线程卡住。
    if (blocking) {
        std::lock_guard<std::timed_mutex> lk(mount_mu_);
        return computeBaseFramesLocked(true);
    }
    std::unique_lock<std::timed_mutex> lk(mount_mu_, std::try_to_lock);
    if (!lk.owns_lock()) return hasBaseImu();
    return computeBaseFramesLocked(false);
}

bool SlamAlgorithm::computeBaseFramesLocked(bool blocking) {
    // 行业标准: 算法估计 IMU body; ROS1 接口层负责 base_link <-> IMU 的输出/输入换算.
    // base_lidar 只给 BBS 的车体系投影用 (输入仍是原始 lidar 点云).
    RigidTransform base_imu = baseImu();
    RigidTransform base_lidar = baseLidar();
    if (base_imu.valid && base_lidar.valid) return true;
    // 失败后**限频重试**(每 2s 最多一次):
    //   - 每帧重试: lookupTransform 最多阻塞 3s, 会把 100Hz 定时器拖死(实测 /slam/info 停发);
    //   - 只试一次: 启动瞬间 robot_state_publisher 还没发 /tf_static 就永远失败。
    const ros::Time now_try = ros::Time::now();
    if (!mount_last_try_.isZero() && (now_try - mount_last_try_).toSec() < 2.0) return false;
    mount_last_try_ = now_try;
    if (!tf_buffer_) tf_buffer_ = std::make_shared<tf2_ros::Buffer>();
    if (!tf_listener_) tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    auto lookup = [&](const std::string& target, const std::string& source,
                      RigidTransform& out, const char* tag) -> bool {
        try {
            const geometry_msgs::TransformStamped tf = tf_buffer_->lookupTransform(
                target, source, ros::Time(0), ros::Duration(blocking ? 0.1 : 0.0));
            Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                                 tf.transform.rotation.y, tf.transform.rotation.z);
            if (!normalizeMeasurement(q)) return false;
            out.set(q.toRotationMatrix(),
                    Eigen::Vector3d(tf.transform.translation.x,
                                    tf.transform.translation.y,
                                    tf.transform.translation.z));
            const Eigen::Vector3d rpy = out.R.eulerAngles(2, 1, 0);
            char b[320];
            std::snprintf(b, sizeof(b),
                          "[slam_algo] %s mount from TF ('%s' <- '%s'): rpy(deg)=[%.2f %.2f %.2f] xyz=[%.3f %.3f %.3f]",
                          tag, target.c_str(), source.c_str(),
                          rpy.z() * 180 / M_PI, rpy.y() * 180 / M_PI, rpy.x() * 180 / M_PI,
                          out.t.x(), out.t.y(), out.t.z());
            std::cout << b << std::endl;
            return true;
        } catch (const tf2::TransformException&) {
            return false;
        }
    };

    // blocking=true (启动/初始位姿): 最多 ~3s; false: 只试一次, 2s 节流后重试.
    const int attempts = blocking ? 30 : 1;
    for (int i = 0; i < attempts; ++i) {
        bool ok_imu = base_imu.valid;
        bool ok_lidar = base_lidar.valid;
        if (!ok_imu) {
            if (mount_imu_frame_ == mount_base_frame_) {
                base_imu.set(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
                ok_imu = true;
            } else {
                ok_imu = lookup(mount_base_frame_, mount_imu_frame_, base_imu, "imu");
            }
        }
        if (!ok_lidar) {
            if (mount_lidar_frame_ == mount_base_frame_) {
                base_lidar.set(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
                ok_lidar = true;
            } else if (mount_lidar_frame_ == mount_imu_frame_ && base_imu.valid) {
                base_lidar = base_imu;
                ok_lidar = true;
            } else {
                ok_lidar = lookup(mount_base_frame_, mount_lidar_frame_, base_lidar, "lidar");
            }
        }
        if (ok_imu && ok_lidar) {
            base_imu_slot_.publish(std::make_shared<const RigidTransform>(base_imu));
            base_lidar_slot_.publish(std::make_shared<const RigidTransform>(base_lidar));
            return true;
        }
        if (i + 1 < attempts) ros::Duration(0.05).sleep();
    }
    // 部分成功也要发布 (例如只有 base<-imu 拿到), 调用方按 .valid 判断
    if (base_imu.valid) {
        base_imu_slot_.publish(std::make_shared<const RigidTransform>(base_imu));
    }
    if (base_lidar.valid) {
        base_lidar_slot_.publish(std::make_shared<const RigidTransform>(base_lidar));
    }
    if (!base_imu.valid) {
        ROS_WARN_STREAM("[slam_algo] TF base_link <- imu unavailable; retry in 2s");
    }
    return base_imu.valid;
}

bool SlamAlgorithm::imuFromChild(const std::string& child_frame, RigidTransform& out) {
    // 核心 body 是 IMU: T_world_imu = T_world_child * T_child_imu.
    if (child_frame == "base_footprint") {
        out = baseFootprintBody();
        return out.valid;
    }
    if (child_frame == mount_lidar_frame_) {
        out.set(mount_r_il_.transpose(), -mount_r_il_.transpose() * mount_t_il_);
        return true;
    }
    if (child_frame.empty() || child_frame == mount_imu_frame_) {
        out.set(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
        return true;
    }
    if (child_frame == mount_base_frame_) {
        out = bodyMount(baseLidar(), mount_r_il_, mount_t_il_);
        if (out.valid) return true;
    }
    {
        std::lock_guard<std::mutex> lk(child_mu_);
        auto it = child_to_imu_.find(child_frame);
        if (it != child_to_imu_.end()) {
            out = it->second;
            return true;
        }
        // 2026-12-08: 负缓存。lookupTransform(Time(0), Duration(0.1)) 在帧根本不存在时也要
        // 等满 100ms 才抛异常; 50Hz 的 /odom 就是每秒 5s 的阻塞 (14003AO3 回放实测:
        // 单次 100.5ms, 前端只处理 82/901 帧, IMU 被挤掉后 LIO 发散)。
        // 失败后 2s 内不再尝试, 与 computeBaseFramesLocked 的重试节流一致。
        auto ft = child_fail_try_.find(child_frame);
        if (ft != child_fail_try_.end() && (ros::Time::now() - ft->second).toSec() < 2.0) return false;
    }
    // TF 查询要串行; 拿到锁再建 buffer/listener (它们只在 mount_mu_ 保护下使用)。
    // 拿不到锁说明别人正在解析安装变换: 这帧直接丢, 不在 50Hz 热路径上排队等。
    std::unique_lock<std::timed_mutex> mount_lk(mount_mu_, std::try_to_lock);
    if (!mount_lk.owns_lock()) return false;
    if (!tf_buffer_) tf_buffer_ = std::make_shared<tf2_ros::Buffer>();
    if (!tf_listener_) tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    // 非阻塞: 有就用, 没有就丢掉这一帧测量 (50Hz 的观测, 不值得等)。
    if (!tf_buffer_->canTransform(child_frame, mount_lidar_frame_, ros::Time(0), ros::Duration(0))) {
        {
            std::lock_guard<std::mutex> lk(child_mu_);
            child_fail_try_[child_frame] = ros::Time::now();
        }
        ROS_WARN_STREAM_THROTTLE(2.0, "[slam_algo] TF " << child_frame << " <- lidar"
                                 << " unavailable; drop this measurement (no wait, retry in 2s)");
        return false;
    }
    try {
        const geometry_msgs::TransformStamped tf = tf_buffer_->lookupTransform(
            child_frame, mount_lidar_frame_, ros::Time(0), ros::Duration(0));
        Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                             tf.transform.rotation.y, tf.transform.rotation.z);
        if (!normalizeMeasurement(q)) return false;
        RigidTransform child_lidar;
        child_lidar.set(q.toRotationMatrix(),
                Eigen::Vector3d(tf.transform.translation.x,
                                tf.transform.translation.y,
                                tf.transform.translation.z));
        out = bodyMount(child_lidar, mount_r_il_, mount_t_il_);
        if (!out.valid) return false;
        {
            std::lock_guard<std::mutex> lk(child_mu_);
            child_to_imu_[child_frame] = out;
        }
        return true;
    } catch (const tf2::TransformException&) {
        {
            std::lock_guard<std::mutex> lk(child_mu_);
            child_fail_try_[child_frame] = ros::Time::now();
        }
        ROS_WARN_STREAM_THROTTLE(2.0, "[slam_algo] TF " << child_frame << " <- lidar"
                                 << " unavailable; drop this measurement");
        return false;
    }
}


bool SlamAlgorithm::computeXz3dExtrinsic(Eigen::Matrix3d& R, Eigen::Vector3d& t,
                                       std::string& source) {
    // 帧名可配; 默认 lidar -> imu_link。
    // 2026-11-22 实机: 万集的点云 frame_id 是 lidar, 而 URDF 里
    //   base_link -> lidar: xyz=(0.4145, 0.0193, 0.9144) rpy=(39.37deg, 1.13deg, 89.9deg)
    // 也就是说雷达(含内置 IMU)是**俯装 39°、抬升 0.914m、yaw 90°** 的。
    // 以前默认 lidar_frame == imu_frame == "lidar" -> 恒等阵, 等于把雷达系当车体系:
    //   - 位姿比地面低 ~1.2m, 点云整体下沉
    //   - scan_plane 看到 "位姿歪 40°" (nm_z=0.762 < cos35°), 每帧 why=map_tilt, z 永不修
    // 这里改成按 TF 求 T_(imu <- lidar), 允许帧名有别名。
    std::string lidar_frame = "lidar", imu_frame = "imu_link";
    pnh_.param<std::string>("lidar_frame", lidar_frame, lidar_frame);
    pnh_.param<std::string>("imu_frame", imu_frame, imu_frame);
    // 默认 identity: 万集驱动发布的点云本身已经在水平坐标系里(实机 up_z=1.000),
    // 再把 URDF 的机械安装姿态(39.37deg/90deg)转进去就是转两次 —— 2026-11-22 实测
    // 点云相对机身出现 90deg + 倾斜, 已回退。要试 TF 外参时用
    //   <param name="extrinsic_frame_fix" value="tf"/>
    std::string fix_mode = "identity";
    pnh_.param<std::string>("extrinsic_frame_fix", fix_mode, fix_mode);
    if (fix_mode == "identity") {
        R = Eigen::Matrix3d::Identity();
        t = Eigen::Vector3d::Zero();
        source = "identity (extrinsic_frame_fix=identity)";
        return true;
    }

    if (lidar_frame == imu_frame) {
        // **同一个 frame 就是同一个坐标系** -> 恒等变换。
        R = Eigen::Matrix3d::Identity();
        t = Eigen::Vector3d::Zero();
        source = std::string("identity (lidar_frame == imu_frame == '") + lidar_frame + "')";
        return true;
    }

    // 独立 IMU: 从 TF 取 T_(imu <- lidar)。启动时 /tf_static 可能还没到, 等最多 3 秒。
    if (!tf_buffer_) tf_buffer_ = std::make_shared<tf2_ros::Buffer>();
    if (!tf_listener_) tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    // 帧名别名: 实车上点云/URDF 的命名不完全一致, 依次尝试
    std::vector<std::string> lidar_cands{lidar_frame, "lidar", "vanjee_lidar", "laser"};
    std::vector<std::string> imu_cands{imu_frame, "imu_link", "base_link"};
    for (int i = 0; i < 30; ++i) {
        for (const auto& lf : lidar_cands) {
            for (const auto& imf : imu_cands) {
                if (lf == imf) continue;
                try {
                    const geometry_msgs::TransformStamped tf =
                        tf_buffer_->lookupTransform(imf, lf, ros::Time(0), ros::Duration(0.05));
                    Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                                         tf.transform.rotation.y, tf.transform.rotation.z);
                    if (!normalizeMeasurement(q)) continue;
                    R = q.toRotationMatrix();
                    t = Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y,
                                        tf.transform.translation.z);
                    source = "TF lookupTransform('" + imf + "' <- '" + lf + "')";
                    return true;
                } catch (const tf2::TransformException&) {
                }
            }
        }
        ros::Duration(0.1).sleep();
    }
    ROS_WARN_STREAM("[slam_algo] TF '" << imu_frame << "' <- '" << lidar_frame
                    << "' unavailable within 3s; keeping r_il/t_il from the core yaml");
    return false;
}

RigidTransform SlamAlgorithm::baseFootprintLidar() {
    if (fp_lidar_valid_) return fp_lidar_;
    std::string lidar_frame = "lidar", base_frame = "base_footprint";
    pnh_.param<std::string>("lidar_frame", lidar_frame, lidar_frame);
    pnh_.param<std::string>("base_frame", base_frame, base_frame);
    if (!tf_buffer_) tf_buffer_ = std::make_shared<tf2_ros::Buffer>();
    if (!tf_listener_) tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    for (int i = 0; i < 10; ++i) {
        try {
            const geometry_msgs::TransformStamped tf = tf_buffer_->lookupTransform(
                base_frame, lidar_frame, ros::Time(0), ros::Duration(0.1));
            Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                                 tf.transform.rotation.y, tf.transform.rotation.z);
            if (!normalizeMeasurement(q)) continue;
            fp_lidar_.R = q.toRotationMatrix();
            fp_lidar_.t = Eigen::Vector3d(tf.transform.translation.x,
                                          tf.transform.translation.y,
                                          tf.transform.translation.z);
            fp_lidar_.valid = true;
            fp_lidar_valid_ = true;
            fp_lidar_is_fallback_ = false;
            return fp_lidar_;
        } catch (const tf2::TransformException&) {
            ros::Duration(0.05).sleep();
        }
    }
    // 退回: base_link <- lidar, 再补 base_footprint -> base_link 的竖直偏移
    const RigidTransform bl = baseLidar();
    if (bl.valid && mount_base_frame_ == base_frame) {
        fp_lidar_ = bl;
        fp_lidar_valid_ = true;
        fp_lidar_is_fallback_ = false;
    } else if (bl.valid && mount_base_frame_ == "base_link") {
        fp_lidar_.R = bl.R;
        fp_lidar_.t = bl.t + Eigen::Vector3d(0.0, 0.0, 0.07);
        fp_lidar_.valid = true;
        fp_lidar_valid_ = true;
        fp_lidar_is_fallback_ = true;
        ROS_WARN_STREAM("[slam_algo] TF base_footprint <- lidar unavailable; "
                        "using base_link + 0.07 fallback");
    }
    return fp_lidar_;
}

} // namespace rosiwit_slam_ros1