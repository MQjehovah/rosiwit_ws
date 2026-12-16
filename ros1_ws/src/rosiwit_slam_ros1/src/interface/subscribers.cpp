// ============================================================================
// subscribers.cpp — 兼容层自己订阅的输入回调
//
// 单一职责: 老接口除 SLAM 传感器外还吃几路底盘/升降信号
// (laserScan / chassisOdom / lift_*), 以及一条"原始点云"钩子。
// 这些是**输入**; 输出在 cloud_publisher.cpp。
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

// 最近一帧 2D 扫描对应的雷达原点 (base_link 系, TF base_link<-laser). 不改 Ros1SlamInterface
// 布局 (只重编改动的 ROS1 接口源文件也能与其余旧对象 ABI 兼容); 由 amclStep 读取.
static std::atomic<double> g_planar_sensor_x_base{0.0};
static std::atomic<double> g_planar_sensor_y_base{0.0};
double planarSensorXBase() { return g_planar_sensor_x_base.load(); }
double planarSensorYBase() { return g_planar_sensor_y_base.load(); }

void Ros1SlamInterface::laserScanCB(const sensor_msgs::LaserScan::ConstPtr& msg) {
    // 旧实现只用它做雷达频率统计 (legacy.cpp:209 -> laserScanCallBack)
    const ros::Time now = ros::Time::now();

    // C2b: 同时缓存 base 系 2D 点, 供平面匹配约束 / AMCL 使用 (只在定位模式下).
    // 过滤与导航侧一致: 丢弃过近的自反射和过远的噪声.
    if ((planar_constraint_enabled_ || amcl_enabled_) && slam_mode_ == SlamMode::LOCALIZATION &&
        msg && msg->ranges.size() >= 20) {
        geometry_msgs::TransformStamped tf;
        bool have_tf = !msg->header.frame_id.empty() &&
                       msg->header.frame_id == "base_link";
        if (!have_tf && tf_buffer_ && !msg->header.frame_id.empty()) {
            try {
                tf = tf_buffer_->lookupTransform("base_link", msg->header.frame_id,
                                                 msg->header.stamp, ros::Duration(0.03));
                have_tf = true;
            } catch (const tf2::TransformException&) {
                have_tf = false;
            }
        }
        if (have_tf) {
            // 注意: 2D 雷达是**倾斜安装**的, 取旋转的 rz/atan2 当 yaw 会把俯仰
            // 混进航向 (实测造成 ~12° 误差). 必须用完整旋转做 3D 变换再投影 xy.
            const auto & q = tf.transform.rotation;
            const Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
            const Eigen::Vector3d trans(tf.transform.translation.x,
                                        tf.transform.translation.y,
                                        tf.transform.translation.z);
            std::vector<rosiwit_slam::PlanarPoint> pts;
            pts.reserve(msg->ranges.size());
            for (size_t i = 0; i < msg->ranges.size(); ++i) {
                const float r = msg->ranges[i];
                if (!std::isfinite(r) || r < 0.15f || r > 8.0f) { continue; }
                const double a = msg->angle_min + msg->angle_increment * static_cast<double>(i);
                const Eigen::Vector3d p_laser(r * std::cos(a), r * std::sin(a), 0.0);
                const Eigen::Vector3d p = rot * p_laser + trans;
                pts.push_back({p.x(), p.y()});
            }
            if (pts.size() >= 60) {
                // slam_pub 线程正在 planarConstraintStep / amclStep 里读这两个成员
                std::lock_guard<std::mutex> lk(planar_mu_);
                planar_pts_base_.swap(pts);
                g_planar_sensor_x_base.store(trans.x());
                g_planar_sensor_y_base.store(trans.y());
                planar_pts_stamp_ = msg->header.stamp;
                ++planar_scan_seq_;   // 有新扫描: AMCL 据此决定是否更新
            }
        }
    }
    if (scan_window_start_.isZero()) { scan_window_start_ = now; scan_count_ = 0; return; }
    ++scan_count_;
    const double dt = (now - scan_window_start_).toSec();
    if (dt >= 1.0) {
        scan_hz_ = scan_count_ / dt;
        scan_window_start_ = now;
        scan_count_ = 0;
        std::cout << "[ros1_slam] /scan freq = " << scan_hz_ << " Hz" << std::endl;
    }
}

void Ros1SlamInterface::chassisOdomCB(const nav_msgs::Odometry::ConstPtr& msg) {
    // 旧实现无条件订阅并把它当运动先验喂给定位 (legacy.cpp:210 chassisOdomCallBack)
    engine_.onOdomMsg(msg);
    // 位姿-里程计一致性监测的输入 (同一定时器线程消费, 无锁)
    last_odom_x_ = msg->pose.pose.position.x;
    last_odom_y_ = msg->pose.pose.position.y;
    last_odom_t_ = msg->header.stamp.toSec();
    // AMCL 的运动模型输入: 里程计累计位姿 (任意固定坐标系, 滤波器只取增量)
    if (amcl_enabled_) {
        const auto& q = msg->pose.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        std::lock_guard<std::mutex> lk(amcl_odom_mu_);
        amcl_odom_x_ = msg->pose.pose.position.x;
        amcl_odom_y_ = msg->pose.pose.position.y;
        amcl_odom_yaw_ = yaw;
        amcl_odom_valid_ = std::isfinite(yaw);
    }
}

void Ros1SlamInterface::voOdomCB(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
    if (!msg) return;
    rosiwit_slam::PoseStamped p;
    p.time = msg->header.stamp.toSec();
    p.trans = rosiwit_slam::V3D(msg->pose.pose.position.x,
                                msg->pose.pose.position.y,
                                msg->pose.pose.position.z);
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    if (q.norm() < 1e-9) return;
    q.normalize();
    p.rot = q.toRotationMatrix();

    // 协方差: VO 节点按内点数给; 全 0 时用保守默认 (5cm / 2°)
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
    bool any = false;
    for (int i = 0; i < 6; ++i) {
        const double v = msg->pose.covariance[i * 6 + i];
        cov(i, i) = (v > 0.0) ? v : 0.0;
        any = any || (v > 0.0);
    }
    if (!any) {
        cov.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * (0.035 * 0.035);
        cov.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * (0.05 * 0.05);
    }
    // 相对观测: 只表达"相对上一帧走了多少", 绝对位置由本模块自己维护
    engine_.onRelative(p, cov);
    ++vo_msg_count_;
    if (vo_msg_count_ % 300 == 1)
        std::cout << "[ros1_slam] vo relative #" << vo_msg_count_
                  << " t=" << p.time << " pos=(" << p.trans.x() << "," << p.trans.y() << ")"
                  << std::endl;
}

void Ros1SlamInterface::liftStateCB(const std_msgs::String::ConstPtr& msg) {
    // 旧实现: localiza_ptr_->setCurrLiftState(lift_state) —— JSON {"isCurrentFloor","isLiftReach","valid"},
    // 旧定位在"电梯不在当前地图楼层"时暂停处理. 这里不参与决策, 只解析出来进 AMCL 的诊断日志.
    lift_state_ = msg->data;
    int cur = -1, reach = -1, valid = -1;
    try {
        const YAML::Node j = YAML::Load(msg->data);
        if (j && j.IsMap()) {
            if (j["isCurrentFloor"] && j["isCurrentFloor"].IsScalar()) cur = j["isCurrentFloor"].as<bool>() ? 1 : 0;
            if (j["isLiftReach"] && j["isLiftReach"].IsScalar()) reach = j["isLiftReach"].as<bool>() ? 1 : 0;
            if (j["valid"] && j["valid"].IsScalar()) valid = j["valid"].as<bool>() ? 1 : 0;
        }
    } catch (const std::exception& e) {
        static std::string last_bad;
        if (last_bad != msg->data) {
            last_bad = msg->data;
            std::cout << "[ros1_slam] lift/state: not JSON (" << e.what() << "): " << msg->data << std::endl;
        }
    }
    lift_is_current_floor_.store(cur);
    lift_is_reach_.store(reach);
    lift_valid_.store(valid);
}

void Ros1SlamInterface::liftTypeCB(const std_msgs::String::ConstPtr& msg) {
    if (lift_type_ == msg->data) return;
    lift_type_ = msg->data;
    int area_type = -1;
    if (!rosiwit_slam::parseAreaType(msg->data, area_type)) {
        std::cout << "[ros1_slam] lift_type: cannot parse (need a number or {\"area_type\": N}): "
                  << msg->data << std::endl;
        return;
    }
    // 电梯期间 2D 定位的开关 (2026-12-05, 沿用旧 xz_3d_slam 的协议):
    //   1 = 电梯前准备点 -> 打开 AMCL (并从当前位姿重新播种); 0 / -1 -> 关闭, 等 3D 接管.
    // 同时把电梯状态给核心: 进梯记 z, 期间 2D 位姿只解 x/y/yaw, z/roll/pitch 锁住 (2026-12-09).
    // 总开关 localization.use_2d_assist=false 时: 不把电梯 2D 状态/open 请求送进核心/AMCL.
    engine_.setElevatorActive(use_2d_assist_ &&
                              area_type == rosiwit_slam::kElevatorAreaTypeOn);
    const double now = ros::WallTime::now().toSec();
    bool changed = false, opened = false;
    if (use_2d_assist_) {
        std::lock_guard<std::mutex> lk(amcl_gate_mu_);
        changed = amcl_gate_.onAreaType(area_type, now, amcl_handover_timeout_);
        opened = changed && amcl_gate_.phase == rosiwit_slam::Elevator2dPhase::Active;
    }
    if (opened) {
        amcl_want_seed_wall_.store(now);
        amcl_want_seed_.store(true);
    }
    std::cout << "[ros1_slam] lift_type = " << msg->data << " (area_type " << area_type << ")"
              << (changed ? (opened ? " -> 2D localization ON (elevator)"
                                     : " -> 2D localization OFF, waiting for 3D")
                          : "")
              << std::endl;
}

} // namespace rosiwit_slam_ros1
