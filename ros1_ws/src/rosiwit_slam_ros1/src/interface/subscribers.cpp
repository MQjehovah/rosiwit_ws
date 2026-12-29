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
#include <cstring>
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
    // /scan 缓存给: 平面约束 / AMCL 线 / NDT 线(source=2d_laser). NDT(3d_projection) 不需要 /scan.
    if ((planar_constraint_enabled_ ||
         (aux2d_enabled_ && (!ndt_mode_ || ndt_source_2d_laser_))) &&
        slam_mode_ == SlamMode::LOCALIZATION && msg && msg->ranges.size() >= 20) {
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
    // 2026-12-21: 长走廊不标定强度 landmark: 2D 激光反光贴回波强度饱和 (1000),
    // 按阈值提取高强光束 -> 转到核心 lidar 系 -> 交给核心做在线 landmark 自学习/沿轴匹配.
    if (corridor_landmark_enabled_ && corridor_landmark_scan2d_ &&
        slam_mode_ == SlamMode::LOCALIZATION && msg &&
        msg->ranges.size() == msg->intensities.size() && !msg->ranges.empty() &&
        tf_buffer_ && !msg->header.frame_id.empty()) {
        geometry_msgs::TransformStamped tf_l;
        bool have_l = (corridor_landmark_lidar_frame_ == msg->header.frame_id);
        if (have_l) {
            tf_l.transform.rotation.w = 1.0;
            tf_l.transform.translation = geometry_msgs::Vector3();
        } else {
            try {
                tf_l = tf_buffer_->lookupTransform(corridor_landmark_lidar_frame_,
                                                   msg->header.frame_id,
                                                   msg->header.stamp, ros::Duration(0.03));
                have_l = true;
            } catch (const tf2::TransformException&) {
                have_l = false;
            }
        }
        if (have_l) {
            const auto& q = tf_l.transform.rotation;
            const Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
            const Eigen::Vector3d trans(tf_l.transform.translation.x,
                                        tf_l.transform.translation.y,
                                        tf_l.transform.translation.z);
            std::vector<rosiwit_slam::IntensityLandmarkPoint> pts;
            const float th = static_cast<float>(corridor_landmark_scan2d_intensity_min_);
            const double base_stamp = msg->header.stamp.toSec();
            const double tinc =
                (std::isfinite(msg->time_increment) && msg->time_increment > 0.0f)
                    ? static_cast<double>(msg->time_increment)
                    : 0.0;
            for (size_t i = 0; i < msg->ranges.size(); ++i) {
                const float r = msg->ranges[i];
                const float it = msg->intensities[i];
                if (!std::isfinite(r) || !std::isfinite(it) || it < th) continue;
                if (r < msg->range_min || r > msg->range_max) continue;
                const double a = msg->angle_min + msg->angle_increment * static_cast<double>(i);
                const Eigen::Vector3d p_laser(r * std::cos(a), r * std::sin(a), 0.0);
                const Eigen::Vector3d p = rot * p_laser + trans;
                rosiwit_slam::IntensityLandmarkPoint up;
                up.x = static_cast<float>(p.x());
                up.y = static_cast<float>(p.y());
                up.z = static_cast<float>(p.z());
                up.intensity = it;
                up.stamp = base_stamp + static_cast<double>(i) * tinc;
                pts.push_back(up);
            }
            if (!pts.empty()) {
                engine_.onIntensityLandmarks(pts, base_stamp);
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

// ----------------------------------------------------------------------------
// 3D 雷达点云压扁成"虚拟 2D 扫描" (NDT 线 source=3d_projection, 2026-12-21)
//   变换到 base_link -> 取高度带 [ndt_z_min_, ndt_z_max_] (去掉地面/天花板) -> 去掉车体自身盒
//   (与 mapping.frontend.self_filter 同一组数) -> 投影到 xy -> 按方位角分箱, 每箱取最近点 (像一帧
//   2D 激光扫描: 角度均匀、每个方向一个最近回波) -> 存 ndt_pts_base_ (车体系点) 给 amclStep 的
//   ndt 路径用. 只在 ndt 模式订阅 (lidar_scan_sub_); 其它模式零开销.
// ----------------------------------------------------------------------------
void Ros1SlamInterface::lidarCloudCB(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (!ndt_mode_ || ndt_source_2d_laser_ || !msg) return;
    if (slam_mode_ != SlamMode::LOCALIZATION) return;
    // 字段偏移 (万集点云: x/y/z float32)
    int ox = -1, oy = -1, oz = -1;
    for (const auto& f : msg->fields) {
        if (f.name == "x") ox = static_cast<int>(f.offset);
        else if (f.name == "y") oy = static_cast<int>(f.offset);
        else if (f.name == "z") oz = static_cast<int>(f.offset);
    }
    if (ox < 0 || oy < 0 || oz < 0) return;
    if (msg->data.empty() || msg->width == 0 || msg->height == 0) return;
    const size_t step = msg->point_step;
    if (step < sizeof(float) ||
        static_cast<size_t>(ox) + sizeof(float) > step ||
        static_cast<size_t>(oy) + sizeof(float) > step ||
        static_cast<size_t>(oz) + sizeof(float) > step) {
        return;
    }
    const size_t width = msg->width;
    const size_t height = msg->height;
    if (width > msg->data.size() / step) return;
    const size_t packed_row = width * step;
    const size_t row_step = msg->row_step >= packed_row ? msg->row_step : packed_row;
    if (row_step > msg->data.size() / height) return;

    // TF base_link <- 点云坐标系 (完整旋转: 3D 雷达是斜装的)
    geometry_msgs::TransformStamped tf;
    bool have_tf = (msg->header.frame_id == "base_link");
    if (have_tf) {
        tf.transform.rotation.w = 1.0;
        tf.transform.rotation.x = tf.transform.rotation.y = tf.transform.rotation.z = 0.0;
        tf.transform.translation.x = tf.transform.translation.y = tf.transform.translation.z = 0.0;
    } else if (tf_buffer_ && !msg->header.frame_id.empty()) {
        // 点云 header.frame_id 可能是驱动自己的名字 (实车万集: "vanjee_lidar"), 而 URDF / TF 里
        // 雷达帧叫 lidar (或 ~lidar_frame 指定). 直接查 header.frame_id 会永远失败 -> NDT 收不到
        // 虚拟扫描, amclStep 静默返回. 依次试 header / 配置的雷达帧 / 常见别名.
        const std::string candidates[] = {msg->header.frame_id, ndt_lidar_frame_, "lidar",
                                          "vanjee_lidar", "laser"};
        std::string used_frame;
        for (const std::string& frame : candidates) {
            if (frame.empty()) continue;
            try {
                tf = tf_buffer_->lookupTransform("base_link", frame,
                                                 msg->header.stamp, ros::Duration(0.03));
                have_tf = true;
                used_frame = frame;
                break;
            } catch (const tf2::TransformException&) {
                have_tf = false;
            }
        }
        if (have_tf && used_frame != msg->header.frame_id) {
            static bool fallback_logged = false;
            if (!fallback_logged) {
                fallback_logged = true;
                ROS_WARN_STREAM("[ros1_slam] ndt: cloud frame '" << msg->header.frame_id
                                << "' not in TF; using lidar frame '" << used_frame << "'");
            }
        }
    }
    if (!have_tf) return;
    const auto& q = tf.transform.rotation;
    const Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
    const Eigen::Vector3d trans(tf.transform.translation.x, tf.transform.translation.y,
                                tf.transform.translation.z);

    const int bins = std::max(1, static_cast<int>(std::lround(2.0 * M_PI / std::max(1e-3, ndt_scan_bin_rad_))));
    std::vector<float> best_r(static_cast<size_t>(bins), 1e30f);
    std::vector<rosiwit_slam::PlanarPoint> best_pt(static_cast<size_t>(bins));
    const size_t n = width * height;
    const uint8_t* base = msg->data.data();
    for (size_t i = 0; i < n; ++i) {
        const size_t row = i / width;
        const size_t col = i % width;
        const uint8_t* p = base + row * row_step + col * step;
        float fx, fy, fz;
        std::memcpy(&fx, p + ox, sizeof(float));
        std::memcpy(&fy, p + oy, sizeof(float));
        std::memcpy(&fz, p + oz, sizeof(float));
        if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) continue;
        const Eigen::Vector3d q3 = rot * Eigen::Vector3d(fx, fy, fz) + trans;
        if (q3.z() < ndt_z_min_ || q3.z() > ndt_z_max_) continue;
        if (ndt_self_filter_ && q3.x() > ndt_self_x_min_ && q3.x() < ndt_self_x_max_ &&
            q3.y() > ndt_self_y_min_ && q3.y() < ndt_self_y_max_ &&
            q3.z() > ndt_self_z_min_ && q3.z() < ndt_self_z_max_) {
            continue;
        }
        // 距离和方位角统一以 base_link 原点计算 (q3 已变换到 base_link);
        // 之前 r 用雷达原点、角度用 base 原点, 外参平移非零时两者不一致.
        const double r = std::hypot(q3.x(), q3.y());
        if (r < ndt_scan_min_range_ || r > ndt_scan_max_range_) continue;
        int b = static_cast<int>(std::floor((std::atan2(q3.y(), q3.x()) + M_PI) /
                                            (2.0 * M_PI) * static_cast<double>(bins)));
        if (b < 0) b = 0;
        if (b >= bins) b = bins - 1;
        if (r < static_cast<double>(best_r[static_cast<size_t>(b)])) {
            best_r[static_cast<size_t>(b)] = static_cast<float>(r);
            best_pt[static_cast<size_t>(b)] = {q3.x(), q3.y()};
        }
    }
    std::vector<rosiwit_slam::PlanarPoint> pts;
    pts.reserve(static_cast<size_t>(bins));
    for (int b = 0; b < bins; ++b) {
        if (best_r[static_cast<size_t>(b)] < 1e29f) pts.push_back(best_pt[static_cast<size_t>(b)]);
    }
    if (pts.size() < 20) return;
    {
        std::lock_guard<std::mutex> lk(ndt_scan_mu_);
        ndt_pts_base_.swap(pts);
        ndt_sensor_x_ = trans.x();
        ndt_sensor_y_ = trans.y();
        ndt_pts_stamp_ = msg->header.stamp;
        ++ndt_scan_seq_;
    }
}

void Ros1SlamInterface::chassisOdomCB(const nav_msgs::Odometry::ConstPtr& msg) {
    // 旧实现无条件订阅并把它当运动先验喂给定位 (legacy.cpp:210 chassisOdomCallBack)
    engine_.onOdomMsg(msg);
    // 位姿-里程计一致性监测的输入 (同一定时器线程消费, 无锁)
    last_odom_x_ = msg->pose.pose.position.x;
    last_odom_y_ = msg->pose.pose.position.y;
    last_odom_t_ = msg->header.stamp.toSec();
    // AMCL 的运动模型输入: 带时间戳的里程计队列 (滤波器只取增量).
    // 2026-12-25 (E06): 以前只留最新一帧, 2D 定位任务取到的是"处理时刻"的轮速位姿, 而扫描是几十~几百
    // 毫秒前采的 —— 车在动时先验带着 v x 延迟 的误差. 现在按时间存, 由 2D 任务插值到扫描时刻.
    if (aux2d_enabled_) {
        const auto& q = msg->pose.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        std::lock_guard<std::mutex> lk(amcl_odom_mu_);
        amcl_odom_hist_.push(msg->header.stamp.toSec(), msg->pose.pose.position.x,
                             msg->pose.pose.position.y, yaw);
        amcl_odom_valid_ = true;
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
    if (!std::isfinite(q.norm()) || q.norm() < 1e-9 || !p.trans.allFinite()) return;
    q.normalize();
    p.rot = q.toRotationMatrix();

    // Both bundled VO producers use internal [rotation, translation] order.
    // Preserve unknown variance until the consumer selects ground or legacy VO.
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
    for (int i = 0; i < 6; ++i) {
        const double v = msg->pose.covariance[i * 6 + i];
        if (v > 0 && std::isfinite(v)) cov(i,i) = v;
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
    // 2D 辅助定位未启用 (provider=none 或对应线 enabled=false) 时: 不把电梯 2D 状态/open 请求送进核心/定位步骤.
    engine_.setElevatorActive(aux2d_enabled_ &&
                              area_type == rosiwit_slam::kElevatorAreaTypeOn);
    const double now = ros::WallTime::now().toSec();
    bool changed = false, opened = false;
    if (aux2d_enabled_) {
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
                                     : " -> 2D exit requested (core confirms 3D handover)")
                          : "")
              << std::endl;
}

} // namespace rosiwit_slam_ros1
