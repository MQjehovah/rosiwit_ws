// ============================================================================
// outputs.cpp — 兼容层之外的补充输出
//
// 只做一件事: 把核心输出的位姿变成导航要的 /lio_odom。
// (/world_cloud 已删除, 导航直接订原始雷达并自己做 TF)
// 老接口 (xz_3d_slam 兼容层) 负责 App 看到的一切; 这里不再重复。
// ============================================================================
#include "outputs.h"
#include "map_adapter.h"
#include "internal.h"   // kMapFrame

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <sstream>

#include <yaml-cpp/yaml.h>

using namespace rosiwit_slam;

namespace rosiwit_slam_ros1 {

Ros1OutputsInterface::Ros1OutputsInterface(ros::NodeHandle& nh, ros::NodeHandle& pnh,
                                   SlamAlgorithm& engine)
    : nh_(nh), pnh_(pnh), engine_(engine) {
    // ---- 发布 ----
    // App 只调老接口; 这里只发导航消费的两路输出。TF 由老接口独占 (重复发会打架)。
    odom_pub_ = nh_.advertise<nav_msgs::Odometry>("lio_odom", 1000);

    // /lio_odom 是小消息, 20ms 定时器 (io 线程) 足够; 重活都在线程池里。
    tick_timer_ = nh_.createTimer(
        ros::Duration(0.02), &Ros1OutputsInterface::timerTick, this);

    // 位姿输出平滑 (alpha-beta). **注意**: yaml 里 localization.matcher.output_filter
    // 是核心 GICP 的滤波参数, 不是这里; 本层用独立参数, 默认关闭.
    pnh_.param<double>("output_filter_alpha", out_filter_alpha_, 0.0);
    pnh_.param<double>("output_filter_beta", out_filter_beta_, 0.2);
    pnh_.param<double>("output_filter_extrap_s", out_filter_extrap_s_, 0.3);
    if (out_filter_alpha_ > 1e-6) {
        ROS_INFO("[ros1_slam] /lio_odom alpha-beta filter: alpha=%.2f beta=%.2f extrap=%.2fs",
                 out_filter_alpha_, out_filter_beta_, out_filter_extrap_s_);
    }
}

void Ros1OutputsInterface::timerTick(const ros::TimerEvent&) { onTick(); }

void Ros1OutputsInterface::onTick() {
    SlamOutput out;
    if (engine_.latestOutput(out) && out.has_new_pose) publishPose(out);
    // 在线标定的估算更新 (2s 节奏): 纯计算 -> cpu lane, 不再拖 /lio_odom
    scheduleCalibJob();
}

void Ros1OutputsInterface::publishPose(const SlamOutput& out) {
    const PreparedPose p = preparePose(out);
    if (p.new_pose) publishOdometry(p);
}

Ros1OutputsInterface::PreparedPose Ros1OutputsInterface::preparePose(const SlamOutput& out) {
    PreparedPose p;
    if (!(out.pose.time > 0.) || !std::isfinite(out.pose.time) ||
        !out.pose.trans.allFinite() || !out.pose.rot.allFinite()) return p;
    // 时钟回跳 (NTP 步进 / bag 回放): 基准不重置的话, 下面那个"> last + eps"
    // 会永远为假 -> /lio_odom 一直不发, 直到时钟追平原来的最大值.
    const bool rolled_back = out.pose.time < last_pose_time_ - 1.0;
    if (rolled_back) {
        ROS_WARN("[ros1_slam] /lio_odom: pose time went backwards (%.3f -> %.3f), reset latch",
                 last_pose_time_, out.pose.time);
        last_pose_time_ = -1.0;
    }
    if (out.pose.time <= last_pose_time_ + 1e-6) return p;
    // child_frame_id 由 global.frames.body_frame 决定。不能把 footprint
    // 或尚未换算的 IMU 位姿标成 base_link，也不能把旧快照伪装成新里程计。
    RigidTransform mount;
    if (engine_.bodyFrame().empty() || !engine_.imuFromChild(engine_.bodyFrame(), mount) ||
        !mount.valid) return p;
    p.pose = composeRightInv(out.pose, mount);
    p.stamp = ros::Time(p.pose.time);
    p.new_pose = true;
    last_pose_time_ = out.pose.time;

    // 输出平滑: alpha-beta 因果滤波. 只影响发布的位姿/轨迹/TF, 不改核心状态.
    if (out_filter_alpha_ > 1e-6) {
        const double t = p.stamp.toSec();
        if (!out_filter_.initialized() || rolled_back) {
            out_filter_.configure(out_filter_alpha_, out_filter_beta_, out_filter_extrap_s_);
            out_filter_.reset(p.pose);
        } else if (p.new_pose) {
            out_filter_.update(t, p.pose);
        }
        PoseStamped smoothed;
        if (out_filter_.poseAt(t, smoothed)) {
            smoothed.time = p.pose.time;
            smoothed.vel = p.pose.vel;
            p.pose = smoothed;
        }
    }
    return p;
}

void Ros1OutputsInterface::publishOdometry(const PreparedPose& p) {
    const Eigen::Quaterniond q(p.pose.rot);

    nav_msgs::Odometry odom;
    // 位姿是**全局地图系** (与 /curr_localization_pose、TF、/map 同源),
    // 以前用 world_frame="odom" 标在这里 -> 消费者会把它当局部里程计, 与 TF
    // 差一个 map->odom 偏移. 统一标 map.
    odom.header.frame_id = interface_internal::kMapFrame;
    odom.child_frame_id = engine_.bodyFrame();
    odom.header.stamp = p.stamp;
    odom.pose.pose.position.x = p.pose.trans.x();
    odom.pose.pose.position.y = p.pose.trans.y();
    odom.pose.pose.position.z = p.pose.trans.z();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    // 位姿协方差 (x,y,z,roll,pitch,yaw): 之前全零 = 对外宣称零不确定度,
    // 下游 (nav/robot_localization) 无法据此降级. 按定位状态/匹配度给保守估计.
    {
        double sig_t = 0.30, sig_r = 0.15;   // 默认: 建图/LIO 里程计精度
        if (engine_.pipelineMode() == "localization") {
            const auto st = engine_.localizationStatus();
            if (st == rosiwit_slam::ILocalization::LOST) {
                sig_t = 1.0; sig_r = 0.5;
            } else if (st == rosiwit_slam::ILocalization::INIT) {
                sig_t = 0.3; sig_r = 0.15;
            } else {
                sig_t = 0.05; sig_r = 0.02;
                const double m = engine_.getMatchingDegree();
                if (m < 0.60) { sig_t = 0.40; sig_r = 0.20; }
                else if (m < 0.75) { sig_t = 0.12; sig_r = 0.05; }
            }
        }
        odom.pose.covariance[0]  = sig_t * sig_t;
        odom.pose.covariance[7]  = sig_t * sig_t;
        odom.pose.covariance[14] = 0.05 * 0.05;
        odom.pose.covariance[21] = sig_r * sig_r;
        odom.pose.covariance[28] = sig_r * sig_r;
        odom.pose.covariance[35] = sig_r * sig_r;
    }
    const Eigen::Vector3d vel_body = q.conjugate() * p.pose.vel;
    odom.twist.twist.linear.x = vel_body.x();
    odom.twist.twist.linear.y = vel_body.y();
    odom.twist.twist.linear.z = vel_body.z();
    // 只发 /lio_odom; 机体的 /odom 由底盘发布, 不再重复一份 (S2)
    odom_pub_.publish(odom);
}

Ros1OutputsInterface::~Ros1OutputsInterface() {
    waitForAuxJobs();
}

} // namespace rosiwit_slam_ros1
