// ============================================================================
// pose_publisher.cpp — 兼容层的位姿 / 健康 / TF 发布
//
// 单一职责: 按 legacy 语义发布"这一帧在哪里、可不可信":
//   curr_localization_pose / slam/info / /localization/state / TF map->odom,
//   以及建图/定位两种模式的位姿分支与节流。
// 不在这里做的事: 2D 平面约束算法 (planar_constraint.cpp, 它只产出修正量)。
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
// 发布侧 latch 的统一复位点。**只在 slam_pub 线程执行** (publishCurrPose 开头),
// 服务线程通过 requestPublishReset(mask) 置位, 不直接碰这些字段。
void Ros1SlamInterface::applyPublishResetIfRequested() {
    const uint32_t mask = pub_reset_mask_.exchange(0);
    if (mask == 0) return;
    pub_reset_seen_++;
    if (mask & kPubResetPoseLatch) {
        curr_pose_valid_ = false;
        have_map_odom_ = false;          // TF latch 一并由发布线程复位
        last_map_odom_pub_ = ros::Time();
        last_tf_send_time_ = ros::Time();
        last_pose_pub_stamp_ = ros::Time();
        last_new_pose_ros_ = ros::Time();
        last_high_rate_pub_ = ros::Time();
        last_high_rate_tf_ = ros::Time();
        last_pose_stamp_ = 0.0;
    }
    if (mask & kPubResetLocStatus) {
        last_core_loc_status_ = rosiwit_slam::ILocalization::INIT;
        core_ever_localized_ = false;
    }
    if (mask & kPubResetOdomMon) {
        odom_mon_.reset();
        odom_mon_wrong_prev_ = false;
    }
    if (mask & kPubResetPath) {
        last_mapping_path_time_ = -1.0;
        last_mapping_path_pub_ = ros::Time();
        std::lock_guard<std::mutex> lk(path_mu_);
        mapping_path_msg_ = nav_msgs::Path();
    }
    if (mask & kPubResetPlanar) {
        std::lock_guard<std::mutex> lk(planar_mu_);
        planar_ever_locked_ = false;
        planar_field_.clear();
        planar_pending_ = false;
    }
    if (mask & kPubResetInfoThrottle) { last_location_info_pub_ = ros::Time(); }
    if (mask & kPubResetDebugFlags)   { debug_map_published_.store(false); }
}

// 20ms 心跳 (io 线程): 只发小消息。定位线程/线程池卡顿时, 这个心跳仍然在跑,
// 所以 App 不会因为某一帧慢就判"节点死了"。
void Ros1SlamInterface::timerHeartbeat(const ros::TimerEvent&) {
    publishCurrPose();
}

void Ros1SlamInterface::publishCurrPose() {
    const ros::Time tick = ros::Time::now();
    if (!last_tick_time_.isZero() && (last_tick_time_ - tick).toSec() > 1.0)
        requestPublishReset(kPubResetPoseLatch | kPubResetInfoThrottle);
    last_tick_time_ = tick;
    applyPublishResetIfRequested();
    updateModeFromCore();

    // 切图期间核心已 idle、旧输出快照已清空；这里再兜底，任何残留的旧图输出都不发布。
    // 旧图坐标不发, 但状态消息和 TF 占位不能断流 (2026-12-25 E02: 大图装载可达 25s, 以前整个发布
    // 循环直接 return, 20ms 心跳/状态消息全停, 上层只能靠猜)。
    if (slam_mode_ == SlamMode::LOCALIZATION && map_switch_busy_.load()) {
        publishMapSwitchPending();
        return;
    }

    // 核心状态变化不一定伴随新位姿（例如 seed 首帧被拒 -> LOST），
    // 因此状态变化必须独立于 pose 输出立即上报。
    publishCoreStatusIfChanged();

    // C2b: 2D 激光约束 (只在 DEGRADED/LOST 且曾定位成功过时介入, 内部自带节流).
    // 2D 匹配是纯计算, 投到 cpu lane: 在发布线程上跑会直接顶住位姿/TF.
    schedulePlanarJob();
    // 2D 激光 AMCL (电梯期间维持定位): 同样是纯计算, 投到池线程, 内部自带节流.
    scheduleAmclJob();

    SlamOutput out;
    const bool got_out = engine_.latestOutput(out);
    if (got_out) core_state_.store(static_cast<int>(out.state));   // 高频路径判 LOST 用
    bool have_out = got_out && out.has_new_pose;

    // [PubProbe] 发布心跳：区分“发布链路被锁住”和“核心没有新位姿”。
    {
        static int pub_n = 0;
        if (++pub_n % 1000 == 0) {
            std::cout << "[PubProbe] tick=" << pub_n << " mode=" << modeName(slam_mode_)
                      << " have_new_pose=" << (have_out ? 1 : 0)
                      << " pose_time=" << out.pose.time << std::endl;
        }
    }

    // 核心位姿是雷达的(r_il=单位阵); 对外发布前按 base_link <- lidar 换到 base_link。
    // 以前用 baseImu 换算, 与输入侧的車底->雷达不对称, 高度对不上。
    if (have_out) {
        computeLidarToBase();
        if (engine_.computeBaseFrames(/*blocking=*/false) && engine_.baseFootprintLidar().valid) {
            out.pose = composeRightInv(out.pose, engine_.baseFootprintLidar());
        } else if (slam_mode_ == SlamMode::LOCALIZATION) {
            // 定位输出必须是 base_footprint 位姿；外参不可用时不能把传感器位姿冒充车体发布。
            have_out = false;
        }
    }

    bool publish_info = true;
    if (slam_mode_ == SlamMode::LOCALIZATION) {
        const PoseTickResult r = publishLocalizationPose(out, have_out);
        if (r == PoseTickResult::DropTick) return;
        // 即使没有新位姿（全局重定位/GICP 占用 worker 时），也按 10Hz 节流
        // 重发 slam/info，让界面持续看到 INIT/LOST，而不是认为节点卡死。
        publish_info = true;
    } else if (slam_mode_ == SlamMode::MAPPING) {
        publishMappingPose(out, have_out);
    }

    // 建图时 TF 跟随位姿定时器；定位时由高频发布块统一节流。
    if (slam_mode_ == SlamMode::MAPPING && use_tf_) sendTransform();

    if (slam_mode_ == SlamMode::LOCALIZATION) {
        // ★2026-11-24: 顺序反过来 —— 先发高频位姿/TF, 它会把 curr_pose_ 更新成
        // "预测到 now" 的位姿, 再发 /slam/info。导航同时吃 TF 和 /slam/info,
        // 之前 info 用的是 10Hz 匹配位姿(最多落后 100ms), TF 用的是预测位姿,
        // 两者差一个 v·100ms / ω·100ms -> 现场报"tf 和 slam/info 不同步", 走起来画龙.
        publishHighRateLocalizationPose(publish_info);
        if (publish_info) publishSlamInfoThrottled();
        // /map 是 latched, 且 /switch_map 载图时已经 publish 过一次;
        // 定位模式下地图不变, 不再按 1Hz 重发整张 43MB 栅格.
    } else if (publish_info) {
        publishSlamInfoThrottled();
    }
}

Ros1SlamInterface::PoseTickResult Ros1SlamInterface::publishLocalizationPose(
    const SlamOutput& out, bool have_out) {
    // 旧定位分支有同帧去重：重复帧不更新位姿，也不发 slam/info (legacy.cpp:1121-1125)。
    if (!have_out) return PoseTickResult::NoInfo;

    const double t = out.pose.time;
    if (!std::isfinite(t) || t - last_pose_stamp_ < 1e-4) return PoseTickResult::NoInfo;

    const double yaw = stdYawFromRot(out.pose.rot);
    if (!std::isfinite(out.pose.trans.x()) || !std::isfinite(out.pose.trans.y()) ||
        !std::isfinite(yaw)) {
        std::cout << "XZSlamInterFace::publishCurrPose(), curr_pose has NaN, drop this frame"
                  << std::endl;
        return PoseTickResult::DropTick;
    }

    const double cx = out.pose.trans.x(), cy = out.pose.trans.y(), cz = out.pose.trans.z();
    const Eigen::Quaterniond cq = Eigen::Quaterniond(out.pose.rot).normalized();
    const ros::Time stamp(t);
    // 延迟到达的匹配帧只更新帧级诊断，不能把位姿话题或 /slam/info 拉回过去。
    if (stamp > last_pose_pub_stamp_) {
        {
            std::lock_guard<std::mutex> lk(pose_mu_);
            curr_pose_.x = cx;
            curr_pose_.y = cy;
            curr_pose_.z = cz;
            curr_pose_.yaw = yaw;
            curr_pose_.q = cq;
        }
        geometry_msgs::PoseStamped ps;
        ps.header.frame_id = kMapFrame;
        ps.header.stamp = stamp;
        ps.pose.position.x = cx;
        ps.pose.position.y = cy;
        ps.pose.position.z = cz;
        ps.pose.orientation.x = cq.x();
        ps.pose.orientation.y = cq.y();
        ps.pose.orientation.z = cq.z();
        ps.pose.orientation.w = cq.w();
        pose_puber_.publish(ps);
        last_pose_pub_stamp_ = stamp;
    }
    // AMCL 播种仍以处理到新匹配帧为准。
    amcl_pose_pub_wall_.store(ros::WallTime::now().toSec());
    last_pose_stamp_ = t;

    // LOST 的 loose output 只用于保持最后位置，不算“定位成功”。
    if (out.state != rosiwit_slam::SlamState::LOST) {
        curr_pose_valid_ = true;
        last_new_pose_ros_ = ros::Time::now();
        // 2026-12-01 记下最后一次定位态位姿; 2026-12-02 审计 B-I8:
        //   挪到 LOST 判断之后 —— LOST 的松散位姿不能当"最近一次定位位姿"被扩展建图拿去当初值。
        {
            std::lock_guard<std::mutex> lk2(last_loc_mu_);
            last_any_pose_ = out.pose;
            last_any_time_.store(ros::WallTime::now().toSec());
            last_loc_pose_ = out.pose;          // 定位态: 扩展初值的首选来源
            last_loc_time_.store(ros::WallTime::now().toSec());
        }
    }

    // confidently-wrong 防线：匹配分高但位姿锁错时，激光位移 vs 轮速位移是唯一信号。
    if (last_odom_t_ > 0.0) {
        odom_mon_.onPose(t, cx, cy, last_odom_x_, last_odom_y_);
        const bool wrong = odom_mon_.wrongness();
        if (wrong && !odom_mon_wrong_prev_) {
            addWarningCode(20003505);
            std::cout << "[ros1_slam] pose-odom DEVIATION " << odom_mon_.deviation()
                      << "m -> warning 20003505" << std::endl;
        }
        odom_mon_wrong_prev_ = wrong;
    }
    return PoseTickResult::Info;
}

void Ros1SlamInterface::publishMappingPose(const SlamOutput& out, bool have_out) {
    if (!have_out) return;

    last_pose_stamp_ = out.pose.time;
    // curr_pose_ 由 tick 线程写、存图服务经 currentPoseSnapshot() 读 (持 pose_mu_);
    // 写侧以前完全不加锁 -> 可能读到 (x,y,yaw) 与四元数不同源的撕裂值。
    const double px = out.pose.trans.x();
    const double py = out.pose.trans.y();
    const double pz = out.pose.trans.z();
    const double pyaw = stdYawFromRot(out.pose.rot);
    Eigen::Quaterniond pq(out.pose.rot);
    pq.normalize();
    {
        std::lock_guard<std::mutex> lk(pose_mu_);
        curr_pose_.x = px;
        curr_pose_.y = py;
        curr_pose_.z = pz;
        curr_pose_.yaw = pyaw;
        curr_pose_.q = pq;
        // 2026-12-02 审计 B-I3: 建图态的 base 位姿 (新图系) 也要缓存 —— "存完图切图"的兜底靠它
        std::lock_guard<std::mutex> lk2(last_loc_mu_);
        last_any_pose_ = out.pose;
        last_any_time_.store(ros::WallTime::now().toSec());
    }

    geometry_msgs::PoseStamped ps;
    ps.header.frame_id = kMapFrame;
    ps.header.stamp = (out.pose.time > 0) ? ros::Time(out.pose.time) : ros::Time::now();
    ps.pose.position.x = px;
    ps.pose.position.y = py;
    ps.pose.position.z = pz;
    ps.pose.orientation.x = pq.x();
    ps.pose.orientation.y = pq.y();
    ps.pose.orientation.z = pq.z();
    ps.pose.orientation.w = pq.w();
    pose_puber_.publish(ps);

    if (out.pose.time <= last_mapping_path_time_ + 1e-6) return;
    last_mapping_path_time_ = out.pose.time;
    {
        // 发布线程按 1Hz 整条序列化; 这里 push_back/erase 会让 vector 扩容 ->
        // 与 publish 并发时是 UB (畸形 Path 甚至崩溃)。
        std::lock_guard<std::mutex> lk(path_mu_);
        mapping_path_msg_.poses.push_back(ps);
        if (mapping_path_msg_.poses.size() > kMaxMappingPathPoses) {
            const size_t drop = kMaxMappingPathPoses / 10;
            mapping_path_msg_.poses.erase(mapping_path_msg_.poses.begin(),
                                          mapping_path_msg_.poses.begin() + drop);
        }
    }
}

void Ros1SlamInterface::publishCoreStatusIfChanged() {
    if (slam_mode_ != SlamMode::LOCALIZATION) return;
    const auto st = engine_.localizationStatus();
    if (st == last_core_loc_status_) return;
    publishLocationInfo();
}

void Ros1SlamInterface::publishSlamInfoThrottled() {
    const ros::Time now = ros::Time::now();
    // 2026-11-24: 0.1 -> 0.05 (10Hz -> 20Hz). 导航订的是 /slam/info 的位姿,
    // 而 robot_pose 是 ESKF 传播到"现在"的预测值, 每次都是新值(不是零阶保持重复发).
    if (!last_location_info_pub_.isZero() &&
        (now - last_location_info_pub_).toSec() < 0.04) return;
    publishLocationInfo();
    last_location_info_pub_ = now;
}

void Ros1SlamInterface::publishHighRateLocalizationPose(bool info_published) {
    (void)info_published;   // 高频输出不再依赖本 tick 是否发了 /slam/info
    if (!curr_pose_valid_) {
        broadcastMapOdom();
        return;
    }
    const ros::Time now = ros::Time::now();
    // 2026-12-02: LOST 立即冻结最后有效位姿。原来 LOST 后还有 1s 的"新鲜期"继续用
    // ESKF 预测推进 (预测 = 最后修正 + 轮速积分) -> 丢定位后位置会跟着轮速漂,
    // 再叠加恢复时的重定位, 看起来就是"出门后车在地图上跑偏/跳变"。
    if (core_state_.load() == static_cast<int>(rosiwit_slam::SlamState::LOST) ||
        engine_.localizationStatus() == rosiwit_slam::ILocalization::LOST) {
        broadcastMapOdom();              // 冻结并持续广播最后有效 map->odom
        publishSlamInfoThrottled();      // info 用冻结的 curr_pose_ (不再被 pred 覆盖)
        return;
    }
    const bool fresh = !last_new_pose_ros_.isZero() &&
                       (now - last_new_pose_ros_).toSec() <= 1.0;
    if (!fresh) {
        broadcastMapOdom();
        publishSlamInfoThrottled();
        return;
    }
    if (!last_high_rate_pub_.isZero() && (now - last_high_rate_pub_).toSec() < 0.02) return;

    // 高频输出用 ESKF 传播到"现在"的位姿, 而不是零阶保持上一帧匹配结果:
    // 匹配是 10Hz, 保持会造成 100~200ms 滞后和阶梯感.
    rosiwit_slam::PoseStamped pred;
    bool have_pred =
        (slam_mode_ == SlamMode::LOCALIZATION) && engine_.getHighRatePose(now.toSec(), pred);
    // 预测位姿在雷达/IMU 系下, 对外发布的是 base_footprint 系:
    // 必须和 10Hz 主路径一样做一次安装外参合成, 否则会差一个安装 yaw (实测 ~90°).
    if (have_pred) {
        if (engine_.computeBaseFrames(/*blocking=*/false) &&
            engine_.baseFootprintLidar().valid) {
            pred = composeRightInv(pred, engine_.baseFootprintLidar());
        } else {
            // 缺外参时不能把传感器位姿当 base 位姿发布
            have_pred = false;
        }
    }
    // TF 自己按 odom 采样时刻查询，当前预测不可用时也可能有有效历史。
    if (use_tf_ && (last_high_rate_tf_.isZero() ||
                    (now - last_high_rate_tf_).toSec() >= 0.05)) {
        sendTransform();
        last_high_rate_tf_ = now;
    }
    last_high_rate_pub_ = now;
    if (!have_pred) return;
    {
        geometry_msgs::PoseStamped ps;
        ps.header.frame_id = kMapFrame;
        ps.header.stamp = ros::Time(pred.time);
        if (ps.header.stamp <= last_pose_pub_stamp_) return;
        ps.pose.position.x = pred.trans.x();
        ps.pose.position.y = pred.trans.y();
        ps.pose.position.z = pred.trans.z();
        Eigen::Quaterniond pq(pred.rot);
        pq.normalize();
        ps.pose.orientation.x = pq.x();
        ps.pose.orientation.y = pq.y();
        ps.pose.orientation.z = pq.z();
        ps.pose.orientation.w = pq.w();
        pose_puber_.publish(ps);
        last_pose_pub_stamp_ = ps.header.stamp;
        if (curr_pose_valid_) {
            // 位姿话题和状态使用同一预测，TF 另按 odom 时刻查询。
            std::lock_guard<std::mutex> lk(pose_mu_);
            curr_pose_.x = ps.pose.position.x;
            curr_pose_.y = ps.pose.position.y;
            curr_pose_.z = ps.pose.position.z;
            curr_pose_.yaw = stdYawFromRot(pred.rot);
            curr_pose_.q = Eigen::Quaterniond(pred.rot);
            curr_pose_.q.normalize();
        }
    }
}

void Ros1SlamInterface::publishZeroPoseInfo() {
    // 切图后旧图的 map->odom 不能再沿用: TF latch 的复位交给 slam_pub
    // (kPubResetPoseLatch, beginMapSwitch 已置位), 这里只把位姿清零。
    {
        std::lock_guard<std::mutex> lk(pose_mu_);
        curr_pose_ = Xz3dPose();
    }
    // 节流戳与 planar 状态归 slam_pub 线程写: 这里只置复位掩码
    requestPublishReset(kPubResetInfoThrottle | kPubResetPlanar);
    slam_info_puber_.publish(
        buildSlamInfo(/*slam_state=*/1, /*location_status=*/1, mapName(),
                      0.0, 0.0, 0.0,
                      static_cast<float>(realtime_grid_map_area_), 0.0f));
}

void Ros1SlamInterface::publishMapSwitchPending() {
    // TF: 没有有效校正时只发占位 (map->odom 单位变换, 保证 TF 树完整), 不代表楼层定位有效.
    broadcastMapOdom();
    // 状态消息: INIT + 零位姿 (与切图开始时的 publishZeroPoseInfo 同一份), 5Hz 节流.
    // 不在这里查询核心状态: 切图期间核心正在换对象图.
    const ros::Time now = ros::Time::now();
    if (!map_switch_info_pub_.isZero() && (now - map_switch_info_pub_).toSec() < 0.2) return;
    map_switch_info_pub_ = now;
    slam_info_puber_.publish(
        buildSlamInfo(/*slam_state=*/1, /*location_status=*/1, mapName(),
                      0.0, 0.0, 0.0,
                      static_cast<float>(realtime_grid_map_area_), 0.0f));
}

void Ros1SlamInterface::publishLocationInfo() {
    // curr_pose_ 由本线程写、服务线程 (publishZeroPoseInfo) 也会写, 读侧必须持锁取快照
    Xz3dPose p = currentPoseSnapshot();   // 下面可能把 NaN 归零, 所以是可变副本
    // legacy.cpp:1826-1830: 任一 NaN 则三者归零
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) {
        p.x = 0.0; p.y = 0.0; p.yaw = 0.0;
    }

    int8_t slam_state = 2;
    int8_t location_status = 0;
    float map_area = 0.0f;
    // 定位匹配度: 旧实现在 LOCALIZATION 且**不在重定位中**时取 localiza.getFitness()
    // (legacy.cpp:1866, 在 status 的 if/else **之后**, 所以 status=2 时也会带上真值 ——
    //  实机实测正是 location_status=2 且 matching_degree=0.831)。其它模式留 0。
    float matching_degree = 0.0f;

    switch (slam_mode_) {
        case SlamMode::LOCALIZATION: {
            slam_state = 1;   // legacy.cpp:1842
            map_area = static_cast<float>(realtime_grid_map_area_);

            // 状态唯一来源：核心 localizationStatus()。
            // ROS 层只做协议映射：LOCALIZED=0, INIT=1, LOST=2。
            const auto st = engine_.localizationStatus();
            switch (st) {
                case rosiwit_slam::ILocalization::LOCALIZED:  location_status = 0; break;
                case rosiwit_slam::ILocalization::INIT:       location_status = 1; break;
                case rosiwit_slam::ILocalization::LOST:        location_status = 2; break;
            }
            relocating_ = (st == rosiwit_slam::ILocalization::INIT) ||
                          (ros::WallTime::now().toSec() < relocating_until_.load());
            // 定位模式下的任何状态（正常 / 初始化 / 丢失）都输出核心当前或最后一次
            // fitness，HMI 才能在定位丢失或恢复过程中继续显示位置和置信度。
            matching_degree = static_cast<float>(engine_.getMatchingDegree());
            if (st == rosiwit_slam::ILocalization::LOCALIZED) {
                core_ever_localized_ = true;
                planar_ever_locked_ = true;
            }

            // LOST 边沿 -> 20003504。状态本身由核心给出，这里只负责告警边沿。
            if (st == rosiwit_slam::ILocalization::LOST &&
                last_core_loc_status_ != rosiwit_slam::ILocalization::LOST &&
                core_ever_localized_) {
                addWarningCode(20003504);
                std::cout << "[ros1_slam] core LOST -> warning 20003504 (pose lost)" << std::endl;
            }
            last_core_loc_status_ = st;
            break;
        }
        case SlamMode::MAPPING:   // legacy.cpp:1873-1882
            slam_state = 0;
            location_status = 0;
            map_area = static_cast<float>(realtime_grid_map_area_);
            break;
        case SlamMode::FREE:      // legacy.cpp:1883-1886
            slam_state = 1;
            location_status = 1;
            break;
        default:                  // legacy.cpp:1887-1889
            slam_state = 2;
            break;
    }
    // 最终覆盖 (legacy.cpp:1891-1894): 在 switch **之后**, 会改写 FREE/MAPPING 的结果
    if (relocating_) {
        slam_state = 1;
        location_status = 1;
    }

    slam_info_puber_.publish(
        buildSlamInfo(slam_state, location_status, curr_map_name_, p.x, p.y, p.yaw, map_area,
                      matching_degree));


    // ---- 定位健康等级 (仅用于日志) ----
    // 0=INIT 1=TRACKING 2=DEGRADED 3=LOST
    // 注: /localization/state 用的是自建消息 LocalizationState, 本机型厂商包没有该消息
    //     定义、也没有消费者, 已移除发布 (需要时再在本地 msg/ 里定义并恢复)。
    int8_t health = 3;
    if (slam_mode_ == SlamMode::LOCALIZATION) {
        if (location_status == 0) {          // LOCALIZED
            health = (matching_degree >= loc_degrade_matching_) ? 1 : 2;
        } else if (location_status == 1) {   // INIT / 重定位中
            health = 0;
        }
    } else if (slam_mode_ == SlamMode::MAPPING) {
        health = 1;
    } else if (slam_mode_ == SlamMode::FREE) {
        health = 0;
    }
    double prior_xy = 0.0, prior_yaw = 0.0;
    const bool has_prior = engine_.priorUncertainty(prior_xy, prior_yaw);
    ROS_INFO_THROTTLE(2.0,
        "[locstate] mode=%s st=%d matching=%.3f pos=(%.3f,%.3f,%.1fdeg) health=%d "
        "relocating=%d planar=%d prior=(%s%.3f,%.3f)",
        modeName(slam_mode_), static_cast<int>(engine_.localizationStatus()),
        static_cast<double>(matching_degree), p.x, p.y, p.yaw * 57.2957795,
        static_cast<int>(health), relocating_.load() ? 1 : 0,
        planar_constraint_enabled_ ? 1 : 0, has_prior ? "" : "n/a ",
        has_prior ? prior_xy : 0.0, has_prior ? prior_yaw : 0.0);

}



// ---------------------------------------------------------------- [T7] 告警
void Ros1SlamInterface::sendTransform() {
    // legacy.cpp:1899-1936 逐行:
    //   Tfo = lookupTransform("base_footprint", "odom", Time(0))     = T(base_footprint <- odom)
    //   Tmf = (origin=(x, y, z), rot=AngleAxis(-yaw, Z))             = T(map <- base_footprint)
    //        其中 yaw = atan2(R(0,1), R(0,0))  (即 xzYawFromRot)
    //   Tmo = Tmf * Tfo                                             = T(map <- odom)
    //   broadcast(map -> odom), stamp = odom sample time
    //
    // z 以前**写死 -0.07**（legacy 里是给地面机器人保持贴地的常数）。实测这个常数
    // 和核心输出对不上：/lio_odom 的 z 是 -0.186（和 /world_cloud 的地板 -0.18 一致），
    // TF 却给 -0.07，差 11.6cm —— RViz/RosView 里机器人就浮在地面上方一截。
    // 改成用核心的真实 z：位姿话题、TF、点云三者对齐。
    if (!engine_.computeBaseFrames(/*blocking=*/false)) return;
    const auto mount = engine_.baseFootprintLidar();
    if (!mount.valid) return;
    geometry_msgs::TransformStamped tfo_msg;
    try {
        tfo_msg = tf_buffer_->lookupTransform("base_footprint", "odom", ros::Time(0));
    } catch (const tf2::TransformException& ex) {
        // 20ms 心跳下, TF 树不完整时原来会每秒刷 50 条 ERROR (控制台 I/O 在 ARM 上
        // 带 flush 很贵) -> 节流到 5s 一条
        ROS_ERROR_THROTTLE(5.0, "%s", ex.what());
        return;
    }
    if (tfo_msg.header.stamp.isZero() || tfo_msg.header.stamp <= last_map_odom_pub_) return;
    Eigen::Matrix3d R_pose;
    Eigen::Vector3d t_f;
    if (slam_mode_ == SlamMode::LOCALIZATION) {
        rosiwit_slam::PoseStamped aligned;
        const double t = tfo_msg.header.stamp.toSec();
        if (!engine_.getHighRatePose(t, aligned)) {
            // 刚注入初值时尚无 IMU 历史。只允许退到已发布的扫描时刻，
            // 并在下方同步回查 odom。无同刻样本时只能维持既有校正。
            if (last_pose_stamp_ <= 0. || last_pose_stamp_ > t ||
                ros::Time(last_pose_stamp_) <= last_map_odom_pub_ ||
                !engine_.getHighRatePose(last_pose_stamp_, aligned)) {
                if (have_map_odom_) broadcastMapOdom();
                return;
            }
        }
        // 2D 主定位只提供快照。改取该快照时刻的 odom，禁止异时合成。
        if (std::abs(aligned.time - t) > 1e-6) {
            if (!(aligned.time > 0.) || aligned.time > t ||
                ros::Time(aligned.time) <= last_map_odom_pub_) return;
            try {
                tfo_msg = tf_buffer_->lookupTransform("base_footprint", "odom", ros::Time(aligned.time));
            } catch (const tf2::TransformException&) {
                broadcastMapOdom();
                return;
            }
        }
        aligned = composeRightInv(aligned, mount);
        t_f = aligned.trans;
        R_pose = aligned.rot;
    } else {
        const Xz3dPose pose = currentPoseSnapshot();
        t_f = Eigen::Vector3d(pose.x, pose.y, pose.z);
        R_pose = pose.q.normalized().toRotationMatrix();
    }
    if (!t_f.allFinite() || !R_pose.allFinite() ||
        tfo_msg.header.stamp <= last_map_odom_pub_) return;

    // 用 Eigen 直接做刚体复合: T(a<-b) * T(b<-c) = T(a<-c), 与 tf2::Transform 的 A*B 同义。
    // 这样不必为一次乘法引入 tf2_geometry_msgs 依赖。
    // 注意这里必须用 xzYawFromRot(q)(= -标准航向) 再取负, 与旧实现成对出现 ——
    // 直接用 curr_pose_.yaw 会把符号弄反。
    const double yaw = xzYawFromRot(R_pose);
    const Eigen::Matrix3d R_f =
        Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    const Eigen::Quaterniond q_o(tfo_msg.transform.rotation.w, tfo_msg.transform.rotation.x,
                                 tfo_msg.transform.rotation.y, tfo_msg.transform.rotation.z);
    if (!q_o.coeffs().allFinite() || q_o.norm() < 1e-6) return;
    const Eigen::Matrix3d R_o = q_o.normalized().toRotationMatrix();
    const Eigen::Vector3d t_o(tfo_msg.transform.translation.x, tfo_msg.transform.translation.y,
                              tfo_msg.transform.translation.z);

    if (!t_o.allFinite()) return;
    const Eigen::Matrix3d R_mo = R_f * R_o;
    const Eigen::Vector3d t_mo = R_f * t_o + t_f;
    Eigen::Quaterniond q_mo(R_mo);
    q_mo.normalize();

    geometry_msgs::TransformStamped out;
    out.header.stamp = tfo_msg.header.stamp;
    out.header.frame_id = "map";
    out.child_frame_id = "odom";
    out.transform.translation.x = t_mo.x();
    out.transform.translation.y = t_mo.y();
    out.transform.translation.z = t_mo.z();
    out.transform.rotation.x = q_mo.x();
    out.transform.rotation.y = q_mo.y();
    out.transform.rotation.z = q_mo.z();
    out.transform.rotation.w = q_mo.w();
    last_map_odom_ = out;
    have_map_odom_ = true;
    last_map_odom_pub_ = out.header.stamp;
    last_tf_send_time_ = ros::Time::now();
    tf_broadcaster_->sendTransform(out);
}

void Ros1SlamInterface::broadcastMapOdom() {
    if (!use_tf_ || !tf_broadcaster_) return;
    const ros::Time now = ros::Time::now();
    if (!last_tf_send_time_.isZero() && (now - last_tf_send_time_).toSec() < 0.05) return;
    // 保持校正也沿用 odom 时间轴。odom 断流时不可伪造新的 TF 时间。
    ros::Time stamp;
    try {
        stamp = tf_buffer_->lookupTransform("base_footprint", "odom", ros::Time(0)).header.stamp;
    } catch (const tf2::TransformException&) {
        return;
    }
    if (stamp.isZero() || stamp <= last_map_odom_pub_) return;
    if (!have_map_odom_) {
        // 首次定位前 / 切图后没有有效校正：先发 identity，保证 TF 树完整。
        last_map_odom_ = geometry_msgs::TransformStamped();
        last_map_odom_.header.frame_id = "map";
        last_map_odom_.child_frame_id = "odom";
        last_map_odom_.transform.rotation.w = 1.0;
        have_map_odom_ = true;
    }
    auto held = last_map_odom_;
    held.header.stamp = stamp;
    tf_broadcaster_->sendTransform(held);
    last_map_odom_pub_ = stamp;
    last_tf_send_time_ = now;
}


} // namespace rosiwit_slam_ros1
