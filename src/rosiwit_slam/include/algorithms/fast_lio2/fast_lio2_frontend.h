#pragma once
#include <memory>
#include <deque>
#include <mutex>
#include "slam_core/i_frontend.h"
#include "commons.h"
#include "map_builder.h"
#include "ieskf.h"
#include "slope_detector.h"

namespace rosiwit_slam {

class FastLio2Frontend : public IFrontend {
public:
    bool init(const std::string& config_path) override;
    void onImu(const IMUSample& s) override;
    void onLidar(const LidarFrame& f) override;
    void onWheelOdom(const PoseStamped& odom) override;
    bool getOdometry(PoseStamped& out) override;
    bool getClouds(CloudType::Ptr& body, CloudType::Ptr& world) override;
    bool getKeyFrame(KeyFrame& out) override;
    bool getGlobalMap(PointVec& out) override;
    bool isMapping() const;

private:
    std::shared_ptr<IESKF>      m_kf;
    std::shared_ptr<MapBuilder> m_builder;
    Config                      m_config;
    bool m_inited = false;
    bool m_first_after_mapping = false;

    std::vector<IMUSample, Eigen::aligned_allocator<IMUSample>> m_imu_buffer;
    // [修复] onImu 在 ROS sensor 回调线程, onLidar 在 work 线程: 两个线程同时
    // push_back/erase 同一个 vector 会造成数据竞争 (丢样本/堆损坏/同包两次结果分叉).
    std::mutex m_imu_mu;
    std::mutex m_odom_mu;
    std::vector<PoseStamped, Eigen::aligned_allocator<PoseStamped>> m_odom_buffer;   // 轮式 odom (后端轮速因子用: 关键帧时刻插值出 wheel_pose)
    bool m_z_lock_valid = false;
    double m_z_lock = 0.0;   // pose 模式下固定的 IMU body 高度
    // 平地 z 保持 + 坡度解锁
    bool m_z_hold_init = false;
    bool m_was_slope = false;
    bool m_flat_ground_valid = false;
    V3D m_flat_z_axis = V3D::UnitZ();
    V3D m_flat_ground_normal = V3D::UnitZ();
    // (地面跟随的旧实现在这里: "天底夹角 60~84°"选点 + 锚定平面 + 门控, 2026-12-07 删除.
    //  地面量测现在在 LidarProcessor::applyGround, 选点在 GroundEstimator.)
    CloudType::Ptr m_current_cloud;
    bool m_skip_output = false;   // 本帧因 IMU 空洞被跳过, 不产出 odom/keyframe
    double m_last_lidar_time = 0.0;
    PoseStamped m_last_kf_pose;
    bool m_has_last_kf = false;
    size_t m_frame_counter = 0;
    double m_keyframe_trans_thresh = 1.0;
    double m_keyframe_rot_thresh = 0.17;
};

} // namespace rosiwit_slam
