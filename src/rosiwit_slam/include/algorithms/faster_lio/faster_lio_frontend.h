// include/algorithms/faster_lio/faster_lio_frontend.h
//
// FASTER-LIO 前端适配层 (Phase 1, ROS-free)。
//
// 上游 `third_party/faster_lio` 的 `LaserMapping` 只收 IMU/点云并同步
// `processOnce()`; 本适配层把它接到仓库的 `IFrontend` 契约:
//   - getClouds(body)/KeyFrame.cloud 统一为 **IMU body** (上游 body 是雷达系,
//     这里按 global.extrinsics 的 r_il/t_il 转一次);
//   - getOdometry 时间用扫描 end_time, 不用 now();
//   - 关键帧阈值与 fast_lio2 一致 (平移 1.0 m / 旋转 0.17 rad)。
//
// 世界系重力对齐 (Phase 2, 适配层):
//   上游 `IMUProcess::IMUInit` 只把重力写进 body 系, 初始 rot 仍是单位阵,
//   即 world = 首帧 IMU 机体系。这里在首个真正送进核心的帧上, 用该帧 IMU 窗
//   (time <= end_time, 不含前瞻样本) 的均值 acc 冻结常量
//   R_align = Quaterniond::FromTwoVectors((-mean_acc).normalized(), (0,0,-1)),
//   对 world 相关输出统一左乘: getOdometry 的 rot/trans/vel、getClouds 的 world、
//   getKeyFrame().pose、getGlobalMap。body / KeyFrame.cloud 仍是 IMU body。
//   不改 `third_party/faster_lio` 数学; `gravity_align: false` 时 R_align = I。
//
// 配置单一来源:
//   global.extrinsics.*                    -> r_il / t_il / extrinsic_est_en (权威)
//   global.input.acc_scale / gyro_scale    -> IMU 尺度 (权威)
//   mapping.frontend.{acc,gyro}_noise、*_bias_random_walk -> 核心噪声
//   mapping.frontend.gravity_align         -> 世界系重力对齐 (与 fast_lio2/point_lio
//                                            共用同一个键; mapping.faster_lio 不放该键)
//   mapping.faster_lio.*                   -> 上游特有调参 (ivox/filter/iteration/…)
//                                            这里不重复 extrinsic_T/R; 若出现, global 优先并告警。
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "slam_core/i_frontend.h"

namespace faster_lio {
class LaserMapping;
}  // namespace faster_lio

namespace rosiwit_slam {

/// FASTER-LIO 前端解析后的配置 (默认值与 default.yaml 的出厂值一致)。
struct FasterLioConfig {
    // ---- 安装外参 / IMU 尺度 (global.extrinsics / global.input) ----
    M3D r_il = M3D::Identity();   // imu <- lidar
    V3D t_il = V3D::Zero();
    bool extrinsic_est_en = false;   // global.extrinsics.estimate_imu_lidar_extrinsic
    double acc_scale = 1.0;
    double gyro_scale = 1.0;

    // ---- 噪声 (mapping.frontend, 与 fast_lio2 共用) ----
    double acc_noise = 0.05;
    double gyro_noise = 0.05;
    double acc_bias_random_walk = 0.001;
    double gyro_bias_random_walk = 0.001;

    // ---- 世界系重力对齐 (mapping.frontend, 与 fast_lio2/point_lio 共用) ----
    // true: world = 重力对齐系 (z 朝上); false: 保持首帧 IMU 机体系。
    bool gravity_align = true;

    // ---- 上游特有调参 (mapping.faster_lio) ----
    double ivox_grid_resolution = 0.5;
    int ivox_nearby_type = 18;
    double filter_size_surf = 0.5;
    double filter_size_map = 0.5;
    int max_iteration = 4;
    double esti_plane_threshold = 0.1;
    double det_range = 300.0;
    int cube_side_length = 200;

    // ---- 关键帧阈值 (mapping.faster_lio, 与 fast_lio2 默认一致) ----
    double keyframe_trans_thresh = 1.0;   // m
    double keyframe_rot_thresh = 0.17;    // rad
};

/// 解析配置并做权威来源合并 (外参重复时 global 优先 + 告警)。
/// 只读文件, 不初始化核心; 便于单测。
bool parseFasterLioConfig(const std::string& config_path, FasterLioConfig& out);

class FasterLioFrontend : public IFrontend {
public:
    FasterLioFrontend();
    ~FasterLioFrontend() override;

    bool init(const std::string& config_path) override;
    void onImu(const IMUSample& s) override;
    void onLidar(const LidarFrame& f) override;
    void onWheelOdom(const PoseStamped& odom) override;
    bool getOdometry(PoseStamped& out) override;
    bool getClouds(CloudType::Ptr& body, CloudType::Ptr& world) override;
    bool getKeyFrame(KeyFrame& out) override;
    bool getGlobalMap(PointVec& out) override;

private:
    std::unique_ptr<faster_lio::LaserMapping> m_core;
    FasterLioConfig m_config;
    bool m_inited = false;

    // 核心 processOnce 与取值必须串行 (LaserMapping 的 EKF/点云状态非线程安全);
    // IMU 只在适配层缓冲, onImu 不占这把锁。
    std::mutex m_process_mu;
    std::mutex m_imu_mu;
    // IMUSample / PoseStamped 含定长 Eigen 成员: 必须用 aligned_allocator。
    std::vector<IMUSample, Eigen::aligned_allocator<IMUSample>> m_imu_buffer;
    std::mutex m_odom_mu;
    std::vector<PoseStamped, Eigen::aligned_allocator<PoseStamped>> m_odom_buffer;

    PoseStamped m_last_kf_pose;
    double m_last_kf_time = -1.0;
    bool m_has_last_kf = false;
    bool m_frame_ok = false;   // 本帧是否被核心同步消费 (否则 getX 返回 false, 不输出陈旧位姿)
    size_t m_frame_counter = 0;

    // 世界系重力对齐 (常量, 首帧冻结; 见文件头)。读写都在 m_process_mu 下。
    M3D m_r_align = M3D::Identity();
    bool m_align_frozen = false;
    // 冻结前已推进核心、但还没被任何一帧消费的 IMU 样本的累加 (仅用来让
    // R_align 的样本集与核心 `IMUProcess::IMUInit` 看到的 meas.imu_ 完全一致:
    // 没有被覆盖的帧会把这些样本留在核心缓冲里, 由首个被覆盖帧一并初始化)。
    V3D m_init_acc_sum = V3D::Zero();
    size_t m_init_acc_n = 0;

    // 调用方持 m_process_mu。首个被覆盖帧入队前调用一次, 冻结 m_r_align。
    void freezeAlign(const std::vector<IMUSample, Eigen::aligned_allocator<IMUSample>>& window, size_t n_cover);
    // 对 world 系输出左乘 m_r_align (body 系不要调)。
    void applyAlign(PoseStamped& p) const;
    void applyAlign(CloudType& cloud) const;
    void applyAlign(PointVec& points) const;
};

}  // namespace rosiwit_slam
