#pragma once
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <builtin_interfaces/msg/time.hpp>
#include <Eigen/Geometry>
#include <map>
#include <atomic>
#include <mutex>
#include "ros_interface/frame_utils.h"
#include "slam_core/i_slam_algorithm.h"
#include "slam_core/slam_types.h"
#include "io/robot_map_export.h"
#include "slam_core/pose_filter.h"
#include "slam_core/online_calibrator.h"
#include "slam_core/calibration_controller.h"
#include <std_msgs/msg/string.hpp>
#include "rosiwit_slam_ros2/srv/save_map.hpp"
#include "rosiwit_slam_ros2/srv/load_map.hpp"
#include "rosiwit_slam_ros2/srv/save_grid_map.hpp"
#include "rosiwit_slam_ros2/srv/save_robot_map.hpp"
#include "rosiwit_slam_ros2/srv/dump_map_data.hpp"
#include "rosiwit_slam_ros2/srv/set_slam_mode.hpp"

namespace rosiwit_slam {

using rosiwit_slam_ros2::RigidTransform;

class SlamBase;    // forward declare for tryPopAndProcess

class SlamNode : public rclcpp::Node {
public:
    explicit SlamNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~SlamNode() override;

private:
    struct NodeConfig {
        std::string imu_topic   = "imu";
        std::string lidar_topic = "velodyne_points";
        std::string image_topic = "";          // 空 = 不订阅图像 (LIVO 时填写)
        bool   enable_image_processing = false;  // true = 订阅 CompressedImage
        bool   disable_prefilter = false;        // LIVO 前端自己滤波时置 true
        /// 传感器订阅用 reliable QoS. 真机驱动多为 best_effort, 默认 false 保持兼容;
        /// 离线播包 (ros2 bag play 发布的是 reliable) 建议 true: best_effort 读端会静默
        /// 丢 ~1/3 点云帧 (实测 1814 帧只收到 1153).
        bool   sensor_reliable = false;
        // IMU 加速度单位换算（Livox 内置 IMU 为 g, 需 9.81）；
        // IMU 异常过滤的阈值按 m/s^2 解释，靠它统一量纲
        double acc_scale = 1.0;
        std::string lidar_frame = "lidar";
        std::string imu_frame   = "lidar";     // 核心 body frame (FAST-LIO2 估计 IMU body)
        std::string body_frame  = "base_link";
        std::string world_frame = "odom";
        std::string map_frame   = "map";
        std::string odom_frame  = "odom";
        // none | lio | wheel: who publishes odom->body (or none).
        std::string odom_tf_publisher = "lio";
        int    lidar_filter_num = 3;
        double lidar_min_range  = 0.5;
        double lidar_max_range  = 100.0;
        bool   self_filter_enabled = false;
        double self_x_min = -0.45, self_x_max = 0.75;
        double self_y_min = -0.55, self_y_max = 0.55;
        double self_z_min = 0.05, self_z_max = 1.40;
        float  scan_period_ms   = 100.0f;   // LiDAR 扫描周期 (毫秒), 用于点时间戳
        // LiDAR 帧时间相对 IMU 的偏移(s), 标定用. 正值 = 认为帧时间偏晚.
        // 标定方法: 取含转弯的片段, 扫描该值, 选建图墙面最薄者 (时延错 -> 运动补偿错 -> 墙变厚).
        double lidar_time_offset = 0.0;
        // IMU 异常值保护: 过坎/撞击时 Vanjee 内置 IMU 会出现 2~3g 尖峰甚至掉零,
        // 直接进 EKF 会把速度/位姿打飞, 随后前端 "NO Effective Points" 失锁.
        // 超限样本直接丢弃; SlamBase::onImu 会对 >30ms 的空洞做线性插值.
        bool   imu_filter_enabled = true;
        double imu_acc_min = 5.0;            // m/s^2, 低于此视为掉零/异常
        double imu_acc_max = 20.0;           // m/s^2, 高于此视为冲击尖峰
        double imu_gyro_max = 3.0;           // rad/s, 高于此视为陀螺异常
        // Vanjee 内置陀螺刻度校准: 实测积分 yaw 比轮式 odom 小约 3.4%,
        // 长距离多转弯会累积成几十度航向漂移. 1.0 = 不校准.
        double imu_gyro_scale = 1.0;
        bool   vision_enabled    = false;    // 视觉松耦合开关
        std::string vo_topic     = "visual_odometry";  // VO 库发布的里程计话题
        bool   use_wheel_odom    = false;    // 是否使用轮式 odom 数据参与计算
        // 建图时把轮式 odom 作为水平运动先验, 只用于 frontend 的更新门限/一致性检查,
        // 不影响 TF 输出. yaml: global.input.odom_gate
        bool   odom_gate = false;
        bool   odom_fuse = false;    // odom_mode=fuse: 融合 /odom 速度/yaw rate
        std::string odom_mode;       // 建图: none|gate|fuse (mapping.odom_mode)
        std::string loc_odom_mode;   // 定位: none|fuse (localization.odom_mode)
        std::string odom_topic   = "wheel_odom";  // 轮式里程计话题
        double output_rate_hz    = 100.0;    // 定位高频输出频率(Hz); <=0 关闭(用扫描帧)
        double output_filter_alpha = 0.5;    // 输出 alpha-beta 滤波 alpha
        double output_filter_beta  = 0.2;    // 输出 alpha-beta 滤波 beta
        double output_extrap_max_s = 0.3;    // 外推上限(s)
        double grid_map_resolution = 0.3;    // 最终地图分辨率(m), 来自 mapping.grid.resolution
        double realtime_grid_resolution = 0.3; // 实时 /map 分辨率(m), 来自 mapping.grid.realtime_resolution
        double map_publish_period = 0.2;     // /map 发布周期(s)
        bool   absolute_enabled  = false;    // 绝对约束(GNSS/UWB/反光标/二维码)开关
        std::string absolute_topic = "absolute_pose";  // geometry_msgs/PoseWithCovarianceStamped
        double datum_x = 0, datum_y = 0, datum_z = 0, datum_yaw_deg = 0;  // 绝对源系 -> 地图系
        bool online_calib_apply = false;
        double calib_min_confidence = 0.60;
        int calib_stable_windows = 3;
        int calib_rollback_windows = 3;
        double calib_max_time_offset = 0.05;
        double calib_max_yaw_offset = 0.15;
        double calib_max_step = 0.01;
    };

    void imuCB(const sensor_msgs::msg::Imu::SharedPtr msg);
    void lidarCB(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void imageCB(const sensor_msgs::msg::Image::SharedPtr msg);
    void compressedImageCB(const sensor_msgs::msg::CompressedImage::SharedPtr msg);
    void applySelfFilter(rosiwit_slam::CloudType& cloud);
    /// 这个 base_link 坐标在不在本机机身盒里 (自车过滤与写图用的光束表共用同一判据)。
    bool inSelfBox(const Eigen::Vector3d& q) const;
    void voCB(const nav_msgs::msg::Odometry::SharedPtr msg);   // 视觉里程计 (可选)
    void odomCB(const nav_msgs::msg::Odometry::SharedPtr msg); // 轮式里程计 (可选)
    void absoluteCB(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);  // 绝对约束 (可选)
    void timerCB();
    void mapTimerCB();
    void highRateCB();
    void onOutput(const SlamOutput& out);
    void publish(const SlamOutput& out);
    void publishOdomTf(const PoseStamped& pose, const builtin_interfaces::msg::Time& stamp,
                       const PoseStamped* raw_odom = nullptr,
                       const PoseStamped* map_T_odom = nullptr);
    void initialPoseCB(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
    builtin_interfaces::msg::Time toRosTime(double sec);

    /// 从 TF 取 base_link <- IMU / lidar, 供输入输出换算; 失败限频重试.
    bool ensureBaseFrames();
    /// 查一次 TF target <- source; 同 frame 返回单位变换.
    bool lookupMount(const std::string& target, const std::string& source,
                     RigidTransform& out, double timeout_sec);
    /// odom/VO child frame -> 核心 IMU body; 缓存静态外参.
    bool imuFromChild(const std::string& child_frame, RigidTransform& out);
    /// 把 TF 推导出的值写进 override YAML, 供核心 init 使用:
    ///   write_extrinsics    -> 雷达->IMU 外参写进 global.extrinsics (extrinsic_override.hpp)
    ///   has_sensor_height   -> 建图传感器离地高度 (TF base_footprint <- IMU 的 z) 写进
    ///                          mapping.frontend.planar.sensor_height (injectSensorHeight)
    /// 写出的文件会校验 (能解析、要注入的键在); 写不进去就不返回它, 核心读基底配置.
    std::string writeCoreOverride(const std::string& base_yaml, bool write_extrinsics,
                                  const RigidTransform& imu_lidar, const RigidTransform& base_lidar,
                                  bool has_sensor_height, double sensor_height);
    /// 换图/换模式后允许 /map 重新发布.
    void resetPublishState();

    void handleSaveMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::SaveMap::Request>, std::shared_ptr<rosiwit_slam_ros2::srv::SaveMap::Response>);
    void handleLoadMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::LoadMap::Request>, std::shared_ptr<rosiwit_slam_ros2::srv::LoadMap::Response>);
    void handleMergeMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::LoadMap::Request>, std::shared_ptr<rosiwit_slam_ros2::srv::LoadMap::Response>);
    void handleSaveGridMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::SaveGridMap::Request>, std::shared_ptr<rosiwit_slam_ros2::srv::SaveGridMap::Response>);
    /// 导出机器人 xzmap（接口层格式适配，见 io/robot_map_export.h）
    bool saveRobotXzMap(const std::string& path, const std::string& map_name,
                        double kf_step);
    void handleSaveRobotMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::SaveRobotMap::Request>, std::shared_ptr<rosiwit_slam_ros2::srv::SaveRobotMap::Response>);
    void handleDumpMapData(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::DumpMapData::Request>, std::shared_ptr<rosiwit_slam_ros2::srv::DumpMapData::Response>);
    void handleSetSlamMode(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::SetSlamMode::Request>, std::shared_ptr<rosiwit_slam_ros2::srv::SetSlamMode::Response>);

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr          m_imu_sub;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr  m_lidar_sub;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr        m_img_sub;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr m_img_compressed_sub;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr m_init_pose_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_vo_sub;   // 视觉里程计 (开关控制)
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odom_sub; // 轮式里程计 (开关控制)
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr m_absolute_sub;  // 绝对约束
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_pub, m_world_cloud_pub, m_global_map_pub, m_rgb_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr     m_path_pub;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr m_grid_map_pub;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr m_map_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_nav_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_calib_pub;
    std::mutex m_calib_mutex;
    OnlineTimeCalibrator m_time_calib;
    YawExtrinsicCalibrator m_yaw_calib;
    CalibrationController m_calib_controller;
    std::atomic<double> m_imu_time_offset{0.0};
    std::atomic<uint64_t> m_imu_outliers{0};   // 被 IMU 异常值保护丢弃的样本数
    double m_last_imu_yaw = 0.0;
    double m_last_imu_stamp = -1.0;
    bool m_have_imu_yaw = false;

    std::unique_ptr<ISlamAlgorithm> m_algo;
    ISlamAlgorithm* m_algo_raw = nullptr;
    rclcpp::TimerBase::SharedPtr m_process_timer, m_map_timer, m_output_timer, m_mount_timer;
    // 回调分组: 传感器收包与重处理解耦, 配合多线程执行器避免处理阻塞收包导致丢帧
    rclcpp::CallbackGroup::SharedPtr m_sensor_cb_group;
    rclcpp::CallbackGroup::SharedPtr m_map_cb_group;
    rclcpp::CallbackGroup::SharedPtr m_work_cb_group;
    rclcpp::CallbackGroup::SharedPtr m_output_cb_group;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> m_static_tf;
    std::shared_ptr<tf2_ros::Buffer> m_tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> m_tf_listener;
    mutable std::mutex m_mount_mu;
    rosiwit_slam_ros2::RigidTransform m_base_imu;    // T_base_link_imu
    rosiwit_slam_ros2::RigidTransform m_base_lidar;  // T_base_link_lidar (BBS 投影用)
    std::map<std::string, rosiwit_slam_ros2::RigidTransform> m_child_to_imu;
    bool m_mount_warned = false;
    rclcpp::Service<rosiwit_slam_ros2::srv::SaveMap>::SharedPtr       m_srv_save_map;
    rclcpp::Service<rosiwit_slam_ros2::srv::LoadMap>::SharedPtr       m_srv_load_map;
    rclcpp::Service<rosiwit_slam_ros2::srv::LoadMap>::SharedPtr       m_srv_merge_map;
    rclcpp::Service<rosiwit_slam_ros2::srv::SaveGridMap>::SharedPtr   m_srv_save_grid_map;
    rclcpp::Service<rosiwit_slam_ros2::srv::SaveRobotMap>::SharedPtr  m_srv_save_robot_map;
    rclcpp::Service<rosiwit_slam_ros2::srv::DumpMapData>::SharedPtr   m_srv_dump_map_data;
    rclcpp::Service<rosiwit_slam_ros2::srv::SetSlamMode>::SharedPtr   m_srv_set_slam_mode;
    NodeConfig m_cfg;
    std::mutex m_out_mutex;
    // wheel odom 输入的 odom->base 位姿, 用于计算 map->odom (REP-105 wheel 模式)
    PoseStamped m_wheel_odom;
    bool m_wheel_odom_valid = false;
    double m_wheel_odom_sec = -1.0;
    mutable std::mutex m_wheel_odom_mutex;
    SlamOutput m_latest;
    // 导出 xzmap 用的轨迹（接口层只读记录，不参与核心）
    mutable std::mutex m_track_mu;
    std::vector<rosiwit_slam::io::RobotKfSample> m_pose_track;
    std::string m_config_path;   // 实际使用的配置 (可能含外参 override), 供数据 dump
    bool m_have_output = false;
    nav_msgs::msg::Path m_path;
    bool m_grid_map_published = false;
    uint64_t m_last_map_revision = 0;
    uint64_t m_last_cloud_map_revision = 0;

    // odom.twist 必须是 child(base) 系速度, 且角速度要由姿态差分得到.
    // 之前只填了 world 系 linear, angular 一直为 0, 导致 DWA/MPPI 的动态窗口
    // 以为机器人没在转, 只能给最小加速度, 机器人长期 0.02m/s 爬行.
    bool m_last_odom_twist_valid = false;
    double m_last_odom_twist_sec = 0.0;
    Eigen::Quaterniond m_last_odom_twist_q = Eigen::Quaterniond::Identity();

    // EMA 平滑滤波（抑制 LIO 抖动，避免 costmap 中机器人中心跳进 lethal）
    PoseStamped m_smoothed_pose;
    bool m_has_smoothed = false;
    double m_ema_alpha = 0.3;

    // L12: 高频输出滤波 (alpha-beta / 常速), 替代 EMA 用于高频流
    PoseOutputFilter m_out_filter;
    Eigen::Matrix<double, 6, 6> m_pose_cov = Eigen::Matrix<double, 6, 6>::Identity();  // [rot,trans]
    bool m_has_cov = false;
    mutable std::mutex m_cov_mutex;
};

} // namespace rosiwit_slam
