// src/ros_interface/slam_node.cpp
#include "ros_interface/slam_node.h"
#include "ros_interface/core_override_check.hpp"
#include "ros_interface/extrinsic_override.hpp"
#include "slam_core/slam_factory.h"
#include "slam_core/slam_base.h"
#include "slam_core/slam_pipeline.h"
#include <pcl_conversions/pcl_conversions.h>
#include <yaml-cpp/yaml.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <tf2/time.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <functional>
#include <cmath>
#include <thread>
#include "ros_interface/ros_utils.h"
#include "io/robot_map_export.h"

using namespace std::chrono_literals;
using namespace std::placeholders;

namespace rosiwit_slam {

using rosiwit_slam_ros2::composeRight;
using rosiwit_slam_ros2::coreOverrideIsUsable;
using rosiwit_slam_ros2::composeRightInv;
using rosiwit_slam_ros2::transformCloud;
using rosiwit_slam_ros2::transformCovariance;
using rosiwit_slam_ros2::ExtrinsicInjection;
using rosiwit_slam_ros2::injectSensorHeight;
using rosiwit_slam_ros2::makeExtrinsicOverrideYaml;
using rosiwit_slam_ros2::usableSensorHeight;

SlamNode::~SlamNode() {
    m_process_timer.reset();
    m_map_timer.reset();
    m_mount_timer.reset();
}

bool SlamNode::lookupMount(const std::string& target, const std::string& source,
                           RigidTransform& out, double timeout_sec) {
    if (source.empty() || target.empty() || target == source) {
        out.set(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
        return true;
    }
    if (!m_tf_buffer) return false;
    // 有界等待用 steady_clock, 不能依赖 tf2 的 timeout:
    // use_sim_time=true 而 /clock 还没起来时时钟不走, 3 s 超时会变成永远等待,
    // 节点就卡死在构造函数里 (实测现象: 只有 /tf /rosout, 其他话题都没建).
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(timeout_sec));
    while (true) {
        try {
            const auto tf = m_tf_buffer->lookupTransform(
                target, source, tf2::TimePointZero, tf2::durationFromSec(0.0));
            const auto& q_msg = tf.transform.rotation;
            Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
            q.normalize();
            const auto& t_msg = tf.transform.translation;
            out.set(q.toRotationMatrix(), Eigen::Vector3d(t_msg.x, t_msg.y, t_msg.z));
            return true;
        } catch (const tf2::TransformException&) {
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
}

bool SlamNode::ensureBaseFrames() {
    // 可能由 mount timer (work 组) 与 /initialpose (sensor 组) 并发调用.
    std::lock_guard<std::mutex> mount_lk(m_mount_mu);
    if (m_base_imu.valid) return true;
    if (lookupMount(m_cfg.body_frame, m_cfg.imu_frame, m_base_imu, 0.05)) {
        if (!lookupMount(m_cfg.body_frame, m_cfg.lidar_frame, m_base_lidar, 0.05)) {
            if (m_cfg.lidar_frame == m_cfg.imu_frame) m_base_lidar = m_base_imu;
        }
        const Eigen::Vector3d rpy = m_base_imu.R.eulerAngles(2, 1, 0);
        RCLCPP_INFO(get_logger(),
                    "ROS frame: T_%s_%s from TF rpy(deg)=[%.2f %.2f %.2f] xyz=[%.3f %.3f %.3f]",
                    m_cfg.body_frame.c_str(), m_cfg.imu_frame.c_str(),
                    rpy.z() * 180.0 / M_PI, rpy.y() * 180.0 / M_PI,
                    rpy.x() * 180.0 / M_PI, m_base_imu.t.x(), m_base_imu.t.y(),
                    m_base_imu.t.z());
        if (m_mount_timer) m_mount_timer->cancel();
        return true;
    }
    if (!m_mount_warned) {
        RCLCPP_WARN(get_logger(),
                    "ROS frame: TF '%s' <- '%s' unavailable; output stays in core frame",
                    m_cfg.body_frame.c_str(), m_cfg.imu_frame.c_str());
        m_mount_warned = true;
    }
    return false;
}

bool SlamNode::imuFromChild(const std::string& child_frame, RigidTransform& out) {
    if (child_frame.empty() || child_frame == m_cfg.imu_frame) {
        out.set(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
        return true;
    }
    if (child_frame == m_cfg.body_frame) {
        std::lock_guard<std::mutex> lk(m_mount_mu);
        if (!m_base_imu.valid) return false;
        out = m_base_imu;
        return true;
    }
    {
        std::lock_guard<std::mutex> lk(m_mount_mu);
        auto it = m_child_to_imu.find(child_frame);
        if (it != m_child_to_imu.end()) {
            out = it->second;
            return true;
        }
    }
    if (!lookupMount(child_frame, m_cfg.imu_frame, out, 0.1)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "TF imu <- %s unavailable; drop measurement",
                             child_frame.c_str());
        return false;
    }
    std::lock_guard<std::mutex> lk(m_mount_mu);
    m_child_to_imu[child_frame] = out;
    return true;
}

std::string SlamNode::writeCoreOverride(const std::string& base_yaml, bool write_extrinsics,
                                        const RigidTransform& imu_lidar, const RigidTransform& base_lidar,
                                        bool has_sensor_height, double sensor_height) {
    if (base_yaml.empty()) return base_yaml;
    const std::string out_path = "/tmp/rosiwit_slam_ros2_core_extrinsic.yaml";
    // 读不进来就是空基底: 照旧只写注入的键 (与改动前一致)
    std::ifstream in(base_yaml);
    std::ostringstream base;
    base << in.rdbuf();
    // 2026-12-09: 外参只写在 global.extrinsics (与 ROS1 一致); 基底里旧位置的外参键
    // (根节点 r_il/t_il/esti_il/bbs_mount_r、mapping.frontend 下同名键) 由 makeExtrinsicOverrideYaml 删掉。
    // 2026-12-10: 建图传感器离地高度写 mapping.frontend.planar.sensor_height (不再写根节点 init_z)。
    // 文本的删/插规则与单测见 extrinsic_override.hpp。
    std::string text = base.str();
    std::string without_height = text;     // 高度写不进去时退回的版本 (只含外参注入)
    if (write_extrinsics) {
        ExtrinsicInjection inj;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                inj.imu_lidar_rot[r * 3 + c] = imu_lidar.R(r, c);
                inj.base_lidar_rot[r * 3 + c] = base_lidar.R(r, c);
            }
        }
        inj.imu_lidar_trans[0] = imu_lidar.t.x();
        inj.imu_lidar_trans[1] = imu_lidar.t.y();
        inj.imu_lidar_trans[2] = imu_lidar.t.z();
        inj.has_base_lidar_rot = base_lidar.valid;
        without_height = makeExtrinsicOverrideYaml(text, inj);
        text = without_height;
    }
    if (has_sensor_height) text = injectSensorHeight(text, sensor_height);
    {
        std::ofstream out(out_path, std::ios::trunc);
        if (!out.good()) return base_yaml;
        out << text;
    }
    std::string why;
    std::string why2;
    if (coreOverrideIsUsable(out_path, write_extrinsics, has_sensor_height ? &sensor_height : nullptr, &why))
        return out_path;
    if (has_sensor_height && write_extrinsics) {
        // 高度没写进去: 退回只含外参的版本, 核心用 yaml 里的 sensor_height
        {
            std::ofstream retry(out_path, std::ios::trunc);
            retry << without_height;
        }
        if (coreOverrideIsUsable(out_path, true, nullptr, &why2)) {
            RCLCPP_ERROR(get_logger(),
                         "sensor_height was not injected into the core config (%s); core uses "
                         "mapping.frontend.planar.sensor_height from the yaml", why.c_str());
            return out_path;
        }
    }
    // 高度、外参两次校验的原因都打出来 (why2 = 退回只含外参的版本时的原因; 没走那条路就是空的)
    RCLCPP_ERROR(get_logger(), "core override rejected (%s%s%s); core reads the base config",
                 why.c_str(), why2.empty() ? "" : "; extrinsics-only retry: ", why2.c_str());
    return base_yaml;
}

void SlamNode::resetPublishState() {
    std::lock_guard<std::mutex> lock(m_out_mutex);
    m_have_output = false;
    m_path.poses.clear();
    m_grid_map_published = false;
    m_last_map_revision = 0;
    m_last_cloud_map_revision = 0;
    m_has_smoothed = false;
    m_has_cov = false;
}

SlamNode::SlamNode(const rclcpp::NodeOptions& options) : rclcpp::Node("rosiwit_slam", options) {
    // 顶层算法由 SlamFactory 注册表决定; 目前只有一个实现, 不再用 ROS 参数选择.
    const auto algo_names = SlamFactory::listNames();
    const std::string algo_name = algo_names.empty() ? std::string() : algo_names.front();
    if (algo_name.empty()) {
        RCLCPP_FATAL(get_logger(), "SlamFactory has no registered algorithm");
        throw std::runtime_error("no slam algorithm");
    }

    std::string config_path;
    this->declare_parameter<std::string>("config_file", "");
    this->declare_parameter<std::string>("config_path", "");
    // 话题/QoS 可用 ROS 参数覆盖: 离线播包不必改配置文件 (见 slam.launch.py)
    this->declare_parameter<std::string>("image_topic", "");   // 空 = 用配置
    this->declare_parameter<std::string>("lidar_topic", "");   // 空 = 用配置
    this->declare_parameter<std::string>("imu_topic", "");     // 空 = 用配置
    this->declare_parameter<int>("qos_reliable", -1);          // -1 = 用配置; 0/1 = 强制
    this->get_parameter("config_file", config_path);
    if (config_path.empty()) this->get_parameter("config_path", config_path);

    m_algo = SlamFactory::create(algo_name);
    if (!m_algo) { RCLCPP_FATAL(this->get_logger(), "Unknown algo: %s", algo_name.c_str()); throw std::runtime_error("unknown algo"); }
    m_algo_raw = m_algo.get();
    RCLCPP_INFO(this->get_logger(), "init: algo=%s config=%s use_sim_time=%s",
                algo_name.c_str(), config_path.c_str(),
                this->get_parameter("use_sim_time").as_bool() ? "true" : "false");
    if (!config_path.empty()) {
        YAML::Node cfg = YAML::LoadFile(config_path);
        if (cfg) {
            const YAML::Node glob = cfg["global"];
            const YAML::Node gin = (glob && glob["input"]) ? glob["input"] : YAML::Node();
            const YAML::Node gf = (glob && glob["frames"]) ? glob["frames"] : YAML::Node();
            const YAML::Node grid = (cfg["mapping"] && cfg["mapping"]["grid"])
                                        ? cfg["mapping"]["grid"] : YAML::Node();
            auto gi = [&](const char* key) -> YAML::Node {
                if (gin && gin[key]) return gin[key];
                return cfg[key];
            };
            auto gf_node = [&](const char* key) -> YAML::Node {
                if (gf && gf[key]) return gf[key];
                return cfg[key];
            };
            m_cfg.imu_topic        = gi("imu_topic").as<std::string>(m_cfg.imu_topic);
            m_cfg.lidar_topic      = gi("lidar_topic").as<std::string>(m_cfg.lidar_topic);
            m_cfg.image_topic      = gi("image_topic").as<std::string>(m_cfg.image_topic);
            m_cfg.enable_image_processing = gi("enable_image_processing").as<bool>(m_cfg.enable_image_processing);
            m_cfg.disable_prefilter = gi("disable_prefilter").as<bool>(m_cfg.disable_prefilter);
            m_cfg.sensor_reliable = gi("qos_reliable").as<bool>(m_cfg.sensor_reliable);
            // 前端选择只写在 global.modules.frontend 一处: LIVO 前端自己按 fast_livo2 参数
            // 滤波/抽稀, 接口层就不能再预滤波, 否则逐点时间(curvature)会丢.
            {
                const YAML::Node mods = (glob && glob["modules"]) ? glob["modules"] : YAML::Node();
                const std::string fe = (mods && mods["frontend"])
                    ? mods["frontend"].as<std::string>("") : std::string();
                if (fe == "fast_livo2_frontend") {
                    if (!m_cfg.disable_prefilter) {
                        RCLCPP_INFO(get_logger(),
                                    "frontend=%s -> disable interface prefilter (frontend filters itself)",
                                    fe.c_str());
                    }
                    m_cfg.disable_prefilter = true;
                }
            }
            m_cfg.lidar_frame      = gf_node("lidar_frame").as<std::string>(m_cfg.lidar_frame);
            m_cfg.imu_frame        = gf_node("imu_frame").as<std::string>(m_cfg.imu_frame);
            m_cfg.body_frame       = gf_node("body_frame").as<std::string>(m_cfg.body_frame);
            m_cfg.world_frame      = gf_node("world_frame").as<std::string>(m_cfg.world_frame);
            m_cfg.map_frame        = gf_node("map_frame").as<std::string>(m_cfg.map_frame);
            m_cfg.odom_frame       = gf_node("odom_frame").as<std::string>(m_cfg.odom_frame);
            const YAML::Node gtf = (glob && glob["tf"]) ? glob["tf"] : YAML::Node();
            if (gtf && gtf["odom_publisher"]) {
                m_cfg.odom_tf_publisher =
                    gtf["odom_publisher"].as<std::string>(m_cfg.odom_tf_publisher);
            } else if (cfg["ros2"] && cfg["ros2"]["odom_tf_publisher"]) {
                m_cfg.odom_tf_publisher = cfg["ros2"]["odom_tf_publisher"]
                                              .as<std::string>(m_cfg.odom_tf_publisher);
                RCLCPP_WARN(get_logger(),
                            "config: ros2.odom_tf_publisher is deprecated; "
                            "use global.tf.odom_publisher");
            } else if (cfg["odom_tf_publisher"]) {
                m_cfg.odom_tf_publisher =
                    cfg["odom_tf_publisher"].as<std::string>(m_cfg.odom_tf_publisher);
                RCLCPP_WARN(get_logger(),
                            "config: top-level odom_tf_publisher is deprecated; "
                            "use global.tf.odom_publisher");
            } else if (cfg["odom_mode"]) {
                const std::string old = cfg["odom_mode"].as<std::string>("unified");
                m_cfg.odom_tf_publisher = (old == "wheel") ? "wheel" : "lio";
            }
            m_cfg.lidar_filter_num = gi("lidar_filter_num").as<int>(m_cfg.lidar_filter_num);
            m_cfg.lidar_min_range  = gi("lidar_min_range").as<double>(m_cfg.lidar_min_range);
            m_cfg.lidar_max_range  = gi("lidar_max_range").as<double>(m_cfg.lidar_max_range);
            const YAML::Node frontend =
                (cfg["mapping"] && cfg["mapping"]["frontend"])
                    ? cfg["mapping"]["frontend"] : YAML::Node();
            const YAML::Node sf =
                (frontend && frontend["self_filter"])
                    ? frontend["self_filter"] : YAML::Node();
            if (sf) {
                m_cfg.self_filter_enabled = sf["enabled"].as<bool>(m_cfg.self_filter_enabled);
                m_cfg.self_x_min = sf["x_min"].as<double>(m_cfg.self_x_min);
                m_cfg.self_x_max = sf["x_max"].as<double>(m_cfg.self_x_max);
                m_cfg.self_y_min = sf["y_min"].as<double>(m_cfg.self_y_min);
                m_cfg.self_y_max = sf["y_max"].as<double>(m_cfg.self_y_max);
                m_cfg.self_z_min = sf["z_min"].as<double>(m_cfg.self_z_min);
                m_cfg.self_z_max = sf["z_max"].as<double>(m_cfg.self_z_max);
            }
            m_cfg.scan_period_ms   = gi("scan_period_ms").as<float>(m_cfg.scan_period_ms);
            m_cfg.lidar_time_offset =
                gi("lidar_time_offset").as<double>(m_cfg.lidar_time_offset);
            RosUtils::s_use_point_timestamp =
                gi("use_point_timestamp").as<bool>(RosUtils::s_use_point_timestamp);
            m_cfg.odom_gate = gi("odom_gate").as<bool>(m_cfg.odom_gate);
            {
                // 建图链路: mapping.odom_mode；定位链路: localization.odom_mode。
                const YAML::Node mapn = cfg["mapping"];
                std::string om;
                if (mapn && mapn["odom_mode"]) om = mapn["odom_mode"].as<std::string>();
                else om = gi("odom_mode").as<std::string>("");
                m_cfg.odom_mode =
                    (om == "gate" || om == "fuse" || om == "factor") ? om : std::string("none");
                m_cfg.odom_gate = (om == "gate");
                m_cfg.odom_fuse = (om == "fuse");

                const YAML::Node locn = cfg["localization"];
                m_cfg.loc_odom_mode =
                    (locn && locn["odom_mode"]) ? locn["odom_mode"].as<std::string>() : "none";
                if (m_cfg.loc_odom_mode != "fuse") m_cfg.loc_odom_mode = "none";
            }
            m_cfg.imu_filter_enabled =
                gi("imu_filter_enabled").as<bool>(m_cfg.imu_filter_enabled);
            m_cfg.acc_scale = gi("acc_scale").as<double>(m_cfg.acc_scale);
            m_cfg.imu_acc_min = gi("imu_acc_min").as<double>(m_cfg.imu_acc_min);
            m_cfg.imu_acc_max = gi("imu_acc_max").as<double>(m_cfg.imu_acc_max);
            m_cfg.imu_gyro_max = gi("imu_gyro_max").as<double>(m_cfg.imu_gyro_max);
            m_cfg.imu_gyro_scale = gi("imu_gyro_scale").as<double>(m_cfg.imu_gyro_scale);
            if (gin && gin["use_odom"]) {
                m_cfg.use_wheel_odom = gin["use_odom"].as<bool>(m_cfg.use_wheel_odom);
            } else if (cfg["use_wheel_odom"]) {
                m_cfg.use_wheel_odom = cfg["use_wheel_odom"].as<bool>(m_cfg.use_wheel_odom);
            } else if (cfg["enable_odom"]) {
                m_cfg.use_wheel_odom = cfg["enable_odom"].as<bool>(m_cfg.use_wheel_odom);
            }
            m_cfg.odom_topic       = gi("odom_topic").as<std::string>(m_cfg.odom_topic);
            const YAML::Node loc = cfg["localization"];
            const YAML::Node out = (loc && loc["output"]) ? loc["output"] : cfg;
            const YAML::Node abs = (loc && loc["absolute"]) ? loc["absolute"] : cfg;
            m_cfg.output_rate_hz   = out["rate_hz"].as<double>(m_cfg.output_rate_hz);
            m_cfg.output_filter_alpha = out["filter_alpha"].as<double>(m_cfg.output_filter_alpha);
            m_cfg.output_filter_beta  = out["filter_beta"].as<double>(m_cfg.output_filter_beta);
            m_cfg.output_extrap_max_s = out["extrap_max_s"].as<double>(m_cfg.output_extrap_max_s);
            m_cfg.grid_map_resolution = grid["resolution"].as<double>(m_cfg.grid_map_resolution);
            m_cfg.realtime_grid_resolution =
                grid["realtime_resolution"].as<double>(m_cfg.realtime_grid_resolution);
            const YAML::Node gpub =
                (glob && glob["publish"]) ? glob["publish"] : YAML::Node();
            if (gpub && gpub["map_period"]) {
                m_cfg.map_publish_period =
                    gpub["map_period"].as<double>(m_cfg.map_publish_period);
            } else if (cfg["ros2"] && cfg["ros2"]["map_publish_period"]) {
                m_cfg.map_publish_period = cfg["ros2"]["map_publish_period"]
                                               .as<double>(m_cfg.map_publish_period);
                RCLCPP_WARN(get_logger(),
                            "config: ros2.map_publish_period is deprecated; "
                            "use global.publish.map_period");
            } else {
                m_cfg.map_publish_period =
                    cfg["map_publish_period"].as<double>(m_cfg.map_publish_period);
            }
            m_cfg.absolute_enabled = abs["enabled"].as<bool>(m_cfg.absolute_enabled);
            m_cfg.absolute_topic   = abs["topic"].as<std::string>(m_cfg.absolute_topic);
            m_cfg.datum_x = abs["datum_x"].as<double>(m_cfg.datum_x);
            m_cfg.datum_y = abs["datum_y"].as<double>(m_cfg.datum_y);
            m_cfg.datum_z = abs["datum_z"].as<double>(m_cfg.datum_z);
            m_cfg.datum_yaw_deg = abs["datum_yaw_deg"].as<double>(m_cfg.datum_yaw_deg);
            const YAML::Node cal = cfg["calibration"] ? cfg["calibration"] : YAML::Node();
            m_cfg.online_calib_apply = cal["apply"].as<bool>(m_cfg.online_calib_apply);
            m_cfg.calib_min_confidence = cal["min_confidence"].as<double>(m_cfg.calib_min_confidence);
            m_cfg.calib_stable_windows = cal["stable_windows"].as<int>(m_cfg.calib_stable_windows);
            m_cfg.calib_rollback_windows = cal["rollback_windows"].as<int>(m_cfg.calib_rollback_windows);
            m_cfg.calib_max_time_offset = cal["max_time_offset"].as<double>(m_cfg.calib_max_time_offset);
            m_cfg.calib_max_yaw_offset = cal["max_yaw_offset"].as<double>(m_cfg.calib_max_yaw_offset);
            m_cfg.calib_max_step = cal["max_step"].as<double>(m_cfg.calib_max_step);
            if (cfg["vision"]) {
                m_cfg.vision_enabled = cfg["vision"]["enabled"].as<bool>(m_cfg.vision_enabled);
                m_cfg.vo_topic       = cfg["vision"]["vo_topic"].as<std::string>(m_cfg.vo_topic);
            }
            if (out["smoothing_alpha"])
                m_ema_alpha = out["smoothing_alpha"].as<double>();
        }
    }
    // ROS 参数覆盖 (离线播包不必改配置文件): image_topic 空=用配置; qos_reliable<0=用配置
    {
        const auto p_img = this->get_parameter_or<std::string>("image_topic", std::string());
        if (!p_img.empty()) {
            m_cfg.image_topic = p_img;
            RCLCPP_INFO(get_logger(), "image_topic overridden by parameter: %s", p_img.c_str());
        }
        const auto p_lidar = this->get_parameter_or<std::string>("lidar_topic", std::string());
        if (!p_lidar.empty()) {
            m_cfg.lidar_topic = p_lidar;
            RCLCPP_INFO(get_logger(), "lidar_topic overridden by parameter: %s", p_lidar.c_str());
        }
        const auto p_imu = this->get_parameter_or<std::string>("imu_topic", std::string());
        if (!p_imu.empty()) {
            m_cfg.imu_topic = p_imu;
            RCLCPP_INFO(get_logger(), "imu_topic overridden by parameter: %s", p_imu.c_str());
        }
        const int p_qos = this->get_parameter_or<int>("qos_reliable", -1);
        if (p_qos >= 0) {
            m_cfg.sensor_reliable = (p_qos != 0);
            RCLCPP_INFO(get_logger(), "qos_reliable overridden by parameter: %d", p_qos);
        }
    }
    // 行业标准: 核心估计 IMU body; 雷达->IMU 外参 (global.extrinsics.imu_lidar_*) 必须由 ROS2 层从 TF 推导后注入.
    // TF listener 自带线程, 可在主 node spin 前收到 /tf_static.
    m_tf_buffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    m_tf_listener = std::make_shared<tf2_ros::TransformListener>(*m_tf_buffer);

    RigidTransform imu_lidar;
    const bool have_imu_lidar_tf = lookupMount(m_cfg.imu_frame, m_cfg.lidar_frame, imu_lidar, 3.0);
    if (!have_imu_lidar_tf) {
        // 离线包/数据集通常没有 /tf, 外参写在 YAML 的 global.extrinsics 里 (配置值兜底),
        // 核心会直接用配置值. 这里只做 identity mount, 不再中止进程.
        RCLCPP_WARN(get_logger(),
                    "T_%s_%s unavailable from TF; using configured extrinsics "
                    "(global.extrinsics.imu_lidar_*) and identity mount",
                    m_cfg.imu_frame.c_str(), m_cfg.lidar_frame.c_str());
        imu_lidar.set(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
    }
    RigidTransform base_imu, base_lidar;
    const bool have_base_imu = lookupMount(m_cfg.body_frame, m_cfg.imu_frame, base_imu, 3.0);
    const bool have_base_lidar = lookupMount(m_cfg.body_frame, m_cfg.lidar_frame, base_lidar, 0.2);
    {
        std::lock_guard<std::mutex> lk(m_mount_mu);
        if (have_base_imu) m_base_imu = base_imu;
        if (have_base_lidar) m_base_lidar = base_lidar;
        else if (m_cfg.lidar_frame == m_cfg.imu_frame && have_base_imu) m_base_lidar = base_imu;
    }
    if (have_base_imu) {
        const Eigen::Vector3d rpy = base_imu.R.eulerAngles(2, 1, 0);
        RCLCPP_INFO(get_logger(),
                    "ROS frame: T_%s_%s rpy(deg)=[%.2f %.2f %.2f] xyz=[%.3f %.3f %.3f]",
                    m_cfg.body_frame.c_str(), m_cfg.imu_frame.c_str(),
                    rpy.z() * 180.0 / M_PI, rpy.y() * 180.0 / M_PI,
                    rpy.x() * 180.0 / M_PI, base_imu.t.x(), base_imu.t.y(), base_imu.t.z());
    } else {
        RCLCPP_WARN(get_logger(),
                    "TF %s <- %s unavailable at startup; output will stay in core frame until it appears",
                    m_cfg.body_frame.c_str(), m_cfg.imu_frame.c_str());
    }
    // 建图传感器离地高度 (2026-12-10): TF base_footprint <- IMU (核心状态原点) 的 z。它是安装外参的一部分,
    // 随机型变, 不写在 yaml 里; 只有没有 TF (离线包) 时才用 mapping.frontend.planar.sensor_height 的配置值。
    // 与 imu/lidar 是否同帧无关 (共轴机型两帧相同, 照样要注入)。注意不是 body_frame (base_link 不在地面上)。
    // 可信范围 (0.05 ~ 5 m) 之外的值 (URDF 画错、帧接错) 不注入。
    RigidTransform foot_imu;
    bool have_foot_imu = false;
    if (have_base_imu && m_cfg.body_frame == "base_footprint") {
        foot_imu = base_imu;
        have_foot_imu = true;
    } else {
        have_foot_imu = lookupMount("base_footprint", m_cfg.imu_frame, foot_imu, 0.2);
    }
    const double sensor_height = have_foot_imu ? foot_imu.t.z() : 0.0;
    const bool inject_height = usableSensorHeight(sensor_height);
    if (inject_height) {
        RCLCPP_INFO(get_logger(), "[planar] sensor_height=%.3f (TF base_footprint<-%s)", sensor_height,
                    m_cfg.imu_frame.c_str());
    } else if (have_foot_imu) {
        // 范围见 extrinsic_override.hpp 的 kMinSensorHeight / kMaxSensorHeight (与 ROS1 是同一组数)
        RCLCPP_INFO(get_logger(),
                    "[planar] sensor_height=config (TF base_footprint<-%s gives z=%.3f, outside %.2f ~ %.2f m "
                    "(URDF 画错 / 帧接错)); core uses mapping.frontend.planar.sensor_height from the yaml",
                    m_cfg.imu_frame.c_str(), sensor_height, rosiwit_slam_ros2::kMinSensorHeight,
                    rosiwit_slam_ros2::kMaxSensorHeight);
    } else {
        RCLCPP_INFO(get_logger(),
                    "[planar] sensor_height=config (TF base_footprint<-%s unavailable); core uses "
                    "mapping.frontend.planar.sensor_height from the yaml",
                    m_cfg.imu_frame.c_str());
    }
    // 同帧时 TF 只能给出 identity, 若仍覆写会把配置文件里真实的外参
    // (例如 IMU 在 LiDAR 上方 9cm) 清零. 同帧明确表示
    // "核心已配置外参", 保留 YAML.
    const bool write_extr = (m_cfg.imu_frame != m_cfg.lidar_frame) && have_imu_lidar_tf;
    if (m_cfg.imu_frame == m_cfg.lidar_frame) {
        RCLCPP_INFO(get_logger(),
            "IMU/LiDAR share frame '%s'; keeping configured extrinsics (global.extrinsics)",
            m_cfg.imu_frame.c_str());
    }
    if (write_extr || inject_height) {
        config_path = writeCoreOverride(config_path, write_extr, imu_lidar, m_base_lidar,
                                        inject_height, sensor_height);
    } else if (!write_extr) {
        RCLCPP_INFO(get_logger(),
            "no TF override written; core keeps extrinsics from config (global.extrinsics)");
    }

    m_config_path = config_path;
    if (!m_algo->init(config_path)) { RCLCPP_FATAL(this->get_logger(), "Init failed"); throw std::runtime_error("init failed"); }
    m_algo->setOutputCallback([this](const SlamOutput& o){ onOutput(o); });

    // 回调分组: 传感器订阅独立于"重处理"(定时器/服务)分组。配合多线程执行器,
    // 即使建图/回环/保存地图耗时, 收包回调仍能在另一线程及时入队, 避免 DDS 队列溢出丢帧。
    m_sensor_cb_group = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    m_work_cb_group   = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    {
        CalibrationApplyConfig ccfg;
        ccfg.enabled = m_cfg.online_calib_apply;
        ccfg.min_confidence = m_cfg.calib_min_confidence;
        ccfg.stable_windows = m_cfg.calib_stable_windows;
        ccfg.rollback_windows = m_cfg.calib_rollback_windows;
        ccfg.max_time_offset = m_cfg.calib_max_time_offset;
        ccfg.max_yaw_offset = m_cfg.calib_max_yaw_offset;
        ccfg.max_step = m_cfg.calib_max_step;
        m_calib_controller.setConfig(ccfg);
    }
    m_map_cb_group    = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    m_output_cb_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sensor_sub_opts;
    sensor_sub_opts.callback_group = m_sensor_cb_group;

    // 真实 LiDAR/IMU 驱动通常 best-effort; 默认 reliable 订阅会直接匹配不上.
    // reliable 发布者可以被 best-effort 订阅者接收, 仿真/实机都兼容.
    // 默认 best_effort 保证与真机驱动兼容; 离线播包 (ros2 bag play 发 reliable) 配
    // qos_reliable: true, 否则 best_effort 读端会静默丢 ~1/3 点云帧.
    auto make_sensor_qos = [&](int depth) {
        return m_cfg.sensor_reliable
            ? rclcpp::QoS(rclcpp::KeepLast(depth)).reliable()
            : rclcpp::QoS(rclcpp::KeepLast(depth)).best_effort();
    };
    const auto sensor_qos = make_sensor_qos(500);
    // IMU 200Hz: 一次播放/执行器卡顿 1~5s 就会丢掉 200~1000 条。
    // KeepLast(500) 只覆盖 2.5s，服务器实测在 3min 处出现 5s 空洞；
    // 单独给 IMU 5000 深度 (25s)，点云仍用 500。
    const auto imu_qos = make_sensor_qos(5000);
    m_imu_sub  = create_subscription<sensor_msgs::msg::Imu>(m_cfg.imu_topic, imu_qos, std::bind(&SlamNode::imuCB, this, _1), sensor_sub_opts);
    m_lidar_sub= create_subscription<sensor_msgs::msg::PointCloud2>(m_cfg.lidar_topic, sensor_qos, std::bind(&SlamNode::lidarCB, this, _1), sensor_sub_opts);
    if (!m_cfg.image_topic.empty()) {
        if (m_cfg.enable_image_processing) {
            m_img_compressed_sub = create_subscription<sensor_msgs::msg::CompressedImage>(
                m_cfg.image_topic, sensor_qos, std::bind(&SlamNode::compressedImageCB, this, _1), sensor_sub_opts);
        } else {
            m_img_sub = create_subscription<sensor_msgs::msg::Image>(
                m_cfg.image_topic, sensor_qos, std::bind(&SlamNode::imageCB, this, _1), sensor_sub_opts);
        }
        RCLCPP_INFO(get_logger(), "LIVO image input: %s (%s)", m_cfg.image_topic.c_str(),
                    m_cfg.enable_image_processing ? "compressed" : "raw");
    }
    m_init_pose_sub = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10, std::bind(&SlamNode::initialPoseCB, this, _1), sensor_sub_opts);
    // 视觉里程计 (可选): 由 vision.enabled 开关控制, 话题名可配置
    if (m_cfg.vision_enabled) {
        m_vo_sub = create_subscription<nav_msgs::msg::Odometry>(
            m_cfg.vo_topic, 100, std::bind(&SlamNode::voCB, this, _1), sensor_sub_opts);
    }
    const std::string& pub = m_cfg.odom_tf_publisher;
    if (pub != "none" && pub != "lio" && pub != "wheel") {
        throw std::runtime_error(
            "odom_tf_publisher must be none|lio|wheel, got: " + pub);
    }
    if (pub == "lio" && m_cfg.use_wheel_odom &&
        (m_cfg.odom_topic == "/odom" || m_cfg.odom_topic == "odom")) {
        throw std::runtime_error(
            "odom_tf_publisher=lio also publishes /odom; "
            "wheel odom input must use a distinct topic");
    }
    if (m_cfg.world_frame != m_cfg.map_frame) {
        RCLCPP_WARN(get_logger(),
            "world_frame '%s' -> '%s' (must equal map_frame)",
            m_cfg.world_frame.c_str(), m_cfg.map_frame.c_str());
        m_cfg.world_frame = m_cfg.map_frame;
    }
    // 定位链路: odom_mode=fuse 也要求订阅; 不能只靠 global.input.use_odom,
    // 否则只写 localization.odom_mode: fuse 会静默不生效.
    const bool loc_odom_fuse = (m_cfg.loc_odom_mode == "fuse");
    if (m_cfg.use_wheel_odom || m_cfg.odom_gate || m_cfg.odom_fuse || loc_odom_fuse) {
        m_odom_sub = create_subscription<nav_msgs::msg::Odometry>(
            m_cfg.odom_topic, 100, std::bind(&SlamNode::odomCB, this, _1), sensor_sub_opts);
    }
    if (m_cfg.absolute_enabled) {
        m_absolute_sub = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            m_cfg.absolute_topic, 100, std::bind(&SlamNode::absoluteCB, this, _1), sensor_sub_opts);
    }

    m_body_cloud_pub  = create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", 10000);
    m_world_cloud_pub = create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud", 10000);
    m_rgb_cloud_pub   = create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud_rgb", 100);
    m_odom_pub        = create_publisher<nav_msgs::msg::Odometry>("lio_odom", 10000);
    m_path_pub        = create_publisher<nav_msgs::msg::Path>("lio_path", 10000);
    m_global_map_pub  = create_publisher<sensor_msgs::msg::PointCloud2>("cloud_map", 10);
    m_grid_map_pub    = create_publisher<nav_msgs::msg::OccupancyGrid>("grid_map", 1);
    m_calib_pub       = create_publisher<std_msgs::msg::String>("slam_calibration", 1);
    m_map_pub         = create_publisher<nav_msgs::msg::OccupancyGrid>("map", rclcpp::QoS(1).transient_local());
    m_odom_nav_pub    = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    m_tf = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
    m_static_tf = std::make_shared<tf2_ros::StaticTransformBroadcaster>(*this);
    // odom_tf_publisher decides who owns odom->body.
    if (m_cfg.odom_tf_publisher == "none") {
        RCLCPP_INFO(get_logger(),
            "odom_tf_publisher=none: publishing direct %s -> %s",
            m_cfg.map_frame.c_str(), m_cfg.body_frame.c_str());
    } else if (m_cfg.odom_tf_publisher == "wheel") {
        RCLCPP_INFO(get_logger(),
            "odom_tf_publisher=wheel: dynamic %s -> %s; wheel driver owns %s -> %s",
            m_cfg.map_frame.c_str(), m_cfg.odom_frame.c_str(),
            m_cfg.odom_frame.c_str(), m_cfg.body_frame.c_str());
    } else {
        RCLCPP_INFO(get_logger(),
            "odom_tf_publisher=lio: dynamic %s -> %s and %s -> %s",
            m_cfg.map_frame.c_str(), m_cfg.odom_frame.c_str(),
            m_cfg.odom_frame.c_str(), m_cfg.body_frame.c_str());
    }
    // 处理定时器(work 分组): 只做重处理, 与传感器收包分组互不阻塞。
    // 缩短周期以降低入队->处理的延迟; 每 tick 把已同步的包一次性排空, 避免积压。
    m_process_timer = create_wall_timer(20ms, std::bind(&SlamNode::timerCB, this), m_work_cb_group);
    m_map_timer = create_wall_timer(
        std::chrono::duration<double>(std::max(0.05, m_cfg.map_publish_period)),
        std::bind(&SlamNode::mapTimerCB, this), m_map_cb_group);
    // base_link <- IMU 输出换算; 失败时 1Hz 限频重试, 不阻塞 100Hz 传感器回调.
    m_mount_timer = create_wall_timer(1s, std::bind(&SlamNode::ensureBaseFrames, this),
                                      m_work_cb_group);
    // L12 高频输出: 定位模式下按 output_rate_hz 发布平滑位姿(IMU 传播 + alpha-beta)
    m_out_filter.configure(m_cfg.output_filter_alpha, m_cfg.output_filter_beta, m_cfg.output_extrap_max_s);
    if (m_cfg.output_rate_hz > 0.0)
        m_output_timer = create_wall_timer(
            std::chrono::duration<double>(1.0 / m_cfg.output_rate_hz),
            std::bind(&SlamNode::highRateCB, this), m_output_cb_group);
    m_path.header.frame_id = m_cfg.world_frame;

    // 服务与处理定时器同组, 避免保存地图等操作与建图重处理并发(扫描上下文/地图非线程安全)
    m_srv_save_map = create_service<rosiwit_slam_ros2::srv::SaveMap>("save_map", std::bind(&SlamNode::handleSaveMap, this, _1, _2, _3), rmw_qos_profile_services_default, m_work_cb_group);
    m_srv_load_map = create_service<rosiwit_slam_ros2::srv::LoadMap>("load_map", std::bind(&SlamNode::handleLoadMap, this, _1, _2, _3), rmw_qos_profile_services_default, m_work_cb_group);
    m_srv_merge_map = create_service<rosiwit_slam_ros2::srv::LoadMap>("merge_map", std::bind(&SlamNode::handleMergeMap, this, _1, _2, _3), rmw_qos_profile_services_default, m_work_cb_group);
    m_srv_save_grid_map = create_service<rosiwit_slam_ros2::srv::SaveGridMap>("save_grid_map", std::bind(&SlamNode::handleSaveGridMap, this, _1, _2, _3), rmw_qos_profile_services_default, m_work_cb_group);
    m_srv_save_robot_map = create_service<rosiwit_slam_ros2::srv::SaveRobotMap>("save_robot_map", std::bind(&SlamNode::handleSaveRobotMap, this, _1, _2, _3), rmw_qos_profile_services_default, m_work_cb_group);
    m_srv_dump_map_data = create_service<rosiwit_slam_ros2::srv::DumpMapData>("dump_map_data", std::bind(&SlamNode::handleDumpMapData, this, _1, _2, _3), rmw_qos_profile_services_default, m_work_cb_group);
    m_srv_set_slam_mode = create_service<rosiwit_slam_ros2::srv::SetSlamMode>("set_slam_mode", std::bind(&SlamNode::handleSetSlamMode, this, _1, _2, _3), rmw_qos_profile_services_default, m_work_cb_group);

    std::string mode_str = m_algo_raw->getPipelineMode();
    if (m_cfg.imu_filter_enabled) {
        RCLCPP_INFO(get_logger(),
                    "IMU outlier filter: |a| in [%.1f, %.1f] m/s^2 (acc_scale=%.2f), |w| <= %.1f rad/s, gyro_scale=%.4f",
                    m_cfg.imu_acc_min, m_cfg.imu_acc_max, m_cfg.acc_scale,
                    m_cfg.imu_gyro_max, m_cfg.imu_gyro_scale);
    }
    RCLCPP_INFO(get_logger(), "odom mode: mapping=%s localization=%s topic=%s",
                m_cfg.odom_mode.empty() ? "none" : m_cfg.odom_mode.c_str(),
                m_cfg.loc_odom_mode.empty() ? "none" : m_cfg.loc_odom_mode.c_str(),
                m_cfg.odom_topic.c_str());
    RCLCPP_INFO(get_logger(), "SlamNode ready: algo=%s mode=%s imu=%s lidar=%s",
                algo_name.c_str(), mode_str.c_str(), m_cfg.imu_topic.c_str(), m_cfg.lidar_topic.c_str());
    if (m_cfg.vision_enabled)
        RCLCPP_INFO(get_logger(), "Vision loose-coupling ON: vo_topic=%s", m_cfg.vo_topic.c_str());
}

void SlamNode::imuCB(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const double ax = msg->linear_acceleration.x;
    const double ay = msg->linear_acceleration.y;
    const double az = msg->linear_acceleration.z;
    const double gx = msg->angular_velocity.x;
    const double gy = msg->angular_velocity.y;
    const double gz = msg->angular_velocity.z;

    // 冲击/掉零保护: 这个机器人的 Vanjee 内置 IMU 在过坎时会出现 2~3g 尖峰,
    // 甚至瞬时掉到 ~0g. 这种样本进 EKF 会直接污染速度和位姿, 后续点云匹配
    // 全部落到有效点=0; 超限样本直接丢弃, 由 SlamBase::onImu 对空洞插值.
    if (m_cfg.imu_filter_enabled) {
        // [修复] 阈值 imu_acc_min/max 按 m/s^2 解释；g 单位 IMU(Livox) 必须先乘 acc_scale，
        // 否则 |a|≈1 会被当成"掉零"全部丢弃（实测 imu_rx=0，完全不出图）。
        const double an = std::sqrt(ax * ax + ay * ay + az * az) * m_cfg.acc_scale;
        const double gn = std::sqrt(gx * gx + gy * gy + gz * gz);
        if (!std::isfinite(an) || !std::isfinite(gn) ||
            an < m_cfg.imu_acc_min || an > m_cfg.imu_acc_max ||
            gn > m_cfg.imu_gyro_max) {
            const uint64_t n =
                m_imu_outliers.fetch_add(1, std::memory_order_relaxed) + 1;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "drop IMU outlier |a|=%.2f m/s^2 (acc_scale=%.2f) |w|=%.2f rad/s (total=%llu)",
                an, m_cfg.acc_scale, gn, static_cast<unsigned long long>(n));
            return;
        }
    }

    IMUSample s;
    s.acc = V3D(ax, ay, az);
    const double gs = m_cfg.imu_gyro_scale;
    s.gyro = V3D(gx * gs, gy * gs, gz * gs);
    const double raw_time = RosUtils::getSec(msg->header);
    s.time = raw_time + m_imu_time_offset.load();
    {
        std::lock_guard<std::mutex> lk(m_calib_mutex);
        m_time_calib.addImu(raw_time, msg->angular_velocity.z);
        const auto & q = msg->orientation;
        if (std::abs(q.w) + std::abs(q.x) + std::abs(q.y) + std::abs(q.z) > 0.5) {
            m_last_imu_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            m_last_imu_stamp = s.time;
            m_have_imu_yaw = true;
        }
    }
    m_algo->onImu(s);
}

bool SlamNode::inSelfBox(const Eigen::Vector3d& q) const {
    return q.x() >= m_cfg.self_x_min && q.x() <= m_cfg.self_x_max &&
           q.y() >= m_cfg.self_y_min && q.y() <= m_cfg.self_y_max &&
           q.z() >= m_cfg.self_z_min && q.z() <= m_cfg.self_z_max;
}

void SlamNode::applySelfFilter(rosiwit_slam::CloudType& cloud) {
    if (!m_cfg.self_filter_enabled || cloud.empty()) return;
    RigidTransform base_lidar;
    {
        std::lock_guard<std::mutex> lk(m_mount_mu);
        base_lidar = m_base_lidar;
    }
    if (!base_lidar.valid) {
        ensureBaseFrames();
        std::lock_guard<std::mutex> lk(m_mount_mu);
        base_lidar = m_base_lidar;
        if (!base_lidar.valid) return;
    }

    rosiwit_slam::CloudType out;
    out.reserve(cloud.size());
    size_t removed = 0;
    for (const auto& p : cloud.points) {
        const Eigen::Vector3d q =
            base_lidar.R * Eigen::Vector3d(p.x, p.y, p.z) + base_lidar.t;
        if (inSelfBox(q)) { ++removed; continue; }
        out.push_back(p);
    }
    cloud.swap(out);
    cloud.width = static_cast<uint32_t>(cloud.size());
    cloud.height = 1;
    cloud.is_dense = false;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                         "self_filter removed %zu/%zu points",
                         removed, cloud.size() + removed);
}

void SlamNode::lidarCB(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    LidarFrame f;
    // LIVO 前端需要自己按配置滤波/抽稀: 关闭接口层预滤波, 但仍保留逐点时间(curvature)解析.
    const int filter_num = m_cfg.disable_prefilter ? 1 : m_cfg.lidar_filter_num;
    const double min_range = m_cfg.disable_prefilter ? 0.0 : m_cfg.lidar_min_range;
    const double max_range = m_cfg.disable_prefilter ? 1e6 : m_cfg.lidar_max_range;
    // 写图用的光束表 (2026-12-27): 在抽稀和过滤之前从整帧取, 只给写图用; 跟踪照旧用抽稀后的 f.cloud。
    // 自车盒的判据与 applySelfFilter 相同。
    if (m_cfg.self_filter_enabled) {
        RigidTransform base_lidar;
        {
            std::lock_guard<std::mutex> lk(m_mount_mu);
            base_lidar = m_base_lidar;
        }
        if (base_lidar.valid) {
            f.beams = std::make_shared<const rosiwit_slam::BeamTable>(RosUtils::buildBeams(
                *msg, min_range, max_range, m_cfg.scan_period_ms,
                [this, base_lidar](const rosiwit_slam::RawPoint& p) {
                    return inSelfBox(base_lidar.R * Eigen::Vector3d(p.x, p.y, p.z) + base_lidar.t);
                }));
        }
    }
    if (!f.beams) {
        f.beams = std::make_shared<const rosiwit_slam::BeamTable>(
            RosUtils::buildBeams(*msg, min_range, max_range, m_cfg.scan_period_ms));
    }
    f.cloud = RosUtils::ros2PCL(msg, filter_num, min_range, max_range, m_cfg.scan_period_ms);
    applySelfFilter(*f.cloud);
    if (f.cloud->empty()) return;
    // 个别点云的点内时间(curvature)会异常大(实测 1500ms), 直接把帧 end_time
    // 推到 1.5s 之后; 同步层随后会把这一段正常雷达帧全判成 IMU 空洞丢掉.
    // 限制在 1.5 个扫描周期内, 既保留正常运动补偿, 又不会让帧时间跳变.
    const double scan_ms = std::max(20.0, static_cast<double>(m_cfg.scan_period_ms));
    const double max_point_ms = scan_ms * 1.5;
    for (auto& p : f.cloud->points) {
        if (!std::isfinite(p.curvature) || p.curvature < 0.0) p.curvature = 0.0;
        else if (p.curvature > max_point_ms) p.curvature = max_point_ms;
    }
    std::sort(f.cloud->points.begin(), f.cloud->points.end(), [](const PointType& a, const PointType& b){ return a.curvature < b.curvature; });
    f.start_time = RosUtils::getSec(msg->header) + m_cfg.lidar_time_offset;
    double scan_dt = f.cloud->points.empty() ? 0.0 : f.cloud->points.back().curvature / 1000.0;
    if (!std::isfinite(scan_dt) || scan_dt < 0.0 || scan_dt > max_point_ms / 1000.0) {
        scan_dt = scan_ms / 1000.0;
    }
    f.end_time = f.start_time + scan_dt;
    m_algo->onLidar(f);
    // 只入队, 重处理交给 work 分组定时器, 保证本回调尽快返回、不阻塞后续收包
}

void SlamNode::imageCB(const sensor_msgs::msg::Image::SharedPtr msg) {
    if (!m_algo || msg->data.empty()) return;

    cv::Mat img;
    const std::string& enc = msg->encoding;
    auto* data = const_cast<uint8_t*>(msg->data.data());
    if (enc == "mono8") {
        img = cv::Mat(msg->height, msg->width, CV_8UC1, data, msg->step).clone();
    } else if (enc == "bgr8") {
        img = cv::Mat(msg->height, msg->width, CV_8UC3, data, msg->step).clone();
    } else if (enc == "rgb8") {
        cv::Mat tmp(msg->height, msg->width, CV_8UC3, data, msg->step);
        cv::cvtColor(tmp, img, cv::COLOR_RGB2BGR);
    } else if (enc == "bgra8") {
        cv::Mat tmp(msg->height, msg->width, CV_8UC4, data, msg->step);
        cv::cvtColor(tmp, img, cv::COLOR_BGRA2BGR);
    } else if (enc == "rgba8") {
        cv::Mat tmp(msg->height, msg->width, CV_8UC4, data, msg->step);
        cv::cvtColor(tmp, img, cv::COLOR_RGBA2BGR);
    } else if (enc == "mono16") {
        cv::Mat tmp(msg->height, msg->width, CV_16UC1, data, msg->step);
        tmp.convertTo(img, CV_8UC1, 1.0 / 256.0);
    } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "unsupported image encoding: %s", enc.c_str());
        return;
    }

    ImageFrame f;
    f.image = img;
    f.time = RosUtils::getSec(msg->header);
    f.frame_id = msg->header.frame_id;
    m_algo->onImage(f);
}

void SlamNode::compressedImageCB(const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
    if (!m_algo || msg->data.empty()) return;
    cv::Mat buf(1, static_cast<int>(msg->data.size()), CV_8UC1,
                const_cast<uint8_t*>(msg->data.data()));
    cv::Mat img = cv::imdecode(buf, cv::IMREAD_COLOR);
    if (img.empty()) return;

    ImageFrame f;
    f.image = img;
    f.time = RosUtils::getSec(msg->header);
    f.frame_id = msg->header.frame_id;
    m_algo->onImage(f);
}

void SlamNode::voCB(const nav_msgs::msg::Odometry::SharedPtr msg) {
    PoseStamped p;
    p.time = RosUtils::getSec(msg->header);
    p.trans = V3D(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    const auto& q = msg->pose.pose.orientation;
    p.rot = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    RigidTransform imu_child;
    if (!imuFromChild(msg->child_frame_id, imu_child)) return;
    m_algo->onVisualOdometry(p.time, composeRight(p, imu_child));
}

void SlamNode::odomCB(const nav_msgs::msg::Odometry::SharedPtr msg) {
    PoseStamped p;
    p.time = RosUtils::getSec(msg->header);
    p.trans = V3D(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    const auto& q = msg->pose.pose.orientation;
    p.rot = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    // 把 twist 带进 PoseStamped.vel: x=前进速度, y=yaw 角速度 (建图 odom 融合用).
    p.vel = V3D(msg->twist.twist.linear.x, msg->twist.twist.angular.z,
               msg->twist.twist.linear.y);
    // wheel_odom 模式: 保存 odom->body, 用于计算 map->odom.
    if (m_cfg.odom_tf_publisher == "wheel" && msg->child_frame_id == m_cfg.body_frame) {
        std::lock_guard<std::mutex> lk(m_wheel_odom_mutex);
        m_wheel_odom = p;
        m_wheel_odom_valid = true;
        m_wheel_odom_sec = p.time > 0.0 ? p.time : now().seconds();
    } else if (m_cfg.odom_tf_publisher == "wheel") {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "wheel odom child '%s' != body_frame '%s'; cannot compute map->odom",
            msg->child_frame_id.c_str(), m_cfg.body_frame.c_str());
    }
    if (m_cfg.odom_gate) {
        // 建图门限用原始 odom->base_footprint 位姿; 前端只取相对速度/yaw,
        // 不需要 TF 外参, 也不影响 lio 的 TF 输出.
        m_algo->onOdom(p);
        return;
    }
    RigidTransform imu_child;
    if (!imuFromChild(msg->child_frame_id, imu_child)) return;
    m_algo->onOdom(composeRight(p, imu_child));
}

void SlamNode::absoluteCB(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    PoseStamped meas;
    meas.time = RosUtils::getSec(msg->header);
    meas.trans = V3D(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    const auto& q = msg->pose.pose.orientation;
    meas.rot = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    // datum 变换: map_T_abs ∘ 测量
    const M3D Rd = Eigen::AngleAxisd(m_cfg.datum_yaw_deg * M_PI / 180.0, V3D::UnitZ()).toRotationMatrix();
    PoseStamped pose;
    pose.time = meas.time;
    pose.rot = Rd * meas.rot;
    pose.trans = Rd * meas.trans + V3D(m_cfg.datum_x, m_cfg.datum_y, m_cfg.datum_z);
    // 协方差: ROS [x,y,z,rot] -> 我们 [rot(3),trans(3)]
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * 1e2;
    auto mi = [](int r) { return r < 3 ? r + 3 : r - 3; };
    for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c)
            cov(r, c) = msg->pose.covariance[mi(r) * 6 + mi(c)];
    ensureBaseFrames();
    RigidTransform base_imu;
    {
        std::lock_guard<std::mutex> lk(m_mount_mu);
        base_imu = m_base_imu;
    }
    if (!base_imu.valid) return;
    pose = composeRight(pose, base_imu);   // map<-base -> map<-imu
    // Covariance into the core body frame (2026-12-05, same fix as ROS1 absoluteCB):
    //   rotation block: rotation vectors change frame by the INVERSE transform
    //     (theta_imu = R^T * theta_base); translation block is a map-frame quantity and is
    //     NOT rotated. The old R*cov*R^T on both blocks broke tilted mounts (gravity-axis
    //     yaw sigma wrong, z variance leaking into the horizontal axes).
    cov.block<3, 3>(0, 0) = base_imu.R.transpose() * cov.block<3, 3>(0, 0) * base_imu.R;
    m_algo->onAbsolute(pose, cov);
}

void SlamNode::onOutput(const SlamOutput& out) {
  if (out.has_new_pose && out.pose.time > 0.0) {
    const Eigen::Quaterniond q(out.pose.rot);
    const double yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                  1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
    // 记录轨迹，供导出机器人 xzmap（接口层格式适配，不参与核心计算）
    {
      std::lock_guard<std::mutex> tl(m_track_mu);
      if (m_pose_track.size() < 200000) {
        rosiwit_slam::io::RobotKfSample smp;
        smp.x = out.pose.trans.x();
        smp.y = out.pose.trans.y();
        smp.z = out.pose.trans.z();
        smp.yaw = yaw;
        m_pose_track.push_back(smp);
      }
    }
    std::lock_guard<std::mutex> lk(m_calib_mutex);
    m_time_calib.addLioPose(out.pose.time, yaw);
    if (m_have_imu_yaw && std::abs(out.pose.time - m_last_imu_stamp) < 0.15) {
      m_yaw_calib.addSample(m_last_imu_yaw, yaw);
    }
  }
  std::lock_guard<std::mutex> lock(m_out_mutex);
  // EMA 平滑只用于定位输出; 建图时位姿必须与 world_cloud 同帧对齐, 平滑会让 TF/odom 滞后于地图.
  const bool loc = (m_algo_raw && m_algo_raw->getPipelineMode() == "localization");
  if (!loc || !m_has_smoothed) {
    m_smoothed_pose = out.pose;
    m_has_smoothed = true;
  } else {
    double a = m_ema_alpha;
    m_smoothed_pose.trans = a * out.pose.trans + (1.0 - a) * m_smoothed_pose.trans;
    Eigen::Quaterniond q_curr(m_smoothed_pose.rot);
    Eigen::Quaterniond q_next(out.pose.rot);
    m_smoothed_pose.rot = q_curr.slerp(a, q_next).toRotationMatrix();
    m_smoothed_pose.time = out.pose.time;
    m_smoothed_pose.vel = a * out.pose.vel + (1.0 - a) * m_smoothed_pose.vel;
  }
  m_latest = out;
  // 用平滑后的位姿替换原始位姿
  m_latest.pose = m_smoothed_pose;
  m_have_output = true;
}

void SlamNode::timerCB() {
    auto* base = dynamic_cast<SlamBase*>(m_algo.get());
    // 一次 tick 内排空所有已同步的包, 防止重处理慢时数据在内部缓冲区积压
    if (base) { while (base->tryPopAndProcess()) {} }
    // 每 2 s 打一行同步诊断: 收包数 / 同步包数 / 缓冲深度。
    // "有话题没位姿" 时, 这行足以定位是没收包、同步不出包, 还是前端不产位姿。
    if (base) {
        static auto last = std::chrono::steady_clock::now();
        const auto now_t = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now_t - last).count() >= 2.0) {
            last = now_t;
            const auto st = base->syncStats();
            RCLCPP_INFO(get_logger(),
                        "sync: imu_rx=%llu lidar_rx=%llu pkgs=%llu | buf imu=%zu lidar=%zu pushed=%d "
                        "| t_imu=%.3f t_lidar_end=%.3f pending_end=%.3f (imu-pending=%.3f) "
                        "| drop_overflow=%llu drop_gap=%llu drop_oob=%llu reorder=%llu",
                        static_cast<unsigned long long>(st.imu_rx),
                        static_cast<unsigned long long>(st.lidar_rx),
                        static_cast<unsigned long long>(st.pkg_rx),
                        st.imu_buf, st.lidar_buf, st.lidar_pushed ? 1 : 0,
                        st.last_imu_time, st.last_lidar_end, st.pending_end,
                        st.last_imu_time - st.pending_end,
                        static_cast<unsigned long long>(st.drop_overflow),
                        static_cast<unsigned long long>(st.drop_gap),
                        static_cast<unsigned long long>(st.drop_oob),
                        static_cast<unsigned long long>(st.reorder));
        }
    }
    // 定位模式的 LiDAR 由 SlamPipeline 内部 worker 处理，避免重定位阻塞 spinner。
    SlamOutput out; bool should_publish = false;
    {
        std::lock_guard<std::mutex> lock(m_out_mutex);
        if (m_have_output && m_latest.has_new_pose) {
            out = m_latest;
            // 消费掉本次新位姿. 之前 has_new_pose 一直为 true, 处理定时器
            // 会以几十 Hz 重复发布同一帧 odom/TF: 相邻消息 stamp 相同,
            // twist.angular 差分为 0, 看起来像 SLAM 不输出角速度.
            m_latest.has_new_pose = false;
            should_publish = true;
        }
    }
    if (should_publish) publish(out);
}

void SlamNode::publish(const SlamOutput& out) {
    // 行业标准: 核心输出 IMU body; 所有对外位姿/TF/body_cloud 在 ROS2 层转 base_link。
    // world_cloud 已在 map 系, 不参与变换。
    RigidTransform base_imu;
    {
        std::lock_guard<std::mutex> lk(m_mount_mu);
        base_imu = m_base_imu;
    }
    PoseStamped pose = out.pose;
    CloudType::Ptr body_cloud = out.body_cloud;
    if (base_imu.valid) {
        pose = composeRightInv(out.pose, base_imu);
        if (out.body_cloud) {
            body_cloud.reset(new CloudType(*out.body_cloud));
            transformCloud(*body_cloud, base_imu);
        }
    }

    builtin_interfaces::msg::Time stamp;
    if (pose.time > 0) stamp = toRosTime(pose.time);
    else stamp = now();
    // 更新最新协方差 (定位模式); 位姿换到 base 后协方差同步旋转.
    PoseStamped pv;
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity();
    if (m_algo && m_algo->getPoseCov(pv, cov)) {
        std::lock_guard<std::mutex> lk(m_cov_mutex);
        m_pose_cov = base_imu.valid ? transformCovariance(cov, base_imu.R) : cov;
        m_has_cov = true;
    }
    Eigen::Quaterniond q(pose.rot);
    // 定位模式且开启高频输出时, odom/TF 由 highRateCB 高频发布; 此处不重复
    const bool hr = (m_cfg.output_rate_hz > 0.0) &&
                    (m_algo_raw && m_algo_raw->getPipelineMode() == "localization");
    if (!hr) {
        publishOdomTf(pose, stamp,
            out.has_odom_pose ? &out.odom_pose : nullptr,
            out.has_odom_pose ? &out.map_T_odom : nullptr);
    }
    auto pub_cloud = [&](const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& p, const CloudType::Ptr& c, const std::string& fid){
        if (!p || p->get_subscription_count() <= 0 || !c) return;
        sensor_msgs::msg::PointCloud2 m; pcl::toROSMsg(*c, m); m.header.frame_id = fid; m.header.stamp = stamp; p->publish(m);
    };
    pub_cloud(m_body_cloud_pub, body_cloud, m_cfg.body_frame);
    pub_cloud(m_world_cloud_pub, out.world_cloud, m_cfg.world_frame);
    if (m_rgb_cloud_pub && out.rgb_world_cloud && !out.rgb_world_cloud->empty()) {
        sensor_msgs::msg::PointCloud2 m;
        pcl::toROSMsg(*out.rgb_world_cloud, m);
        m.header.frame_id = m_cfg.world_frame;
        m.header.stamp = stamp;
        m_rgb_cloud_pub->publish(m);
    }
    if (m_path_pub->get_subscription_count() > 0) {
        geometry_msgs::msg::PoseStamped ps; ps.header.frame_id = m_cfg.world_frame; ps.header.stamp = stamp;
        ps.pose.position.x = pose.trans.x(); ps.pose.position.y = pose.trans.y(); ps.pose.position.z = pose.trans.z();
        ps.pose.orientation.x = q.x(); ps.pose.orientation.y = q.y(); ps.pose.orientation.z = q.z(); ps.pose.orientation.w = q.w();
        std::lock_guard<std::mutex> lock(m_out_mutex);
        m_path.poses.push_back(ps);
        // 长时间运行不能无限增长; 按块裁剪, 避免每帧 O(N) 搬移.
        if (m_path.poses.size() > 25000) {
            m_path.poses.erase(m_path.poses.begin(),
                               m_path.poses.begin() + 5000);
        }
        m_path_pub->publish(m_path);
    }
}

void SlamNode::publishOdomTf(const PoseStamped& pose,
                             const builtin_interfaces::msg::Time& stamp,
                             const PoseStamped* raw_odom,
                             const PoseStamped* map_T_odom) {
    const Eigen::Quaterniond q(pose.rot);
    const double stamp_sec = static_cast<double>(stamp.sec) +
        static_cast<double>(stamp.nanosec) * 1e-9;

    // 同一个位姿不要重复发 odom/TF. 重复 stamp 会让 twist 差分为 0,
    // 也会让下游 TF 缓存/控制周期看到不推进的旧帧.
    if (m_last_odom_twist_valid &&
        std::abs(stamp_sec - m_last_odom_twist_sec) < 1e-6) {
        return;
    }

    // REP-105: Odometry.twist 在 child_frame(base) 系. 核心给的是 world 系
    // velocity, 必须旋转到 body 系; 角速度用相邻姿态四元数差分.
    const Eigen::Vector3d vel_body = q.conjugate() * pose.vel;
    double wz = 0.0;
    if (m_last_odom_twist_valid) {
        const double dt = stamp_sec - m_last_odom_twist_sec;
        if (dt > 1e-3 && dt < 0.5) {
            Eigen::Quaterniond dq = m_last_odom_twist_q.conjugate() * q;
            if (dq.w() < 0.0) dq.coeffs() *= -1.0;  // shortest rotation
            const Eigen::AngleAxisd aa(dq);
            if (std::abs(aa.angle()) > 1e-6) {
                wz = aa.axis().z() * aa.angle() / dt;
            }
        }
    }
    if (stamp_sec > 0.0) {
        m_last_odom_twist_valid = true;
        m_last_odom_twist_sec = stamp_sec;
        m_last_odom_twist_q = q;
    }

    const bool wheel_mode = (m_cfg.odom_tf_publisher == "wheel");
    const bool lio_mode = (m_cfg.odom_tf_publisher == "lio");
    const bool want_lio_odom = m_odom_pub && m_odom_pub->get_subscription_count() > 0;
    const bool want_odom = lio_mode && m_odom_nav_pub &&
        m_odom_nav_pub->get_subscription_count() > 0;

    auto publish_odom_msg = [&](const PoseStamped& p, const std::string& frame_id) {
        const Eigen::Quaterniond qp(p.rot);
        const Eigen::Vector3d vb = qp.conjugate() * p.vel;
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = frame_id;
        odom.child_frame_id = m_cfg.body_frame;
        odom.header.stamp = stamp;
        odom.pose.pose.position.x = p.trans.x();
        odom.pose.pose.position.y = p.trans.y();
        odom.pose.pose.position.z = p.trans.z();
        odom.pose.pose.orientation.x = qp.x();
        odom.pose.pose.orientation.y = qp.y();
        odom.pose.pose.orientation.z = qp.z();
        odom.pose.pose.orientation.w = qp.w();
        odom.twist.twist.linear.x = vb.x();
        odom.twist.twist.linear.y = vb.y();
        odom.twist.twist.linear.z = vb.z();
        odom.twist.twist.angular.x = 0.0;
        odom.twist.twist.angular.y = 0.0;
        odom.twist.twist.angular.z = wz;
        Eigen::Matrix<double, 6, 6> cov;
        bool has_cov = false;
        {
            std::lock_guard<std::mutex> lk(m_cov_mutex);
            cov = m_pose_cov;
            has_cov = m_has_cov;
        }
        auto mi = [](int r) { return r < 3 ? r + 3 : r - 3; };
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c)
                odom.pose.covariance[r * 6 + c] = has_cov ? cov(mi(r), mi(c)) : 0.0;
        return odom;
    };

    if (want_lio_odom) {
        m_odom_pub->publish(publish_odom_msg(pose, m_cfg.world_frame));
    }
    if (want_odom) {
        if (raw_odom != nullptr) {
            // lio: /odom 是前端连续 LIO 里程计, 不含回环修正
            m_odom_nav_pub->publish(publish_odom_msg(*raw_odom, m_cfg.odom_frame));
        } else {
            m_odom_nav_pub->publish(publish_odom_msg(pose, m_cfg.odom_frame));
        }
    }
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    if (wheel_mode) {
        // map <- base = SLAM pose; odom <- base = wheel driver TF;
        // map <- odom = map<-base * (odom<-base)^-1.
        // 只依赖 TF: use_wheel_odom 只控制是否额外订阅 /odom 数据,
        // 不决定 odom->base 是否可用.
        PoseStamped wheel;
        bool wheel_valid = false;
        if (m_tf_buffer) {
            // 必须在**位姿自己的时间戳**上查 odom<-base.
            // 用 TimePointZero(最新) 会把"位姿那一时刻的轮速"和"当前最新轮速"混起来:
            // 离线回放有 1~2s 处理延迟时两者差 1~2m, map->odom 就会每帧来回跳
            // (实测 p50 步长 1.5m). 查不到时再退回最新那次.
            auto grab = [&](const tf2::TimePoint& tq) -> bool {
                try {
                    const auto tr = m_tf_buffer->lookupTransform(
                        m_cfg.odom_frame, m_cfg.body_frame, tq,
                        tf2::durationFromSec(0.05));
                    const auto& t = tr.transform.translation;
                    const auto& qm = tr.transform.rotation;
                    wheel.trans = Eigen::Vector3d(t.x, t.y, t.z);
                    wheel.rot = Eigen::Quaterniond(qm.w, qm.x, qm.y, qm.z)
                        .normalized().toRotationMatrix();
                    return true;
                } catch (const tf2::TransformException&) {
                    return false;
                }
            };
            const tf2::TimePoint t_pose(std::chrono::nanoseconds(
                static_cast<int64_t>(stamp_sec * 1e9)));
            wheel_valid = grab(t_pose) || grab(tf2::TimePointZero);
        }
        if (!wheel_valid && m_cfg.use_wheel_odom) {
            std::lock_guard<std::mutex> lk(m_wheel_odom_mutex);
            wheel = m_wheel_odom;
            wheel_valid = m_wheel_odom_valid &&
                (now().seconds() - m_wheel_odom_sec <= 1.0);
        }
        if (!wheel_valid) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "wheel odom TF %s -> %s unavailable; cannot publish %s -> %s",
                m_cfg.odom_frame.c_str(), m_cfg.body_frame.c_str(),
                m_cfg.map_frame.c_str(), m_cfg.odom_frame.c_str());
            return;
        }
        const Eigen::Matrix3d R_odom_base = wheel.rot;
        const Eigen::Vector3d t_odom_base = wheel.trans;
        const Eigen::Matrix3d R_map_base = pose.rot;
        const Eigen::Vector3d t_map_base = pose.trans;
        const Eigen::Matrix3d R_map_odom = R_map_base * R_odom_base.transpose();
        const Eigen::Vector3d t_map_odom = t_map_base - R_map_odom * t_odom_base;
        const Eigen::Quaterniond q_map_odom(R_map_odom);
        tf.header.frame_id = m_cfg.map_frame;
        tf.child_frame_id = m_cfg.odom_frame;
        tf.transform.translation.x = t_map_odom.x();
        tf.transform.translation.y = t_map_odom.y();
        tf.transform.translation.z = t_map_odom.z();
        tf.transform.rotation.x = q_map_odom.x();
        tf.transform.rotation.y = q_map_odom.y();
        tf.transform.rotation.z = q_map_odom.z();
        tf.transform.rotation.w = q_map_odom.w();
        m_tf->sendTransform(tf);
    } else if (lio_mode) {
        // LIO: odom->body 是连续前端位姿, map->odom 是回环锚点.
        const PoseStamped& raw = raw_odom ? *raw_odom : pose;
        const PoseStamped anchor = map_T_odom ? *map_T_odom : PoseStamped{};
        geometry_msgs::msg::TransformStamped tf_odom;
        tf_odom.header.stamp = stamp;
        tf_odom.header.frame_id = m_cfg.odom_frame;
        tf_odom.child_frame_id = m_cfg.body_frame;
        const Eigen::Quaterniond q_raw(raw.rot);
        tf_odom.transform.translation.x = raw.trans.x();
        tf_odom.transform.translation.y = raw.trans.y();
        tf_odom.transform.translation.z = raw.trans.z();
        tf_odom.transform.rotation.x = q_raw.x();
        tf_odom.transform.rotation.y = q_raw.y();
        tf_odom.transform.rotation.z = q_raw.z();
        tf_odom.transform.rotation.w = q_raw.w();
        m_tf->sendTransform(tf_odom);

        geometry_msgs::msg::TransformStamped tf_map;
        tf_map.header.stamp = stamp;
        tf_map.header.frame_id = m_cfg.map_frame;
        tf_map.child_frame_id = m_cfg.odom_frame;
        const Eigen::Quaterniond q_anchor(anchor.rot);
        tf_map.transform.translation.x = anchor.trans.x();
        tf_map.transform.translation.y = anchor.trans.y();
        tf_map.transform.translation.z = anchor.trans.z();
        tf_map.transform.rotation.x = q_anchor.x();
        tf_map.transform.rotation.y = q_anchor.y();
        tf_map.transform.rotation.z = q_anchor.z();
        tf_map.transform.rotation.w = q_anchor.w();
        m_tf->sendTransform(tf_map);
    } else {
        tf.header.frame_id = m_cfg.world_frame;
        tf.child_frame_id = m_cfg.body_frame;
        tf.transform.translation.x = pose.trans.x();
        tf.transform.translation.y = pose.trans.y();
        tf.transform.translation.z = pose.trans.z();
        tf.transform.rotation.x = q.x();
        tf.transform.rotation.y = q.y();
        tf.transform.rotation.z = q.z();
        tf.transform.rotation.w = q.w();
        m_tf->sendTransform(tf);
    }
}

void SlamNode::highRateCB() {
    if (!m_algo_raw || m_algo_raw->getPipelineMode() != "localization") return;
    const rclcpp::Time nowt = this->now();
    const double t = nowt.seconds();
    PoseStamped p;
    if (!m_algo->getHighRatePose(t, p)) return;   // 定位未初始化/丢失时跳过
    m_out_filter.update(t, p);
    PoseStamped o;
    if (!m_out_filter.poseAt(t, o)) return;
    RigidTransform base_imu;
    {
        std::lock_guard<std::mutex> lk(m_mount_mu);
        base_imu = m_base_imu;
    }
    if (base_imu.valid) o = composeRightInv(o, base_imu);
    publishOdomTf(o, nowt);
}

void SlamNode::mapTimerCB() {
    if (m_calib_pub) {
        CalibrationDecision decision;
        {
            std::lock_guard<std::mutex> lk(m_calib_mutex);
            const auto tc = m_time_calib.estimate();
            const auto yc = m_yaw_calib.estimate();
            decision = m_calib_controller.update(tc, yc);
            m_imu_time_offset.store(decision.time_offset);
        }
        std::ostringstream os;
        os << "{\"state\":\"" << decision.state << "\""
           << ",\"applied\":" << (decision.applied ? "true" : "false")
           << ",\"rolled_back\":" << (decision.rolled_back ? "true" : "false")
           << ",\"time_offset\":" << decision.time_offset
           << ",\"yaw_offset\":" << decision.yaw_offset << "}";
        std_msgs::msg::String m; m.data = os.str();
        m_calib_pub->publish(m);
    }
    std::string mode = m_algo_raw->getPipelineMode();
    bool is_localization = (mode == "localization");
    bool always_pub = is_localization;
    const uint64_t map_revision = m_algo_raw->getRevision();

    // 1. cloud_map: 建图按 revision 事件发布, 定位模式保持周期发布.
    if ((always_pub || m_global_map_pub->get_subscription_count() > 0) &&
        (always_pub || map_revision != m_last_cloud_map_revision))
    {
        PointVec pts;
        if (m_algo->getGlobalMap(pts) && !pts.empty()) {
            CloudType cloud; for (auto& p : pts) cloud.push_back(p);
            cloud.width = cloud.size(); cloud.height = 1;
            sensor_msgs::msg::PointCloud2 m; pcl::toROSMsg(cloud, m);
            m.header.frame_id = m_cfg.world_frame; m.header.stamp = now(); m_global_map_pub->publish(m);
            m_last_cloud_map_revision = map_revision;
        }
    }

    // 2. grid_map (nav_msgs/OccupancyGrid)
    // 事件驱动: 只有地图版本变化 (新关键帧/后端优化) 才重建并发布,
    // 静止或转弯时不会按 1s 定时刷新底图.
    if (m_grid_map_published && map_revision == m_last_map_revision) {
      return;
    }
    const bool need_grid = is_localization ||
        m_map_pub->get_subscription_count() > 0 ||
        m_grid_map_pub->get_subscription_count() > 0;
    if (need_grid) {
        rosiwit_slam::GridInfo grid_info;
        bool have_grid = false;
        if (is_localization) {
            grid_info = m_algo_raw->getGridInfo();
            have_grid = grid_info.width > 0 && grid_info.height > 0;
        } else {
            // 走 generateGridMap 的同一路径 (逐帧观测 + 地面处理), 保证实时图与存盘一致.
            have_grid = m_algo_raw->getRealtimeGrid(m_cfg.realtime_grid_resolution, grid_info);
            if (!have_grid) {
                grid_info = m_algo_raw->getGridInfo();
                have_grid = grid_info.width > 0 && grid_info.height > 0;
            }
        }
        if (have_grid) {
            nav_msgs::msg::OccupancyGrid grid;
            grid.header.frame_id = m_cfg.world_frame;
            grid.header.stamp = now();
            grid.info.resolution = grid_info.resolution;
            grid.info.width = grid_info.width;
            grid.info.height = grid_info.height;
            grid.info.origin.position.x = grid_info.origin_x;
            grid.info.origin.position.y = grid_info.origin_y;
            grid.info.origin.position.z = 0.0;
            grid.info.origin.orientation.w = 1.0;
            // 内部 GridInfo 与 ROS OccupancyGrid 都是 row0 = 最小 y, 直接拷贝.
            grid.data = grid_info.data;
            m_grid_map_pub->publish(grid);
            if (m_map_pub) m_map_pub->publish(grid);
            m_grid_map_published = true;
            m_last_map_revision = map_revision;
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                "Published grid_map (%d x %d, res=%.3f)",
                grid.info.width, grid.info.height, grid.info.resolution);
        }
    }
}

void SlamNode::initialPoseCB(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    if (m_algo_raw->getPipelineMode() != "localization") return;
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    // 全零/近零四元数 = "无初始位姿"; normalize 后是 NaN, 不能送进核心.
    if (q.norm() < 0.5) {
        RCLCPP_WARN(get_logger(), "initialpose quaternion too small (|q|<0.5); ignored");
        return;
    }
    q.normalize();
    PoseStamped pose;
    pose.trans.x() = msg->pose.pose.position.x;
    pose.trans.y() = msg->pose.pose.position.y;
    pose.trans.z() = msg->pose.pose.position.z;
    pose.rot = q.toRotationMatrix();
    pose.time = RosUtils::getSec(msg->header);
    // 上层下发 base_link 位姿; 核心吃 IMU body: T_world_imu = T_world_base * T_base_imu.
    ensureBaseFrames();
    RigidTransform base_imu;
    {
        std::lock_guard<std::mutex> lk(m_mount_mu);
        base_imu = m_base_imu;
    }
    if (base_imu.valid) {
        pose = composeRight(pose, base_imu);
    } else {
        RCLCPP_WARN(get_logger(),
                    "initialpose received before TF '%s' <- '%s'; using raw pose",
                    m_cfg.body_frame.c_str(), m_cfg.imu_frame.c_str());
    }
    if (m_algo_raw->setInitPose(pose)) {
        RCLCPP_INFO(get_logger(), "Set init pose: %.2f %.2f %.2f",
                    pose.trans.x(), pose.trans.y(), pose.trans.z());
    }
}

builtin_interfaces::msg::Time SlamNode::toRosTime(double sec) { return RosUtils::getTime(sec); }

void SlamNode::handleSaveMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::SaveMap::Request> req, std::shared_ptr<rosiwit_slam_ros2::srv::SaveMap::Response> res) {
    res->success = m_algo_raw->saveMap(req->path);
    res->message = res->success ? "Saved" : "Failed";
}

void SlamNode::handleLoadMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::LoadMap::Request> req, std::shared_ptr<rosiwit_slam_ros2::srv::LoadMap::Response> res) {
    res->success = m_algo_raw->loadMap(req->path);
    res->message = res->success ? "Loaded" : "Failed";
    if (res->success) resetPublishState();   // 新地图必须允许 /map 重新发布
}

void SlamNode::handleMergeMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::LoadMap::Request> req, std::shared_ptr<rosiwit_slam_ros2::srv::LoadMap::Response> res) {
    res->success = m_algo_raw->appendMap(req->path);
    res->message = res->success ? "Merged" : "Failed";
    if (res->success) resetPublishState();
}

void SlamNode::handleSaveGridMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::SaveGridMap::Request> req, std::shared_ptr<rosiwit_slam_ros2::srv::SaveGridMap::Response> res) {
    if (!req->generator.empty() && !m_algo_raw->setGridMapGenerator(req->generator)) {
        res->success = false;
        res->message = "Unknown generator: " + req->generator;
        return;
    }
    res->success = m_algo_raw->saveGridMap(req->pgm_path, req->yaml_path, req->resolution);
    res->message = res->success ? "Saved" : "Failed";
}

// 一次导出机器人可直接导入的地图包: pcd + pgm + yaml + xzmap
// xzmap 的约定（关键帧局部点 / 毫弧度 / 扁平位姿 / 地面 z=0）见 PcdMapManager::saveXzmap。
void SlamNode::handleSaveRobotMap(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::SaveRobotMap::Request> req, std::shared_ptr<rosiwit_slam_ros2::srv::SaveRobotMap::Response> res) {
    if (!req->generator.empty() && !m_algo_raw->setGridMapGenerator(req->generator)) {
        res->success = false;
        res->message = "Unknown generator: " + req->generator;
        return;
    }
    const std::string dir = req->dir;
    const std::string name = req->name.empty() ? "map" : req->name;
    const double res_m = req->resolution > 0.0 ? req->resolution : 0.05;
    const double kf_step = req->kf_step > 0.0 ? req->kf_step : 1.0;

    bool ok_pcd = m_algo_raw->saveMap(dir + "/" + name + ".pcd");
    bool ok_pgm = m_algo_raw->saveGridMap(dir + "/" + name + ".pgm",
                                          dir + "/" + name + ".yaml", res_m);
    bool ok_xz = saveRobotXzMap(dir + "/" + name + ".xzmap",
                                req->name.empty() ? "map" : req->name, kf_step);
    res->success = ok_pcd && ok_pgm && ok_xz;
    res->message = std::string("pcd=") + (ok_pcd ? "ok" : "fail") +
                   " pgm=" + (ok_pgm ? "ok" : "fail") +
                   " xzmap=" + (ok_xz ? "ok" : "fail");
}

// xzmap 导出（接口层格式适配）：全局点云 + 轨迹 → 机器人可直接定位的关键帧地图
bool SlamNode::saveRobotXzMap(const std::string& path, const std::string& map_name,
                              double kf_step) {
    rosiwit_slam::PointVec pts;
    if (!m_algo_raw || !m_algo_raw->getGlobalMap(pts) || pts.empty()) {
        RCLCPP_WARN(get_logger(), "save_robot_map: 全局点云为空，无法导出 xzmap");
        return false;
    }
    std::vector<Eigen::Vector3f> world;
    world.reserve(pts.size());
    for (const auto& p : pts) {
        world.emplace_back(p.x, p.y, p.z);
    }
    std::vector<rosiwit_slam::io::RobotKfSample> track;
    {
        std::lock_guard<std::mutex> lk(m_track_mu);
        track = m_pose_track;
    }
    if (track.size() < 2) {
        RCLCPP_WARN(get_logger(), "save_robot_map: 轨迹点不足(%zu)，无法导出 xzmap", track.size());
        return false;
    }
    size_t kf = 0, npts = 0;
    const bool ok = rosiwit_slam::io::exportRobotXzMap(path, map_name, track, world,
                                                       kf_step, &kf, &npts);
    if (ok) {
        RCLCPP_INFO(get_logger(), "xzmap saved: %s (kf=%zu, pts=%zu)", path.c_str(), kf, npts);
    }
    return ok;
}

void SlamNode::handleSetSlamMode(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::SetSlamMode::Request> req, std::shared_ptr<rosiwit_slam_ros2::srv::SetSlamMode::Response> res) {
    if (m_algo_raw->setPipelineMode(req->mode)) {
        resetPublishState();   // 清轨迹/平滑器, 并允许新模式的 /map 重新发布
        res->success = true; res->message = "Mode -> " + req->mode;
    } else {
        res->success = false; res->message = "Unknown: " + req->mode;
    }
}


void SlamNode::handleDumpMapData(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<rosiwit_slam_ros2::srv::DumpMapData::Request> req, std::shared_ptr<rosiwit_slam_ros2::srv::DumpMapData::Response> res) {
    if (req->dir.empty()) {
        res->success = false;
        res->message = "empty dir";
        return;
    }
    const bool ok = m_algo_raw->dumpMapData(req->dir);
    if (ok) {
        std::ofstream f(req->dir + "/traj.csv");
        if (f) {
            f << "x,y,z,yaw\n";
            std::lock_guard<std::mutex> lk(m_track_mu);
            for (const auto& s : m_pose_track)
                f << s.x << "," << s.y << "," << s.z << "," << s.yaw << "\n";
        }
        if (!m_config_path.empty()) {
            std::error_code ec;
            std::filesystem::copy_file(m_config_path, req->dir + "/config_used.yaml",
                                       std::filesystem::copy_options::overwrite_existing, ec);
        }
    }
    res->success = ok;
    res->message = ok ? "dumped" : "failed";
}

} // namespace rosiwit_slam
